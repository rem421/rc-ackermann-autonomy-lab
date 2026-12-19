# `serial_bridge_node.cpp` — prosto po ludzku, zmienne (min/maks), skróty i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/serial_bridge_node.cpp` (200 linii)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

To jest **mostek szeregowy UART (Universal Asynchronous Receiver-Transmitter — port szeregowy USB)** między Raspberry Pi 5 (ROS 2) a mikrokontrolerem **Arduino**, który fizycznie steruje silnikiem **ESC (Electronic Speed Controller — regulator obrotów silnika)** oraz serwem skrętu kół.

Co robi co **50 ms (`20 Hz`)**:
1. Bierze ostatnią wygraną komendę z `/cmd_vel` (`linear.x` = prędkość $v$, `angular.z` = prędkość kątowa $\omega$).
2. Jeśli przez ponad `0.5 s` nie przyszła żadna świeża komenda (**watchdog / timeout**) — ustawia `v = 0` i `delta = 0` (`STOP`).
3. Przelicza prędkość kątową $\omega$ na **kąt skrętu przednich kół $\delta$** w radianach ze wzoru kinematyki Ackermanna.
4. Pakuje obie liczby w czytelną tekstową ramkę **ASCII (American Standard Code for Information Interchange — kod znakowy)** w formacie `<v,delta>\n` (np. `<0.450,-0.120>\n`) i wysyła na `/dev/arduino_rc` z prędkością `115200 bps` (**8N1**: 8 bitów danych, brak parzystości, 1 bit stopu).
5. Jeśli Arduino jest odłączone — węzeł nie wywala błędu, tylko działa w trybie podglądu (*dry-run*), publikuje ramki na `/serial_bridge/tx_frame` i co **2 sekundy** próbuje ponownie otworzyć port.
6. Przy wyłączaniu węzła (`~SerialBridgeNode`) **zawsze wysyła ramkę zatrzymania `<0.000,0.000>\n`**, żeby auto stanęło nawet po Ctrl+C.

---

## 2. Jak wytłumaczyć wzór na głos?

### Przeliczenie `Twist` ($v, \omega$) na kąt skrętu kół $\delta$ (linie 122–135)
$$\delta = \arctan\!\left(\frac{\omega \cdot L}{v}\right)$$
- **Jak powiedzieć:** *„ROS 2 wysyła prędkość jazdy $v$ i prędkość obrotu $\omega$, ale serwo w aucie rozumie tylko kąt skrętu przednich kół $\delta$. Z odwróconego modelu rowerowego Ackermanna wychodzi $\delta = \arctan(\omega \cdot L / v)$, gdzie $L$ to rozstaw osi 26 cm. Gdy auto stoi w miejscu ($|v| \le 0.05\text{ m/s}$), nie dzielimy przez zero — wtedy podajemy $\omega$ wprost jako $\delta$, żeby dało się sprawdzić skręt kół na postoju z klawiatury.”*

---

## 3. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `serial_port_` (domyślnie `"/dev/arduino_rc"`) — stały alias `udev` do portu USB Arduino.
- `baudrate_` (domyślnie `115200` **bps (bits per second — bity na sekundę)**; obsługiwane: `9600`, `19200`, `38400`, `57600`, `115200`).
- `wheelbase_m_` (domyślnie `0.26` m) — rozstaw osi auta $L$.
- `max_speed_mps_` (domyślnie `1.5` m/s) — twardy bezpiecznik prędkości: wysyłane `v` mieści się w **`[-1.5 .. +1.5]` m/s**.
- `max_steer_rad_` (domyślnie `0.50` rad $\approx 28.6^\circ$) — twardy bezpiecznik skrętu: wysyłane `delta` mieści się w **`[-0.50 .. +0.50]` rad**.
- `cmd_timeout_s_` (domyślnie `0.5` s) — czas bez nowej komendy, po którym wysyłana jest ramka `<0.000,0.000>\n`.
- `rate_hz_` (domyślnie `20.0` Hz, `clamp` w kodzie **`[5.0 .. 50.0]` Hz**) — częstotliwość wysyłania ramek po **UART (Universal Asynchronous Receiver-Transmitter)**.
- `fd_` (`-1` gdy rozłączony, `>= 0` gdy otwarty) — **FD (File Descriptor — deskryptor pliku Linuxa)** portu szeregowego.
- `frame` (bufor 64 bajty) — ramka **TX (Transmit — nadawana)** o formacie `<v,delta>\n`.

---

## 4. O co mogą zapytać na obronie?

1. **Dlaczego ramka ma znaki `<` i `>` wokół liczb?**  
   To prosty protokół ramkowania (*framing*): znak `<` oznacza początek ramki, `,` rozdziela prędkość i skręt, a `>\n` oznacza koniec. Dzięki temu Arduino łatwo synchronizuje się na strumieniu bajtów i odrzuca urwane albo uszkodzone pakiety.
2. **Co gwarantuje, że auto się zatrzyma po naciśnięciu Ctrl+C na Raspberry Pi?**  
   Destruktor `~SerialBridgeNode()` (linie 57–67) wysyła `<0.000,0.000>\n` i wywołuje `::tcdrain(fd_)` (czeka aż bajty fizycznie wyjdą z bufora UART), zanim zamknie port.

---

## 5. Pełny kod z numerami linii i komentarzami

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Mostek C++17 UART (Universal Asynchronous Receiver-Transmitter — port szeregowy) tłumaczący ROS 2 /cmd_vel
003 | // na ramki ASCII (American Standard Code for Information Interchange) "<v,delta>\n" dla Arduino (115200 bps, 8N1).
004 | 
005 | #include <algorithm>
006 | #include <cerrno>
007 | #include <chrono>
008 | #include <cmath>
009 | #include <cstdio>
010 | #include <cstring>
011 | #include <fcntl.h>
012 | #include <memory>
013 | #include <string>
014 | #include <termios.h>
015 | #include <unistd.h>
016 | 
017 | #include "geometry_msgs/msg/twist.hpp"
018 | #include "rclcpp/rclcpp.hpp"
019 | #include "std_msgs/msg/string.hpp"
020 | 
021 | namespace rc_autonomy {
022 | 
023 | class SerialBridgeNode : public rclcpp::Node {
024 | public:
025 |   SerialBridgeNode() : Node("serial_bridge_node") {
026 |     serial_port_ = this->declare_parameter<std::string>("serial_port", "/dev/arduino_rc"); // symlink udev portu USB
027 |     baudrate_ = this->declare_parameter<int>("baudrate", 115200); // prędkość [9600, 19200, 38400, 57600, 115200] bps
028 |     wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26); // rozstaw osi L [m]
029 |     max_speed_mps_ = this->declare_parameter<double>("max_speed_mps", 1.5); // limit prędkości [-1.5 .. +1.5] m/s
030 |     max_steer_rad_ = this->declare_parameter<double>("max_steer_rad", 0.50); // limit skrętu [-0.50 .. +0.50] rad
031 |     cmd_timeout_s_ = this->declare_parameter<double>("cmd_timeout_s", 0.5); // watchdog [s]: cisza > 0.5s -> STOP
032 |     rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0); // częstotliwość wysyłania [5.0 .. 50.0] Hz
033 | 
034 |     cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>( // QoS (Quality of Service) kolejka 10
035 |         "/cmd_vel", rclcpp::QoS(10),
036 |         [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
037 |           last_twist_ = *msg;
038 |           last_cmd_time_ = this->now();
039 |           has_cmd_ = true;
040 |         });
041 | 
042 |     tx_debug_pub_ = this->create_publisher<std_msgs::msg::String>( // Podgląd TX (Transmit — ramki wychodzące)
043 |         "/serial_bridge/tx_frame", rclcpp::QoS(10));
044 | 
045 |     openSerial();
046 | 
047 |     const auto period_ms = std::chrono::milliseconds( // okres timera [20 .. 200] ms (dla 20 Hz = 50 ms)
048 |         static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 50.0))));
049 |     tx_timer_ = this->create_wall_timer(period_ms, std::bind(&SerialBridgeNode::sendLoop, this));
050 | 
051 |     RCLCPP_INFO(
052 |         get_logger(),
053 |         "serial_bridge_node ready (port=%s, %d bps, L=%.2fm, v_max=%.2fm/s, delta_max=%.2frad)",
054 |         serial_port_.c_str(), baudrate_, wheelbase_m_, max_speed_mps_, max_steer_rad_);
055 |   }
056 | 
057 |   ~SerialBridgeNode() override {
058 |     // Bezpieczne zamknięcie: zawsze wysyła ramkę STOP przed zamknięciem UART (Universal Asynchronous Receiver-Transmitter)
059 |     if (fd_ >= 0) {
060 |       const char *stop_frame = "<0.000,0.000>\n";
061 |       const ssize_t n = ::write(fd_, stop_frame, std::strlen(stop_frame));
062 |       (void)n;
063 |       ::tcdrain(fd_); // czeka aż wszystkie bajty fizycznie wyjdą z portu szeregowego
064 |       ::close(fd_);
065 |       fd_ = -1;
066 |     }
067 |   }
068 | 
069 | private:
070 |   speed_t toBaudConstant(int baud) const { // Zamienia prędkość w bps (bits per second) na stałą termios
071 |     switch (baud) {
072 |       case 9600: return B9600;
073 |       case 19200: return B19200;
074 |       case 38400: return B38400;
075 |       case 57600: return B57600;
076 |       case 115200:
077 |       default: return B115200;
078 |     }
079 |   }
080 | 
081 |   bool openSerial() { // Otwiera port szeregowy w trybie surowym (raw, 8N1, bez kontroli przepływu)
082 |     if (fd_ >= 0) {
083 |       return true;
084 |     }
085 |     fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK); // FD (File Descriptor) nieblokujący
086 |     if (fd_ < 0) {
087 |       RCLCPP_WARN_THROTTLE(
088 |           get_logger(), *this->get_clock(), 5000,
089 |           "Serial port %s unavailable (%s); running in dry-run telemetry mode until connected.",
090 |           serial_port_.c_str(), std::strerror(errno));
091 |       return false;
092 |     }
093 | 
094 |     struct termios tty{}; // konfiguracja portu szeregowego w POSIX/Linux
095 |     if (::tcgetattr(fd_, &tty) != 0) {
096 |       ::close(fd_);
097 |       fd_ = -1;
098 |       return false;
099 |     }
100 | 
101 |     ::cfmakeraw(&tty); // tryb surowy: bez interpretowania znaków terminala
102 |     const speed_t spd = toBaudConstant(baudrate_);
103 |     ::cfsetispeed(&tty, spd);
104 |     ::cfsetospeed(&tty, spd);
105 |     tty.c_cflag |= (CLOCAL | CREAD); // włącz odbiór, ignoruj sygnały modemu
106 |     tty.c_cflag &= ~CSTOPB; // 1 bit stopu (razem 8N1)
107 |     tty.c_cflag &= ~CRTSCTS; // wyłącz sprzętową kontrolę przepływu RTS/CTS (Request/Clear To Send)
108 |     tty.c_cc[VMIN] = 0;
109 |     tty.c_cc[VTIME] = 0;
110 | 
111 |     if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
112 |       ::close(fd_);
113 |       fd_ = -1;
114 |       return false;
115 |     }
116 | 
117 |     RCLCPP_INFO(get_logger(), "Connected to Arduino serial port %s at %d bps",
118 |                 serial_port_.c_str(), baudrate_);
119 |     return true;
120 |   }
121 | 
122 |   double twistToSteeringAngle(double v, double omega) const { // Konwersja (v, omega) -> kąt skrętu delta [-0.50..+0.50] rad
123 |     if (std::abs(omega) < 1e-4) {
124 |       return 0.0;
125 |     }
126 |     double delta = 0.0;
127 |     if (std::abs(v) > 0.05) {
128 |       // Odwrócony model rowerowy Ackermanna: tan(delta) = omega * L / v
129 |       delta = std::atan((omega * wheelbase_m_) / v);
130 |     } else {
131 |       // Pozwala testować skręt serwa na postoju podczas sterowania z klawiatury
132 |       delta = omega;
133 |     }
134 |     return std::clamp(delta, -max_steer_rad_, max_steer_rad_); // ograniczenie do [-0.50 .. +0.50] rad
135 |   }
136 | 
137 |   void sendLoop() { // Pętla TX (Transmit — nadawanie) 20 Hz: składa ramkę <v,delta>\n i wysyła na Arduino
138 |     const auto now = this->now();
139 |     double v = 0.0; // zadana prędkość dla ESC (Electronic Speed Controller) [-1.5 .. +1.5] m/s
140 |     double delta = 0.0; // zadany skręt dla serwa [-0.50 .. +0.50] rad
141 | 
142 |     if (has_cmd_ && (now - last_cmd_time_).seconds() <= cmd_timeout_s_) { // watchdog 0.5 s
143 |       v = std::clamp(last_twist_.linear.x, -max_speed_mps_, max_speed_mps_);
144 |       delta = twistToSteeringAngle(v, last_twist_.angular.z);
145 |     }
146 | 
147 |     char frame[64]; // bufor na ramkę ASCII (American Standard Code for Information Interchange)
148 |     const int len = std::snprintf(frame, sizeof(frame), "<%.3f,%.3f>\n", v, delta);
149 |     if (len <= 0) {
150 |       return;
151 |     }
152 | 
153 |     std_msgs::msg::String dbg;
154 |     dbg.data = std::string(frame, static_cast<size_t>(len - 1));
155 |     tx_debug_pub_->publish(dbg);
156 | 
157 |     if (fd_ < 0) { // jeśli port rozłączony -> próba ponownego połączenia co 2.0 s
158 |       if ((now - last_reconnect_time_).seconds() >= 2.0) {
159 |         last_reconnect_time_ = now;
160 |         openSerial();
161 |       }
162 |       return;
163 |     }
164 | 
165 |     const ssize_t written = ::write(fd_, frame, static_cast<size_t>(len));
166 |     if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
167 |       RCLCPP_WARN(get_logger(), "Serial write error (%s); closing and will retry.",
168 |                   std::strerror(errno));
169 |       ::close(fd_);
170 |       fd_ = -1;
171 |     }
172 |   }
173 | 
174 |   std::string serial_port_;
175 |   int baudrate_ = 115200;
176 |   double wheelbase_m_ = 0.26;
177 |   double max_speed_mps_ = 1.5;
178 |   double max_steer_rad_ = 0.50;
179 |   double cmd_timeout_s_ = 0.5;
180 |   double rate_hz_ = 20.0;
181 | 
182 |   int fd_ = -1;
183 |   bool has_cmd_ = false;
184 |   geometry_msgs::msg::Twist last_twist_{};
185 |   rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
186 |   rclcpp::Time last_reconnect_time_{0, 0, RCL_ROS_TIME};
187 | 
188 |   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
189 |   rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tx_debug_pub_;
190 |   rclcpp::TimerBase::SharedPtr tx_timer_;
191 | };
192 | 
193 | }  // namespace rc_autonomy
194 | 
195 | int main(int argc, char **argv) {
196 |   rclcpp::init(argc, argv);
197 |   rclcpp::spin(std::make_shared<rc_autonomy::SerialBridgeNode>());
198 |   rclcpp::shutdown();
199 |   return 0;
200 | }
```
