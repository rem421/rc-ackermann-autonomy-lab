# `twist_mux_node.cpp` — prosto po ludzku, zmienne (min/maks), skróty i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/twist_mux_node.cpp` (119 linii)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

Ten krótki węzeł to **zwrotnica — MUX (Multiplexer — multiplekser / przełącznik priorytetów)** dla komend prędkości. W aucie kilka modułów naraz może chcieć wysyłać komendy jazdy, więc `twist_mux_node` co **50 ms (`20 Hz`)** decyduje, **kto ma teraz pierwszeństwo** i wysyła zwycięską komendę na `/cmd_vel`:

1. **Priorytet 1 (najwyższy): E-Stop (Emergency Stop — awaryjne zatrzymanie)** (`/estop = true`) $\rightarrow$ zawsze wysyła zera (`STOP`), nic go nie przebije.
2. **Priorytet 2: Teleop (Teleoperation — sterowanie ręczne z klawiatury)** (`/cmd_vel_teleop`) $\rightarrow$ jeśli człowiek nacisnął klawisz w ciągu ostatnich `0.5 s`, to ręczne sterowanie natychmiast przejmuje kontrolę nad autonomią.
3. **Priorytet 3: Nav (Autonomous Navigation — jazda autonomiczna z Pure Pursuit lub Nav2)** (`/cmd_vel_nav`) $\rightarrow$ działa tylko wtedy, gdy nie ma E-Stopu, człowiek nie steruje, a komenda z nawigacji przyszła nie dawniej niż `0.5 s` temu.
4. **Priorytet 4: IDLE (bezczynność)** $\rightarrow$ jeśli przez ponad `0.5 s` nikt nic nie wysłał (mechanizm **watchdog / timeout**), auto dla bezpieczeństwa dostaje `0.0` (`STOP`).

Dodatkowo węzeł publikuje napis `"ESTOP"`, `"TELEOP"`, `"NAV"` albo `"IDLE"` na temat `/active_cmd_source`, żeby w konsoli lub logach od razu było widać, kto aktualnie prowadzi auto.

---

## 2. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `rate_hz_` (domyślnie `20.0` Hz, `clamp` w kodzie **`[5.0 .. 100.0]` Hz**) — częstotliwość działania arbitra.
- `teleop_timeout_s_` (domyślnie `0.5` s) — po jakim czasie ciszy na `/cmd_vel_teleop` sterowanie ręczne wygasa.
- `nav_timeout_s_` (domyślnie `0.5` s) — po jakim czasie ciszy na `/cmd_vel_nav` komenda autonomii wygasa (bezpiecznik na wypadek zawieszenia planera/regulatora).
- `estop_active_` (`false` / `true`) — flaga aktywnego **E-Stop (Emergency Stop — awaryjnego zatrzymania)**.
- `has_teleop_`, `has_nav_` (`false` / `true`) — czy przyszła choć jedna komenda z danego źródła.
- `last_teleop_`, `last_nav_` (`geometry_msgs/Twist`) — ostatnio odebrane prędkości: `linear.x` (`[m/s]`) i `angular.z` (`[rad/s]`).
- `last_teleop_time_`, `last_nav_time_` (`rclcpp::Time`) — czas odbioru ostatniej komendy (do sprawdzania timeoutu `<= 0.5 s`).
- `source` (możliwe wartości: `"ESTOP"`, `"TELEOP"`, `"NAV"`, `"IDLE"`) — nazwa aktualnie aktywnego źródła sterowania.
- `last_source_` (startowo `"INIT"`, potem jedna z 4 wartości) — zapobiega zaśmiecaniu logów tym samym komunikatem 20 razy na sekundę.

---

## 3. O co mogą zapytać na obronie?

1. **Co się stanie, gdy w trakcie jazdy autonomicznej zawiesi się regulator Pure Pursuit?**  
   Po `0.5 s` (`nav_timeout_s_`) `twist_mux_node` wykrywa brak świeżej wiadomości na `/cmd_vel_nav`, przechodzi w stan `IDLE` i wysyła zera na `/cmd_vel`, zatrzymując auto.
2. **Co się stanie, gdy operator naciśnie klawisz na klawiaturze podczas jazdy autonomicznej?**  
   `TELEOP` ma wyższy priorytet niż `NAV`, więc auto natychmiast słucha człowieka (*manual override*), a po `0.5 s` od puszczenia klawiszy wraca do stanu `NAV` lub `IDLE`.

---

## 4. Pełny kod z numerami linii i komentarzami

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Deterministyczny arbiter MUX (Multiplexer — multiplekser) priorytetów prędkości w C++17 dla ROS 2 Jazzy.
003 | // Kolejność priorytetów: E-Stop (Emergency Stop) > Teleop (Teleoperation) > Nav (Navigation) > Idle (STOP).
004 | 
005 | #include <chrono>
006 | #include <memory>
007 | #include <string>
008 | 
009 | #include "geometry_msgs/msg/twist.hpp"
010 | #include "rclcpp/rclcpp.hpp"
011 | #include "std_msgs/msg/bool.hpp"
012 | #include "std_msgs/msg/string.hpp"
013 | 
014 | namespace rc_autonomy {
015 | 
016 | class TwistMuxNode : public rclcpp::Node {
017 | public:
018 |   TwistMuxNode() : Node("twist_mux_node") {
019 |     rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0); // częstotliwość arbitra [5.0 .. 100.0] Hz
020 |     teleop_timeout_s_ = this->declare_parameter<double>("teleop_timeout_s", 0.5); // ważność Teleop (Teleoperation) [s]
021 |     nav_timeout_s_ = this->declare_parameter<double>("nav_timeout_s", 0.5); // ważność Nav (Navigation) [s]
022 | 
023 |     estop_sub_ = this->create_subscription<std_msgs::msg::Bool>( // Subskrypcja E-Stop (Emergency Stop — awaryjny stop)
024 |         "/estop", rclcpp::QoS(10), // QoS (Quality of Service — jakość transmisji), kolejka 10
025 |         [this](const std_msgs::msg::Bool::SharedPtr msg) {
026 |           if (msg->data != estop_active_) {
027 |             estop_active_ = msg->data;
028 |             RCLCPP_WARN(
029 |                 get_logger(), "E-Stop state changed -> %s",
030 |                 estop_active_ ? "ENGAGED (STOP)" : "RELEASED");
031 |           }
032 |         });
033 | 
034 |     teleop_sub_ = this->create_subscription<geometry_msgs::msg::Twist>( // Subskrypcja Teleop (Teleoperation — sterowanie ręczne)
035 |         "/cmd_vel_teleop", rclcpp::QoS(10),
036 |         [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
037 |           last_teleop_ = *msg;
038 |           last_teleop_time_ = this->now();
039 |           has_teleop_ = true;
040 |         });
041 | 
042 |     nav_sub_ = this->create_subscription<geometry_msgs::msg::Twist>( // Subskrypcja Nav (Autonomous Navigation — autonomia)
043 |         "/cmd_vel_nav", rclcpp::QoS(10),
044 |         [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
045 |           last_nav_ = *msg;
046 |           last_nav_time_ = this->now();
047 |           has_nav_ = true;
048 |         });
049 | 
050 |     cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::QoS(10)); // wyjście do serial_bridge_node
051 |     source_pub_ = this->create_publisher<std_msgs::msg::String>("/active_cmd_source", rclcpp::QoS(10)); // aktywne źródło
052 | 
053 |     const auto period_ms = std::chrono::milliseconds( // okres timera [10 .. 200] ms (dla 20 Hz = 50 ms)
054 |         static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 100.0))));
055 |     timer_ = this->create_wall_timer(period_ms, std::bind(&TwistMuxNode::arbitrate, this));
056 | 
057 |     RCLCPP_INFO(
058 |         get_logger(),
059 |         "twist_mux_node ready at %.1f Hz (priorities: E-Stop > Teleop [%.2fs] > Nav [%.2fs])",
060 |         rate_hz_, teleop_timeout_s_, nav_timeout_s_);
061 |   }
062 | 
063 | private:
064 |   void arbitrate() { // Wybiera źródło o najwyższym priorytecie i publikuje /cmd_vel
065 |     const auto now = this->now();
066 |     geometry_msgs::msg::Twist out{}; // domyślnie same zera (0.0 m/s, 0.0 rad/s = STOP)
067 |     std::string source = "IDLE"; // możliwe wartości: "ESTOP", "TELEOP", "NAV", "IDLE"
068 | 
069 |     if (estop_active_) { // Priorytet 1: E-Stop (Emergency Stop) -> zatrzymanie bezwarunkowe
070 |       source = "ESTOP";
071 |     } else if (has_teleop_ && (now - last_teleop_time_).seconds() <= teleop_timeout_s_) { // Priorytet 2: Teleop (ręczne)
072 |       out = last_teleop_;
073 |       source = "TELEOP";
074 |     } else if (has_nav_ && (now - last_nav_time_).seconds() <= nav_timeout_s_) { // Priorytet 3: Nav (autonomia)
075 |       out = last_nav_;
076 |       source = "NAV";
077 |     }
078 | 
079 |     cmd_pub_->publish(out);
080 | 
081 |     if (source != last_source_) { // Loguje tylko przy zmianie aktywnego źródła
082 |       RCLCPP_INFO(get_logger(), "Active command source: %s", source.c_str());
083 |       last_source_ = source;
084 |     }
085 | 
086 |     std_msgs::msg::String src_msg;
087 |     src_msg.data = source;
088 |     source_pub_->publish(src_msg);
089 |   }
090 | 
091 |   double rate_hz_ = 20.0;
092 |   double teleop_timeout_s_ = 0.5;
093 |   double nav_timeout_s_ = 0.5;
094 | 
095 |   bool estop_active_ = false;
096 |   bool has_teleop_ = false;
097 |   bool has_nav_ = false;
098 |   geometry_msgs::msg::Twist last_teleop_{};
099 |   geometry_msgs::msg::Twist last_nav_{};
100 |   rclcpp::Time last_teleop_time_{0, 0, RCL_ROS_TIME};
101 |   rclcpp::Time last_nav_time_{0, 0, RCL_ROS_TIME};
102 |   std::string last_source_ = "INIT";
103 | 
104 |   rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
105 |   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
106 |   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
107 |   rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
108 |   rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_pub_;
109 |   rclcpp::TimerBase::SharedPtr timer_;
110 | };
111 | 
112 | }  // namespace rc_autonomy
113 | 
114 | int main(int argc, char **argv) {
115 |   rclcpp::init(argc, argv);
116 |   rclcpp::spin(std::make_shared<rc_autonomy::TwistMuxNode>());
117 |   rclcpp::shutdown();
118 |   return 0;
119 | }
```
