# `bno085_imu_node.cpp` — prosto po ludzku, zmienne (min/maks), skróty i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/bno085_imu_node.cpp` (401 linii)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

Ten plik to **Twój własny sterownik w C++17 do czujnika IMU (Inertial Measurement Unit — jednostka inercyjna) Adafruit BNO085** podpiętego do Raspberry Pi 5 po magistrali **I2C (Inter-Integrated Circuit — dwuprzewodowa szyna komunikacyjna)**.

BNO085 ma w środku własny mały procesor (tzw. **Sensor Hub** firmy CEVA z biblioteką **SH-2 (Sensor Hub 2 — oprogramowanie czujnika)**), więc czujnik sam liczy gotową orientację 3D (kwaternion) bez obciążania Raspberry Pi.

Co dokładnie robi ten węzeł:
1. Otwiera port `/dev/i2c-1` pod adresem `0x4A`, wysyła miękki reset po protokole **SHTP (Sensor Hub Transport Protocol — protokół ramek SH-2)** i włącza 3 raporty co `20 ms` (`50 Hz`):
   - **Orientacja**: domyślnie `GAME_ROTATION_VECTOR` w trybie **6-DOF (Six Degrees of Freedom — 6 stopni swobody: żyroskop + akcelerometr BEZ magnetometru)**, bo w budynku przy zbrojeniu i przy silniku RC magnetometr szaleje!
   - **Żyroskop skalibrowany** (`SH2_GYROSCOPE_CALIBRATED`) — prędkość obrotu `(gx, gy, gz)` w `rad/s`.
   - **Przyspieszenie liniowe** (`SH2_LINEAR_ACCELERATION`) — przyspieszenie po odjęciu grawitacji.
2. Co **2 ms** (`500 Hz`) odpala `sh2_service()`, żeby na bieżąco wybierać ramki z I2C bez zawieszania ROS 2.
3. Gdy przyjdzie nowa orientacja: **normalizuje kwaternion** (żeby miał długość 1), dokłada ostatni odczyt żyroskopu i akcelerometru, dopisuje stałe macierze kowariancji (żeby **EKF (Extended Kalman Filter — Rozszerzony Filtr Kalmana)** wiedział, jak bardzo ufać IMU) i publikuje:
   - `/imu/data` (`sensor_msgs/Imu` dla EKF-a),
   - `/imu/pose` (`geometry_msgs/PoseStamped` do podglądu osi w RViz2).

---

## 2. Jak wytłumaczyć wzory na głos?

### 1) Normalizacja kwaternionu (linie 207–214)
$$\|q\| = \sqrt{q_x^2 + q_y^2 + q_z^2 + q_w^2}, \qquad q_{\text{norm}} = \frac{q}{\|q\|}$$
- **Jak powiedzieć:** *„Kwaternion opisujący obrót w 3D musi mieć długość równą dokładnie 1. Zanim wyślę go do ROS-a i EKF-a, liczę jego długość z Pitagorasa w 4D i dzielę wszystkie 4 składowe przez tę długość, żeby nie było błędów zaokrągleń.”*

### 2) Interwał raportowania w mikrosekundach (linia 124)
$$\text{reportInterval\_us} = \frac{1\,000\,000}{\text{rate\_hz}}$$
- **Jak powiedzieć:** *„Czujnik przyjmuje czas między pomiarami w mikrosekundach. Dla 50 Hz wychodzi 20 000 mikrosekund, czyli nowy pomiar co 20 milisekund.”*

---

## 3. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `i2c_device_` (domyślnie `"/dev/i2c-1"`) — ścieżka szyny **I2C (Inter-Integrated Circuit)** w Linuxie na Raspberry Pi 5.
- `i2c_address_` (domyślnie `0x4A`, możliwy też `0x4B`) — 7-bitowy adres czujnika BNO085 na szynie I2C.
- `frame_id_` (domyślnie `"imu_link"`) — nazwa ramki **TF (Transform — układ współrzędnych)** przyczepionej do IMU.
- `rate_hz_` (domyślnie `50.0` Hz, `clamp` w kodzie **`[1.0 .. 200.0]` Hz**) — częstotliwość publikacji pomiarów.
- `use_magnetometer_` (domyślnie `false`) — `false` = **6-DOF (6 stopni swobody)** bez kompasu (`GAME_ROTATION_VECTOR`), `true` = **9-DOF (9 stopni swobody)** z kompasem (`ROTATION_VECTOR`).
- `use_linear_acceleration_` (domyślnie `true`) — `true` = bez grawitacji, `false` = surowy akcelerometr (z $9.81\text{ m/s}^2$).
- `hal_ctx_` — struktura warstwy **HAL (Hardware Abstraction Layer — warstwa abstrakcji sprzętu)** przekazująca wskaźniki funkcji `open/close/read/write/getTimeUs` do biblioteki C (`sh2`).
- `fd` (`-1` gdy zamknięty, `>= 0` gdy otwarty) — **FD (File Descriptor — deskryptor pliku Linuxa)** otwartego portu I2C.
- `sh2_opened_` (`false` / `true`), `reset_requested_` (`false` / `true`) — flagi stanu biblioteki SH-2 i wykrycia resetu czujnika.
- `gx_, gy_, gz_` (`[rad/s]`) — składowe prędkości kątowej z żyroskopu.
- `ax_, ay_, az_` (`[m/s^2]`) — składowe przyspieszenia liniowego.
- `qx, qy, qz, qw` (`[-1.0 .. +1.0]`, po normalizacji $\|q\| = 1.0$) — składowe kwaternionu orientacji.
- `orientation_covariance` (`0.0025` dla roll/pitch, `0.0050` dla yaw) — wariancja orientacji dla EKF ($\sigma \approx 0.05\text{–}0.07$ rad).
- `angular_velocity_covariance` (`0.0004` lub `-1.0` gdy brak danych) — wariancja żyroskopu ($\sigma = 0.02\text{ rad/s}$).
- `linear_acceleration_covariance` (`0.04` lub `-1.0` gdy brak danych) — wariancja akcelerometru ($\sigma = 0.2\text{ m/s}^2$).
- `packet_size` (`[0 .. len]`, bez bitu `0x8000`) — rozmiar odebranej ramki **SHTP (Sensor Hub Transport Protocol)** w bajtach.

---

## 4. O co mogą zapytać na obronie?

1. **Dlaczego wyłączyłeś magnetometr (`use_magnetometer = false`)?**  
   Bo w pomieszczeniu (zbrojenie w podłodze) oraz w małym aucie RC (silnik bezszczotkowy, duże prądy w kablach, bateria) pole magnetyczne jest mocno zniekształcone i kompas powoduje skoki kąta `yaw`. Tryb `GAME_ROTATION_VECTOR` (6-DOF) opiera się tylko na żyroskopie i akcelerometrze — daje bardzo gładki obrót, a powolny dryft `yaw` w długim czasie i tak koryguje **SLAM (Simultaneous Localization and Mapping)**.
2. **Dlaczego napisałeś własny sterownik C++ zamiast gotowej paczki w Pythonie?**  
   Natywny C++17 z oficjalną biblioteką CEVA SH-2 gada bezpośrednio z jądrem Linuxa (`open`/`ioctl`/`read`/`write` na `/dev/i2c-1`). Zużywa ułamek procenta **CPU (Central Processing Unit — procesora)** na Raspberry Pi 5, nie ma narzutu Pythona i automatycznie wznawia raporty po resecie czujnika (`reset_requested_`).
3. **Co robi operacja `packet_size &= ~0x8000U` w `halRead` (linia 336)?**  
   W protokole SHTP najstarszy bit (bit 15 = `0x8000`) w 2-bajtowym nagłówku długości oznacza flagę kontynuacji (*continuation bit*), a nie sam rozmiar pakietu — zerujemy go maską, żeby dostać prawdziwą długość ramki w bajtach.

---

## 5. Pełny kod z numerami linii i komentarzami

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Sterownik C++17 ROS 2 Jazzy dla IMU (Inertial Measurement Unit — jednostka inercyjna) Adafruit BNO085
003 | // po I2C (Inter-Integrated Circuit — szyna dwuprzewodowa) z biblioteką CEVA SH-2 (Sensor Hub 2).
004 | 
005 | #include <chrono>
006 | #include <cmath>
007 | #include <cstdint>
008 | #include <cstring>
009 | #include <fcntl.h>
010 | #include <linux/i2c-dev.h>
011 | #include <memory>
012 | #include <string>
013 | #include <sys/ioctl.h>
014 | #include <thread>
015 | #include <unistd.h>
016 | 
017 | #include "geometry_msgs/msg/pose_stamped.hpp"
018 | #include "rclcpp/rclcpp.hpp"
019 | #include "sensor_msgs/msg/imu.hpp"
020 | 
021 | extern "C" { // Nagłówki C biblioteki SH-2 (Sensor Hub 2 — firmware na układzie BNO085)
022 | #include "sh2.h"
023 | #include "sh2_SensorValue.h"
024 | #include "sh2_err.h"
025 | #include "sh2_hal.h"
026 | }
027 | 
028 | namespace rc_autonomy {
029 | 
030 | class Bno085ImuNode : public rclcpp::Node {
031 | public:
032 |   Bno085ImuNode() : Node("bno085_imu_node") {
033 |     i2c_device_ = this->declare_parameter<std::string>("i2c_device", "/dev/i2c-1"); // magistrala I2C (Inter-Integrated Circuit)
034 |     i2c_address_ = static_cast<uint8_t>(this->declare_parameter<int>("i2c_address", 0x4A)); // adres BNO085 (0x4A lub 0x4B)
035 |     frame_id_ = this->declare_parameter<std::string>("frame_id", "imu_link"); // ramka TF (Transform — układ współrzędnych)
036 |     rate_hz_ = this->declare_parameter<double>("rate_hz", 50.0); // częstotliwość raportów [1.0 .. 200.0] Hz
037 |     use_magnetometer_ = this->declare_parameter<bool>("use_magnetometer", false); // false = 6-DOF (6 Degrees of Freedom — bez kompasu)
038 |     use_linear_acceleration_ = this->declare_parameter<bool>("use_linear_acceleration", true); // true = bez grawitacji
039 | 
040 |     if (rate_hz_ <= 0.0 || rate_hz_ > 200.0) { // przycięcie rate_hz_ do [1.0 .. 200.0] Hz
041 |       RCLCPP_WARN(get_logger(), "Clamping rate_hz (%.1f) to [1.0, 200.0] Hz", rate_hz_);
042 |       rate_hz_ = std::clamp(rate_hz_, 1.0, 200.0);
043 |     }
044 | 
045 |     // QoS (Quality of Service — jakość transmisji): Reliable pasuje i do RViz2, i do EKF (Extended Kalman Filter)
046 |     imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::QoS(10));
047 |     pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/imu/pose", rclcpp::QoS(10));
048 | 
049 |     // Podpięcie callbacków HAL (Hardware Abstraction Layer — warstwa abstrakcji sprzętu) dla SH-2
050 |     hal_ctx_.hal.open = &Bno085ImuNode::halOpen;
051 |     hal_ctx_.hal.close = &Bno085ImuNode::halClose;
052 |     hal_ctx_.hal.read = &Bno085ImuNode::halRead;
053 |     hal_ctx_.hal.write = &Bno085ImuNode::halWrite;
054 |     hal_ctx_.hal.getTimeUs = &Bno085ImuNode::halGetTimeUs;
055 |     hal_ctx_.owner = this;
056 | 
057 |     if (!initSensor()) {
058 |       throw std::runtime_error("Failed to initialize BNO085 on " + i2c_device_);
059 |     }
060 | 
061 |     // Timer 500 Hz (co 2 ms) opróżnia ramki SHTP (Sensor Hub Transport Protocol) bez blokowania
062 |     service_timer_ = this->create_wall_timer(
063 |         std::chrono::milliseconds(2),
064 |         std::bind(&Bno085ImuNode::serviceCallback, this));
065 | 
066 |     RCLCPP_INFO(
067 |         get_logger(),
068 |         "BNO085 IMU ready on %s (addr 0x%02X) at %.1f Hz | frame='%s' | mode=%s | accel=%s",
069 |         i2c_device_.c_str(), i2c_address_, rate_hz_, frame_id_.c_str(),
070 |         use_magnetometer_ ? "ROTATION_VECTOR (9-DOF)" : "GAME_ROTATION_VECTOR (6-DOF, mag-free)",
071 |         use_linear_acceleration_ ? "LINEAR_ACCELERATION" : "RAW_ACCELEROMETER");
072 |   }
073 | 
074 |   ~Bno085ImuNode() override { // Destruktor: zamyka sesję SH-2 (Sensor Hub 2) i port I2C przy wyjściu
075 |     if (sh2_opened_) {
076 |       sh2_close();
077 |       sh2_opened_ = false;
078 |     }
079 |   }
080 | 
081 | private:
082 |   struct HalContext { // Kontekst HAL (Hardware Abstraction Layer — warstwa abstrakcji sprzętu)
083 |     sh2_Hal_t hal{}; // struktura C z wskaźnikami funkcji I2C
084 |     Bno085ImuNode *owner = nullptr; // wskaźnik na ten węzeł ROS 2
085 |     int fd = -1; // FD (File Descriptor — deskryptor pliku I2C): -1 = zamknięty, >=0 = otwarty
086 |     std::chrono::steady_clock::time_point t0{}; // czas startu do liczenia mikrosekund
087 |   };
088 | 
089 |   bool initSensor() { // Otwiera czujnik SH-2, czyta wersję FW (Firmware — oprogramowanie układowe) i włącza raporty
090 |     const int open_status = sh2_open(&hal_ctx_.hal, &Bno085ImuNode::onAsyncEvent, this);
091 |     if (open_status != SH2_OK) {
092 |       RCLCPP_ERROR(get_logger(), "sh2_open failed with code %d", open_status);
093 |       return false;
094 |     }
095 |     sh2_opened_ = true;
096 | 
097 |     sh2_ProductIds_t prod_ids{}; // struktura na numery wersji FW (Firmware) układu BNO085
098 |     if (sh2_getProdIds(&prod_ids) == SH2_OK && prod_ids.numEntries > 0) {
099 |       for (unsigned i = 0; i < prod_ids.numEntries; ++i) {
100 |         const auto &e = prod_ids.entry[i];
101 |         RCLCPP_INFO(
102 |             get_logger(), "BNO085 FW Part %u: v%u.%u.%u (build %u)",
103 |             e.swPartNumber, e.swVersionMajor, e.swVersionMinor, e.swVersionPatch, e.swBuildNumber);
104 |       }
105 |     } else {
106 |       RCLCPP_WARN(get_logger(), "Could not read BNO085 product IDs; continuing.");
107 |     }
108 | 
109 |     sh2_setSensorCallback(&Bno085ImuNode::onSensorEvent, this);
110 |     // Czyścimy flagę resetu wywołanego przez samo sh2_open(), zanim włączymy raporty
111 |     reset_requested_ = false;
112 |     return enableReports();
113 |   }
114 | 
115 |   bool enableReports() { // Włącza 3 raporty (orientacja, żyroskop, przyspieszenie) z interwałem reportInterval_us
116 |     sh2_SensorConfig_t cfg{};
117 |     cfg.changeSensitivityEnabled = false;
118 |     cfg.wakeupEnabled = false;
119 |     cfg.changeSensitivityRelative = false;
120 |     cfg.alwaysOnEnabled = false;
121 |     cfg.changeSensitivity = 0;
122 |     cfg.batchInterval_us = 0;
123 |     cfg.sensorSpecific = 0;
124 |     cfg.reportInterval_us = static_cast<uint32_t>(std::lround(1'000'000.0 / rate_hz_)); // [5000..1000000] us (20000 = 50 Hz)
125 | 
126 |     const sh2_SensorId_t rot_id =
127 |         use_magnetometer_ ? SH2_ROTATION_VECTOR : SH2_GAME_ROTATION_VECTOR;
128 |     const sh2_SensorId_t accel_id =
129 |         use_linear_acceleration_ ? SH2_LINEAR_ACCELERATION : SH2_ACCELEROMETER;
130 | 
131 |     bool ok = true;
132 |     if (sh2_setSensorConfig(rot_id, &cfg) != SH2_OK) {
133 |       RCLCPP_ERROR(get_logger(), "Failed to enable rotation vector report (0x%02X)", rot_id);
134 |       ok = false;
135 |     }
136 |     if (sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &cfg) != SH2_OK) {
137 |       RCLCPP_ERROR(get_logger(), "Failed to enable calibrated gyroscope report");
138 |       ok = false;
139 |     }
140 |     if (sh2_setSensorConfig(accel_id, &cfg) != SH2_OK) {
141 |       RCLCPP_ERROR(get_logger(), "Failed to enable acceleration report (0x%02X)", accel_id);
142 |       ok = false;
143 |     }
144 |     return ok;
145 |   }
146 | 
147 |   void serviceCallback() { // Wywoływane co 2 ms (500 Hz): obsługuje reset czujnika i odbiera ramki SH-2
148 |     if (reset_requested_) {
149 |       reset_requested_ = false;
150 |       RCLCPP_WARN(get_logger(), "BNO085 reset detected; re-enabling sensor reports.");
151 |       enableReports();
152 |     }
153 |     sh2_service();
154 |   }
155 | 
156 |   void handleSensorEvent(const sh2_SensorEvent_t *event) { // Dekoduje pomiar i składa wiadomość /imu/data
157 |     sh2_SensorValue_t val{};
158 |     if (sh2_decodeSensorEvent(&val, event) != SH2_OK) {
159 |       return;
160 |     }
161 | 
162 |     if (val.sensorId == SH2_GYROSCOPE_CALIBRATED) { // Prędkość kątowa z żyroskopu [rad/s]
163 |       gx_ = val.un.gyroscope.x;
164 |       gy_ = val.un.gyroscope.y;
165 |       gz_ = val.un.gyroscope.z;
166 |       has_gyro_ = true;
167 |       return;
168 |     }
169 | 
170 |     if (val.sensorId == SH2_LINEAR_ACCELERATION) { // Przyspieszenie bez grawitacji [m/s^2]
171 |       ax_ = val.un.linearAcceleration.x;
172 |       ay_ = val.un.linearAcceleration.y;
173 |       az_ = val.un.linearAcceleration.z;
174 |       has_accel_ = true;
175 |       return;
176 |     }
177 | 
178 |     if (val.sensorId == SH2_ACCELEROMETER) { // Surowy akcelerometr z grawitacją [m/s^2]
179 |       ax_ = val.un.accelerometer.x;
180 |       ay_ = val.un.accelerometer.y;
181 |       az_ = val.un.accelerometer.z;
182 |       has_accel_ = true;
183 |       return;
184 |     }
185 | 
186 |     double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0; // Składowe kwaternionu orientacji [-1.0 .. +1.0]
187 |     bool got_orientation = false;
188 | 
189 |     if (!use_magnetometer_ && val.sensorId == SH2_GAME_ROTATION_VECTOR) { // 6-DOF (bez kompasu)
190 |       qx = val.un.gameRotationVector.i;
191 |       qy = val.un.gameRotationVector.j;
192 |       qz = val.un.gameRotationVector.k;
193 |       qw = val.un.gameRotationVector.real;
194 |       got_orientation = true;
195 |     } else if (use_magnetometer_ && val.sensorId == SH2_ROTATION_VECTOR) { // 9-DOF (z kompasem)
196 |       qx = val.un.rotationVector.i;
197 |       qy = val.un.rotationVector.j;
198 |       qz = val.un.rotationVector.k;
199 |       qw = val.un.rotationVector.real;
200 |       got_orientation = true;
201 |     }
202 | 
203 |     if (!got_orientation) {
204 |       return;
205 |     }
206 | 
207 |     const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw); // Długość kwaternionu (musi być > 0)
208 |     if (norm < 1e-6) {
209 |       return;
210 |     }
211 |     qx /= norm; // Normalizacja -> po dzieleniu ||q|| = 1.0
212 |     qy /= norm;
213 |     qz /= norm;
214 |     qw /= norm;
215 | 
216 |     sensor_msgs::msg::Imu msg;
217 |     msg.header.stamp = this->now();
218 |     msg.header.frame_id = frame_id_;
219 | 
220 |     msg.orientation.x = qx;
221 |     msg.orientation.y = qy;
222 |     msg.orientation.z = qz;
223 |     msg.orientation.w = qw;
224 | 
225 |     msg.angular_velocity.x = gx_;
226 |     msg.angular_velocity.y = gy_;
227 |     msg.angular_velocity.z = gz_;
228 | 
229 |     msg.linear_acceleration.x = ax_;
230 |     msg.linear_acceleration.y = ay_;
231 |     msg.linear_acceleration.z = az_;
232 | 
233 |     // Zachowawcze wariancje diagonalne dla EKF (Extended Kalman Filter — Rozszerzony Filtr Kalmana)
234 |     msg.orientation_covariance = {
235 |         0.0025, 0.0, 0.0,
236 |         0.0, 0.0025, 0.0,
237 |         0.0, 0.0, 0.0050};
238 | 
239 |     if (has_gyro_) {
240 |       msg.angular_velocity_covariance = {
241 |           0.0004, 0.0, 0.0,
242 |           0.0, 0.0004, 0.0,
243 |           0.0, 0.0, 0.0004};
244 |     } else {
245 |       msg.angular_velocity_covariance[0] = -1.0; // -1.0 w ROS 2 = brak pomiaru żyroskopu
246 |     }
247 | 
248 |     if (has_accel_) {
249 |       msg.linear_acceleration_covariance = {
250 |           0.04, 0.0, 0.0,
251 |           0.0, 0.04, 0.0,
252 |           0.0, 0.0, 0.04};
253 |     } else {
254 |       msg.linear_acceleration_covariance[0] = -1.0; // -1.0 w ROS 2 = brak pomiaru akcelerometru
255 |     }
256 | 
257 |     imu_pub_->publish(msg);
258 | 
259 |     // Publikacja orientacji jako PoseStamped do podglądu osi w RViz2 bez dodatkowych wtyczek
260 |     geometry_msgs::msg::PoseStamped pose_msg;
261 |     pose_msg.header = msg.header;
262 |     pose_msg.pose.orientation = msg.orientation;
263 |     pose_pub_->publish(pose_msg);
264 |   }
265 | 
266 |   // --- Statyczne callbacki języka C podpięte pod bibliotekę CEVA SH-2 ---
267 | 
268 |   static void onAsyncEvent(void *cookie, sh2_AsyncEvent_t *event) { // Ustawia flagę przy resecie BNO085
269 |     auto *node = static_cast<Bno085ImuNode *>(cookie);
270 |     if (node != nullptr && event != nullptr && event->eventId == SH2_RESET) {
271 |       node->reset_requested_ = true;
272 |     }
273 |   }
274 | 
275 |   static void onSensorEvent(void *cookie, sh2_SensorEvent_t *event) { // Przekazuje próbkę do klasy C++
276 |     auto *node = static_cast<Bno085ImuNode *>(cookie);
277 |     if (node != nullptr && event != nullptr) {
278 |       node->handleSensorEvent(event);
279 |     }
280 |   }
281 | 
282 |   static uint32_t halGetTimeUs(sh2_Hal_t *self) { // Zwraca czas od otwarcia w mikrosekundach [us]
283 |     auto *ctx = reinterpret_cast<HalContext *>(self);
284 |     const auto dt = std::chrono::duration_cast<std::chrono::microseconds>(
285 |         std::chrono::steady_clock::now() - ctx->t0);
286 |     return static_cast<uint32_t>(dt.count());
287 |   }
288 | 
289 |   static int halOpen(sh2_Hal_t *self) { // Otwiera /dev/i2c-1, ustawia adres I2C i wysyła miękki reset SHTP
290 |     auto *ctx = reinterpret_cast<HalContext *>(self);
291 |     ctx->t0 = std::chrono::steady_clock::now();
292 | 
293 |     ctx->fd = ::open(ctx->owner->i2c_device_.c_str(), O_RDWR);
294 |     if (ctx->fd < 0) {
295 |       return SH2_ERR_IO;
296 |     }
297 |     if (::ioctl(ctx->fd, I2C_SLAVE, ctx->owner->i2c_address_) < 0) { // wybór urządzenia I2C 0x4A
298 |       ::close(ctx->fd);
299 |       ctx->fd = -1;
300 |       return SH2_ERR_IO;
301 |     }
302 | 
303 |     // Reset programowy SHTP (Sensor Hub Transport Protocol): 5 bajtów, kanał 1 = Executable, komenda 1 = Reset
304 |     constexpr uint8_t kSoftReset[5] = {5, 0, 1, 0, 1};
305 |     for (int attempt = 0; attempt < 5; ++attempt) {
306 |       if (::write(ctx->fd, kSoftReset, sizeof(kSoftReset)) == sizeof(kSoftReset)) {
307 |         break;
308 |       }
309 |       std::this_thread::sleep_for(std::chrono::milliseconds(30));
310 |     }
311 |     std::this_thread::sleep_for(std::chrono::milliseconds(300)); // pauza 300 ms na restart układu
312 |     return SH2_OK;
313 |   }
314 | 
315 |   static void halClose(sh2_Hal_t *self) { // Zamyka deskryptor pliku FD (File Descriptor) portu I2C
316 |     auto *ctx = reinterpret_cast<HalContext *>(self);
317 |     if (ctx->fd >= 0) {
318 |       ::close(ctx->fd);
319 |       ctx->fd = -1;
320 |     }
321 |   }
322 | 
323 |   static int halRead(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us) { // Czyta ramkę SHTP z I2C
324 |     auto *ctx = reinterpret_cast<HalContext *>(self);
325 |     if (ctx->fd < 0) {
326 |       return 0;
327 |     }
328 | 
329 |     uint8_t header[4] = {0, 0, 0, 0}; // 4-bajtowy nagłówek SHTP (2 bajty długości + kanał + licznik)
330 |     if (::read(ctx->fd, header, sizeof(header)) != sizeof(header)) {
331 |       return 0;
332 |     }
333 | 
334 |     uint16_t packet_size =
335 |         static_cast<uint16_t>(header[0]) | (static_cast<uint16_t>(header[1]) << 8);
336 |     packet_size &= static_cast<uint16_t>(~0x8000U); // zerowanie bitu kontynuacji (bit 15 = 0x8000)
337 | 
338 |     if (packet_size == 0 || packet_size == 0x7FFF || packet_size > len) { // [1 .. len] bajtów
339 |       return 0;
340 |     }
341 | 
342 |     if (packet_size <= sizeof(header)) {
343 |       std::memcpy(pBuffer, header, packet_size);
344 |     } else {
345 |       if (::read(ctx->fd, pBuffer, packet_size) != static_cast<ssize_t>(packet_size)) {
346 |         return 0;
347 |       }
348 |     }
349 | 
350 |     *t_us = halGetTimeUs(self);
351 |     return static_cast<int>(packet_size);
352 |   }
353 | 
354 |   static int halWrite(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len) { // Wysyła bufor na szynę I2C
355 |     auto *ctx = reinterpret_cast<HalContext *>(self);
356 |     if (ctx->fd < 0) {
357 |       return 0;
358 |     }
359 |     const ssize_t written = ::write(ctx->fd, pBuffer, len);
360 |     return (written < 0) ? 0 : static_cast<int>(written);
361 |   }
362 | 
363 |   // Parametry konfiguracyjne
364 |   std::string i2c_device_;
365 |   uint8_t i2c_address_ = 0x4A;
366 |   std::string frame_id_;
367 |   double rate_hz_ = 50.0;
368 |   bool use_magnetometer_ = false;
369 |   bool use_linear_acceleration_ = true;
370 | 
371 |   // Stan czujnika
372 |   HalContext hal_ctx_{};
373 |   bool sh2_opened_ = false;
374 |   bool reset_requested_ = false;
375 | 
376 |   bool has_gyro_ = false;
377 |   bool has_accel_ = false;
378 |   double gx_ = 0.0, gy_ = 0.0, gz_ = 0.0;
379 |   double ax_ = 0.0, ay_ = 0.0, az_ = 0.0;
380 | 
381 |   // Interfejsy ROS 2
382 |   rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
383 |   rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
384 |   rclcpp::TimerBase::SharedPtr service_timer_;
385 | };
386 | 
387 | }  // namespace rc_autonomy
388 | 
389 | int main(int argc, char **argv) {
390 |   rclcpp::init(argc, argv);
391 |   try {
392 |     auto node = std::make_shared<rc_autonomy::Bno085ImuNode>();
393 |     rclcpp::spin(node);
394 |   } catch (const std::exception &ex) {
395 |     RCLCPP_FATAL(rclcpp::get_logger("bno085_imu_node"), "Fatal error: %s", ex.what());
396 |     rclcpp::shutdown();
397 |     return 1;
398 |   }
399 |   rclcpp::shutdown();
400 |   return 0;
401 | }
```
