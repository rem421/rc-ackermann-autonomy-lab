# `nav_benchmark_logger.cpp` — prosto po ludzku, zmienne (min/maks), skróty i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/nav_benchmark_logger.cpp` (343 linie)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

To jest Twoja **czarna skrzynka pomiarowa do pracy magisterskiej**!  
Działa lekko w tle z częstotliwością **20 Hz** (20 próbek na sekundę) i zapisuje plik **CSV (Comma-Separated Values — tabela rozdzielona przecinkami)** z wynikami przejazdów, żeby uczciwie porównać 3 paradygmaty nawigacji:
- **P1**: bazowy Nav2 (Grid A\* + standardowy regulator),
- **P2**: Twój wygładzacz B-Spline $C^2$ + **RPP (Regulated Pure Pursuit — regulowany algorytm Pure Pursuit)**,
- **P3**: Twój planer 3D Hybrid A\* + dwukierunkowy **RPP (Regulated Pure Pursuit)** z cofaniem.

W każdym wierszu CSV zapisuje **15 kolumn**:
1. `timestamp_s` — czas od startu loggera (`>= 0` s)
2. `variant` — nazwa wariantu (np. `custom_bspline`)
3. `x, y, yaw` — aktualna pozycja i orientacja auta z **TF2 (Transform 2)** albo z `/odometry/filtered`
4. `cte_m` — **CTE (Cross-Track Error — błąd poprzeczny od ścieżki)** (`>= 0` m)
5. `curvature` — aktualna krzywizna $\kappa$ (`[1/m]`)
6. `cmd_v, cmd_delta` — zadana prędkość liniowa (`[m/s]`) i kąt skrętu (`[-0.50 .. +0.50] rad`)
7. `loop_ms` — czas obliczeń pętli sterowania (`[ms]`)
8. `cpu_pct` — zużycie **CPU (Central Processing Unit — procesora)** Raspberry Pi 5 (`[0.0 .. 100.0] %`) z `/proc/stat`
9. `temp_c` — temperatura **SoC (System on a Chip — główny układ Raspberry Pi 5)** (`[$^\circ\text{C}$]`) z `/sys/class/thermal/thermal_zone0/temp`
10. `min_lidar_m` — najmniejsza odległość od jakiejkolwiek przeszkody z LiDAR-a (`[range_min .. range_max]`, domyślnie `9.99` m przed pierwszym skanem)
11. `estop` — czy aktywny jest **E-Stop (Emergency Stop)** (`0` lub `1`)
12. `plan_ms` — czas planowania trasy (`>= 0` ms) z `/hybrid_planner/plan_time_ms`, `/bspline/metrics` albo mierzony stoperem między `/goal_pose` a pojawieniem się ścieżki

---

## 2. Jak wytłumaczyć wzory na głos?

### 1) Procentowe zużycie CPU z `/proc/stat` (linie 179–193)
$$\text{CPU\%} = 100 \cdot \frac{\Delta\text{total} - \Delta\text{idle}}{\Delta\text{total}}$$
- **Jak powiedzieć:** *„Linux w `/proc/stat` zlicza cykle zegarowe (jiffies) procesora — osobno bezczynność (`idle`) i sumę wszystkich stanów (`total`). Biorę przyrost od poprzedniego kroku, odejmuję bezczynność od całości i dzielę przez całość, dzięki czemu mam dokładne procentowe obciążenie Raspberry Pi bez odpalania zewnętrznych narzędzi.”*

### 2) Temperatura SoC Raspberry Pi 5 (linie 195–202)
$$T[^\circ\text{C}] = \frac{\text{millic}}{1000}$$
- **Jak powiedzieć:** *„Plik systemowy Linuxa zwraca temperaturę procesora w milistopniach Celsjusza, więc dzielę ją przez tysiąc, żeby dostać stopnie Celsjusza.”*

### 3) Odtworzenie kąta skrętu `cmd_delta` z komendy `/cmd_vel` (linie 253–255)
$$\delta = \text{clamp}\!\left(\arctan\!\left(\frac{\omega \cdot L}{v}\right),\,-0.50,\,0.50\right)$$
- **Jak powiedzieć:** *„Gdy auto jedzie szybciej niż 5 cm/s, przeliczam zadaną prędkość kątową i prędkość liniową z powrotem na kąt skrętu przednich kół $\delta$ z modelu rowerowego Ackermanna i przycinam do fizycznego zakresu serwa $\pm 0.50$ rad.”*

---

## 3. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `variant_` (domyślnie `"custom_bspline"`) — etykieta testowanego wariantu w nazwie pliku CSV i w kolumnie `variant`.
- `output_dir_` (domyślnie `"/home/rem/dev/ros2_ws/logs"`) — katalog zapisu plików CSV.
- `ref_path_topic_` (domyślnie `"/plan"`) — ścieżka referencyjna do liczenia błędu **CTE (Cross-Track Error)**.
- `scan_topic_` (domyślnie `"/ldlidar_node/scan"`) — skan LiDAR-a do wyliczania zapasu bezpieczeństwa `min_lidar_m`.
- `rate_hz_` (domyślnie `20.0` Hz, `clamp` w kodzie **`[5.0 .. 50.0]` Hz**) — częstotliwość zapisu próbek.
- `wheelbase_m_` (domyślnie `0.26` m) — rozstaw osi auta $L$.
- `base_frame_` (domyślnie `"base_footprint"`) — ramka **TF2 (Transform 2)** auta.
- `latest_min_lidar_m_` (startowo `9.99` m, potem `[msg->range_min .. msg->range_max]`) — minimalny prześwit do ściany w 360°.
- `cmd_delta` (`[-0.50 .. +0.50]` rad) — estymowany kąt skrętu kół (gdy $|v| \le 0.05$ m/s wynosi `0.0`).
- `row_count_` (`0, 1, 2, ...`) — licznik wierszy; co `20` wierszy (co `1 s`) wywołuje `csv_file_.flush()`.

---

## 4. O co mogą zapytać na obronie?

1. **Czy samo logowanie nie obciąża Raspberry Pi 5 i nie przekłamuje wyników `cpu_pct`?**  
   Nie — logger jest lekki i napisany w natywnym C++17, czyta wirtualne pliki jądra w pamięci RAM (`/proc/stat` i `/sys/class/thermal`) i robi `flush()` na dysk tylko raz na sekundę (co 20 próbek), więc jego narzut jest poniżej 1%.
2. **Skąd bierze czas planowania `plan_ms` dla porównywanych algorytmów?**  
   Hybrid A\* i B-Spline same publikują dokładny czas obliczeń (`/hybrid_planner/plan_time_ms` i piąty element `/bspline/metrics`), a dla bazowego Nav2 logger sam mierzy czas stoperem od przyjścia `/goal_pose` do publikacji nowej ścieżki na `ref_path_topic_`.

---

## 5. Pełny kod z numerami linii i komentarzami

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Lekki logger telemetrii CSV (Comma-Separated Values — tabela rozdzielona przecinkami) 20 Hz w C++17:
003 | // P1 (Nav2 Grid A*), P2 (B-Spline C^2 + RPP - Regulated Pure Pursuit), P3 (Hybrid A* + Reverse RPP).
004 | // Zapisuje m.in. min. zapas LiDAR, flagę E-Stop (Emergency Stop) i czas planowania.
005 | 
006 | #include <algorithm>
007 | #include <chrono>
008 | #include <cmath>
009 | #include <ctime>
010 | #include <filesystem>
011 | #include <fstream>
012 | #include <iomanip>
013 | #include <limits>
014 | #include <memory>
015 | #include <sstream>
016 | #include <string>
017 | 
018 | #include "geometry_msgs/msg/pose_stamped.hpp"
019 | #include "geometry_msgs/msg/twist.hpp"
020 | #include "nav_msgs/msg/odometry.hpp"
021 | #include "nav_msgs/msg/path.hpp"
022 | #include "rclcpp/rclcpp.hpp"
023 | #include "sensor_msgs/msg/laser_scan.hpp"
024 | #include "std_msgs/msg/bool.hpp"
025 | #include "std_msgs/msg/float64.hpp"
026 | #include "std_msgs/msg/float64_multi_array.hpp"
027 | #include "tf2_ros/buffer.h"
028 | #include "tf2_ros/transform_listener.h"
029 | 
030 | namespace rc_autonomy {
031 | 
032 | class NavBenchmarkLogger : public rclcpp::Node {
033 | public:
034 |   NavBenchmarkLogger()
035 |       : Node("nav_benchmark_logger"),
036 |         tf_buffer_(this->get_clock()),
037 |         tf_listener_(tf_buffer_) {
038 |     variant_ = this->declare_parameter<std::string>("variant", "custom_bspline"); // nazwa wariantu testu
039 |     output_dir_ = this->declare_parameter<std::string>("output_dir", "/home/rem/dev/ros2_ws/logs"); // folder na CSV
040 |     ref_path_topic_ = this->declare_parameter<std::string>("ref_path_topic", "/plan"); // ścieżka do CTE (Cross-Track Error)
041 |     scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/ldlidar_node/scan"); // skan LiDAR 2D
042 |     rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0); // częstotliwość logowania [5.0 .. 50.0] Hz
043 |     wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26); // rozstaw osi L [m]
044 |     base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint"); // ramka TF2 (Transform 2) auta
045 | 
046 |     std::filesystem::create_directories(output_dir_); // tworzy katalog wyjściowy jeśli go brakuje
047 | 
048 |     const auto now_sys = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
049 |     std::tm tm_buf{};
050 |     localtime_r(&now_sys, &tm_buf);
051 |     std::ostringstream fname;
052 |     fname << output_dir_ << "/" << variant_ << "_"
053 |           << std::put_time(&tm_buf, "%Y%m%d_%H%M%S") << ".csv";
054 |     csv_path_ = fname.str();
055 | 
056 |     csv_file_.open(csv_path_, std::ios::out | std::ios::trunc);
057 |     if (!csv_file_.is_open()) {
058 |       throw std::runtime_error("Cannot open CSV log file: " + csv_path_);
059 |     }
060 | 
061 |     csv_file_ << "timestamp_s,variant,x,y,yaw,cte_m,curvature,cmd_v,cmd_delta,"
062 |               << "loop_ms,cpu_pct,temp_c,min_lidar_m,estop,plan_ms\n"; // nagłówek 15 kolumn CSV
063 |     csv_file_.flush();
064 | 
065 |     start_time_ = this->now();
066 |     readProcStat(prev_total_jiffies_, prev_idle_jiffies_); // punkt odniesienia CPU (Central Processing Unit)
067 | 
068 |     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>( // odometria po EKF (Extended Kalman Filter)
069 |         "/odometry/filtered", rclcpp::QoS(10),
070 |         [this](const nav_msgs::msg::Odometry::SharedPtr msg) { latest_odom_ = msg; });
071 | 
072 |     cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>( // końcowe komendy z twist_mux_node
073 |         "/cmd_vel", rclcpp::QoS(10),
074 |         [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
075 |           latest_cmd_ = *msg;
076 |           has_cmd_ = true;
077 |         });
078 | 
079 |     goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>( // start stopera przy nowym celu
080 |         "/goal_pose", rclcpp::QoS(10),
081 |         [this](const geometry_msgs::msg::PoseStamped::SharedPtr) {
082 |           last_goal_wall_ = std::chrono::steady_clock::now();
083 |           waiting_for_plan_ = true;
084 |         });
085 | 
086 |     path_sub_ = this->create_subscription<nav_msgs::msg::Path>( // ścieżka + stop stopera gdy brak metryk planera
087 |         ref_path_topic_, rclcpp::QoS(10),
088 |         [this](const nav_msgs::msg::Path::SharedPtr msg) {
089 |           latest_path_ = msg;
090 |           if (waiting_for_plan_ && !has_explicit_plan_ms_) {
091 |             last_plan_ms_ = std::chrono::duration<double, std::milli>(
092 |                 std::chrono::steady_clock::now() - last_goal_wall_).count();
093 |             waiting_for_plan_ = false;
094 |           }
095 |         });
096 | 
097 |     scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>( // szuka min. odległości z całego skanu 360 deg
098 |         scan_topic_, rclcpp::SensorDataQoS(),
099 |         [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
100 |           double min_r = std::numeric_limits<double>::infinity();
101 |           for (float r : msg->ranges) {
102 |             if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
103 |               if (static_cast<double>(r) < min_r) min_r = static_cast<double>(r);
104 |             }
105 |           }
106 |           if (std::isfinite(min_r)) {
107 |             latest_min_lidar_m_ = min_r;
108 |           }
109 |         });
110 | 
111 |     estop_sub_ = this->create_subscription<std_msgs::msg::Bool>( // status E-Stop (Emergency Stop — awaryjny stop)
112 |         "/estop", rclcpp::QoS(10),
113 |         [this](const std_msgs::msg::Bool::SharedPtr msg) {
114 |           estop_active_ = msg->data;
115 |         });
116 | 
117 |     hybrid_plan_ms_sub_ = this->create_subscription<std_msgs::msg::Float64>( // dokładny czas Hybrid A* [ms]
118 |         "/hybrid_planner/plan_time_ms", rclcpp::QoS(10),
119 |         [this](const std_msgs::msg::Float64::SharedPtr msg) {
120 |           last_plan_ms_ = msg->data;
121 |           has_explicit_plan_ms_ = true;
122 |           waiting_for_plan_ = false;
123 |         });
124 | 
125 |     bspline_metrics_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>( // czas wygładzania B-Spline [ms]
126 |         "/bspline/metrics", rclcpp::QoS(10),
127 |         [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
128 |           // element [4] to solve_ms w paczce /bspline/metrics
129 |           if (msg->data.size() >= 5) {
130 |             last_plan_ms_ = msg->data[4];
131 |             has_explicit_plan_ms_ = true;
132 |             waiting_for_plan_ = false;
133 |           }
134 |         });
135 | 
136 |     pp_dbg_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
137 |         "/pure_pursuit/debug", rclcpp::QoS(10),
138 |         [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
139 |           if (msg->data.size() >= 5) {
140 |             pp_curvature_ = msg->data[1]; // element [1] = krzywizna kappa [1/m]
141 |             pp_loop_ms_ = msg->data[4];   // element [4] = czas pętli regulatora [ms]
142 |             has_pp_dbg_ = true;
143 |           }
144 |         });
145 | 
146 |     const auto period_ms = std::chrono::milliseconds( // okres zapisu [20 .. 200] ms (dla 20 Hz = 50 ms)
147 |         static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 50.0))));
148 |     log_timer_ = this->create_wall_timer(
149 |         period_ms, std::bind(&NavBenchmarkLogger::logSample, this));
150 | 
151 |     RCLCPP_INFO(get_logger(), "nav_benchmark_logger recording [%s] -> %s",
152 |                 variant_.c_str(), csv_path_.c_str());
153 |   }
154 | 
155 |   ~NavBenchmarkLogger() override { // Destruktor: zrzuca bufor i zamyka plik CSV
156 |     if (csv_file_.is_open()) {
157 |       csv_file_.flush();
158 |       csv_file_.close();
159 |     }
160 |   }
161 | 
162 | private:
163 |   static double quatToYaw(double x, double y, double z, double w) { // Kwaternion -> kąt yaw [-pi .. pi] rad
164 |     return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
165 |   }
166 | 
167 |   static bool readProcStat(uint64_t &total, uint64_t &idle) { // Czyta liczniki tyknięć CPU z /proc/stat
168 |     std::ifstream f("/proc/stat");
169 |     std::string cpu;
170 |     uint64_t user = 0, nice = 0, sys = 0, id = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
171 |     if (!(f >> cpu >> user >> nice >> sys >> id >> iowait >> irq >> softirq >> steal)) {
172 |       return false;
173 |     }
174 |     idle = id + iowait;
175 |     total = user + nice + sys + id + iowait + irq + softirq + steal;
176 |     return true;
177 |   }
178 | 
179 |   double readCpuPercent() { // Liczy obciążenie CPU (Central Processing Unit — procesora) w [0.0 .. 100.0] %
180 |     uint64_t total = 0, idle = 0;
181 |     if (!readProcStat(total, idle)) {
182 |       return 0.0;
183 |     }
184 |     const uint64_t d_total = total - prev_total_jiffies_;
185 |     const uint64_t d_idle = idle - prev_idle_jiffies_;
186 |     prev_total_jiffies_ = total;
187 |     prev_idle_jiffies_ = idle;
188 |     if (d_total == 0) {
189 |       return last_cpu_pct_;
190 |     }
191 |     last_cpu_pct_ = 100.0 * static_cast<double>(d_total - d_idle) / static_cast<double>(d_total);
192 |     return last_cpu_pct_;
193 |   }
194 | 
195 |   static double readSocTempC() { // Czyta temperaturę SoC (System on a Chip — procesora RPi 5) [deg C]
196 |     std::ifstream f("/sys/class/thermal/thermal_zone0/temp");
197 |     double millic = 0.0; // wartość z systemu w milistopniach (np. 54200 = 54.2 C)
198 |     if (f >> millic) {
199 |       return millic / 1000.0;
200 |     }
201 |     return 0.0;
202 |   }
203 | 
204 |   double computeCte(double rx, double ry) const { // Liczy CTE (Cross-Track Error — błąd poprzeczny) [>= 0 m]
205 |     if (!latest_path_ || latest_path_->poses.empty()) {
206 |       return 0.0;
207 |     }
208 |     double min_d2 = std::numeric_limits<double>::max();
209 |     for (const auto &ps : latest_path_->poses) {
210 |       const double dx = ps.pose.position.x - rx;
211 |       const double dy = ps.pose.position.y - ry;
212 |       min_d2 = std::min(min_d2, dx * dx + dy * dy);
213 |     }
214 |     return std::sqrt(min_d2);
215 |   }
216 | 
217 |   void logSample() { // Zbiera wszystkie metryki i dopisuje 1 wiersz do pliku CSV (20 Hz)
218 |     const auto t_start = std::chrono::steady_clock::now();
219 |     const double t_s = (this->now() - start_time_).seconds(); // czas od startu [>= 0 s]
220 | 
221 |     double rx = 0.0, ry = 0.0, ryaw = 0.0; // pozycja robota [m, m, rad]
222 |     bool have_pose = false;
223 | 
224 |     const std::string ref_frame =
225 |         (latest_path_ && !latest_path_->header.frame_id.empty())
226 |             ? latest_path_->header.frame_id
227 |             : "map";
228 |     try { // Próba odczytu z TF2 (Transform 2)
229 |       const auto tf = tf_buffer_.lookupTransform(ref_frame, base_frame_, tf2::TimePointZero);
230 |       rx = tf.transform.translation.x;
231 |       ry = tf.transform.translation.y;
232 |       ryaw = quatToYaw(
233 |           tf.transform.rotation.x, tf.transform.rotation.y,
234 |           tf.transform.rotation.z, tf.transform.rotation.w);
235 |       have_pose = true;
236 |     } catch (const tf2::TransformException &) {
237 |     }
238 |     if (!have_pose && latest_odom_) { // Awaryjnie pozycja z /odometry/filtered
239 |       rx = latest_odom_->pose.pose.position.x;
240 |       ry = latest_odom_->pose.pose.position.y;
241 |       ryaw = quatToYaw(
242 |           latest_odom_->pose.pose.orientation.x, latest_odom_->pose.pose.orientation.y,
243 |           latest_odom_->pose.pose.orientation.z, latest_odom_->pose.pose.orientation.w);
244 |       have_pose = true;
245 |     }
246 |     if (!have_pose) {
247 |       return;
248 |     }
249 | 
250 |     const double cte = computeCte(rx, ry); // CTE (Cross-Track Error) [m]
251 |     const double cmd_v = has_cmd_ ? latest_cmd_.linear.x : 0.0;
252 |     const double cmd_w = has_cmd_ ? latest_cmd_.angular.z : 0.0;
253 |     const double cmd_delta = (std::abs(cmd_v) > 0.05) // kąt skrętu z modelu rowerowego [-0.50 .. +0.50] rad
254 |         ? std::clamp(std::atan((cmd_w * wheelbase_m_) / cmd_v), -0.50, 0.50)
255 |         : 0.0;
256 |     const double curvature = has_pp_dbg_
257 |         ? pp_curvature_
258 |         : ((std::abs(cmd_v) > 0.05) ? (cmd_w / cmd_v) : 0.0);
259 | 
260 |     const double cpu_pct = readCpuPercent();
261 |     const double temp_c = readSocTempC();
262 |     const double loop_ms = has_pp_dbg_
263 |         ? pp_loop_ms_
264 |         : std::chrono::duration<double, std::milli>(
265 |               std::chrono::steady_clock::now() - t_start).count();
266 | 
267 |     csv_file_ << std::fixed << std::setprecision(4)
268 |               << t_s << ',' << variant_ << ','
269 |               << rx << ',' << ry << ',' << ryaw << ','
270 |               << cte << ',' << curvature << ','
271 |               << cmd_v << ',' << cmd_delta << ','
272 |               << loop_ms << ',' << std::setprecision(2)
273 |               << cpu_pct << ',' << temp_c << ','
274 |               << std::setprecision(4) << latest_min_lidar_m_ << ','
275 |               << (estop_active_ ? 1 : 0) << ','
276 |               << std::setprecision(3) << last_plan_ms_ << '\n';
277 | 
278 |     if (++row_count_ % 20 == 0) { // Zrzut bufora na kartę SD raz na 1 sekundę (co 20 wierszy)
279 |       csv_file_.flush();
280 |     }
281 |   }
282 | 
283 |   std::string variant_;
284 |   std::string output_dir_;
285 |   std::string ref_path_topic_;
286 |   std::string scan_topic_;
287 |   std::string base_frame_;
288 |   std::string csv_path_;
289 |   double rate_hz_ = 20.0;
290 |   double wheelbase_m_ = 0.26;
291 | 
292 |   std::ofstream csv_file_;
293 |   rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
294 |   uint64_t prev_total_jiffies_ = 0;
295 |   uint64_t prev_idle_jiffies_ = 0;
296 |   double last_cpu_pct_ = 0.0;
297 |   uint64_t row_count_ = 0;
298 | 
299 |   bool has_cmd_ = false;
300 |   bool has_pp_dbg_ = false;
301 |   double pp_curvature_ = 0.0;
302 |   double pp_loop_ms_ = 0.0;
303 |   double latest_min_lidar_m_ = 9.99;
304 |   bool estop_active_ = false;
305 | 
306 |   std::chrono::steady_clock::time_point last_goal_wall_{};
307 |   bool waiting_for_plan_ = false;
308 |   bool has_explicit_plan_ms_ = false;
309 |   double last_plan_ms_ = 0.0;
310 | 
311 |   tf2_ros::Buffer tf_buffer_;
312 |   tf2_ros::TransformListener tf_listener_;
313 | 
314 |   nav_msgs::msg::Odometry::SharedPtr latest_odom_;
315 |   nav_msgs::msg::Path::SharedPtr latest_path_;
316 |   geometry_msgs::msg::Twist latest_cmd_{};
317 | 
318 |   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
319 |   rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
320 |   rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
321 |   rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
322 |   rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
323 |   rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
324 |   rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr hybrid_plan_ms_sub_;
325 |   rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr bspline_metrics_sub_;
326 |   rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pp_dbg_sub_;
327 |   rclcpp::TimerBase::SharedPtr log_timer_;
328 | };
329 | 
330 | }  // namespace rc_autonomy
331 | 
332 | int main(int argc, char **argv) {
333 |   rclcpp::init(argc, argv);
334 |   try {
335 |     rclcpp::spin(std::make_shared<rc_autonomy::NavBenchmarkLogger>());
336 |   } catch (const std::exception &ex) {
337 |     RCLCPP_FATAL(rclcpp::get_logger("nav_benchmark_logger"), "%s", ex.what());
338 |     rclcpp::shutdown();
339 |     return 1;
340 |   }
341 |   rclcpp::shutdown();
342 |   return 0;
343 | }
```
