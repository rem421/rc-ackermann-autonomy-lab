# `pure_pursuit_node.cpp` — prosto po ludzku, wzory na głos, zmienne (min/maks) i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/pure_pursuit_node.cpp` (508 linii)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

Ten węzeł (`PurePursuitNode`) to **regulator RPP (Regulated Pure Pursuit — regulowany algorytm Pure Pursuit)** dla modelu RC 1:10 z geometrią Ackermanna. Działa jak kierowca patrzący na punkt przed maską: co **50 ms (`20 Hz`)** bierze ścieżkę (`/smoothed_plan` albo `/hybrid_plan`) i zamienia ją na komendę jazdy (`/cmd_vel_nav`).

Co wyróżnia ten regulator:
1. **Obsługa cofania (`GearSegment`)** — gdy `allow_reversing_ = true` (dla Hybrid A\*), tnie ścieżkę na odcinki przód/tył na podstawie `pose.position.z` (`+0.02` przód, `-0.02` tył), a na punkcie zmiany biegu (cusp) zatrzymuje auto na **0.5 s** (`10` cykli po `50 ms`), zanim wrzuci drugi bieg.
2. **Adaptacyjny punkt patrzenia w przód (`lookahead` $L_d(v)$)** — im szybciej jedziesz, tym dalej patrzysz przed auto (`0.48..0.80 m`), z płynną interpolacją liniową między punktami ścieżki.
3. **Wygładzanie kierownicy** — kąt skrętu $\delta$ jest najpierw tłumiony prędkością kątową z żyroskopu (`wz`), żeby nie wężykował na prostej, potem przechodzi przez filtr **EMA (Exponential Moving Average — wykładnicza średnia krocząca)** i ogranicznik szybkości serwa (`2.0 rad/s`).
4. **Fizyczne hamowanie w zakrętach** — prędkość jest automatycznie ograniczana z przyspieszenia dośrodkowego $v^2 |\kappa| \le 0.46\text{ m/s}^2$, więc auto przyspiesza na prostych i zwalnia w ostrym łuku.
5. **Kierunkowy E-Stop (Emergency Stop — awaryjne zatrzymanie) z LiDAR-a** (`onScan()`) — pilnuje stożka $\pm 20^\circ$ z przodu przy jeździe w przód (`0.28 m`) albo z tyłu przy cofaniu (`0.22 m`).

---

## 2. Jak wytłumaczyć wzory na głos?

### 1) Krzywizna i kąt skrętu Pure Pursuit (linie 371, 379)
$$\kappa = \frac{2 \cdot y_{\text{local}}}{L_d^2}, \qquad \delta = \arctan(\kappa \cdot L)$$
- **Jak powiedzieć:** *„Biorę punkt lookahead w układzie auta: $x_{\text{local}}$ to ile metrów do przodu, a $y_{\text{local}}$ to ile w bok. Wzór $2 y_{\text{local}} / L_d^2$ wylicza krzywiznę okręgu $\kappa$, który przechodzi przez auto i ten punkt, a z arcus tangensa $\arctan(\kappa \cdot L)$ dostaję gotowy kąt skrętu przednich kół $\delta$.”*

### 2) Tłumienie żyroskopowe na prostej (linie 385–387)
$$\delta_{\text{damp}} = \text{clamp}\!\left(-k_{\text{damp}} \cdot w_{\text{straight}} \cdot \omega_z,\,-0.20,\,0.20\right)$$
- **Jak powiedzieć:** *„Na prostej drobne opóźnienia serwa potrafią wywołać myszkowanie prawo–lewo. Dlatego jeśli żyroskop z EKF-a wykrywa obrót $\omega_z$, dokładam lekką kontrę proporcjonalną do tego obrotu — mocno na prostej, a słabiej w pełnym zakręcie, żeby nie zamulić skrętu.”*

### 3) Filtr wygładzający EMA (Exponential Moving Average — średnia wykładnicza, linia 395)
$$\delta_{\text{filt}} = \alpha \cdot \delta_{\text{raw}} + (1 - \alpha) \cdot \delta_{\text{prev}}$$
- **Jak powiedzieć:** *„Bierzemy 65% nowego skrętu i 35% poprzedniego ($\alpha = 0.65$), a dodatkowo tniemy zmianę na jeden krok do maksymalnej prędkości serwa (`2.0 rad/s`). Dzięki temu serwo chodzi płynnie i bez szarpnięć.”*

### 4) Fizyczne hamowanie w zakrętach (linie 405–408)
$$v^2 \cdot |\kappa| \le 0.46 \implies v_{\text{desired}} = \sqrt{\frac{0.46}{|\kappa|}}$$
- **Jak powiedzieć:** *„Z klasycznej fizyki przyspieszenie boczne na łuku to $v^2 / R$, czyli $v^2 \cdot |\kappa|$. Na hali ograniczyłem je do $0.46\text{ m/s}^2$, więc przed każdym ostrym zakrętem regulator sam płynnie schodzi aż do `0.25 m/s`, a na prostej wraca do `0.65 m/s`.”*

---

## 3. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `path_topic_` (`"/smoothed_plan"`), `scan_topic_` (`"/ldlidar_node/scan"`), `odom_topic_` (`"/odometry/filtered"`), `cmd_topic_` (`"/cmd_vel_nav"`), `base_frame_` (`"base_footprint"`).
- `rate_hz_` (`20.0` Hz, `clamp` **`[5.0 .. 50.0]` Hz**) — częstotliwość pętli sterowania (`dt = 0.05 s`).
- `wheelbase_m_` (`0.26` m) — rozstaw osi $L$.
- `lookahead_dist_m_` (`0.48` m), `lookahead_vel_gain_` (`0.45` s), `lookahead_max_m_` (`0.80` m) — dystans patrzenia w przód **`[0.48 .. 0.80]` m** (na wstecznym max `0.42 m`, twarde min `ld_eff >= 0.15 m`).
- `max_steer_rad_` (`0.50` rad $\approx 28.6^\circ$) — limit skrętu kół: `delta` w **`[-0.50 .. +0.50]` rad**.
- `max_steer_rate_rad_s_` (`2.00` rad/s przód, `2.8` rad/s tył) — maksymalna szybkość obrotu serwa.
- `steer_ema_alpha_` (`0.65`, zakres `(0 .. 1]`) — współczynnik filtru **EMA (Exponential Moving Average)**.
- `yaw_damping_gain_` (`0.22`) — wzmocnienie tłumienia żyroskopowego (poprawka `damp` w **`[-0.20 .. +0.20]` rad**).
- `max_accel_mps2_` (`1.4` m/s²) — limit przyspieszenia/hamowania (`max_dv = 0.07 m/s` na krok `50 ms`).
- `v_min_mps_` (`0.25` m/s), `v_max_mps_` (`0.65` m/s) — zakres prędkości do przodu **`[0.25 .. 0.65]` m/s**.
- `v_reverse_mps_` (`0.35` m/s) — jazda na wstecznym w **`[-0.35 .. -0.22]` m/s** (wolniej na skręcie).
- `goal_tolerance_m_` (`0.22` m) — promień zaliczenia celu końcowego.
- `cusp_tolerance_m_` (`0.10` m) — promień zmiany biegu (lub `<= 0.22 m` jeśli minięty wzdłużnie `cusp_along <= 0.02`).
- `allow_reversing_` (`false` domyślnie, `true` dla Hybrid A\*) — włącza obsługę segmentów przód/tył.
- `estop_half_angle_rad_` (`20 deg` $\approx 0.349$ rad), `estop_distance_m_` (`0.28` m przód / `0.22` m tył, min `0.18` m), `estop_min_beams_` (`4` wiązki) — stożek bezpieczeństwa **E-Stop (Emergency Stop)** z LiDAR-a.
- `cte_m` (`>= 0` m) — **CTE (Cross-Track Error — błąd poprzeczny od ścieżki)**.

---

## 4. O co mogą zapytać na obronie?

1. **Co się stanie, gdy na ciasnym manewrze z Hybrid A\* trzeba zmienić bieg z przodu na tył?**  
   Gdy auto dojedzie na `0.10 m` do punktu zwrotu (`cusp`), regulator włącza przerwę `shift_pause_ticks_ = 10` (`0.5 s` postoju na zerowej prędkości), żeby nie spalić **ESC (Electronic Speed Controller)** i przekładni gwałtownym rzuceniem na wsteczny w ruchu, i dopiero potem jedzie następny segment.
2. **Dlaczego E-Stop w `onScan()` sprawdza tylko stożek $\pm 20^\circ$, a nie pełne $360^\circ$?**  
   Bo przy jeździe blisko ściany bok auta może mijać przeszkodę w odległości 20 cm — pełne $360^\circ$ zatrzymywałoby auto zupełnie niepotrzebnie. Patrzenie tylko w stożek $\pm 20^\circ$ w aktualnym kierunku jazdy (przód dla `dir=+1`, tył dla `dir=-1`) chroni przed zderzeniem czołowym i przy cofaniu, bez fałszywych alarmów z boków.

---

## 5. Pełny kod z numerami linii i komentarzami (1:1 z oryginałem)

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Własny regulator RPP (Regulated Pure Pursuit — regulowany Pure Pursuit) w C++17 dla auta RC 1:10 Ackermanna
003 | // z adaptacyjną prędkością na zakrętach, opcjonalną jazdą przód/tył (segmenty z Hybrid A*)
004 | // i kierunkowym E-Stopem (Emergency Stop — awaryjne zatrzymanie) z LiDAR-a 2D.
005 | 
006 | #include <algorithm>
007 | #include <chrono>
008 | #include <cmath>
009 | #include <limits>
010 | #include <memory>
011 | #include <string>
012 | #include <utility>
013 | #include <vector>
014 | 
015 | #include "geometry_msgs/msg/point_stamped.hpp"
016 | #include "geometry_msgs/msg/twist.hpp"
017 | #include "nav_msgs/msg/odometry.hpp"
018 | #include "nav_msgs/msg/path.hpp"
019 | #include "rclcpp/rclcpp.hpp"
020 | #include "sensor_msgs/msg/laser_scan.hpp"
021 | #include "std_msgs/msg/bool.hpp"
022 | #include "std_msgs/msg/float64_multi_array.hpp"
023 | #include "tf2_ros/buffer.h"
024 | #include "tf2_ros/transform_listener.h"
025 | 
026 | namespace rc_autonomy {
027 | 
028 | class PurePursuitNode : public rclcpp::Node {
029 | public:
030 |   PurePursuitNode()
031 |       : Node("pure_pursuit_node"),
032 |         tf_buffer_(this->get_clock()),
033 |         tf_listener_(tf_buffer_) {
034 |     path_topic_ = this->declare_parameter<std::string>("path_topic", "/smoothed_plan"); // ścieżka z B-Spline lub Hybrid A*
035 |     scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/ldlidar_node/scan"); // skan LiDAR 2D
036 |     odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odometry/filtered"); // odometria z EKF (Extended Kalman Filter)
037 |     cmd_topic_ = this->declare_parameter<std::string>("cmd_topic", "/cmd_vel_nav"); // wyjście do twist_mux_node
038 |     base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint"); // ramka TF2 (Transform 2) auta
039 | 
040 |     rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0); // częstotliwość sterowania [5.0 .. 50.0] Hz
041 |     wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26); // rozstaw osi L [m]
042 |     lookahead_dist_m_ = this->declare_parameter<double>("lookahead_dist_m", 0.48); // bazowy dystans patrzenia Ld [m]
043 |     lookahead_vel_gain_ = this->declare_parameter<double>("lookahead_vel_gain", 0.45); // wydłużenie Ld wraz z prędkością [s]
044 |     lookahead_max_m_ = this->declare_parameter<double>("lookahead_max_m", 0.80); // maks. Ld przód [m] (tył: 0.42 m)
045 |     max_steer_rad_ = this->declare_parameter<double>("max_steer_rad", 0.50); // limit skrętu kół [-0.50 .. +0.50] rad
046 |     max_steer_rate_rad_s_ = this->declare_parameter<double>("max_steer_rate_rad_s", 2.00); // maks. prędkość serwa [rad/s]
047 |     steer_ema_alpha_ = this->declare_parameter<double>("steer_ema_alpha", 0.65); // współczynnik EMA (Exponential Moving Average) (0..1]
048 |     yaw_damping_gain_ = this->declare_parameter<double>("yaw_damping_gain", 0.22); // wzmocnienie tłumienia żyroskopem [-0.20..+0.20] rad
049 |     max_accel_mps2_ = this->declare_parameter<double>("max_accel_mps2", 1.4); // maks. przyspieszenie/hamowanie [m/s^2]
050 |     v_min_mps_ = this->declare_parameter<double>("v_min_mps", 0.25); // min. prędkość przód [m/s]
051 |     v_max_mps_ = this->declare_parameter<double>("v_max_mps", 0.65); // maks. prędkość przód [m/s]
052 |     v_reverse_mps_ = this->declare_parameter<double>("v_reverse_mps", 0.35); // maks. prędkość tył [-0.35 .. -0.22 m/s]
053 |     goal_tolerance_m_ = this->declare_parameter<double>("goal_tolerance_m", 0.22); // promień zaliczenia celu [m]
054 |     cusp_tolerance_m_ = this->declare_parameter<double>("cusp_tolerance_m", 0.10); // promień punktu zmiany biegu [m]
055 |     allow_reversing_ = this->declare_parameter<bool>("allow_reversing", false); // true dla Hybrid A* (obsługa Z < 0)
056 | 
057 |     // Directional LiDAR E-Stop cone parameters (+/-20 deg in direction of travel)
058 |     estop_half_angle_rad_ = this->declare_parameter<double>("estop_half_angle_deg", 20.0) * M_PI / 180.0; // +/- 0.349 rad
059 |     estop_distance_m_ = this->declare_parameter<double>("estop_distance_m", 0.28); // próg przód 0.28m (tył >= 0.18m)
060 |     estop_min_beams_ = this->declare_parameter<int>("estop_min_beams", 4); // min. 4 kolejne wiązki w przeszkodzie
061 |     enable_lidar_estop_ = this->declare_parameter<bool>("enable_lidar_estop", true); // włączenie strażnika LiDAR
062 | 
063 |     path_sub_ = this->create_subscription<nav_msgs::msg::Path>( // QoS (Quality of Service — jakość transmisji) kolejka 10
064 |         path_topic_, rclcpp::QoS(10),
065 |         [this](const nav_msgs::msg::Path::SharedPtr msg) {
066 |           active_path_ = msg;
067 |           goal_reached_ = false;
068 |           buildGearSegments(*msg); // tnie ścieżkę na segmenty przód/tył
069 |           RCLCPP_INFO(
070 |               get_logger(),
071 |               "Received new trajectory (%zu waypoints, %zu gear segment(s), frame='%s')",
072 |               msg->poses.size(), segments_.size(), msg->header.frame_id.c_str());
073 |         });
074 | 
075 |     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
076 |         odom_topic_, rclcpp::QoS(10),
077 |         [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
078 |           latest_odom_ = msg;
079 |         });
080 | 
081 |     scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>( // SensorDataQoS (BestEffort) z LiDAR-a
082 |         scan_topic_, rclcpp::SensorDataQoS(),
083 |         std::bind(&PurePursuitNode::onScan, this, std::placeholders::_1));
084 | 
085 |     reset_estop_sub_ = this->create_subscription<std_msgs::msg::Bool>( // ręczne zdjęcie E-Stopu przez operatora
086 |         "/reset_estop", rclcpp::QoS(10),
087 |         [this](const std_msgs::msg::Bool::SharedPtr msg) {
088 |           if (msg->data && lidar_estop_latched_) {
089 |             lidar_estop_latched_ = false;
090 |             std_msgs::msg::Bool release;
091 |             release.data = false;
092 |             estop_pub_->publish(release);
093 |             RCLCPP_WARN(get_logger(), "LiDAR E-Stop reset by operator.");
094 |           }
095 |         });
096 | 
097 |     cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, rclcpp::QoS(10));
098 |     estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/estop", rclcpp::QoS(10));
099 |     lookahead_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>( // punkt do podglądu w RViz (ROS Visualization)
100 |         "/pure_pursuit/lookahead_point", rclcpp::QoS(10));
101 |     debug_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>( // wektor debugowy dla loggera CSV
102 |         "/pure_pursuit/debug", rclcpp::QoS(10));
103 | 
104 |     const auto period_ms = std::chrono::milliseconds( // okres pętli [20 .. 200] ms (dla 20 Hz = 50 ms)
105 |         static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 50.0))));
106 |     control_timer_ = this->create_wall_timer(
107 |         period_ms, std::bind(&PurePursuitNode::controlLoop, this));
108 | 
109 |     RCLCPP_INFO(
110 |         get_logger(),
111 |         "pure_pursuit_node ready at %.1f Hz (Ld=%.2fm, v=[%.2f..%.2f]m/s, rev=%s, E-Stop<%.2fm)",
112 |         rate_hz_, lookahead_dist_m_, v_min_mps_, v_max_mps_,
113 |         allow_reversing_ ? "ON" : "OFF", estop_distance_m_);
114 |   }
115 | 
116 | private:
117 |   struct GearSegment { // Odcinek trasy o jednym kierunku jazdy (+1 przód / -1 tył)
118 |     size_t start_idx = 0; // indeks pierwszego punktu segmentu [0 .. N-1]
119 |     size_t end_idx = 0; // indeks ostatniego punktu segmentu (włącznie)
120 |     int dir = 1;        // +1 przód, -1 tył
121 |   };
122 | 
123 |   static double quatToYaw(double x, double y, double z, double w) { // Kwaternion -> kąt yaw [-pi .. pi] rad
124 |     return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
125 |   }
126 | 
127 |   static double wrapAngle(double a) { // Zawija kąt do [-pi, pi]
128 |     while (a > M_PI) a -= 2.0 * M_PI;
129 |     while (a < -M_PI) a += 2.0 * M_PI;
130 |     return a;
131 |   }
132 | 
133 |   void buildGearSegments(const nav_msgs::msg::Path &path) { // Tnie trasę na segmenty przód/tył wg Z < -0.005
134 |     segments_.clear();
135 |     active_seg_idx_ = 0;
136 |     shift_pause_ticks_ = 0;
137 |     if (path.poses.size() < 2) {
138 |       current_dir_ = 1;
139 |       return;
140 |     }
141 | 
142 |     if (!allow_reversing_) { // gdy cofanie wyłączone -> cała trasa jako jeden segment przodem
143 |       segments_.push_back({0, path.poses.size() - 1, 1});
144 |       current_dir_ = 1;
145 |       return;
146 |     }
147 | 
148 |     auto poseDir = [](const geometry_msgs::msg::PoseStamped &ps) { // Z < -0.005 oznacza bieg wsteczny (-1)
149 |       return (ps.pose.position.z < -0.005) ? -1 : 1;
150 |     };
151 | 
152 |     size_t seg_start = 0; // indeks startu aktualnego segmentu
153 |     int seg_dir = poseDir(path.poses[0]); // +1 przód lub -1 tył
154 |     for (size_t i = 1; i < path.poses.size(); ++i) {
155 |       const int d = poseDir(path.poses[i]);
156 |       if (d != seg_dir) {
157 |         segments_.push_back({seg_start, i - 1, seg_dir});
158 |         seg_start = i;
159 |         seg_dir = d;
160 |       }
161 |     }
162 |     segments_.push_back({seg_start, path.poses.size() - 1, seg_dir});
163 |     current_dir_ = segments_[0].dir;
164 |   }
165 | 
166 |   void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) { // Kierunkowy E-Stop (Emergency Stop) z LiDAR-a
167 |     if (!enable_lidar_estop_ || lidar_estop_latched_) {
168 |       return;
169 |     }
170 |     // Only guard when actively following a path
171 |     if (!active_path_ || goal_reached_) { // pilnujemy przeszkód tylko podczas aktywnej jazdy
172 |       return;
173 |     }
174 | 
175 |     // Check front cone (0 rad) when moving forward, rear cone (pi rad) when reversing
176 |     const double center_angle = (current_dir_ >= 0) ? 0.0 : M_PI;
177 |     // Tylny nawis jest krótszy od przedniego zderzaka -> 0.28 m przód, 0.22 m tył (min 0.18 m)
178 |     const double guard_dist = (current_dir_ >= 0)
179 |         ? estop_distance_m_
180 |         : std::max(0.18, estop_distance_m_ - 0.06);
181 | 
182 |     int consecutive_hits = 0; // ile kolejnych wiązek trafiło bliżej niż guard_dist [0 .. 4+]
183 |     for (size_t i = 0; i < msg->ranges.size(); ++i) {
184 |       const double angle = wrapAngle(
185 |           static_cast<double>(msg->angle_min) +
186 |           static_cast<double>(i) * static_cast<double>(msg->angle_increment));
187 |       const double rel = wrapAngle(angle - center_angle);
188 |       if (std::abs(rel) > estop_half_angle_rad_) { // poza stożkiem +/-20 deg -> resetuj licznik
189 |         consecutive_hits = 0;
190 |         continue;
191 |       }
192 |       const float r = msg->ranges[i]; // odległość zmierzona przez wiązkę [m]
193 |       if (std::isfinite(r) && r >= msg->range_min && r <= guard_dist) {
194 |         if (++consecutive_hits >= estop_min_beams_) { // >= 4 kolejne wiązki blisko -> zatrzaskuje E-Stop
195 |           lidar_estop_latched_ = true;
196 |           std_msgs::msg::Bool estop_msg;
197 |           estop_msg.data = true;
198 |           estop_pub_->publish(estop_msg);
199 |           RCLCPP_ERROR(
200 |               get_logger(),
201 |               "LIDAR E-STOP TRIGGERED (%s cone)! %d beams < %.2f m.",
202 |               (current_dir_ >= 0) ? "FRONT" : "REAR", consecutive_hits, guard_dist);
203 |           return;
204 |         }
205 |       } else {
206 |         consecutive_hits = 0;
207 |       }
208 |     }
209 |   }
210 | 
211 |   bool getRobotPose(const std::string &target_frame, double &rx, double &ry, double &ryaw) { // TF2 (Transform 2) lub EKF
212 |     if (!target_frame.empty()) {
213 |       try {
214 |         const auto tf = tf_buffer_.lookupTransform(target_frame, base_frame_, tf2::TimePointZero);
215 |         rx = tf.transform.translation.x;
216 |         ry = tf.transform.translation.y;
217 |         ryaw = quatToYaw(
218 |             tf.transform.rotation.x, tf.transform.rotation.y,
219 |             tf.transform.rotation.z, tf.transform.rotation.w);
220 |         return true;
221 |       } catch (const tf2::TransformException &) {
222 |       }
223 |     }
224 |     if (latest_odom_) { // awaryjnie z /odometry/filtered po EKF (Extended Kalman Filter — Rozszerzony Filtr Kalmana)
225 |       rx = latest_odom_->pose.pose.position.x;
226 |       ry = latest_odom_->pose.pose.position.y;
227 |       ryaw = quatToYaw(
228 |           latest_odom_->pose.pose.orientation.x, latest_odom_->pose.pose.orientation.y,
229 |           latest_odom_->pose.pose.orientation.z, latest_odom_->pose.pose.orientation.w);
230 |       return true;
231 |     }
232 |     return false;
233 |   }
234 | 
235 |   void controlLoop() { // Główna pętla sterowania 20 Hz (co 50 ms)
236 |     const auto t_start = std::chrono::steady_clock::now();
237 | 
238 |     if (!active_path_ || active_path_->poses.size() < 2 || segments_.empty() || goal_reached_) {
239 |       return;
240 |     }
241 | 
242 |     geometry_msgs::msg::Twist cmd{}; // komenda wyjściowa (domyślnie same zera = STOP)
243 |     double cte_m = 0.0; // CTE (Cross-Track Error — błąd poprzeczny od ścieżki) [>= 0 m]
244 |     double kappa = 0.0; // krzywizna łuku do lookahead [1/m]
245 |     double v_target = 0.0; // prędkość zadana [0.25..0.65] przód, [-0.35..-0.22] tył [m/s]
246 |     double delta = 0.0; // zadany skręt przednich kół [-0.50 .. +0.50] rad
247 | 
248 |     if (lidar_estop_latched_) { // aktywny E-Stop (Emergency Stop) -> wysyłaj zero
249 |       prev_delta_ = 0.0;
250 |       prev_v_ = 0.0;
251 |       cmd_pub_->publish(cmd);
252 |       publishDebug(cte_m, kappa, 0.0, 0.0, t_start);
253 |       return;
254 |     }
255 | 
256 |     if (shift_pause_ticks_ > 0) { // pauza 0.5 s (10 cykli x 50 ms) na zmianę biegu przód <-> tył
257 |       --shift_pause_ticks_;
258 |       prev_delta_ = 0.0;
259 |       prev_v_ = 0.0;
260 |       cmd_pub_->publish(cmd);
261 |       publishDebug(cte_m, kappa, 0.0, 0.0, t_start);
262 |       return;
263 |     }
264 | 
265 |     double rx = 0.0, ry = 0.0, ryaw = 0.0; // aktualna pozycja auta [m, m, rad]
266 |     if (!getRobotPose(active_path_->header.frame_id, rx, ry, ryaw)) {
267 |       RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 3000,
268 |                            "Waiting for robot pose (TF %s->%s or %s)...",
269 |                            active_path_->header.frame_id.c_str(), base_frame_.c_str(),
270 |                            odom_topic_.c_str());
271 |       return;
272 |     }
273 | 
274 |     const auto &poses = active_path_->poses;
275 | 
276 |     // Advance gear segment only once we genuinely reach the gear-change cusp
277 |     while (active_seg_idx_ + 1 < segments_.size()) {
278 |       const auto &seg = segments_[active_seg_idx_];
279 |       const auto &seg_end_p = poses[seg.end_idx].pose.position;
280 |       const double dist_cusp = std::hypot(seg_end_p.x - rx, seg_end_p.y - ry);
281 |       // Also check longitudinal projection of cusp along current gear direction
282 |       const double cdx = seg_end_p.x - rx;
283 |       const double cdy = seg_end_p.y - ry;
284 |       const double cusp_along = (seg.dir >= 0) // rzut punktu zmiany biegu na oś wzdłużną auta
285 |           ? (std::cos(ryaw) * cdx + std::sin(ryaw) * cdy)
286 |           : -(std::cos(ryaw) * cdx + std::sin(ryaw) * cdy);
287 |       if (dist_cusp <= cusp_tolerance_m_ || (dist_cusp <= 0.22 && cusp_along <= 0.02)) {
288 |         ++active_seg_idx_;
289 |         current_dir_ = segments_[active_seg_idx_].dir;
290 |         shift_pause_ticks_ = 10; // 0.50 s postoju przed zmianą biegu (ochrona ESC — regulatora silnika)
291 |         RCLCPP_INFO(get_logger(), "Gear cusp reached (d=%.2fm) -> shifting to %s (segment %zu/%zu)",
292 |                     dist_cusp, (current_dir_ >= 0) ? "FORWARD" : "REVERSE",
293 |                     active_seg_idx_ + 1, segments_.size());
294 |         cmd_pub_->publish(cmd);
295 |         publishDebug(0.0, 0.0, 0.0, 0.0, t_start);
296 |         return;
297 |       }
298 |       break;
299 |     }
300 | 
301 |     const auto &seg = segments_[active_seg_idx_];
302 |     current_dir_ = seg.dir;
303 | 
304 |     // Final goal check (only on final segment so cusps do not trigger false stop)
305 |     if (active_seg_idx_ + 1 == segments_.size()) {
306 |       const auto &goal_p = poses[seg.end_idx].pose.position;
307 |       const double dist_to_goal = std::hypot(goal_p.x - rx, goal_p.y - ry);
308 |       if (dist_to_goal <= goal_tolerance_m_) { // <= 0.22 m -> cel osiągnięty!
309 |         goal_reached_ = true;
310 |         prev_delta_ = 0.0;
311 |         prev_v_ = 0.0;
312 |         cmd_pub_->publish(cmd);
313 |         RCLCPP_INFO(get_logger(), "Goal reached (dist=%.3f m). Stopping cleanly.", dist_to_goal);
314 |         publishDebug(0.0, 0.0, 0.0, 0.0, t_start);
315 |         return;
316 |       }
317 |     }
318 | 
319 |     // 1. Find closest waypoint within active gear segment
320 |     size_t closest_idx = seg.start_idx;
321 |     double min_dist_sq = std::numeric_limits<double>::max();
322 |     for (size_t i = seg.start_idx; i <= seg.end_idx; ++i) {
323 |       const double dx = poses[i].pose.position.x - rx;
324 |       const double dy = poses[i].pose.position.y - ry;
325 |       const double d2 = dx * dx + dy * dy;
326 |       if (d2 < min_dist_sq) {
327 |         min_dist_sq = d2;
328 |         closest_idx = i;
329 |       }
330 |     }
331 |     cte_m = std::sqrt(min_dist_sq); // CTE (Cross-Track Error) [m]
332 | 
333 |     // 2. Search forward in active gear segment for velocity-adaptive lookahead point >= Ld(v)
334 |     //    with linear sub-segment interpolation to eliminate waypoint quantization jitter.
335 |     const double eff_ld_target = (current_dir_ >= 0)
336 |         ? std::clamp(lookahead_dist_m_ + lookahead_vel_gain_ * std::abs(prev_v_),
337 |                      lookahead_dist_m_, lookahead_max_m_)
338 |         : std::min(lookahead_dist_m_, 0.42);
339 |     size_t la_idx = seg.end_idx;
340 |     for (size_t i = closest_idx; i <= seg.end_idx; ++i) {
341 |       const double d = std::hypot(poses[i].pose.position.x - rx, poses[i].pose.position.y - ry);
342 |       if (d >= eff_ld_target) {
343 |         la_idx = i;
344 |         break;
345 |       }
346 |     }
347 | 
348 |     double lx_w = poses[la_idx].pose.position.x;
349 |     double ly_w = poses[la_idx].pose.position.y;
350 |     if (la_idx > seg.start_idx && la_idx > closest_idx) {
351 |       const double x0 = poses[la_idx - 1].pose.position.x;
352 |       const double y0 = poses[la_idx - 1].pose.position.y;
353 |       const double d0 = std::hypot(x0 - rx, y0 - ry);
354 |       const double d1 = std::hypot(lx_w - rx, ly_w - ry);
355 |       if (d1 > d0 + 1e-6 && d0 < eff_ld_target && d1 >= eff_ld_target) {
356 |         const double t = std::clamp((eff_ld_target - d0) / (d1 - d0), 0.0, 1.0); // [0..1]
357 |         lx_w = x0 + t * (lx_w - x0);
358 |         ly_w = y0 + t * (ly_w - y0);
359 |       }
360 |     }
361 | 
362 |     // 3. Transform lookahead point to robot local frame (base_footprint)
363 |     const double dx = lx_w - rx;
364 |     const double dy = ly_w - ry;
365 |     const double c = std::cos(ryaw);
366 |     const double s = std::sin(ryaw);
367 |     const double x_local = c * dx + s * dy; // przód(+)/tył(-) względem auta [m]
368 |     const double y_local = -s * dx + c * dy; // lewo(+)/prawo(-) względem auta [m]
369 | 
370 |     const double ld_eff = std::max(0.15, std::hypot(x_local, y_local)); // rzeczywisty dystans [>= 0.15 m]
371 |     kappa = (2.0 * y_local) / (ld_eff * ld_eff); // krzywizna łuku Pure Pursuit [1/m]
372 | 
373 |     // Signed longitudinal projection along direction of travel
374 |     const double x_along = (current_dir_ >= 0) ? x_local : -x_local;
375 |     double raw_delta = 0.0; // surowy skręt przed filtracją [-0.50 .. +0.50] rad
376 |     if (x_along < 0.0) { // punkt za plecami -> pełny skręt w stronę celu
377 |       raw_delta = (y_local >= 0.0) ? max_steer_rad_ : -max_steer_rad_;
378 |     } else {
379 |       raw_delta = std::clamp(std::atan(kappa * wheelbase_m_), -max_steer_rad_, max_steer_rad_);
380 |       // Tłumienie żyroskopowe (człon D - Derivative z EKF) przeciw myszkowaniu na prostej
381 |       // full damping on straights/exits to critically damp lateral oscillations,
382 |       // gently tapered during tight full-lock turns to preserve cornering agility.
383 |       if (current_dir_ >= 0 && latest_odom_ && yaw_damping_gain_ > 0.0) {
384 |         const double wz = latest_odom_->twist.twist.angular.z; // prędkość kątowa z EKF [rad/s]
385 |         const double straight_weight = std::max(0.25, 1.0 - std::abs(raw_delta) / max_steer_rad_); // [0.25..1.0]
386 |         const double damp = std::clamp(-yaw_damping_gain_ * straight_weight * wz, -0.20, 0.20); // [-0.20..+0.20] rad
387 |         raw_delta = std::clamp(raw_delta + damp, -max_steer_rad_, max_steer_rad_);
388 |       }
389 |     }
390 | 
391 |     // 3b. Smooth steering: EMA low-pass + physical slew-rate limiter (eliminates servo jerks)
392 |     const double dt = 1.0 / std::clamp(rate_hz_, 5.0, 50.0); // [0.02..0.20] s (domyślnie 0.05 s)
393 |     const double ema_alpha = (current_dir_ >= 0) ? steer_ema_alpha_ : 0.65;
394 |     const double max_rate = (current_dir_ >= 0) ? max_steer_rate_rad_s_ : 2.8;
395 |     const double filtered_delta = ema_alpha * raw_delta + (1.0 - ema_alpha) * prev_delta_;
396 |     const double max_step = max_rate * dt; // maks. zmiana kąta w 1 kroku (~0.10 rad)
397 |     delta = std::clamp(filtered_delta, prev_delta_ - max_step, prev_delta_ + max_step);
398 |     delta = std::clamp(delta, -max_steer_rad_, max_steer_rad_); // końcowy skręt [-0.50..+0.50] rad
399 |     prev_delta_ = delta;
400 | 
401 |     // 4. Physics-based lateral-acceleration speed limit (v^2 * |kappa| <= a_y_max):
402 |     //    maintains V_max on straights/gentle kinks and smoothly brakes into every corner apex.
403 |     double desired_v = 0.0;
404 |     if (current_dir_ >= 0) {
405 |       const double abs_kappa = std::abs(std::tan(delta) / wheelbase_m_);
406 |       constexpr double kMaxLatAccel = 0.46; // limit przyspieszenia bocznego [m/s^2]
407 |       if (abs_kappa > 1e-4) {
408 |         desired_v = std::clamp(std::sqrt(kMaxLatAccel / abs_kappa), v_min_mps_, v_max_mps_); // [0.25..0.65] m/s
409 |       } else {
410 |         desired_v = v_max_mps_;
411 |       }
412 |     } else {
413 |       const double v_rev_mag = v_reverse_mps_ - (std::abs(delta) / max_steer_rad_) * (v_reverse_mps_ - 0.22);
414 |       desired_v = -std::clamp(v_rev_mag, 0.22, v_reverse_mps_); // wsteczny: [-0.35..-0.22] m/s
415 |     }
416 |     const double max_dv = max_accel_mps2_ * dt; // maks. skok prędkości na krok (0.07 m/s)
417 |     v_target = std::clamp(desired_v, prev_v_ - max_dv, prev_v_ + max_dv);
418 |     prev_v_ = v_target;
419 | 
420 |     // Exact Ackermann bicycle conversion: works identically for both v > 0 and v < 0!
421 |     cmd.linear.x = v_target;
422 |     cmd.angular.z = v_target * std::tan(delta) / wheelbase_m_;
423 |     cmd_pub_->publish(cmd);
424 | 
425 |     geometry_msgs::msg::PointStamped la_msg; // punkt lookahead do podglądu w RViz (ROS Visualization)
426 |     la_msg.header.stamp = this->now();
427 |     la_msg.header.frame_id = active_path_->header.frame_id;
428 |     la_msg.point.x = lx_w;
429 |     la_msg.point.y = ly_w;
430 |     la_msg.point.z = 0.05;
431 |     lookahead_pub_->publish(la_msg);
432 | 
433 |     publishDebug(cte_m, kappa, v_target, delta, t_start);
434 |   }
435 | 
436 |   void publishDebug( // Wysyła [CTE, kappa, v, delta, loop_ms, estop] na /pure_pursuit/debug
437 |       double cte, double kappa, double v, double delta,
438 |       const std::chrono::steady_clock::time_point &t_start) {
439 |     const double loop_ms = std::chrono::duration<double, std::milli>(
440 |         std::chrono::steady_clock::now() - t_start).count();
441 |     std_msgs::msg::Float64MultiArray dbg;
442 |     dbg.data = {cte, kappa, v, delta, loop_ms, lidar_estop_latched_ ? 1.0 : 0.0};
443 |     debug_pub_->publish(dbg);
444 |   }
445 | 
446 |   std::string path_topic_;
447 |   std::string scan_topic_;
448 |   std::string odom_topic_;
449 |   std::string cmd_topic_;
450 |   std::string base_frame_;
451 | 
452 |   double rate_hz_ = 20.0;
453 |   double wheelbase_m_ = 0.26;
454 |   double lookahead_dist_m_ = 0.48;
455 |   double lookahead_vel_gain_ = 0.45;
456 |   double lookahead_max_m_ = 0.80;
457 |   double max_steer_rad_ = 0.50;
458 |   double max_steer_rate_rad_s_ = 2.00;
459 |   double steer_ema_alpha_ = 0.65;
460 |   double yaw_damping_gain_ = 0.22;
461 |   double max_accel_mps2_ = 1.4;
462 |   double v_min_mps_ = 0.25;
463 |   double v_max_mps_ = 0.65;
464 |   double v_reverse_mps_ = 0.35;
465 |   double goal_tolerance_m_ = 0.22;
466 |   double cusp_tolerance_m_ = 0.10;
467 |   bool allow_reversing_ = false;
468 | 
469 |   double estop_half_angle_rad_ = 20.0 * M_PI / 180.0;
470 |   double estop_distance_m_ = 0.28;
471 |   int estop_min_beams_ = 4;
472 |   bool enable_lidar_estop_ = true;
473 | 
474 |   bool goal_reached_ = false;
475 |   bool lidar_estop_latched_ = false;
476 |   int current_dir_ = 1;
477 |   size_t active_seg_idx_ = 0;
478 |   int shift_pause_ticks_ = 0;
479 |   double prev_delta_ = 0.0;
480 |   double prev_v_ = 0.0;
481 |   std::vector<GearSegment> segments_;
482 | 
483 |   tf2_ros::Buffer tf_buffer_;
484 |   tf2_ros::TransformListener tf_listener_;
485 | 
486 |   nav_msgs::msg::Path::SharedPtr active_path_;
487 |   nav_msgs::msg::Odometry::SharedPtr latest_odom_;
488 | 
489 |   rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
490 |   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
491 |   rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
492 |   rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_estop_sub_;
493 | 
494 |   rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
495 |   rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
496 |   rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr lookahead_pub_;
497 |   rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
498 |   rclcpp::TimerBase::SharedPtr control_timer_;
499 | };
500 | 
501 | }  // namespace rc_autonomy
502 | 
503 | int main(int argc, char **argv) {
504 |   rclcpp::init(argc, argv);
505 |   rclcpp::spin(std::make_shared<rc_autonomy::PurePursuitNode>());
506 |   rclcpp::shutdown();
507 |   return 0;
508 | }
```
