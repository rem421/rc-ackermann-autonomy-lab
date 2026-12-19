# `hybrid_astar_node.cpp` — prosto po ludzku, wzory na głos, zmienne (min/maks) i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/hybrid_astar_node.cpp` (580 linii)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

Ten węzeł (`HybridAStarNode`) to **Twój własny planer trasy 3D Hybrid A\*** dla modelu RC 1:10 z układem kierowniczym Ackermanna. Zwykły A\* 2D z Nav2 myśli, że robot może obrócić się w miejscu jak kółko (odkurzacz) — Twoje auto RC tak nie umie, ma minimalny promień skrętu ok. **0.48 m** i czasem musi **zawrócić na trzy (przód–tył–przód)**.

Co robi po kolei po dostaniu celu (`/goal_pose`) w `onGoal()` (linie 285–539):
1. **Pobiera pozycję auta** `(sx, sy, syaw)` z **TF2 (Transform 2 — drzewo układów współrzędnych)**, a jeśli TF nie działa, to z odometrii (`/odometry/filtered`) po **EKF (Extended Kalman Filter — Rozszerzony Filtr Kalmana)**.
2. **Puszcza szybką Dijkstrę 2D od celu dookoła przeszkód** (`computeHeuristic2D()`, linie 205–273) na mapie zmniejszonej 2 razy (`6 cm` zamiast `3 cm`, trwa ok. `1 ms`). Dzięki temu algorytm od razu wie, którędy ominąć ściany, i nie pcha się w ślepe zaułki.
3. **Przeszukuje przestrzeń 3D `(x, y, yaw)`** (linie 338–423): z każdego punktu próbuje **6 łuków** (jazda do przodu albo do tyłu $\times$ skręt w prawo / prosto / w lewo). Każdy łuk dzieli na `6` podkroków po `4 cm` i w każdym sprawdza kolizję podwozia w **3 punktach** (tylna oś, środek, przedni zderzak).
4. **Odtwarza trasę i koduje bieg w osi Z** (`pose.position.z = +0.02` przód, `-0.02` tył), żeby **RPP (Regulated Pure Pursuit)** wiedział, kiedy ma wrzucić wsteczny.
5. **Wygładza łagodne łuki** wewnątrz odcinków tego samego biegu (linie 481–517), pilnując, żeby nic nie weszło w ścianę.
6. **Publikuje** ścieżkę na `/hybrid_plan` i czas obliczeń na `/hybrid_planner/plan_time_ms`.

---

## 2. Jak wytłumaczyć wzory na głos?

### 1) Minimalny promień skrętu Ackermanna (linia 122)
$$R_{\min} = \frac{L}{\tan(\delta_{\max})} = \frac{0.26}{\tan(0.50)} \approx 0.476\text{ m}$$
- **Jak powiedzieć:** *„Najmniejsze kółko, jakie fizycznie wykręci model, wynika z rozstawu osi $L$ (26 cm) i maksymalnego skrętu przednich kół $\delta_{\max}$ (0.5 radiana, czyli niespełna 29 stopni). Wychodzi około 48 centymetrów i dokładnie po takich łukach planuje Hybrid A\*.”*

### 2) Model rowerowy Ackermanna w podkrokach (linie 373–375)
$$x_{k+1} = x_k + d \cdot \Delta s \cdot \cos(\psi_k), \quad y_{k+1} = y_k + d \cdot \Delta s \cdot \sin(\psi_k), \quad \psi_{k+1} = \psi_k + d \cdot \frac{\Delta s}{L} \cdot \tan(\delta)$$
- **Jak powiedzieć:** *„Każdy łuk długości 24 cm dzielę na 6 małych kroczków $\Delta s$ po 4 cm i przesuwam auto według kinematyki modelu rowerowego: do przodu gdy kierunek $d = +1$, do tyłu gdy $d = -1$, przy okazji obracając przód o kąt zależny od skrętu kół $\delta$ i rozstawu osi $L$.”*

### 3) Funkcja priorytetu w kolejce `open` (linia 420)
$$f = g + 1.15 \cdot h$$
- **Jak powiedzieć:** *„$g$ to koszt drogi już przejechanej — z karami za cofanie, zmianę biegu, skręcanie i bliskość ścian z costmapy. $h$ to oszacowana odległość do mety z Dijkstry 2D omijającej ściany. Waga 1.15 lekko dopycha wyszukiwanie w stronę celu, dzięki czemu na Raspberry Pi 5 całość liczy się poniżej 35 milisekund.”*

---

## 3. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `costmap_topic_` (`"/global_costmap/costmap"`) — temat wejściowy z mapą kosztów (`OccupancyGrid`, wartości `[-1..100]`).
- `goal_topic_` (`"/goal_pose"`) — temat celu z **RViz (ROS Visualization)** / Nav2.
- `output_plan_topic_` (`"/hybrid_plan"`) — temat wyjściowy trasy z zakodowanym biegiem w `Z`.
- `base_frame_` (`"base_footprint"`) — ramka **TF2 (Transform 2)** środka tylnej osi auta.
- `wheelbase_m_` (`0.26` m) — rozstaw osi $L$.
- `max_steer_rad_` (`0.50` rad $\approx 28.6^\circ$) — maksymalny skręt kół; w tablicy `steers` daje 3 wartości: `{-0.50, 0.0, +0.50}` rad.
- `step_length_m_` (`0.24` m) — długość jednego łuku w drzewie Hybrid A\*.
- `sub_steps_` (`6`) — podział łuku do kolizji i zagęszczania trasy (`ds = 0.24 / 6 = 0.04` m).
- `xy_resolution_m_` (`0.08` m) — rozmiar koszyka $(x, y)$ w mapie odwiedzonych stanów `best_g`.
- `yaw_bins_` (`24`) — liczba przedziałów kąta `yaw` ($360^\circ / 24 = 15^\circ$ na koszyk).
- `goal_tolerance_m_` (`0.32` m) — promień akceptacji celu.
- `obstacle_threshold_` (`62` w konstruktorze; pole klasy ma `82`, ale w konstruktorze `declare_parameter` nadpisuje na `62`) — próg kosztu `[0..100]` oznaczający przeszkodę.
- `reverse_penalty_` (`1.6` w konstruktorze) — mnożnik kosztu cofania (jazda tyłem jest 1.6x droższa niż przodem).
- `switch_penalty_` (`1.4` w konstruktorze) — jednorazowa kara za zmianę biegu (przód $\leftrightarrow$ tył).
- `steer_penalty_` (`0.08`) — mała kara za skręt (`s_idx != 1`), żeby na prostej nie wężykować.
- `cost_weight_` (`0.012` w konstruktorze) — waga kosztu bliskości ścian z costmapy.
- `max_expansions_` (`35000`) — bezpiecznik: maks. liczba rozwiniętych węzłów (`expansions` w `[0 .. 35000]`).
- `Node3D::dir` (`+1` przód, `-1` tył), `Node3D::steer_idx` (`0` = prawo, `1` = prosto, `2` = lewo).
- `pose.position.z` (`+0.02` przód, `-0.02` tył) — kanał kodowania kierunku jazdy dla **RPP (Regulated Pure Pursuit)**.

---

## 4. O co mogą zapytać na obronie?

1. **Po co dodatkowo liczysz Dijkstrę 2D (`computeHeuristic2D`) przed 3D Hybrid A\*?**  
   Bo zwykła odległość w linii prostej (Euklidesa) nie widzi ścian — Hybrid A\* pchałby się wtedy w głąb pokoju prosto na ścianę i marnował tysiące iteracji na zawracanie. Dijkstra 2D na mapie zmniejszonej 2x (`ds = 2`) trwa ok. `1 ms`, omija przeszkody i prowadzi wyszukiwanie 3D dokładnie przez drzwi i zakręty.
2. **Jak sprawdzasz kolizję wydłużonego samochodu RC (nie punktowego robota)?**  
   Funkcja `isPoseValid()` sprawdza 3 punkty wzdłuż osi podłużnej auta: tylną oś (`-0.03 m`), środek (`+0.13 m`) oraz przedni zderzak (`+0.27 m`). Dzięki temu przód ani tył nadwozia nie zahaczą o róg przeszkody przy ciasnym skręcie.
3. **Co się stanie, jeśli cel jest lekko nieosiągalny albo skończy się budżet 35 000 rozwinięć?**  
   Planer nie zwraca pustej ścieżki — zapamiętuje węzeł `best_fallback_idx` najbliższy celowi i publikuje najlepszą częściową trasę (`PARTIAL`).

---

## 5. Pełny kod z numerami linii i komentarzami (1:1 z oryginałem)

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Planer kinematyczny 3D (x, y, theta) Hybrid A* w C++17 dla auta RC (Radio-Controlled) 1:10 Ackermanna.
003 | // Obsługuje 6 łuków przód/tył (R_min = L / tan(delta_max) ~= 0.48 m),
004 | // heurystykę 2D Dijkstrą z przeszkodami na /global_costmap/costmap,
005 | // 3-punktowe sprawdzanie kolizji podwozia i kodowanie biegu na /hybrid_plan (pose.position.z = +0.02 / -0.02).
006 | // (pose.position.z = +0.02 przód, -0.02 tył).
007 | 
008 | #include <algorithm>
009 | #include <array>
010 | #include <chrono>
011 | #include <cmath>
012 | #include <cstdint>
013 | #include <functional>
014 | #include <limits>
015 | #include <memory>
016 | #include <queue>
017 | #include <string>
018 | #include <unordered_map>
019 | #include <vector>
020 | 
021 | #include "geometry_msgs/msg/pose_stamped.hpp"
022 | #include "nav_msgs/msg/occupancy_grid.hpp"
023 | #include "nav_msgs/msg/odometry.hpp"
024 | #include "nav_msgs/msg/path.hpp"
025 | #include "rclcpp/rclcpp.hpp"
026 | #include "std_msgs/msg/float64.hpp"
027 | #include "tf2_ros/buffer.h"
028 | #include "tf2_ros/transform_listener.h"
029 | 
030 | namespace rc_autonomy {
031 | 
032 | namespace {
033 | 
034 | constexpr double kTwoPi = 2.0 * M_PI;
035 | 
036 | inline double wrapAngle(double a) { // Zawija kąt do przedziału (-pi, pi]
037 |   while (a > M_PI) a -= kTwoPi;
038 |   while (a <= -M_PI) a += kTwoPi;
039 |   return a;
040 | }
041 | 
042 | inline double quatToYaw(double x, double y, double z, double w) { // Kwaternion -> kąt yaw [-pi .. pi] rad
043 |   return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
044 | }
045 | 
046 | struct Node3D { // Węzeł grafu przeszukiwania 3D Hybrid A*
047 |   double x = 0.0; // pozycja X na mapie [m]
048 |   double y = 0.0; // pozycja Y na mapie [m]
049 |   double yaw = 0.0; // orientacja auta [-pi .. pi] rad
050 |   double g = 0.0; // dotychczasowy koszt ze startu [>= 0]
051 |   double h = 0.0; // heurystyka do celu z Dijkstry 2D [>= 0 m]
052 |   int dir = 1;       // kierunek: +1 = przód, -1 = tył
053 |   int steer_idx = 1; // skręt: 0 = prawo (-max), 1 = prosto (0), 2 = lewo (+max)
054 |   int parent = -1; // indeks rodzica w wektorze nodes (-1 dla startu)
055 | };
056 | 
057 | struct OpenItem { // Element kolejki priorytetowej (kopiec min po f = g + 1.15 * h)
058 |   double f;
059 |   int idx;
060 |   bool operator>(const OpenItem &o) const { return f > o.f; }
061 | };
062 | 
063 | struct Cell2D { // Element kolejki priorytetowej w Dijkstrze 2D
064 |   double dist;
065 |   int idx;
066 |   bool operator>(const Cell2D &o) const { return dist > o.dist; }
067 | };
068 | 
069 | }  // namespace
070 | 
071 | class HybridAStarNode : public rclcpp::Node {
072 | public:
073 |   HybridAStarNode()
074 |       : Node("hybrid_astar_node"),
075 |         tf_buffer_(this->get_clock()),
076 |         tf_listener_(tf_buffer_) {
077 |     costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap"); // mapa kosztów
078 |     goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/goal_pose"); // cel z RViz (ROS Visualization)
079 |     output_plan_topic_ = this->declare_parameter<std::string>("output_plan_topic", "/hybrid_plan"); // ścieżka wyjściowa
080 |     base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint"); // ramka TF2 (Transform 2) auta
081 | 
082 |     wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26); // rozstaw osi L [m]
083 |     max_steer_rad_ = this->declare_parameter<double>("max_steer_rad", 0.50); // maks. skręt [-0.50..+0.50] rad -> R_min ~0.48 m
084 |     step_length_m_ = this->declare_parameter<double>("step_length_m", 0.24); // długość 1 łuku [m]
085 |     sub_steps_ = this->declare_parameter<int>("sub_steps", 6); // liczba podkroków na łuk (ds = 0.04 m)
086 |     xy_resolution_m_ = this->declare_parameter<double>("xy_resolution_m", 0.08); // rozmiar koszyka XY [m]
087 |     yaw_bins_ = this->declare_parameter<int>("yaw_bins", 24); // podział kąta yaw (co 15 deg)
088 |     goal_tolerance_m_ = this->declare_parameter<double>("goal_tolerance_m", 0.32); // promień akceptacji celu [m]
089 | 
090 |     obstacle_threshold_ = this->declare_parameter<int>("obstacle_threshold", 62); // próg przeszkody [0..100]
091 |     reverse_penalty_ = this->declare_parameter<double>("reverse_penalty", 1.6); // kara za cofanie (1.6x)
092 |     switch_penalty_ = this->declare_parameter<double>("switch_penalty", 1.4); // kara za zmianę biegu przód<->tył
093 |     steer_penalty_ = this->declare_parameter<double>("steer_penalty", 0.08); // kara za skręcanie
094 |     cost_weight_ = this->declare_parameter<double>("cost_weight", 0.012); // waga kosztu costmapy
095 |     max_expansions_ = this->declare_parameter<int>("max_expansions", 35000); // maks. liczba rozwinięć (limit czasu)
096 | 
097 |     auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(); // QoS (Quality of Service) z ostatnią mapą
098 |     costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
099 |         costmap_topic_, map_qos,
100 |         [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
101 |           latest_costmap_ = msg;
102 |         });
103 | 
104 |     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>( // odometria po EKF (Extended Kalman Filter)
105 |         "/odometry/filtered", rclcpp::QoS(10),
106 |         [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
107 |           latest_odom_ = msg;
108 |         });
109 | 
110 |     goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>( // nowy cel odpala onGoal()
111 |         goal_topic_, rclcpp::QoS(10),
112 |         std::bind(&HybridAStarNode::onGoal, this, std::placeholders::_1));
113 | 
114 |     plan_pub_ = this->create_publisher<nav_msgs::msg::Path>(output_plan_topic_, rclcpp::QoS(10));
115 |     plan_time_pub_ = this->create_publisher<std_msgs::msg::Float64>(
116 |         "/hybrid_planner/plan_time_ms", rclcpp::QoS(10));
117 | 
118 |     RCLCPP_INFO(
119 |         get_logger(),
120 |         "hybrid_astar_node (C++17) ready: L=%.2fm, delta_max=%.2frad (R_min=%.2fm), "
121 |         "xy=%.2fm, yaw_bins=%d, rev_pen=%.1f -> %s",
122 |         wheelbase_m_, max_steer_rad_, wheelbase_m_ / std::tan(max_steer_rad_),
123 |         xy_resolution_m_, yaw_bins_, reverse_penalty_, output_plan_topic_.c_str());
124 |   }
125 | 
126 | private:
127 |   bool getRobotPose(const std::string &target_frame, double &rx, double &ry, double &ryaw) { // Pozycja z TF2 (Transform 2) lub z EKF
128 |     const std::string frame = target_frame.empty() ? "map" : target_frame;
129 |     try {
130 |       const auto tf = tf_buffer_.lookupTransform(frame, base_frame_, tf2::TimePointZero);
131 |       rx = tf.transform.translation.x;
132 |       ry = tf.transform.translation.y;
133 |       ryaw = quatToYaw(
134 |           tf.transform.rotation.x, tf.transform.rotation.y,
135 |           tf.transform.rotation.z, tf.transform.rotation.w);
136 |       return true;
137 |     } catch (const tf2::TransformException &) {
138 |     }
139 |     if (latest_odom_) { // Fallback na /odometry/filtered z EKF (Extended Kalman Filter)
140 |       rx = latest_odom_->pose.pose.position.x;
141 |       ry = latest_odom_->pose.pose.position.y;
142 |       ryaw = quatToYaw(
143 |           latest_odom_->pose.pose.orientation.x, latest_odom_->pose.pose.orientation.y,
144 |           latest_odom_->pose.pose.orientation.z, latest_odom_->pose.pose.orientation.w);
145 |       return true;
146 |     }
147 |     return false;
148 |   }
149 | 
150 |   // Zwraca koszt komórki OccupancyGrid w [0..100]; poza mapą = 100, nieznane (-1) = 10
151 |   int getCellCost(const nav_msgs::msg::OccupancyGrid &grid, double wx, double wy) const {
152 |     const int gx = static_cast<int>(std::floor((wx - grid.info.origin.position.x) / grid.info.resolution));
153 |     const int gy = static_cast<int>(std::floor((wy - grid.info.origin.position.y) / grid.info.resolution));
154 |     if (gx < 0 || gy < 0 ||
155 |         gx >= static_cast<int>(grid.info.width) ||
156 |         gy >= static_cast<int>(grid.info.height)) {
157 |       return 100; // poza mapą traktujemy jako pełną ścianę
158 |     }
159 |     const int8_t val = grid.data[static_cast<size_t>(gy) * grid.info.width + static_cast<size_t>(gx)];
160 |     if (val < 0) return 10; // nieznana przestrzeń lekko płatna, ale nie zabroniona
161 |     return static_cast<int>(val);
162 |   }
163 | 
164 |   // 3-punktowe sprawdzanie kolizji wzdłuż auta: tylna oś (-0.03), środek (0.13), zderzak (0.27)
165 |   bool isPoseValid(
166 |       const nav_msgs::msg::OccupancyGrid &grid,
167 |       double x, double y, double yaw, int &max_cost_out) const {
168 |     const double c = std::cos(yaw);
169 |     const double s = std::sin(yaw);
170 |     static constexpr std::array<double, 3> kOffsets = {-0.03, 0.13, 0.27}; // przesunięcia [m] wzdłuż osi auta
171 |     max_cost_out = 0; // najwyższy koszt spośród 3 punktów [0 .. 61]
172 |     for (double off : kOffsets) {
173 |       const int cost = getCellCost(grid, x + off * c, y + off * s);
174 |       if (cost >= obstacle_threshold_) { // trafienie w przeszkodę (>= 62) -> kolizja
175 |         return false;
176 |       }
177 |       if (cost > max_cost_out) {
178 |         max_cost_out = cost;
179 |       }
180 |     }
181 |     return true;
182 |   }
183 | 
184 |   // Pole odległości 2D Dijkstry liczone od celu (gx, gy) na mapie zmniejszonej 2x
185 |   struct Heuristic2D {
186 |     int w = 0;
187 |     int h = 0;
188 |     double res = 0.06; // rozdzielczość 6 cm (po 2x zmniejszeniu z 3 cm)
189 |     double ox = 0.0;
190 |     double oy = 0.0;
191 |     std::vector<float> dist;
192 | 
193 |     double query(double wx, double wy, double gx, double gy) const { // Zwraca max(Dijkstra_2D, Euklides)
194 |       const double euclid = std::hypot(gx - wx, gy - wy);
195 |       if (dist.empty()) return euclid;
196 |       const int ix = static_cast<int>(std::floor((wx - ox) / res));
197 |       const int iy = static_cast<int>(std::floor((wy - oy) / res));
198 |       if (ix < 0 || iy < 0 || ix >= w || iy >= h) return euclid;
199 |       const float d = dist[static_cast<size_t>(iy) * static_cast<size_t>(w) + static_cast<size_t>(ix)];
200 |       if (!std::isfinite(d)) return euclid * 2.5 + 2.0; // za odciętą ścianą -> duża kara
201 |       return std::max(static_cast<double>(d), euclid);
202 |     }
203 |   };
204 | 
205 |   Heuristic2D computeHeuristic2D( // Buduje mapę odległości Dijkstrą od celu (gx, gy) w ~1 ms
206 |       const nav_msgs::msg::OccupancyGrid &grid, double gx, double gy) const {
207 |     Heuristic2D h2d;
208 |     const int ds = 2; // 2x downsampling (3 cm -> 6 cm) dla szybkiego liczenia (~1 ms)
209 |     h2d.w = std::max(1, static_cast<int>(grid.info.width) / ds);
210 |     h2d.h = std::max(1, static_cast<int>(grid.info.height) / ds);
211 |     h2d.res = grid.info.resolution * ds;
212 |     h2d.ox = grid.info.origin.position.x;
213 |     h2d.oy = grid.info.origin.position.y;
214 | 
215 |     const size_t total = static_cast<size_t>(h2d.w) * static_cast<size_t>(h2d.h);
216 |     h2d.dist.assign(total, std::numeric_limits<float>::infinity());
217 |     std::vector<uint8_t> blocked(total, 0);
218 | 
219 |     for (int y = 0; y < h2d.h; ++y) { // Zbija 2x2 komórki w 1 większą (max koszt z 4 pikseli)
220 |       for (int x = 0; x < h2d.w; ++x) {
221 |         int max_c = 0;
222 |         for (int dy = 0; dy < ds; ++dy) {
223 |           for (int dx = 0; dx < ds; ++dx) {
224 |             const int rx = x * ds + dx;
225 |             const int ry = y * ds + dy;
226 |             if (rx < static_cast<int>(grid.info.width) && ry < static_cast<int>(grid.info.height)) {
227 |               const int8_t v = grid.data[static_cast<size_t>(ry) * grid.info.width + static_cast<size_t>(rx)];
228 |               if (v > max_c) max_c = v;
229 |             }
230 |           }
231 |         }
232 |         if (max_c >= obstacle_threshold_) {
233 |           blocked[static_cast<size_t>(y) * static_cast<size_t>(h2d.w) + static_cast<size_t>(x)] = 1;
234 |         }
235 |       }
236 |     }
237 | 
238 |     int gix = std::clamp(static_cast<int>(std::floor((gx - h2d.ox) / h2d.res)), 0, h2d.w - 1);
239 |     int giy = std::clamp(static_cast<int>(std::floor((gy - h2d.oy) / h2d.res)), 0, h2d.h - 1);
240 |     const int start_idx = giy * h2d.w + gix;
241 |     blocked[static_cast<size_t>(start_idx)] = 0; // odblokuj komórkę startową (cel)
242 |     h2d.dist[static_cast<size_t>(start_idx)] = 0.0f;
243 | 
244 |     std::priority_queue<Cell2D, std::vector<Cell2D>, std::greater<Cell2D>> pq;
245 |     pq.push({0.0, start_idx});
246 | 
247 |     static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1}; // 8 kierunków (4 proste + 4 skosy)
248 |     static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
249 |     const double step_straight = h2d.res;
250 |     const double step_diag = h2d.res * 1.41421356237; // * sqrt(2) po przekątnej
251 | 
252 |     while (!pq.empty()) {
253 |       const auto cur = pq.top();
254 |       pq.pop();
255 |       if (cur.dist > h2d.dist[static_cast<size_t>(cur.idx)] + 1e-5) continue;
256 |       const int cx = cur.idx % h2d.w;
257 |       const int cy = cur.idx / h2d.w;
258 | 
259 |       for (int k = 0; k < 8; ++k) {
260 |         const int nx = cx + kDx[k];
261 |         const int ny = cy + kDy[k];
262 |         if (nx < 0 || ny < 0 || nx >= h2d.w || ny >= h2d.h) continue;
263 |         const int nidx = ny * h2d.w + nx;
264 |         if (blocked[static_cast<size_t>(nidx)]) continue;
265 |         const double nd = cur.dist + ((k < 4) ? step_straight : step_diag);
266 |         if (nd < h2d.dist[static_cast<size_t>(nidx)]) {
267 |           h2d.dist[static_cast<size_t>(nidx)] = static_cast<float>(nd);
268 |           pq.push({nd, nidx});
269 |         }
270 |       }
271 |     }
272 |     return h2d;
273 |   }
274 | 
275 |   int64_t stateKey(double x, double y, double yaw, int dir) const { // Pakuje (ix, iy, it, dir) w 1 klucz int64
276 |     const int64_t ix = static_cast<int64_t>(std::floor(x / xy_resolution_m_)) + 100000;
277 |     const int64_t iy = static_cast<int64_t>(std::floor(y / xy_resolution_m_)) + 100000;
278 |     double norm_yaw = wrapAngle(yaw);
279 |     if (norm_yaw < 0.0) norm_yaw += kTwoPi; // [0 .. 2*pi)
280 |     int64_t it = static_cast<int64_t>(std::floor((norm_yaw / kTwoPi) * yaw_bins_)) % yaw_bins_; // koszyk [0..23]
281 |     const int64_t idir = (dir >= 0) ? 1 : 0; // 1 = przód, 0 = tył
282 |     return ((ix * 200003LL + iy) * 64LL + it) * 2LL + idir;
283 |   }
284 | 
285 |   void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr goal_msg) { // Główny planer po dostaniu /goal_pose
286 |     if (!latest_costmap_) {
287 |       RCLCPP_WARN(get_logger(), "No /global_costmap/costmap received yet; cannot run Hybrid A*.");
288 |       return;
289 |     }
290 | 
291 |     const auto t0 = std::chrono::steady_clock::now();
292 |     const auto &grid = *latest_costmap_;
293 |     const std::string frame = grid.header.frame_id.empty() ? "map" : grid.header.frame_id;
294 | 
295 |     double sx = 0.0, sy = 0.0, syaw = 0.0; // startowa pozycja auta [m, m, rad]
296 |     if (!getRobotPose(frame, sx, sy, syaw)) {
297 |       RCLCPP_WARN(get_logger(), "Cannot get robot pose in frame '%s' for Hybrid A*.", frame.c_str());
298 |       return;
299 |     }
300 | 
301 |     const double gx = goal_msg->pose.position.x; // współrzędna X celu [m]
302 |     const double gy = goal_msg->pose.position.y; // współrzędna Y celu [m]
303 | 
304 |     // 1. Obliczenie heurystyki 2D z przeszkodami (Dijkstra od celu)
305 |     const auto h2d = computeHeuristic2D(grid, gx, gy);
306 | 
307 |     // 2. Inicjalizacja kolejki open i tablicy best_g dla 3D Hybrid A*
308 |     std::vector<Node3D> nodes;
309 |     nodes.reserve(8192);
310 | 
311 |     Node3D start_node;
312 |     start_node.x = sx;
313 |     start_node.y = sy;
314 |     start_node.yaw = wrapAngle(syaw);
315 |     start_node.g = 0.0;
316 |     start_node.h = h2d.query(sx, sy, gx, gy);
317 |     start_node.dir = 1;
318 |     start_node.steer_idx = 1;
319 |     start_node.parent = -1;
320 |     nodes.push_back(start_node);
321 | 
322 |     std::priority_queue<OpenItem, std::vector<OpenItem>, std::greater<OpenItem>> open;
323 |     open.push({start_node.h, 0});
324 | 
325 |     std::unordered_map<int64_t, double> best_g; // najlepszy znany koszt dla każdego koszyka 3D
326 |     best_g.reserve(16384);
327 |     best_g[stateKey(sx, sy, syaw, 1)] = 0.0;
328 | 
329 |     const std::array<double, 3> steers = {-max_steer_rad_, 0.0, max_steer_rad_}; // prawo (-0.5), prosto (0), lewo (+0.5)
330 |     const std::array<int, 2> dirs = {1, -1}; // +1 przód, -1 tył
331 |     const double ds = step_length_m_ / static_cast<double>(sub_steps_); // mały podkrok = 0.24 / 6 = 0.04 m
332 | 
333 |     int goal_idx = -1;
334 |     int best_fallback_idx = 0; // awaryjny węzeł najbliższy celu gdyby nie starczyło iteracji
335 |     double best_fallback_dist = std::hypot(gx - sx, gy - sy);
336 |     int expansions = 0; // licznik rozwiniętych węzłów [0 .. max_expansions_]
337 | 
338 |     while (!open.empty() && expansions < max_expansions_) {
339 |       const auto top = open.top();
340 |       open.pop();
341 |       const int cur_idx = top.idx;
342 |       const Node3D cur = nodes[static_cast<size_t>(cur_idx)];
343 | 
344 |       const double dist_to_goal = std::hypot(gx - cur.x, gy - cur.y);
345 |       if (dist_to_goal < best_fallback_dist) {
346 |         best_fallback_dist = dist_to_goal;
347 |         best_fallback_idx = cur_idx;
348 |       }
349 |       if (dist_to_goal <= goal_tolerance_m_) { // trafienie w promień celu (<= 0.32 m) -> koniec szukania!
350 |         goal_idx = cur_idx;
351 |         break;
352 |       }
353 | 
354 |       const int64_t cur_key = stateKey(cur.x, cur.y, cur.yaw, cur.dir);
355 |       auto it_best = best_g.find(cur_key);
356 |       if (it_best != best_g.end() && cur.g > it_best->second + 1e-5) {
357 |         continue; // przestarzały wpis w kolejce -> pomijamy
358 |       }
359 |       ++expansions;
360 | 
361 |       for (int dir : dirs) { // 2 kierunki x 3 skręty = 6 prymitywów ruchu
362 |         for (int s_idx = 0; s_idx < 3; ++s_idx) {
363 |           const double delta = steers[static_cast<size_t>(s_idx)];
364 |           const double tan_d = std::tan(delta);
365 | 
366 |           double nx = cur.x;
367 |           double ny = cur.y;
368 |           double nyaw = cur.yaw;
369 |           bool valid = true;
370 |           int arc_max_cost = 0;
371 | 
372 |           for (int step = 0; step < sub_steps_; ++step) { // całkowanie modelu rowerowego w 6 podkrokach
373 |             nx += static_cast<double>(dir) * ds * std::cos(nyaw);
374 |             ny += static_cast<double>(dir) * ds * std::sin(nyaw);
375 |             nyaw = wrapAngle(nyaw + static_cast<double>(dir) * (ds / wheelbase_m_) * tan_d);
376 | 
377 |             int c_step = 0;
378 |             if (!isPoseValid(grid, nx, ny, nyaw, c_step)) { // kolizja podwozia w 3 punktach
379 |               valid = false;
380 |               break;
381 |             }
382 |             if (c_step > arc_max_cost) arc_max_cost = c_step;
383 |           }
384 | 
385 |           if (!valid) continue;
386 | 
387 |           double step_cost = step_length_m_ * ((dir < 0) ? reverse_penalty_ : 1.0); // kara za cofanie (1.6x)
388 |           if (cur.parent >= 0 && dir != cur.dir) {
389 |             step_cost += switch_penalty_; // kara za zmianę biegu (+1.4)
390 |           }
391 |           if (s_idx != 1) {
392 |             step_cost += steer_penalty_ * step_length_m_; // lekka kara za skręt
393 |           }
394 |           if (cur.parent >= 0 && s_idx != cur.steer_idx) {
395 |             step_cost += 0.06 * static_cast<double>(std::abs(s_idx - cur.steer_idx)); // płynność skrętu
396 |           }
397 |           step_cost += cost_weight_ * static_cast<double>(arc_max_cost) * step_length_m_; // trzymanie się z dala od ścian
398 | 
399 |           const double ng = cur.g + step_cost;
400 |           const int64_t nkey = stateKey(nx, ny, nyaw, dir);
401 |           auto it = best_g.find(nkey);
402 |           if (it != best_g.end() && ng >= it->second - 1e-5) {
403 |             continue;
404 |           }
405 |           best_g[nkey] = ng;
406 | 
407 |           Node3D next_node;
408 |           next_node.x = nx;
409 |           next_node.y = ny;
410 |           next_node.yaw = nyaw;
411 |           next_node.g = ng;
412 |           next_node.h = h2d.query(nx, ny, gx, gy);
413 |           next_node.dir = dir;
414 |           next_node.steer_idx = s_idx;
415 |           next_node.parent = cur_idx;
416 | 
417 |           const int next_idx = static_cast<int>(nodes.size());
418 |           nodes.push_back(next_node);
419 |           // Lekka waga 1.15 przy heurystyce (Weighted A*) utrzymuje czas na RPi5 < 35 ms
420 |           open.push({ng + 1.15 * next_node.h, next_idx});
421 |         }
422 |       }
423 |     }
424 | 
425 |     const int target_idx = (goal_idx >= 0) ? goal_idx : best_fallback_idx;
426 | 
427 |     // 3. Odtworzenie łańcucha węzłów od celu do startu i zagęszczenie podkrokami co 4 cm
428 |     std::vector<int> chain;
429 |     for (int idx = target_idx; idx >= 0; idx = nodes[static_cast<size_t>(idx)].parent) {
430 |       chain.push_back(idx);
431 |     }
432 |     std::reverse(chain.begin(), chain.end());
433 | 
434 |     nav_msgs::msg::Path path_msg;
435 |     path_msg.header.stamp = this->now();
436 |     path_msg.header.frame_id = frame;
437 | 
438 |     int reverse_steps = 0; // licznik łuków na wstecznym
439 |     int gear_switches = 0; // licznik zmian biegu przód <-> tył
440 |     int prev_dir = 0;
441 | 
442 |     auto pushPose = [&](double px, double py, double pyaw, int dir) {
443 |       geometry_msgs::msg::PoseStamped ps;
444 |       ps.header = path_msg.header;
445 |       ps.pose.position.x = px;
446 |       ps.pose.position.y = py;
447 |       // Kodowanie biegu w osi Z (+0.02 = przód, -0.02 = tył) dla dwukierunkowego RPP (Regulated Pure Pursuit)
448 |       ps.pose.position.z = (dir >= 0) ? 0.02 : -0.02;
449 |       ps.pose.orientation.z = std::sin(0.5 * pyaw);
450 |       ps.pose.orientation.w = std::cos(0.5 * pyaw);
451 |       path_msg.poses.push_back(ps);
452 |     };
453 | 
454 |     if (chain.size() >= 2) {
455 |       for (size_t k = 1; k < chain.size(); ++k) {
456 |         const Node3D &from = nodes[static_cast<size_t>(chain[k - 1])];
457 |         const Node3D &to = nodes[static_cast<size_t>(chain[k])];
458 |         const double delta = steers[static_cast<size_t>(to.steer_idx)];
459 |         const double tan_d = std::tan(delta);
460 | 
461 |         if (to.dir < 0) ++reverse_steps;
462 |         if (prev_dir != 0 && to.dir != prev_dir) ++gear_switches;
463 |         prev_dir = to.dir;
464 | 
465 |         double px = from.x;
466 |         double py = from.y;
467 |         double pyaw = from.yaw;
468 |         if (k == 1) {
469 |           pushPose(px, py, pyaw, to.dir);
470 |         }
471 |         for (int step = 0; step < sub_steps_; ++step) {
472 |           px += static_cast<double>(to.dir) * ds * std::cos(pyaw);
473 |           py += static_cast<double>(to.dir) * ds * std::sin(pyaw);
474 |           pyaw = wrapAngle(pyaw + static_cast<double>(to.dir) * (ds / wheelbase_m_) * tan_d);
475 |           pushPose(px, py, pyaw, to.dir);
476 |         }
477 |       }
478 |     }
479 | 
480 |     // 4. Bezkolizyjne wygładzanie wewnątrz segmentów (start, meta i punkty zmiany biegu zostają sztywne)
481 |     if (path_msg.poses.size() >= 5) {
482 |       auto dirOf = [](const geometry_msgs::msg::PoseStamped &p) {
483 |         return (p.pose.position.z < 0.0) ? -1 : 1;
484 |       };
485 |       size_t seg_start = 0;
486 |       while (seg_start < path_msg.poses.size()) {
487 |         const int seg_dir = dirOf(path_msg.poses[seg_start]);
488 |         size_t seg_end = seg_start;
489 |         while (seg_end + 1 < path_msg.poses.size() && dirOf(path_msg.poses[seg_end + 1]) == seg_dir) {
490 |           ++seg_end;
491 |         }
492 |         if (seg_end > seg_start + 3) {
493 |           for (int iter = 0; iter < 6; ++iter) { // 6 przebiegów relaksacji punktów ku środkowi sąsiadów
494 |             for (size_t i = seg_start + 1; i < seg_end; ++i) {
495 |               const double mx = 0.5 * (path_msg.poses[i - 1].pose.position.x +
496 |                                        path_msg.poses[i + 1].pose.position.x);
497 |               const double my = 0.5 * (path_msg.poses[i - 1].pose.position.y +
498 |                                        path_msg.poses[i + 1].pose.position.y);
499 |               const double nx = path_msg.poses[i].pose.position.x + 0.35 * (mx - path_msg.poses[i].pose.position.x);
500 |               const double ny = path_msg.poses[i].pose.position.y + 0.35 * (my - path_msg.poses[i].pose.position.y);
501 |               const double tx = path_msg.poses[i + 1].pose.position.x - path_msg.poses[i - 1].pose.position.x;
502 |               const double ty = path_msg.poses[i + 1].pose.position.y - path_msg.poses[i - 1].pose.position.y;
503 |               double nyaw = std::atan2(ty, tx);
504 |               if (seg_dir < 0) nyaw = wrapAngle(nyaw + M_PI); // przy cofaniu przód patrzy odwrotnie (+180 deg)
505 |               int c_chk = 0;
506 |               if (isPoseValid(grid, nx, ny, nyaw, c_chk)) { // akceptujemy przesunięcie tylko jeśli brak kolizji
507 |                 path_msg.poses[i].pose.position.x = nx;
508 |                 path_msg.poses[i].pose.position.y = ny;
509 |                 path_msg.poses[i].pose.orientation.z = std::sin(0.5 * nyaw);
510 |                 path_msg.poses[i].pose.orientation.w = std::cos(0.5 * nyaw);
511 |               }
512 |             }
513 |           }
514 |         }
515 |         seg_start = seg_end + 1;
516 |       }
517 |     }
518 | 
519 |     const double plan_ms = std::chrono::duration<double, std::milli>(
520 |         std::chrono::steady_clock::now() - t0).count();
521 | 
522 |     std_msgs::msg::Float64 t_msg;
523 |     t_msg.data = plan_ms;
524 |     plan_time_pub_->publish(t_msg);
525 | 
526 |     if (path_msg.poses.size() >= 2) {
527 |       plan_pub_->publish(path_msg);
528 |       RCLCPP_INFO(
529 |           get_logger(),
530 |           "Hybrid A* %s in %.2f ms (exp=%d, pts=%zu, rev_arcs=%d, gear_switches=%d, goal_err=%.2fm)",
531 |           (goal_idx >= 0) ? "SUCCESS" : "PARTIAL",
532 |           plan_ms, expansions, path_msg.poses.size(), reverse_steps, gear_switches,
533 |           std::hypot(gx - path_msg.poses.back().pose.position.x,
534 |                      gy - path_msg.poses.back().pose.position.y));
535 |     } else {
536 |       RCLCPP_WARN(get_logger(), "Hybrid A* failed to expand from (%.2f, %.2f) -> (%.2f, %.2f) in %.2f ms",
537 |                   sx, sy, gx, gy, plan_ms);
538 |     }
539 |   }
540 | 
541 |   std::string costmap_topic_;
542 |   std::string goal_topic_;
543 |   std::string output_plan_topic_;
544 |   std::string base_frame_;
545 | 
546 |   double wheelbase_m_ = 0.26;
547 |   double max_steer_rad_ = 0.50;
548 |   double step_length_m_ = 0.24;
549 |   int sub_steps_ = 6;
550 |   double xy_resolution_m_ = 0.08;
551 |   int yaw_bins_ = 24;
552 |   double goal_tolerance_m_ = 0.32;
553 |   int obstacle_threshold_ = 82; // wartość domyślna pola (nadpisana na 62 w konstruktorze!)
554 |   double reverse_penalty_ = 2.0; // wartość domyślna pola (nadpisana na 1.6 w konstruktorze!)
555 |   double switch_penalty_ = 0.8; // wartość domyślna pola (nadpisana na 1.4 w konstruktorze!)
556 |   double steer_penalty_ = 0.08;
557 |   double cost_weight_ = 0.008; // wartość domyślna pola (nadpisana na 0.012 w konstruktorze!)
558 |   int max_expansions_ = 35000;
559 | 
560 |   tf2_ros::Buffer tf_buffer_;
561 |   tf2_ros::TransformListener tf_listener_;
562 | 
563 |   nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;
564 |   nav_msgs::msg::Odometry::SharedPtr latest_odom_;
565 | 
566 |   rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
567 |   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
568 |   rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
569 |   rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
570 |   rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr plan_time_pub_;
571 | };
572 | 
573 | }  // namespace rc_autonomy
574 | 
575 | int main(int argc, char **argv) {
576 |   rclcpp::init(argc, argv);
577 |   rclcpp::spin(std::make_shared<rc_autonomy::HybridAStarNode>());
578 |   rclcpp::shutdown();
579 |   return 0;
580 | }
```
