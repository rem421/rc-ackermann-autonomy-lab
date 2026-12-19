# `bspline_trajectory_node.cpp` — prosto po ludzku, wzory na głos, zmienne (min/maks) i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginał: `ros2_ws/src/rc_autonomy/src/bspline_trajectory_node.cpp` (363 linie)

---

## 1. O co chodzi w tym pliku? (prosto po ludzku)

Ten węzeł ROS 2 (`BSplineTrajectoryNode`) bierze surową, kanciastą ścieżkę z planera globalnego (`/plan`, np. z Nav2 A\*/Dijkstra) i zamienia ją w **gładką krzywą B-Spline 3. stopnia (ciągłość $C^2$ — ciągłe położenie, styczna oraz krzywizna)** na temacie `/smoothed_plan`.

Co robi krok po kroku w `onPlan()` (linie 256–337):
1. **Odsiewa gęste punkty (`deduplicateAndDecimate`)** — wyrzuca punkty leżące bliżej siebie niż `0.08 m`, zostawiając początek i koniec.
2. **Wygładza punkty kontrolne z kontrolą kolizji** (pętla `for (double s = 0.5; s >= 0.0; s -= 0.1)`):
   - Rozwiązuje układ równań w **Eigen3 (biblioteka algebry liniowej)** $(I + \lambda D_2^T D_2) P = Q$, żeby zaokrąglić ostre zakręty bez ruszania startu i mety.
   - Rysuje gładką krzywą B-Spline 3. stopnia wzorem **Coxa–de Boora** co `0.05 m`.
   - Sprawdza każdy punkt na mapie kosztów (`/global_costmap/costmap`). Jeśli choć jeden punkt dotyka przeszkody ($\ge 50$), zmniejsza wygładzanie `s` o `0.1` i liczy od nowa. Gdy nawet `s = 0` nie daje rady, oddaje oryginalną ścieżkę (`fallback_used = true`).
3. **Dopisuje kąt jazdy (`yaw`)** ze stycznej `atan2(dy, dx)` i wysyła `/smoothed_plan` oraz metryki na `/bspline/metrics`.

---

## 2. Jak wytłumaczyć wzory na głos?

### 1) Wygładzanie punktów kontrolnych (linie 113–150)
$$(I + \lambda D_2^T D_2) P = Q, \qquad \lambda = \text{lambda\_scale} \cdot s^2$$
- **Jak powiedzieć:** *„$Q$ to stare, kanciaste punkty ścieżki, a $P$ to nowe, gładkie punkty kontrolne. Macierz $D_2$ (`[1, -2, 1]`) mierzy zgięcie na kolejnych trójkach punktów, czyli dyskretną drugą pochodną. Parametr $\lambda$ mówi, jak mocno karzemy to zgięcie — przy starcie dla $s = 0.5$ wychodzi $\lambda = 6.25$. Pierwszy i ostatni wiersz macierzy $A$ przybijamy jedynką na przekątnej, żeby start i meta nie drgnęły ani o milimetr.”*

### 2) Baza Coxa–de Boora krzywej B-Spline (linie 67–85, 183–195)
$$C(t) = \sum_{i=0}^{n-1} N_{i,3}(t) \cdot P_i, \qquad t \in [0, 1]$$
- **Jak powiedzieć:** *„Każdy punkt wygładzonej trasy to ważona średnia kilku sąsiednich punktów kontrolnych $P_i$. Wagi $N_{i,3}(t)$ liczy rekurencyjny wzór Coxa–de Boora dla stopnia $k = 3$. Dzięki zaciśniętemu wektorowi węzłów (`knots`, gdzie początek i koniec mają po $k+1$ zer i jedynek) krzywa startuje dokładnie w pierwszym punkcie i kończy w ostatnim.”*

### 3) Krzywizna Mengera — jak mierzymy ostrość zakrętów (linie 225–254)
$$\kappa = \frac{2 \cdot |(P_i - P_{i-1}) \times (P_{i+1} - P_i)|}{\|P_i - P_{i-1}\| \cdot \|P_{i+1} - P_i\| \cdot \|P_{i+1} - P_{i-1}\|}$$
- **Jak powiedzieć:** *„Żeby udowodnić na liczbach, że B-Spline wygładził trasę, biorę trzy kolejne punkty, liczę z nich pole trójkąta iloczynem wektorowym i wstawiam do wzoru na krzywiznę Mengera — czyli odwrotność promienia okręgu opisanego na tych trzech punktach. Na wyjściu dostaję maksymalną i średnią krzywiznę przed i po wygładzeniu.”*

---

## 3. Słownik zmiennych i parametrów (z zakresami min / maks / domyślne)

- `input_plan_topic_` (domyślnie `"/plan"`) — wejściowa ścieżka z planera.
- `output_plan_topic_` (domyślnie `"/smoothed_plan"`) — wyjściowa gładka ścieżka dla regulatora **RPP (Regulated Pure Pursuit)**.
- `costmap_topic_` (domyślnie `"/global_costmap/costmap"`) — mapa kosztów **OccupancyGrid (siatka zajętości)** `[0..100]` (albo `-1` = nieznane).
- `min_point_spacing_m_` (domyślnie `0.08` m) — minimalny odstęp między punktami po decymacji.
- `sample_resolution_m_` (domyślnie `0.05` m, twarde min w kodzie `0.01` m) — odstęp próbkowania wyjściowej krzywej.
- `initial_smoothing_s_` (domyślnie `0.5`) — początkowa siła wygładzania `s`; pętla schodzi **`[0.5 .. 0.0]`** co `0.1`.
- `smoothing_step_` (domyślnie `0.1`) — krok zmniejszania `s` przy wykryciu kolizji.
- `lambda_scale_` (domyślnie `25.0`) — mnożnik kary za krzywiznę ($\lambda = 25 \cdot s^2 \in [0.0 .. 6.25]$).
- `cost_threshold_` (domyślnie `50`, zakres costmapy `[0 .. 100]`) — próg kosztu traktowany jako przeszkoda (`50` odpowiada `127` w przestrzeni `0..254` Nav2).
- `k = 3` (stała) — stopień krzywej B-Spline (sześcienny = ciągłość **$C^2$ (ciągłość drugiej pochodnej)**).
- `t` (`[0.0 .. 1.0]`) — bezwymiarowy parametr wzdłuż krzywej.
- `knots` (długość `m = n + k + 1`, wartości `[0.0 .. 1.0]`) — zaciśnięty (*clamped*) wektor węzłów.
- `raw_max_k`, `smooth_max_k` (`>= 0` `[1/m]`) — maksymalna krzywizna Mengera przed i po wygładzeniu.
- `fallback_used` (`true` / `false`) — czy z powodu kolizji trzeba było wrócić do surowej trasy.
- `used_s` (`[0.0 .. 0.5]`) — wartość parametru `s`, przy której trasa przeszła bez kolizji.

---

## 4. O co mogą zapytać na obronie?

1. **Dlaczego B-Spline 3. stopnia ($k=3$), a nie stopnia 2. albo jeden wielomian przez wszystkie punkty?**  
   Bo $k=3$ gwarantuje **ciągłość $C^2$** (ciągłą krzywiznę $\kappa$, więc przednie koła nie dostają skokowych komend skrętu), a jednocześnie ma **własność lokalności** (przesunięcie jednego punktu wpływa tylko na sąsiednie segmenty) i nie wpada w oscylacje Rungego jak wielomian wysokiego stopnia.
2. **Co gwarantuje, że wygładzenie nie zetnie zakrętu przez ścianę?**  
   Iteracyjna pętla z `isCollisionFree()` (linie 278–288): zaczynamy od mocnego wygładzania `s = 0.5` i jeśli jakakolwiek próbka trafi w komórkę o koszcie $\ge 50$, zmniejszamy `s` o `0.1` aż do skutku (albo robimy bezpieczny fallback do surowej ścieżki).
3. **Dlaczego w `smoothControlPoints()` używasz `PartialPivLU` (rozkład **LU (Lower-Upper — rozkład na macierz dolno- i górnotrójkątną)**) zamiast odwracać macierz $A$?**  
   Bo rozwiązywanie układu `solver.solve(qx)` i `solver.solve(qy)` rozkładem LU robi się raz dla jednej macierzy $A$ (dla $x$ i $y$ jednocześnie), jest szybsze i znacznie stabilniejsze numerycznie niż liczenie $A^{-1}$.

---

## 5. Pełny kod z numerami linii i komentarzami

```cpp
001 | // Copyright 2026 Remigiusz Lesny
002 | // Optymalizator trajektorii B-Spline 3. stopnia (ciągłość C^2 — drugiej pochodnej) w C++17 + Eigen3
003 | // ze sprawdzaniem kolizji na OccupancyGrid (siatka zajętości) i iteracyjnym fallbackiem dla ROS 2 Jazzy.
004 | 
005 | #include <Eigen/Dense>
006 | 
007 | #include <algorithm>
008 | #include <chrono>
009 | #include <cmath>
010 | #include <memory>
011 | #include <string>
012 | #include <vector>
013 | 
014 | #include "geometry_msgs/msg/pose_stamped.hpp"
015 | #include "nav_msgs/msg/occupancy_grid.hpp"
016 | #include "nav_msgs/msg/path.hpp"
017 | #include "rclcpp/rclcpp.hpp"
018 | #include "std_msgs/msg/float64_multi_array.hpp"
019 | 
020 | namespace rc_autonomy {
021 | 
022 | struct Point2D { // Prosty punkt na płaszczyźnie XY [m]
023 |   double x = 0.0;
024 |   double y = 0.0;
025 | };
026 | 
027 | class BSplineTrajectoryNode : public rclcpp::Node {
028 | public:
029 |   BSplineTrajectoryNode() : Node("bspline_trajectory_node") {
030 |     input_plan_topic_ = this->declare_parameter<std::string>("input_plan_topic", "/plan"); // surowa trasa wejściowa
031 |     output_plan_topic_ = this->declare_parameter<std::string>("output_plan_topic", "/smoothed_plan"); // gładka trasa wyjściowa
032 |     costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap"); // costmapa 2D
033 | 
034 |     min_point_spacing_m_ = this->declare_parameter<double>("min_point_spacing_m", 0.08); // min. odstęp punktów po decymacji [m]
035 |     sample_resolution_m_ = this->declare_parameter<double>("sample_resolution_m", 0.05); // gęstość próbkowania krzywej [>= 0.01 m]
036 |     initial_smoothing_s_ = this->declare_parameter<double>("initial_smoothing_s", 0.5); // startowa siła wygładzania [0.5 .. 0.0]
037 |     smoothing_step_ = this->declare_parameter<double>("smoothing_step", 0.1); // krok osłabiania wygładzania przy kolizji
038 |     lambda_scale_ = this->declare_parameter<double>("lambda_scale", 25.0); // mnożnik kary za zgięcie (lambda = 25 * s^2)
039 |     // Wartości OccupancyGrid (siatki zajętości) są z zakresu 0..100 (50 odpowiada kosztowi 127 w skali 0..254 Nav2)
040 |     cost_threshold_ = this->declare_parameter<int>("cost_threshold", 50); // próg przeszkody [0 .. 100]
041 | 
042 |     auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(); // QoS (Quality of Service — jakość transmisji) z pamięcią ostatniej mapy
043 |     costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
044 |         costmap_topic_, map_qos,
045 |         [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
046 |           latest_costmap_ = msg;
047 |         });
048 | 
049 |     plan_sub_ = this->create_subscription<nav_msgs::msg::Path>( // odbiór surowego planu -> uruchamia onPlan()
050 |         input_plan_topic_, rclcpp::QoS(10),
051 |         std::bind(&BSplineTrajectoryNode::onPlan, this, std::placeholders::_1));
052 | 
053 |     smoothed_pub_ = this->create_publisher<nav_msgs::msg::Path>( // wyjściowa gładka ścieżka dla RPP (Regulated Pure Pursuit)
054 |         output_plan_topic_, rclcpp::QoS(10));
055 |     metrics_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>( // metryki krzywizny i czasu dla loggera
056 |         "/bspline/metrics", rclcpp::QoS(10));
057 | 
058 |     RCLCPP_INFO(
059 |         get_logger(),
060 |         "bspline_trajectory_node ready (%s -> %s | s=%.2f, step=%.2f, ds=%.2fm, cost_thr=%d)",
061 |         input_plan_topic_.c_str(), output_plan_topic_.c_str(),
062 |         initial_smoothing_s_, smoothing_step_, sample_resolution_m_, cost_threshold_);
063 |   }
064 | 
065 | private:
066 |   // Rekurencyjna funkcja bazowa Coxa-de Boora N_{i,k}(t) -> zwraca wagę z przedziału [0.0 .. 1.0]
067 |   static double coxDeBoor(int i, int k, double t, const std::vector<double> &knots) {
068 |     if (k == 0) { // warunek brzegowy (funkcja schodkowa 0 lub 1)
069 |       // Domknięcie prawego końca t = 1.0 w zaciśniętym (clamped) wektorze węzłów
070 |       if (t == knots.back() && knots[i] < knots[i + 1] && knots[i + 1] == knots.back()) {
071 |         return 1.0;
072 |       }
073 |       return (t >= knots[i] && t < knots[i + 1]) ? 1.0 : 0.0;
074 |     }
075 |     double val = 0.0;
076 |     const double d1 = knots[i + k] - knots[i];
077 |     if (d1 > 1e-12) {
078 |       val += ((t - knots[i]) / d1) * coxDeBoor(i, k - 1, t, knots);
079 |     }
080 |     const double d2 = knots[i + k + 1] - knots[i + 1];
081 |     if (d2 > 1e-12) {
082 |       val += ((knots[i + k + 1] - t) / d2) * coxDeBoor(i + 1, k - 1, t, knots);
083 |     }
084 |     return val;
085 |   }
086 | 
087 |   static double dist(const Point2D &a, const Point2D &b) { // Odległość euklidesowa 2D [m]
088 |     return std::hypot(b.x - a.x, b.y - a.y);
089 |   }
090 | 
091 |   static std::vector<Point2D> deduplicateAndDecimate( // Usuwa punkty bliżej niż min_spacing (zostawia start i metę)
092 |       const std::vector<Point2D> &pts, double min_spacing) {
093 |     if (pts.size() <= 2) {
094 |       return pts;
095 |     }
096 |     std::vector<Point2D> out;
097 |     out.reserve(pts.size());
098 |     out.push_back(pts.front());
099 |     for (size_t i = 1; i + 1 < pts.size(); ++i) {
100 |       if (dist(out.back(), pts[i]) >= min_spacing) {
101 |         out.push_back(pts[i]);
102 |       }
103 |     }
104 |     if (dist(out.back(), pts.back()) < 1e-4 && out.size() > 1) {
105 |       out.back() = pts.back();
106 |     } else {
107 |       out.push_back(pts.back());
108 |     }
109 |     return out;
110 |   }
111 | 
112 |   // Wygładzanie punktów kontrolnych z karą na 2. pochodną: (I + lambda * D2^T * D2) P = Q
113 |   std::vector<Point2D> smoothControlPoints(const std::vector<Point2D> &q, double s) const {
114 |     const int n = static_cast<int>(q.size()); // liczba punktów (wymaga n >= 4)
115 |     if (n < 4 || s <= 1e-6) {
116 |       return q;
117 |     }
118 | 
119 |     const double lambda = lambda_scale_ * s * s; // siła wygładzania [0.0 .. 6.25] dla s z [0..0.5]
120 |     Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n); // macierz jednostkowa I (n x n)
121 |     Eigen::MatrixXd D2 = Eigen::MatrixXd::Zero(n - 2, n); // operator 2. różnicy [1, -2, 1]
122 |     for (int i = 0; i < n - 2; ++i) {
123 |       D2(i, i) = 1.0;
124 |       D2(i, i + 1) = -2.0;
125 |       D2(i, i + 2) = 1.0;
126 |     }
127 |     A += lambda * (D2.transpose() * D2);
128 | 
129 |     // Przypięcie dokładnie pierwszego i ostatniego punktu (brak ruchu startu i mety)
130 |     A.row(0).setZero();
131 |     A(0, 0) = 1.0;
132 |     A.row(n - 1).setZero();
133 |     A(n - 1, n - 1) = 1.0;
134 | 
135 |     Eigen::VectorXd qx(n), qy(n);
136 |     for (int i = 0; i < n; ++i) {
137 |       qx(i) = q[i].x;
138 |       qy(i) = q[i].y;
139 |     }
140 | 
141 |     const Eigen::PartialPivLU<Eigen::MatrixXd> solver(A); // rozkład LU (Lower-Upper — dolno/górnotrójkątny)
142 |     const Eigen::VectorXd px = solver.solve(qx);
143 |     const Eigen::VectorXd py = solver.solve(qy);
144 | 
145 |     std::vector<Point2D> ctrl(n);
146 |     for (int i = 0; i < n; ++i) {
147 |       ctrl[i] = {px(i), py(i)};
148 |     }
149 |     return ctrl;
150 |   }
151 | 
152 |   // Próbkuje zaciśniętą (clamped) krzywą B-Spline stopnia k=3 co sample_resolution_m_ [m]
153 |   std::vector<Point2D> evaluateCubicBSpline(const std::vector<Point2D> &ctrl) const {
154 |     const int n = static_cast<int>(ctrl.size());
155 |     constexpr int k = 3; // stopień krzywej (3 = sześcienna, ciągłość C^2 — ciągła krzywizna)
156 |     if (n < k + 1) {
157 |       return ctrl;
158 |     }
159 | 
160 |     double approx_len = 0.0; // przybliżona długość łamanej kontrolnej [m]
161 |     for (int i = 1; i < n; ++i) {
162 |       approx_len += dist(ctrl[i - 1], ctrl[i]);
163 |     }
164 |     const int num_samples = std::max( // liczba próbek wyjściowych (>= n, min. krok 0.01 m)
165 |         n, static_cast<int>(std::ceil(approx_len / std::max(sample_resolution_m_, 0.01))) + 1);
166 | 
167 |     // Zaciśnięty (clamped) równomierny wektor węzłów o długości m = n + k + 1 w [0.0 .. 1.0]
168 |     const int m = n + k + 1;
169 |     std::vector<double> knots(m, 0.0);
170 |     const int internal_spans = n - k;
171 |     for (int i = 0; i < m; ++i) {
172 |       if (i <= k) {
173 |         knots[i] = 0.0;
174 |       } else if (i >= n) {
175 |         knots[i] = 1.0;
176 |       } else {
177 |         knots[i] = static_cast<double>(i - k) / static_cast<double>(internal_spans);
178 |       }
179 |     }
180 | 
181 |     std::vector<Point2D> curve;
182 |     curve.reserve(static_cast<size_t>(num_samples));
183 |     for (int s_idx = 0; s_idx < num_samples; ++s_idx) {
184 |       const double t = static_cast<double>(s_idx) / static_cast<double>(num_samples - 1); // parametr t w [0.0 .. 1.0]
185 |       double x = 0.0;
186 |       double y = 0.0;
187 |       for (int i = 0; i < n; ++i) {
188 |         const double b = coxDeBoor(i, k, t, knots); // waga N_{i,3}(t) w [0.0 .. 1.0]
189 |         if (b > 0.0) {
190 |           x += b * ctrl[i].x;
191 |           y += b * ctrl[i].y;
192 |         }
193 |       }
194 |       curve.push_back({x, y});
195 |     }
196 |     return curve;
197 |   }
198 | 
199 |   bool isCollisionFree(const std::vector<Point2D> &pts) const { // true jeśli żaden punkt nie ma kosztu >= 50
200 |     if (!latest_costmap_ || latest_costmap_->info.resolution <= 0.0f) {
201 |       return true;
202 |     }
203 |     const auto &info = latest_costmap_->info;
204 |     const double ox = info.origin.position.x;
205 |     const double oy = info.origin.position.y;
206 |     const double res = static_cast<double>(info.resolution);
207 |     const int width = static_cast<int>(info.width);
208 |     const int height = static_cast<int>(info.height);
209 | 
210 |     for (const auto &p : pts) {
211 |       const int gx = static_cast<int>(std::floor((p.x - ox) / res));
212 |       const int gy = static_cast<int>(std::floor((p.y - oy) / res));
213 |       if (gx < 0 || gy < 0 || gx >= width || gy >= height) {
214 |         continue;
215 |       }
216 |       const int8_t cell = latest_costmap_->data[static_cast<size_t>(gy * width + gx)]; // koszt komórki [-1 .. 100]
217 |       if (cell >= cost_threshold_) { // trafienie w przeszkodę (>= 50) -> odrzuć kandydata
218 |         return false;
219 |       }
220 |     }
221 |     return true;
222 |   }
223 | 
224 |   // Statystyki krzywizny Mengera: zwraca parę (max_kappa, mean_kappa) [>= 0, jednostka 1/m]
225 |   static std::pair<double, double> computeCurvatureStats(const std::vector<Point2D> &pts) {
226 |     if (pts.size() < 3) {
227 |       return {0.0, 0.0};
228 |     }
229 |     double max_k = 0.0;
230 |     double sum_k = 0.0;
231 |     int count = 0;
232 |     for (size_t i = 1; i + 1 < pts.size(); ++i) {
233 |       const double ax = pts[i].x - pts[i - 1].x;
234 |       const double ay = pts[i].y - pts[i - 1].y;
235 |       const double bx = pts[i + 1].x - pts[i].x;
236 |       const double by = pts[i + 1].y - pts[i].y;
237 |       const double cx = pts[i + 1].x - pts[i - 1].x;
238 |       const double cy = pts[i + 1].y - pts[i - 1].y;
239 | 
240 |       const double la = std::hypot(ax, ay); // długość pierwszego boku trójkąta [m]
241 |       const double lb = std::hypot(bx, by); // długość drugiego boku trójkąta [m]
242 |       const double lc = std::hypot(cx, cy); // długość podstawy trójkąta [m]
243 |       const double denom = la * lb * lc;
244 |       if (denom < 1e-9) {
245 |         continue;
246 |       }
247 |       const double cross = std::abs(ax * by - ay * bx); // 2 x pole trójkąta z iloczynu wektorowego
248 |       const double k = (2.0 * cross) / denom; // krzywizna Mengera kappa = 1 / R [1/m]
249 |       max_k = std::max(max_k, k);
250 |       sum_k += k;
251 |       ++count;
252 |     }
253 |     return {max_k, count > 0 ? (sum_k / static_cast<double>(count)) : 0.0};
254 |   }
255 | 
256 |   void onPlan(const nav_msgs::msg::Path::SharedPtr msg) { // Główny callback po otrzymaniu surowego /plan
257 |     const auto t_start = std::chrono::steady_clock::now();
258 | 
259 |     if (msg->poses.size() < 2) {
260 |       smoothed_pub_->publish(*msg);
261 |       return;
262 |     }
263 | 
264 |     std::vector<Point2D> raw_pts;
265 |     raw_pts.reserve(msg->poses.size());
266 |     for (const auto &ps : msg->poses) {
267 |       raw_pts.push_back({ps.pose.position.x, ps.pose.position.y});
268 |     }
269 | 
270 |     const auto [raw_max_k, raw_mean_k] = computeCurvatureStats(raw_pts);
271 |     const auto decimated = deduplicateAndDecimate(raw_pts, min_point_spacing_m_); // odsiew co 0.08 m
272 | 
273 |     std::vector<Point2D> chosen = raw_pts;
274 |     bool fallback_used = true; // true jeśli nawet s=0 kolidowało i oddajemy raw_pts
275 |     double used_s = 0.0; // użyte s z [0.0 .. 0.5]
276 | 
277 |     if (decimated.size() >= 4) { // Pętla iteracyjnego osłabiania wygładzania: s = 0.5, 0.4, ..., 0.0
278 |       for (double s = initial_smoothing_s_; s >= -1e-6; s -= smoothing_step_) {
279 |         const double clamped_s = std::max(0.0, s);
280 |         const auto ctrl = smoothControlPoints(decimated, clamped_s);
281 |         const auto candidate = evaluateCubicBSpline(ctrl);
282 |         if (isCollisionFree(candidate)) {
283 |           chosen = candidate;
284 |           fallback_used = false;
285 |           used_s = clamped_s;
286 |           break;
287 |         }
288 |       }
289 |     }
290 | 
291 |     // Budowa wyjściowego nav_msgs/Path z analityczną orientacją stycznej yaw = atan2(dy, dx)
292 |     nav_msgs::msg::Path out;
293 |     out.header = msg->header;
294 |     out.poses.reserve(chosen.size());
295 | 
296 |     for (size_t i = 0; i < chosen.size(); ++i) {
297 |       geometry_msgs::msg::PoseStamped ps;
298 |       ps.header = msg->header;
299 |       ps.pose.position.x = chosen[i].x;
300 |       ps.pose.position.y = chosen[i].y;
301 |       ps.pose.position.z = 0.0; // Z = 0.0 oznacza jazdę do przodu
302 | 
303 |       double dx = 1.0, dy = 0.0;
304 |       if (i + 1 < chosen.size() && i > 0) { // różnica centralna w środku ścieżki
305 |         dx = chosen[i + 1].x - chosen[i - 1].x;
306 |         dy = chosen[i + 1].y - chosen[i - 1].y;
307 |       } else if (i + 1 < chosen.size()) { // różnica w przód na starcie
308 |         dx = chosen[i + 1].x - chosen[i].x;
309 |         dy = chosen[i + 1].y - chosen[i].y;
310 |       } else if (i > 0) { // różnica wstecz na mecie
311 |         dx = chosen[i].x - chosen[i - 1].x;
312 |         dy = chosen[i].y - chosen[i - 1].y;
313 |       }
314 |       const double yaw = std::atan2(dy, dx); // kąt styczny do ścieżki [-pi .. pi] rad
315 |       ps.pose.orientation.z = std::sin(0.5 * yaw); // kwaternion obrotu 2D wokół osi Z
316 |       ps.pose.orientation.w = std::cos(0.5 * yaw);
317 |       out.poses.push_back(ps);
318 |     }
319 | 
320 |     const auto [smooth_max_k, smooth_mean_k] = computeCurvatureStats(chosen);
321 |     const double solve_ms = std::chrono::duration<double, std::milli>( // czas obliczeń [ms]
322 |         std::chrono::steady_clock::now() - t_start).count();
323 | 
324 |     smoothed_pub_->publish(out);
325 | 
326 |     std_msgs::msg::Float64MultiArray metrics; // wektor 7 metryk na temat /bspline/metrics
327 |     metrics.data = {
328 |         raw_max_k, smooth_max_k, raw_mean_k, smooth_mean_k,
329 |         solve_ms, fallback_used ? 1.0 : 0.0, used_s};
330 |     metrics_pub_->publish(metrics);
331 | 
332 |     RCLCPP_INFO(
333 |         get_logger(),
334 |         "Smoothed path: %zu -> %zu pts | kappa_max: %.2f -> %.2f [1/m] | s=%.2f | fallback=%s | %.2f ms",
335 |         raw_pts.size(), chosen.size(), raw_max_k, smooth_max_k, used_s,
336 |         fallback_used ? "YES" : "NO", solve_ms);
337 |   }
338 | 
339 |   std::string input_plan_topic_;
340 |   std::string output_plan_topic_;
341 |   std::string costmap_topic_;
342 |   double min_point_spacing_m_ = 0.08;
343 |   double sample_resolution_m_ = 0.05;
344 |   double initial_smoothing_s_ = 0.5;
345 |   double smoothing_step_ = 0.1;
346 |   double lambda_scale_ = 25.0;
347 |   int cost_threshold_ = 50;
348 | 
349 |   nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;
350 |   rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
351 |   rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
352 |   rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr smoothed_pub_;
353 |   rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_pub_;
354 | };
355 | 
356 | }  // namespace rc_autonomy
357 | 
358 | int main(int argc, char **argv) {
359 |   rclcpp::init(argc, argv);
360 |   rclcpp::spin(std::make_shared<rc_autonomy::BSplineTrajectoryNode>());
361 |   rclcpp::shutdown();
362 |   return 0;
363 | }
```
