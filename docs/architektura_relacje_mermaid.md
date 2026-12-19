# Relacje całego systemu (EKF, SLAM, B-Spline, Hybrid A\*, Pure Pursuit)

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).

---

## 1. Diagram przepływu danych (Architektura ROS 2)

```mermaid
flowchart TD
    subgraph SENSORY["1. Sensoryka i Lokalizacja"]
        LIDAR["LiDAR 2D (LD19/D300)"] -->|/ldlidar_node/scan| RF2O["rf2o_laser_odometry\n(10 Hz, publish_tf=False)"]
        IMU["IMU Adafruit BNO085\n(bno085_imu_node)"] -->|/imu/data (yaw, vyaw)| EKF["EKF (robot_localization)\n30 Hz, 2D mode"]
        RF2O -->|/odom_rf2o (x,y,vx,vy,vyaw)| EKF
        EKF -->|/odometry/filtered\n+ TF: odom -> base_footprint| SLAM["SLAM Toolbox\n(online async)"]
        LIDAR -->|/ldlidar_node/scan| SLAM
        SLAM -->|/map + TF: map -> odom| COSTMAP["Nav2 Global Costmap\n(/global_costmap/costmap)"]
    end

    subgraph PLANOWANIE["2. Planowanie globalne (2 warianty do wyboru)"]
        GOAL["Cel z RViz (/goal_pose)"] --> NAV2["Wariant A: Nav2 Planner\n(/plan)"]
        COSTMAP --> NAV2
        NAV2 -->|/plan| BSPLINE["bspline_trajectory_node\n(C^2 B-Spline + kolizje)"]
        COSTMAP --> BSPLINE

        GOAL --> HYBRID["Wariant B: hybrid_astar_node\n(3D Hybrid A*, 6 łuków przód/tył)"]
        COSTMAP --> HYBRID
        EKF -.->|/odometry/filtered + TF| HYBRID
    end

    subgraph STEROWANIE["3. Śledzenie trasy i Warstwa wykonawcza"]
        BSPLINE -->|/smoothed_plan (z=0)| PP["pure_pursuit_node\n(20 Hz, Regulated Pure Pursuit)"]
        HYBRID -->|/hybrid_plan (z=+0.02 / -0.02)| PP
        EKF -->|/odometry/filtered + TF| PP
        LIDAR -->|/ldlidar_node/scan (E-Stop +/-20 deg)| PP
        PP -->|/cmd_vel_nav + /estop| MUX["twist_mux_node\n(priorytet RC vs Auto)"]
        MUX -->|/cmd_vel| BRIDGE["serial_bridge_node\n-> Arduino Nano (ESC + Serwo)"]
    end
```

---

## 2. Sekwencja działania od kliknięcia celu do ruchu auta

```mermaid
sequenceDiagram
    participant U as Operator (RViz)
    participant E as EKF + SLAM
    participant P as Planer (Hybrid A* lub Nav2+B-Spline)
    participant C as Pure Pursuit (20 Hz)
    participant A as Arduino Nano (ESC/Serwo)

    Note over E: Ciągła fuzja 30 Hz: rf2o + BNO085 -> /odometry/filtered + TF
    U->>P: Wyślij cel (/goal_pose)
    P->>E: Pobierz aktualną pozycję auta (TF / odom)
    P->>P: Wyznacz bezkolizyjną trasę (B-Spline lub Hybrid A* 3D)
    P->>C: Opublikuj /smoothed_plan lub /hybrid_plan
    loop Co 50 ms (20 Hz)
        C->>E: Pobierz (rx, ry, ryaw) i prędkość kątową wz
        C->>C: Wyznacz lookahead Ld(v), krzywiznę kappa, skręt delta i prędkość v
        C->>A: Wyślij /cmd_vel_nav (linear.x = v, angular.z = v*tan(delta)/L)
    end
```

---

## 3. Tabela tematów ROS 2 i ramek TF

| Moduł | Wejścia (tematy) | Wyjścia (tematy / TF) | Częstotliwość |
| :--- | :--- | :--- | :--- |
| **`rf2o_laser_odometry`** | `/ldlidar_node/scan` | `/odom_rf2o` (`publish_tf=False`) | 10 Hz |
| **`ekf_filter_node` (EKF)** | `/odom_rf2o`, `/imu/data` | `/odometry/filtered`, TF `odom -> base_footprint` | 30 Hz |
| **`slam_toolbox`** | `/ldlidar_node/scan`, TF `odom -> base_footprint` | `/map`, TF `map -> odom` | async |
| **`bspline_trajectory_node`** | `/plan`, `/global_costmap/costmap` | `/smoothed_plan`, `/bspline/metrics` | na żądanie |
| **`hybrid_astar_node`** | `/goal_pose`, `/global_costmap/costmap`, `/odometry/filtered` | `/hybrid_plan` (bieg w `Z`), `/hybrid_planner/plan_time_ms` | na żądanie (~10–35 ms) |
| **`pure_pursuit_node`** | `/smoothed_plan` lub `/hybrid_plan`, `/odometry/filtered`, `/ldlidar_node/scan` | `/cmd_vel_nav`, `/estop`, `/pure_pursuit/lookahead_point`, `/pure_pursuit/debug` | 20 Hz |

---

## 4. Szybka ściągawka — o co mogą zapytać na obronie?

- **EKF:** *Dlaczego `rf2o` ma `publish_tf: False`?* — Bo w drzewie TF każdy układ może mieć tylko jednego rodzica. Właścicielem `odom -> base_footprint` jest EKF, który łączy pozycję z LiDAR-a z dokładnym kątem `yaw` z IMU BNO085.
- **B-Spline:** *Jak zapewniasz, że wygładzona krzywa nie wejdzie w przeszkodę?* — Iteracyjny fallback: zaczynamy od `s = 0.5` i schodzimy co `0.1` do `0.0`, sprawdzając każdy punkt na `/global_costmap/costmap` (próg `< 50`).
- **Hybrid A\*:** *Dlaczego zwykły A\* 2D nie wystarcza dla auta RC?* — Bo auto z układem Ackermanna nie może obrócić się w miejscu (ma minimalny promień skrętu $R_{\min} = L / \tan(\delta_{\max}) \approx 0.48\text{ m}$). Hybrid A\* przeszukuje przestrzeń 3D $(x, y, \theta)$ po 6 kinematycznych łukach (przód/tył $\times$ lewo/prosto/prawo) i koduje bieg w osi `Z` (`+0.02` / `-0.02`).
- **Pure Pursuit:** *Jak zapobiegasz myszkowaniu na prostej i wypadaniu z zakrętów?* — Na prostej działa tłumienie żyroskopowe z `wz` + filtr EMA + ogranicznik szybkości serwa (`2.0 rad/s`), a w zakrętach prędkość jest ograniczana fizycznie z przyspieszenia dośrodkowego $v^2 |\kappa| \le 0.46\text{ m/s}^2$.

---

## 5. Jak wytłumaczyć wzory na głos (prosto, po ludzku)

### 1) Minimalny promień skrętu Ackermanna (Hybrid A\*)
$$R_{\min} = \frac{L}{\tan(\delta_{\max})}$$
- **Jak to powiedzieć:** *„Minimalny promień skrętu auta zależy od rozstawu osi $L$ (u mnie 26 cm) i maksymalnego kąta skrętu kół $\delta_{\max}$ (0.5 radiana). Im mocniej skręcę koła, tym mniejsze kółko zatoczy auto — u mnie wychodzi około 48 cm, więc Hybrid A\* nigdy nie planuje zakrętów ciaśniejszych niż te 48 cm.”*

### 2) Model rowerowy — obrót auta (Hybrid A\* i Pure Pursuit)
$$\omega = \frac{v \cdot \tan(\delta)}{L}$$
- **Jak to powiedzieć:** *„Prędkość kątowa $\omega$ (czyli jak szybko obraca się auto wokół własnej osi) jest proporcjonalna do prędkości jazdy $v$ i tangensa kąta skrętu kół $\delta$, podzielonego przez rozstaw osi $L$. Ten sam wzór działa też na wstecznym, bo gdy $v$ jest ujemne, auto obraca się w przeciwną stronę.”*

### 3) Krzywizna w Pure Pursuit
$$\kappa = \frac{2 \cdot y_{\text{local}}}{L_d^2}, \qquad \delta = \arctan(\kappa \cdot L)$$
- **Jak to powiedzieć:** *„Patrzymy na punkt na ścieżce oddalony o dystans $L_d$ (lookahead). Jeśli ten punkt jest po lewej albo prawej stronie auta ($y_{\text{local}}$), to ze wzoru $2 y_{\text{local}} / L_d^2$ wyliczamy krzywiznę łuku $\kappa$, który nas do niego doprowadzi, a z arcus tangensa dostajemy gotowy kąt skrętu kół $\delta$.”*

### 4) Hamowanie w zakrętach z przyspieszenia bocznego (Pure Pursuit)
$$v^2 \cdot |\kappa| \le a_{y,\max} \implies v = \sqrt{\frac{0.46}{|\kappa|}}$$
- **Jak to powiedzieć:** *„To zwykły wzór z fizyki na przyspieszenie dośrodkowe $v^2 / R$, bo krzywizna $\kappa$ to odwrotność promienia $1/R$. Ustawiłem limit przyczepności na $0.46\text{ m/s}^2$ — im ostrzejszy zakręt (większe $|\kappa|$), tym wolniej auto jedzie, żeby nie wpaść w poślizg.”*

### 5) Filtr wygładzający skręt EMA (Pure Pursuit)
$$\delta_{\text{filt}} = \alpha \cdot \delta_{\text{new}} + (1 - \alpha) \cdot \delta_{\text{prev}}$$
- **Jak to powiedzieć:** *„To wykładnicza średnia krocząca (EMA). Bierzemy 65% nowego skrętu i 35% poprzedniego — dzięki temu serwo nie szarpie kierownicą na boki przy drobnych szumach.”*

### 6) Wygładzanie punktów kontrolnych B-Spline
$$(I + \lambda D_2^T D_2) P = Q$$
- **Jak to powiedzieć:** *„$Q$ to stare, kanciaste punkty ścieżki, a $P$ to nowe, gładkie punkty kontrolne. Macierz $D_2$ mierzy 'kanciastość' (drugą pochodną), a parametr $\lambda$ decyduje, jak mocno ją wygładzamy. Im większe $\lambda$, tym gładsza trasa — a jeśli przy mocnym wygładzaniu trasa zahaczy o ścianę, po prostu zmniejszamy $\lambda$ i liczymy jeszcze raz.”*

### 7) Funkcja oceny węzła w Hybrid A\*
$$f = g + 1.15 \cdot h$$
- **Jak to powiedzieć:** *„$g$ to koszt drogi, którą już przejechaliśmy (z karami za cofanie, zmianę biegu i bliskość ścian), a $h$ to szacowana odległość do mety policzona wcześniej Dijkstrą 2D (omijającą ściany). Mnożnik 1.15 przy $h$ lekko faworyzuje węzły bliżej celu, dzięki czemu planer znajduje trasę w kilkanaście milisekund.”*

---

## 6. Słownik wszystkich skrótów (żeby nic nie zaskoczyło)

- **EKF** — *Extended Kalman Filter* (Rozszerzony Filtr Kalmana)
- **SLAM** — *Simultaneous Localization and Mapping* (jednoczesna lokalizacja i mapowanie)
- **IMU** — *Inertial Measurement Unit* (jednostka inercyjna: żyroskop + akcelerometr + magnetometr)
- **RF2O** — *Range Flow-based 2D Odometry* (odometria laserowa z kolejnych skanów LiDAR-a)
- **TF / TF2** — *Transform* (drzewo transformacji układów współrzędnych w ROS 2, np. `map -> odom -> base_footprint`)
- **CTE** — *Cross-Track Error* (błąd poprzeczny — odległość auta od najbliższego punktu ścieżki)
- **EMA** — *Exponential Moving Average* (wykładnicza średnia krocząca — prosty filtr dolnoprzepustowy)
- **E-Stop** — *Emergency Stop* (awaryjne zatrzymanie)
- **QoS** — *Quality of Service* (polityka dostarczania wiadomości w ROS 2, np. `reliable`, `transient_local`)
- **LU** — *Lower-Upper decomposition* (rozkład macierzy na dolno- i górnotrójkątną do szybkiego rozwiązywania układów równań)
- **$C^2$** — ciągłość klasy $C^2$ (ciągła pozycja, ciągła pierwsza pochodna = styczna, ciągła druga pochodna = krzywizna)
- **ESC** — *Electronic Speed Controller* (regulator obrotów silnika napędowego)
- **PWM** — *Pulse Width Modulation* (modulacja szerokości impulsu do sterowania serwem i ESC)

