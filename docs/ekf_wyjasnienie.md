# EKF (`ekf.yaml` + `slam_ekf.launch.py`) — prosto po ludzku, zmienne (min/maks), skróty i pełny kod

> Plik lokalny do prezentacji (nie jest nigdzie commitowany).  
> Oryginały: `ros2_ws/src/rc_autonomy/config/ekf.yaml` (38 linii) oraz `ros2_ws/src/rc_autonomy/launch/slam_ekf.launch.py` (81 linii)

---

## 1. O co chodzi w tym module? (prosto po ludzku)

W Twoim aucie RC nie ma enkoderów na kołach (bo model ma jeden napęd bezszczotkowy bez czujników Halla), więc skąd samochód wie, gdzie jest i jak szybko jedzie?  
Łączymy dwa różne czujniki za pomocą **EKF (Extended Kalman Filter — Rozszerzony Filtr Kalmana)** z gotowego pakietu ROS 2 `robot_localization`:

1. **Odometria laserowa RF2O (Range Flow-based 2D Odometry — odometria z kolejnych skanów LiDAR-a)** (`rf2o_laser_odometry_node`, `10 Hz`) — porównuje dwa kolejne skany 2D z LiDAR-a i zgaduje przesunięcie `(x, y)` oraz prędkości `(vx, vy, vyaw)` na temat `/odom_rf2o`.
2. **IMU (Inertial Measurement Unit — jednostka inercyjna) Adafruit BNO085** (`bno085_imu_node`, `50 Hz`) — daje czysty, odporny na wstrząsy kąt obrotu `yaw` i prędkość kątową `vyaw` w trybie **6-DOF (Six Degrees of Freedom — 6 stopni swobody, bez magnetometru)** na temat `/imu/data`.

Węzeł `ekf_filter_node` działa z częstotliwością **30 Hz**, skleja oba te sygnały w jeden spójny wynik i wystawia:
- temat `/odometry/filtered` (z którego czytają `hybrid_astar_node`, `pure_pursuit_node` i `nav_benchmark_logger`),
- transformację **TF (Transform — układ współrzędnych)** `odom -> base_footprint`.

Następnie **SLAM (Simultaneous Localization and Mapping — jednoczesna lokalizacja i mapowanie)** (`slam_toolbox`) buduje mapę i dokłada wyżej transformację `map -> odom`, korygując ewentualny dryft w dłuższym przejeździe.

---

## 2. Jak działa fuzja w EKF (na chłopski rozum)?

- **Predykcja (model ruchu):** EKF patrzy, jak auto jechało przed ułamkiem sekundy (prędkość i obrót) i przewiduje, gdzie znajdzie się po `33 ms` (przy `30 Hz`).
- **Korekta (pomiar z sensorów):** Kiedy wpada nowy pomiar z **RF2O (odometrii laserowej)** albo z **IMU (żyroskopu BNO085)**, EKF porównuje go z predykcją i robi *ważoną średnią* z wagami wynikającymi z macierzy kowariancji (im mniejsza niepewność sensora, tym bardziej mu ufa — dlatego kąt `yaw` bierze głównie z IMU, a pozycję `x, y` z RF2O).

---

## 3. Słownik parametrów (wartości domyślne / możliwe / min-maks)

### `ekf.yaml`
- `frequency` (`30.0` Hz; typowo `[10.0 .. 100.0]` Hz) — jak często EKF publikuje `/odometry/filtered` i `odom -> base_footprint`.
- `sensor_timeout` (`0.25` s; `> 0`) — po ilu sekundach bez wiadomości EKF przestaje czekać na spóźniony sensor i kręci samą predykcję.
- `two_d_mode` (`true`; możliwe `true` / `false`) — tryb płaski 2D (zeruje oś `Z`, `roll`, `pitch` oraz ich prędkości, bo auto jeździ po płaskiej podłodze).
- `transform_time_offset` (`0.0` s) i `transform_timeout` (`0.05` s) — tolerancja czasowa na opóźnienia drzewa **TF (Transform)**.
- `publish_tf` (`true`; `true` / `false`) — EKF jest jedynym węzłem publikującym `odom -> base_footprint`.
- `publish_acceleration` (`false`; `true` / `false`) — nie publikujemy oddzielnie przyspieszeń na `/accel/filtered`.
- `map_frame` (`"map"`), `odom_frame` (`"odom"`), `base_link_frame` (`"base_footprint"`), `world_frame` (`"odom"`) — `world_frame = odom` oznacza, że EKF wygładza lokalną odometrię, a mapę globalną domyka osobno **SLAM (Simultaneous Localization and Mapping)**.
- `odom0_config` (15 flag `true/false` dla: `[x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]`): włączone `x, y` oraz `vx, vy, vyaw` z **RF2O (odometrii laserowej)**. Kąt `yaw` jest `false`, żeby nie gryzł się z lepszym `yaw` z BNO085!
- `imu0_config` (15 flag `true/false`): włączone `yaw` i `vyaw` z **IMU (Inertial Measurement Unit)** BNO085.
- `imu0_relative` (`true`; `true` / `false`) — pierwszy pomiar z IMU po starcie staje się zerem (`yaw = 0`), żeby nie było skoku na starcie.
- `imu0_remove_gravitational_acceleration` (`false`) — bo `bno085_imu_node` i tak już podaje przyspieszenie bez grawitacji (i nie włączamy `ax/ay/az` w `imu0_config`).

---

## 4. O co mogą zapytać na obronie?

1. **Dlaczego w `slam_ekf.launch.py` węzeł `rf2o` ma ustawione `publish_tf: False`?**  
   Bo w drzewie **TF (Transform)** w ROS 2 każdy układ współrzędnych może mieć dokładnie jednego rodzica. Gdyby i `rf2o`, i `ekf_filter_node` publikowały `odom -> base_footprint`, w RViz2 i planerze pozycja auta skakałaby tam i z powrotem między dwoma różnymi źródłami. Dlatego `rf2o` tylko wysyła temat `/odom_rf2o`, a wyłącznym właścicielem transformacji `odom -> base_footprint` jest EKF.
2. **Dlaczego w `odom0_config` wyłączyłeś absolutny kąt `yaw` z RF2O, a zostawiłeś `yaw` z BNO085?**  
   Przy szybkim skręcie albo chwilowym braku cech w skanie LiDAR-a (np. długi gładki korytarz) odometria laserowa potrafi gubić obrót, podczas gdy żyroskop w BNO085 reaguje błyskawicznie w `50 Hz`. Połączenie `x, y, vx, vy` z LiDAR-a + `yaw, vyaw` z IMU daje dużo dokładniejszą lokalizację niż każdy z tych czujników osobno.
3. **Czemu `world_frame` w EKF to `odom`, a nie `map`?**  
   Bo w standardowej architekturze ROS 2 (REP-105) mamy dwa szczeble lokalizacji: płynną, ciągłą odometrię (`odom -> base_footprint`, za którą odpowiada EKF przy 30 Hz) oraz wolniejszą korektę skokową z zamknięciem pętli (`map -> odom`, za którą odpowiada **SLAM Toolbox**).

---

## 5. `ekf.yaml` z numerami linii i komentarzami (1:1 z oryginałem)

```yaml
01 | ekf_filter_node:
02 |   ros__parameters:
03 |     frequency: 30.0              # Częstotliwość fuzji EKF (Extended Kalman Filter) [Hz]
04 |     sensor_timeout: 0.25         # Timeout oczekiwania na spóźniony sensor [s]
05 |     two_d_mode: true             # Tryb 2D: ignoruje oś Z, roll i pitch (płaska podłoga)
06 |     transform_time_offset: 0.0   # Przesunięcie stempla czasowego TF (Transform) [s]
07 |     transform_timeout: 0.05      # Maks. czas czekania na transformację TF [s]
08 |     print_diagnostics: true      # Wypisuje diagnostykę błędów na /diagnostics
09 |     publish_tf: true             # EKF jako jedyny publikuje TF odom -> base_footprint
10 |     publish_acceleration: false  # Nie publikuj osobnego tematu przyspieszeń
11 | 
12 |     map_frame: map
13 |     odom_frame: odom
14 |     base_link_frame: base_footprint
15 |     world_frame: odom            # Układ odniesienia EKF (korektę map->odom robi SLAM)
16 | 
17 |     # Odometria laserowa RF2O (Range Flow-based 2D Odometry): bierzemy x, y, vx, vy, vyaw
18 |     odom0: /odom_rf2o
19 |     odom0_config: [true,  true,  false,   # x, y, z (Z wyłączone bo 2D)
20 |                    false, false, false,   # roll, pitch, yaw (yaw bierzemy z IMU!)
21 |                    true,  true,  false,   # vx, vy, vz
22 |                    false, false, true,    # vroll, vpitch, vyaw
23 |                    false, false, false]   # ax, ay, az
24 |     odom0_queue_size: 10
25 |     odom0_differential: false
26 |     odom0_relative: false
27 | 
28 |     # IMU (Inertial Measurement Unit) Adafruit BNO085 w 6-DOF (6 Degrees of Freedom): yaw + vyaw
29 |     imu0: /imu/data
30 |     imu0_config: [false, false, false,    # x, y, z
31 |                   false, false, true,     # roll, pitch, yaw (główne źródło orientacji)
32 |                   false, false, false,    # vx, vy, vz
33 |                   false, false, true,     # vroll, vpitch, vyaw (prędkość obrotu)
34 |                   false, false, false]    # ax, ay, az
35 |     imu0_queue_size: 20
36 |     imu0_differential: false
37 |     imu0_relative: true          # Zerowanie kąta yaw w momencie startu
38 |     imu0_remove_gravitational_acceleration: false
```

---

## 6. `slam_ekf.launch.py` z numerami linii i komentarzami (1:1 z oryginałem)

```python
01 | """Pełny start percepcji, fuzji EKF (Extended Kalman Filter: RF2O + BNO085) i SLAM Toolbox."""
02 | 
03 | import os
04 | 
05 | from ament_index_python.packages import get_package_share_directory
06 | from launch import LaunchDescription
07 | from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
08 | from launch.conditions import IfCondition
09 | from launch.launch_description_sources import PythonLaunchDescriptionSource
10 | from launch.substitutions import LaunchConfiguration
11 | from launch_ros.actions import Node
12 | 
13 | 
14 | def generate_launch_description():
15 |     pkg_share = get_package_share_directory("rc_autonomy")
16 |     slam_share = get_package_share_directory("slam_toolbox")
17 | 
18 |     ekf_config = os.path.join(pkg_share, "config", "ekf.yaml")
19 |     slam_config = os.path.join(pkg_share, "config", "slam_toolbox.yaml")
20 | 
21 |     launch_slam_arg = DeclareLaunchArgument(
22 |         "launch_slam",
23 |         default_value="true",
24 |         description="Launch slam_toolbox online async mapping",
25 |     )
26 | 
27 |     sensors_launch = IncludeLaunchDescription( # Uruchamia LiDAR LD19/D300 + bno085_imu_node
28 |         PythonLaunchDescriptionSource(
29 |             os.path.join(pkg_share, "launch", "bringup_sensors.launch.py")
30 |         )
31 |     )
32 | 
33 |     # Odometria laserowa RF2O (publish_tf=False, bo TF odom->base_footprint należy wyłącznie do EKF)
34 |     rf2o_node = Node(
35 |         package="rf2o_laser_odometry",
36 |         executable="rf2o_laser_odometry_node",
37 |         name="rf2o_laser_odometry",
38 |         output="screen",
39 |         parameters=[
40 |             {
41 |                 "laser_scan_topic": "/ldlidar_node/scan",
42 |                 "odom_topic": "/odom_rf2o",
43 |                 "publish_tf": False,
44 |                 "base_frame_id": "base_footprint",
45 |                 "odom_frame_id": "odom",
46 |                 "init_pose_from_topic": "",
47 |                 "freq": 10.0,
48 |             }
49 |         ],
50 |     )
51 | 
52 |     # Węzeł EKF (Extended Kalman Filter): fuzuje /odom_rf2o + /imu/data -> /odometry/filtered + TF
53 |     ekf_node = Node(
54 |         package="robot_localization",
55 |         executable="ekf_node",
56 |         name="ekf_filter_node",
57 |         output="screen",
58 |         parameters=[ekf_config],
59 |     )
60 | 
61 |     # SLAM (Simultaneous Localization and Mapping) Toolbox w trybie online async
62 |     slam_launch = IncludeLaunchDescription(
63 |         PythonLaunchDescriptionSource(
64 |             os.path.join(slam_share, "launch", "online_async_launch.py")
65 |         ),
66 |         condition=IfCondition(LaunchConfiguration("launch_slam")),
67 |         launch_arguments={
68 |             "slam_params_file": slam_config,
69 |             "use_sim_time": "false",
70 |         }.items(),
71 |     )
72 | 
73 |     return LaunchDescription(
74 |         [
75 |             launch_slam_arg,
76 |             sensors_launch,
77 |             rf2o_node,
78 |             ekf_node,
79 |             slam_launch,
80 |         ]
81 |     )
```
