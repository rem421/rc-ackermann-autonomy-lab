# RC Ackermann Autonomy — Lab, Benchmarks & Technical Docs

Dokumentacja techniczna, światy symulacyjne Gazebo, mapy 8 torów, surowe logi telemetrii oraz analiza wyników dla autonomicznego pojazdu RC w skali 1:10 o kinematyce Ackermanna ($L = 0{,}26\text{ m}$), zrealizowanego w ramach pracy magisterskiej na AGH.

> **Kod źródłowy (zamrożony jako załącznik do pracy magisterskiej):** [`rem421/rc-ackermann-autonomy`](https://github.com/rem421/rc-ackermann-autonomy)  
> **Interaktywna wizualizacja wygładzania trajektorii Hybrid A\* (GitHub Pages):** [`rem421.github.io/rc-ackermann-autonomy-lab`](https://rem421.github.io/rc-ackermann-autonomy-lab/)

<p align="center">
  <img src="assets/Samochodzik_caly1.png" alt="Pojazd RC 1:10 z Raspberry Pi 5, LiDAR LD19 i BNO085" width="48%">
  <img src="assets/arch_end_to_end.png" alt="Architektura End-to-End systemu percepcji i sterowania" width="48%">
</p>

---

## O co chodzi w projekcie

Podwozie RC 1:10 **nie posiada enkoderów kół** — lokalizację w czasie rzeczywistym realizuje fuzja odometrii laserowej (`rf2o_laser_odometry`, LiDAR 2D D300/LD19 @ 10 Hz) z jednostką IMU Adafruit BNO085 (I2C @ 50 Hz, koprocesor SH-2) w filtrze EKF (`robot_localization`) oraz `slam_toolbox`.

Na tym samym stosie (ROS 2 Jazzy, C++17, Raspberry Pi 5 + Arduino Nano jako warstwa hard real-time z watchdogiem 500 ms i radiowym fail-safe NRF24L01+) porównano bezpośrednio **3 podejścia do planowania i śledzenia trajektorii**:

| Wariant | Planista + regulator | Charakterystyka |
| :--- | :--- | :--- |
| **P1 — Nav2 Baseline** | `NavfnPlanner` (A\*) + `RegulatedPurePursuitController` | Referencyjny stos ROS 2 Nav2. Brak planowania kinematycznego z cofaniem. |
| **P2 — Custom B-Spline $C^2$** | A\* → wygładzanie B-sklejaną $C^2$ (`Eigen3`, kontrola mapy kosztów) + adaptacyjny Pure Pursuit | Ciągłość krzywizny, ograniczenie przyspieszenia bocznego ($a_y \le 0{,}46\text{ m/s}^2$), tłumienie żyroskopowe, hamulec `LiDAR E-Stop`. |
| **P3 — Custom Hybrid A\* 3D** | Przeszukiwanie $(x, y, \theta)$ po 6 łukach Ackermanna (przód/tył) + dwukierunkowy Pure Pursuit | Jako jedyny rozwiązuje manewry z cofaniem (*cusp* z pauzą zmiany biegu ESC + kierunkowy `LiDAR E-Stop`). |

---

## Wyniki benchmarku (7 torów, `suite_final_7tracks_ay046`)

Wszystkie 21 przebiegów zarejestrowano natywnym węzłem `nav_benchmark_logger` (20 Hz, `benchmarks/suite_final_7tracks_ay046/`).

### Podsumowanie przejazdów (`results_manifest.csv` + telemetria CSV)

| Tor | Scenariusz | Wariant | Status | Czas [s] | Dystans [m] | RMS CTE [cm] | Max CTE [cm] | Śr. $\|\dot{\delta}\|$ [rad/s] | Pętla [ms] |
| :--- | :--- | :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **Track 1** | Speed (proste + łuki) | P1 Nav2 | OK (4/4) | 26.20 | 15.82 | 6.7 | 38.2 | 0.19 | 0.17 |
| | | P2 B-Spline | OK (4/4) | **23.70** | 15.05 | 16.8 | 63.4 | 0.07 | 0.14 |
| | | P3 Hybrid A\* | OK (4/4) | 24.08 | 15.25 | **2.8** | **8.9** | **0.06** | 0.16 |
| **Track 2** | Zakręty 90° | P1 Nav2 | OK (5/5) | 24.70 | 15.07 | 5.8 | 22.5 | 0.28 | 0.17 |
| | | P2 B-Spline | OK (5/5) | **23.99** | 15.14 | 11.5 | 38.5 | 0.14 | 0.17 |
| | | P3 Hybrid A\* | OK (5/5) | 24.06 | 15.34 | **3.5** | **10.4** | **0.08** | 0.14 |
| **Track 3** | Szykana | P1 Nav2 | OK (4/4) | 15.77 | 8.90 | **6.8** | 24.5 | 0.27 | 0.25 |
| | | P2 B-Spline | OK (4/4) | **13.64** | 8.55 | 11.0 | 25.5 | 0.20 | 0.16 |
| | | P3 Hybrid A\* | OK (4/4) | 14.23 | 8.58 | 8.1 | **22.3** | **0.17** | 0.29 |
| **Track 4** | Omijanie przeszkód | P1 Nav2 | OK (4/4) | 14.43 | 7.39 | 3.2 | 13.4 | 0.23 | 0.23 |
| | | P2 B-Spline | OK (4/4) | **11.16** | 7.36 | **3.0** | **6.4** | **0.09** | 0.14 |
| | | P3 Hybrid A\* | OK (4/4) | 11.62 | 7.35 | 6.2 | 18.2 | 0.16 | 0.15 |
| **Track 5** | Ślepy zaułek (*trap*) | P1 Nav2 | `TIMEOUT` (0/3) | 50.00 | 1.52 | — | — | — | 0.30 |
| | | P2 B-Spline | `ESTOP` (0/3) | 4.00 | 0.71 | — | — | — | 0.24 |
| | | **P3 Hybrid A\*** | **OK (3/3)** | **17.81** | **9.07** | **6.0** | **15.3** | **0.24** | 0.26 |
| **Track 6** | Slalom | P1 Nav2 | OK (3/3) | **26.08** | 16.95 | **2.3** | **7.6** | 0.41 | 0.23 |
| | | P2 B-Spline | OK (3/3) | **26.08** | 16.64 | 5.2 | 9.8 | 0.17 | 0.10 |
| | | P3 Hybrid A\* | OK (3/3) | 26.47 | 16.55 | 4.6 | 11.1 | **0.16** | 0.07 |
| **Track 7** | Pętla F1 (~37 m) | P1 Nav2 | OK (8/8) | 59.79 | 36.73 | 5.9 | 31.3 | 0.32 | 0.17 |
| | | P2 B-Spline | OK (8/8) | **56.76** | 35.87 | 9.4 | 35.2 | 0.16 | 0.07 |
| | | P3 Hybrid A\* | OK (8/8) | 58.03 | 37.13 | **4.4** | **10.4** | **0.13** | 0.07 |

### Najważniejsze wnioski
- **Skuteczność 100% (7/7) wyłącznie dla P3 (Hybrid A\* 3D):** na torze `track5_trap` (ciasny ślepy zaułek wymagający cofnięcia) `Nav2` wpada w `TIMEOUT`, a `B-Spline` bezpiecznie zatrzymuje się na `LiDAR E-Stop` — wyłącznie `Hybrid A*` planuje i wykonuje manewr wycofania (17,81 s, 3/3 waypointy).
- **2–3× płynniejsza praca serwa skrętu (SG-5010):** średnia szybkość zmian kąta skrętu $|\dot{\delta}|$ spada z `0.19–0.41 rad/s` (Nav2) do `0.06–0.17 rad/s` (P2/P3), bez oscylacji na prostych i łukach.
- **Krótsze czasy przejazdu:** P2 (B-Spline) jest najszybszy na otwartych torach (np. **−22,7%** na `track4_obstacles`, **−13,5%** na `track3_chicane`, **−9,5%** na `track1_speed`), natomiast P3 (Hybrid A\*) łączy zbliżony czas z najniższym błędem poprzecznym (`2,8–4,4 cm` RMS CTE na torach 1, 2 i 7).
- **Czas pętli sterującej `< 0.3 ms`** w natywnym C++17 (przy cyklu 20 Hz = budżet 50 ms).

---

## Wykresy i trajektorie

![Podsumowanie metryk 7 torów](assets/bench_summary_metrics.png)

| Wyjście ze ślepego zaułka (`track5_trap`) | Pętla F1 (`track7_f1`, ~37 m) |
| :---: | :---: |
| ![Track 5 Trap](assets/bench_track5_trap.png) | ![Track 7 F1](assets/bench_track7_f1.png) |

| Czas przejazdu | Płynność skrętu ($\|\dot{\delta}\|$) | Zapas bezpieczeństwa (LiDAR) |
| :---: | :---: | :---: |
| ![Czas](assets/bench_summary_time.png) | ![Skręt](assets/bench_summary_steer.png) | ![Clearance](assets/bench_summary_clearance.png) |

### Wygładzanie trajektorii Hybrid A\* (Krok 6)
Klikalna wizualizacja w przeglądarce: **[index.html](https://rem421.github.io/rc-ackermann-autonomy-lab/)**

![Wygładzanie Hybrid A*](assets/diagram_hybrid_krok6_wygladzanie.png)

---

## Dokumentacja techniczna (`docs/`)

Komplet opracowań architektury, matematyki i komentarzy linia-po-linii do każdego węzła C++17:

- [SYSTEM_DESIGN.md](docs/SYSTEM_DESIGN.md) — pełna architektura sprzętowa (LiPo 4S, ESC, BNO085 I2C, LiDAR LD19, NRF24L01+, Arduino Nano) i programowa
- [architektura_relacje_mermaid.md](docs/architektura_relacje_mermaid.md) — grafy powiązań topików, TF2 i zależności węzłów ROS 2
- [hybrid_astar_wyjasnienie.md](docs/hybrid_astar_wyjasnienie.md) & [hybrid_astar_kod_z_komentarzami.md](docs/hybrid_astar_kod_z_komentarzami.md)
- [bspline_wyjasnienie.md](docs/bspline_wyjasnienie.md) & [bspline_kod_z_komentarzami.md](docs/bspline_kod_z_komentarzami.md)
- [ekf_wyjasnienie.md](docs/ekf_wyjasnienie.md) — fuzja `rf2o` + BNO085 w `robot_localization` bez enkoderów kół
- [pure_pursuit_kod_z_komentarzami.md](docs/pure_pursuit_kod_z_komentarzami.md) — dwukierunkowy Regulated Pure Pursuit + `LiDAR E-Stop`
- [bno085_imu_kod_z_komentarzami.md](docs/bno085_imu_kod_z_komentarzami.md) — natywny sterownik I2C CEVA SH-2
- [serial_bridge_kod_z_komentarzami.md](docs/serial_bridge_kod_z_komentarzami.md) & [twist_mux_kod_z_komentarzami.md](docs/twist_mux_kod_z_komentarzami.md)
- [nav_benchmark_logger_kod_z_komentarzami.md](docs/nav_benchmark_logger_kod_z_komentarzami.md)

---

## Zawartość repozytorium

```text
rc-ackermann-autonomy-lab/
├── index.html                                # Interaktywna wizualizacja Hybrid A* (GitHub Pages)
├── docs/                                     # 12 opracowań technicznych i komentarzy do kodu C++17
├── benchmarks/suite_final_7tracks_ay046/     # Manifest + 21 plików CSV telemetrii (20 Hz)
├── maps/                                     # Mapy zajętości (.pgm/.yaml) dla torów 1-8 + SLAM
├── worlds/                                   # Światy Gazebo Harmonic (.sdf) dla torów 1-8 + pokój SLAM
└── assets/                                   # Zdjęcie pojazdu, schematy i wykresy z badań
```

## Powiązane repozytoria
- Kod źródłowy (wersja z pracy magisterskiej): [`rem421/rc-ackermann-autonomy`](https://github.com/rem421/rc-ackermann-autonomy)
- Praca inżynierska (podwozie RC i elektronika): [`rem421/praca-inzynierska-rc-car`](https://github.com/rem421/praca-inzynierska-rc-car)
- Skrypty wdrożeniowe Raspberry Pi 5: [`rem421/my-rpi-scripts`](https://github.com/rem421/my-rpi-scripts)
