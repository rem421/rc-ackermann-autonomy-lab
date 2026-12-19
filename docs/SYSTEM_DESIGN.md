# System Design – Autonomiczny Pojazd RC (Raspberry Pi 5 + ROS 2 Jazzy + NixOS)

Dokument projektowy obejmujący architekturę sprzętową (**Hardware**), architekturę oprogramowania wraz ze specyfikacją plików do zaimplementowania (**Software**) oraz schemat pełnej integracji (**End-to-End**). Kod węzłów nie jest jeszcze pisany — dokument stanowi zatwierdzaną bazę przed implementacją.

---

## 1. Blok Hardware – Architektura sprzętowa, zasilanie i interfejsy

```mermaid
flowchart TB
    subgraph PWR["Zasilanie (2x LiPo DXF 4S 15,2V 6500mAh rownolegle)"]
        LIPO["Pakiet LiPo 4S (15,2 V)"]
        BEC_DCDC["Przetwornica DC-DC Step-Down (15,2V -> 5V)"]
    end

    subgraph POWER_RAIL["Tor wysokopradowy (Naped)"]
        ESC["ESC Hobbywing QuicRun WP 10BL120 G2 (120A)"]
        BLDC["Silnik BLDC RC D3548 (911W) + Przekladnia 5:1 + Rzeppa"]
        SERVO["Serwo skretu TowerPro SG-5010 (z BEC ESC)"]
    end

    subgraph LOW_LEVEL["Warstwa wykonawcza (Hard Real-Time)"]
        ARDUINO["Arduino Pro Mini (ATmega328P, 16 MHz, 5V)"]
        NRF_RX["Modul RF NRF24L01+ PA/LNA (SPI, piny 9/10)"]
    end

    subgraph REMOTE["Aparatura operatora (Fail-Safe)"]
        PILOT["Autorski Pilot RC (Arduino + OLED + NRF24L01+ PA/LNA)"]
    end

    subgraph HIGH_LEVEL["Warstwa percepcyjno-decyzyjna (RPi5)"]
        RPI5["Raspberry Pi 5 (8 GB RAM, BCM2712, Ubuntu 24.04 ARM64)"]
        LIDAR["LiDAR 2D D300 / LD19 (DToF, 360 deg)"]
        IMU["IMU Adafruit BNO085 (9-DoF, koprocesor SH-2)"]
    end

    subgraph BASE["Stacja bazowa (LAN)"]
        ROUTER["Router LAN ZTE (192.168.1.1)"]
        NIXOS["PC NixOS + GPU NVIDIA (enp3s0: 192.168.1.109)"]
    end

    LIPO -->|"15,2 V (tor mocy)"| ESC
    LIPO -->|"15,2 V"| BEC_DCDC
    ESC -->|"3-fazowe AC"| BLDC
    ESC -->|"BEC 5-6V + PWM (pin 2)"| SERVO
    BEC_DCDC -->|"5 V stabilizowane"| RPI5
    BEC_DCDC -->|"5 V stabilizowane"| ARDUINO

    PILOT <-->|"RF 2,4 GHz (0x421DEF2137LL, AUX1=AUTO/MANUAL)"| NRF_RX
    NRF_RX <-->|"SPI"| ARDUINO
    ARDUINO -->|"PWM 1000-2000 us (Timer1, piny 2/3)"| ESC
    ARDUINO -->|"PWM 1100-1900 us (Timer1)"| SERVO

    LIDAR -->|"USB-UART CP210x (/dev/ldlidar, 230400 bps)"| RPI5
    IMU -->|"I2C /dev/i2c-1 (Pin 1: 3.3V, Pin 3: SDA, Pin 5: SCL, Pin 6: GND)"| RPI5
    RPI5 -->|"UART ASCII 115200 bps (/dev/arduino_rc lub ttyAMA0)"| ARDUINO

    RPI5 <-->|"Wi-Fi 5 GHz (192.168.1.106)"| ROUTER
    ROUTER <-->|"Ethernet 1 Gbps"| NIXOS
```

### Kluczowe ustalenia sprzętowe (do dopilnowania przy montażu)
| Połączenie | Interfejs / Piny | Parametry | Uwagi krytyczne |
| :--- | :--- | :--- | :--- |
| **LiDAR D300/LD19 → RPi5** | USB–UART (`CP210x`) | `/dev/ldlidar`, `230400 bps` | Reguła `udev` już działa (`/dev/ldlidar -> ttyUSB0`) |
| **BNO085 → RPi5** | GPIO I2C (`/dev/i2c-1`) | Pin 1 (`3.3V`), Pin 3 (`SDA`), Pin 5 (`SCL`), Pin 6 (`GND`) | **Tylko 3.3V!** Adres `0x4A` (`DI` wolny); w `/boot/firmware/config.txt` dodać `dtparam=i2c_arm_baudrate=400000` (zalecenie Adafruit dla *clock stretching*) |
| **RPi5 → Arduino Pro Mini** | Osobny USB–UART (`CH340`/`FTDI`) lub GPIO UART | `/dev/arduino_rc`, `115200 bps` | **Nie używać `/dev/ttyUSB0` na sztywno** (zajęte przez LiDAR); dedykowany alias `udev` `/dev/arduino_rc` |
| **Pilot RC ↔ Arduino** | NRF24L01+ PA/LNA (SPI) | `250 kbps`, adres `0x421DEF2137LL` | **Bug do naprawy w `receiver.ino`:** obecnie ma adres `0xE8E8F0F0E1LL` zamiast `0x421DEF2137LL` z `transmitter.ino`! |
| **Przełącznik Fail-Safe** | `toggle_1` (`AUX1`) na pilocie → `ch5` w Arduino | `0` = MANUAL, `1` = AUTO | Brak radia `> 500 ms` lub brak UART `> 500 ms` w AUTO wymusza `1500 us` (STOP) |

#### Szczegółowe podłączenie Adafruit BNO085 → Raspberry Pi 5 (I2C)

| Pin na Adafruit BNO085 | Pin fizyczny na RPi 5 | Funkcja na RPi 5 | Uwagi |
| :--- | :--- | :--- | :--- |
| **`VIN`** | **Pin 1** (lub 17) | `3.3V` | **Wyłącznie 3.3V** (`VIN` zasila level-shifter i pull-upy 10 kΩ na `SDA`/`SCL`) |
| **`GND`** | **Pin 6** (lub 9) | `GND` | Wspólna masa |
| **`SDA`** | **Pin 3** | `GPIO 2 (SDA1)` | Linia danych I2C (`/dev/i2c-1`) |
| **`SCL`** | **Pin 5** | `GPIO 3 (SCL1)` | Linia zegarowa I2C (`/dev/i2c-1`) |
| **`3Vo`** | niepodłączony | — | Wyjście 3.3V ze stabilizatora (do 100 mA), nie podawać zasilania |
| **`P0`, `P1`** | niepodłączone | — | Domyślnie `LOW` → tryb **I2C** (nie lutować zworek z tyłu) |
| **`DI`** | niepodłączony | — | Wybór adresu I2C: wolny = `0x4A`, podciągnięty do 3.3V = `0x4B` |
| **`INT`, `RST`, `CS`** | niepodłączone (opcj.) | — | Niewymagane w bazowym I2C (opcjonalnie `RST` → GPIO 17 / Pin 11, `INT` → GPIO 27 / Pin 13) |

```text
          (strona karty SD / góra RPi 5)
         +-------------------------+
  3.3V ->|  1 [VIN]      2  (5V)   |
  SDA  ->|  3 [SDA]      4  (5V)   |
  SCL  ->|  5 [SCL]      6  [GND]  |<- GND
         |  7 (GPIO4)    8  (TXD)  |
         |  9 (GND)     10  (RXD)  |
         +-------------------------+
          (w stronę portów USB / dół)
```

Weryfikacja po podłączeniu (na RPi 5): `sudo apt install -y i2c-tools && i2cdetect -y 1` → oczekiwany adres **`4a`**.

#### Źródła dokumentacji i pinoutów sprzętowych
* **Adafruit BNO085 (Pinouts):** https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/pinouts
* **Adafruit BNO085 (Raspberry Pi I2C / Python):** https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/python-circuitpython
* **Raspberry Pi 5 GPIO 40-pin Header:** https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio-and-the-40-pin-header
* **LiDAR D300 / LD19 (Waveshare Wiki — podłączenie przez USB/CP2102 i pinout):** https://www.waveshare.com/wiki/DTOF_LIDAR_LD19
* **Sterownik ROS 2 LiDAR (`Myzhar/ldrobot-lidar-ros2`):** https://github.com/Myzhar/ldrobot-lidar-ros2
* **Arduino Pro Mini (Pinout & Docs):** https://docs.arduino.cc/retired/boards/arduino-pro-mini/
* **NRF24L01+ PA/LNA (Datasheet & Pinout):** https://eu.mouser.com/datasheet/2/297/NRSAS00020_1-2559917.pdf
* **ESC Hobbywing QuicRun WP 10BL120 G2:** https://www.hobbywing.com/en/uploads/file/20230512/7c5d76737f8af47d3afd2c9ed19a436d.pdf

---

## 2. Blok Software – Architektura węzłów ROS 2 i struktura plików

```mermaid
flowchart LR
    subgraph SENSORS["1. Percepcja (RPi5)"]
        LD["ldlidar_node (Lifecycle)\n/ldlidar_node/scan"]
        IMU_N["bno085_ros2_node.py (50 Hz)\n/imu/data"]
        RF2O["rf2o_laser_odometry (10-15 Hz)\n/odom_rf2o"]
    end

    subgraph LOCALIZATION["2. Estymacja i Mapa (RPi5)"]
        EKF["robot_localization (ekf_node, 30-50 Hz)\n/odometry/filtered + TF odom->base_link"]
        SLAM["slam_toolbox (mapping / localization)\n/map + TF map->odom"]
        MAPSRV["nav2_map_server (gotowa mapa .pgm/.yaml)\n/map (Transient Local)"]
    end

    subgraph PLANNING["3. Planowanie i Porownanie Algorytmow (RPi5)"]
        NAV2_PLAN["Nav2 Global Planner + Costmap\n/plan + /global_costmap/costmap"]
        VAR_A["WARIANT A (Baseline):\nNav2 RegulatedPurePursuitController"]
        BSPLINE["WARIANT B (Autorski):\nbspline_trajectory_node.py\n/smoothed_plan (C2, kolizje)"]
        PP["WARIANT B (Autorski):\npure_pursuit_node.py (20 Hz)\nAckermann + LiDAR E-Stop"]
    end

    subgraph ACTUATION["4. Arbitraz, Egzekucja i Telemetria"]
        MUX["twist_mux (Priorytety):\n100: E-Stop > 50: Teleop > 10: Nav\n-> /cmd_vel"]
        BRIDGE["serial_bridge_node.py\nASCII <v,delta> + Graceful Shutdown"]
        FW["Arduino receiver_autonomy.ino\nTryb UART/AUX1 + Watchdog 500ms + PWM"]
        LOG["nav_benchmark_logger.py\nEksport CSV (CTE, krzywizna, czas, CPU)"]
    end

    subgraph NIX_VIS["5. Stacja NixOS (Distrobox ros2)"]
        TELEOP["rc_keyboard_teleop.py (WASD / Space=STOP)\n/cmd_vel_teleop (ROS_STATIC_PEERS)"]
        RVIZ["RViz2 (OpenGL 4.5 NVIDIA)\nROS_STATIC_PEERS unicast"]
        EVAL["Skrypty analizy wykresow (Python/Matplotlib)\nGeneracja wykresow do pracy LaTeX"]
    end

    LD --> RF2O
    LD --> SLAM
    LD --> PP
    RF2O --> EKF
    IMU_N --> EKF
    EKF --> SLAM
    EKF --> NAV2_PLAN
    EKF --> VAR_A
    EKF --> PP
    SLAM --> NAV2_PLAN
    MAPSRV --> NAV2_PLAN

    NAV2_PLAN --> VAR_A
    NAV2_PLAN --> BSPLINE
    BSPLINE --> PP

    VAR_A -->|"/cmd_vel_nav (prio 10)"| MUX
    PP -->|"/cmd_vel_nav (prio 10)"| MUX
    TELEOP -.->|"/cmd_vel_teleop (prio 50)"| MUX
    MUX -->|"/cmd_vel"| BRIDGE
    BRIDGE -->|"UART 115200"| FW

    EKF --> LOG
    NAV2_PLAN --> LOG
    BSPLINE --> LOG
    PP --> LOG
    VAR_A --> LOG

    LD -.->|"DDS Unicast"| RVIZ
    SLAM -.->|"DDS Unicast"| RVIZ
    BSPLINE -.->|"DDS Unicast"| RVIZ
    LOG -.->|"CSV -> PDF/PNG"| EVAL
```

### Planowane pliki programistyczne (do utworzenia w kolejnych etapach)

```text
~/dev/ros2_ws/src/rc_autonomy/               # Główna paczka ROS 2 (Python/ament_python)
├── package.xml
├── setup.py
├── urdf/
│   └── rc_car.urdf.xacro                    # Model robota (L=0.26m, base_link -> ldlidar_link, imu_link)
├── config/
│   ├── ekf.yaml                             # robot_localization: fuzja /odom_rf2o + /imu/data
│   ├── slam_toolbox.yaml                    # Parametry SLAM Toolbox (tryb mapping & localization)
│   ├── nav2_baseline.yaml                   # Wariant A: standardowy Nav2 (SmacPlannerHybrid/NavFn + RPP)
│   ├── custom_nav.yaml                      # Wariant B: parametry B-Spline (s=0.5, gęstość 0.05m) i Pure Pursuit
│   ├── twist_mux.yaml                       # Priorytety sterowania: E-Stop (100) > Teleop (50) > Autonomia (10)
│   └── rviz_rc_car.rviz                     # Gotowy preset RViz2 dla stacji NixOS
├── maps/
│   └── test_track.pgm / test_track.yaml     # Zeskanowane i/lub wygenerowane mapy testowe 2D
├── launch/
│   ├── bringup_sensors.launch.py            # LiDAR + BNO085 + URDF/TF + rf2o + EKF + twist_mux + serial_bridge
│   ├── mapping.launch.py                    # bringup_sensors + slam_toolbox (mapowanie z jazdą klawiaturą)
│   ├── nav_variant_a_nav2.launch.py         # Wariant A: pełny standard Nav2 + logger CSV
│   └── nav_variant_b_custom.launch.py       # Wariant B: Nav2 Global Planner + B-Spline + Pure Pursuit + logger
└── rc_autonomy/
    ├── bno085_ros2_node.py                  # Odczyt I2C SH-2 (50 Hz) -> /imu/data (kwaterniony, gyro, acc)
    ├── bspline_trajectory_node.py           # Filtracja NumPy + C2 B-Spline + kontrola costmapy -> /smoothed_plan
    ├── pure_pursuit_node.py                 # Ackermann Pure Pursuit (20 Hz) + adaptacyjna prędkość + LiDAR E-Stop
    ├── rc_keyboard_teleop.py                # Sterowanie klawiaturą (WASD + Space=STOP) pod Ackermanna -> /cmd_vel_teleop
    ├── serial_bridge_node.py                # /cmd_vel -> UART <v,delta>\n + Graceful Shutdown <0.0,0.0>\n
    └── nav_benchmark_logger.py              # Rejestracja CSV (CTE, krzywizna, sterowanie, czasy pętli, CPU/RAM)

~/dev/rc_firmware/                           # Oprogramowanie mikrokontrolerów (Arduino C++)
├── transmitter/transmitter.ino              # Istniejący pilot RC (NRF24L01+, OLED, toggle_1 = tryb AUTO)
└── receiver_autonomy/receiver_autonomy.ino  # Rozszerzony odbiornik: tryb ROS-UART (bez pilota) lub arbitraż AUX1, Watchdog 500ms

~/dev/magisterka/analysis_scripts/           # Skrypty analizy wyników (NixOS)
└── plot_benchmarks.py                       # Wczytuje CSV z Wariantu A i B, liczy statystyki i generuje wykresy do LaTeX
```

---

## 3. Diagram pełnej integracji End-to-End (Hardware + Software + Operator)

```mermaid
flowchart TB
    subgraph ENV["Srodowisko fizyczne (Tor / Korytarz)"]
        PHYS["Geometria scian i przeszkod + dynamika podwozia Ackermanna"]
    end

    subgraph HW_SENS["Sensoryka pokladowa"]
        H_LIDAR["LiDAR D300/LD19 (USB /dev/ldlidar)"]
        H_IMU["IMU BNO085 (I2C /dev/i2c-1, 3.3V)"]
    end

    subgraph RPI_SW["Raspberry Pi 5 - ROS 2 Jazzy (High-Level)"]
        SW_PERC["Percepcja i Fuzja:\nldlidar_node + bno085_node + rf2o + EKF + SLAM/MapServer"]
        SW_DEC["Przelacznik eksperymentu:\nWariant A (Nav2) vs Wariant B (B-Spline + Pure Pursuit + E-Stop)"]
        SW_MUX["twist_mux (E-Stop > Teleop > Nav) + serial_bridge + benchmark_logger"]
    end

    subgraph ARDUINO_HW["Arduino Pro Mini (Low-Level Hard Real-Time)"]
        ARB{"Arbitraz & Watchdog 500ms\n(UART ROS2 lub Pilot RC AUX1)"}
        PWM_OUT["Timer1 PWM:\nESC (BLDC) + Serwo Ackermanna"]
    end

    subgraph OP["Operator (Sterowanie i Nadzor)"]
        PC["Stacja NixOS (Distrobox ros2)\nKlawiatura WASD (Teleop) + RViz2 + ros2 bag + Analiza CSV"]
        RC["Opcjonalny Pilot RC NRF24L01+\n(Sprzetowy Fail-Safe po naprawie)"]
    end

    PHYS -->|"Wiazka laserowa + przyspieszenia"| H_LIDAR
    PHYS -->|"Rotacja + przyspieszenia"| H_IMU
    H_LIDAR --> SW_PERC
    H_IMU --> SW_PERC
    SW_PERC --> SW_DEC
    SW_DEC -->|"/cmd_vel_nav (prio 10)"| SW_MUX
    PC -->|"Teleop /cmd_vel_teleop (prio 50)"| SW_MUX
    SW_MUX -->|"UART ASCII <v,delta>"| ARB
    RC -.->|"RF 2,4 GHz (opcjonalny priorytet)"| ARB
    ARB --> PWM_OUT
    PWM_OUT -->|"Ruch kol i naped"| PHYS

    SW_PERC <-->|"Wi-Fi / LAN (ROS_STATIC_PEERS)"| PC
    SW_DEC -.->|"Sciezki /plan, /smoothed_plan"| PC
    SW_MUX -.->|"Pliki CSV / ros2 bag"| PC
```
