# Jak działa Hybrid A* 3D w naszym kodzie (prosto i konkretnie)

Plik źródłowy na GitHubie: [hybrid_astar_node.cpp](file:///home/rem/dev/rc-ackermann-autonomy/ros2_ws/src/rc_autonomy/src/hybrid_astar_node.cpp)

---

## 1. O co w tym w ogóle chodzi? (w 3 zdaniach)

1. Zwykły A* i B-Spline potrafią planować **tylko jazdę do przodu** — gdy auto wjedzie w ślepą kieszeń węższą niż średnica zawracania, utyka.
2. **Hybrid A* 3D** nie szuka drogi po samych kratkach $(x, y)$, tylko po stanach **$(x, y, \theta)$** (pozycja + kierunek ustawienia auta) i w każdym kroku sprawdza **6 fizycznie wykonalnych łuków samochodu** (skręt w lewo, prosto, w prawo — zarówno do przodu, jak i na biegu wstecznym).
3. Wynik publikuje na `/hybrid_plan`, kodując kierunek jazdy w polu `z` (`+0.02` przód, `-0.02` tył), żeby regulator `pure_pursuit_node` wiedział, kiedy się zatrzymać i wrzucić wsteczny.

---

## 2. Schemat działania krok po kroku

```text
Cel z /goal_pose + aktualna pozycja auta z TF2 (x, y, yaw)
        │
        ▼
[1] Mapa odległości 2D Dijkstra (siatka 6 cm, od celu do każdego pola)
    → uczy planistę, gdzie są ściany i którędy jest wyjście z kieszeni
        │
        ▼
[2] Pętla Hybrid A* 3D (siatka 8 cm, 24 kierunki co 15°)
    ├── sprawdza 6 łuków: 3 kąty skrętu × (przód / tył)
    ├── dla każdego łuku bada 3 punkty podwozia (tył, środek, zderzak)
    └── nakłada kary: za cofanie, za zmianę biegu i za ostre skręty
        │
        ▼
[3] Odtworzenie ścieżki + zakodowanie biegu w osi Z (+0.02 / -0.02)
        │
        ▼
[4] Lekkie wygładzenie wewnątrz segmentów (punkty zmiany biegu stoją w miejscu)
        │
        ▼
Publikacja gotowej trasy na /hybrid_plan
```

---

## 3. Która część kodu za co odpowiada?

### A. Start węzła i parametry auta (`HybridAStarNode`, linie 73–124)
- Ustawia geometrię pojazdu: rozstaw osi `wheelbase_m = 0.26 m`, maksymalny skręt `max_steer_rad = 0.50 rad` (promień skrętu ok. `0.48 m`).
- Ustawia siatkę przeszukiwania 3D: kratka `xy_resolution_m = 0.08 m` (`8 cm`) i `yaw_bins = 24` kierunki (co `15°`).
- Ustawia kary za manewry: `reverse_penalty = 1.6` (cofanie jest droższe niż jazda przodem), `switch_penalty = 1.4` (kara za zmianę biegu), `steer_penalty = 0.08`.
- Subskrybuje `/global_costmap/costmap`, `/odometry/filtered` oraz `/goal_pose` (wywołuje `onGoal`).

---

### B. Skąd auto wie, gdzie stoi? (`getRobotPose`, linie 127–148)
- Najpierw pyta `TF2` o pozycję `base_footprint` na mapie `map`.
- Gdyby transformacja `TF2` chwilowo nie była dostępna, awaryjnie bierze pozycję z `/odometry/filtered`.

---

### C. Sprawdzanie kolizji całego podwozia (`isPoseValid` i `getCellCost`, linie 151–182)
- Samochód nie jest punktem — ma długość.
- Funkcja `isPoseValid` sprawdza na mapie kosztów **3 punkty wzdłuż osi auta** (`kOffsets = {-0.03, 0.13, 0.27}` m — czyli tylną oś, środek i przedni zderzak).
- Jeśli w którymkolwiek z tych 3 punktów koszt $\ge 62$ (`obstacle_threshold`), pozycja jest odrzucana.

---

### D. „Nawigacja po ścianach”, czyli heurystyka 2D (`computeHeuristic2D`, linie 185–273)
- **Po co:** Gdyby Hybrid A* patrzył tylko na odległość w linii prostej do celu, w ślepej kieszeni pchałby się prosto w ścianę.
- **Co robi:** Zmniejsza mapę 2-krotnie (z `3 cm` na `6 cm`, żeby było błyskawicznie) i puszcza klasycznego **Dijkstrę 2D od celu wstecz**.
- Dzięki temu każde pole na mapie dostaje prawdziwą odległość do celu z ominięciem ścian — planista od razu „wie”, że ze ślepej kieszeni trzeba wycofać.

---

### E. Główna pętla planowania 3D (`onGoal`, linie 285–425)
To serce algorytmu:
1. Liczy heurystykę 2D (`computeHeuristic2D`).
2. Wrzucony zostaje punkt startowy do kolejki priorytetowej `open`.
3. W pętli `while` (linie 338–423) bierze najlepszy stan i sprawdza **6 możliwych ruchów**:
   - `dirs = {1, -1}` (przód / tył),
   - `steers = {-0.50, 0.0, +0.50}` (prawo / prosto / lewo).
4. Każdy łuk ma długość `0.24 m` podzieloną na `6` małych kroczków (`sub_steps = 6`, linie 372–383) — liczy nowe $(x, y, \text{yaw})$ z kinematyki roweru Ackermanna i w każdym kroczku sprawdza `isPoseValid`.
5. Naliczanie kosztu (linie 387–397): podstawowa długość łuku + kara za cofanie + kara za zmianę biegu + kara za skręt i za zmianę kąta skrętu + koszt zbliżenia do przeszkód.
6. Wrzuca nowy stan do kolejki z priorytetem `g + 1.15 * h` (lekki współczynnik `1.15` przyspiesza szukanie, żeby na Raspberry Pi 5 trwało kilka milisekund).

---

### F. Odtworzenie trasy i zakodowanie biegu (`pushPose`, linie 428–478)
- Gdy znajdzie cel (lub skończy limit ekspansji i weźmie najbliższy punkt), cofa się po wskaźnikach `parent` od celu do startu.
- Zapisuje punkty w `nav_msgs/Path` i w polu **`pose.position.z`** wpisuje kierunek:
  - `+0.02` = jazda do przodu,
  - `-0.02` = jazda do tyłu (wsteczny).
- Dzięki temu dwukierunkowy regulator Pure Pursuit dokładnie wie, w którym punkcie (*cusp*) ma zatrzymać auto, wyprostować koła i przełączyć bieg.

---

### G. Wygładzanie odcinków bez ruszania zmiany biegu (linie 481–515)
- Dzieli trasę na osobne kawałki: osobno odcinek do przodu, osobno odcinek do tyłu.
- Na każdym dłuższym kawałku robi 6 krótkich kroków wygładzania (przyciąga punkty lekko do średniej sąsiadów, sprawdzając kolizje), **ale start, meta i punkty zmiany biegu (*cusp*) zostają sztywno na miejscu**.

---

## 4. Ściąga: jak to powiedzieć w 30 sekund na prezentacji

> *„Węzeł `hybrid_astar_node` planuje w trzech wymiarach $(x, y, \theta)$, czyli uwzględnia też kąt ustawienia auta. Najpierw w ok. 1 ms buduje mapę odległości 2D Dijkstrą od celu, żeby od razu widzieć wyjście ze ślepych uliczek. Następnie w głównej pętli sprawdza w każdym kroku 6 fizycznie wykonalnych łuków Ackermanna — w lewo, prosto i w prawo, zarówno przodem, jak i tyłem — sprawdzając kolizję w trzech punktach obrysu podwozia. Gotową trasę dzieli na segmenty przód/tył i koduje kierunek jazdy w osi Z, dzięki czemu regulator Pure Pursuit potrafi bezpiecznie wycofać ze ślepej kieszeni.”*
