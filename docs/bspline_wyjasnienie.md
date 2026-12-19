# Jak działa B-Spline w naszym kodzie (prosto i konkretnie)

Plik źródłowy na GitHubie: [bspline_trajectory_node.cpp](file:///home/rem/dev/rc-ackermann-autonomy/ros2_ws/src/rc_autonomy/src/bspline_trajectory_node.cpp)

---

## 1. O co w tym w ogóle chodzi? (w 3 zdaniach)

1. Zwykły planista **Nav2 A*** wyznacza najkrótszą drogę po kratkach mapy — wychodzi z tego **kanciasta łamana** ze skokami co $45^\circ$ lub $90^\circ$.
2. Samochód z kołami skrętnymi nie potrafi skręcić w miejscu na kanciastym rogu, więc zaczyna szarpać serwem i przyhamowywać.
3. Węzeł `bspline_trajectory_node` bierze tę kanciastą trasę (`/plan`), **zaokrągla ją w gładką krzywą $C^2$**, sprawdza na mapie kosztów, czy po zaokrągleniu nie wjedzie w ścianę, i publikuje gotową, płynną trasę na `/smoothed_plan`.

---

## 2. Schemat działania krok po kroku

```text
Surowa ścieżka /plan (kanciasta z A*)
        │
        ▼
[1] Przerzedzenie punktów (co min. 8 cm)
        │
        ▼
[2] Pętla wygładzania: zaczynamy od s = 0.5 (mocne wygładzanie)
        │
        ├──► [3] Przesunięcie punktów kontrolnych (Eigen3)
        ├──► [4] Zbudowanie gładkiej krzywej B-Spline k=3 (co 5 cm)
        └──► [5] Sprawdzenie na costmapie: czy jest kolizja?
                    ├── TAK ──► zmniejszamy s o 0.1 i próbujemy jeszcze raz
                    └── NIE ──► mamy bezpieczną, gładką trasę!
        │
        ▼
[6] Dopisanie kierunku jazdy (atan2) i publikacja /smoothed_plan
```

---

## 3. Która część kodu za co odpowiada?

### A. Start węzła i połączenia ROS 2 (`BSplineTrajectoryNode`, linie 29–63)
- Wczytuje parametry (m.in. `min_point_spacing_m = 0.08`, `sample_resolution_m = 0.05`, `initial_smoothing_s = 0.5`, `smoothing_step = 0.1`, `cost_threshold = 50`).
- Nasłuchuje dwóch rzeczy:
  - `/global_costmap/costmap` — aktualna mapa przeszkód (wartości `0..100`),
  - `/plan` — surowa ścieżka z A*; za każdym razem, gdy przyjdzie nowa, odpala funkcję `onPlan`.
- Publikuje wynik na `/smoothed_plan` oraz metryki (czas obliczeń, krzywizna przed/po) na `/bspline/metrics`.

---

### B. Przerzedzanie punktów (`deduplicateAndDecimate`, linie 91–110)
- **Po co:** A* daje punkty gęsto (co kilka centymetrów), w dodatku czasem niemal w tym samym miejscu. Gdybyśmy wygładzali je bezpośrednio, krzywa nie mogłaby ładnie „ściąć” kanciastego zakrętu.
- **Co robi:** Zostawia pierwszy i ostatni punkt na pewno, a ze środka wybiera tylko punkty oddalone od poprzedniego o co najmniej **`8 cm`** (`min_point_spacing_m_`).

---

### C. „Naciąganie gumki”, czyli wygładzanie punktów kontrolnych (`smoothControlPoints`, linie 113–150)
- **Intuicja:** Wyobraź sobie, że kanciasta trasa to sznur przybity gwoździami. Funkcja rozwiązuje w bibliotece `Eigen3` (`PartialPivLU`) układ równań:
  $$(\mathbf{I} + \lambda \mathbf{D}_2^\top \mathbf{D}_2)\mathbf{P} = \mathbf{Q}$$
  - $\mathbf{Q}$ to stare, kanciaste punkty,
  - $\mathbf{P}$ to nowe, wygładzone punkty kontrolne,
  - $\mathbf{D}_2$ mierzy „łamanie się” sąsiednich odcinków (druga różnica),
  - $\lambda = 25 \cdot s^2$ mówi, jak mocno chcemy wyprostować zakręty.
- **Ważne (linie 130–133):** Pierwszy i ostatni wiersz macierzy są ustawione na sztywno (`1.0`), więc **start i meta nigdy się nie przesuwają** — auto zawsze rusza ze swojego miejsca i trafia dokładnie w cel.

---

### D. Rysowanie gładkiej krzywej (`evaluateCubicBSpline` i `coxDeBoor`, linie 153–197 oraz 67–85)
- Z punktów kontrolnych $\mathbf{P}$ trzeba teraz wygenerować właściwą ścieżkę dla auta.
- Używamy krzywej **B-sklejanej stopnia $k = 3$** (sześciennej), która gwarantuje gładkość klasy **$C^2$** — czyli kierownica nie tylko nie skacze na boki, ale nawet szybkość jej skręcania zmienia się płynnie.
- Funkcja `coxDeBoor` (linie 67–85) wylicza wagi, z jakimi sąsiednie punkty kontrolne przyciągają krzywą w danym miejscu $t \in [0, 1]$.
- `evaluateCubicBSpline` dzieli trasę na równe odcinki co ok. **`5 cm`** (`sample_resolution_m_ = 0.05`) i zapisuje gotowe współrzędne $(x, y)$.

---

### E. Sprawdzanie, czy nie wjedziemy w ścianę (`isCollisionFree`, linie 199–222)
- Wygładzona krzywa ścina zakręty po wewnętrznej stronie, więc mogłaby zahaczyć o przeszkodę.
- Funkcja przelicza każdy punkt krzywej $(x, y)$ na kratkę mapy kosztów `(gx, gy)` i sprawdza wartość komórki:
  - jeśli w którymkolwiek punkcie koszt $\ge 50$ (`cost_threshold_`), zwraca `false` (kolizja!).

---

### F. Główna funkcja i pętla bezpieczeństwa (`onPlan`, linie 256–337)
To serce całego węzła:
1. Liczy początkową ostrość zakrętów (`computeCurvatureStats`, linie 225–254) — wyznacza $\kappa_{\max}$ z trzech kolejnych punktów.
2. Przerzedza punkty (`deduplicateAndDecimate`).
3. **Pętla bezpieczeństwa (linie 278–288):**
   - Zaczyna od mocnego wygładzania `s = 0.5`.
   - Liczy punkty kontrolne -> buduje krzywą B-Spline -> sprawdza `isCollisionFree`.
   - Jeśli jest kolizja, zmniejsza `s` o `0.1` (`0.5 -> 0.4 -> 0.3 -> ... -> 0.0`) i powtarza.
   - Jeśli mimo `s = 0.0` nadal byłaby kolizja (albo ścieżka ma mniej niż 4 punkty), włącza **fallback**: zwraca bezpieczną, oryginalną ścieżkę z A*.
4. **Orientacja auta (linie 296–318):** dla każdego punktu liczy kierunek stycznej `yaw = atan2(dy, dx)` i zamienia go na kwaternion (`z`, `w`), żeby regulator Pure Pursuit wiedział, w którą stronę skierować auto.
5. Publikuje trasę na `/smoothed_plan` i wypisuje czas wykonania (zwykle **0,2–0,9 ms** na Raspberry Pi 5).

---

## 4. Ściąga: jak to powiedzieć w 30 sekund na prezentacji

> *„Węzeł `bspline_trajectory_node` odbiera kanciastą ścieżkę z Nav2 A*, przerzedza ją co 8 cm, a następnie w C++17 z użyciem Eigen3 rozwiązuje układ równań wygładzających z przypiętym startem i metą. Z tych punktów generuje sześcienną krzywą B-sklejaną klasy $C^2$ co 5 cm i sprawdza ją na mapie kosztów. Jeśli wygładzona linia zbliży się do ściany, pętla automatycznie zmniejsza współczynnik wygładzania `s` od 0,5 w dół aż do uzyskania trasy bezkolizyjnej — a wszystko wykonuje się w ułamku milisekundy.”*
