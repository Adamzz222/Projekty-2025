# FOLLOW z obrazu — ArUco na samochodzie

Aktualny profil: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](AR0234.md).

Sprawdzone w Gazebo: 90 s jazdy, krótkie zasłonięcie i zatrzymanie po dłuższej
utracie obrazu. [Wyniki, wykresy i zakres walidacji](VALIDATION.md).

Tryb `--target-source vision` jest domyślny w demonstracji Gazebo.
Aktualny profil: [30 m, kamera z góry, efekty obrazu i strefa pracy](WORK_AREA.md).
Samochód ma poziomą planszę 80 × 80 cm na dachu: kod ArUco 5×5, ID 0,
64 × 64 cm oraz biały margines po 8 cm. Korzystamy z OpenCV
`DICT_5X5_1000`. [Regulamin IMAV 2026, str. 16](https://2026.imavs.org/wp-content/uploads/2026/09/Rulebook_IMAV2026_v5.pdf)
wskazuje ArUco 5×5 ID 0 i platformę 80 cm. W naszym demonstratorze wymiar
80 cm obejmuje biały margines, a sam czarny kod ma 64 cm.

[Plansza SVG 800 mm](simulation/gazebo/aruco-5x5-id0-80cm.svg) jest do druku
w skali 100%, bez dopasowania do strony. Zewnętrzny wymiar obejmuje biały margines.

## Jak płyną dane

```text
RGB z kamery → OpenCV ArUco / wybrane ID → środek znacznika
 + pozycja i orientacja własnego drona w chwili ekspozycji
 → oryginalna geometria Geparda → filtr Kalmana ruchu
 → UDP → niezmieniony proces FOLLOW → ArduCopter
```

`run_vision.py` nie subskrybuje pozycji samochodu, nie importuje generatora
trasy i nie otrzymuje jego prędkości ani przyspieszenia. Liczy je przyczynowo
z kolejnych zmierzonych pozycji. Prawdziwa pozycja samochodu zostaje w launcherze
do wyliczania błędu. Stary tor jest dostępny jawnie przez
`--target-source ground-truth` do porównań.

Detektor przyjmuje wyłącznie skonfigurowane ID. Dwa znaczniki o tym samym ID
w jednej klatce są niejednoznaczne: brak publikacji. Kierunek nadwozia auta
wynika z kolejności narożników kodu w każdej zaakceptowanej klatce. Filtr
oddziela go od kierunku prędkości, więc cofanie nie obraca offsetu FOLLOW.
YOLO Geparda pozostaje bez zmian;
ten etap korzysta z żądanej planszy, nie rozpoznaje samochodu bez znacznika.

Geometria jest adapterem C ABI do istniejących `src/core/geom.cpp` i `geo.cpp`.
Nie przepisujemy ich algorytmów. Mała biblioteka powstaje lokalnie w
`.sitl/vision/`; oryginalne pliki nie są edytowane. Uwzględnione są orientacja
drona, montaż kamery i jej przesunięcie względem kadłuba.
Środek znacznika rzutujemy na znaną płaszczyznę dachu na wysokości 1,412 m.
Aktualny tor używa wysokości i geometrii promienia; nie używa estymacji PnP
z rozmiaru znacznika. Rozmiar planszy określa jego widoczność w kamerze.

## Uruchomienie

Moduł należy umieścić w `modules/follow` istniejącego Geparda. W Ubuntu:

```bash
.venv/bin/python -m pip install -r requirements-vision.txt
.venv/bin/python tools/build_vision_geometry.py
.venv/bin/python tools/run_gazebo.py --target-source vision --speed 6 --seed 17
```

Pełną instalację wykonuje także `simulation/gazebo/setup.sh`. Geometria wymaga
`g++`, `pkg-config`, `libopencv-dev` oraz oryginalnych źródeł Geparda.
Na Windows: `run-demo.cmd`, lub PowerShell `run-demo.ps1 -TargetSource vision`.
Konfiguracja: `config/vision-sim.toml`. Kamera renderuje 1920×1200, 30 Hz,
HFOV 90°; podgląd z ramką znacznika ma 960×600. Dystans w trybie vision
wynosi 6 m, wysokość 30 m nad gruntem, pochylenie kamery 75° w dół.
Profil lotu i strefa: `config/sim-topdown.toml`.

## Świeżość i utrata celu

Obraz jest kojarzony z pozycją/orientacją **własnego** drona według czasu
symulacji. Interpolacja wymaga dwóch próbek z przerwą do 150 ms; nie ma
ekstrapolacji do przyszłej pozycji. Kolejka obrazu jest ograniczona i obsługuje
najnowszą gotową klatkę. Opóźnienie obrazu i obliczeń wlicza się w wiek pomiaru.
Powtórzona klatka nie staje się świeża.

Filtr liczy prędkość i przyspieszenie według czasu ekspozycji w symulacji.
Wiek danych jest sprawdzany osobno według zegara monotonicznego komputera.
Dzięki temu wolniejsze renderowanie nie zaniża prędkości samochodu.

Brak widocznego kodu, zła geometria, stara klatka lub odrzucony pomiar oznaczają
brak nowej publikacji. Krótka utrata może zakończyć się odczytem tego samego ID.
Po przekroczeniu limitu wieku pomiaru moduł FOLLOW zatrzaskuje stop i żąda LOITER.
Profil z efektami obrazu `sim-topdown.toml` używa 500 ms: uwzględnia do 250 ms
wieku przetworzonej klatki, krótki brak odczytu i okres publikacji 100 ms.
Starsze profile używają 300 ms. Przetwarzanie nadal odrzuca obraz starszy niż 250 ms.
Ponowne wykrycie kodu nie wznawia lotu automatycznie.

```bash
# Krótka przerwa obrazu; oczekiwane utrzymanie FOLLOW.
.venv/bin/python tools/run_gazebo.py --duration 60 --vision-drop-at 45 --vision-drop-duration 0.1
# Brak obrazu przez sekundę; oczekiwany LOITER i zatrzymanie.
.venv/bin/python tools/run_gazebo.py --headless --duration 27 --vision-drop-at 10 --vision-drop-duration 1
# Stare obrazy: brak zgody na rozpoczęcie śledzenia.
.venv/bin/python tools/run_gazebo.py --vision-frame-delay 0.4
```

W sesji zapisujemy `vision.csv`, `vision-view.png`, `vision-raw.png`, konfigurację
i sumy źródeł. CSV zawiera ID, piksel, wielkość znacznika w obrazie, pomiar NE,
filtrowaną pozycję/prędkość/przyspieszenie, wiek i status publikacji.

## Co jeszcze pozostaje

To działający tor SIM_VISION, z idealną, zsynchronizowaną pozą własnego drona
z Gazebo. Adapter rzeczywistej kamery i telemetrii FC wymaga synchronizacji
z ekspozycją, kalibracji dystorsji i montażu oraz rzeczywistej wysokości nad
powierzchnią. W tej scenie znamy płaski teren i wysokość dachu; nierówny teren,
inne wysokości pojazdu i pochylona plansza wymagają innego modelu powierzchni
lub niezależnej walidacji PnP. Nie sprawdzono jeszcze oświetlenia, drgań,
rozmycia i zgubienia tożsamości w rzeczywistym nagraniu ani lotu na Jetsonie.
Do jazdy bez planszy pozostaje adapter YOLO i tracker trwałego ID.

Publiczna detekcja: [OpenCV ArUco](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html),
[licencja Apache 2.0](https://github.com/opencv/opencv/blob/4.11.0/LICENSE).
Filtr używa standardowego modelu stałego przyspieszenia z białym szarpnięciem;
[opis macierzy procesu](https://filterpy.readthedocs.io/en/latest/common/common.html).
