> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Gepard FOLLOW w Gazebo 3D

[Testy zabrudzeń i przecięć ArUco](../../DAMAGED_LANDING.md) uruchamia
`run-damaged-landing.cmd -Damage worn` (`cut`, `severe`, `clean` wybierają
pozostałe warianty). Najnowsza seria nie zaliczyła pięciu lądowań, również
kontroli czystej; [nagrania — archiwum](../../evidence/ARCHIWUM.md#plik-09b98fe33d703216)
pokazują ograniczenia, których wcześniejsze udane próby nie wykluczały.

Osobny [scenariusz lądowania](../../CENTERED_LANDING.md) uruchomisz przez
`run-landing.cmd` lub `run-landing-moving.cmd`. Używa jednego ArUco,
kamery pionowo w dół i centrowania na około 1,5 m przed przyziemieniem.
[Zapisane próby — archiwum](../../evidence/ARCHIWUM.md#plik-0febc5e1603c2d7a) pokazują kontakt
4,6 cm od środka nieruchomej platformy oraz 5,7 cm przy ruchu 1 m/s.

Aktualny profil: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](../../AR0234.md).

**Aktualny domyślny tryb: [SIM_VISION z ArUco](../../VISION.md).**
Plansza na dachu ma 80×80 cm (kod 64 cm, biały margines 8 cm).
FOLLOW otrzymuje stan wyliczony z obrazu, nie pozycję samochodu z symulatora.
`--target-source ground-truth` przywraca wcześniejszy wariant porównawczy.

To demonstracja na żywo: Gazebo Harmonic liczy fizykę drona Iris, oficjalny
`ardupilot_gazebo` wymienia dane czujników i silników z ArduPilot SITL przez JSON,
a istniejący proces `gepard_follow` wysyła `FOLLOW_TARGET`. Nie ma odtwarzania
nagranej trajektorii drona ani ręcznego ustawiania jego pozycji.

Domyślny scenariusz `random` daje autu mniej przewidywalny ruch: losuje płynne
łuki, tempo jazdy oraz czas hamowania i postoju. Trasa pozostaje w ograniczonym
obszarze; auto skręca podczas jazdy, bez nagłych obrotów w miejscu. Nowa sesja
otrzymuje nowy seed; `--seed 123` powtarza trasę dla tej samej prędkości.
Scena pokazuje otwarty plac 160 × 160 m z oznaczeniami. Nie ma tu planowania
omijania przeszkód ani dynamiki opon: auto poruszane jest kinematycznie.

Domyślna limit prędkości wynosi 40 km/h; auto także cofa. Tryb vision używa
`sim-topdown.toml`: nominalnie 6 m za autem i 30 m nad gruntem, łagodniejszy
ruch oraz [strefę pracy z zapasem na hamowanie](../../WORK_AREA.md).
Ground-truth używa odstępu 2 m do 3 m/s lub 10 m powyżej tej prędkości,
z wysokością 8 m. Rzeczywisty odstęp zależy od regulatora i dynamiki.

Widok `fpv` pokazuje obraz z kamery RGB na dronie: vision 1920 × 1200, 30 Hz,
stałe mocowanie skierowane 75° w dół. Szum, rozmycie i lekka mgła
trafiają do obrazu przed detekcją. Mgła jest uproszczonym obniżeniem kontrastu.
Duży panel obrazu można przesuwać i zmieniać jego rozmiar; scena 3D pozostaje
w tle. Obraz reaguje na faktyczny ruch i pochylenie Iris.
Podgląd vision jest zmniejszany do 960×600 i pokazuje ramkę oraz status ArUco.
Pozycja auta z `PosePublisher` służy ocenie błędów. W trybie ground-truth
jest źródłem sterowania razem z analitycznymi pochodnymi trasy.

Scenariusz `slalom` zachowuje płynną, zamkniętą ósemkę: rozpędzanie 4 s,
jazda 32 s, hamowanie 4 s i postój 3 s. Auto kontynuuje trasę po postoju.
Droga i znaczniki powstają z tej samej krzywej co ruch auta.
Poprzedni scenariusz `maneuvers` z obrotem w miejscu jest dostępny jako próba
diagnostyczna: miał błąd odstępu do 12,45 m. Nie jest już scenariuszem domyślnym.
Pomiary i surowe dane są w [VALIDATION.md](../../VALIDATION.md).
Historyczny przebieg slalomu przy 3 m/s i odstępie 2 m, pierwsze 86 s:
maksymalny błąd odstępu 0,381 m, końcowy 0,028 m; hamowanie i postój zaliczone.
Te wyniki dotyczą tamtego przebiegu, nie nowej losowej trasy przy 6 m/s.

## Uruchomienie

Pierwsze przygotowanie na innym komputerze opisuje [SETUP.md](SETUP.md).
Na przygotowanym Windows kliknij dwukrotnie **`run-demo.cmd`** w tym katalogu.
Otworzy konsolę ze stanem uruchomienia oraz okno Gazebo.

Środowisko: Ubuntu 24.04 (również WSL2 z WSLg), Gazebo Harmonic, Python 3.12,
zbudowany oficjalny plugin ArduPilot i dotychczasowe `.venv` modułu.
Uruchamiaj z katalogu `modules/follow`:

```bash
.venv/bin/python tools/run_gazebo.py
```

Pojawi się okno Gazebo. Najpierw symulowany kontroler uzyskuje pozycję GPS,
następnie dron startuje na 30 m w trybie vision i włącza FOLLOW. Samochód rusza dopiero wtedy.
Zimny start estymatora może zająć około minuty. Zamknięcie okna lub `Ctrl+C`
kończy tę sesję. Domyślny panel FPV pokazuje kamerę drona. Opcja `--view chase`
wybiera zewnętrzny widok podążający za autem, a `--view overview` — widok ogólny.
Opcja `--no-camera-follow` wyłącza podążanie zewnętrznej kamery 3D.
Kółko myszy przybliża widok 3D; sterowanie
kamerą zależy także od ustawień Gazebo. W drzewie sceny można wskazać `iris` lub
`follow_car` i użyć poleceń kamery z menu kontekstowego.

Test z określonym czasem jazdy, bez okna:

```bash
.venv/bin/python tools/run_gazebo.py --headless --duration 90
```

Powtarzalna losowa trasa i spokojny slalom do porównania:

```bash
.venv/bin/python tools/run_gazebo.py --scenario random --seed 123 --speed 6 --view fpv
.venv/bin/python tools/run_gazebo.py --scenario slalom --speed 3 --view chase --target-source ground-truth
```

Spokojna jazda po pełnym okręgu bez zatrzymywania:

```bash
.venv/bin/python tools/run_gazebo.py --scenario circle
```

`--duration` oznacza sekundy czasu symulacji **po uruchomieniu FOLLOW**;
start estymatora i wznoszenie zajmują dodatkowy czas. `--speed` dopuszcza `(0, 100/9]`
m/s dla `random` vision, domyślnie 40 km/h. Slalom i random ground-truth mają
limit 10 m/s, domyślnie 6 m/s; starsze `circle` i `maneuvers`
mają zakres `(0, 3]` i domyślnie 3 m/s. To limit celu, nie prędkości drona.
Uruchomienie bez limitu trwa do zamknięcia demonstracji.

## Zależności

Gazebo instaluj z oficjalnej instrukcji dla Ubuntu:
<https://gazebosim.org/docs/harmonic/install_ubuntu/>.
Potrzebne są także pakiety `python3-gz-transport13`, `python3-gz-msgs10` oraz
zależności kompilacji opisane w repozytorium
<https://github.com/ArduPilot/ardupilot_gazebo>.

Oczekiwane lokalne ścieżki:

- `.sitl/arducopter` — binarny ArduCopter SITL dla Linux x86_64;
- `.sitl/ardupilot_gazebo/models/` — oficjalne modele Iris;
- `.sitl/ardupilot_gazebo/build/libArduPilotPlugin.so` — zbudowany plugin.

Ścieżki można podać opcjami `--binary` i `--plugin-repo`. Modele i binaria
zewnętrzne nie są dołączane do ZIP-a modułu. Python Gazebo jest instalowany przez
APT, więc adapter dodaje `/usr/lib/python3/dist-packages` za zależnościami venv.
Nie wymaga ROS.

## Co jest izolowane i co zapisujemy

Launcher zawsze tworzy własny proces SITL. Nie ma argumentu pozwalającego
podłączyć się do działającego kontrolera lotu. Porty są losowane na localhost,
a Gazebo dostaje unikalną partycję transportu. Parametry symulacyjne, uzbrajanie,
start i wejście w FOLLOW należą wyłącznie do launchera demonstracyjnego;
produkcyjny moduł FOLLOW nie uzyskuje takich funkcji.

Każda sesja zapisuje w `test-results/*_gazebo_*/`:

- `trajectory.csv`: pozycję z FC, pozycję drona z Gazebo, pozycję auta, wysokość,
  prędkość, tryb, błąd względem zadanego odstępu i wiek danych;
- `result.json`: wynik, metryki, seed, wybrany widok i odstęp faktycznego uruchomienia;
- `sitl.log`, `gazebo.log`, `gazebo-gui.log`, `module.log` i log CSV modułu;
- kopię ustawień i runtime kopię modelu Iris z portem danej sesji.

W trybie GUI osobny proces `gazebo_camera.py` ustawia kamerę i zapisuje
`live-view.png`. Oddzielenie od publikacji celu zapobiega przerwom danych
podczas oczekiwania na odpowiedź GUI. Przy `--view fpv` osobny proces
`gazebo_fpv.py` zapisuje także rzeczywistą klatkę sensora `drone-camera.png`
oraz `drone-camera.json` z rozdzielczością i zmierzoną częstotliwością klatek.
Zapis jest uruchamiany po 12 s jazdy; nie powstanie w krótszej sesji.
CSV zawiera fazę manewru w kolumnie
`phase`; cały przebieg jest zapisywany na bieżąco, bez rosnącego bufora w RAM.

`passed=true` dotyczy wąskiego testu tego uruchomienia: aktywnego FOLLOW,
wysokości, potwierdzonej pozycji fizycznego drona i końcowego błędu odstępu.
Nie zastępuje testów awarii ani walidacji YOLO/geolokalizacji. Scena nie dodaje
omijania przeszkód, modelu ruchu opon, wiatru ani rzeczywistego drona.

Układy współrzędnych: Gazebo ENU (`x` wschód, `y` północ, `z` góra), dane celu
NED, początek WGS84 `50°, 19°`, poziom terenu `200 m MSL`. Znaczniki świeżości
pochodzą z monotonicznego zegara tego samego Linuxa, a trajektoria auta korzysta
z czasu symulacji Gazebo.
