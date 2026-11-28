> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Lądowanie wizyjne na nieruchomej i ruchomej planszy

**Dokumentacja poprzedniego wariantu z dwoma znacznikami i kamerą 15°.**
Bieżący scenariusz używa jednego kodu, kamery pionowo w dół i wejścia z RTL:
[RTL_LANDING.md](RTL_LANDING.md). Wyniki poniżej pozostają historyczne;
nie są deklaracją skuteczności nowego wariantu.
Bieżące launchery `run-landing.cmd` i `run-landing-moving.cmd` uruchamiają
już RTL z jednym kodem. Nie odtwarzają przedstawionych tu dawnych prób.

Moduł lądowania wyznacza położenie planszy względem kamery z jej obrazu i
znanego rozmiaru ArUco. Wysyła standardowy `LANDING_TARGET` do ArduCoptera;
po wybraniu LAND autopilot odpowiada za lot i przyziemienie. Ten tor nie
potrzebuje współrzędnych GPS planszy do końcowego naprowadzania. Dotychczasowy
FOLLOW oraz oryginalne pliki Geparda pozostają osobnymi elementami.

Wyniki lądowania są oceniane osobno od wcześniejszego FOLLOW: wymagają
fizycznego kontaktu podwozia, pomiaru błędu i prędkości względnej oraz
samoczynnego rozbrojenia FC. Galeria zapisanych prób jest w
[evidence/landing/index.html — archiwum](evidence/ARCHIWUM.md#plik-4eca0f1a9d9f809b).

## Co sprawdza demonstracja

Domyślny scenariusz zaczyna podejście z 30 m. Do symulowanego odbiornika GPS
wprowadzony jest stały błąd 7 m na północ; plansza znajduje się 7 m na północ
od rzeczywistego miejsca startu. Zatem pozycja zgłaszana przez GPS jest już
w nominalnym miejscu lądowania, mimo rzeczywistego przesunięcia drona od celu.
Kamera musi zmierzyć i usunąć to przesunięcie.

To test **stałego błędu położenia**, przy zachowanej użytecznej estymacji
prędkości i orientacji. Nie odwzorowuje zanikającego fixu, skoków GPS o 7 m
co klatkę ani utraty poziomej estymacji EKF. ArduPilot nadal potrzebuje
sprawnej estymacji ruchu własnego do stabilizacji.

W Copter-4.7.1 parametry `SIM_GPS1_GLTCH_X/Y` dodają odpowiednio stopnie
szerokości i długości geograficznej, a `GLTCH_Z` metry wysokości. Wartość
7 nie oznacza tutaj 7 metrów dla X/Y. Launcher przelicza błąd i wyłącza
drugi symulowany GPS. Weryfikacja musi porównać odczyt GPS i estymatę FC
z fizyczną pozycją Gazebo. [Źródło symulatora GPS 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/SITL/SIM_GPS.cpp)

Launcher wybiera `AHRS_EKF_TYPE=3` i `EK3_ENABLE=1`, aby autopilot rzeczywiście
korzystał z EKF i przesuniętego GPS. Domyślna idealna estymacja SITL
(`AHRS_EKF_TYPE=10`) nie potwierdza zachowania przy tym błędzie GPS.

Platforma ma fizyczny pokład 3×3 m, zderzenia i tarcie. To powierzchnia
podparcia; sama plansza ma 80×80 cm. Wariant ruchomy rozpędza platformę
łagodnie przez 5 s do 1 m/s (3,6 km/h), następnie porusza ją na wschód.
Gazebo `VelocityControl` zadaje prędkość fizycznego modelu. Model nie jest
przestawiany skokami przez `set_pose`. To uproszczona napędzana platforma,
bez zawieszenia i dynamiki samochodu. [Wtyczka VelocityControl](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1VelocityControl.html)

Pozycje platformy, pozycja fizycznego drona i kontakty służą do oceny testu.
Nie są wejściem estymatora ArUco. Za przyziemienie uznajemy kontakt
podwozia z pokładem, a nie samo zejście poniżej zadanej wysokości. Raport
powinien podawać błąd przy pierwszym kontakcie, prędkość względną,
utrzymanie kontaktu i samoczynne rozbrojenie przez FC. Kontakt ze zwykłym
gruntem nie jest udanym lądowaniem na planszy.
[Czujnik kontaktu Gazebo](https://github.com/gazebosim/gz-sim/blob/gz-sim8/examples/worlds/contact_sensor.sdf)

## Obraz i plansza

W historycznych próbach użyto przybliżonego profilu [Arducam B0429 / AR0234](AR0234.md): 1920×1200,
30 FPS, HFOV 90°, kamera 15° do przodu od pionu. To idealny model pinhole,
bez zmierzonej dystorsji rzeczywistego obiektywu. Symulowany szum i mgła są
kontrolowanym pogorszeniem obrazu, a nie kalibracją sensora.

Historyczna plansza zawierała dwa niepokrywające się znaczniki `DICT_5X5_1000`:

| Znacznik | Rozmiar czarnego kodu | Środek względem planszy |
|---|---:|---|
| ID 0 | 64×64 cm | środek planszy |
| ID 1 | 5×5 cm | 36 cm w stronę górnej krawędzi wydruku |

Mały znacznik mieścił się w białym marginesie i nie nadpisywał bitów dużego.
Jego znany offset był uwzględniony w estymacji: przełączenie ID nadal wskazywało
ten sam środek planszy. Bieżący [plik SVG](simulation/gazebo/aruco-landing-80cm.svg)
zawiera już tylko ID 0 dla nowego wariantu RTL; nie jest dawnym wydrukiem z dwoma kodami.
Nie drukować SVG z opcją „dopasuj do strony”; po wydruku zmierzyć kod.

`gepard_landing/vision.py` używa narożników z bieżącej ekspozycji,
skalowanego rozmiarem znacznika PnP oraz transformacji osi kamery do FRD.
Odrzuca nieświeże klatki, nieprawidłowe ID, zbyt mały obraz i nadmierny błąd
reprojekcji. Duży kod z 30 m zajmuje około 20 pikseli; powodzenie detekcji
zależy od kontrastu, orientacji i ostrości. Mały kod służy końcowemu podejściu,
nie początkowemu wykryciu z 30 m.
[OpenCV: geometria i kolejność narożników IPPE](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)

Jeden znacznik nie pozostaje widoczny na każdej wysokości. Przy obecnym
mocowaniu kamera jest tylko około 45 mm nad pokładem w chwili kontaktu
podwozia; duży kod przestaje mieścić się w kadrze znacznie wcześniej.
Mały kod rozszerza zakres, ale sam nie gwarantuje obserwacji do kontaktu.
Każdy zaakceptowany test musi pokazywać moment ostatniego pomiaru i czas
końcowego odcinka bez nowej detekcji. Dla ruchomej platformy nie wolno
zastępować brakującego obrazu idealną pozycją celu z symulatora.

## Podłączenie do Geparda i autopilota

Uruchamiaj polecenia w `Gepard-main/modules/follow`, w istniejącym środowisku
Linux/WSL demonstracji. Moduł można przekazać wraz z całym katalogiem
`modules/follow`; integracja nie wymaga przerabiania głównego programu Geparda.
Na nowym komputerze wykonaj najpierw [instalację Gazebo i SITL](simulation/gazebo/SETUP.md).
Przenośny ZIP zawiera kod i konfiguracje; `.venv`, `.sitl` oraz lokalne logi
powstają podczas instalacji i uruchamiania. Do samego mostu wystarczy Python
3.11+ i `requirements.txt`; estymator obrazu wymaga `requirements-vision.txt`.

```bash
# Sprawdzenie konfiguracji bez łączenia z FC:
.venv/bin/python landing_main.py --config config/landing.toml --check

# Odbiór i logowanie pomiarów bez połączenia z FC:
.venv/bin/python landing_main.py --config config/landing.toml --dry-run

# Most MAVLink, po osobnym skonfigurowaniu FC:
.venv/bin/python landing_main.py --config config/landing.toml

# Polecenia użyte w poprzednim wariancie Gazebo/SITL:
.venv/bin/python tools/run_landing.py --speed 0
.venv/bin/python tools/run_landing.py --speed 1
```

Pasywny most można nadal uruchamiać z profilem `config/landing.toml`.
Zachowany `tools/run_landing.py` korzysta jednak z bieżących źródeł sceny
i detektora, więc samo ponowienie dawnych poleceń nie odtworzy wariantu
z dwoma kodami. Konfiguracje i identyfikatory źródeł historycznych prób są
w [galerii zapisanych wyników — archiwum](evidence/ARCHIWUM.md#plik-4eca0f1a9d9f809b).
Bieżące polecenia dla Windows i WSL znajdują się w [RTL_LANDING.md](RTL_LANDING.md).

Każda historyczna próba zapisywała własny katalog `test-results/..._landing_...`.
`result.json` zawiera kryteria i wynik, `landing-trajectory.csv` telemetrię,
a `landing-vision.csv` pomiary obrazu. Dawny proces kończył się po kontakcie
i rozbrojeniu albo po przekroczeniu limitu. Próbę utraty obrazu wykonywano
w poprzedniej wersji poleceniem:

```bash
.venv/bin/python tools/run_landing.py --speed 1 --duration 35 --drop-at 8 --drop-duration 100 --expect-hold
```

To próba przerwania podejścia: utrata obrazu powinna doprowadzić do
ustabilizowania wysokości i braku kontaktu, przy nadal uzbrojonym dronie.

Launcher demonstracji tworzy własny SITL, konfiguruje go, uzbraja i wykonuje
start. Proces `landing_main.py` z pasywnym profilem `config/landing.toml`
nie uzbraja, nie zmienia trybu i nie zapisuje parametrów FC.
Weryfikuje ich wartości przed publikacją. LAND wybiera pilot
lub nadrzędny system. Przed użyciem prawdziwego obrazu potrzebny jest adapter
kamery Jetsona i kalibracja jej montażu.

Kontrakt lokalnego UDP:

Domyślne wejście pomiarów to `127.0.0.1:14601`, a endpoint MAVLink mostu to
`udpin:127.0.0.1:14600`; wartości są w sekcji `[bridge]` konfiguracji.
Router MAVLink musi przesyłać tam telemetrię FC i odbierać wiadomości mostu.
Gepard, FOLLOW i moduł lądowania powinny otrzymać osobne endpointy routera.
Po restarcie procesu kamery, który rozpoczyna nową sesję, zrestartuj również
most — identyfikator sesji pozostaje przypięty do pierwszego źródła.

```json
{
  "schema_version": 1,
  "session": "camera-session-unique-id",
  "seq": 12,
  "target_id": "landing-pad",
  "capture_mono_ns": 123456789000,
  "frame": "BODY_FRD",
  "position_body_m": [0.4, -0.1, 4.0],
  "reprojection_error_px": 0.5
}
```

Wektor zaczyna się w **środku optycznym kamery**, ale jego osie to przód,
prawo, dół drona. Translacji montażu kamery nie dodaje się po raz drugi:
autopilot dostaje ją osobno w `PLND_CAM_POS_*`. `distance` wiadomości MAVLink
jest normą tego wektora, `position_valid=1`, ramka `MAV_FRAME_BODY_FRD`.
Odbiornik i producent pomiarów muszą korzystać z tego samego zegara
monotonicznego na tym samym hoście. Czas dotyczy ekspozycji, a nie chwili
zakończenia obróbki. Sesja i sekwencja blokują podmianę źródła oraz odtwarzanie
starych pomiarów. Most nie retransmituje jednej ekspozycji jako nowych danych.
[Implementacja odbiornika LANDING_TARGET 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AC_PrecLand/AC_PrecLand_MAVLink.cpp)

Najważniejsze oczekiwania profilu:

| Parametr | Wartość / znaczenie |
|---|---|
| `PLND_ENABLED`, `PLND_TYPE` | 1, 1; precyzyjne lądowanie z MAVLink |
| `PLND_EST_TYPE`, `PLND_OPTIONS` | 1, 1; Kalman i estymacja ruchu platformy |
| `PLND_CAM_POS_X/Y/Z` | 0,20 / 0 / 0,15 m w FRD |
| `PLND_LAND_OFS_X/Y` | 20 / 0 cm; środek drona nad środkiem planszy |
| `PLND_XY_DIST_MAX` | 0,5 m; poza tym błędem autopilot zatrzymuje zniżanie |
| `PLND_STRICT`, `PLND_RET_MAX` | 2, 0; zawis po utracie celu, bez powrotu do starego miejsca ruchomej platformy |
| `PLND_ALT_MIN/MAX` | 0 / 0; nie zakładamy dostępności dalmierza |
| `PLND_TIMEOUT`, `PLND_LAG` | 0,5 / 0,1 s; retry timeout i początkowa wartość opóźnienia sensora |

Włączenie PLND i zmiana opóźnienia mogą wymagać restartu FC. `PLND_LAG`
trzeba dobrać do zmierzonego opóźnienia konkretnej kamery i obróbki. W tym
profilu dystans pochodzi z PnP. Niezerowe ALT_MIN/MAX bez zdrowego dalmierza
mogą powodować traktowanie utraty celu jako sytuacji poza zakresem sensora,
co pozwala autopilotowi dalej zniżać się. Dlatego konfiguracja mostu wymusza
obie wartości zerowe.

Odrzucanie pomiarów starszych niż 0,25 s **nie oznacza zatrzymania zniżania
po 0,25 s**. ArduCopter 4.7.1 utrzymuje swój estymator po ostatnim pomiarze
do około 2 s. Czas fizycznej reakcji należy odczytać z próby utraty obrazu.
Most dostarcza pomiary, nie jest niezależnym nadzorcą przerwania lądowania.
Szczegóły estymatora, ustawień, offsetu obiektywu i limitów są w
[AC_PrecLand 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AC_PrecLand/AC_PrecLand.cpp)
oraz [oficjalnej instrukcji Precision Landing](https://ardupilot.org/copter/docs/precision-landing-and-loiter.html).

## Zakres potwierdzenia

Końcowe próby wykonano z 30 m w Gazebo Harmonic i ArduCopter 4.7.1, z EKF3
i stałym błędem GPS +7 m. Plansza ma 80×80 cm, pokład podparcia 3×3 m.
Kamera ma profil AR0234 opisany powyżej; pogorszenie obrazu działa przed PnP.

| Próba | Błąd pierwszego kontaktu | Względna prędkość XY / pionowa | Wynik |
|---|---:|---:|---|
| Nieruchoma `20261018_183833_landing_ea69b4` | 9,38 cm | 0,197 / −0,231 m/s | PASS, samoczynne rozbrojenie |
| Ruchoma 1 m/s `20261018_234255_landing_21c45e` | 1,11 cm | 0,173 / −0,268 m/s | PASS, samoczynne rozbrojenie |

Błąd liczymy między środkiem drona a środkiem planszy w chwili pierwszego
kontaktu nóg z pokładem, interpolując osobne stemple czasu obu brył.
Po ustaniu ruchu względnego błędy wynosiły odpowiednio 12,11 i 2,52 cm;
nie są to te same pomiary co błąd pierwszego kontaktu.
Początkowe błędy podejścia wyniosły 6,95 i 6,96 m. Zarówno surowy GPS,
jak i estymata pozycji FC pozostały przesunięte o około 6,98 m na północ.
Cel lądowania pochodził z obrazu, bez podawania pozycji platformy do PnP.

Ostatnia potwierdzona wiadomość z kamery pochodziła z ekspozycji **0,485 s**
przed kontaktem w próbie nieruchomej i **0,605 s** w ruchomej. Środek drona
był wtedy odpowiednio 0,309 i 0,329 m nad pokładem. Obie próby korzystały
wtedy z ID 1. Końcówka była predykcją estymatora po wyjściu znacznika z
widoku, a nie ciągłym pomiarem obrazu aż do kontaktu. Wszystkie 1823 i 2327
opublikowane ekspozycje od rozpoczęcia LAND do kontaktu mają potwierdzenie
w dzienniku wysyłki `LANDING_TARGET`.
[Analiza ostatnich obserwacji](evidence/landing/terminal-vision.json).

Próba `20261018_234730_landing_4528cd` zasłania kamerę od 8 s do końca
35-sekundowego odcinka LAND, przy platformie jadącej 1 m/s. Wynik: **PASS**,
brak kontaktu i pozostanie w zawisie. Końcowa wysokość nad pokładem to
27,955 m, zakres wysokości w ostatnich 5 s — 0,0158 m, średnia prędkość
pionowa — −0,00227 m/s. Od ostatniej ekspozycji dron zszedł jeszcze około
1,03 m do najniższego punktu: reakcja nie jest natychmiastowa. Platforma
odjechała, bez kontynuowania jej śledzenia na podstawie pozycji ze sceny.

234 testy jednostkowe przeszły w środowisku z OpenCV i pymavlink.
Próby statyczna i ruchoma są pojedynczymi przebiegami końcowej wersji;
nie określają skuteczności procentowej ani rozkładu błędu z wielu lotów.
Wcześniejszy [niezaliczony raport synchronizacji](evidence/landing/regressions/README.md)
został zachowany z opisem poprawki, bez zmiany historycznego wyniku.

`simulation/gazebo/run-landing-moving.cmd` uruchamia obecnie ruchomy
wariant [nowego scenariusza RTL](RTL_LANDING.md), z jednym dużym kodem
i kamerą pionowo w dół. Historyczne wyniki powyżej go nie oceniają.

Początkowy cel pomiarowy to błąd poziomy środka drona nie większy niż 20 cm
przy fizycznym kontakcie, z kontrolą prędkości względnej i rozbrojeniem FC.
To kryterium do sprawdzenia, nie deklarowana dokładność sprzętu. Wynik dla
stałego biasu GPS i powolnego ruchu prostoliniowego nie potwierdza lądowania
na samochodzie jadącym 40 km/h, zmiany kierunku pod samym dronem, silnego
wiatru ani braku fixu GPS. Takie przypadki wymagają osobnych scenariuszy.

Do wydania dołączamy pomiary z ukończonych przebiegów, ustawienia, wersję FC
i identyfikatory źródeł. Próby przerwane lub bez kontaktu z pokładem pozostają
oznaczone jako niezaliczone. Testy samego PnP i mostu weryfikują odpowiednio
geometrię pomiaru oraz transport; nie zastępują testu końcowego lotu.
