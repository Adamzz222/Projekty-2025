> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Do przekazania autorowi Geparda

Stan prac 06.11: [poprawione podejście](IMPROVED_LANDING.md).
Profil `centered-landing.toml` przejmuje GUIDED na 3 m, wyrównuje na 1,5 m,
dobiera próg końcowego LAND z obrazu w zakresie 0,65–0,9 m i wymaga
`LAND_SPD_MS=0.4`. Przeszły 383 testy jednostkowe oraz pięć ukończonych
prób bieżącej wersji: 3/3 lądowań precyzyjnych i osobno 2/2 reakcji na utratę
i brak kodu. Błędy kontaktu: czysty kod nieruchomy 5,1 cm, zabrudzony
nieruchomy 4,0 cm, zabrudzony jadący 1 m/s 4,5 cm; wszystkie z automatycznym
rozbrojeniem. [Nagrania i raporty — archiwum](evidence/ARCHIWUM.md#plik-fee12ede36ca5d46)
dotyczą Gazebo/SITL z pokładem 3×3 m, bez walidacji sprzętowej.
Przerwana sesja ruchoma `c8b878` nadal nie jest zaliczona. Historyczna seria 30.10
zachowuje 2/3 PASS lądowań precyzyjnych oraz osobno 2/2 PASS utraty i braku kodu.
Poprawka 28.10 wymaga także `PSC_ANGLE_MAX=12`, aby ograniczyć żądania
przechyłu regulatora pozycji. Zmienia to limit wszystkich trybów FC używających
tego regulatora, nie tylko końcowego LAND. Mostek sprawdza parametr;
nie zapisuje go sam na sprzęcie. Budżet końcowej utraty obrazu wynosi
5 s czasu FC oraz niezależnie najwyżej 8 s czasu hosta. Obejmuje oczekiwanie
na potwierdzenie FC; kontakt podwozia nadal musi nastąpić przed upływem
2 s od ostatniego użytego obrazu. Wszystkie trzy ukończone lądowania spełniły
ten warunek (1,44–1,73 s).
Polecenia powtórzenia i ograniczenia są w nowej instrukcji.

Poprzednia seria: [testy uszkodzonego wydruku](DAMAGED_LANDING.md)
i launcher `simulation/gazebo/run-damaged-landing.cmd`. Seria pięciu lotów,
w tym nowa kontrola czysta, zakończyła się 0/5 przyziemień precyzyjnych.
Nie traktować poniższych wcześniejszych udanych przebiegów jako gwarancji
powtarzalności; obecne ograniczenia i nagrania są w nowej galerii.

Rozszerzenie [lądowania po wycentrowaniu ArUco](CENTERED_LANDING.md) ma własny
`landing_main.py`. Nowy opt-in `config/centered-landing.toml` prowadzi
RTL→LAND→GUIDED: wyrównanie na około 1,5 m, 2 s stabilności, zniżanie i końcowy
LAND. Kamera jest pionowo w dół, pod środkiem drona; plansza ma tylko duży ID 0.
**Historyczne przyziemienia Gazebo/SITL PASS (24.10.2026): błąd 4,6 cm na
nieruchomej platformie i 5,7 cm przy ruchu 1 m/s. W obu próbach ponad
2 s stabilności oraz automatyczne rozbrojenie.**
Zaliczone również utrata obrazu podczas centrowania oraz zwykłe RTL bez kodu:
cztery próby Gazebo/SITL i 362 testy jednostkowe.
[Nagranie i surowe dowody — archiwum](evidence/ARCHIWUM.md#plik-0febc5e1603c2d7a).

Gdy kod nigdy się nie pojawi, pozostaje zwykłe lądowanie RTL. Utrata przed
końcowym, stabilnym podejściem nadal powoduje BRAKE. Starszy
`config/rtl-landing.toml` i jego wyniki z 22 października zachowano jako
[politykę zatrzymania po utracie](RTL_LANDING.md). Pasywny
`config/landing.toml` wysyła same pomiary, bez zmian trybu.
FOLLOW i lądowanie uruchamia się osobno.

Profil FOLLOW: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](AR0234.md).
Nowe lądowanie ma osobny profil kamery
[pionowo w dół, X=0 i Z=0,15 m](config/centered-landing-vision.toml).

To opcjonalny moduł, uruchamiany jako **osobny proces obok Geparda**.
Rozpakuj ZIP w głównym katalogu projektu: powstanie `modules/follow/`.
Nie wymaga wpisu do głównego CMake ani przebudowania istniejącego YOLO.
Wszystkie 226 oryginalnych plików Geparda zachowano bez zmian.

Dołączona [demonstracja 3D w Gazebo](simulation/gazebo/README.md) pozwala
zobaczyć drona śledzącego proste auto z widoku kamery RGB na Iris. Domyślnie
auto jedzie po losowanej płynnej trasie, zmienia tempo, hamuje i zatrzymuje się;
limit prędkości wynosi 40 km/h; auto także cofa, a nominalny odstęp 6 m przy 30 m wysokości.
Wykorzystuje osobny SITL i fizykę Gazebo. Źródłem celu jest domyślnie
[obraz ArUco](VISION.md): plansza 80×80 cm, geometria Geparda i filtr ruchu.
Pozycja auta z symulatora służy tylko do oceny błędów. Poprzedni tryb wybiera
`-TargetSource ground-truth`.
Narzędzia demonstracji nie są wymagane przez normalny proces FOLLOW.

Po przygotowaniu zależności według [SETUP.md](simulation/gazebo/SETUP.md)
wystarczy `simulation/gazebo/run-demo.cmd`. Powtarzalny przykład z PowerShell:

```powershell
.\simulation\gazebo\run-demo.ps1 -Scenario random -Speed 6 -View fpv -Seed 123
```

Bez `Seed` każde uruchomienie losuje nową trasę. Widok zewnętrzny wybiera
`-View chase`, a poprzednią spokojną ósemkę `-Scenario slalom -Speed 3`.

## Uruchomienie bez kontrolera lotu

W Linuxie lub w jednej dystrybucji WSL utwórz własne środowisko:

```bash
cd modules/follow
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-vision.txt
python main.py --config config/sim.toml --check
python landing_main.py --config config/landing.toml --check
python landing_main.py --config config/rtl-landing.toml --check
python landing_main.py --config config/centered-landing.toml --check
python -m unittest discover -s tests -v
```

W jednym terminalu uruchom odbiornik:

```bash
python main.py --config config/sim.toml --dry-run --duration 30
```

W drugim, z aktywnym tym samym środowiskiem:

```bash
python tools/sim_target.py --scenario constant --speed 3 --duration 20
```

Dry run zapisuje CSV w `logs` i nie łączy się z FC. Testy adaptera C++ wymagają
`g++` i `nlohmann-json3-dev`; bez nich są pomijane. Binarium SITL i `.venv` nie
są częścią paczki. Próby lotu w osobnym procesie SITL opisuje
[VALIDATION.md](VALIDATION.md).
Testy geometrii wizyjnej wymagają dodatkowo `pkg-config`, `libopencv-dev`
i oryginalnych źródeł Geparda. Zależności systemowe przygotowuje instalator Gazebo.

Próbę nowego podejścia uruchamia osobny `simulation/gazebo/run-landing.cmd`:
domyślnie plansza stoi, a argument `-Speed 1` zadaje 1 m/s. Opcje
`-Scenario visible`, `late`, `lost`, `terminal-loss` i `absent` wybierają
widoczny kod, późne odsłonięcie, utratę podczas podejścia, utratę podczas
niskiego wyrównania i brak kodu przez cały lot.
Wspólne przygotowanie zależności z `SETUP.md` wystarcza dla obu demonstracji.
Sam `landing_main.py` odbiera pomiar kamery przez UDP `127.0.0.1:14601`
i oczekuje osobnego endpointu MAVLink `udpin:127.0.0.1:14600`;
te adresy można zmienić w wybranym profilu: aktywnym
[centered-landing.toml](config/centered-landing.toml) lub pasywnym
[landing.toml](config/landing.toml). To inny kontrakt niż współrzędne GPS
celu FOLLOW. Bieżącą instrukcję opisuje [CENTERED_LANDING.md](CENTERED_LANDING.md),
a geometrię i dawne wyniki z dwoma znacznikami — [LANDING.md](LANDING.md).
Starszą politykę RTL odtwarza jawnie
`.venv/bin/python tools/run_rtl_landing.py --scenario visible` w Linux/WSL.

## Co podłączyć po stronie Geparda

Wejściem modułu jest stan **jednego wybranego, śledzonego obiektu** przez
UDP `127.0.0.1:15151`: trwałe ID, sesja i sekwencja, czas pomiaru,
pozycja WGS84/AMSL, prędkość NED i kierunek. Opcjonalny
`integration/UdpTargetSink.hpp` publikuje ten kontrakt z C++; szczegóły są
w [INTEGRATION.md](INTEGRATION.md).

YOLO pozostaje dostępny w Gepardzie. Działa tor ArUco → geometria → estymator;
do jazdy bez planszy potrzebny jest adapter detekcji YOLO i tracker trwałego ID.
Sam bounding box z YOLO ani statyczny centroid `TargetStore` nie
stanowią gotowego wejścia FOLLOW. Nadawca C++ i moduł muszą współdzielić ten
sam Linux `CLOCK_MONOTONIC`; nie mieszaj czasu Windows z czasem WSL.

## Profile i wynik, którego nie należy pominąć

`sim.toml` przyjmuje dane celu do 3 m/s i oczekuje odstępu 2 m.
`sim-fast.toml` przyjmuje dane do 10 m/s i oczekuje odstępu 10 m; próba ostrego
hamowania przeszła z najmniejszym odstępem 2,81 m. Są to limity danych celu,
nie prędkości drona. Historyczna walidacja rdzenia: 90 testów modułu i 16 prób
SITL zaliczonych; nie jest to wynik nowej losowej trasy Gazebo.
Próba 10 m/s przy odstępie 2 m **nie przeszła**: dron wyprzedził cel o 5,615 m.
Pełne wyniki i ograniczenia znajdują się w [VALIDATION.md](VALIDATION.md).

Moduł tylko odczytuje i weryfikuje parametry FC; nie przestawia odstępu
automatycznie. Launcher demonstracyjny dobiera profil oraz zgodne parametry
wyłącznie swojego SITL: vision używa `sim-topdown.toml`, odstępu 6 m i wysokości 30 m,
z łagodniejszym ruchem oraz [strefą pracy](WORK_AREA.md); ground-truth do 3 m/s używa 2 m,
a powyżej 3 m/s — 10 m.
Poza launcherem parametry w FC i wybranym TOML muszą być zgodne. Operator
wykonuje start i wejście w FOLLOW. Po utracie danych moduł zatrzaskuje stop,
a po ręcznym przejęciu oddaje sterowanie; ponowne śledzenie wymaga restartu.

Dla wspólnego fizycznego portu FC przewidziano router MAVLink i osobne
endpointy dla Geparda, FOLLOW i GCS. Po zatrzymaniu procesu FOLLOW trzeba
polegać na mechanizmach FC — martwy proces nie wyśle komendy LOITER.
Zależności publiczne i licencje opisuje [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
