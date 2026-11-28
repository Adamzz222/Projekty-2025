> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Gepard FOLLOW — osobny moduł z demonstracją 3D

**Stan prac 06.11: [poprawione podejście do ArUco](IMPROVED_LANDING.md).**
GUIDED przejmuje na 3 m, wyrównanie pozostaje na 1,5 m, próg końcowego LAND
zależy od obrysu kodu w kadrze (0,65–0,9 m), a końcowa prędkość wynosi 0,4 m/s.
Zaliczono **383 testy jednostkowe** i pięć ukończonych prób bieżącej wersji:
trzy lądowania precyzyjne oraz osobno reakcję na utratę i całkowity brak kodu.
Na nieruchomej planszy błąd kontaktu wyniósł **5,1 cm** dla czystego kodu
i **4,0 cm** dla zabrudzonego; na zabrudzonej platformie jadącej 1 m/s —
**4,5 cm**. Wszystkie trzy lądowania zakończyły się automatycznym rozbrojeniem.
[Nagrania, wykresy i oryginalne raporty — archiwum](evidence/ARCHIWUM.md#plik-fee12ede36ca5d46).
Są to wyniki Gazebo/SITL z pokładem 3×3 m, bez walidacji sprzętowej.
Przerwana sesja ruchoma `c8b878` nie ma końcowego raportu i nadal nie jest PASS.
Wcześniejsze wyniki, w tym FAIL czystej kontroli z 30.10, pozostają zachowane.
[Eksperyment odczytu cienkich przecięć](evidence/damage-recovery/README.md)
pozostaje osobnym testem obrazów, poza sterowaniem lotem.

**Poprzednia seria (25.10): [zabrudzony i przecięty ArUco](DAMAGED_LANDING.md).**
192 obrazy oraz pięć pełnych lotów. Nowe loty, w tym kontrolny z czystym kodem,
nie zaliczyły lądowania precyzyjnego; ujawniły ograniczenia odczytu uszkodzonej
obwódki oraz utrzymania kodu w kadrze podczas podejścia.
[Nagrania i wyniki tej serii — archiwum](evidence/ARCHIWUM.md#plik-09b98fe33d703216).

Nowy tor lądowania: [centrowanie ArUco przed zniżaniem](CENTERED_LANDING.md).
Kamera jest pionowo w dół, pod środkiem drona. Na około 1,5 m nad planszą
dron ma wycentrować kod i uspokoić ruch przez 2 s, a następnie zejść do kontaktu.
**Historyczne przyziemienia Gazebo/SITL PASS z 24.10: 4,6 cm od środka nieruchomej platformy
i 5,7 cm na platformie jadącej 1 m/s; w obu próbach ponad 2 s stabilności
oraz automatyczne rozbrojenie.**
Zaliczone także utrata obrazu przed końcowym podejściem i zwykłe RTL bez kodu;
łącznie cztery próby oraz 362 testy jednostkowe.
[Nagranie i pomiary — archiwum](evidence/ARCHIWUM.md#plik-0febc5e1603c2d7a). Zapisane wyniki
[poprzedniej polityki RTL](RTL_LANDING.md) z 22 października dotyczą zawisu
po utracie dużego kodu; nie są wynikiem nowego podejścia.
Po [przygotowaniu Gazebo](simulation/gazebo/SETUP.md)
uruchom z katalogu modułu `simulation/gazebo/run-landing.cmd` albo
`simulation/gazebo/run-landing-moving.cmd` (platforma 1 m/s).

Profil FOLLOW: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](AR0234.md).
Nowe lądowanie używa osobnego profilu kamery
[pionowo w dół, pod środkiem drona](config/centered-landing-vision.toml).

Ten katalog zawiera niezależny proces Python: odbiera stan wybranego celu przez
lokalny UDP, sprawdza jego tożsamość i świeżość, a następnie przekazuje go do
standardowego trybu FOLLOW w ArduCopter. Sterowanie lotem wykonuje istniejący
`AP_Follow`; punktem odniesienia jest **Copter-4.7.1**. Nie przenosimy kontrolera
lotu do Pythona. [Źródło AP_Follow 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Follow/AP_Follow.cpp)

Sam proces FOLLOW można skopiować do innego katalogu i uruchomić osobno.
Opcjonalny tor wizyjny wymaga umieszczenia go w `modules/follow`, ponieważ
kompiluje adapter do istniejącej geometrii C++ Geparda.
Oryginalne pliki Geparda oraz istniejący YOLO pozostają bez zmian. Kopiowanie
folderu nie podłącza automatycznie wyników kamery do FOLLOW.

**Aktualny etap:** [SIM_VISION z ArUco](VISION.md) odczytuje planszę 80×80 cm
z kamery drona, używa oryginalnej geometrii Geparda i estymuje ruch z obrazu.
Domyślny widok jest z 30 m; [strefa pracy](WORK_AREA.md) ogranicza FOLLOW
z uwzględnieniem zapasu na hamowanie. Obraz zawiera szum, rozmycie i lekką mgłę.
YOLO pozostaje bez zmian; bieżący wariant śledzi znacznik ID 0 na samochodzie.
Obraz jest synchronizowany z idealną pozą własnego drona z symulatora.

**Zachowany etap 1:** syntetyczne źródło GroundTruth, kontrakt celu JSON,
transport MAVLink `FOLLOW_TARGET`, nadzór świeżości i log CSV oraz opcjonalny
nagłówek C++ do publikacji UDP. Nie ma jeszcze trackera pojazdu bez znacznika,
adaptera rzeczywistej kamery i zsynchronizowanej telemetrii FC. Demonstracja Gazebo dodaje
scenę 3D z fizyką drona i pozycją auta ze świata symulacji. To moduł do rozwoju i
weryfikacji, nie potwierdzony system gotowy do lotu na sprzęcie. Aktualne dowody
i ograniczenia testów są w [VALIDATION.md](VALIDATION.md).

Do przekazania koledze: [HANDOFF.md](HANDOFF.md). Wykresy zapisanych lotów:
[hamowanie — archiwum](evidence/ARCHIWUM.md#plik-e2c3588b17fa729f),
[utrata danych — archiwum](evidence/ARCHIWUM.md#plik-1fb9ad1d2a7e7e16),
[zakręty — archiwum](evidence/ARCHIWUM.md#plik-f7d17fa7db7c0821) oraz
[galeria HTML — archiwum](evidence/ARCHIWUM.md#plik-078df68c27bd8acc). Audyt istniejącego projektu: [AUDIT.md](AUDIT.md).

## Zobacz drona lecącego za autem w 3D

[Demonstracja Gazebo](simulation/gazebo/README.md) uruchamia prostą scenę,
osobny ArduCopter SITL oraz ten sam proces FOLLOW. Domyślnie auto jedzie po
losowanej, płynnej trasie: zmienia łuki, tempo jazdy oraz momenty hamowania
i postoju oraz cofa. Limit wynosi 40 km/h, a dron startuje na 30 m
i podąża nominalnie 6 m za autem. Widok FPV pokazuje obraz z kamery RGB
zamocowanej na symulowanym dronie. Ruch drona wynika z fizyki Gazebo
i poleceń autopilota. Auto jest poruszane kinematycznie; jego pozycję odczytujemy
ze sceny wyłącznie do oceny błędu. Domyślne sterowanie pochodzi z obrazu ArUco.
Poprzednie źródło można wybrać przez `--target-source ground-truth`.
Każdy start losuje nową trasę; `--seed 123` pozwala powtórzyć konkretny przebieg.
Dotychczasowy slalom jest dostępny przez `--scenario slalom`.

Instalację i uruchomienie w Ubuntu / WSL2 opisuje instrukcja demonstracji.
Kod sceny i narzędzia znajdują się wewnątrz tego modułu; Gazebo oraz publiczna
wtyczka ArduPilot są instalowane osobno. Automatyczne uzbrojenie i start są
ograniczone do własnego, izolowanego procesu SITL utworzonego przez launcher.

## Instalacja i sprawdzenie konfiguracji

Wymagany jest Python **3.11+**. Poniższe polecenia wykonuj w katalogu `follow`
na Linuxie lub wewnątrz jednej dystrybucji WSL. Generator celu i odbiornik muszą
działać w tym samym systemie i domenie zegara monotonicznego.

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python main.py --config config/sim.toml --check
```

`--check` tylko parsuje i sprawdza konfigurację; nie otwiera socketów ani nie
łączy się z FC. Zależność jest przypięta do `pymavlink==2.4.50`.
[Wydanie pymavlink](https://pypi.org/project/pymavlink/2.4.50/)

Pakiet przenośny zawiera kod, konfigurację, testy i dokumentację. Środowisko
`.venv`, binaria `.sitl`, logi i katalogi wyników tworzysz lokalnie; nie są
wymaganymi elementami kopiowanego modułu.

## Najpierw lokalny dry run

Uruchom generator w pierwszym terminalu z aktywnym środowiskiem:

```bash
python tools/sim_target.py --scenario constant --duration 60
```

W drugim terminalu, z tego samego katalogu i środowiska:

```bash
python main.py --config config/sim.toml --dry-run --duration 30
```

Ten tryb odbiera JSON i zapisuje CSV w `logs`; nie łączy się z FC. Świeży cel
powinien doprowadzić do stanu `READY` i rekordów `DRY_RUN_TARGET`. Nie oznacza to
potwierdzonego ruchu symulatora. Generator ma scenariusze `stationary`,
`constant`, `brake`, `accelerate`, `hard_brake`, `turn90`, `uturn`, `loss100`,
`loss500`, `disappear` i `delayed`; dokładne opcje pokazuje
`python tools/sim_target.py --help`.

Każde uruchomienie generatora ma nową sesję. Po jego restarcie uruchom odbiornik
ponownie: utrata świeżości nie zwalnia blokady poprzedniej sesji.

## Uruchomienie z SITL

Przygotuj ArduCopter SITL osobno, zgodnie z
[instrukcją ArduPilot](https://ardupilot.org/dev/docs/setting-up-sitl-on-linux.html).
Sam pakiet FOLLOW nie zawiera firmware. Użyj osobnego endpointu MAVLink dla
modułu i ustaw go w `[mavlink] endpoint`; `tcp:127.0.0.1:5772` w przykładzie jest
konfiguracją połączenia, nie poleceniem uruchomienia symulatora.

1. W GCS ustaw i sprawdź parametry FC zgodne z tabelą `[fc_parameters]` w
   `config/sim.toml`. Jest to lista wartości oczekiwanych, **nie plik parametrów
   automatycznie wgrywany do FC**. Uwzględnij wymagany przez profil
   `FOLL_TIMEOUT = 0.5` s i firmware, który ten parametr udostępnia.
2. Uruchom generator z pozycją i wysokością terenu odpowiadającą scenie SITL.
   `--alt` oznacza wysokość celu nad średnim poziomem morza, nie AGL. Przykład
   poniżej zakłada teren na 200 m AMSL przy `50, 19`.
3. Uruchom moduł i poczekaj na `READY`. Brak odczytu wymaganego parametru,
   niezgodna wartość, brak świeżej telemetrii lub celu blokują publikację.
   Jeśli gotowość początkowa nie pojawi się w `startup_timeout_s` (domyślnie
   20 s), proces kończy się błędem.
4. Uzbrojenie, start i wejście w FOLLOW wykonuje operator symulacji przez GCS.
   `main.py` nie wykonuje żadnej z tych czynności. Obserwuj stan `FOLLOWING`
   oraz ruch i tryb raportowane przez FC.

```bash
# Terminal źródła; te współrzędne muszą pasować do własnej sceny SITL.
python tools/sim_target.py --scenario constant --lat 50 --lon 19 --alt 200 --duration 120
```

```bash
# Terminal modułu.
python main.py --config config/sim.toml
```

Przykładowy profil oczekuje wirtualnego celu `sysid=42`, FC `sysid=1`, wejścia
JSON `127.0.0.1:15151`, publikacji 10 Hz i maksymalnego wieku obserwacji 0,3 s.
`FOLL_OFS_TYPE=1`, `FOLL_OFS_X=-2`, `FOLL_OFS_Y=0`, `FOLL_OFS_Z=-8` oznaczają
nominalnie 2 m za celem względem jego kierunku i 8 m nad jego wysokością.
To zadane przesunięcie, nie gwarantowany odstęp przy ruchu. `FOLL_ALT_TYPE=0`
wybiera wysokość absolutną. Wartości zmieniaj spójnie w FC i konfiguracji;
profil z przesunięciem względem kierunku wymaga `heading_rad` w obserwacji.
[Definicje parametrów w firmware 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Follow/AP_Follow.cpp)

Profil `sim.toml` odrzuca obserwacje z prędkością celu ponad 3 m/s. Profil
`sim-fast.toml` dopuszcza 10 m/s i wymaga offsetu 10 m. To limit wejścia celu,
nie ogranicznik prędkości drona. Sam moduł nie przełącza profili automatycznie;
FC musi mieć zgodne parametry. Launcher Gazebo dobiera profil i parametry
własnego SITL: do 3 m/s używa odstępu 2 m, powyżej 3 m/s — 10 m.
Próba 10 m/s przy odstępie 2 m nie przeszła
testu ostrego hamowania (5,62 m przed celem). Szczegóły obu profili i dowody
są w [VALIDATION.md](VALIDATION.md).

## Zachowanie po utracie danych

Proces publikuje tylko przy zgodnych parametrach FC, świeżej telemetrii i
ważnym celu. Po utracie tych warunków podczas prowadzonego FOLLOW zatrzymuje
publikację i, jeśli połączenie jeszcze działa, żąda LOITER. Stan FC, a nie samo
wysłanie żądania, jest potwierdzeniem zmiany trybu. Powrót danych nie uruchamia
automatycznie śledzenia ponownie; zatrzymanie pozostaje zatrzaśnięte do restartu.
Przejęcie trybu lub rozbrojenie przez operatora również wymaga restartu modułu.

Po zerwaniu łącza albo nagłym zakończeniu procesu nie można wysłać skutecznego
żądania LOITER. Wówczas działa timeout celu i pozostałe mechanizmy firmware.
W tym profilu FC musi zgłosić `FOLL_TIMEOUT=0.5` s; zachowanie i opóźnienie
zatrzymania trzeba sprawdzać na użytym firmware. Nie jest to gwarancja
natychmiastowego zatrzymania ani przełączenia trybu przez martwy proces.
[Obsługa timeoutu w AP_Follow](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Follow/AP_Follow.cpp)

## Źródło celu i podłączenie Geparda

Wejście to jeden obiekt JSON v1 na datagram: `schema_version`, `session`,
`seq`, `target_id`, `capture_mono_ns`, pozycja WGS84/AMSL i prędkość NED.
Odbiornik przypina `target_id` z konfiguracji oraz pierwszą zaakceptowaną sesję,
odrzuca powtórzenia i stare obserwacje. Czas oznacza epokę pomiaru, nie moment
ponownego wysłania. Pełny kontrakt i opcjonalny adapter
`integration/UdpTargetSink.hpp` opisuje [INTEGRATION.md](INTEGRATION.md).

Źródło C++ i proces Python muszą współdzielić Linux `CLOCK_MONOTONIC`.
Nie wolno bez konwersji mieszać zegarów Windows/WSL, różnych maszyn lub VM.
UDP celu jest lokalny i odrębny od połączenia MAVLink.

Przy przyszłym podłączeniu rzeczywistego FC użyj `mavlink-router` jako
właściciela urządzenia szeregowego oraz osobnych endpointów dla Geparda,
FOLLOW i GCS. Dwa procesy nie powinny równocześnie otwierać tego samego USB/UART.
Router rozprowadza komunikaty pomiędzy endpointami; ich adresy należy
skonfigurować jawnie. [Repozytorium mavlink-router](https://github.com/mavlink-router/mavlink-router)

YOLO pozostaje detektorem. Następny etap musi dostarczyć trwałe ID wybranego
obiektu, geolokalizację zsynchronizowaną z ekspozycją oraz estymację prędkości
i jakości. `TargetStore` istniejącego Geparda tworzy centroid obserwacji do
inwentaryzacji statycznych obiektów, więc nie zastępuje trackera ruchomego celu.
ByteTrack nie jest jeszcze zależnością tego modułu.

## Testy i kolejne etapy

Testy modułu, bez uzbrajania i bez lotu:

```bash
python -m pip install -r requirements-vision.txt
python -m unittest discover -s tests -v
```

Pełny zestaw obejmuje opcjonalny tor wizyjny: wymaga NumPy, OpenCV oraz
`libopencv-dev`, `pkg-config` i `g++` do adaptera oryginalnej geometrii Geparda.
Te zależności systemowe instaluje `simulation/gazebo/setup.sh`.

Test wymiany UDP pomiędzy C++ i Pythonem wymaga Linuxa/WSL, `g++` oraz
nagłówków `nlohmann_json` (na Ubuntu: `nlohmann-json3-dev`). Bez nich zgłasza
pominięcie; przejście samych pozostałych testów nie potwierdza adaptera C++.

Osobne narzędzie integracyjne uruchamia **własny lokalny proces SITL** i
automatyzuje parametry testowe, uzbrojenie oraz lot wyłącznie tej symulacji:

```bash
python tools/test_sitl.py --binary /absolute/path/to/arducopter --scenario brake --speed 3
```

Pełny zestaw scenariuszy, najwyżej dwie odizolowane instancje SITL równocześnie:

```bash
python tools/test_sitl_suite.py --binary /absolute/path/to/arducopter --jobs 2
```

Zestaw obejmuje również `accelerate`, `hard_brake`, `source_restart` i
`link_loss`; dwa ostatnie sprawdzają restart źródła oraz przerwę w połączeniu
modułu z FC. Są to próby SITL bez Gazebo.

Ta automatyzacja dotyczy narzędzia testowego, nie `main.py`. Test używa ustawień
przeznaczonych wyłącznie dla SITL; nie przenoś generowanego `sitl-only.parm` na
sprzęt. Wyniki i identyfikator binarium trafiają do `test-results`. Lista
scenariuszy to możliwości narzędzia, nie deklaracja, że wszystkie przeszły.
Stan walidacji zapisano w [VALIDATION.md](VALIDATION.md).

Do odtworzenia wykresów z dołączonych danych (opcjonalna zależność, niewymagana
do pracy FOLLOW):

```bash
python -m pip install -r requirements-plots.txt
python tools/plot_results.py
```

Przed kolejnym etapem potrzebne są osobne dowody dla: utrzymania tożsamości
obiektu i zaniku widoczności, błędu projekcji i wysokości, opóźnienia całego toru
obrazu, estymacji ruchu oraz zachowania po zerwaniu połączenia. Pełna wizja,
Gazebo, unikanie przeszkód i próby sprzętowe nie wynikają z samego zaliczenia
testów transportu. Pochodzenie komponentów opisuje
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
