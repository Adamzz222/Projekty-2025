# Rewizja Geparda przed rozszerzeniem o FOLLOW

Data: 2026-10-08. Źródło: `Gepard-main.zip` z Pobranych, SHA-256
`BAAEB5C47D941223AFE8BE6D99D86EE47D2C71A0F4FCDE334C3D7EC64EFB513F`.

To przegląd architektury i ścieżek istotnych dla śledzenia, konfiguracji,
testów, modułu mapowania i narzędzi. Nie jest certyfikacją poprawności każdego
pliku ani potwierdzeniem lotów. W chwili rewizji konfiguracja testów w Ubuntu
WSL zatrzymała się na `cmake: command not found`. W źródłach znaleziono 447
deklaracji TEST/TEST_F/TEST_P; liczba nie oznacza wykonanych testów.

Decyzja użytkownika: używamy stock ArduCopter **FOLLOW**, zamiast pierwotnego
GUIDED z regulatorem na Jetsonie. YOLO pozostaje. Publiczny kontroler działa
w ArduPilocie; nie kopiujemy jego implementacji do Geparda i nie zmieniamy
firmware. Cel nie potrzebuje nadajnika: Jetson publikuje oszacowany cel.

**Aktualizacja 2026-10-11 — zatwierdzona architektura:** użytkownik wybrał
opcjonalny moduł `modules/follow/` jako osobny proces obok Geparda. Pierwotny
plan ingerencji w HAL i główną aplikację z sekcji 6/10 poniżej został zastąpiony.
W fazie 1 dodano proces Python 3.11+ z publicznym `pymavlink`, lokalne wejście UDP,
testowy generator stanu celu, nadzór świeżości oraz adapter nagłówkowy C++.
Istniejące kamera, YOLO, geometria, MAVLink i konfiguracja Geparda pozostają bez
zmian. Osobny transport ma własny endpoint routera MAVLink; nie otwiera drugi raz
portu szeregowego zajętego przez Geparda. Powód odstępstwa od reuse transportu
C++: rozdzielenie procesów i możliwość dodania/wyłączenia rozszerzenia bez
przebudowy podstawowej aplikacji.

Aktualna instrukcja i zakres są w `modules/follow/README.md`, integracja w
`modules/follow/INTEGRATION.md`, a wyniki w `modules/follow/VALIDATION.md`.
Tabela w sekcji 10 dokumentuje wcześniejszą propozycję, nie listę wykonanych
zmian. Podłączenie live YOLO/tracker/geolokalizacja oraz Gazebo pozostają
kolejnymi etapami; sam generator współrzędnych nie sprawdza pipeline'u vision.

## 1. Obecna architektura

Gepard to C++17/CMake, CUDA/ISP i opcjonalny TensorRT na Jetsonie. Python służy
głównie narzędziom offline. Konfiguracja jest już w TOML. Zachowujemy ten podział.

| Obszar | Istniejąca odpowiedzialność |
|---|---|
| `include/gepard/` | Typy, wspólna geometria, zegar monotoniczny, logi, sidecary |
| `src/core/` | Geodezja, geometria, timeline, statyczne cele, protokoły, health |
| `src/hal/` | ICamera, IDetector, IVehicle, adaptery; wybór w factory.cpp |
| `src/isp/` | V4L2 RAW/AR0234, CUDA ISP, ekspozycja i bufory |
| `src/io/` | TOML, JSON/JSONL, JPEG, zapis klatek, logowanie |
| `src/app/` | CaptureLoop, DetectService, DropService, lifecycle i main |
| `modules/mapper/` | Osobny proces mozaikowania, wspólna geometria i sidecar |
| `tools/`, `scripts/` | Kalibracja, eksport YOLO, analiza lotów, wdrażanie |

CaptureLoop dostarcza strumień do DetectService niezależnie od zdjęć mappera.
Detekcja ma własny wątek i ograniczoną kolejkę. Mapper nie uczestniczy w
wyznaczaniu bieżącej pozycji śledzonego auta.

## 2. Dokładna ścieżka pixel -> pozycja

`src/app/detect_service.cpp:303` wywołuje `geom::pixelToGround()`; przy
`src/app/detect_service.cpp:327` wynik przechodzi przez `geo::offsetNE()`.
Ta sama ścieżka występuje w `src/app/detect_replay.cpp:229`.

`src/core/geom.cpp` zawiera:

- `pixelToRay`: odwrócenie dystorsji Brown-Conrady metodą Newtona;
- `rotCamToBody`: montaż nadir + korekta boresight RPY;
- `rotBodyToNed`: obrót kwaternionem body -> NED;
- `rayToGround`: przecięcie promienia z płaskim poziomym terenem;
- `pixelToGround`: powyższe operacje złożone w jedną funkcję.

Wynik to **North/East względem kamery**, a nie gotowy absolutny ENU.
`src/core/geo.cpp` ma `offsetNE` (NE -> WGS84) oraz `offsetBetween`
(WGS84 -> lokalne NE). ENU wymaga jawnej zamiany E/N i znaku osi pionowej.
Nie potrzebujemy drugiej implementacji geolokalizacji z publicznego repo.

## 3. Dane FC oraz 4. orientacja

`src/hal/vehicle_mavlink.cpp:699` i kolejne gałęzie obsługują:

- GLOBAL_POSITION_INT: lat/lon, wysokość MSL i relative_alt, prędkość N/E/D;
- ATTITUDE: roll/pitch/yaw, zamiana na kwaternion;
- ATTITUDE_QUATERNION: kwaternion body -> NED;
- GPS_RAW_INT: jakość fix i h_acc;
- HEARTBEAT: tryb, armed, autopilot i identyfikatory;
- CAMERA_FEEDBACK/TRIGGER, WIND, SERVO_OUTPUT_RAW, statusy oraz protokoły misji.

**Roll, pitch i yaw są uwzględniane.** Pozę interpoluje TelemetryTimeline,
orientację przez SLERP. Mapper korzysta ze wspólnej konwencji obrotów.

Istotna wada nazewnictwa: `last_agl_ = relative_alt / 1000.0` (linia 706).
Wysokość nad HOME nie jest automatycznie wysokością nad lokalnym gruntem.
Przed SIM_VISION/REAL potrzebne jawne datum wysokości i model płaszczyzny gruntu.
Brakuje translacji kamera-FC/GNSS (lever arm); jest korekta kątowa montażu.

## 5. Kamera i synchronizacja

ICamera już ma implementacje SimCamera, V4L2Camera i ReplayCamera.
SimCamera używa ZeroMQ strumienia DroneSim, nie gotowej kamery Gazebo.
V4L2Camera korzysta z istniejącego AR0234/CUDA ISP; kalibracja zawiera
fx/fy/cx/cy, dystorsję, rozdzielczość i boresight. Zachowujemy te moduły.

ReplayCamera czyta katalog JPEG, nie plik MP4. Narzędzia offline odtwarzają
sidecary i detekcje; do fazy wideo potrzebne rozszerzenie wejścia z timestampami.
FPS fizycznej kamery nie jest jeszcze jawnym parametrem V4L2CameraConfig.

Synchronizacja istnieje, ale ma ograniczenia:

- Telemetria ma czas **odbioru**, a pozycja jest łączona z ostatnią orientacją;
  brak oddzielnego ograniczenia wieku orientacji oraz TIMESYNC.
- SimCamera także nadaje czas odbioru. Sztuczne opóźnienie obrazu nie może
  być ukrywane przez przepisanie timestampu na chwilę odbioru.
- V4L2 używa timestampu bufora z korektą offsetu zegara; kod opisuje go jako
  koniec klatki, więc nie należy bez pomiaru nazywać go środkiem ekspozycji.
- `sampleNear()` ogranicza dystans do końców timeline, ale interpolacja wewnątrz
  luki nie sprawdza maksymalnej szerokości przedziału.
- CAMERA_FEEDBACK daje zatrzaśniętą pozę dla zdjęć, nie rozwiązuje automatycznie
  synchronizacji całego strumienia detekcji.

## 6. MAVLink

Jeden MavlinkVehicle obsługuje TCP, UDP i serial. Używa wygenerowanych nagłówków
`ardupilotmega`, własnego RX/TX i protokołów komend/misji. Reuse zamiast drugiego
połączenia Python/pymavlink w aplikacji. `FOLLOW_TARGET` wymaga rozszerzenia HAL.

Obecne wiadomości companion są wysyłane z system ID FC. Wirtualny cel FOLLOW
musi mieć **odrębne, stałe source sysid**, zgodne z `FOLL_SYSID` FC. Nie używać
automatycznego wyboru pierwszego zauważonego celu. Trzeba filtrować przychodzącą
telemetrię po właściwym FC i mierzyć świeżość jego heartbeat/pozycji osobno.
Samo zliczanie obcych pakietów nie chroni stanu pojazdu przed ich użyciem.

Kolejka zwykłych komend nie może odtworzyć zaległych pozycji ruchomego celu po
reconnect. Publikator celu potrzebuje polityki latest-only i terminu ważności.

## 7. Co zostaje oraz 8. co rozszerzamy

Zostają: C++17/CMake, TOML, YOLO/TensorRT i dekoratory detektora, HAL kamer,
geometria i geodezja Geparda, infrastruktura testów, logi i istniejące profile.
Mapper i funkcje misji mają odrębne zadania; nie włączamy ich w regulator FOLLOW.

TargetStore **nie jest trackerem**: grupuje według etykiety i odległości,
uśrednia całą historię GPS i sortuje po liczbie trafień. To sensowne dla
nieruchomych celów przelotu, niewłaściwe dla samochodu. Nie używać
`targets()[0]` ani publikowanego co kilka sekund `targets.json` jako wejścia FOLLOW.

Nowa ścieżka:

```text
camera -> istniejące YOLO -> tracker + LOCK -> konfigurowalny punkt bbox
       -> istniejąca geolokalizacja -> estymator -> TargetSource
Gazebo / generator scenariuszy ---------------------> TargetSource
TargetSource -> nadzór świeżości/tożsamości -> FOLLOW_TARGET -> ArduCopter FOLLOW
```

TargetSource niesie: identyfikator celu i sesji, czas pomiaru i odbioru,
ostatnią rzeczywistą obserwację, pozycję z datum, prędkość/przyspieszenie,
kowariancję/jakość oraz status observed/predicted/lost/error. Predykcja nie
odświeża wieku ostatniej obserwacji. Ground truth jest wejściem tylko w trybie
SIM_GROUND_TRUTH, a w SIM_VISION służy wyłącznie do oceny błędu.

Bottom-center domyślnie: `u=x+w/2`, `v=y+h`; obecnie używany jest center.
Przy widoku nadir/uciętym bbox bottom-center nie musi wskazywać kontaktu z gruntem;
punkt i model powierzchni trzeba zweryfikować na scenach, a nie uznać za bezbłędne.
Detektor dziś odrzuca pozę/AGL/tilt PRZED inference; tracker powinien móc utrzymać
ID również wtedy, gdy akurat nie można poprawnie geolokalizować obiektu.

## 9. Publiczne implementacje i licencje

| Reuse | Źródło | Decyzja / ograniczenie |
|---|---|---|
| Kontroler | [ArduPilot FOLLOW](https://ardupilot.org/copter/docs/follow-mode.html) | Wybrany przez użytkownika; użycie stock firmware |
| Kod referencyjny FOLLOW | [mode_follow.cpp 4.6.3](https://github.com/ArduPilot/ardupilot/blob/Copter-4.6.3/ArduCopter/mode_follow.cpp) | GPL; nie kopiujemy go do companion |
| Publikacja celu | [follow-target-send.lua](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_Scripting/applets/follow-target-send.lua) | Referencja protokołu; w Gepardzie istniejący transport C++ |
| Tracker | [FoundationVision/ByteTrack](https://github.com/FoundationVision/ByteTrack) | MIT; wydzielić tracker z deploy/ncnn/cpp, bez wymiany YOLO na NCNN |
| Alternatywa | [BoT-SORT](https://github.com/NirAharon/BoT-SORT) | MIT; GMC/ReID do oceny przy zmianach ID; większy koszt integracji |
| Estymacja | [mherb/kalman](https://github.com/mherb/kalman) | MIT/Eigen; kandydat, wymaga modelu F(dt), Q(dt), strojenia i testów numerycznych |
| Symulacja | [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo) | LGPL-3.0; oficjalny plugin SITL/Gazebo, bez konieczności ROS |

Każdy import kodu musi mieć przypięty commit, zachowane LICENSE i opis lokalnych
zmian. Archiwum Geparda nie zawiera głównego pliku LICENSE. Licencje YOLO/modelu
pozostają osobnym zagadnieniem; [Ultralytics](https://www.ultralytics.com/license)
oferuje AGPL-3.0 i licencję komercyjną, nie MIT. Nie zmieniamy istniejącego YOLO.

ByteTrack wymaga niskich confidence do drugiego etapu kojarzenia. Obecny próg
`DetectorModel.conf` działa już wewnątrz TensorRT i potem ponownie w filtrze;
samym dołożeniem trackera nie odzyskamy odrzuconych detekcji. W publicznych
implementacjach sprawdzić również dt (często stałe 1), wygaszanie po liczbie
klatek i filtrowanie klas. Nie ma gwarancji tożsamości po zasłonięciu.

Nie wybieramy DroneKit follow_me (prosty przykład simple_goto), MAVSDK FollowMe
(dokumentowany dla PX4) ani nowego regulatora Ruckig, ponieważ wybrano stock FOLLOW.

## 10. Plan zmian plik po pliku

Nazwy nowych plików są planem, a nie opisem istniejących funkcji.

| Faza | Pliki | Zmiana |
|---|---|---|
| 1 | `src/core/follow_target.hpp/.cpp` | Kontrakt stanu celu, walidacja, świeżość, decyzja publish/hold |
| 1 | `src/hal/target_source.hpp`, `target_source_udp.cpp` | Wymienne źródło, ground truth UDP, kontrola kolejności i sesji |
| 1 | `src/hal/follow_mavlink.cpp`, `vehicle_mavlink.hpp/.cpp` | FOLLOW_TARGET przez istniejący link; odrębny sysid celu; latest-only, FC filter |
| 1 | `src/app/follow_service.hpp/.cpp`, `main.cpp` | Pętla FOLLOW niezależna od kamery dla GT, watchdog i lifecycle |
| 1 | `src/io/config.hpp/.cpp`, `config/follow_sim.toml` | Parametry źródła, timeoutów, identyfikatorów; wykluczenie follow+drop |
| 1 | `tools/sim_follow_target.py`, `tools/test_follow_sitl.py` | Scenariusze wejściowe, integracja i pomiary z SITL |
| 1 | `tests/test_follow_target.cpp`, `test_follow_wire.cpp` | Świeżość, maska capabilities, datum/osi, loss, NaN, opóźnienia, restart |
| 2 | `src/hal/tracker.hpp`, `tracker_bytetrack.cpp`, `third_party/bytetrack/` | Adapter sprawdzonego publicznego trackera i LOCK |
| 2 | `src/app/detect_service.*`, `src/hal/detector_trt.cpp`, `detector_multi.cpp` | Oddzielić progi detekcji od akceptacji celu; callback detekcji bez drugiego YOLO |
| 2 | `src/hal/camera_replay.*`, ewentualnie `camera_video.*` | Wideo z właściwymi timestampami; testy kilku podobnych obiektów |
| 3 | `src/core/target_geolocation.*`, `src/core/timeline.*` | Cienki adapter istniejącej geometrii, punkt bbox, datum, max gap/age |
| 3 | `src/hal/vehicle_mavlink.*`, `camera_sim.cpp`, `include/gepard/types.hpp` | Jawne czasy pomiarów, stan zegarów, wiek orientacji |
| 4 | `src/core/target_estimator.*` | Filtr pozycji/prędkości/przyspieszenia w metrach, covariance i outliers |
| 5 | `simulation/`, adapter kamery Gazebo | Gazebo plugin/SITL, obrazy i oddzielny kanał ground truth; bez ROS |
| 6 | `src/core/follow_target.*`, `src/app/follow_service.*` | Pełne loss/reacquisition i scenariusze restartów; minimum failsafe już w fazie 1 |
| 7 | `config/follow_real.toml`, istniejące HAL V4L2/serial | Jetson USB FC i kalibracja rzeczywistego zestawu |
| wspólne | `CMakeLists.txt`, `README.md`, `docs/FOLLOW.md`, `THIRD_PARTY_NOTICES.md` | Build, uruchomienie, źródła/licencje, wyniki testów |

Zachowujemy TOML zamiast wprowadzać drugi parser YAML. Przykładowe docelowe
uruchomienie: `gepard --config config/follow_sim.toml`. Python tylko w narzędziach.

## Ryzyka i bramki faz

1. **Wersja FC.** Obecne docs FOLLOW opisują FOLL_TIMEOUT i shaping PVA; kod
   Copter-4.6.3 ma timeout 3000 ms i starszy algorytm. Test musi zapisać wersję
   i rzeczywiście dostępne parametry. Nie zakładać możliwości master w stable.
2. **Utrata celu.** Samo zakończenie publikacji może zostawić kilka sekund ruchu.
   Nadzór na Jetsonie musi wykonać reakcję przy działającym linku, FC chronić
   po śmierci procesu/zerwaniu łącza. Nie przesyłać starego celu z nowym czasem.
3. **Przejęcie pilota.** Po zmianie trybu przez pilota brak automatycznego powrotu
   do FOLLOW. Nie uzbrajać ani startować rzeczywistego drona z pętli źródła celu.
4. **Dwa metry.** To nominalny offset, nie gwarancja. Przy 10 m/s i hamowaniu
   4 m/s² sama droga zatrzymania wynosi 12,5 m, przed opóźnieniem i narastaniem
   hamowania. Wynik zależy też od hamowania auta; mierzyć względny przelot,
   minimum odstępu oraz czas reakcji. Nie zaliczać scenariusza bez danych.
5. **Widoczność.** Przy kamerze nadir przechylenie koptera może wyrzucić auto
   z kadru; limit tilt 25°, twarde AGL 5..500 m i obecny tiling są z misji
   mapowania. Trzeba je zweryfikować dla bliskiego follow.
6. **Etapy.** Najpierw jednostkowe testy źródła/protokołu i istniejąca regresja,
   potem rzeczywisty SITL: postój, ruch, przyspieszenie, ostre hamowanie, skręty,
   loss 100/500 ms/stały, odcięcie linku i restart procesu. Kamera oraz tracker
   dopiero po zaliczeniu podstawowej pętli. Gazebo/REAL nie są potwierdzone samym
   testem jednostkowym ani generatorem trajektorii.
