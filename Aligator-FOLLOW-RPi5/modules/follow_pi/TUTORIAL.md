# FOLLOW i lądowanie krok po kroku

Instrukcja dotyczy Raspberry Pi 5, Raspberry Pi Global Shutter Camera IMX296 i koptera z ArduCopterem. Moduł działa w osobnych procesach. W tym wydaniu źródłem obrazu jest pojedyncza plansza ArUco. Obejrzyj [parametry do kalibracji](KALIBRACJA.md) i [raport testów Gazebo](TESTY_GAZEBO.md) przed doborem ustawień do własnego drona.

## 1 Rozpakuj właściwy wariant

| Wariant | Miejsce rozpakowania | Katalog poleceń |
| --- | --- | --- |
| Gepard | Katalog główny projektu z `CMakeLists.txt` | `modules/follow_pi` |
| Aligator | Katalog główny Aligatorpy z `Application` | `modules/follow_pi` |
| Minimum | Pusty katalog na Pi | `follow` |

Wejdź do katalogu z prawej kolumny. Wszystkie dalsze polecenia wykonuj właśnie tam. Odczytaj `WARIANT.md` z paczki. W wariantach projektowych wskaże dodatkowy tutorial integracji z usługami danego projektu.

Każda paczka zawiera kompletny kod potrzebny do obu funkcji. Nazwy pakietów `gepard_follow`, `gepard_landing` i `gepard_vision` pochodzą z projektu, w którym powstały. Kopie tych pakietów są częścią każdej paczki, także minimum.

## 2 Zrozum przepływ danych

W FOLLOW proces `follow_camera.py` pobiera klatkę CSI i czas jej ekspozycji. Detektor odczytuje ID 0 i narożniki. Geometria daje pozycję auta względem kamery. Telemetria autopilota z czasu ekspozycji pozwala obliczyć położenie celu w WGS84. Filtr kolejnych obserwacji estymuje prędkość i przyspieszenie. Orientacja nadruku określa przód auta, również przy cofaniu. Po rozgrzaniu filtra źródło przekazuje stan celu lokalnym UDP. `bridge.py follow` sprawdza świeżość, sesję, parametry FC oraz strefę pracy i wysyła `FOLLOW_TARGET`.

W lądowaniu `pi_camera.py` wylicza z obrazu wektor kamera–plansza w osiach przód, prawo, dół. `bridge.py landing` przekazuje `LANDING_TARGET` i nadzoruje przejście od RTL przez centrowanie do końcowego LAND. Końcowa korekta względem planszy opiera się na pomiarze względnym z obrazu.

W danej sesji uruchom jeden aktywny kontroler i jedno wybrane źródło jego obserwacji. Operator rozpoczyna lot i wybiera tryb wejściowy. `--dry-run` pozostawia komunikację mostka z FC wyłączoną, a `--live` ją włącza. Osobna opcja `--publish` w procesie kamery uruchamia wyłącznie lokalną publikację pomiarów. Podgląd FOLLOW pobiera telemetrię i prosi FC o synchronizację oraz częstotliwość komunikatów.

## 3 Zainstaluj środowisko

Zainstaluj Raspberry Pi OS 64-bit z Pythonem 3.11 lub nowszym. Podłącz kamerę przy wyłączonym zasilaniu. Pi 5 potrzebuje taśmy CSI Standard–Mini 15→22 pin. Użyj obiektywu C/CS i ustaw ostrość dla swoich odległości pracy.

```bash
bash install.sh
source .venv/bin/activate
rpicam-hello --list-cameras
python bridge.py follow --check
python bridge.py landing --check
```

Instalator pobiera systemowy Picamera2, OpenCV, NumPy i narzędzia kamery. Tworzy lokalny venv z dostępem do bibliotek systemowych i instaluje pymavlink. Na liście sensorów sprawdź `imx296`. Dla drugiej kamery zapamiętaj jej indeks i używaj tego samego `--camera-num` podczas kalibracji oraz pracy.

Oczekiwany wynik `--check` to wydruk konfiguracji i kod zakończenia 0. Ta kontrola potwierdza poprawność pliku. Sprawdzenie rzeczywistych parametrów FC następuje po nawiązaniu komunikacji w aktywnym mostku.

## 4 Wykonaj próbę bez kamery

```bash
python bench.py --output logs/bench
```

Oczekuj sześciu wpisów PASS. Otwórz `logs/bench/frames.png` i `results.json`. Test obejmuje kod pośrodku, z prawej strony, z rysą, dwa identyczne ID, ucięcie kodu oraz starą klatkę. Pierwsze trzy obrazy powinny dać pomiar, pozostałe jego odrzucenie.

Pełne paczki zawierają też zestaw regresji.

```bash
python -m unittest discover -s tests -v
```

Wariant minimum dostarcza test `bench.py`. Wyniki testów kontrolerów, uruchomionych na komputerze podczas wydania, opisuje [weryfikacja](WERYFIKACJA.md).

## 5 Wydrukuj planszę i sprawdź surowy odczyt

Wydrukuj `assets/aruco-landing-80cm.svg` w skali 100%. Zmierz zewnętrzny wymiar białej planszy 800 × 800 mm i bok czarnego obrysu 640 mm. Detektor używa 0,64 m jako wielkości kodu. Biały margines wynosi 80 mm na stronę. Dla FOLLOW zamontuj nadruk górną krawędzią ku przodowi auta.

```bash
python pi_camera.py --calibration config/camera.example.json --frames 100
```

Przykładowe wartości optyki umożliwiają wstępny podgląd. Pozycja metryczna staje się miarodajna po kalibracji. W JSON obserwacji zobaczysz `status`, `age_ms`, `edge_px`, `position_body_m` oraz `published`. Dla widocznego kodu oczekuj `OBSERVED`. Przy zasłonięciu kodu pojawi się `MARKER_LOST`. Podgląd ma `published = false`.

## 6 Zmierz optykę i zamocowanie

Wydrukuj `assets/chessboard-a4.svg` na płaskim podłożu. Wzór zawiera 9 × 6 wewnętrznych narożników. Zmierz bok kratki, nominalnie 22 mm. Ustaw ostrość i unieruchom obiektyw.

```bash
python calibrate.py capture obrazy --profile config/camera.example.json
python calibrate.py fit obrazy --profile config/camera.example.json --square-mm 22 --out config/landing-camera.json
```

Wpisz rzeczywisty bok kratki w `--square-mm`. Enter zapisuje nowy obraz, `q` kończy zbieranie. Celuj w około 20 ujęć, zmieniając pozycję i kąt wzorca w obu osiach. Skrypt wymaga co najmniej 14 poprawnych widoków, odpowiedniego pokrycia kadru i nachyleń. Co czwarte ujęcie służy do kontroli. W raporcie pojawi się RMS i liczba próbek uczących oraz odłożonych.

Skrypt zapisuje `measured = true` dopiero po zaakceptowanym dopasowaniu. Pola `fx/fy/cx/cy`, dystorsja, rozdzielczość i `scaler_crop` muszą odpowiadać rzeczywistemu przechwytywaniu. Zmiana ostrości, obiektywu lub kadru wymaga nowej kalibracji.

Następnie zmierz mocowanie. Dla lądowania ustaw `pitch_down_deg = 90`, czyli pionowo w dół. Góra kadru ma wskazywać przód drona. Profil końcowego lądowania wymaga kamery pod środkiem odniesienia, z X=0 i Y=0. W `offset_frd_m` wpisz `[0, 0, zmierzone_Z]` w metrach, gdzie Z oznacza przesunięcie w dół. Powtórz Z w `PLND_CAM_POS_Z` w profilu lądowania i FC. Dla FOLLOW dopuszczone jest pełne zmierzone przesunięcie XYZ.

Dla FOLLOW profil przykładowy ma `pitch_down_deg = 75`, czyli 15° do przodu od pionu. Przy tym samym sensorze, obiektywie i strumieniu możesz dopasować zebrane ujęcia z `--profile config/follow-camera.example.json` i zapisać `--out config/follow-camera.json`. Kąt i przesunięcie ustaw według aktualnego montażu. Jedna sztywna kamera zachowuje swój kąt w obu trybach. Osobny sensor wymaga własnych ujęć kalibracyjnych.

## 7 Sprawdź oba procesy lądowania na stole

Zdejmij śmigła. W dwóch terminalach aktywuj venv i otwórz procesy.

```bash
# Terminal 1
python bridge.py landing --dry-run --duration 60
# Terminal 2
python pi_camera.py --calibration config/landing-camera.json --publish --frames 300
```

Oczekuj `published = true` w źródle i `DRY_RUN_TARGET` w dzienniku mostka. Przesuń planszę w prawo względem drona. Y powinno wzrosnąć. Przesuń do przodu. X powinno wzrosnąć. Porównaj Z z odległością soczewka–plansza przy kamerze pionowej.

Zasłoń kod. Obserwacja w mostku ma wygasnąć po przekroczeniu 0,25 s. W dry-run nie sprawdza się zmiany rzeczywistego trybu lotu. Weryfikuje się przekazanie i odrzucenie danych. Po restarcie kamery zrestartuj mostek, ponieważ przypina on sesję wejściową.

## 8 Udostępnij telemetrię przez router

Jeden router MAVLink otwiera fizyczny port autopilota. Do istniejącego routera dodaj sekcje z `config/router-outputs.conf`. Powstaną trzy lokalne odnogi.

| Port | Odbiorca | Znaczenie |
| --- | --- | --- |
| 14551 | Mostek FOLLOW | Telemetria, parametry i komendy MAVLink |
| 14552 | Mostek lądowania | Telemetria, parametry i komendy MAVLink |
| 14553 | Źródło obrazu FOLLOW | Synchronizacja czasu, pozycja i postawa |
| 15151 | Wejście FOLLOW | Lokalny JSON celu |
| 14601 | Wejście lądowania | Lokalny JSON względnej pozycji planszy |

Dla osobnego stanowiska z FC na USB przykładowe polecenie routera wygląda tak. Podstaw rzeczywiste urządzenie i prędkość portu.

```bash
mavlink-routerd -e 127.0.0.1:14551 -e 127.0.0.1:14552 -e 127.0.0.1:14553 /dev/ttyACM0:115200
```

Pełne wskazówki dla istniejącego Geparda i Aligatora są w tutorialu danego wariantu. Producent obrazu i mostek JSON muszą działać na tym samym Pi. Dla komunikacji między komputerami użyj właściwie skonfigurowanego MAVLink. Lokalny czas JSON nie jest synchronizowany między komputerami.

## 9 Sprawdź FOLLOW z planszą

Zmierz wysokość płaskiego obszaru w metrach n.p.m. Ustaw ją w terminalu źródła. W drugim terminalu uruchom mostek dry-run z dostarczonym profilem, który na tym etapie ma wyłączoną strefę.

```bash
# Terminal 1
python bridge.py follow --dry-run
# Terminal 2
read -rp 'Wysokosc obszaru AMSL [m]: ' AMSL
python follow_camera.py --calibration config/follow-camera.json --ground-amsl-m "$AMSL" --publish
```

Źródło potrzebuje telemetrii z portu 14553. Początkowo zbiera próbki zegara i filtra, następnie powinno pojawić się `TRACKING`. W dzienniku mostka oczekuj `READY` i `DRY_RUN_TARGET`. Przenieś planszę wzdłuż znanej osi i sprawdź znak prędkości. Obróć ją, potem przesuwaj tyłem. Orientacja przodu ma wynikać z nadruku.

`NO_SYNCHRONIZED_POSE` oznacza brak poprawnej pary próbek pozycji i postawy wokół ekspozycji. Sprawdź dwukierunkową odnogę routera i ID FC. Producent oczekuje 20 Hz i dopuszcza lukę między próbkami do 150 ms. Spóźniona detekcja odpada po 250 ms. Po trwałej utracie telemetrii źródło kończy działanie z komunikatem wymagającym restartu.

## 10 Zapisz ustawienia własnego obszaru i FC

```bash
cp config/follow.toml config/follow-site.toml
cp config/landing.toml config/landing-site.toml
```

W `follow-site.toml` wpisz rzeczywiste `origin_lat_deg`, `origin_lon_deg` i cztery granice N/E w metrach. Ustaw margines, zmierz hamowanie, a następnie włącz `[work_area].enabled`. Wybrana strefa ma obejmować auto, punkt śledzenia i zapas hamowania drona. W aktywnym trybie mostek wymaga włączonej strefy z jawnymi granicami.

Parametry `FOLL_*` w pliku są oczekiwaniami wobec FC. Ustaw je zgodnie w autopilocie. Profil początkowy ma 6 m za przodem celu i 30 m powyżej niego. Prędkość dopuszczona w walidacji danych celu jest odrębną wielkością od ograniczeń prędkości lotu autopilota. Parametry lądowania, w tym pozycja kamery, `PLND_LAG`, `LAND_SPD_MS`, `GUID_TIMEOUT` i `PSC_ANGLE_MAX`, również wymagają zgodności z FC. Szczegóły strojenia zawiera [KALIBRACJA.md](KALIBRACJA.md).

Mostki odczytują i porównują parametry FC. Operator zapisuje uzgodnione wartości na autopilocie i wykonuje wymagany przez niego restart. Dobór wartości dokumentuj wraz z datą, wersją firmware i wynikiem próby.

## 11 Uruchom wybraną aktywną funkcję

Po sprawdzeniu obrazu, osi i konfiguracji uruchom źródło z `--publish`, a odpowiedni mostek z `--live`.

```bash
# FOLLOW, terminal źródła, zmienna AMSL ustawiona jak wyżej
python follow_camera.py --calibration config/follow-camera.json --ground-amsl-m "$AMSL" --config config/follow-site.toml --publish
# FOLLOW, terminal mostka
python bridge.py follow --config config/follow-site.toml --live
```

Operator startuje kopter i wybiera FOLLOW po gotowości źródła. Moduł sprawdza świeżość danych, zgodność parametrów i strefę pracy. Utrata danych lub zapasu hamowania podczas przejętego FOLLOW zatrzaskuje stop. Przy działającym łączu żąda LOITER, a potwierdzony tryb odczytuje z FC.

Dla lądowania uruchom oddzielną sesję.

```bash
# Terminal źródła
python pi_camera.py --calibration config/landing-camera.json --publish
# Terminal mostka
python bridge.py landing --config config/landing-site.toml --live
```

Operator wprowadza uzbrojonego koptera w RTL. Kolejne fazy są następujące.

1. Dopóki kod nigdy nie został przejęty, FC kontynuuje zwykłe RTL, zniżanie i lądowanie. Błąd GPS może przesunąć kontakt poza planszę.
2. Świeży cały kod w środkowych 50% kadru umożliwia przejęcie po wysłaniu pomiaru. Mostek żąda LAND i czeka na potwierdzenie FC.
3. Około 3 m nad planszą rozpoczyna GUIDED, centrowanie i dopasowanie prędkości do ruchomej platformy.
4. Na około 1,5 m wymaga 2 s stabilności. Sprawdza pozycję XY, środek kadru, prędkość względną, wysokość, przechył i prędkość kątową. Następnie schodzi 0,25 m/s.
5. Utrata warunków poziomych przerywa schodzenie i uruchamia ponowne centrowanie. Stara klatka przerywa naliczanie stabilności. Utrata wcześniej przejętego kodu ponad 0,5 s przed końcowym LAND wywołuje żądanie BRAKE.
6. Przy świeżym całym kodzie blisko ziemi dobiera próg końcowego LAND z zakresu 0,65–0,90 m pod kamerą. Po tym przejściu dopuszcza naturalne wyjście kodu z kadru przez ograniczony czas. FC potwierdza kontakt i sam rozbraja kopter.

Zmiana trybu wymaga późniejszego heartbeat FC. Brak potwierdzenia przez 5 s jest błędem. Po utracie obrazu przed końcowym LAND powrót kodu sam nie wznawia lotu. Utrata łącza lub zasilania Pi pozostawia reakcję awaryjną po stronie FC. Dla ruchomej platformy punktem startowym prób jest 1 m/s.

## 12 Odczytaj logi i oceń próbę

FOLLOW zapisuje `logs/follow/*.csv`. Zwróć uwagę na `state`, `reason`, `age_s`, `command`, `rejected_packets` oraz `work_area`. Lądowanie zapisuje `logs/landing/*.jsonl`; istotne są `state`, `reason`, `observation`, `rtl_policy`, `mode_command` i faktyczny `fc_mode`.

| Obserwacja | Co sprawdzić |
| --- | --- |
| Kamera nie otwiera się | Sensor w rpicam, taśma, indeks, proces który już używa CSI |
| Kalibracja odrzucona przy publikacji | `measured`, model, rozdzielczość, crop i rzeczywisty obiektyw |
| `MARKER_TOO_SMALL`, `MARKER_LOST` | Liczba pikseli kodu, ostrość, kontrast i pełny obrys |
| `AMBIGUOUS_ID` | Druga plansza z tym samym ID w obrazie |
| `STALE_FRAME`, `INFERENCE_TOO_LATE` | Wiek ekspozycji, czas detekcji i obciążenie Pi |
| Parametry FC niezgodne | Nazwa i wartość parametru w TOML, firmware oraz odczyt z FC |
| Sesja zablokowana po restarcie źródła | Restart mostka w nowej próbie, świeża sesja producenta |
| BRAKE lub LOITER żądany bez potwierdzenia | Późniejszy heartbeat, stan łącza i log autopilota |

W pierwszej serii porównaj ten sam ruch dla czystej planszy, cienkich rys i przerwanego obrysu. Zapisz medianę oraz 95. percentyl wieku klatki i odsetek poprawnych wykryć. Pozycję kontaktu mierz niezależnie od wizji. Dla lądowania cel odbioru to błąd do 20 cm, względna prędkość pozioma do 0,3 m/s, pionowa poniżej 0,5 m/s i fizyczny kontakt przed upływem 2 s od ostatniego użytego obrazu.

Powtarzaj ustawienie początkowe, zmieniaj jeden parametr i zachowuj zarówno udane, jak i nieudane próby. Warunki, które dały wcześniejsze wyniki symulacyjne, opisuje [TESTY_GAZEBO.md](TESTY_GAZEBO.md). Stan weryfikacji tej paczki opisuje [WERYFIKACJA.md](WERYFIKACJA.md).

## Integracja z projektem

Przejdź do [tutoriala dla tego wariantu](integration/aligator/TUTORIAL.md), aby skonfigurować współpracę z istniejącą aplikacją.
