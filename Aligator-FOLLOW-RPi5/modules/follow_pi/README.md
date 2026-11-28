# FOLLOW i lądowanie na Raspberry Pi 5

Warianty do Geparda i Aligatora rozpakuj w katalogu głównym właściwego projektu. Wejdź do `modules/follow_pi`. Wariant minimum rozpakuj w pustym katalogu i wejdź do `follow`. Wszystkie polecenia poniżej wykonuj z wnętrza modułu. Moduł działa jako osobne procesy na Raspberry Pi OS 64-bit (Python 3.11+) z ArduCopterem. Na stanowisku wystarczy samo Pi z kamerą, a pierwsze testy można wykonać bez kontrolera lotu. Do pobrania zależności instalator potrzebuje internetu.

## Pierwsze uruchomienie

Zestaw docelowy to Raspberry Pi 5, Raspberry Pi Global Shutter Camera z sensorem IMX296, obiektyw C/CS oraz taśma CSI Standard–Mini 15→22 pin. Podłącz kamerę przy wyłączonym zasilaniu. Profil zamawia obraz 1456 × 1088 przy 30 kl./s. Wydajność detekcji zależy od optyki, światła i obciążenia Pi. [Specyfikacja kamery](https://www.raspberrypi.com/products/raspberry-pi-global-shutter-camera/) · [Montaż kamery](https://www.raspberrypi.com/documentation/accessories/camera-software.html)

```bash
bash install.sh
source .venv/bin/activate
rpicam-hello --list-cameras
python -m unittest discover -s tests -v
python bench.py --output logs/bench
python pi_camera.py --calibration config/camera.example.json --frames 100
```

Na liście kamer odszukaj `imx296`. `bench.py` używa detektora z paczki i sześciu sztucznych klatek. Zapisuje wynik każdej próby w `results.json` i wspólny podgląd `frames.png`. Gotowy wynik znajdziesz również w `evidence/bench/`. Ostatnia komenda otwiera fizyczną kamerę i wypisuje obserwacje JSON. Wykonaj ją z dużą planszą pod obiektywem. Przy poprawnej detekcji pojawią się `OBSERVED`, wiek klatki i pozycja w metrach. `published: false` w tym poleceniu jest oczekiwane.

## Plansza i pomiar optyki

Wydrukuj `assets/aruco-landing-80cm.svg` w skali 100%. Plansza ma bok 80 cm, a czarny obrys kodu 64 cm. Detektor wylicza odległość z wymiaru czarnego obrysu. Używaj jednego `DICT_5X5_1000` o ID 0. Na aucie jego górna krawędź musi wskazywać maskę również podczas cofania.

Do kalibracji użyj osobnego wzorca `assets/chessboard-a4.svg`. Wydrukuj go na płaskim A4 poziomo w skali 100% i zmierz bok kratki. Nominalnie ma 22 mm. Ustaw ostrość i zablokuj obiektyw. Zbierz około 20 zdjęć pod różnymi kątami, zasłaniając kolejno środek i narożniki kadru. Narzędzie zapisze obraz po Enter; wpisz `q`, aby zakończyć. W poniższym poleceniu zastąp 22 zmierzoną wartością.

```bash
python calibrate.py capture obrazy --profile config/camera.example.json
python calibrate.py fit obrazy --profile config/camera.example.json --square-mm 22 --out config/landing-camera.json
```

Skrypt wymaga co najmniej 14 użytecznych ujęć, rozrzutu pozycji i nachylenia. Co czwarte ujęcie odkłada do oceny. Akceptuje RMS treningu do 1 px i najgorszy RMS odłożonego ujęcia do 1,5 px. Zapisuje parametry obiektywu i faktyczny wycinek sensora. Zmiana ostrości, obiektywu, kadrowania lub egzemplarza kamery wymaga ponownej kalibracji. [Metoda kalibracji OpenCV](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html)

Przy lądowaniu oś optyczna jest pionowo w dół (`pitch_down_deg = 90`). Góra obrazu wskazuje przód drona, prawa strona obrazu jego prawą stronę. Profil FOLLOW zakłada 15° do przodu od pionu (`75` od poziomu). Przy tej samej kamerze, obiektywie i niezmienionym strumieniu można dopasować te same ujęcia z szablonem `config/follow-camera.example.json` i zapisać `config/follow-camera.json`. Dla drugiej kamery zbierz nową serię i wybierz właściwy `--camera-num`. Przy jednym sztywnym mocowaniu oba tryby widzą ten sam rzeczywisty kąt. Ustaw profil zgodnie z montażem. Moduł nie obraca kamery.

W obu profilach zmierz `offset_frd_m` od środka odniesienia pojazdu do soczewki w osiach przód, prawo, dół. Profil końcowego lądowania wymaga mocowania pod środkiem drona, z X=0 i Y=0. Zmierz Z i wpisz zgodną wartość w kalibracji, `PLND_CAM_POS_Z` w `config/landing.toml` oraz w FC. Dla FOLLOW wpisz pełne zmierzone XYZ. Szachownica mierzy optykę. Orientację na dronie i przesunięcie ustalasz osobno.

## Kamera i mostek na stole

Zdejmij śmigła. W pierwszym terminalu uruchom odbiornik lokalny. W drugim, z aktywnym tym samym venv, otwórz kamerę ze zmierzoną kalibracją. Oba procesy muszą pracować na tym samym Pi, bo zachowują czas ekspozycji z jego zegara. Zatrzymuj je przez Ctrl+C.

```bash
# Terminal 1
python bridge.py landing --dry-run --duration 60
# Terminal 2
python pi_camera.py --calibration config/landing-camera.json --publish --frames 300
```

Przesuń planszę w prawo, potem do przodu względem drona. W `position_body_m` powinny odpowiednio wzrosnąć Y i X. Przy pionowej kamerze porównaj Z z odległością soczewki od planszy. Zakryj kod i zobacz, kiedy z logu zniknie obserwacja. Po restarcie producenta zrestartuj mostek, który przypina identyfikator sesji. W trybie `--dry-run` mostek zapisuje `DRY_RUN_TARGET` bez połączenia z FC.

## Połączenie z ArduCopter

Jeden router MAVLink obsługuje fizyczny port FC i udostępnia lokalne odnogi aplikacjom. Do istniejącego mavlink-router dodaj sekcje z `config/router-outputs.conf` (np. jako dodatkowy plik w `/etc/mavlink-router/config.d/`) i uruchom ponownie router na stanowisku. W świeżej instalacji skonfiguruj również wejście FC. Przykład uruchomienia ręcznego przy wolnym urządzeniu USB i 115200 baud znajduje się poniżej. Podstaw rzeczywiste urządzenie i prędkość. Wybierz jeden sposób dodania odnóg. [Instalacja i konfiguracja mavlink-router](https://github.com/mavlink-router/mavlink-router#running)

```bash
mavlink-routerd -e 127.0.0.1:14551 -e 127.0.0.1:14552 -e 127.0.0.1:14553 /dev/ttyACM0:115200
```

| Port na Pi | Co tam trafia |
| --- | --- |
| 14551 / 14552 | Dwukierunkowy MAVLink odpowiednio dla mostka FOLLOW / lądowania |
| 14553 | MAVLink dla źródła FOLLOW. Synchronizacja zegara FC oraz próbki postawy i pozycji po obu stronach ekspozycji |
| 15151 / 14601 | Lokalny JSON z celem FOLLOW / obserwacją planszy do lądowania |

Mostki sprawdzają konfigurację FC przez odczyt. `python bridge.py follow --check` i `python bridge.py landing --check` sprawdzają tylko konfigurację plikową. Wartości odczytane z FC muszą zgadzać się z wybranym profilem. Przy lądowaniu obejmuje to parametry `PLND_*`, `LAND_SPD_MS`, `GUID_TIMEOUT` i `PSC_ANGLE_MAX`. Ten ostatni wpływa również na inne tryby pozycyjne. `PLND_LAG` wymaga pomiaru na złożonym urządzeniu.

## Śledzenie samochodu

Profil zakłada 30 m powyżej celu i 6 m za przodem auta. Wpisz początek strefy w WGS84 i cztery granice w metrach N/E w `config/follow.toml`, zmierz możliwości hamowania, a potem ustaw `enabled = true` w `[work_area]` dla aktywnego lotu. Strażnik sprawdza pozycję pojazdu, punkt śledzenia oraz zapas na zatrzymanie drona. Cel nie może wyprzedzać obrazu ani dziedziczyć świeżego czasu po utracie kodu.

```bash
# Podaj zmierzoną wysokość płaskiego obszaru w metrach n.p.m.
read -rp 'Wysokosc terenu AMSL [m]: ' AMSL
python follow_camera.py --calibration config/follow-camera.json --ground-amsl-m "$AMSL" --frames 300
```

Przy działającym routerze sprawdź, czy po początkowych próbkach filtr zwraca `TRACKING`, pozycję i prędkość. Aby wysłać te obserwacje do lokalnego mostka, dodaj `--publish`. Mostek otwórz w drugim terminalu poleceniem `python bridge.py follow --dry-run`. Do próby dry-run z obserwacjami użyj dostarczonej kopii profilu z wyłączoną strefą. W dry-run brakuje danych o pozycji własnej FC koniecznych do oceny włączonej strefy. Na rzeczywistą sesję zachowaj osobną konfigurację terenu i przekaż ją obu procesom za pomocą `--config`.

Aktywny mostek uruchamia się jawnie jako `python bridge.py follow --config config/follow-site.toml --live` po zapisaniu ustawień terenu do wskazanego pliku. Operator odpowiada za start i wybór trybu FOLLOW. Po przejęciu aktywnego FOLLOW utrata celu, naruszenie strefy lub nieważne parametry zatrzaskują zatrzymanie. Przy sprawnym łączu mostek żąda LOITER. Po utracie łącza decyzję wykonuje FC. Sterowanie ręczne oddaje kontrolę operatorowi; wznowienie wymaga nowej sesji.

Źródłem w tej paczce jest plansza na aucie. Zewnętrzny producent może dostarczyć wybrany cel do portu 15151. Kontrakt przyjmuje identyfikator toru, czas pomiaru, pozycję WGS84/AMSL i prędkość NED. Dla odstępu zależnego od kierunku potrzebny jest też azymut auta. YOLO wymaga trackera i estymacji ruchu, zanim jego detekcje staną się takim wejściem. Warianty do projektów zawierają dodatkowe instrukcje w odpowiednim katalogu `integration`.

## Lądowanie i utrata obrazu

Uruchom `pi_camera.py` w konfiguracji lądowania z `--publish`. Aktywację mostka wybiera się przez `python bridge.py landing --live`. Operator wprowadza uzbrojony dron w RTL. Pozycja GPS prowadzi powrót w okolice lądowiska. Obraz dostarcza względną pozycję planszy, więc końcowe centrowanie może korygować błąd GPS, o ile kod wejdzie w kadr.

| Co widzi dron | Co robi |
| --- | --- |
| Kod nigdy się nie pojawił | Kontynuuje zwykłe RTL wraz ze zniżaniem i lądowaniem FC. Przy przesuniętym GPS punkt kontaktu może wypaść poza planszą. |
| Cały kod w środkowych 50% kadru | Po akceptacji i wysłaniu świeżego pomiaru żąda LAND. Około 3 m nad celem rozpoczyna wyrównywanie w GUIDED. |
| Kod jest blisko środka na ok. 1,5 m | Dopasowuje prędkość do platformy. Wymaga 2 s stabilności, błędu XY do 8 cm, błędu środka do 4% wymiaru obrazu w każdej osi i względnej prędkości poziomej do 0,10 m/s. Dopiero wtedy schodzi z prędkością 0,25 m/s. |
| Podczas wyrównywania kod ucieka lub pomiar się starzeje | Koryguje pozycję, a brak świeżej klatki przez 0,25 s przerywa zaliczanie stabilności. Utrata ponad 0,5 s przed końcowym LAND powoduje żądanie BRAKE, jeśli FC jest osiągalny. Powrót obrazu sam nie wznawia zejścia. |
| Cały kod jest widoczny przed przyziemieniem | Przy świeżym pomiarze i stabilności mostek dobiera próg końcowego LAND w zakresie 0,65–0,90 m pod kamerą z uwzględnieniem obrysu i marginesu 8%. Potem kod może wypaść z kadru. Kontroler ma ograniczony czas na potwierdzenie ziemi i sam rozbraja pojazd. |

Mostek rozróżnia żądanie zmiany trybu i jego potwierdzenie w heartbeat FC. Brak potwierdzenia przez 5 s prowadzi do błędu. W fazie końcowej utrata obrazu ma budżet 5 s zegara FC, a fazę po potwierdzeniu LAND ogranicza też zegar hosta. Awaria zasilania Pi lub utrata łącza zostawia wykonanie procedur awaryjnych po stronie FC.

## Co sprawdzić na własnym zestawie

1. **Wydajność i opóźnienie.** Zapisz 300 klatek przez `pi_camera.py --frames 300` z właściwą kalibracją. Porównaj odsetek `OBSERVED` i 95. percentyl `age_ms` w słońcu, cieniu oraz przy przesuwaniu planszy. Klatka starsza niż 250 ms odpada. Sprawdź również ostrość i faktyczny zasięg obiektywu.
2. **Odległość i uszkodzenie.** Zapisz wynik dla czystej planszy, z rysą, z przerwanym obrysem i dwóch ID 0 w kadrze. Oddziel brak odczytu od błędnego wskazania. Przy oczekiwanym dystansie 30 m i przykładowym `fx = 910 px` kod widziany na wprost ma około 19 px na bok (`910 × 0,64 / 30`). Zmierz wynik dla własnego obiektywu i kąta FOLLOW.
3. **Lądowanie z błędem GPS.** W symulatorze porównaj planszę nieruchomą z platformą jadącą 1 m/s. Dodaj przesunięcie GPS o 7 m, próbę bez kodu i próbę z jego utratą już po wykryciu. Zmierz punkt kontaktu względem środka planszy niezależnie od detektora. Celem jest błąd do 20 cm i kontakt przed upływem 2 s od ostatniego wykorzystanego obrazu. To kryteria odbioru, nie wynik dla fizycznego Pi.
4. **Awarie.** Na stanowisku odłącz kamerę, zatrzymaj producenta i przerwij telemetrię. Sprawdź, kiedy znikają świeże pomiary, jaki tryb rzeczywiście potwierdził FC i czy ponowne pojawienie się kodu pozostawia zatrzaśnięte zatrzymanie. Zachowaj logi `logs/follow/*.csv`, `logs/landing/*.jsonl` i log autopilota.

Jeżeli `rpicam-hello` nie widzi IMX296, sprawdź taśmę i indeks czujnika. Jeżeli podgląd działa, ale publikacja zgłasza błąd kalibracji, porównaj model, rozdzielczość i `ScalerCrop` z pomiaru. Przy `NO_SYNCHRONIZED_POSE` sprawdź dwukierunkowy port 14553, źródłowe ID FC, odpowiedź TIMESYNC i odstęp próbek pozycji oraz postawy. Przy problemach z `--live` porównaj konfigurację strefy i oczekiwane parametry z logiem mostka. Zakres sprawdzeń paczki opisuje `WERYFIKACJA.md`.
