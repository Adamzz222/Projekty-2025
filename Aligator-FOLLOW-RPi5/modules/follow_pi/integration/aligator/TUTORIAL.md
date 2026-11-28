# Podłączenie FOLLOW i lądowania do Aligatora

Ten tutorial prowadzi osobę mającą Aligatorpy do uruchomienia modułu na Raspberry Pi 5 z kamerą Global Shutter IMX296 i kopterem z ArduCopter. Moduł pracuje obok programu misji. Odbiera obrazy, wylicza położenie planszy, a po jawnym uruchomieniu mostka w trybie `--live` przekazuje pomiary i żądania sterowania do FC. Operator uruchamia lot i wybiera FOLLOW albo RTL.

FOLLOW śledzi jedną planszę na aucie i utrzymuje zadany odstęp. Lądowanie szuka dużego ArUco podczas powrotu RTL, centruje planszę przy niskiej wysokości i schodzi po ustabilizowaniu drona. Gdy plansza nigdy się nie pojawi, kopter kończy zwykłe RTL. Utrata wcześniej przyjętego obrazu przed końcową fazą LAND powoduje żądanie BRAKE przy sprawnym połączeniu. Szczegółowe progi kontrolera i kalibrację optyki opisuje wspólny tutorial paczki.

## 1 Sprawdź katalog i zakres integracji

Rozpakuj paczkę dla Aligatora do katalogu zawierającego jego `Application/`. Po rozpakowaniu sprawdź poniższy układ.

```text
Aligatorpy-main/
  Application/
    Services/MatekService.py
    Services/CameraService.py
    Services/MissionService.py
    configuration/config.toml
  modules/
    follow_pi/
      bridge.py
      pi_camera.py
      follow_camera.py
      integration/aligator/check_host.py
```

Punktem odniesienia jest otrzymany `Aligatorpy-main.zip`. W jego kodzie `MatekService` ma konstruktor z argumentami `device` i `baud`, dzięki czemu może korzystać z osobnego endpointu routera. `CameraService` tworzy `Picamera2()` i zajmuje pierwszą kamerę. `MissionService.TRG_CANDIDATES` przechowuje lokalizacje kandydatów oraz liczbę obserwacji. Gotowe wejście do śledzenia ruchomego auta w tym wydaniu dostarcza `follow_camera.py` na podstawie ArUco.

Uruchom program misji Aligatora właściwy dla danego koptera. Aktywne mostki sprawdzają w heartbeat zgodność kontrolera z ArduCopter i dalej weryfikują parametry FC.

## 2 Zainstaluj moduł i sprawdź pliki

Na Pi wejdź do katalogu głównego Aligatora i wykonaj poniższe komendy. Każdy dalszy przykład w tym tutorialu zakłada katalog roboczy `modules/follow_pi` i aktywne środowisko `.venv`.

```bash
cd modules/follow_pi
bash install.sh
source .venv/bin/activate
python integration/aligator/check_host.py --project ../..
python bridge.py follow --check
python bridge.py landing --check
python bench.py --output logs/bench
```

Kontrola Aligatora powinna wypisać JSON z odnalezionym katalogiem, urządzeniem MAVLink, prędkością portu i rozdzielczością aparatu w konfiguracji. Pole `hardware_checked` pozostaje `false`, bo skrypt czyta pliki. Kod wyjścia 0 oznacza odczytaną konfigurację i obecne pliki usług. Komunikat `Missing Aligator files` wskazuje, który element ścieżki trzeba poprawić. Sprawdzenie `bridge.py --check` wypisuje zinterpretowany profil sterownika.

`check_host.py` czyta `Application/configuration/config.toml` przez `tomllib`. Bezpośredni import `config_loader.py` Aligatora uruchamia jego inicjalizację, w tym obliczenia i zapis ustawień. Dlatego diagnostyka dołączona do paczki pozostaje odczytem plików.

`bench.py` tworzy sztuczne obrazy planszy z dołączonego SVG, uruchamia właściwy detektor i zapisuje `logs/bench/results.json` oraz `logs/bench/frames.png`. Sprawdź w raporcie odczyt planszy pośrodku i z prawej strony, cienką rysę, dwa ID 0 w obrazie, ucięcie kodu oraz starą klatkę. Ten krok pozwala sprawdzić instalację bibliotek przed użyciem kamery.

## 3 Ustal urządzenia i wartości do dopasowania

Własne wartości wpisuj w pliki konfiguracyjne modułu i w skrypt startowy Aligatora. Poniższe domyślne wartości opisują sprawdzone źródła oraz dostarczony profil. Dopasuj pola oznaczone w tabeli do zestawu na stanowisku.

| Miejsce | Wartość wymagająca dopasowania | Jak ją ustalić |
| --- | --- | --- |
| Wejście routera MAVLink | Urządzenie FC i baud | Sprawdź połączenie fizyczne. Otrzymany Aligator ma `/dev/ttyAMA2` i `115200`. |
| `Application/configuration/config.toml`, sekcja `[mavlink]` | `device` dla instancji aplikacji | Przy routerze wpisz `udpin:127.0.0.1:14554` lub przekaż ten adres konstruktorowi. |
| Profil `config/follow.toml` lub `config/landing.toml` | `fc_system`, `fc_component` | Odczytaj ID faktycznego FC. W szablonach oba wynoszą 1. |
| Producent obrazu | `--camera-num` | Sprawdź indeks IMX296 przez `rpicam-hello --list-cameras`. |
| Zmierzony profil kamery | `fx`, `fy`, `cx`, `cy`, `distortion_coefficients`, `scaler_crop` | Wygeneruj narzędziem `calibrate.py` dla konkretnego obiektywu i strumienia. |
| Zmierzony profil kamery | `pitch_down_deg`, `offset_frd_m` | Zmierz orientację i położenie soczewki względem drona. Dla lądowania ustaw pion w dół, czyli 90°. |
| `config/landing.toml` i FC | `PLND_CAM_POS_X`, `PLND_CAM_POS_Y`, `PLND_CAM_POS_Z`, `PLND_LAG` | Wpisz zmierzony montaż w metrach oraz opóźnienie toru obrazu w sekundach. |
| Profil FOLLOW, `[work_area]` | Początek WGS84, granice N/E, zapas i parametry hamowania | Wyznacz rzeczywisty obszar lotu i sprawdź zatrzymanie koptera. |
| `follow_camera.py` | `--ground-amsl-m` | Zmierz wysokość płaskiego obszaru roboczego w metrach nad poziomem morza. |

Przy jednej kamerze ustaw jej rzeczywisty kąt w profilu wybranego zadania. Zmiana liczby w JSON nie obraca urządzenia. Lądowanie wymaga pionowego montażu. Profil FOLLOW dostarczony z modułem przyjmuje 15° do przodu od pionu, czyli `pitch_down_deg = 75`. Przy dwóch kamerach kalibruj każdą oddzielnie.

## 4 Rozdziel łącze FC przez router

Jeden proces routera otwiera port fizyczny FC i przekazuje komunikaty do klientów lokalnych. Oddzielne odnogi pozwalają Aligatorowi, mostkowi i źródłu wizji odbierać własne kopie telemetrii. Do istniejącej konfiguracji mavlink-router dodaj sekcje z `config/router-outputs.conf` oraz `integration/aligator/router-aligator.conf`. Podczas próby na stanowisku możesz uruchomić router ręcznie.

```bash
# Dopasuj końcowe urządzenie i baud do połączenia FC.
mavlink-routerd -e 127.0.0.1:14551 -e 127.0.0.1:14552 -e 127.0.0.1:14553 -e 127.0.0.1:14554 /dev/ttyAMA2:115200
```

| Port | Proces | Rola |
| --- | --- | --- |
| 14554 | `MatekService` w Aligatorze | Odrębne połączenie aplikacji z routerem |
| 14551 | `bridge.py follow` | Weryfikacja FC i publikacja celu FOLLOW |
| 14552 | `bridge.py landing` | Pomiary względne oraz nadzór procedury lądowania |
| 14553 | `follow_camera.py` | Postawa i pozycja drona oraz synchronizacja czasu FC z Pi |
| 15151 | Odbiornik lokalny FOLLOW | JSON wybranego celu z producenta obrazu |
| 14601 | Odbiornik lokalny lądowania | JSON pozycji planszy w układzie drona |

Jeżeli Aligator tworzy usługę z `cfg.mav.device`, ustaw endpoint w jego konfiguracji. Ten fragment pokazuje miejsce zmiany w istniejącym skrypcie startowym.

```python
from Application.Services.MatekService import MatekService

# DO DOPASOWANIA przy zmianie portu wyjściowego routera.
drone = MatekService(device="udpin:127.0.0.1:14554", baud=115200)
```

Kod `CameraService(drone=None)` w otrzymanym Aligatorze otwiera `/dev/ttyAMA3` na stałe. Jeśli wykorzystujesz tę usługę, przekaż jej istniejącą instancję `drone`. W ten sposób wybór endpointu pozostaje w skrypcie startowym.

`MatekService` używa domyślnego system ID klienta pymavlink 255. Dla równoczesnej stacji naziemnej wybierz odrębne ID, na przykład 250. Moduł używa 42 dla FOLLOW, 43 dla lądowania i 44 dla synchronizacji. Sprawdź również ID samego FC zapisane w obu profilach.

## 5 Zwolnij kamerę i przygotuj kalibrację

Aligator i producent obrazu muszą mieć uzgodnionego właściciela kamery CSI. Na stanowisku z jedną kamerą zakończ proces posiadający `CameraService` przed uruchomieniem producenta modułu. Samo ustawienie `stop_event` w oryginalnym kodzie kończy pętlę zdjęć, ale pozostawia otwartą instancję Picamera2. Przy przygotowywaniu własnego przełączania zadań poczekaj na zakończenie odczytów, a następnie zamknij kamerę przez `picam.stop()` i `picam.close()`. Oryginalna pętla oczekuje blokująco na `CAMERA_FEEDBACK`, co trzeba uwzględnić w procedurze zatrzymania wątku.

Przy dwóch kamerach przypisz urządzenie mapujące Aligatorowi, a indeks IMX296 przekaż producentowi modułu przez `--camera-num`. Rozdzielczość 2304 × 1296 i profil autofokusu ze źródeł Aligatora opisują jego dotychczasową kamerę. Wykonaj kalibrację IMX296 w rozdzielczości 1456 × 1088 zgodnie ze wspólnym tutorialem. Wynik lądowania zapisz jako `config/landing-camera.json`, a wynik dla FOLLOW jako `config/follow-camera.json`.

```bash
rpicam-hello --list-cameras
python pi_camera.py --calibration config/landing-camera.json --camera-num 0 --frames 100
```

Indeks 0 w przykładzie zastąp indeksem IMX296. Zobacz w konsoli `OBSERVED` oraz wiek klatki. Przesuwanie planszy w prawo względem drona powinno zwiększać Y w `position_body_m`, a przesuwanie do przodu powinno zwiększać X. Przy pionowej kamerze sprawdź Z względem zmierzonej odległości soczewki od planszy.

## 6 Sprawdź kompletny tor lądowania na stole

Próbę wykonaj ze zdjętymi śmigłami. Otwórz dwa terminale w katalogu modułu i aktywuj jego `.venv` w obu. Pierwszy uruchamia mostek z dziennikiem. Drugi odczytuje kamerę i przesyła zaakceptowane pomiary po lokalnym UDP.

```bash
# Terminal 1
python bridge.py landing --dry-run --duration 60
```

```bash
# Terminal 2
python pi_camera.py --calibration config/landing-camera.json --camera-num 0 --publish --frames 300
```

W logu `logs/landing/` odszukaj `DRY_RUN_TARGET`, numer obserwacji i jej czas. Zasłoń kod, odczekaj i sprawdź wygaśnięcie pomiaru. Odsłoń go i sprawdź ponowne przyjęcie nowej klatki. Ta próba ćwiczy detekcję, transport oraz walidację. Aktywne stany RTL, GUIDED i LAND zależą od telemetrii i są sprawdzane w symulatorze lub podczas właściwej próby z FC.

Po restarcie producenta zrestartuj również mostek. Odbiornik przypina sesję pierwszego przyjętego producenta, aby wymiana procesu nie przestawiła źródła sterowania w trakcie procedury.

## 7 Sprawdź FOLLOW i własną strefę

Router musi dostarczać dwukierunkowy MAVLink do portu 14553. Producent dopasowuje czas zdjęcia do próbek pozycji i postawy FC. Przy starcie przez krótki czas może zgłaszać brak zsynchronizowanej pozy. Po przyjęciu odpowiednich próbek i inicjalizacji filtra ruchu powinien przejść do `TRACKING`.

```bash
# Terminal 1, profil stanowiskowy dostarczony z paczką.
python bridge.py follow --config config/follow.toml --dry-run --duration 60
```

```bash
# Terminal 2, wpisz zmierzoną wysokość obszaru n.p.m.
read -rp 'Wysokosc terenu AMSL [m]: ' AMSL
python follow_camera.py --config config/follow.toml --calibration config/follow-camera.json --ground-amsl-m "$AMSL" --camera-num 0 --publish --frames 300
```

Ustaw górną krawędź kodu w stronę przodu auta. Sprawdź kierunek auta podczas jazdy do przodu i cofania. Nagłówek kierunku pochodzi z orientacji planszy, a prędkość z kolejnych zaakceptowanych pomiarów. Pozwala to zachować odstęp względem przodu pojazdu również podczas cofania.

Do aktywnej próby skopiuj `config/follow.toml` do `config/follow-site.toml`. Wypełnij rzeczywisty początek WGS84 i granice N/E, ustaw parametry zapasu na hamowanie i włącz `[work_area].enabled`. Przekaż `--config config/follow-site.toml` zarówno producentowi, jak i mostkowi. Profil stanowiskowy z wyłączoną strefą służy do dry-run, ponieważ w tym trybie mostek nie pobiera własnej pozycji FC potrzebnej strażnikowi strefy.

Aktywny mostek uruchamia się poleceniem `python bridge.py follow --config config/follow-site.toml --live`. Dla lądowania odpowiednikiem jest `python bridge.py landing --config config/landing.toml --live`. Operator wykonuje start i wybór FOLLOW lub RTL. Mostki porównują parametry FC z profilem, a błędy zgodności zapisują w logach.

## 8 Uzgodnij sterowanie z programem misji

Koordynator Aligatora może uruchomić i zakończyć proces modułu w wybranej fazie misji. Przed aktywnym FOLLOW lub lądowaniem zakończ fazę skryptu, która cyklicznie zmienia tryb FC albo steruje misją. W aktywnej fazie wyznacz jednego właściciela komend trybu i pozostaw operatorowi możliwość przejęcia. Wywołania `set_mode()`, `start_mission()` i `disarm()` z Aligatora mają wpływ na ten sam FC.

Mostek rozpoznaje zmianę trybu przez operatora i oddaje sterowanie. Utrata celu po przejęciu FOLLOW zatrzaskuje zatrzymanie. Utrata wcześniej przyjętej planszy podczas podejścia do lądowania również ma zatrzaśniętą reakcję. Nowa sesja wymaga świadomego ponownego uruchomienia procedury. Przy całkowitej utracie połączenia lub zasilania Pi procedurę awaryjną realizuje kontroler lotu.

## 9 Rozróżnij wynik instalacji od wyniku lotu

W tej integracji sprawdzono układ źródeł Aligatora, odczyt konfiguracji i zgodność zaproponowanych endpointów z istniejącym konstruktorem `MatekService`. Zestaw testów wspólnego modułu obejmuje kontrolery, obrazy, lokalny UDP i synchronizację z rozbrojonym ArduCopter SITL. Aktualny zakres i pliki wyników opisuje `WERYFIKACJA.md` w module.

Wcześniejsze pełne loty wykonywano w Gazebo i ArduCopter SITL na symulowanym modelu drona, z kamerą pionowo w dół, planszą 80 × 80 cm, pokładem 3 × 3 m i błędem GPS +7 m. Sprawdzano lądowisko nieruchome, ruchome z prędkością 1 m/s, zabrudzenia kodu, utratę obrazu oraz całkowity brak kodu. Przy braku kodu końcowe zwykłe RTL było oczekiwanym wynikiem. Przy uprzednio wykrytym i utraconym kodzie oczekiwano zatrzymania podejścia.

Te loty opisują wcześniejszą geometrię i kamerę symulatora. Próba rozbrojonego SITL portu Pi potwierdza komunikację i synchronizację. Ocenę rzeczywistego IMX296, opóźnienia na ARM64 i osiągalnej dokładności zakończ pomiarami na docelowym zestawie. W każdej próbie zapisz konfigurację, log producenta, log mostka i log FC, aby można było powiązać utratę pomiaru z rzeczywiście potwierdzonym trybem.
