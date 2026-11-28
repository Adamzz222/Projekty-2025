# FOLLOW i lądowanie obok Aligatorpy

Paczka rozszerza Aligatorpy o osobne procesy śledzenia auta i lądowania nad planszą ArUco. Rozpakuj ją w katalogu projektu zawierającym `Application/`. Powstanie `modules/follow_pi/`. Moduł korzysta z Raspberry Pi 5, kamery Global Shutter IMX296 i połączenia MAVLink z ArduCopter. Geometrię i ustawienia kamery mierzy się na konkretnym zestawie.

## Dopasowanie do otrzymanego projektu

Instrukcję sprawdzono na `Aligatorpy-main.zip`. W tym projekcie `MatekService(device=..., baud=...)` przyjmuje dowolny endpoint pymavlink. `CameraService` otwiera pierwszą kamerę przez `Picamera2()`. `MissionService.process_target()` zbiera kandydatów miejsc w `TRG_CANDIDATES` i liczy obserwacje. Tor ruchomego obiektu z czasem ekspozycji, prędkością i trwałym ID wymaga osobnego źródła. Dostarczone `follow_camera.py` realizuje to dla planszy ID 0.

Ta integracja jest przygotowana dla kopterów z firmware ArduCopter. Mostki sprawdzają typ pojazdu w heartbeat oraz oczekiwane parametry FC przed wysyłaniem sterowania. Wybierz skrypt misji Aligatora przeznaczony dla konkretnego koptera.

## Uruchomienie plików i detektora

Z katalogu głównego Aligatorpy wykonaj poniższe polecenia. Instalacja tworzy środowisko Python w module. Skrypt kontroli czyta wyłącznie układ plików i TOML. Pomija import konfiguracji Aligatora, ponieważ jej inicjalizacja uruchamia obliczenia i może zapisywać ustawienia.

```bash
cd modules/follow_pi
bash install.sh
source .venv/bin/activate
python integration/aligator/check_host.py --project ../..
python bridge.py follow --check
python bridge.py landing --check
python bench.py --output logs/bench
```

`check_host.py` wypisuje endpoint i rozdzielczość skonfigurowane w Aligatorze oraz planowane porty modułu. Sprawdzenie sprzętu następuje w osobnej próbie. Instalację, kalibrację i pierwszą próbę z fizyczną kamerą opisuje główna instrukcja `README.md` w `modules/follow_pi/`.

## Podział połączenia MAVLink

W otrzymanym `Application/configuration/config.toml` urządzenie to `/dev/ttyAMA2` przy 115200 baud. Dodatkowo `CameraService(drone=None)` otwiera na stałe `/dev/ttyAMA3`. Współpracujące procesy potrzebują odrębnych odnóg routera. Zachowaj istniejące wejście FC i dodaj sekcje z obu plików do konfiguracji mavlink-router.

- `config/router-outputs.conf` udostępnia porty 14551, 14552 i 14553 dla FOLLOW, lądowania i postawy w chwili ekspozycji.
- `integration/aligator/router-aligator.conf` udostępnia port 14554 dla aplikacji Aligatora.

Przykład ręcznego uruchomienia routera poniżej dotyczy urządzenia i prędkości zapisanych w otrzymanym projekcie. Użyj wartości z własnego stanowiska. Jeden router obsługuje wskazany port fizyczny.

```bash
mavlink-routerd -e 127.0.0.1:14551 -e 127.0.0.1:14552 -e 127.0.0.1:14553 -e 127.0.0.1:14554 /dev/ttyAMA2:115200
```

Skrypt startowy Aligatora może przekazać gotową odnogę przez istniejący argument konstruktora.

```python
from Application.Services.MatekService import MatekService

drone = MatekService(device="udpin:127.0.0.1:14554", baud=115200)
```

Jeżeli skrypt tworzy usługę z `cfg.mav.device`, wpisz ten endpoint w `[mavlink].device` w konfiguracji Aligatora. Przy użyciu `CameraService` przekaż istniejącą instancję `drone`, aby korzystała z wybranego endpointu. Te kroki wykonuje osoba integrująca aplikację w swoim skrypcie startowym.

`MatekService` w otrzymanych źródłach używa domyślnego MAVLink source system ID 255. Jednocześnie podłączona stacja naziemna powinna mieć odrębny system ID, przykładowo 250. Mostki modułu używają 42 i 43, a odbiornik postawy 44. Odpowiedzi i komendy muszą trafiać do właściwego klienta routera.

## Udostępnienie kamery

Otrzymany Aligator konfiguruje obraz 2304 × 1296 i sterowanie autofokusem, a dokumentacja kamery odnosi się do IMX708. Profil tego modułu dotyczy IMX296 przy 1456 × 1088. Wykonaj jego kalibrację według głównej instrukcji.

Każda kamera CSI ma jednego właściciela. Przy jednej kamerze zakończ proces mapowania lub usługę `CameraService` i zwolnij urządzenie przed uruchomieniem `pi_camera.py` albo `follow_camera.py`. Samo `stop_event.set()` kończące pętlę zdjęć pozostawia w tej wersji otwartą instancję Picamera2. Usługa powinna również wykonać `picam.stop()` i `picam.close()` po zakończeniu odczytów. Przy dwóch kamerach pozostaw kamerę mapującą przy Aligatorze, a właściwą kamerę IMX296 wybierz w module przez `--camera-num`; indeks sprawdź przez `rpicam-hello --list-cameras`.

Pierwszy test lądowania wykonaj z procesami uruchomionymi na tym samym Pi. W dwóch terminalach, z aktywnym środowiskiem modułu, wykonaj kolejno polecenia poniżej. Plik `config/landing-camera.json` powstaje podczas kalibracji.

```bash
# Terminal 1
python bridge.py landing --dry-run --duration 60
# Terminal 2
python pi_camera.py --calibration config/landing-camera.json --publish --frames 300
```

Sprawdź w logu przyjęcie pomiaru, jego wiek oraz zanik po zasłonięciu planszy. Dla FOLLOW uruchom własny producent `follow_camera.py` ze zmierzoną kalibracją, wysokością terenu i oddzielnym portem postawy 14553. Polecenia zawiera główna instrukcja. Po pozytywnych próbach wejściem do aktywnego sterowania jest jawne `bridge.py ... --live` z właściwym profilem FC i strefą pracy.

Podczas aktywnego śledzenia lub lądowania koordynator Aligatora musi pozostawić zmianę trybu temu kontrolerowi lub operatorowi. Dotychczasowe skrypty wykonujące `set_mode()`, start misji czy rozbrojenie również potrafią wpływać na lot. Mostek rejestruje ręczne przejęcie lub zmianę trybu i przerywa własną procedurę. Kolejna próba wymaga świadomego rozpoczęcia nowej sesji.

## Zakres sprawdzenia

Skrypt `check_host.py` został sprawdzony na układzie plików z dostarczonego ZIP i na przypadkach brakującej konfiguracji. Testy kontrolerów, sztucznych klatek oraz lokalnych komunikatów MAVLink opisuje `WERYFIKACJA.md` w katalogu modułu. Wydajność na fizycznym Pi, rzeczywisty obiektyw, połączenie z zainstalowanym firmware i współpracę z konkretnym skryptem misji trzeba sprawdzić na docelowym stanowisku.
