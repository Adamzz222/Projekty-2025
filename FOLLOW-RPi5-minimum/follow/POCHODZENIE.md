# Pochodzenie kodu i planszy

Pakiet zawiera własną kopię kontrolerów z modułu `Gepard-main/modules/follow`. Pliki w `gepard_follow/` odpowiadają za walidację celu, strefę pracy, transmisję MAVLink i reakcję FOLLOW na utratę danych. W `gepard_landing/` pliki `bridge.py`, `rtl_policy.py` i `terminal.py` zachowują logikę przejęcia z RTL, centrowania i przyziemienia. `vision.py` wykorzystuje geometrię planszy i bramki pomiarowe z pierwotnej wersji. Adaptacja Pi dodaje obsługę kamery i zgodność z systemowym OpenCV. W `gepard_vision/` zachowano filtr ruchu i model kalibracji używany przez testy.

Mostki Raspberry Pi czekają na pierwszy aktualny heartbeat rozpoznanego kontrolera przed żądaniem parametrów i częstotliwości telemetrii przez UDP. Mostek FOLLOW oraz proces wizyjny żądają pozycji z częstotliwością 20 Hz. Przenośne testy kontrolerów i pliki w `tests/fixtures/` pochodzą z projektu Gepard. Wartości geograficzne i profile kamery zapisane w tych danych testowych opisują wcześniejszą symulację. Podczas uruchomienia na Pi obowiązują ustawienia operatora z katalogu `config/`. Wyniki lotów symulowanych dla wcześniejszego modułu dotyczą tamtej konfiguracji.

## Plansza

Plik `assets/aruco-landing-80cm.svg` pochodzi ze sceny lądowania Geparda. Dokument ma fizyczny wymiar 800 × 800 mm. Drukuj w skali 100%, wyłączając dopasowanie do strony. Po wydruku zmierz oba boki czarnego obrysu. Każdy powinien mieć 640 mm, z białym marginesem 80 mm z każdej strony. Detektor używa boku czarnego kodu do obliczenia odległości. Rodzina to `DICT_5X5_1000`, identyfikator `0`. Dla FOLLOW górna krawędź planszy wskazuje przód pojazdu.

## Zależności instalowane osobno

- ArduCopter wykonuje tryby lotu w kontrolerze. Moduł komunikuje się z firmware przez MAVLink. Odniesieniem dla pierwotnych kontrolerów było wydanie Copter-4.7.1. [ArduPilot AP_Follow](https://github.com/ArduPilot/ardupilot/tree/Copter-4.7.1/libraries/AP_Follow)
- `pymavlink` koduje i odbiera komunikaty zgodnie z publicznym dialektem MAVLink. Informacje licencyjne biblioteki i jej generatora znajdują się w projekcie źródłowym. [pymavlink](https://github.com/ArduPilot/pymavlink)
- Picamera2 dostarcza bufor obrazu i metadane na Raspberry Pi. Detekcja ArUco i obliczenia pozy korzystają z OpenCV, obliczenia macierzowe korzystają z NumPy. Biblioteki instaluje się niezależnie według instrukcji pakietu. [Picamera2](https://github.com/raspberrypi/picamera2) · [OpenCV](https://github.com/opencv/opencv) · [NumPy](https://github.com/numpy/numpy)
