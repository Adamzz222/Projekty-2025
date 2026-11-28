# Publiczne komponenty i pochodzenie

Wykresy w `evidence/plots/` wygenerowano z własnych wyników SITL za pomocą
opcjonalnego `matplotlib==3.11.2` (`requirements-plots.txt`). Biblioteka nie
jest dołączona do ZIP ani wymagana przez proces FOLLOW. Dane CSV i skrypt
odtwarzający wykresy są częścią paczki.

Ten moduł korzysta z istniejącego kontrolera FOLLOW przez protokół MAVLink.
Poniższa lista rozróżnia zewnętrzny firmware, instalowane zależności oraz
opcjonalną integrację. Nie ustanawia nowej licencji dla oryginalnego Geparda
ani nie zastępuje plików licencyjnych dystrybuowanych z zależnościami.

## ArduPilot / ArduCopter AP_Follow

Punkt odniesienia: tag **Copter-4.7.1**. Implementacja `AP_Follow` pozostaje w
firmware; moduł wysyła do niej komunikaty, zamiast kopiować kontroler do własnego
kodu. Plik upstream deklaruje **GNU GPL v3 lub późniejszą**.
[AP_Follow.cpp wraz z nagłówkiem licencyjnym](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Follow/AP_Follow.cpp)

Narzędzie `tools/test_sitl.py` używa konwencji parametrów kalibracji wyłącznie
do symulacji, zgodnej z plikiem `Tools/autotest/default_params/copter.parm`
tego samego projektu. Te wartości nie stanowią kalibracji rzeczywistego
urządzenia. [Parametry upstream do autotestów Coptera](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/Tools/autotest/default_params/copter.parm)

Firmware i jego źródła nie są dołączone do przenośnego folderu FOLLOW.
Dokładne binarium użyte do testów i wyniki należy sprawdzać w
[VALIDATION.md](VALIDATION.md) oraz raportach testowych.

## Gazebo i oficjalna wtyczka ArduPilot

Opcjonalna demonstracja 3D używa Gazebo Harmonic z pakietów Open Robotics oraz
publicznego [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo),
przypiętego do rewizji `082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5`.
Repozytorium zawiera `LICENSE.md` LGPL v3; poszczególne pliki mają także własne
nagłówki licencyjne, np. `src/ArduPilotPlugin.cc` Apache 2.0. Modele Iris wskazują
pochodzenie z PX4 / ETH Zurich. Zachowujemy upstream wraz z tymi informacjami
w lokalnym katalogu `.sitl`, bez kopiowania źródeł, modeli i bibliotek do ZIP-a.

Nowa scena i auto w `simulation/gazebo/` składają się z prostych brył. Scena
odwołuje się do zewnętrznego modelu `iris_with_ardupilot`. Szczegóły integracji:
[SCENE.md](simulation/gazebo/SCENE.md). Gazebo oraz jego zależności zachowują
własne licencje dystrybuowane w pakietach systemowych.

## pymavlink

Zależność uruchomieniowa: **pymavlink 2.4.50**, przypięta w
`requirements.txt` i instalowana osobno przez pip. Projekt deklaruje
**GNU LGPL v3 lub późniejszą** dla pymavlink oraz **MIT** dla kodu
wygenerowanego przez `generator/mavgen.py`.
[Opis i licencja wydania 2.4.50](https://pypi.org/project/pymavlink/2.4.50/),
[repozytorium upstream](https://github.com/ArduPilot/pymavlink)

Moduł używa API pymavlink do kodowania, odbierania i wysyłania komunikatów.
Nie zawiera własnej kopii jego źródeł ani środowiska `.venv`. Zależności
tranzytywne instalowane przez pip zachowują własne informacje licencyjne.

## MAVLink

Kontrakt komunikacji z FC opiera się na publicznej definicji
`FOLLOW_TARGET` w zestawie `common`. Kodowanie obsługuje pymavlink.
[Definicja FOLLOW_TARGET](https://mavlink.io/en/messages/common.html#FOLLOW_TARGET)

Lokalny JSON v1 jest kontraktem tego modułu. W szczególności jego
`position_covariance_m2` opisuje diagonalne wariancje NED; nie należy z tego
wnioskować identycznej definicji pola MAVLink `position_cov` ani tego, że FC
wykorzystuje je do oceny jakości.

## Opcjonalny adapter C++ i router

`integration/UdpTargetSink.hpp` używa już obecnej w Gepardzie biblioteki
**JSON for Modern C++ / nlohmann_json**. Jest to zależność na licencji MIT;
jej kod nie jest kopiowany do tego folderu.
[Licencja upstream](https://github.com/nlohmann/json/blob/develop/LICENSE.MIT)

Przykład geometrii odwołuje się do istniejących funkcji Geparda, OpenCV i jego
celów kompilacji. Samodzielny proces Python ich nie wymaga.

`mavlink-router` jest wskazany jako osobny element przyszłego połączenia
szeregowego z FC, nie jako obecnie instalowana zależność Pythona ani dołączona
usługa. [Repozytorium, instrukcja i licencje projektu](https://github.com/mavlink-router/mavlink-router)

## Detekcja i śledzenie obrazu

SIM_VISION używa `opencv-python-headless==4.11.0.86` (OpenCV Apache 2.0)
i NumPy do estymatora Kalmana. Korzystamy z publicznego API `cv2.aruco`,
bez kopiowania implementacji detektora. [Dokumentacja detekcji](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html),
[licencja OpenCV](https://github.com/opencv/opencv/blob/4.11.0/LICENSE).
Kod ArUco generuje OpenCV. Rodzina 5×5 i ID 0 odpowiadają opisowi w
[regulaminie IMAV 2026, str. 16](https://2026.imavs.org/wp-content/uploads/2026/09/Rulebook_IMAV2026_v5.pdf).
Filtr korzysta ze standardowego modelu stałego przyspieszenia z szumem szarpnięcia,
opisanego m.in. w [FilterPy](https://filterpy.readthedocs.io/en/latest/common/common.html);
nie kopiujemy źródeł FilterPy ani nie instalujemy tej biblioteki.


Istniejący YOLO Geparda pozostaje bez zmian; nie dołączono tutaj nowych wag,
innej implementacji YOLO ani źródeł trackera. ByteTrack nie został dodany jako
zależność. Licencje oryginalnego kodu detektora i wag należy oceniać według
ich własnych plików źródłowych i pochodzenia; ten dokument nie zmienia ich praw.
