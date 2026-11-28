Witam na moim repozytorium

## Moduły FOLLOW i lądowania wizyjnego

Trzy wersje są dostępne jako foldery z kodem, konfiguracją i instrukcjami.
Po sklonowaniu repozytorium nie trzeba rozpakowywać ZIP-ów.

| Wersja | Platforma | Kod i instrukcja |
| --- | --- | --- |
| Gepard | NVIDIA Jetson, profil AR0234 | [Gepard-FOLLOW-Jetson](Gepard-FOLLOW-Jetson/README.md) |
| Aligator | Raspberry Pi 5, kamera IMX296 | [Aligator-FOLLOW-RPi5](Aligator-FOLLOW-RPi5/README.md) |
| Samodzielna | Raspberry Pi 5, kamera IMX296 | [FOLLOW-RPi5-minimum](FOLLOW-RPi5-minimum/README.md) |

Moduły służą do śledzenia celu i lądowania wizyjnego na ArUco, z kopterem
sterowanym przez ArduCopter. Działają jako osobne procesy.

Wariant Geparda zawiera oryginalny moduł z wcześniejszego wydania, integrację
C++ i scenariusze Gazebo/SITL. Do uruchomienia geometrii skopiuj jego
`modules/follow/` do istniejącego projektu Gepard. Adapter fizycznej kamery
AR0234 i synchronizacja ekspozycji z telemetrią FC pozostają do integracji.
Nazwa Jetson wskazuje docelową platformę; nie oznacza wykonanych prób sprzętowych.

Warianty Pi zawierają osobny port z obsługą Picamera2/IMX296. Każdy folder
prowadzi do instrukcji, parametrów kalibracji oraz opisu faktycznie wykonanych testów.
Testy fizycznego Jetsona, Pi i loty na sprzęcie pozostają do wykonania.

W folderze Geparda zachowano kod, konfiguracje, testy i lekkie raporty z wcześniejszych
symulacji. Duże nagrania, obrazy i surowa telemetria pozostają w pierwotnym archiwum;
ich katalog i sumy kontrolne opisuje dokumentacja tego wariantu.
