# Wariant paczki

Dodatek do Aligatorpy dla Raspberry Pi 5, kamery IMX296 i koptera z ArduCopterem. Rozpakuj w katalogu głównym projektu. Moduł znajdziesz w modules/follow_pi. Procesy działają obok aplikacji. Właściciela kamery oraz odnogi MAVLink konfiguruje osoba integrująca moduł.

[Szczegółowa integracja projektu](integration/aligator/TUTORIAL.md)

Zacznij od [tutoriala krok po kroku](TUTORIAL.md). [KALIBRACJA.md](KALIBRACJA.md) opisuje parametry, jednostki i próby strojenia. [TESTY_GAZEBO.md](TESTY_GAZEBO.md) zawiera wyniki wcześniejszych symulacji i zakres kontroli portu Pi.

Oba procesy źródła używają ArUco. Podłączenie wybranego celu YOLO wymaga trackera i estymacji ruchu. Ustawienia dostarczonej optyki są przykładowe. Zapisz kalibrację swojego egzemplarza przed publikacją obserwacji.
