# Sprawdzenie wydania Raspberry Pi

Wydanie z 22 listopada 2026 przygotowano dla Raspberry Pi 5 z Raspberry Pi Global Shutter Camera oraz koptera z ArduCopterem. Każda paczka ma manifest SHA-256 i przechodzi sprawdzenie po osobnym rozpakowaniu.

## Zakres sprawdzony na komputerze

Pełny zestaw kontroli rdzenia i źródeł Pi przeszedł 224 testy bez pominięć w Linux WSL na x86_64, z Pythonem 3.12 i OpenCV 4.11. Obejmuje stan FOLLOW, granice strefy, RTL, centrowanie, końcowe LAND, stare klatki, utratę celu, synchronizację zegara i oba procesy dry-run przez UDP. Wynik sześciu obrazów z `bench.py` to 6/6. W pełnych paczkach są testy oraz ich zapis w `evidence/core-tests.json`. Wariant minimum pozwala powtórzyć sześć prób poleceniem `python bench.py`.

W wykonanej osobno próbie z rozbrojonym ArduCopter SITL 4.7.1 odbiornik uzyskał 30/30 pozycji interpolowanych na czas ekspozycji i 42/42 odpowiedzi synchronizacji w limicie 30 ms. Mediana czasu odpowiedzi wyniosła 3,08 ms. Częstotliwość postawy i pozycji wynosiła 20 Hz. Pełne paczki zawierają `evidence/pose-sitl.json` oraz skrypt powtórzenia `tests/pose_sitl.py`.

Manifest i wyniki weryfikacji ZIP dokumentują spójność plików i działanie poleceń w odizolowanej kopii. Biblioteki Pythona pochodzą z istniejącego środowiska testowego, a kod aplikacji jest ładowany z rozpakowanej paczki.

## Sprawdzenie na urządzeniu

Pozostaje wykonanie instalacji na ARM64, przechwycenia rzeczywistego obrazu CSI, kalibracji konkretnego obiektywu, pomiaru opóźnienia i prób lotu na złożonym urządzeniu. Profile `camera.example.json` są poglądowe. Publikowanie obrazu wymaga pliku zmierzonej kalibracji.

Pierwotne wyniki lądowań z symulacji Geparda opisują inną kamerę i tamten model drona. Wyników tych nie przypisujemy nowej optyce Raspberry Pi. Przed użyciem `--live` ustaw parametry FC zgodne z profilem i rzeczywistym montażem.

Źródło planszy i bibliotek opisuje `POCHODZENIE.md`. Cel działania w tej wersji to FOLLOW auta z planszą i lądowanie nad pojedynczym dużym ArUco. Obsługa celów YOLO wymaga dostarczenia pełnego toru ruchu przez adapter projektu.
