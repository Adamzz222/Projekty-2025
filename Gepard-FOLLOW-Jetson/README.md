# Gepard FOLLOW — Jetson

To oryginalny moduł `modules/follow` rozwijany przy Gepardzie, z profilem
Arducam B0429 / AR0234. Wersja ta nie korzysta z Picamera2 ani z portu na Raspberry Pi.
Zawiera osobne procesy FOLLOW i lądowania, tor wizyjny ArUco, konfiguracje,
integrację C++ z Gepardem, testy i źródła scen Gazebo.

**Stan integracji sprzętowej:** istnieją kontrolery i wizyjna demonstracja Gazebo.
W tym oryginalnym wydaniu nie ma jeszcze adaptera pobierania obrazu z fizycznej
AR0234 ani synchronizacji jej ekspozycji z rzeczywistą telemetrią FC.
Nie jest to potwierdzony system gotowy do lotu na Jetsonie. Nazwa wskazuje
docelowy projekt i platformę; wykonane próby opisano w raportach.

## Jak dodać do Geparda

Skopiuj z tego folderu `modules/follow/` do katalogu głównego istniejącego
Geparda, zachowując dokładnie tę ścieżkę. Moduł działa jako osobny proces.
Warstwa FOLLOW odbierająca stan celu przez UDP może pracować samodzielnie.
Tor geolokalizacji obrazowej wymaga oryginalnych źródeł geometrii Geparda
(`src/core/geom.cpp`, `src/core/geo.cpp`, `include/gepard/geom.hpp` i ich zależności),
kompilatora C++17, `pkg-config` oraz nagłówków OpenCV. Nie są kopiowane ani
zastępowane implementacją Raspberry Pi.

Samo skopiowanie modułu nie podłącza YOLO do sterowania. Dla celu z YOLO
potrzebne są trwała tożsamość śledzonego obiektu, estymacja ruchu, kalibracja
i poza drona z chwili ekspozycji. Szczegóły: [integracja](modules/follow/INTEGRATION.md).

## Pierwsza kontrola

W Linuxie, z Pythonem **3.11 lub nowszym**, po skopiowaniu do Geparda:

```bash
cd modules/follow
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python main.py --config config/sim.toml --check
python landing_main.py --config config/landing.toml --check
python landing_main.py --config config/rtl-landing.toml --check
python landing_main.py --config config/centered-landing.toml --check
```

`--check` sprawdza konfigurację bez łączenia z autopilotem.
Pakiety do detektora i pełnego zestawu testów są opisane w
`requirements-vision.txt`; geometrię i Gazebo przygotuj zgodnie z instrukcjami
poniżej. Na docelowym Jetsonie trzeba osobno zweryfikować dostępność i zgodność
pakietów Python/OpenCV z jego środowiskiem oraz sterowniki kamery.

## Dokumentacja i testy

- [Przekazanie modułu krok po kroku](modules/follow/HANDOFF.md).
- [Główna instrukcja](modules/follow/README.md).
- [Profil AR0234 i ograniczenia modelu kamery](modules/follow/AR0234.md).
- [Aktualne podejście do lądowania](modules/follow/IMPROVED_LANDING.md).
- [Przygotowanie Gazebo](modules/follow/simulation/gazebo/SETUP.md).
- [Raporty prób i zakres dowodów](modules/follow/evidence/README.md).
- [Pochodzenie i zakres wydania źródłowego](modules/follow/SOURCE_PROVENANCE.json).

Kod, konfiguracje i testy pochodzą bajtowo z wcześniej przygotowanego
`Gepard-follow-module.zip` z 06.11.2026. Wydanie GitHub pomija duże historyczne
media i surowe logi, zachowując ich ścieżki, rozmiary i sumy w katalogu archiwum.
Odnośniki w dokumentacji dostosowano do tego zakresu; raporty JSON nie zostały przepisane.

## Kontrola przed publikacją — 28.11.2026

W odizolowanej kopii tego modułu ponownie przeszły **383 testy, bez pominięć**, oraz cztery kontrole konfiguracji. Sprawdzono też kompilację geometrii z oryginalnymi plikami Geparda i rzeczywistą komunikację C++–UDP–Python. Środowisko: Linux x86_64 / WSL, Python 3.12.3, OpenCV 4.11.0. Nie wykonywano nowego lotu Gazebo ani próby sprzętowej. [Dokładny wynik i użyte komendy](WERYFIKACJA_PUBLIKACJI.json).
