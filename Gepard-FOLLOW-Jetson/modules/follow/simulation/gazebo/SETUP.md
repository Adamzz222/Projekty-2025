# Uruchomienie Gazebo 3D

Aktualny profil: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](../../AR0234.md).

Wymagania: Ubuntu 24.04, architektura x86_64/amd64. Moduł wymaga Pythona 3.11 lub nowszego; ta instalacja korzysta z systemowego Pythona 3.12 i zgodnych pakietów Gazebo. Na Windows użyj WSL2 z Ubuntu i działającym WSLg. GUI wymaga działającego OpenGL; serwer można uruchomić bez okna przez `--headless`.

## Pierwsze przygotowanie

Otwórz terminal Ubuntu, przejdź do katalogu `modules/follow` i uruchom:

```bash
bash simulation/gazebo/setup.sh
```

Skrypt instaluje Gazebo Harmonic z oficjalnego repozytorium OSRF, zależności budowania oraz pakiety Pythona Gazebo. Wymaga uprawnień `sudo` i dostępu do sieci. Pobranie zależności może zająć kilka minut i kilka GB miejsca.

Następnie przygotowuje lokalne pliki:

- `.sitl/ardupilot_gazebo/`: oficjalny plugin ArduPilot Gazebo przypięty do commitu `082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5`; budowany jest tylko `ArduPilotPlugin`.
- `.sitl/arducopter`: oficjalna binarka ArduCopter 4.7.1. Wymagany SHA256: `011627d41dd95640c3aca02d45283474be48721c8b1bb7a4b234d38b69063482`.
- `.venv/`: środowisko Pythona Linux z `requirements-vision.txt` (OpenCV, NumPy, pymavlink). Moduł transportu korzysta dodatkowo z pakietów Gazebo zainstalowanych przez apt.
- `.sitl/vision/`: adapter do oryginalnej geometrii C++ Geparda; moduł musi leżeć w jego `modules/follow`.

Skrypt nie resetuje istniejącego checkoutu i nie podmienia istniejącej binarki o innym hashu. Pobiera firmware ze stałego archiwum `stable-4.7.1` i sprawdza jego SHA256; niezgodność zatrzymuje instalację. Zmiana przypiętej wersji wymaga ponownego sprawdzenia symulacji. Powtórne uruchomienie skryptu jest obsługiwane przy zgodnych wersjach. Domyślnie budowanie używa dwóch procesów; można ustawić np. `GEPARD_BUILD_JOBS=4 bash simulation/gazebo/setup.sh`.

Na końcu instalator sprawdza składnię XML oraz obecność lokalnych modeli i siatek. To podstawowa kontrola zasobów; właściwe wczytanie SDF, pluginów i renderowania sprawdza uruchomienie Gazebo. Nie używamy tu `gz sdf -k`, ponieważ samodzielny parser nie rozwiązuje ścieżek `model://` tak jak serwer Gazebo.

## Start

W Ubuntu, z katalogu modułu:

```bash
.venv/bin/python tools/run_gazebo.py
```

Na Windows dwukrotnie kliknij `simulation/gazebo/run-demo.cmd`. Wrapper tylko uruchamia gotowe środowisko; niczego sam nie instaluje. W konsoli widać stan startu, a w Gazebo auto i drona. Zamknięcie okna albo Ctrl+C zatrzymuje tę sesję symulacji.

Parametry opcjonalne w PowerShell:

```powershell
.\simulation\gazebo\run-demo.ps1 -Distribution Ubuntu -Duration 60 -Speed 6 -Scenario random -View fpv -Seed 123
.\simulation\gazebo\run-demo.ps1 -Duration 20 -Headless
.\simulation\gazebo\run-demo.ps1 -Scenario slalom -Speed 3 -View chase
.\simulation\gazebo\run-demo.ps1 -Scenario circle -View overview
```

`Duration` oznacza sekundy śledzenia po starcie drona; 0 działa do ręcznego zatrzymania.
Domyślny `random` losuje płynne łuki, tempo jazdy, hamowanie i postoje.
Pominięcie `Seed` daje nową trasę przy każdym starcie; podanie tej samej liczby
pozwala ją powtórzyć przy tej samej prędkości. `slalom` to płynna ósemka,
`circle` — ciągła jazda po okręgu, a `maneuvers` zachowuje starszą próbę
z ostrym obrotem w miejscu.

`Speed 0` we wrapperze oznacza automatyczny dobór: 40 km/h dla `random` vision,
6 m/s dla `random` ground-truth i `slalom`, 3 m/s dla `circle` i `maneuvers`.
Limit wynosi 100/9 m/s dla `random` vision, 10 m/s dla slalomu/ground-truth,
3 m/s dla pozostałych. Przy zadanej
prędkości ponad 3 m/s launcher dobiera nominalny odstęp 10 m; przy wolniejszej
jeździe — 2 m w ground-truth, na wysokości 8 m.
Domyślny tryb vision używa `sim-topdown.toml`: 6 m za autem, 30 m nad gruntem,
łagodniejszy ruch i [strefa pracy](../../WORK_AREA.md).

Domyślne `View fpv` pokazuje obraz z kamery RGB zamocowanej na Iris w dużym
panelu nad sceną 3D. Panel można przesuwać i zmieniać jego rozmiar.
`View chase` daje zewnętrzną kamerę podążającą za autem, a `View overview`
widok ogólny. Kamera zasila detektor ArUco; szczegóły są w [VISION.md](../../VISION.md).
`-TargetSource ground-truth` wybiera dawny wariant bez sterowania z obrazu.

Launcher tworzy własny SITL i osobne lokalne porty; nie przyjmuje adresu
zewnętrznego kontrolera lotu. Ten demonstrator uzbraja i startuje wyłącznie
własny proces symulatora.

Instrukcje upstream: [Gazebo Harmonic na Ubuntu](https://gazebosim.org/docs/harmonic/install_ubuntu/) oraz [ArduPilot Gazebo](https://github.com/ArduPilot/ardupilot_gazebo).

