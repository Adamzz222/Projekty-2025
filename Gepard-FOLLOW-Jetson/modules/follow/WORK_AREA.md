# Strefa FOLLOW i widok z 30 m

Aktualny profil: [Arducam B0429, 15° od pionu i cofanie do limitu 40 km/h](AR0234.md).

Domyślna demonstracja wizyjna korzysta z `config/sim-topdown.toml`:
30 m nad poziomem gruntu sceny, 6 m za samochodem, limit auta 40 km/h.
Kamera jest skierowana 75° w dół. Przetwarzany obraz zawiera delikatny
szum, rozmycie i zamglenie. Zamglenie to kontrolowane obniżenie kontrastu
obrazu, nie fizyczny model pogody zależny od odległości.

Łagodniejsze reakcje zapewniają limity przyspieszenia i szarpnięcia
`FOLL_ACCEL_NE=3`, `FOLL_JERK_NE=3` oraz łagodniejsza zmiana kierunku.
Używamy mechanizmu [AP_Follow w Copter 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Follow/AP_Follow.cpp).
Parametry ustawia tylko launcher własnego SITL. Proces modułu je odczytuje
i sprawdza, tak jak wcześniej.

## Granice

Sekcja `[work_area]` w `sim-topdown.toml` określa prostokąt względem punktu
startowego 50°N, 19°E: północ −100…110 m, wschód −70…170 m.
Czerwona linia oznacza granicę. Żółta przerywana linia leży 5 m wewnątrz.
Linie są oznaczeniem strefy, bez niewidzialnych kolizji lub ścian.

Moduł sprawdza na każdym kroku:

- pozycję własnego drona i prędkość z FC;
- zapas na opóźnienie reakcji, wiek telemetrii i drogę hamowania;
- pozycję wykrytego celu oraz żądany punkt FOLLOW po uwzględnieniu odstępu.

Przy wyczerpaniu zapasu lub opuszczeniu dozwolonego wnętrza przez cel
zatrzaskuje stop, przestaje publikować cele i żąda LOITER. Samochód może
jechać dalej; dron zostaje. Powrót auta nie wznawia śledzenia automatycznie.
W CSV modułu zapisuje powód, granicę oraz dostępny i wymagany zapas.

Obwiednia hamowania zakłada 0,7 s reakcji i hamowanie co najmniej 1,5 m/s².
Limit wieku celu w tym profilu wynosi 0,5 s; pojedyncza brakująca klatka przy
szumie nie musi przerywać śledzenia. Przetworzony obraz starszy niż 0,25 s
nie jest publikowany. Nie odświeżamy czasu pomiaru przez samo przewidywanie.
Jest to nadzór modułu, a nie niezależna geofence wewnątrz autopilota.
Do rzeczywistego lotu trzeba zweryfikować hamowanie, błąd pozycji i opóźnienia
oraz skonfigurować osobną geofence FC. Wyniki symulacji nie gwarantują
utrzymania granicy przy awarii łącza, silnym wietrze lub innych dynamikach.

## Uruchomienie

```bash
.venv/bin/python tools/run_gazebo.py --speed 6 --seed 17
```

Na Windows: `simulation/gazebo/run-demo.cmd`.
Test celowego wyjazdu auta poza mniejszą strefę:

```bash
.venv/bin/python tools/run_gazebo.py --headless --duration 35 --speed 6 --seed 17 --work-area-north-max 22 --expect-area-stop
```

Wersja z widoczną sceną: pomiń `--headless`.
Strefa jest opcjonalna w module; starsze profile `sim.toml` i `sim-fast.toml`
zachowują wcześniejsze zachowanie. Konfiguracja wizyjna jest w
`config/vision-sim.toml`, efekty obrazu w jej sekcji `[image_effects]`.
