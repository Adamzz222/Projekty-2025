> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Historyczny wariant RTL z zawisem po utracie (22.10.2026)

Aktualne podejście z centrowaniem na 1–2 m i końcowym przyziemieniem opisuje
[CENTERED_LANDING.md](CENTERED_LANDING.md). Launchery `run-landing.cmd`
i `run-landing-moving.cmd` uruchamiają teraz ten nowy wariant. Poniższy opis
i galeria zachowują wcześniejszą politykę oraz jej oryginalne wyniki.

Ten wariant ma jedną planszę 80×80 cm z kodem ID 0 o boku 64 cm
(`DICT_5X5_1000`). Nie zawiera małego znacznika. Kamera patrzy pionowo w dół
względem poziomego kadłuba; nadal jest zamocowana na sztywno, więc przechyły
drona zmieniają widok. Profil kamery jest osobny: `config/landing-vision.toml`.
Dotychczasowy FOLLOW zachowuje swój profil z kamerą pochyloną o 15°.

[Zobacz zapisane próby i kamerę — archiwum](evidence/ARCHIWUM.md#plik-0c541ed5dd5d1d51).
Wyniki oraz zakres potwierdzenia opisuje [VALIDATION.md](VALIDATION.md).

## Reguły lotu

| Sytuacja | Działanie |
|---|---|
| Uzbrojony dron w RTL, kod nigdy niewidziany | Autopilot wraca i zniża się normalnie. |
| Pierwszy poprawny, świeży pomiar z całym kodem w środkowych 50% obrazu | Nadzorca wysyła pomiar do FC i żąda LAND; autopilot naprowadza na ArUco. |
| Brak świeżego pomiaru przez ponad 0,5 s po przejęciu | Nadzorca żąda BRAKE i czeka na potwierdzenie trybu. |
| Potwierdzony BRAKE | Zawis jest zatrzaśnięty; powrót kodu nie wznawia zniżania. |
| Nie udało się przejąć celu, w szczególności kod nie pojawił się ani razu | RTL kończy zwykłe lądowanie, także obok planszy wskutek błędu GPS. |
| Operator zmienia tryb poza nadzorowaną sekwencją | Moduł oddaje sterowanie, bez samoczynnego przywracania podejścia. |

Nie ma wyjątku dla małej wysokości. Gdy duży kod przestaje mieścić się w
kadrze, ta polityka zatrzymuje zniżanie. Wobec tego poprawnym końcem
podejścia z widoczną planszą może być niski zawis, a nie przyziemienie.
Żądanie trybu nie jest raportowane jako zawis przed potwierdzeniem heartbeat.
Po braku potwierdzenia przez 5 s moduł zgłasza błąd. Rozbrojenie resetuje cykl.

Detekcja przy samym brzegu obrazu nie rozpoczyna jeszcze przejęcia. W pierwszej
próbie zmiana pochylenia przy przejściu RTL→LAND wyrzuciła taki kod z kadru;
dron prawidłowo zawisł, lecz na 26 m. Dlatego `acquisition_frame_fraction=0.5`
wymaga przy pierwszym przejęciu wszystkich narożników w zakresie 0,25–0,75
szerokości i wysokości obrazu. Producent przesyła `image_bounds_norm` z tej samej
ekspozycji co PnP; brak tych metadanych blokuje pierwsze przejęcie w aktywnym
profilu. Po przejęciu margines nie ogranicza kolejnych pomiarów. Zawis nadal
zależy od utraty świeżych pomiarów, a nie od opuszczenia środkowej części kadru.
To zapas dobrany do tego wariantu kamery, wymagający walidacji dla innego montażu.

BRAKE wybrano zamiast LOITER, ponieważ LOITER może zniżać pod wpływem gazu.
[ArduCopter 4.7.1: BRAKE](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/ArduCopter/mode_brake.cpp).
Autopilot nadal wymaga działającego estymatora ruchu własnego. Stały błąd
GPS 7 m nie jest symulacją całkowitej utraty fixu ani gwałtownych skoków GPS.

## Uruchomienie

Po przygotowaniu środowiska według [SETUP.md](simulation/gazebo/SETUP.md),
z katalogu modułu:

Historyczny scenariusz uruchamiaj jawnie w Linux/WSL (z katalogu modułu):

```bash
.venv/bin/python tools/run_rtl_landing.py --scenario visible
.venv/bin/python tools/run_rtl_landing.py --scenario late
.venv/bin/python tools/run_rtl_landing.py --scenario lost
.venv/bin/python tools/run_rtl_landing.py --headless --scenario absent
.venv/bin/python tools/run_rtl_landing.py --scenario visible --speed 1
```

Launcher tworzy własny Gazebo i SITL, uzbraja, startuje na 30 m, odlatuje
30 m od HOME i wybiera RTL. Od tej chwili wykrycie oraz przejścia LAND/BRAKE
obsługuje osobny proces. Pozycja planszy ze świata nie trafia do PnP.
Scenariusz `late` odsłania obraz po 20 s od RTL, podczas zniżania. `lost`
zasłania go na 8 s, zaczynając 6 s po pierwszym potwierdzeniu LAND w telemetrii.
Scenariusze te maskują rzeczywiste klatki przed detekcją; nie
podają idealnych pomiarów. `absent` usuwa druk z pokładu, pozostawiając obraz.

## Podłączenie modułu

Nowy profil aktywny: `config/rtl-landing.toml`, z `[rtl_policy] enabled=true`.
Uruchomienie: `landing_main.py --config config/rtl-landing.toml`.
Proces nie uzbraja, nie startuje i nie zapisuje parametrów FC. W tym profilu
może jednak zmieniać tryby RTL→LAND i LAND/RTL→BRAKE zgodnie z regułami.
Profil `config/landing.toml` zachowuje pasywny most samych `LANDING_TARGET`.

W profilu RTL wymagane jest `PLND_STRICT=0`, aby brak jakiegokolwiek wykrycia
pozwalał normalnie lądować. `PLND_STRICT=2` zatrzymuje także przypadek
`TARGET_NEVER_SEEN`. Natywny timeout utraty celu wynosi około 2 s; nadzorca
pilnuje osobno progu 0,5 s.
[Źródło maszyny stanów 4.7.1](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AC_PrecLand/AC_PrecLand_StateMachine.cpp).

Zawis po utracie zależy od działania procesu i łącza MAVLink. Awaria tego
nadzorcy przy `PLND_STRICT=0` może pozwolić autopilotowi kontynuować zwykłe
lądowanie. Sam most nie zapewnia niezależnego zabezpieczenia na awarię
komputera pokładowego. Kalibracja kamery i adapter obrazu Jetsona nadal są
wymagane przed próbami sprzętowymi.

Starsze wyniki dwu-markerowego podejścia opisuje [LANDING.md](LANDING.md).
Nie potwierdzają one zachowania bieżącego wariantu RTL i jednego kodu.
