> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Walidacja modułu i demonstracji 3D

## Poprawione podejście — stan 2026-11-06

Bieżąca wersja po poprawce oceny świeżości obrazu ma **383 testy jednostkowe
PASS** oraz pięć ukończonych prób z 31.10 i 03.11: **3/3 lądowań precyzyjnych
PASS**, a osobno **2/2 PASS** reakcji na utratę i całkowity brak kodu.
[Nagrania, wykresy, raporty i dane źródłowe — archiwum](evidence/ARCHIWUM.md#plik-fee12ede36ca5d46).

| Próba | Sesja | Błąd kontaktu | Obraz → kontakt | Wynik |
|---|---|---:|---:|---|
| Czysty kod, postój | `20261031_063651_centered_visible_bfd9b6` | 5,082 cm | 1,727 s | PASS |
| Brud i rysy, postój | `20261031_063940_centered_visible_0d6730` | 4,050 cm | 1,717 s | PASS |
| Brud i rysy, 1 m/s | `20261103_235310_centered_visible_802d5d` | 4,463 cm | 1,440 s | PASS |
| Utrata obrazu podczas wyrównania | `20261103_235623_centered_terminal-loss_b270b5` | — | — | PASS reakcji BRAKE |
| Brak kodu przez cały lot | `20261103_235900_centered_absent_a42d77` | — | — | PASS zwykłego RTL |

W trzech próbach precyzyjnych nastąpił kontakt podwozia z pokładem
i automatyczne rozbrojenie. W ruchomej próbie zmierzona prędkość pokładu
wyniosła 1,000 m/s, względna prędkość pozioma przy kontakcie 0,0269 m/s,
a pionowa −0,4054 m/s (ujemna przy zniżaniu w metryce świata symulatora).
Próba utraty obrazu potwierdziła BRAKE w 44,14 s od RTL, bez kontaktu.
Próba bez kodu zakończyła zwykłe lądowanie na ziemi z rozbrojeniem, 7,049 m
od planszy; to osobne kryterium, nie lądowanie precyzyjne.
Pokład podparcia ma 3×3 m, a plansza 80×80 cm z jednym kodem 64 cm.
Wyniki są z Gazebo/SITL; nie stanowią walidacji sprzętowej.

Obserwowany ciąg ekspozycji w czystej próbie ma 1,996 s;
zgodnie z [opisem kryteriów](CENTERED_LANDING.md) niezależna ocena dopuszcza
tolerancję jednego interwału próbkowania do 50 ms, a licznik sterownika
nadal wymaga 2 s. Przerwana sesja ruchoma `c8b878` nie ma końcowego raportu
i nie jest PASS. [Dostępny zapis](evidence/diagnostics/interrupted-moving/README.md)
pokazuje BRAKE uruchomiony przez nieświeżą telemetrię, przed COMMIT i przy
ostatnim pełnym kodzie w kadrze. Nie rozstrzyga, dlaczego proces lub zapis
został przerwany. Późniejsza ukończona próba ruchoma `802d5d` ma osobny
raport PASS; nie zmienia oceny niedokończonej sesji.

[Opis zmian i powtarzalne polecenia](IMPROVED_LANDING.md): GUIDED od 3 m,
wyrównanie na 1,5 m, próg końcowego LAND zależny od obrysu kodu
(0,65–0,9 m, zapas kadru 8%) oraz natywne `LAND_SPD_MS=0.4`.
Bieżący profil wymaga także `PSC_ANGLE_MAX=12`. Log poprzedniej ruchomej
próby ujawnił, że żądane pochylenie ponad 15° po utracie kodu blokowało
detektor lądowania już po kontakcie. Limit dotyczy wszystkich trybów FC
korzystających z regulatora pozycji. Mostek weryfikuje go, ale go nie zapisuje.
Wymagania kontaktu, błędu ≤20 cm, automatycznego rozbrojenia i mniej niż 2 s
od ostatniego użytego obrazu do kontaktu pozostają obowiązujące.
Seria z 30.10 z limitem 12° i budżetem 5 s zakończyła się **2/3 PASS
lądowań precyzyjnych**, a osobno **2/2 PASS** reakcji na utratę i brak kodu.
Zabrudzona plansza jadąca 1 m/s, `20261030_215931_centered_visible_9ee4f2`,
ma błąd kontaktu 3,593 cm, względną prędkość poziomą 0,0215 m/s,
2,041 s ciągłej stabilności, ostatni użyty obraz 1,375 s przed kontaktem
i automatyczne rozbrojenie. Nieruchoma zabrudzona plansza `8a46a8` ma
4,708 cm błędu i ostatni obraz 1,515 s przed kontaktem, również z rozbrojeniem.
Czysta kontrola `07a0a6` pozostaje **FAIL**: przy błędzie kontaktu 3,718 cm,
ostatnim obrazie 1,353 s przed kontaktem i rozbrojeniu nie przeszła
`stability_flags_match_measurements`. Utrata `2f3944` i brak kodu `2d153a`
przeszły swoje osobne kryteria. [Diagnoza](evidence/diagnostics/stability/README.md)
wykazała poprawne wstrzymanie komend przy obrazie starszym niż 250 ms;
błąd dotyczył pominięcia wieku obrazu przez ewaluator. Poprawka oceny
i dwa nowe testy przeszły zestaw **383 testów jednostkowych**. Nowe wyniki
opisano na początku sekcji; nie zmieniono pierwotnych wyników ani sterowania.
[Nagrania i niezmienione raporty serii 30.10 — archiwum](evidence/ARCHIWUM.md#plik-e3316613a6ce9af8).

Próba z limitem 12° i poprzednim budżetem 4 s, `599c5a` z 29.10, pozostaje
**FAIL** mimo kontaktu z błędem 4,34 cm. Usunęła blokadę zadanego kąta,
ale silniki osiągnęły dolny limit dopiero 1,704 s po kontakcie; potem FC
naliczył sekundę stabilności. BRAKE wszedł 68 ms przed potwierdzeniem
lądowania. Telemetria `ON_GROUND` dotarła 4,35 s po ostatnim obrazie.
[Zachowana diagnoza i sumy źródłowych logów](evidence/diagnostics/psc12/README.md)
uzasadniają zmianę końcowego budżetu na 5 s. Nadal obowiązuje niezależny
limit 8 s hosta, świeża telemetria oraz kontakt fizyczny przed upływem 2 s
od obrazu. Utrata przed końcowym LAND nadal uruchamia BRAKE po 0,5 s.

Seria z 26.10 bez tego limitu: **2/3 precision PASS**, a osobno **2/2 PASS**
reakcji na utratę i brak kodu. Nieruchoma czysta plansza `48a556` dała 4,685 cm,
nieruchoma zabrudzona `91e00c` 2,891 cm. Ruchoma zabrudzona `ff85fa` dotknęła
pokładu z błędem 4,394 cm i ostatnim obrazem 1,38 s przed kontaktem, lecz
pozostaje FAIL bez potwierdzonego zakończenia i automatycznego rozbrojenia.
`ba444c` zalicza zatrzaśnięty BRAKE po wymuszonej utracie podczas centrowania,
a `4bab93` zwykłe lądowanie z RTL przy całkowitym braku kodu.
[Niezmienione raporty, nagrania i źródła tej iteracji — archiwum](evidence/ARCHIWUM.md#plik-cdd0ac8751b60f1b).
Wcześniejszy `c26a0c` również pozostaje FAIL: limit 3,5 s przerwał końcowy LAND
przed `ON_GROUND`; [zachowane dane regresji — archiwum](evidence/ARCHIWUM.md#plik-898c8beb8095b56d).
Poniższe PASS i 0/5 opisują historyczne sesje oraz zapisane w nich wersje źródeł.

[Osobny eksperyment odzyskiwania przecięć](evidence/damage-recovery/README.md)
dał 134/192 odczyty zamiast 110/192, bez utraty wcześniejszych odczytów
i z 0/80 fałszywych akceptacji w małym zestawie negatywnym. Jest to test
syntetycznych obrazów, nie lotu; metoda nie jest podłączona do produkcji.

## Uszkodzenia planszy i kontrola powtarzalności — opracowanie 2026-10-25

[Pełny opis](DAMAGED_LANDING.md) i [galeria — archiwum](evidence/ARCHIWUM.md#plik-09b98fe33d703216).
192 obrazy z niezmienionym detektorem: czysty i zabrudzony wydruk po 48/48
odczytów, przecięty 14/48, mocno uszkodzony 0/48. Zero błędnych ID.
Testy dotyczą pojedynczych syntetycznych zdjęć, nie skuteczności lądowania.

**Pięć pełnych lotów z 24.10: 0/5 PASS lądowania precyzyjnego.**
Czysta kontrola (`506670`), brud nieruchomy (`ad3b9e`), brud jadący 1 m/s
(`2904c6`) i przecięcia (`cc4010`) zakończyły się BRAKE bez kontaktu.
Silne uszkodzenie (`2c0944`) dało zero opublikowanych obserwacji: zwykłe RTL,
kontakt podwozia z ziemią i automatyczne rozbrojenie 7,04 m od planszy.
To spodziewane zachowanie przy niewykrytym kodzie, ale nadal FAIL dokładnego
lądowania. Nie zmieniono kryteriów ani wyników na podstawie tego wyjaśnienia.

Niepowodzenie czystej kontroli ogranicza wniosek przyczynowy: nie wszystkie
problemy tej serii można przypisać brudowi. W stacjonarnej próbie `worn`
ostatni poprawny pomiar miał margines kadru 0,778%; następna zapisana klatka
ucinała dół kodu. Wymaga to dalszego dopracowania podejścia i pola widzenia.
W kontroli czystej obrót kodu około 45° wypełnił pionowy FOV już przy
odległości optyki około 0,74 m, przed stałym progiem COMMIT 0,65 m.
W ruchomym `worn` 1022 kolejne poprawne odczyty poprzedzały utratę przy
górze FOV. [Diagnozy i klatki](evidence/damaged-landing/diagnostics/README.md).
Dodano sześć testów geometrii uszkodzeń oraz cztery testy benchmarku obrazów.
Oryginalne źródła sterowania i wcześniejsze raporty zachowano.

## Centrowanie pojedynczego ArUco przed przyziemieniem — 2026-10-24

**362 testy jednostkowe PASS.** Nowy [profil podejścia](CENTERED_LANDING.md)
ma zaliczoną próbę nieruchomej platformy `20261024_022949_centered_visible_594467`:
błąd przyziemienia **4,575 cm**, ciągła stabilność **2,033 s**, ostatni użyty
obraz **1,785 s** przed fizycznym kontaktem. Potwierdzone tryby FC
RTL→LAND→GUIDED→LAND, kontakt podwozia i automatyczne rozbrojenie.
[Galeria z raportem i danymi — archiwum](evidence/ARCHIWUM.md#plik-0febc5e1603c2d7a).

Ruchoma platforma `20261024_150616_centered_visible_b34f83` również **PASS**:
zmierzona prędkość pokładu 1,000 m/s, błąd przyziemienia **5,682 cm**,
względna prędkość XY **0,0264 m/s**, ciągła stabilność **2,038 s** i ostatni
użyty obraz **1,875 s** przed kontaktem. Potwierdzony końcowy LAND oraz
automatyczne rozbrojenie. Obie próby wykorzystują identyczne hashe źródeł.

Utrata obrazu podczas centrowania
`20261024_150905_centered_terminal-loss_31ca0c`: **PASS**. Kamera zasłonięta
od 44,263 do 52,216 s od RTL; BRAKE potwierdzony po 0,497 s od początku
zasłonięcia. Brak kontaktu z podłożem; minimalny prześwit podwozia
w końcowym zawisie 1,428 m. Powrót kodu nie odblokował lądowania.

Brak znacznika przez cały lot `20261024_151151_centered_absent_11ab4d`:
**PASS**. Wyłącznie RTL, bez pomiarów celu ani żądań zmiany trybu z modułu;
fizyczny kontakt nóg z ziemią w 51,612 s, automatyczne rozbrojenie,
końcowa odległość od planszy 7,034 m. Wszystkie **cztery próby PASS z tej serii**
mają te same hashe źródeł sterowania, obrazu, sceny i oceny.

Wariant symulacyjny dopasowuje `MOT_PWM_MIN/MAX=1100/1900` do zakresu
czterech silników modelu Iris. Poprzednia próba `6c397f` zachowuje FAIL:
niezgodne skalowanie powodowało drgania roll i blokowało stabilizację.
Próba `f5e7e0` zachowuje FAIL mimo kontaktu w odległości 4,97 cm, ponieważ
ówczesny timeout czasu hosta przerwał LAND przed potwierdzeniem FC.
Nadzór w tej historycznej wersji odmierzał końcowe 3,5 s zegarem FC, przy zachowaniu
świeżości hostowej i niezależnego limitu 8 s czasu hosta.

Podejście wymaga wyrównania
na około 1,5 m nad planszą, 2 s stabilności, zniżania i rzeczywistego kontaktu
z pokładem. Używa kamery pionowo w dół, bez przesunięcia w przód, jednego
kodu 64 cm na planszy 80×80 cm oraz większego pokładu podparcia 3×3 m.
Nowe sesje zapisuje `tools/run_centered_landing.py` jako `*_centered_*`.

Wyniki z 22 października poniżej i galeria `evidence/rtl-landing/` pozostają
historycznym potwierdzeniem poprzedniego zawisu po utracie. Nie zaliczają
nowego przyziemienia i nie zostały nadpisane. Liczby PASS w starszych sekcjach
dotyczą wskazanych tam wersji i przebiegów.

## RTL, pojedynczy ArUco i kamera pionowo w dół — 2026-10-22

**291 testów jednostkowych PASS**. Pięć poniższych prób Gazebo/SITL ma
wynik **PASS** i jednakowe hashe źródeł sterowania, wizji, sceny i metryk.
Warunki: ArduCopter 4.7.1, EKF3, start 30 m, stały błąd GPS +7 m na północ,
plansza 80×80 cm z jednym kodem ID0 64 cm, kamera 1920×1200 pionowo w dół,
szum, rozmycie i zasłona kontrastu 10%. Pokład ma wymiary 3×3 m.

| Próba | Zmierzony rezultat |
|---|---|
| Widoczny kod, `b4c5ef` | RTL→LAND→BRAKE; końcowy prześwit podwozia co najmniej 0,712 m, bez kontaktu. |
| Kod odsłonięty po 20 s, `389131` | Przed detekcją zejście o 4,772 m w RTL; potem LAND→BRAKE i prześwit co najmniej 0,806 m. |
| Zasłonięcie na 8 s, `086d0d` | BRAKE potwierdzony 0,437 s po pierwszej zamaskowanej klatce; powrót kodu nie wznowił zniżania. |
| Cały lot bez kodu, `881904` | Wyłącznie RTL, kontakt nóg z ziemią w 51,584 s, automatyczne rozbrojenie; 7,036 m od planszy. |
| Pokład jadący 1 m/s, `d37790` | RTL→LAND→BRAKE; końcowy zawis na 1,948 m nad ziemią, bez kontaktu. Pokład odjechał, dron zatrzymał się. |

Prześwity i stabilność zawisu mierzone są w ostatnich 5 s obserwacji. Rozpiętość
wysokości wyniosła odpowiednio 2,13 / 1,73 / 1,22 cm w pierwszych trzech próbach z BRAKE.
W próbie ruchomej rozpiętość wysokości wyniosła 1,06 cm, a średnia fizyczna
prędkość pozioma w końcowych 5 s zawisu 0,012 m/s. Odległość od odjeżdżającego
pokładu rosła; zawis oznacza zatrzymanie nad ziemią, nie dalsze śledzenie.
Są to próby polityki przejęcia i utraty, **nie zaliczone precyzyjne przyziemienia**:
jedyny duży kod przestaje mieścić się w obrazie z bliska i zgodnie z wymaganiem
utrata zatrzymuje zniżanie. Brak wykrycia pozwala na lądowanie obok planszy.

Pierwsze przejęcie wymaga całego kodu w środkowych 50% kadru. Po przejęciu
ten margines nie ogranicza pomiarów. [Pierwsza nieudana próba przy krawędzi](evidence/rtl-landing/regressions/README.md)
pozostaje FAIL; jej zapisu nie zmieniano. Nowe próby nie dostarczają detektorowi
pozycji planszy z fizyki. Ocenę oparto na rzeczywistych klatkach, osobnych
stemplach czasu brył, potwierdzeniach FC, kontakcie nóg i dzienniku mostka.

[Galeria i nagrania z trybami FC — archiwum](evidence/ARCHIWUM.md#plik-0c541ed5dd5d1d51),
[raporty i hashe](evidence/rtl-landing/summary.json),
[reguły, ograniczenia i uruchomienie](RTL_LANDING.md).
Wyniki są pojedynczymi przebiegami symulatora. Nie potwierdzają powtarzalności
ani działania na rzeczywistym dronie. Zawis po utracie wymaga działającego
procesu nadzorcy i MAVLink; nie jest niezależnym zabezpieczeniem FC.

## Lądowanie ArUco z błędem GPS 7 m — 2026-10-18

Poniższy wariant historyczny używał dwóch kodów i kamery 15° od pionu.

**234 testy jednostkowe PASS** oraz trzy zakończone próby Gazebo/SITL PASS.
Użyto ArduCopter 4.7.1, EKF3 (bez idealnej estymacji SITL), 30 m wysokości,
kamery AR0234 15° od pionu, planszy 80×80 cm i pokładu podparcia 3×3 m.

| Próba | Błąd przy kontakcie | Względna prędkość XY | Zachowanie końcowe |
|---|---:|---:|---|
| Nieruchoma `ea69b4` | 9,38 cm | 0,197 m/s | kontakt nóg, rozbrojenie |
| Ruchoma 1 m/s `21c45e` | 1,11 cm | 0,173 m/s | kontakt nóg, rozbrojenie |
| Obraz wyłączony od 8 s, `4528cd` | brak kontaktu | — | zawis na 27,955 m |

Pozycje obu brył są interpolowane do chwili kontaktu z ich własnych stempli
czasu. GPS i pozycja FC zachowały błąd około 7 m; PnP nie pobiera pozycji
platformy. Utrata kamery zatrzymała zniżanie, ale dron zdążył zejść jeszcze
około 1,03 m. W ostatnich 5 s zawisu wysokość zmieniła się o 1,58 cm.
Przy udanych lądowaniach ostatnie 0,485 / 0,605 s były predykcją po utracie
widoczności znacznika, nie ciągłą obserwacją do kontaktu.

[Galeria i zapis kamery — archiwum](evidence/ARCHIWUM.md#plik-4eca0f1a9d9f809b),
[raporty z konfiguracją i SHA-256](evidence/landing/summary.json),
[analiza ostatniego pomiaru](evidence/landing/terminal-vision.json),
[zachowany wcześniejszy FAIL synchronizacji](evidence/landing/regressions/README.md).
Pełne warunki oraz uruchomienie: [LANDING.md](LANDING.md).

Są to pojedyncze końcowe przebiegi w symulatorze. Nie stanowią pomiaru
powtarzalności ani potwierdzenia działania na rzeczywistej kamerze i dronie.
Kalibracja obiektywu/montażu oraz adapter obrazu Jetsona pozostają wymagane
do prób sprzętowych. Stały bias GPS nie jest testem utraty fixu ani skoków GPS.

## Arducam B0429, 15° od pionu, jazda i cofanie — 2026-10-17

**176 testów zaliczonych.** Aktualny profil i jego przybliżenia opisuje
[AR0234.md](AR0234.md): 1920×1200, 30 Hz, HFOV 90°, 30 m wysokości,
plansza 80×80 cm, szum, rozmycie i zasłona kontrastu 10% przed detekcją.
Test małego kodu 20 px odczytał 36/36 syntetycznych obrotów z degradacją;
nie jest to pomiar skuteczności na prawdziwej kamerze.

Zapisany odcinek **180.0 s** z sesji `20261017_003947_gazebo_9058e9`:

| Pomiar | Wynik |
|---|---:|
| Szczyt prędkości do przodu | 39.22 km/h |
| Szczyt prędkości wstecz | 39.45 km/h |
| Maksymalny błąd punktu FOLLOW | 6.58 m |
| Wysokość względna FC | 29.74–29.88 m |
| Najmniejszy zapas do granicy | 38.17 m |
| Tryb przez zapisany odcinek | FOLLOW |
| Najstarszy obraz wraz z obliczeniami | 196 ms |

Statusy klatek: `{'TRACKING': 3722, 'MARKER_LOST': 44}`. Prędkość graniczna generatora wynosi
40 km/h, a geometria łuków obniża rzeczywistą prędkość. Kierunek nadwozia
pochodzi z markerów; cofanie nie obraca go o 180°. Zapis dotyczy tylko tego
odcinka — nie oznacza testu dowolnie długiej pracy ani wszystkich seedów.

Osobna próba granicy N=22 m (25 s, `20261017_001030_gazebo_983549`)
zakończyła się zatrzaśniętym LOITER w 3.37 s.
Minimalny zapas wyniósł **9.96 m**, końcowa
prędkość 0.00 m/s; auto opuściło obszar, dron został.
Dokładne konfiguracje i hashe są zapisane osobno dla obu przebiegów.

Wcześniejsze próby przy ciaśniejszych łukach i detekcji bez powiększania
małych kandydatów zatrzymywały FOLLOW po utracie obrazu. Złagodzono geometrię
zakrętów, dodano dekodowanie kandydatów z tej samej klatki i limit przechyłu
25° w launcherze SITL. Próba limitu 20° zwiększała chwilowy błąd odstępu
do 10,17 m przy szybkim nawrocie i zatrzymała FOLLOW w 138,18 s
(`tilt20-result.json`). Ciaśniejsza trasa z limitem 25° zatrzymała FOLLOW
w 133,38 s (`tighter-route-result.json`). Ostatecznie promień bazowy łuków
zwiększono do 62,4–67,6 m, a rozpędzanie i hamowanie trwa 9–11 s. Próbkowanie
ośmiu seedów po 360 s przy 40 km/h wykazało maksymalnie 2,36 m/s²
przyspieszenia auta. Nie wydłużono progów świeżości ani nie podmieniono
wizji na pozycję auta ze sceny. Chwilowa geometria global shutter nie modeluje
integracji ruchu w czasie ekspozycji, RAW10, ISP ani dystorsji egzemplarza.

Dowody: [podsumowanie](evidence/ar0234/summary.json),
[wykres — archiwum](evidence/ARCHIWUM.md#plik-7bba93250c3c4599), [kamera — archiwum](evidence/ARCHIWUM.md#plik-dba3ac1a1e54da2b),
[CSV — archiwum](evidence/ARCHIWUM.md#plik-a522c3ce2bc50c02), [granica](evidence/ar0234/boundary-result.json),
[testy](evidence/ar0234/unit-tests.txt).

Pełna zakończona próba tej samej wersji trwała **70.03 min**
(4201.88 s), aż do zamknięcia okna. Wynik automatycznej
oceny: **PASS**; przez cały przebieg zachowano FOLLOW i świeże próbki fizyki.
Maksymalny błąd odstępu wyniósł 6.58 m, najmniejszy zapas
do granicy 36.91 m, a wysokość FC
29.71–29.88 m.
Pełny wynik i hashe: [full-run-result.json](evidence/ar0234/full-run-result.json).
Do paczki włączono CSV i wykres pierwszych 180 s,
aby nie dołączać setek tysięcy wierszy długiej sesji. Pełne logi są lokalnie
w `test-results/20261017_003947_gazebo_9058e9`. Jest to jedna trasa/seed, nie dowód działania
na dowolnej trasie ani na rzeczywistej kamerze.

Poniżej zachowane wyniki wcześniejszych profili.

## Widok 30 m, efekty obrazu i strefa pracy — 2026-10-16

Nowy profil `sim-topdown.toml` ma wysokość 30 m, odstęp 6 m i łagodniejsze
limity przyspieszenia/szarpnięcia. Kamera 1920×1440 patrzy około 78° w dół,
z HFOV 1,2 rad. Obraz przed detekcją otrzymuje szum luminancji 3/255,
rozmycie Gaussa 0,35 px i 10% jasnej zasłony obniżającej kontrast.
Zasłona jest uproszczonym efektem mgły, nie symulacją pogody w przestrzeni.

**171 testów zaliczonych.** W teście celowego wyjazdu auta za północną
granicę N=22 m moduł zażądał LOITER; tryb zaobserwowano w 3,48 s.
Minimalny fizyczny odstęp drona od granicy wyniósł **10,48 m**, końcowa
prędkość 0,00 m/s. Auto kontynuowało ruch poza strefą, dron nie wznowił FOLLOW.
Osobna próba z obrazem zasłoniętym przez 1 s od 10. sekundy zakończyła się
LOITER w 10,46 s i zatrzymaniem do 0,00 m/s.

W zapisanym oknie 60 s aktualnej sceny cały czas był aktywny FOLLOW:
wysokość względna FC 29,78–29,85 m, maksymalny błąd odstępu 3,11 m,
1185 odczytanych klatek i 4 krótkie braki odczytu bez zatrzymania śledzenia.
Maksymalny wiek obrazu wraz z obliczeniami wyniósł 158 ms.

Pierwsze próby z efektami obrazu i starym limitem 300 ms kończyły się
nadmiernie wczesnym stopem po pojedynczej utraconej klatce. Zapis PNG przeniesiono
do osobnego wątku, przyspieszono szum i dodano drugą próbę odczytu odszumionej
bieżącej klatki. Profil obrazu używa limitu celu 500 ms; kamera nadal odrzuca
wynik starszy niż 250 ms. Pomiar nie dostaje nowego czasu przez predykcję.

Wyniki bieżącego przejazdu, surowe pomiary, obraz i dokładne sumy źródeł:
[podsumowanie](evidence/topdown/summary.json),
[wykres granicy — archiwum](evidence/ARCHIWUM.md#plik-7bbaa4c24b5cd2e7),
[utrata obrazu](evidence/topdown/camera-loss-result.json).
Test granicy wykonał ten sam nadzór strefy przed ostatnimi poprawkami wydajności
kamery; dokładny profil tej próby zapisano w `boundary-result.json`.
Ograniczenia modelu hamowania i konfiguracja są w [WORK_AREA.md](WORK_AREA.md).

## FOLLOW z obrazu ArUco 80 × 80 cm — 2026-10-16

Zaliczone **152 testy** oraz 90 s jazdy z GUI przy `--target-source vision
--speed 6 --seed 17`. Sterowanie otrzymuje pozycję i ruch auta wyliczone
z obrazu, geometrii Geparda oraz zsynchronizowanej pozycji własnego drona.
Pozycja auta ze świata Gazebo służy tylko do oceny błędu.
Plansza: 80 × 80 cm, kod 64 × 64 cm, biały margines po 8 cm.
Kamera: 1920 × 1440, 20 Hz, HFOV 1,6 rad, stałe pochylenie 0,58 rad.

| Pomiar | Wynik |
| --- | ---: |
| Aktywny FOLLOW | całe 90 s |
| Odczyt znacznika | 1798/1800 klatek; 2 celowo zasłonięte |
| Maksymalna prędkość auta / drona | 5,62 / 6,40 m/s |
| Maksymalny błąd żądanego odstępu 10 m | 2,72 m |
| Końcowy błąd odstępu | 1,90 m |
| Błąd lokalizacji z obrazu, percentyl 95 / maksimum | 0,264 / 0,444 m |
| Wysokość względna FC | 7,78–7,84 m |
| Maksymalny wiek obrazu wraz z przetwarzaniem | 125 ms |

Błąd lokalizacji porównano z najbliższą czasowo potwierdzoną pozycją auta
w logu launchera; obejmuje także różnicę czasu próbkowania i transportu.
Przejazd obejmuje rozpędzanie, zakręty, hamowanie, wolną jazdę i postój.
Celowe zasłonięcie obrazu na 0,1 s w 45. sekundzie nie przerwało FOLLOW.

Osobny test 27 s: obraz zasłonięty przez 1 s od 10. sekundy.
LOITER zaobserwowano w 10,23 s czasu symulacji; końcowa prędkość 0,00 m/s.
Powrót obrazu nie wznowił FOLLOW. Błąd względem odjeżdżającego auta nie jest
kryterium tego testu zatrzymania. Próg świeżości jest mierzony zegarem
monotonicznym komputera, niezależnie od szybkości symulacji.

Dodatkowa próba z `--vision-frame-delay 0.4`: stare obrazy zostały odrzucone,
nie opublikowano celu i nie uruchomiono FOLLOW. Launcher zakończył sesję
komunikatem `No fresh image-derived target`. Pole `passed: false` w jego
[surowym wyniku](evidence/vision/stale-start-result.json) oznacza brak
wykonanego lotu FOLLOW — oczekiwany wynik tej negatywnej próby.
[Status kamery](evidence/vision/stale-camera-status.json) zachowuje wiek klatki
i licznik publikacji.

Dowody: [wyniki i sumy źródeł](evidence/vision/tracking-summary.json),
[telemetria — archiwum](evidence/ARCHIWUM.md#plik-6265f9dfe38cfff9),
[pomiary obrazu — archiwum](evidence/ARCHIWUM.md#plik-e4d72c7986827204),
[test utraty](evidence/vision/loss-summary.json),
[wykresy — archiwum](evidence/ARCHIWUM.md#plik-ea1f3cd2ce8e899f),
[obraz z detektora — archiwum](evidence/ARCHIWUM.md#plik-f4cb589b0d2f1c0b),
[152 testy](evidence/vision/unit-tests.txt).

Wcześniejsze próby z węższym kadrem kończyły się utratą znacznika przy
pochyleniu drona. Zwiększono pionowe pole widzenia i poprawiono filtr:
prędkość korzysta z czasu ekspozycji symulacji, a świeżość z zegara komputera.
Powyższe wyniki pochodzą już z poprawionej wersji.
To walidacja jednego przebiegu SIM_VISION, z idealną pozą własnego drona
i znaną płaszczyzną dachu. Nie obejmuje rzeczywistej kamery ani lotu w terenie;
ograniczenia i dalsza integracja są opisane w [VISION.md](VISION.md).

## Wcześniejsza losowa jazda ze źródłem ground-truth — 2026-10-15

Domyślny scenariusz `random` zmienia przebieg łuków oraz czas przyspieszania,
hamowania, wolnej jazdy i postoju. Nowa sesja losuje seed; zapisany seed pozwala
powtórzyć przejazd. Kierunek auta pozostaje ciągły, także podczas zatrzymania.
Limit prędkości wynosi 6 m/s; zadany odstęp to 10 m za autem i 8 m nad nim.
Kamera RGB była zamontowana na fizycznym modelu Iris. W tej wcześniejszej próbie
obraz nie sterował FOLLOW: źródłem celu była potwierdzona pozycja auta ze świata Gazebo.

Zaliczone **135 testów** oraz 90 s przejazdu z GUI, `--seed 17 --speed 6 --view fpv`:

| Pomiar | Wynik |
| --- | ---: |
| Aktywny FOLLOW | cały obserwowany przejazd |
| Maksymalna prędkość auta | 5,62 m/s (20,24 km/h) |
| Maksymalny błąd względem zadanego odstępu | 2,39 m |
| Maksymalny błąd podczas postoju | 0,17 m |
| Wysokość względna FC | 7,80–7,82 m |
| Obraz z kamery | 960 × 540, 20 klatek/s |

Limit 6 m/s jest górnym ograniczeniem; generator zwalnia na zakrętach.
Kryteria tej obserwacji: błąd poniżej 4 m, wysokość 6–10 m, świeżość danych
poniżej 0,3 s, aktywny FOLLOW oraz wykonane hamowanie i postój. Wynik dotyczy
tego przebiegu i nie stanowi oceny wszystkich seedów ani śledzenia z YOLO.

Dowody: [wyniki i sumy źródeł](evidence/gazebo/random-fpv-summary.json),
[telemetria — archiwum](evidence/ARCHIWUM.md#plik-83ba1c4db9caa44d),
[obraz kamery — archiwum](evidence/ARCHIWUM.md#plik-2eac11c497a89681),
[135 testów](evidence/gazebo/random-unit-tests.txt).
Oryginalne pliki Geparda i produkcyjny proces FOLLOW nie zostały zmienione.

## Wcześniejszy slalom przy 3 m/s — 2026-10-14

Scenariusz `slalom` ma łagodną zamkniętą ósemkę, zwalnianie w łukach,
4-sekundowe hamowanie i 3-sekundowy postój. Auto nie obraca się w miejscu.
Krzywa wyznacza zarówno ruch auta, jak i geometrię drogi w Gazebo.

Zaliczone **123 testy modułu i narzędzi**, w tym analityczne pochodne trajektorii,
ciągłość pozycji/prędkości/przyspieszenia, stały kierunek podczas postoju i
ograniczenie zmiany kierunku do około 7,56°/s przy limicie celu 3 m/s.

W rzeczywistym uruchomieniu Gazebo z GUI zapisano dwa cykle prędkości, **86 s**:
cały czas aktywny FOLLOW, wysokość względna FC 7,80–7,81 m, maksymalny błąd
odstępu **0,381 m**, końcowy **0,028 m**, maksymalna prędkość drona 3,055 m/s.
Podczas postoju dron zatrzymywał się; maksymalny błąd w fazie postoju 0,063 m.
To wynik tego scenariusza, nie gwarancja dla innych tras, wiatru czy kamery YOLO.

Dowody: [podsumowanie slalomu](evidence/gazebo/slalom-summary.json),
[dane CSV — archiwum](evidence/ARCHIWUM.md#plik-62b3864f914443c4), [zrzut sceny — archiwum](evidence/ARCHIWUM.md#plik-47bd2ee829df7daa),
[123 testy](evidence/gazebo/slalom-unit-tests.txt).
Kod produkcyjnego FOLLOW pozostaje bez zmian; poprawiono trasę demonstracyjną.

## Wcześniejsze próby Gazebo — okrąg i gwałtowne zawracanie

Gazebo Harmonic 8.15.0, oficjalny plugin ArduPilot
`082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5`, ArduCopter 4.7.1 oraz WSL2/Ubuntu
24.04. Zaliczone **114 testów modułu i narzędzi**; wynik:
[evidence/gazebo/unit-tests.txt](evidence/gazebo/unit-tests.txt).
Instalator demonstracji przeszedł pełne uruchomienie na przygotowanym środowisku.

Faktyczny lot z GUI po okręgu trwał 522,9 s w FOLLOW: wysokość względna FC
7,80–7,81 m, końcowy błąd odstępu 0,46 m, maksymalny 0,60 m. Fizyczna pozycja
Gazebo wynosiła około 8 m nad ziemią; różnica względem wysokości względnej FC
wynika z położenia modelu przy starcie. Zapis:
[circle-result.json](evidence/gazebo/circle-result.json).

Dodany scenariusz manewrów wykonuje hamowanie, postój i obrót auta o 180° w
2 s. Dwa pełne cykle (76 s) potwierdzają aktywne FOLLOW i wysokość względną
7,78–7,86 m. Podczas postoju dron zatrzymuje się. **Gwałtowna zmiana kierunku
nie utrzymuje zadanego odstępu:** maksymalny błąd wyniósł 12,45 m, a prędkość
drona 8,21 m/s przy limicie danych celu 3 m/s. To zaobserwowana niedokładność
tego scenariusza, a nie zaliczona próba precyzyjnego zawracania. Auto obraca się
w miejscu bez dynamiki opon; obraca się także zadany offset względem kierunku.
Nie przypisujemy tej demonstracji wyników wcześniejszych testów prostego SITL.

Dowody: [podsumowanie](evidence/gazebo/maneuvers-summary.json),
[pełne dane dwóch cykli — archiwum](evidence/ARCHIWUM.md#plik-7e5a6a8228a08142),
[rzeczywisty zrzut okna — archiwum](evidence/ARCHIWUM.md#plik-52efbebb84b1616a).
Pozycja celu pochodzi ze świata Gazebo, bez YOLO. Oryginalne pliki Geparda
i kod produkcyjnego FOLLOW pozostają bez zmian względem poprzedniej paczki.

## Wcześniejszy etap 1 — testy kontrolera bez Gazebo

Ten etap obejmuje syntetyczne źródło stanu celu → lokalny UDP → proces FOLLOW
→ ArduCopter SITL. Wynik dotyczy konkretnego kodu, konfiguracji i firmware.
Poniższe wyniki nie obejmują śledzenia obrazu YOLO, Gazebo ani lotów sprzętowych.

Stan paczki: **2026-10-14**. Zaliczone **90 testów modułu** (w tym 6 z
rzeczywistym nadawcą C++ i UDP) oraz **16 prób SITL** dla wskazanych profili.
Dołączone 16 dodatnich wyników ma sumy źródeł produkcyjnych zgodne z tą paczką.
Zachowano osobno historyczną niezaliczoną próbę 10 m/s / 2 m; nie jest wliczana
do zaliczonych prób. Nie nadpisano jej późniejszym pozytywnym wynikiem.

| Próba | Wynik pomiaru |
| --- | --- |
| Jazda 3 m/s, offset 2 m | końcowy błąd offsetu 0,15 m |
| Zakręt 90° / zawracanie | końcowy błąd 0,15 / 0,25 m |
| Zanik obserwacji 500 ms | przejście do LOITER po około 0,30 s |
| Awaria procesu / zerwanie łącza | zatrzymanie w FOLLOW przez timeout FC; końcowa prędkość poniżej 0,04 m/s |
| Ostre hamowanie 3 m/s, offset 2 m | maksymalne wyprzedzenie celu 0,27 m; reakcja 0,74 s |
| Ostre hamowanie 10 m/s, offset 10 m | najmniejszy odstęp 2,81 m za celem; reakcja 0,65 s |
| Ostre hamowanie 10 m/s, offset 2 m | **FAIL: 5,62 m przed celem** |

Ostre hamowanie oznacza 6 m/s². Zaliczenie progu testu nie oznacza braku
chwilowego przekroczenia zadanego offsetu: w wolniejszej próbie wystąpiło
0,27 m wyprzedzenia. Ruchu drona nie ogranicza bezpośrednio limit danych celu.
Wykresy: [hamowanie — archiwum](evidence/ARCHIWUM.md#plik-e2c3588b17fa729f),
[utrata danych — archiwum](evidence/ARCHIWUM.md#plik-1fb9ad1d2a7e7e16),
[zakręty — archiwum](evidence/ARCHIWUM.md#plik-f7d17fa7db7c0821), [galeria — archiwum](evidence/ARCHIWUM.md#plik-078df68c27bd8acc).

## Dowody dołączone do paczki

- [evidence/sitl_results.json](evidence/sitl_results.json): wyniki scenariuszy
  SITL, parametry prób, metryki i identyfikatory źródeł/firmware. Zawiera również
  opisany poniżej negatywny wynik dla 10 m/s i odstępu 2 m.
- [evidence/unit-tests.txt](evidence/unit-tests.txt): wynik testów modułu,
  w tym wymiany danych między skompilowanym nadawcą C++ a odbiornikiem Python.
- `MANIFEST.sha256.json`: sumy plików przekazanej paczki, tworzone podczas
  pakowania. Służą do sprawdzenia integralności; same nie są wynikiem testu.

Status każdej próby należy odczytać z jej zapisu `passed`, wraz z prędkością
celu, odstępem i sumami kodu. Sama obecność scenariusza w narzędziu testowym
nie oznacza zaliczenia. Jeżeli plik dowodów nie istnieje w roboczym katalogu,
końcowa walidacja i przygotowanie paczki nie są jeszcze zakończone.

## Profile i granice wnioskowania

| Profil | Maksymalna przyjmowana prędkość celu | Zadany odstęp poziomy | Wysokość nad celem |
| --- | ---: | ---: | ---: |
| `config/sim.toml` | 3 m/s | 2 m za celem | 8 m |
| `config/sim-fast.toml` | 10 m/s | 10 m za celem | 8 m |

Limit prędkości dotyczy walidacji **danych celu**, a nie ograniczenia prędkości
drona. Dron może poruszać się szybciej, nadrabiając błąd położenia. Zadany
odstęp nie stanowi gwarancji zachowania odległości podczas manewru.

Profil 10 m/s z odstępem 10 m ma pozytywny wynik próby ostrego hamowania
w dołączonych dowodach. Ten profil jest konfiguracją symulacyjną.
Wyniku pojedynczej próby hamowania nie należy
rozszerzać na inne pojazdy, strojenie FC, wiatr, opóźnienia lub manewry.

Moduł nie zmienia automatycznie odstępu ani parametrów FC. Odczytuje je i
porównuje z konfiguracją; niezgodność blokuje publikację celu. Przełączenie
profilu wymaga spójnej konfiguracji symulatora oraz ponownego uruchomienia
modułu.

## Zachowany negatywny wynik: 10 m/s przy odstępie 2 m

Próba `20261012_231208_hard_brake_d4b436` zakończyła się **FAIL**. Cel
przyspieszał od zera z 2 m/s², następnie jechał osiem sekund ze stałą
prędkością 10 m/s i zahamował z 6 m/s². Zadany odstęp wynosił 2 m.

| Pomiar | Wynik |
| --- | ---: |
| Prędkość drona tuż przed hamowaniem | 10,182 m/s |
| Błąd zadanego położenia przed hamowaniem | 0,672 m |
| Pierwszy zmierzony spadek prędkości o ponad 0,5 m/s | 0,704 s od początku hamowania |
| Maksymalne wyprzedzenie celu | **5,615 m** |
| Końcowy błąd położenia | 0,011 m |
| Końcowa prędkość | 0,026 m/s |

Próba pokazuje, dlaczego samo końcowe zatrzymanie w poprawnym miejscu nie
wystarcza. Przejściowe wyprzedzenie przekroczyło dopuszczone w tej próbie 2 m.
Wynik pozostaje negatywny niezależnie od późniejszych wyników profilu z większym
odstępem. Nie uzasadnia używania odstępu 2 m przy celu jadącym 10 m/s.

## Co mierzą próby

Harness uruchamia własny proces SITL z osobnymi lokalnymi portami. Uzbrojenie,
start i konfiguracja parametrów testowych występują wyłącznie w tym narzędziu.
`main.py` nie uzbraja, nie startuje, nie wybiera FOLLOW i nie zapisuje parametrów
FC. Plik `sitl-only.parm` jest przeznaczony wyłącznie dla symulacji.

Macierz prób obejmuje postój, jazdę, przyspieszanie, hamowanie, zakręty 90°/180°,
utratę obserwacji na 100/500 ms, zanik źródła, opóźnione dane, restart źródła,
przejęcie sterowania przez operatora, zakończenie procesu i przerwanie łącza.
Końcowe wyniki oraz faktycznie wykonane kombinacje prędkości i odstępu są
w pliku dowodów.

Kryteria harnessu obejmują świeżość pozycji i heartbeat, pozostawanie w locie,
wysokość, ruch przed testowaną utratą danych, tryb FC oraz błąd śledzenia.
Zakręty i krótki zanik danych mają także limit błędu w czasie zdarzenia.
Przejęcie sterowania wymaga stanu `MANUAL` w logu i braku kolejnych publikacji
lub żądań modułu po tym stanie. Próby hamowania wymagają zatrzymania,
ograniczonego wyprzedzenia oraz zmierzonej reakcji do jednej sekundy.
Dokładne warunki są zapisane w `tools/test_sitl.py` i objęte sumą źródła
w dowodach.

`brake_response_s` oznacza czas do pierwszej zaobserwowanej prędkości mniejszej
o ponad 0,5 m/s od średniej sprzed zdarzenia. To metryka z telemetrii,
nie bezpośredni pomiar opóźnienia kontrolera. `max_ahead_of_target_m` porównuje
położenie na osi północnej i jest miarodajne dla prostoliniowych scenariuszy
hamowania w tym generatorze; nie opisuje wyprzedzenia na zakręcie.

## Środowisko i odtwarzanie

Środowisko wykonania: Ubuntu 24.04 w WSL, Python 3.12,
`pymavlink==2.4.50`, ArduCopter 4.7.1. SHA-256 użytego binarium SITL:

```text
011627d41dd95640c3aca02d45283474be48721c8b1bb7a4b234d38b69063482
```

W katalogu modułu, po aktywacji własnego środowiska Python:

```bash
python -m unittest discover -s tests -v
python tools/test_sitl_suite.py --binary /absolute/path/to/arducopter --jobs 1
```

Pojedyncza próba większej prędkości i odstępu:

```bash
python tools/test_sitl.py --binary /absolute/path/to/arducopter --scenario hard_brake --speed 10 --distance 10
```

Odtworzenie znanego negatywnego przypadku wymaga `--speed 10 --distance 2`.
Harness jawnie tworzy konfigurację tej próby; nie jest to domyślny profil
modułu. Wyników historycznego kodu nie należy przedstawiać jako testu
zmienionego kodu bez powtórzenia próby.

Testy C++/UDP wymagają `g++` oraz `nlohmann-json3-dev`. Ich pominięcie przez
`unittest` nie jest pozytywnym wynikiem adaptera. Test używa rzeczywistych
datagramów na `127.0.0.1`; sprawdza zachowanie pól i czasu, odrzucanie
powtórzeń/starych danych oraz walidację nadawcy, w tym odrzucenie `127.0.0.2`.

## Co pozostaje poza etapem 1

Nie wykonano pełnego zbudowania ani oryginalnego zestawu testów C++ Geparda.
Porównano natomiast wszystkie **226 oryginalnych plików** z archiwum
`Gepard-main.zip`: brak zmienionych i brakujących plików. Moduł jest dodatkiem.
SHA-256 archiwum bazowego:

```text
baaeb5c47d941223afe8be6d99d86ee47d2c71a0f4fcde334c3d7ec64efb513f
```

Kolejny etap musi osobno zweryfikować trwałość tożsamości celu, tracker,
geolokalizację i prędkość z obrazu, synchronizację ekspozycji z telemetrią,
opóźnienia całego toru, niepewność wysokości i zachowanie po utracie widoczności.
Syntetyczny GroundTruth nie mierzy tych błędów. Demonstracja Gazebo opisana
powyżej nie obejmuje jeszcze sterowania na podstawie obrazu, unikania przeszkód
ani walidacji sprzętowej.
