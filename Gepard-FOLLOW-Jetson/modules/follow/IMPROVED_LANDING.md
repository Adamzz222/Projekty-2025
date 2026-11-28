> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Poprawione podejście do pojedynczego ArUco — stan 06.11.2026

Bieżący profil przejmuje centrowanie w GUIDED już na **3 m** nad planszą,
wyrównuje na **1,5 m**, a moment końcowego LAND dobiera do rozmiaru kodu
w aktualnym obrazie. Końcowe zniżanie autopilota ma **0,4 m/s**,
a regulator pozycji FC ma limit żądanego pochylenia **12°**.
Pozostają jeden kod ID 0 o boku 64 cm na planszy 80×80 cm, kamera pionowo
w dół oraz błąd GPS +7 m. Nie dodano małego znacznika ani idealnego pomiaru celu.

Po poprawce oceny świeżości obrazu ukończono pięć prób bieżącej wersji:
**3/3 PASS lądowań precyzyjnych i osobno 2/2 PASS reakcji na utratę i brak kodu.**
[Nagrania, wykresy i oryginalne raporty — archiwum](evidence/ARCHIWUM.md#plik-fee12ede36ca5d46).

| Próba | Błąd kontaktu | Ostatni użyty obraz → kontakt | Wynik |
|---|---:|---:|---|
| Czysty kod, nieruchoma plansza, `bfd9b6` | 5,08 cm | 1,727 s | PASS, automatyczne rozbrojenie |
| Brud i rysy, nieruchoma plansza, `0d6730` | 4,05 cm | 1,717 s | PASS, automatyczne rozbrojenie |
| Brud i rysy, platforma 1 m/s, `802d5d` | 4,46 cm | 1,440 s | PASS, automatyczne rozbrojenie |
| Wymuszona utrata obrazu, `b270b5` | — | — | PASS, zatrzaśnięty BRAKE bez kontaktu |
| Kod nie pojawia się ani razu, `a42d77` | — | — | PASS zwykłego RTL, lądowanie na ziemi 7,05 m od planszy |

W ruchomej próbie zmierzona prędkość pokładu wyniosła 1,000 m/s,
a względna prędkość pozioma przy kontakcie 0,0269 m/s. PASS próby braku kodu
oznacza zgodne z założeniem zwykłe lądowanie, nie celne trafienie w planszę.
Wszystkie wyniki dotyczą Gazebo/SITL z pokładem 3×3 m i planszą 80×80 cm;
nie potwierdzają działania na sprzęcie ani skuteczności dla dowolnych uszkodzeń.

Sesja ruchoma `c8b878` została przerwana bez końcowego raportu i nadal nie jest
zaliczona. [Zachowany fragment
dziennika](evidence/diagnostics/interrupted-moving/README.md) pokazuje BRAKE
po wygaśnięciu świeżości telemetrii przed końcowym LAND. Nie ustalono przyczyny
przerwania procesu. Zestaw jednostkowy ma 383 PASS. Poniższe starsze wyniki
odnoszą się do zapisanych wersji źródeł.

**Historyczna seria z 30.10: 2/3 PASS lądowań precyzyjnych oraz osobno 2/2 PASS
reakcji na utratę i brak kodu.** Profil miał `PSC_ANGLE_MAX=12` i końcowy
budżet 5 s czasu FC. Zabrudzona plansza jadąca 1 m/s (`9ee4f2`) dała błąd
kontaktu 3,59 cm, nieruchoma (`8a46a8`) 4,71 cm; obie próby zakończyły się
automatycznym rozbrojeniem. Czysta plansza (`07a0a6`) pozostała **FAIL**
mimo kontaktu 3,72 cm i rozbrojenia: kontrola wykryła niespójność flag
stabilności z pomiarami. Wynik nie został przepisany na PASS.
[Analiza](evidence/diagnostics/stability/README.md) wykazała błąd ewaluatora:
nie uwzględniał wieku obrazu, gdy sterownik poprawnie wstrzymywał komendy.
Poprawka oceny przeszła testy jednostkowe; nowe wyniki są podane powyżej.
[Pierwotne wyniki serii 30.10 — archiwum](evidence/ARCHIWUM.md#plik-e3316613a6ce9af8)
zachowują także ten FAIL.
Próba z 29.10 potwierdziła usunięcie blokady kąta, lecz pozostała FAIL:
wcześniejszy limit 4 s przerwał LAND tuż przed potwierdzeniem kontaktu
przez FC. Nie jest zaliczona po zmianie limitu.
Seria z 26.10, jeszcze bez tego limitu, dała 2/3 PASS lądowań precyzyjnych:
czysty kod na nieruchomej planszy 4,7 cm, zabrudzony kod 2,9 cm;
ruchoma zabrudzona plansza pozostała FAIL mimo kontaktu z błędem 4,4 cm.
Osobne próby utraty obrazu i całkowitego braku kodu przeszły.
[Nagrania i pierwotne wyniki tej wersji — archiwum](evidence/ARCHIWUM.md#plik-cdd0ac8751b60f1b).
Nie należy przypisywać tych wyników nowej konfiguracji. Seria
[uszkodzonych wydruków z 24–25.10](DAMAGED_LANDING.md) pozostaje historycznym
wynikiem **0/5 lądowań precyzyjnych**, z zachowanymi raportami i nagraniami.

## Co zmieniono i dlaczego

1. **Wcześniejsze przejęcie z LAND do GUIDED: 3 m zamiast 1,8 m.**
   W nieudanych próbach kod wychodził poza kadr podczas rozkołysanego podejścia
   w LAND, zanim regulator centrowania zdążył działać. Większy zapas wysokości
   pozwala najpierw uspokoić ruch. Zniżanie do 1,5 m nadal wymaga spełnienia
   bramek poziomych, a końcowe zejście — pełnych 2 s stabilności na tej wysokości.
2. **Próg końcowego LAND zależy od widocznego obrysu kodu.**
   W czystej próbie kod obrócony w obrazie około 45° przestał mieścić się
   w pionowym FOV już przy odległości kamery około 0,74 m. Stały próg 0,65 m
   był wtedy nieosiągalny z całym kodem w obrazie. Nowy próg przewiduje
   osiągnięcie marginesu 8% na podstawie zmierzonych granic tego samego obrazu
   i odległości PnP. Jest ograniczony do **0,65–0,9 m** od kamery do planszy.
   Dla wycentrowanego kodu daje około 0,65 m przy prostych krawędziach i około
   0,86 m przy obrocie 45°. Nadal wymagane są cały świeży kod i co najmniej
   0,5 s stabilnych warunków poziomych; sam mały margines nie uprawnia do LAND.
3. **Końcowy natywny LAND: 0,4 zamiast 0,3 m/s.**
   Wcześniejsze włączenie LAND nie zmniejsza samo czasu od późniejszej utraty
   kodu do kontaktu. Większa prędkość skraca ten odcinek dla obróconej planszy.
   Ocena lotu nadal wymaga **mniej niż 2 s od ostatniego rzeczywiście użytego
   obrazu do kontaktu podwozia**. To sprawdzany wynik próby, nie gwarancja
   wyprowadzona wyłącznie z zadanej prędkości. GUIDED nadal schodzi 0,25 m/s.
4. **Ograniczenie żądanego pochylenia regulatora pozycji: `PSC_ANGLE_MAX=12`.**
   Log ruchomej próby z 26.10 pokazał kontakt, spadek ciągu do minimum i początek
   naliczania stabilnego podparcia. Po utracie kodu natywny regulator próbował
   utrzymać punkt nad ziemią, choć pokład jechał dalej. Żądany pitch przekroczył
   15° i wyzerował licznik wykrycia lądowania. Fizyczny pitch był bliski zeru.
   Limit 12° ogranicza to żądanie; pozostałe warunki detektora kontaktu pozostają.
   Dotyczy wszystkich trybów FC używających regulatora pozycji, a nie tylko LAND;
   ogranicza też ich możliwość przyspieszania i przeciwdziałania wiatrowi.
   Ogólny limit `ATC_ANGLE_MAX` pozostaje oddzielny. Zachowanie wynika z
   [detektora lądowania ArduCopter 4.7.1](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/ArduCopter/land_detector.cpp)
   i [ograniczenia AC_PosControl](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/libraries/AC_AttitudeControl/AC_PosControl.cpp).
   [Analiza oryginalnych logów](evidence/diagnostics/moving-contact/README.md)
   rozróżnia żądany kąt od rzeczywistego przechyłu drona.
5. **Końcowy budżet bez obrazu: 5 s czasu FC, z niezależnym limitem 8 s hosta.**
   W próbie `599c5a` limit 12° usunął blokadę kąta, ale silniki osiągnęły
   dolny limit dopiero 1,704 s po fizycznym kontakcie. Potem detektor FC
   potrzebował pełnej sekundy stabilnych warunków. BRAKE wszedł 68 ms przed
   potwierdzeniem lądowania; telemetria `ON_GROUND` dotarła przy wieku ostatniego
   obrazu 4,35 s. Budżet 5 s daje czas na to potwierdzenie, a nie na późniejszy
   kontakt: nadal wymagamy kontaktu podwozia **przed upływem 2 s od obrazu**.
   Świeżość telemetrii i limit hosta pozostają niezależne. [Diagnoza i dokładne
   czasy niezaliczonej próby](evidence/diagnostics/psc12/README.md) wyjaśniają
   zmianę. Jej sprawdzenie odbywa się w osobnych lotach z budżetem 5 s,
   opisanych powyżej; wynik `599c5a` pozostaje niezaliczony.
6. **Ocena stabilności uwzględnia świeżość użytego obrazu.**
   Próba `07a0a6` ujawniła przypadek, w którym obraz miał 362,5 ms.
   Sterownik poprawnie wyzerował flagi i liczniki stabilności oraz wstrzymał
   komendy GUIDED, ale ewaluator porównał flagi ze starymi wartościami
   liczbowymi i odrzucił przebieg. Poprawiono wyłącznie ocenę i jej testy;
   sterowanie oraz parametry lotu pozostają takie same. Obraz w wieku
   250–500 ms może przejść tę kontrolę tylko w stanie ALIGN, z obiema flagami
   false, zerowymi licznikami i bez zadanej ani wysłanej komendy prędkości.
   Ekspozycja musi odpowiadać rzeczywistemu wpisowi w CSV kamery.
   Taki wpis przerywa dowód wymaganych 2 s stabilności. Dla świeżego obrazu
   wszystkie bramki nadal są przeliczane niezależnie. Dwa testy regresji
   dołączono do zestawu **383 zaliczonych testów jednostkowych**.
   [Diagnoza z sześcioma oryginalnymi wpisami dziennika](evidence/diagnostics/stability/README.md).

Konfiguracja: [centered-landing.toml](config/centered-landing.toml).
Mostek sprawdza `LAND_SPD_MS=0.4`, `PSC_ANGLE_MAX=12` i pozostałe oczekiwane parametry FC;
sam ich nie zapisuje. Własny launcher SITL ustawia zgodny parametr w izolowanym
symulatorze. Nie zmieniono detektora, wzoru uszkodzeń ani wymaganego błędu
przyziemienia ≤20 cm. Pozycje ze świata Gazebo służą wyłącznie ocenie lotu.

## Powtórzenie prób

Po [przygotowaniu Gazebo/WSL](simulation/gazebo/SETUP.md) wykonuj poniższe
polecenia kolejno w Ubuntu/WSL, z katalogu `modules/follow`.
Każda komenda uruchamia własny SITL i zapisuje nową sesję w `test-results`.
Usuń `--headless`, aby pokazać okno Gazebo.

```bash
.venv/bin/python tools/run_damaged_landing.py --damage clean --damage-seed 17 --scenario visible --speed 0 --height 30 --duration 180 --headless
.venv/bin/python tools/run_damaged_landing.py --damage worn --damage-seed 17 --scenario visible --speed 0 --height 30 --duration 180 --headless
.venv/bin/python tools/run_damaged_landing.py --damage cut --damage-seed 17 --scenario visible --speed 0 --height 30 --duration 180 --headless
.venv/bin/python tools/run_damaged_landing.py --damage severe --damage-seed 17 --scenario visible --speed 0 --height 30 --duration 180 --headless
.venv/bin/python tools/run_damaged_landing.py --damage worn --damage-seed 17 --scenario visible --speed 1 --height 30 --duration 180 --headless
```

`clean` to kontrola bez uszkodzeń; `worn` dodaje zabrudzenia i wąskie rysy;
`cut` przerywa także obwódkę; `severe` usuwa część narożnika i szerszy pas wzoru.
Seed ustala zabrudzenia, ale nie gwarantuje identycznego przebiegu czasowego
fizyki, renderingu i procesów. Porównanie wymaga raportów z tej samej wersji źródeł.

## Granice rozwiązania

Przejęcie wcześniej i większy zapas FOV nie odtwarzają usuniętych bitów.
W historycznej macierzy 192 obrazów `cut` dał 14/48 odczytów, a `severe` 0/48;
ich zaliczenie nie jest zakładane z góry. Czysty i `worn` dały po 48/48,
co samo w sobie nie potwierdza udanego lotu.

Jeśli kod nigdy nie zostanie przejęty, dron kończy zwykłe RTL — przy błędzie
GPS może wylądować obok planszy. Jeśli przejęty kod zniknie przed końcowym LAND
na ponad 0,5 s, moduł żąda zatrzaśniętego BRAKE. Powrót obrazu go nie odblokowuje.
Po stabilnym końcowym LAND naturalne wyjście dużego kodu z FOV ma ograniczony
budżet czasu; aktualna telemetria, faktyczny kontakt i automatyczne rozbrojenie
pozostają wymagane. Zawis ani zwykłe lądowanie obok nie są PASS lądowania precyzyjnego.
Limit wynosi 5 s zegara FC od ostatniego pomiaru i niezależnie 8 s czasu hosta
od potwierdzonego końcowego LAND. Obejmuje czas na potwierdzenie `ON_GROUND`,
nie zmienia jednak wymagania kontaktu fizycznego przed upływem 2 s od obrazu.

[Eksperyment odzyskiwania cienkich przecięć](evidence/damage-recovery/README.md)
zwiększył liczbę odczytów obrazów z 110/192 do 134/192, lecz pozostaje
**poza sterowaniem lotem**. Nie rozwiązuje odczytu małego uszkodzonego kodu
z około 26 m i nie był podstawą żadnego z raportowanych przyziemień.

Są to próby Gazebo/SITL z pokładem 3×3 m, a nie walidacja sprzętowa ani
lądowanie całego drona na powierzchni 80×80 cm. Kamera wymaga rzeczywistej
kalibracji; prędkość końcową i reakcje autopilota trzeba zweryfikować na danej
platformie. Szczegółowy opis bramek, zegarów i utraty jest w
[CENTERED_LANDING.md](CENTERED_LANDING.md), a historia wyników w
[VALIDATION.md](VALIDATION.md).
