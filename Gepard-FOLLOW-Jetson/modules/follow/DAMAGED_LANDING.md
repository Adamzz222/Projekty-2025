> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Uszkodzony wydruk ArUco — próby odporności

Ten dokument zachowuje serię 24–25.10 i jej pierwotne wyniki.
[Późniejsze poprawki podejścia i bieżący stan prób](IMPROVED_LANDING.md)
mają osobne wersje źródeł i wyniki. Poniższych pięciu FAIL nie zastępuje się
nowszymi udanymi lotami. [Eksperyment odzyskiwania cienkich przecięć](evidence/damage-recovery/README.md)
poprawił odczyt pojedynczych obrazów, ale nie jest podłączony do sterowania lotem.
Stan 06.11: [bieżąca seria poprawionego podejścia — archiwum](evidence/ARCHIWUM.md#plik-fee12ede36ca5d46)
ma 3/3 ukończonych lądowań precyzyjnych PASS dla czystego kodu i profilu
`worn`, także przy 1 m/s. Nie rozszerza to wyników na profile `cut` i `severe`.

Dodano brud, rysy i przecięcia jako stałe elementy planszy w Gazebo.
Plansza nadal ma 80×80 cm, a pojedynczy kod ID 0 ma bok 64 cm.
Detektor, jego progi, kamera, regulator i kryteria lądowania są takie same
jak w poprzednich próbach centrowania. Uszkodzenia poruszają się razem
z pokładem; nie są nakładką dopasowaną do wykrytego kodu.

[Galeria lotów — archiwum](evidence/ARCHIWUM.md#plik-09b98fe33d703216) ·
[Macierz odczytu obrazów — archiwum](evidence/ARCHIWUM.md#plik-9a748addfe1d41e3)

**Wynik tej historycznej serii: 0/5 zaliczonych lądowań precyzyjnych.**
Seria obejmuje również nową próbę kontrolną z czystą planszą.
Wcześniejsze cztery PASS z [bazowej galerii — archiwum](evidence/ARCHIWUM.md#plik-0febc5e1603c2d7a)
pozostają prawdziwymi wynikami tamtych przebiegów, ale nie dowodzą
powtarzalności podejścia ani odporności na uszkodzenia wydruku.
Zatrzymanie w BRAKE i zwykłe lądowanie obok planszy nie zostały przepisane
na PASS lądowania precyzyjnego.

## Warianty wydruku

| Profil | Zmiana powierzchni |
|---|---|
| `clean` | Niezmieniony nadruk, kontrola porównawcza. |
| `worn` | 20 brązowych plamek 4–18 mm, dwie plamy na marginesie i jasne rysy szerokości 4 oraz 6 mm przez wnętrze wzoru. |
| `cut` | Jak wyżej, dodatkowo przecięcie szerokości 12 mm przez obwódkę oraz ukośne uszkodzenie 18 mm. |
| `severe` | Jak wyżej, dodatkowo uszkodzony narożnik 19×19 cm i pas szerokości 7 cm. |

Seed 17 określa stałe położenia plamek. Te same figury tworzą wzorzec PNG
i powierzchnię w scenie 3D. Nie dodają kolizji, masy ani danych celu do sterowania.
To syntetyczne warianty, nie statystyczna charakterystyka rzeczywistych zabrudzeń.

## Odczyt pojedynczych obrazów

192 obrazy: cztery wydruki × sześć wysokości optyki × osiem geometrii.
Uwzględniono przesunięcie w kadrze, przechył do 5°, obrót planszy, ten sam
szum 3 DN, rozmycie 0,35 px i zasłonę kontrastu 10% co w profilu lądowania.
Detektor dostaje wyłącznie RGB i znaczniki czasu. Idealna pozycja służy
do utworzenia obrazu i oceny błędu, nie do estymacji celu.

| Wydruk | 30 m | 20 m | 10, 5, 2 i 1 m łącznie |
|---|---:|---:|---:|
| Czysty | 8/8 | 8/8 | 32/32 |
| Brud i rysy | 8/8 | 8/8 | 32/32 |
| Przecięty | 8/8 | 6/8 | 0/32 |
| Silnie uszkodzony | 0/8 | 0/8 | 0/32 |

Łącznie 110 odczytów i 82 odrzucenia. Nie odnotowano błędnego ID,
również w wewnętrznych próbach dekodowania. Przecięcie może ginąć w małej
rozdzielczości z daleka, a z bliska rozdzielać obwódkę i uniemożliwiać odczyt.
Wynik 48/48 obrazów `worn` nie oznacza 48 udanych lądowań.

## Pełne loty Gazebo/SITL

Wszystkie loty wykonano z wysokości 30 m, z pionową kamerą i stałym błędem
GPS +7 m. Użyto niezmienionych kryteriów: centrowanie, stabilność, fizyczny
kontakt podwozia z pokładem, błąd ≤20 cm i automatyczne rozbrojenie.
Identyfikatory poniżej oznaczają zapisy z 24.10.2026; zestaw opracowano 25.10.2026.

| Wydruk / ruch | Sesja | Zaobserwowany wynik |
|---|---|---|
| Czysty / 0 m/s | `20261024_221152_centered_visible_506670` | RTL→LAND→GUIDED→BRAKE, bez kontaktu z pokładem; FAIL. |
| Brud i rysy / 0 m/s | `20261024_220744_centered_visible_ad3b9e` | RTL→LAND→GUIDED→BRAKE, bez kontaktu; FAIL. Końcowa utrata nastąpiła po wyjściu dolnej krawędzi kodu z kadru. |
| Brud i rysy / 1 m/s | `20261024_221946_centered_visible_2904c6` | RTL→LAND→BRAKE, bez kontaktu; platforma odjechała po zatrzymaniu drona; FAIL. |
| Przecięty / 0 m/s | `20261024_221451_centered_visible_cc4010` | Początkowe odczyty, potem RTL→LAND→BRAKE wysoko nad planszą, bez kontaktu; FAIL. |
| Silnie uszkodzony / 0 m/s | `20261024_221705_centered_visible_2c0944` | Zero opublikowanych odczytów, wyłącznie RTL, kontakt podwozia z ziemią i automatyczne rozbrojenie około 7,04 m od planszy; FAIL lądowania precyzyjnego. |

Nowa próba czysta również nie dolądowała. Dlatego nie przypisujemy wszystkich
niepowodzeń brudowi: do dalszego dopracowania pozostaje utrzymanie kodu w polu
widzenia i powtarzalność przejścia do końcowego podejścia. Dane surowe,
nagrania i każdy niezaliczony warunek są zachowane w galerii.

Przyczyna czystej próby jest konkretna: kod obrócony około 45° wypełnił
pionowy kadr przy odległości optyki około 0,74 m, zanim osiągnięto stały próg
COMMIT 0,65 m. Ostatni pomiar miał margines 0,50%; potem detektor odrzucił
pozę i stracił kod. To wskazuje potrzebę uwzględnienia obrotu i pełnego
obrysu kodu przy wyznaczaniu końcowego odcinka. Nie zmieniano tego progu
w trakcie testów. [Klatki i szczegóły diagnozy](evidence/damaged-landing/diagnostics/README.md).

## Uruchomienie

Po standardowym [przygotowaniu Gazebo/WSL](simulation/gazebo/SETUP.md),
z katalogu modułu:

```powershell
.\simulation\gazebo\run-damaged-landing.cmd -Damage worn
.\simulation\gazebo\run-damaged-landing.cmd -Damage worn -Speed 1
.\simulation\gazebo\run-damaged-landing.cmd -Damage cut
.\simulation\gazebo\run-damaged-landing.cmd -Damage severe
.\simulation\gazebo\run-damaged-landing.cmd -Damage clean
```

`-DamageSeed 18` zmienia rozmieszczenie drobnych plam; geometria głównych
przecięć pozostaje stała. `-Headless` wyłącza okno, zachowując zapis kamery.
Niezerowy kod wyjścia próby oznacza niezaliczone kryteria lub błąd uruchomienia;
szczegóły są w `result.json`. Wrapper uruchamia wyłącznie własny SITL.

Test obrazów w WSL:

```bash
.venv/bin/python tools/benchmark_landing_damage.py
```

Nowe narzędzia znajdują się wewnątrz modułu. Pierwotne pliki Geparda,
sterowanie FOLLOW, istniejący detektor i wcześniejsze raporty pozostają bez zmian.
