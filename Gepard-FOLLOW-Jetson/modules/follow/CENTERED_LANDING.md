> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Lądowanie po wycentrowaniu ArUco

**Stan walidacji 06.11:** [poprawione podejście](IMPROVED_LANDING.md)
przejmuje GUIDED na 3 m, dopasowuje końcowy próg LAND do obrysu kodu
(0,65–0,9 m) i używa natywnego zniżania 0,4 m/s. Wyrównanie na 1,5 m
i 2 s stabilności pozostają. Profil wymaga `PSC_ANGLE_MAX=12` i końcowego
budżetu 5 s czasu FC. Po poprawce ewaluatora świeżości obrazu przeszły
383 testy jednostkowe i pięć ukończonych prób: 3/3 lądowań precyzyjnych,
osobno 2/2 reakcji na utratę i brak kodu. Błędy kontaktu wynoszą 5,1 cm
dla czystego nieruchomego kodu, 4,0 cm dla zabrudzonego nieruchomego oraz
4,5 cm dla zabrudzonej platformy jadącej 1 m/s; wszystkie z rozbrojeniem.
[Bieżąca galeria — archiwum](evidence/ARCHIWUM.md#plik-fee12ede36ca5d46) zawiera raporty i nagrania.
Sesja `c8b878` pozostaje przerwana bez końcowego raportu. Poprawka ewaluatora
nie zmieniała sterowania. Są to próby Gazebo/SITL na pokładzie 3×3 m,
bez potwierdzenia działania na rzeczywistym dronie.
Nie przepisano wyników starszych lotów, w tym FAIL czystej kontroli `07a0a6`
i próby `599c5a`, w której wcześniejszy budżet 4 s przerwał LAND przed
potwierdzeniem FC.

Uzupełnienie 25.10: [seria uszkodzonych wydruków i nowa kontrola czysta](DAMAGED_LANDING.md)
ujawniły niepowtarzalność końcowego podejścia — 0/5 zaliczonych nowych lądowań.
Poniższe wyniki PASS opisują konkretne wcześniejsze loty, nie wszystkie starty.

Nowy profil najpierw ustawia kod w środku obrazu i uspokaja ruch drona około
1,5 m nad planszą. Dopiero po utrzymaniu tych warunków przez 2 s rozpoczyna
końcowe zniżanie. Pozostaje jedna plansza 80×80 cm z kodem ID 0 o boku 64 cm,
bez małego znacznika. Końcowy niski zawis z poprzedniego wariantu nie jest
zaliczeniem tej próby: wymagane jest rzeczywiste przyziemienie.

**Historyczny stan walidacji: przyziemienia Gazebo/SITL PASS (24.10.2026):
4,6 cm błędu na nieruchomej platformie oraz 5,7 cm przy ruchu 1 m/s.
W obu próbach automatyczne rozbrojenie.**
Utrata obrazu podczas centrowania i całkowity brak kodu również mają PASS.
Pełny zestaw obejmuje cztery próby oraz 362 testy jednostkowe.
[Nagranie oraz pomiary — archiwum](evidence/ARCHIWUM.md#plik-0febc5e1603c2d7a).
Wyniki i nagrania w `evidence/rtl-landing/` pochodzą
z 22 października i dokumentują poprzednią politykę zatrzymania po utracie.
Nie potwierdzają działania nowego profilu. Aktualny stan prób jest w
[VALIDATION.md](VALIDATION.md).

## Przebieg

| Etap | Działanie |
|---|---|
| RTL, kod jeszcze niewykryty | Zwykły powrót i zniżanie autopilota. Bez wykrycia przez cały lot pozostaje zwykłe lądowanie. |
| Pierwszy świeży pomiar, cały kod w środkowych 50% kadru | Publikacja `LANDING_TARGET`, żądanie LAND i oczekiwanie na potwierdzenie FC. |
| Około 3 m wysokości środka drona nad planszą | Przejście LAND→GUIDED, następnie ustawianie kodu w centrum obrazu na około 1,5 m. Zniżanie do tej wysokości wymaga stabilnych warunków poziomych. |
| Kod wycentrowany, mały ruch i przechyły przez 2 s | Rozpoczęcie zniżania z prędkością 0,25 m/s, z bieżącą korektą poziomą. |
| Kod lub ruch wychodzi poza bramki stabilności | Wstrzymanie zniżania i ponowne wycentrowanie na aktualnej wysokości. |
| Próg 0,65–0,9 m od kamery do planszy, wyliczony z obrysu kodu | Przy całym świeżym kodzie i co najmniej 0,5 s stabilnych warunków poziomych żądanie końcowego LAND, z zapasem na naturalne wyjście narożników poza kadr. |
| Końcowy LAND | Autopilot schodzi z zadaną prędkością 0,4 m/s i wykrywa kontakt. Brak całego kodu jest dopuszczony przez ograniczony czas, opisany poniżej. |
| Operator wybiera inny tryb | Moduł oddaje sterowanie; nie przywraca samoczynnie podejścia. |

Wysokość 1,5 m dotyczy środka kadłuba względem płaszczyzny planszy,
a nie GPS ani prześwitu podwozia. Próg 0,65–0,9 m dotyczy kamery. Rozróżnienie
jest potrzebne, ponieważ kamera jest 15 cm poniżej środka drona.

Bramki przed zniżaniem wymagają jednocześnie:

- środka kodu najwyżej 4% szerokości i wysokości obrazu od środka kadru;
- błędu poziomego środka drona względem planszy najwyżej 8 cm;
- względnej prędkości poziomej najwyżej 0,10 m/s;
- przechyłów roll/pitch najwyżej 4° i prędkości kątowych najwyżej 3°/s;
- względnej prędkości pionowej najwyżej 0,08 m/s;
- wysokości w granicach ±8 cm od zadanej wysokości wyrównania.

Sterownik wymaga pełnych 2 s na swoim liczniku. Ocena lotu sprawdza również
ciąg niezależnych ekspozycji kamery; dopuszcza rozpiętość od 1,95 s,
czyli tolerancję jednego interwału do 50 ms na początku zapisu dziennika.
Dlatego wartość około 1,996 s w kolumnie obserwowanego czasu nie oznacza
skrócenia nastawy kontrolera. Sama wartość licznika bez zgodnych pomiarów
nie zalicza stabilności. Nieświeży obraz przerywa ten ciąg.

Ruch platformy jest szacowany z kolejnych pomiarów obrazu oraz telemetrii
własnego ruchu drona. Dane pozycji pokładu z fizyki Gazebo służą wyłącznie
do oceny próby. Znormalizowane położenie kodu pochodzi z tej samej ekspozycji
co pomiar PnP. Stara klatka nie jest podawana jako nowy pomiar.

Opcjonalne `sample_time_ns` niesie czas ekspozycji sensora do obliczania
prędkości. W Gazebo jest to czas symulacji, dzięki czemu wolniejszy rendering
nie zmienia jednostek ruchu platformy. `capture_mono_ns` nadal służy wyłącznie
do kontroli wieku i timeoutów na wspólnym hoście. Zegar sensora musi rosnąć
i nie może pojawiać się ani znikać w trakcie jednej sesji.

## Utrata obrazu i końcowy odcinek

Przed żądaniem końcowego LAND utrata pomiaru przez ponad 0,5 s
nadal powoduje żądanie BRAKE. Powrót obrazu nie odblokowuje tego zawisu.
Brak aktualnej telemetrii lub utrata zweryfikowanych parametrów również
przerywa sterowanie terminalne. Samo chwilowe rozkołysanie przy nadal
widocznym kodzie powoduje ponowne wyrównanie, a nie zatrzaśnięty BRAKE.

Wyjątek dotyczy wyłącznie rozpoczętego z niska, wycentrowanego końcowego LAND.
Jedyny duży kod może wtedy naturalnie przestać mieścić się w kadrze.
Profil dopuszcza najwyżej **5 s czasu FC od ostatniego opublikowanego pomiaru**
i najwyżej **8 s czasu hosta od potwierdzenia końcowego LAND** bez zgłoszonego
przez FC kontaktu. Czas FC pochodzi ze zwalidowanego `ATTITUDE.time_boot_ms`,
z obsługą zawinięcia licznika. To pozwala odmierzać końcowy ruch w czasie fizyki
także wtedy, gdy symulator renderuje wolniej niż w czasie rzeczywistym.
Świeżość telemetrii i wcześniejsza utrata obrazu nadal używają zegara hosta;
zatrzymany strumień FC nie przedłuża podejścia.
Przekroczenie limitu żąda BRAKE; nie zalicza lądowania na podstawie czasu.
Moduł uznaje `LANDED` dopiero po świeżym `ON_GROUND` z FC, po wcześniejszym
stanie lotu. Ocena symulatora wymaga dodatkowo rzeczywistego kontaktu nóg
z pokładem i automatycznego rozbrojenia.

Budżet obejmuje ustalenie ciągu i potwierdzenie kontaktu przez FC. W próbie
`599c5a` telemetria `ON_GROUND` dotarła 4,35 s po ostatnim obrazie, po
wcześniejszym kontakcie fizycznym; [log zachowuje niezaliczony wynik](evidence/diagnostics/psc12/README.md).
Ocena lądowania nadal wymaga mniej niż 2 s od ostatniego rzeczywiście
użytego obrazu do fizycznego kontaktu. Pięć sekund nie zastępuje tej bramki.

Profil wymaga `PLND_OPTIONS=5`, `PLND_STRICT=0`, `LAND_SPD_MS=0.4`,
`PSC_ANGLE_MAX=12` i `GUID_TIMEOUT=0.5`. Limit 12° dotyczy regulatora pozycji
FC, również w innych używających go trybach. Nie zmienia ogólnego limitu
`ATC_ANGLE_MAX`. Oczekiwania zapisano w
[centered-landing.toml](config/centered-landing.toml). Mostek odczytuje
i sprawdza te parametry; nie zapisuje ich do FC. W GUIDED nadaje wyłącznie
prędkości LOCAL_NED, najwyżej 20 razy na sekundę, z limitem poziomym
1,5 m/s i pionowym 0,4 m/s. Nie wysyła pozycji GPS celu do tego regulatora.

`PLND_STRICT=0` zachowuje zwykłe lądowanie przy niewykrytym kodzie.
Przerwanie po utracie zależy od działającego procesu nadzorcy oraz łącza
MAVLink. Ten profil nie jest niezależnym zabezpieczeniem FC przed awarią
komputera pokładowego. Nadal wymaga kalibracji i adaptera rzeczywistej kamery
przed próbami sprzętowymi.

## Kamera i scena

Lądowanie ma własny profil
[centered-landing-vision.toml](config/centered-landing-vision.toml):
1920×1200, 30 Hz, nominalnie 90° poziomego pola widzenia i kamera pionowo
w dół przy poziomym kadłubie. Mocowanie względem kadłuba to
`[0.0, 0.0, 0.15] m` w osiach przód/prawo/dół. Kamera jest pod środkiem
drona; nie ma wcześniejszego przesunięcia o 20 cm w przód. Dzięki temu
centrowanie obrazu i centrowanie drona nad kodem mają ten sam cel.
Kamera pozostaje sztywno zamocowana, bez idealnego gimbala.

Profil przybliża Arducam B0429/AR0234 jako kamerę otworkową po rektyfikacji.
Nie jest kalibracją konkretnego obiektywu ani emulacją RAW10/ISP Jetsona.
Przed detekcją stosowane są syntetyczny szum 3 poziomy, rozmycie sigma 0,35 px
i zasłona kontrastu 10%. Nie jest to pomiar jakości prawdziwej kamery.

Scena używa ArduCopter 4.7.1 z EKF3 oraz Gazebo Harmonic. Start odbywa się
domyślnie na 30 m. GPS ma stały błąd +7 m na północ; nie jest to test utraty
fixu ani gwałtownych przeskoków pozycji. Kod jest na środku pokładu **3×3 m**,
którego powierzchnia leży 1 m nad ziemią. Plansza drukowana ma 80×80 cm,
ale powierzchnia podparcia drona jest większa. Pokład może stać albo jechać
na wschód do 1 m/s, z płynnym rozpędzeniem. Nie modeluje zawieszenia auta,
jego kołysania ani deformacji podłoża.

Zmiany montażu i regulatora dotyczą wyłącznie lądowania. Profil FOLLOW,
jego kamera 15° od pionu, YOLO oraz oryginalne pliki Geparda pozostają osobne.

## Uruchomienie

Po przygotowaniu [Gazebo/WSL](simulation/gazebo/SETUP.md), z katalogu modułu:

```powershell
# Nieruchoma plansza, podejście z centrowaniem.
.\simulation\gazebo\run-landing.cmd

# Pokład jedzie 1 m/s.
.\simulation\gazebo\run-landing-moving.cmd

# Inne scenariusze.
.\simulation\gazebo\run-landing.cmd -Scenario late
.\simulation\gazebo\run-landing.cmd -Scenario lost
.\simulation\gazebo\run-landing.cmd -Scenario terminal-loss
.\simulation\gazebo\run-landing.cmd -Scenario absent
```

`late` odsłania obraz po 20 s od wejścia w RTL. `lost` zasłania kamerę
na 8 s, od 6 s po pierwszym potwierdzeniu LAND. `terminal-loss` robi to
na 8 s, od 0,5 s po potwierdzeniu GUIDED, przed końcowym LAND. Te scenariusze
modyfikują klatki przed detektorem. `absent` usuwa wydruk z pokładu przez
cały lot, zachowując pozostałą scenę.

Odpowiednik Linux/WSL oraz jawne odtworzenie starszej polityki:

```bash
.venv/bin/python tools/run_centered_landing.py --scenario visible
.venv/bin/python tools/run_centered_landing.py --scenario terminal-loss --headless
.venv/bin/python tools/run_centered_landing.py --scenario visible --speed 1

# Historyczny wariant RTL z zawisem po utracie dużego kodu.
.venv/bin/python tools/run_rtl_landing.py --scenario visible
```

Launcher uzbraja i uruchamia wyłącznie własny proces SITL. `landing_main.py`
jest osobnym mostkiem: sam nie uzbraja, nie startuje ani nie włącza RTL.
Jego nowy profil sprawdzisz bez połączenia z FC:

```bash
.venv/bin/python landing_main.py --config config/centered-landing.toml --check
```

Próby zapisują konfigurację, hashe źródeł, klatki, film kamery, pomiary fizyki,
telemetrię i dziennik decyzji do `test-results/*_centered_*`. Udana próba
`visible` lub `late` wymaga sekwencji RTL→LAND→GUIDED→LAND, udokumentowanych
bramek stabilności, rzeczywistego kontaktu nóg z pokładem, błędu przyziemienia
do 20 cm oraz automatycznego rozbrojenia. Próby utraty mają osobne kryteria
zawisu. Sam końcowy tryb LAND, zatrzymanie na niskiej wysokości lub upływ
czasu nie wystarczają do zaliczenia lądowania.
