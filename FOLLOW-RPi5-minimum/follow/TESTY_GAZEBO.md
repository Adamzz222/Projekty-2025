# Co zostało sprawdzone w Gazebo

Poniższe wyniki pochodzą z wcześniejszego modułu `modules/follow`, z Gazebo Harmonic i ArduCopter 4.7.1 SITL. Reprezentują zapisane wersje sterowania i scen. Port Raspberry Pi używa wywodzących się z nich kontrolerów oraz nowego przechwytywania CSI i synchronizacji telemetrii. Walidację portu opisuje ostatnia część dokumentu.

## Warunki symulacji

Dron miał dynamikę i kontakt z podłożem w Gazebo. Obraz RGB renderowała kamera. Detektor ArUco odczytywał faktyczne piksele obrazu, a światową pozycję celu wykorzystywał ewaluator błędów. W torze FOLLOW stan własny drona był synchronizowany z czasem symulatora. Zegary rzeczywistego Pi, transmisja CSI i opóźnienia sprzętowe wymagają oddzielnej oceny.

Profil kamery przybliżał Arducam B0429/AR0234 przez model pinhole 1920 × 1200, 30 Hz i poziome FOV 90°. Obraz dostawał szum o odchyleniu 3/255, rozmycie 0,35 px i zasłonę kontrastu 10%. Klatka renderowana jest z jednej pozycji. Model ma ograniczony zakres odwzorowania ekspozycji i przetwarzania sensora. Raspberry Pi GS IMX296 oraz jej obiektyw mają własną kalibrację.

Plansza miała 80 × 80 cm z czarnym kodem 64 × 64 cm, DICT_5X5_1000, ID 0. W lądowaniu kamera patrzyła pionowo w dół. Platforma podpierająca drona miała **3 × 3 m**. Wynik dotyczy dokładności kontaktu względem środka znacznika na takim pokładzie.

## Lądowanie po powrocie RTL

Ostatnią ukończoną serię wykonano 31 października i 3 listopada 2026. Startowe ustawienia obejmowały 30 m wysokości i błąd GPS o 7 m na północ. Kontroler przejmował GUIDED na 3 m, wyrównywał na 1,5 m i wymagał około 2 s stabilności z uwzględnieniem interwału próbkowania. Końcowy LAND miał 0,4 m/s i ograniczenie żądanego pochylenia PSC_ANGLE_MAX=12°.

| Przypadek i identyfikator sesji | Błąd pierwszego kontaktu | Obraz do kontaktu | Wynik |
| --- | --- | --- | --- |
| Czysty kod, postój, `bfd9b6` | 5,082 cm | 1,727 s | Precyzyjne lądowanie PASS i automatyczne rozbrojenie |
| Brud i rysy, postój, `0d6730` | 4,050 cm | 1,717 s | Precyzyjne lądowanie PASS i automatyczne rozbrojenie |
| Brud i rysy, platforma 1 m/s, `802d5d` | 4,463 cm | 1,440 s | Precyzyjne lądowanie PASS i automatyczne rozbrojenie |
| Wymuszona utrata kodu przy wyrównywaniu, `b270b5` | Brak kontaktu | — | Zatrzaśnięty BRAKE zgodny z założeniem |
| Brak kodu przez cały lot, `a42d77` | 7,049 m od planszy na ziemi | — | Zwykłe RTL i automatyczne rozbrojenie zgodne z założeniem |

Seria dała **3/3 lądowań precyzyjnych oraz dwie poprawne reakcje na utratę i brak kodu**. W próbie ruchomej platforma poruszała się 1,000 m/s, a względna prędkość pozioma przy kontakcie wyniosła 0,0269 m/s. Sesja `20261031_064227_centered_visible_c8b878` została przerwana bez końcowego raportu i pozostała niezaliczona.

Przed poprawkami wykonano także nieudane próby. Seria uszkodzonych wydruków z 24–25 października dała 0/5 lądowań precyzyjnych. Późniejsze serie dały 2/3 przed domknięciem warunków detekcji kontaktu i ewaluacji świeżości. To historia strojenia, którą należy zachować przy ocenie powtarzalności.

## FOLLOW samochodu

W zapisanym 180-sekundowym fragmencie `20261017_003947_gazebo_9058e9` auto jechało do przodu i cofało, zmieniało prędkość, hamowało oraz pokonywało płynne łuki. Dron miał zadane 30 m wysokości i punkt 6 m za przodem auta. Kamera była skierowana 15° do przodu od pionu.

| Pomiar | Wynik |
| --- | --- |
| Szczyt prędkości do przodu / wstecz | 39,22 / 39,45 km/h |
| Maksymalny błąd względem zadanego punktu FOLLOW | 6,58 m |
| Wysokość względna FC | 29,74–29,88 m |
| Najmniejszy zapas do granicy w tym fragmencie | 38,17 m |
| Maksymalny wiek obrazu z przetwarzaniem | 196 ms |
| Klatki TRACKING / MARKER_LOST | 3722 / 44 |

Pełny zapis tej sesji obejmował 4201,88 s, około 70 min, i uzyskał PASS automatycznej oceny. Zachowano tryb FOLLOW oraz świeże próbki fizyki. Maksymalny błąd wynosił 6,58 m, a najmniejszy zapas do granicy 36,91 m. Promień bazowy łuków auta miał 62,4–67,6 m, a rozpędzanie i hamowanie trwało zwykle 9–11 s. Wyniki odnoszą się do tych manewrów.

Osobny test granicy `20261017_001030_gazebo_983549` trwał 25 s. Przy granicy N=22 m moduł zatrzasnął LOITER w 3,37 s. Auto opuściło obszar, dron został, najmniejszy zapas wynosił 9,96 m, końcowa prędkość 0,00 m/s.

Historyczny test ostrego hamowania z wejściem syntetycznym do samego ArduCopter SITL, przy celu 10 m/s i odstępie 2 m, był FAIL. Dron wyprzedził cel o 5,615 m. Profil z odstępem 10 m przeszedł osobną próbę z najmniejszym odstępem 2,81 m. Te wyniki dotyczą tamtych profili i sposobu podawania celu.

## Odczyt uszkodzonego kodu

Test obrazów obejmował 192 klatki, po 48 dla czterech poziomów uszkodzeń. Czysty kod dał 48/48 odczytów, zabrudzenia i cienkie rysy 48/48, przecięcie obrysu 14/48, a ciężkie uszkodzenie 0/48.

Osobny eksperyment odzyskiwania cienkich przecięć podniósł wynik przecięcia do 38/48, łącznie 134/192. Ten eksperyment pozostał poza sterowaniem lotem. Nie jest częścią detektora w dostarczonym porcie Pi. Test odczytu mierzy skuteczność pojedynczych klatek, a lot wymaga również ciągłości i wystarczającej dokładności.

## Gdzie znaleźć pierwotne wyniki

Pełne archiwum `Gepard-follow-module.zip` zawiera w `modules/follow` dokumenty `VALIDATION.md`, `IMPROVED_LANDING.md`, `AR0234.md` i galerie `evidence/improved-landing/index.html` oraz `evidence/ar0234/`. Pliki sesji mają oryginalne wyniki i sumy źródeł.

Pełne nowe paczki projektowe zawierają kompaktowe kopie raportów w `evidence/gazebo/`. Są to zachowane raporty historyczne. Pole `result_dir` wewnątrz nich wskazuje katalog, w którym powstała próba. W wariancie minimum zakres i wyniki są podane w niniejszym dokumencie.

Powtarzanie dawnych prób wymaga środowiska Gazebo oraz narzędzi z pełnego wcześniejszego modułu. Z jego katalogu, po wykonaniu `simulation/gazebo/SETUP.md`, przykład próby ruchomej wygląda tak.

```bash
.venv/bin/python tools/run_damaged_landing.py --damage worn --damage-seed 17 --scenario visible --speed 1 --height 30 --duration 180 --headless
```

Ta komenda uruchamia scenariusz wcześniejszego modułu. Sprawdzenie nowego przechwytywania Pi wymaga rzeczywistych ujęć lub osobnego źródła klatek imitującego jego interfejs.

## Co sprawdzono dla portu Raspberry Pi

Rdzeń i procesy Pi przeszły 224 testy bez pominięć na Linux x86_64 w WSL. Są wśród nich klatki syntetyczne, geometria przy 30 m i kamerze pochylonej, poprawność kierunku nadruku, odrzucanie starych klatek, kadrowanie sensora oraz oba rzeczywiste procesy mostka w dry-run z UDP. Testy stanów sterowania i strefy pracy działają bez fizycznego drona.

Osobna próba z rozbrojonym ArduCopter 4.7.1 SITL sprawdziła odbiornik telemetrii portu Pi. Uzyskał 30/30 pozycji interpolowanych na czas ekspozycji oraz 42/42 odpowiedzi TIMESYNC w limicie 30 ms. Mediana odpowiedzi wyniosła 3,08 ms, a próbki pozycji i postawy miały odstęp 50 ms. Ta próba używała samego SITL i zegara hosta.

Na rzeczywistym urządzeniu pozostają instalacja ARM64, kamera CSI, czas przetwarzania, optyka, ekspozycja i zachowanie w locie. Odczyt 30 kl./s z konfiguracji kamery określa żądaną częstotliwość. Efektywną częstotliwość poprawnych pomiarów trzeba zmierzyć. [Parametry i plan strojenia](KALIBRACJA.md)
