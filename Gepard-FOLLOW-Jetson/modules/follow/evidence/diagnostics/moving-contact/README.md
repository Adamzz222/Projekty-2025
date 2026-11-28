# Dlaczego kontakt z ruchomą planszą nie zakończył lądowania

W locie `20261026_010443_centered_visible_ff85fa` problemem nie był zbyt krótki czas na kontakt. Podwozie dotknęło planszy z błędem 4,39 cm, 1,38 s po ostatnim użytym obrazie. Cała próba pozostaje FAIL: autopilot nie potwierdził lądowania i nie rozbroił silników.

Surowy dziennik `logs/00000001.BIN` pokazuje, że po kontakcie ciąg spadł do minimum, prędkość pionowa była bliska zeru i detektor LDET zaczął naliczać stabilny kontakt. Po utracie celu przez natywny PrecLand autopilot próbował wyhamować ruch względem ziemi, podczas gdy pokład nadal niósł drona. Zadany pitch przekroczył 15°, chociaż fizyczny pitch pozostawał około 0,07°. LDET wyzerował licznik. Zwiększenie czasu oczekiwania nie usuwa tej blokady.

Źródło ArduCopter 4.7.1 potwierdza próg 15° zadanego przechyłu. Ważna uwaga: w tej wersji `LARGE_ANGLE_ERROR` i `LARGE_ANGLE_REQUEST` współdzielą bit 256 w LDET. Sam bit nie rozstrzyga przyczyny; tutaj rozstrzyga ją także ATT: błąd kąta jest poniżej progu 30°, a żądanie przekracza 15°.

W starszym udanym locie `20261024_150616_centered_visible_b34f83` licznik LDET zdążył osiągnąć wymagane 1 s przed takim konfliktem. To wyjaśnia brak powtarzalności bez zmiany kryteriów zaliczenia.

Minimalny kierunek do sprawdzenia: skonfigurowany limit pozycyjnego sterowania `PSC_ANGLE_MAX=12` stopni. Natywny LAND korzysta z AC_PosControl, który ogranicza wektor przyspieszenia XY tym parametrem przed wyznaczeniem wektora ciągu. Limit ma zapas względem 15°, nie znosi pozostałych bramek detektora i nie wytwarza kontaktu ani obserwacji. Obejmuje także inne tryby automatycznej kontroli pozycji, więc musi być jawnie udokumentowany i weryfikowany jako konfiguracja FC. Sam mostek nie powinien zapisywać parametru. Wymaga odrębnej próby SITL; ten raport nie twierdzi, że poprawka już przeszła.

`moving-contact-diagnosis.png` porównuje oryginalne logi obu lotów. `summary.json` podaje dokładne czasy, parametry i SHA-256 BIN/raportów. Skrypty `inspect_bin.py` i `summarize.py` odtwarzają analizę. Czas na wykresie jest liczony względem kontaktu z raportu fizyki; próbki FC są prezentowane w jego zegarze boot/symulacji.

Źródła: [land_detector.cpp](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/ArduCopter/land_detector.cpp), [definicja flag](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/ArduCopter/Copter.h), [natywny LAND](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/ArduCopter/mode.cpp), [AC_PosControl](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/libraries/AC_AttitudeControl/AC_PosControl.cpp).
