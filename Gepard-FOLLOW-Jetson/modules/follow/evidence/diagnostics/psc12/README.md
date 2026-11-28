# PSC 12 stopni: pozostał wyścig końcowego timeoutu z detektorem FC

Oryginalna próba `20261029_111720_centered_visible_599c5a` pozostaje FAIL. Kontakt fizyczny nastąpił z błędem 4,34 cm, lecz mostek zdążył przełączyć LAND w BRAKE przed potwierdzeniem lądowania przez autopilota. Nie dokonano tutaj zmian sterownika ani kolejnego lotu.

BIN potwierdza `PSC_ANGLE_MAX=12`, `ATC_ANGLE_MAX=20`, `LAND_SPD_MS=0.4`. Maksymalny zadany przechył po kontakcie wyniósł 12,00052 stopnia. LDET nie ustawił flagi dużego kąta. Poprzednia blokada przy żądaniu ponad 15 stopni została usunięta.

| Zdarzenie | Czas FC / symulacji | Od kontaktu |
| --- | ---: | ---: |
| Kontakt z pokładem | 169,471000 s | 0 s |
| Silniki osiągają dolny limit; LDET Count=1 | 171,174862 s | 1,703862 s |
| Mostek żąda BRAKE, wiek ostatniej wizji 4,05 s | 172,104000 s | 2,633000 s |
| FC zmienia LAND na BRAKE | 172,106706 s | 2,635706 s |
| LDET potwierdza LANDED | 172,174694 s | 2,703694 s |
| Mostek odbiera ON_GROUND, pozostaje w HOLD | 172,404000 s | 2,933000 s |

Ostatni LDET przed początkiem licznika miał Flags=1264: wszystkie wymagane warunki poza `MOTOR_AT_LOWER_LIMIT`. Następna zmiana Flags=1776 dodaje ten warunek i rozpoczyna licznik. Po pełnej sekundzie bez resetu FC ustawia LANDED (Flags=1779); największa zapisana próbka licznika wynosi 393, ponieważ LDET loguje najwyżej 50 Hz przy pętli 400 Hz. CTUN.ThO spada do zera około 1,76 s po kontakcie.

BRAKE wchodzi 67,988 ms przed LANDED. FC potwierdza lądowanie 4,120694 s po ostatniej wizji zapisanej przez mostek, a telemetria ON_GROUND dociera przy wieku 4,35 s. W tej próbie ograniczone wydłużenie końcowego budżetu z 4 do 5 s ma uzasadnienie w logu. To nie dowodzi jeszcze automatycznego rozbrojenia przy dłuższym budżecie: konieczna jest nowa próba, w której FC kończy LAND bez przejścia w BRAKE. Należy zachować kontrolę świeżości telemetrii i niezależny limit czasu hosta.

`summary.json` zawiera parametry, dokładne czasy i SHA-256 źródłowego BIN oraz result.json. `inspect_bin.py` zapisuje wybrane rekordy, a `summarize.py` odtwarza powyższe wyliczenia. Parametry interpretowane zgodnie ze źródłem ArduCopter 4.7.1: [detektor lądowania](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/ArduCopter/land_detector.cpp) i [definicja flag LDET](https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.1/ArduCopter/Copter.h).
