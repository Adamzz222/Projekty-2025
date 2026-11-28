> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Niedokończona próba ruchomej planszy — diagnoza 03.11.2026

Próba `20261031_064227_centered_visible_c8b878` **nie jest zaliczona**.
Nie powstał końcowy `result.json`; zapis urywa się przy uzbrojonym dronie
w potwierdzonym BRAKE. Poniższa analiza opisuje dostępny fragment lotu.
Nie dopisuje końcowego wyniku, kontaktu ani rozbrojenia i nie zastępuje
nowej pełnej próby. Przyczyny przerwania procesu lub zapisu nie da się
ustalić z zachowanych danych.

Pierwsze żądanie BRAKE znajduje się w wierszu **2480** dziennika
`logs/landing_1793425436217264910.jsonl`. Powód zapisany przez sterownik
to nieświeża telemetria końcowego podejścia: attitude, velocity lub
landed-state. Ostatni znacznik ATTITUDE pozostał równy 190711 ms od
wiersza 2476. W chwili przerwania obraz miał 0,3094 s, a informacja
landed-state 0,3600 s. Ta druga była jeszcze poniżej limitu 0,5 s;
warunek świeżości attitude/velocity wynosi 0,25 s. Dziennik nie zapisuje
osobnych `attitude_ns` i `position_ns`, więc nie rozstrzyga, który z tych
dwóch pomiarów był przeterminowany.

Nie był to timeout końcowego LAND ani powód „zgubiony znacznik”.
Końcowy COMMIT nie został jeszcze uruchomiony. Ostatni użyty obraz miał
cały kod w kadrze, z marginesem **22,2%**. Z pomiaru wizyjnego wynikało
około **1,002 m** od kamery do planszy i około 2,8 cm przesunięcia XY.
Te wartości opisują ostatni pomiar, nie aktualną pozycję po wygaśnięciu
jego świeżości. Po żądaniu BRAKE nie wysyłano kolejnej prędkości GUIDED;
autopilot potwierdził BRAKE w wierszu 2482.

Ostatni wpis dziennika jest 4,717 s po żądaniu zatrzymania: stan HOLD,
tryb FC 17, `armed=true`, stan lądowania IN_AIR. Późniejszy powrót danych
nie wznowił zejścia. Plansza odjechała i kamera zgłaszała brak kodu;
to zdarzenie nastąpiło po zadziałaniu ochrony telemetrycznej.

[Podsumowanie i SHA-256 oryginalnych plików](summary.json) zawiera dokładne
czasy. [Wyciąg oryginalnego dziennika — archiwum](../../ARCHIWUM.md#plik-0ee01c1e8207569c) zachowuje
wiersze 2474–2484 bez zmiany ich treści. Oryginalne pliki sesji nie zostały
zmodyfikowane. Ta próba pokazuje ograniczenie przy przerwie w dopływie
danych; nie potwierdza ukończonego lądowania na ruchomej planszy.
