> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Co przerwało podejście

To analiza zakończonych prób, nie zmiana ich wyniku. Klatki pochodzą
z rzeczywistych nagrań Gazebo; zawierają HUD narysowany po detekcji.
Dokładne marginesy pochodzą z CSV, także tam, gdzie HUD zasłania górę obrazu.

## Czysta kontrola

Kod obrócony około 45° wypełnia pionowe pole widzenia wcześniej niż kod
równoległy do kadru. Przy około 0,74 m od optyki ostatni poprawny pomiar
miał 0,50% marginesu; następnie odrzucono pozę i utracono kod. Stały próg
COMMIT 0,65 m nie został osiągnięty. BRAKE potwierdzono po 58,621 s od RTL.

[Ostatnia klatka przed utratą — archiwum](../../ARCHIWUM.md#plik-f8b34a7186c0bb8b) ·
[Klatka po utracie — archiwum](../../ARCHIWUM.md#plik-3169484118fcc5ef) ·
[Dane diagnozy](clean-and-moving/clean.json)

## Zabrudzona plansza nieruchoma

Ostatni poprawny pomiar: 49,411 s od RTL, margines 0,778%, błąd reprojekcji
0,084 px. Kolejna zapisana klatka ucina dolną część kodu. To nie dowodzi
nieczytelności uszkodzonych bitów; końcowa utrata następuje przy krawędzi FOV.

[Przed utratą — archiwum](../../ARCHIWUM.md#plik-9f70cad2a796d965) ·
[Pierwsza przycięta zapisana klatka — archiwum](../../ARCHIWUM.md#plik-1fa5c88726d3ffc1) ·
[Dane diagnozy](worn-stationary/diagnostic.json)

## Zabrudzona plansza jadąca 1 m/s

1022 kolejne poprawne obserwacje poprzedzały utratę przy górnej krawędzi
kadru. Ostatni pomiar miał margines 1,94%, błąd reprojekcji 0,215 px
i wiek 68,7 ms. BRAKE zażądano jeszcze w LAND; powrót obrazu nie odblokował
zatrzaśniętego HOLD. W tej i czystej próbie nie zapisano STALE_FRAME ani
INFERENCE_TOO_LATE.

[Przed utratą — archiwum](../../ARCHIWUM.md#plik-e589f0647399e217) ·
[Klatka utraty — archiwum](../../ARCHIWUM.md#plik-bd8d51bba87ff28d) ·
[Dane diagnozy](clean-and-moving/moving_worn.json)

## Przecięcia i silne uszkodzenie

Przecięta plansza dawała krótkie odczyty wysoko, a po ich utracie dron
pozostał w BRAKE około 26,09 m nad pokładem. Nie doszedł do centrowania.
Ostatni użyty pomiar dotyczył kodu o boku około 24,27 px; następne dziewięć
ekspozycji zgłaszało brak odczytu. Klatki w tym oknie pokazują cały kod
w kadrze. Nie rozdzielamy tu ilościowo wpływu przecięć, rozdzielczości,
szumu oraz ruchu. Pobliska klatka AVI ma już MARKER_LOST i nie jest ostatnim
poprawnym pomiarem — ten ustalono z CSV, które zapisuje więcej klatek niż AVI.
Silnie uszkodzona plansza nie dała żadnej opublikowanej obserwacji:
wykonano zwykłe RTL, z kontaktem z ziemią i automatycznym rozbrojeniem
około 7,035 m od planszy. Obie próby pozostają FAIL precyzyjnego lądowania.

[Przecięcia: klatka w okolicy utraty odczytu — archiwum](../../ARCHIWUM.md#plik-e080da5e980a293a) ·
[Przecięcia: późniejsza klatka przed BRAKE — archiwum](../../ARCHIWUM.md#plik-3bf1bc0b9314c92e) ·
[Silne uszkodzenie podczas zniżania — archiwum](../../ARCHIWUM.md#plik-c2c2fe3a776333dc) ·
[Dane diagnozy](cut-and-severe/diagnostics.json)
