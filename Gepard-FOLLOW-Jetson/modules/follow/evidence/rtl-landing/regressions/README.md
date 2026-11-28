> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Zachowana nieudana próba przejęcia przy krawędzi

`20261022_113821_rtl_visible_c1ca27` pozostaje **FAIL**. Nie zmieniano jej
wyniku po poprawieniu kodu.

Pierwszy kod był około 20 px od dolnej krawędzi obrazu 1920×1200.
Przełączenie RTL→LAND i towarzyszący mu przechył wyrzuciły planszę z kadru
na około 0,76 s. Nadzorca prawidłowo przełączył na BRAKE, ale podejście
skończyło się na 26,41 m nad ziemią, daleko od planszy. Próba nie spełniła
warunków rzeczywistego zejścia o co najmniej 5 m i zakończenia poniżej 5 m
nad pokładem.

Poprawka kwalifikuje pierwsze przejęcie na podstawie narożników kodu
w środkowych 50% obrazu. Nie wydłuża timeoutu utraty ani nie zaostrza
marginesu po przejęciu. Obraz nadal jest przetwarzany przed kwalifikacją.

[Wykres, kamera i oryginalny wynik — archiwum](../../ARCHIWUM.md#plik-0cd0de0b2cefc45a).
