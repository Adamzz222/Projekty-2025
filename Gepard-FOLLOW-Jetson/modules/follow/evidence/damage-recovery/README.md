> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Eksperyment odczytu cienkich przecięć — poza sterowaniem lotem

**134/192 poprawne odczyty zamiast 110/192. Ta metoda nie jest podłączona do
kamery lotu ani regulatora.** Badano syntetyczne pojedyncze obrazy, a nie
przyziemienia. Produkcyjny detektor pozostaje bez zmian.

Po nieudanym standardowym odczycie eksperyment domyka cienkie jasne rysy
w ciemnym nadruku. Używa wyłącznie bieżącego obrazu; nie dostaje znanych
narożników ani pozycji celu. Osobny dekoder wymaga dokładnych bitów słownika,
bez ich korekcji. Narożniki i kontrast każdej krawędzi sprawdza ponownie na
oryginalnych pikselach. Kod musi mieć co najmniej 60 px. Pozostają też limity
rozmiaru filtra, udziału zmienionych pikseli i przesunięcia narożników.

| Wydruk | Detektor produkcyjny | Eksperyment |
|---|---:|---:|
| Czysty | 48/48 | 48/48 |
| Brud i drobne rysy | 48/48 | 48/48 |
| Przecięta obwódka | 14/48 | 38/48 |
| Silne uszkodzenie | 0/48 | 0/48 |

Nie utracono żadnego wcześniejszego poprawnego odczytu. W 80 dodatkowych
próbach negatywnych (inne ID, losowe nadruki, przycięte kody i puste powierzchnie)
było **0 fałszywych akceptacji**. Tak mała deterministyczna próba nie dowodzi
braku fałszywych trafień w terenie.

Pierwszy wariant dawał 139/192 odczytów, lecz P95 błędu głębokości przeciętego
kodu z 5 m wynosił aż 44 cm. Poprawny ID i mały błąd reprojekcji nie wystarczyły:
uszkodzony obrys mógł dać regularny, ale przesunięty czworokąt. Kontrola krawędzi
na oryginalnym obrazie odrzuciła pięć wyników; P95 z 5 m spadł do 1,02 cm.
Wyniki pierwszego wariantu pozostają dostępne poniżej.

To ten sam zestaw 192 geometrii, seed 17 i nominalna kamera otworkowa
1920×1200/HFOV 90° co w [macierzy uszkodzeń — archiwum](../ARCHIWUM.md#plik-9a748addfe1d41e3):
szum 3 DN, rozmycie 0,35 px, osłabienie kontrastu 10%. Bardzo małe błędy
z bliska są wynikiem syntetycznego modelu, nie prognozą dokładności sprzętu.
Metoda **nie rozwiązuje utraty kodu około 26 m w historycznym locie cut**:
tak mały kod nie korzysta z odzyskiwania. Silnie uszkodzony wydruk pozostaje
nieczytelny.

P95 czasu przetwarzania wzrósł orientacyjnie z 19,8 do 39,2 ms na tej maszynie.
Obciążenie konkurencyjnymi procesami nie było kontrolowane. Nie jest to
pomiar wydajności Jetsona. Nie przeprowadzono lotu z tą metodą; przed
integracją potrzebne są niezależne zdjęcia i sceny negatywne oraz pomiary
błędów metrycznych i czasu pracy na docelowym sprzęcie.

- [Końcowe wyniki i hashe źródeł](summary.json)
- [Wszystkie pomiary końcowej wersji — archiwum](../ARCHIWUM.md#plik-b234382232b2253f)
- [Wyniki pierwszego wariantu](v1-summary.json) i [jego pomiary — archiwum](../ARCHIWUM.md#plik-1a99fc86762e1df8)
- [Zachowany kod pierwszego wariantu](experiment-v1.py)
- [Kod eksperymentu](../../tools/damage_recovery_experiment.py)
- [Manifest integralności tej kopii](integrity.json)

Źródłowe raporty i CSV skopiowano bez zmiany treści. Manifest wiąże te pliki
z bieżącymi źródłami końcowego eksperymentu oraz zachowanym kodem v1.
