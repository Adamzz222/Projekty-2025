# Historyczne wersje źródeł

Zapis wykonano 26.10.2026 przed poprawkami podejścia po testach uszkodzonej planszy. Pliki bez rozszerzenia mają nazwy równe SHA-256 ich zawartości. `index.json` mapuje oryginalne ścieżki źródeł na zapisane pliki i przypina oryginalne raporty. Żaden raport lotu ani jego `source_sha256` nie został przeliczony na nowy kod.

Kompletny zestaw źródeł wymienionych w raportach jest zachowany dla czterech udanych prób z `centered-landing`, pięciu prób z `damaged-landing` oraz obrazowego benchmarku `damaged-landing/bench`. Osobno zapisano bazowe konfiguracje, z którymi porównywane są kopie ustawień z prób. To zapis źródeł raportowanych przez narzędzia, nie pełny obraz systemu WSL i zależności.

Trzy starsze, nieudane próby z `centered-landing` mają niekompletne historyczne źródła. Ich raporty i istniejące artefakty pozostają sprawdzane pod kątem integralności. `snapshot_complete: false` w indeksie oznacza tę lukę; próby nie stanowią dowodu działania bieżącego kodu ani pełnej odtwarzalności starego wykonania.

Weryfikator dostawy w `dist/verify_delivery.py` przypina SHA-256 całego indeksu i sprawdza zapisane źródła, raporty oraz pliki wynikowe. Nowe próby w `improved-landing` mają osobną regułę: wszystkie źródła i ustawienia muszą zgadzać się z aktualnie pakowanym kodem, także przy wyniku FAIL.
