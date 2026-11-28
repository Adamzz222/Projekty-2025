# Raporty testów oryginalnego modułu Gepard

Zachowane raporty pochodzą z pierwotnej wersji modułu dla Geparda. Są to wyniki
Gazebo Harmonic i ArduCopter SITL, nie loty na fizycznym Jetsonie ani pomiary kamery AR0234.
Nowy układ folderów nie oznacza wykonania nowej serii lotów.

## Ostatnia ukończona seria lądowań

Założenia: błąd GPS 7 m, plansza 80 × 80 cm z czarnym kodem 64 × 64 cm,
kamera pionowo w dół, platforma 3 × 3 m. Wyniki bieżącego kodu:

| Próba | Wynik | Raport |
| --- | --- | --- |
| Nieruchoma, czysty kod | Kontakt około 5,1 cm od środka | [JSON](improved-landing/visible/20261031_063651_centered_visible_bfd9b6/result.json) |
| Nieruchoma, zabrudzony kod | Kontakt około 4,0 cm od środka | [JSON](improved-landing/visible/20261031_063940_centered_visible_0d6730/result.json) |
| Ruchoma 1 m/s, zabrudzony kod | Kontakt około 4,5 cm od środka | [JSON](improved-landing/visible/20261103_235310_centered_visible_802d5d/result.json) |
| Utrata kodu przed końcowym podejściem | Zatrzaśnięcie BRAKE, bez przyziemienia | [JSON](improved-landing/terminal-loss/20261103_235623_centered_terminal-loss_b270b5/result.json) |
| Brak kodu przez całą próbę | Zwykłe RTL; około 7,05 m od platformy | [JSON](improved-landing/absent/20261103_235900_centered_absent_a42d77/result.json) |

Trzy próby precyzyjne zakończyły się automatycznym rozbrojeniem. Dwie pozostałe
zaliczyły oczekiwaną reakcję, nie precyzyjne przyziemienie. Przerwana sesja ruchoma
nie jest zaliczona; [opis zachowanego zapisu](diagnostics/interrupted-moving/README.md).

## FOLLOW i wcześniejsze ograniczenia

- [Podsumowanie FOLLOW z profilem AR0234](ar0234/summary.json),
  [pełny długi przebieg](ar0234/full-run-result.json),
  [reakcja przy granicy strefy](ar0234/boundary-result.json).
- [Pełny opis chronologii, także niezaliczonych prób](../VALIDATION.md).
- [Diagnozy wcześniejszych regresji](diagnostics/README.md).
- [Eksperyment odzyskiwania uszkodzonych kodów](damage-recovery/README.md).

Raporty JSON, konfiguracje zapisane przy próbach, tekstowe wyniki i historyczne
migawki źródeł zachowano bajtowo. Obrazy, animacje, dawne galerie HTML i surowe
CSV/JSONL są wymienione w [katalogu pełnego archiwum](ARCHIWUM.md).
Kontrola sum folderu źródłowego nie zastępuje ponownego wykonania tych lotów ani
pełnego weryfikatora archiwum, który wymaga pominiętej telemetrii i nagrań.
