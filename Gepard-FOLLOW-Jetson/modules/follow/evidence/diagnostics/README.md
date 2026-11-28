> Wydanie źródłowe GitHub: duże nagrania, obrazy, galerie HTML i surowa telemetria pozostają w pełnym archiwum wydania. Odnośniki oznaczone „archiwum” prowadzą do katalogu pominiętych plików z rozmiarem i SHA-256. Oryginalne raporty JSON są dołączone bez zmian.

# Diagnozy podejścia i oceny lądowania

To zachowane analizy nieudanych prób, nie nowe zaliczenia lotów.

- [Próba `ff85fa` z 26.10](moving-contact/README.md): żądany przechył
  regulatora pozycji przekraczał próg detektora lądowania po kontakcie.
  [Wykres porównujący oryginalne logi — archiwum](../ARCHIWUM.md#plik-fea8f4e1100425f1)
  pokazuje różnicę względem wcześniejszej udanej próby `b34f83`.
- [Próba `599c5a` z 29.10](psc12/README.md): limit 12° usunął tę blokadę,
  lecz budżet 4 s przerwał LAND przed potwierdzeniem FC. Wynik pozostaje FAIL.
  Analiza wyjaśnia późniejszą zmianę budżetu na 5 s; nie zalicza jej bez lotu.
- [Próba `07a0a6` z 30.10](stability/README.md): sterownik poprawnie wstrzymał
  komendy przy obrazie starszym niż 250 ms. Ewaluator pominął wiek obrazu
  przy porównywaniu flag stabilności. Oryginalny FAIL zachowano; poprawiona
  ocena wymaga osobnego przebiegu.
- [Niedokończona próba `c8b878` z 31.10](interrupted-moving/README.md): przed
  końcowym LAND zadziałała ochrona przed nieświeżą telemetrią. Potwierdzono
  BRAKE, po czym zapis się urywa. Brak końcowego raportu; przyczyny przerwania
  procesu nie ustalono. Nie jest to zaliczony lot.

Pliki README, JSON oraz PNG skopiowano bez zmiany bajtów z lokalnych
`test-results/diagnostics-moving-contact`, `test-results/diagnostics-psc12`
i `test-results/diagnostics-stability`.
Analizę `interrupted-moving` utworzono bezpośrednio z zachowanego fragmentu
sesji; wyciąg dziennika jest zgodny bajtowo z jego oryginalnymi wierszami.
[Manifest integralności](integrity.json) podaje ich SHA-256 oraz zweryfikowane
sumy oryginalnych BIN i `result.json` trzech lotów oraz dziennika i raportu
próby `07a0a6`, a także sześciu źródłowych plików sesji `c8b878`. Duże surowe
logi i skrypty wymienione w zachowanych raportach pozostają w tych lokalnych
katalogach; nie są częścią tego skróconego zestawu dowodów.

Bieżący profil i jego status: [IMPROVED_LANDING.md](../../IMPROVED_LANDING.md).
