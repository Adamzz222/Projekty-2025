# Zachowany niezaliczony przebieg

`contact-timestamp-race.json` jest niezmienionym wynikiem sesji
`20261018_183310_landing_9f445d`. Dron dotknął pokładu z błędem 5,32 cm i
rozbroił się, ale raport pozostał **FAIL**: ostatni callback kontaktu miał
czas o 53 ms nowszy niż ostatni wiersz trajektorii. Nie przeliczamy tego
historycznego wyniku na PASS.

Naprawa zapisuje ograniczoną historię kontaktów i do oceny wybiera ostatni
kontakt nie późniejszy niż koniec zapisanej trajektorii. Dopuszczalny wiek
wynosi teraz 0–0,2 s; przyszły lub stary kontakt nie przechodzi testu.
Osobne stemple czasu drona i platformy służą interpolacji do chwili
przyziemienia. Progi dokładności i prędkości lotu nie zostały rozszerzone.

Końcowa galeria zawiera nowe próby wykonane po tej poprawce. Pełne robocze
przebiegi i filmy pozostają w lokalnym `test-results/`, poza paczką modułu.
