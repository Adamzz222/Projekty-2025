# Niespójna ocena chwilowo nieświeżego obrazu — 31.10.2026

Oryginalny lot `20261030_220521_centered_visible_07a0a6` pozostaje **FAIL**,
wyłącznie dla `stability_flags_match_measurements`. Nie zmieniono jego wyniku,
przebiegu ani dziennika. Kontakt nastąpił z błędem 3,718 cm i automatycznym
rozbrojeniem. Ta diagnoza nie zastępuje nowego lotu z poprawioną oceną.

Jedyny rozbieżny wpis to wiersz **1006** pliku
`logs/landing_1793394413191482973.jsonl`. Dron był w `ALIGN`, na wysokości
2,486 m nad planszą. Ostatnia klatka miała 0,3625107 s, czyli przekroczyła
limit świeżości 0,25 s. Sterownik ustawił obie flagi stabilności na `false`,
wyzerował liczniki stabilności i nie zadał ani nie wysłał prędkości GUIDED.
Jest to poprawne wstrzymanie komend przy nieświeżym obrazie.

Zachowane w dzienniku poprzednie wartości liczbowe nadal spełniały pięć
bramek poziomych. Ewaluator obliczał z nich `stable_horizontal=true`, nie
uwzględniając wieku klatki, i przez to odrzucił lot. Nie stwierdzono w tym
wierszu zejścia dopuszczonego mimo niespełnionych warunków. Wpis 1007 ma już
świeży obraz (0,0631 s) i ponownie dopuszczoną komendę. Właściwy `DESCEND`
zaczyna się dopiero w wierszu 1308, po nowym pełnym okresie stabilności.

Poprawka oceny musi osobno sprawdzać oczekiwanie na świeży obraz: stan ALIGN,
obie flagi false, zerowe liczniki oraz brak zadanej i wysłanej komendy.
Nie może zaliczać takiego wpisu do ciągłego stabilnego wyrównania. Przy
świeżych klatkach wszystkie bramki liczbowe nadal wymagają niezależnego
przeliczenia i zgodności. Dane poza przedziałem 0,25–0,5 s nie są tym przypadkiem.

Dodatkowy przypadek testowy: utrata świeżości w DESCEND zmienia stan na ALIGN
i wysokość wyrównania na aktualną. Zachowana surowa bramka `height` może więc
opisywać poprzedni cel wysokości; nie należy traktować jej jako bieżącego
potwierdzenia stabilności. Sam tekst `reason` nie wystarcza do rozpoznania
starej klatki — trzeba obliczyć wiek z zapisanych znaczników czasu.

[Podsumowanie i hashe oryginałów](summary.json) oraz
[sześć kolejnych oryginalnych wpisów](journal-excerpt.json) pozwalają
sprawdzić diagnozę. Źródła oraz raport lotu pozostają nienaruszone.
