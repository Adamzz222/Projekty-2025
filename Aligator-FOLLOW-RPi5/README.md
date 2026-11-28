# Aligator-FOLLOW-RPi5

Wersja dla Raspberry Pi 5, Raspberry Pi Global Shutter Camera (IMX296) i kopterów z ArduCopterem.

Pliki modułu są już rozpakowane. Fragmenty instrukcji wspominające rozpakowanie paczki można pominąć.

Skopiuj katalog `modules/follow_pi/` z tego folderu do katalogu głównego Aligatora, zachowując ścieżkę `modules/follow_pi/`. Możesz też uruchamiać moduł jako osobny proces bezpośrednio z tego repozytorium.

- [Opis modułu](modules/follow_pi/README.md)
- [Tutorial krok po kroku](modules/follow_pi/TUTORIAL.md)
- [Parametry do kalibracji](modules/follow_pi/KALIBRACJA.md)
- [Zakres i wyniki testów Gazebo](modules/follow_pi/TESTY_GAZEBO.md)
- [Weryfikacja wersji Raspberry Pi](modules/follow_pi/WERYFIKACJA.md)
- [Integracja z projektem](modules/follow_pi/integration/aligator/TUTORIAL.md)

Instalacja i kontrola konfiguracji na Raspberry Pi:

```bash
cd Aligator-FOLLOW-RPi5/modules/follow_pi
./install.sh
source .venv/bin/activate
python bridge.py follow --check
python bridge.py landing --check
```

Komendy zakładają start w głównym katalogu sklonowanego repozytorium. Przed użyciem kamery i lotem wykonaj kalibrację oraz kroki opisane w tutorialu. Wyniki Gazebo dotyczą wcześniejszej symulacji; testy fizycznej kamery CSI i lotu na Raspberry Pi pozostają do wykonania.
