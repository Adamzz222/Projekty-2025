# FOLLOW-RPi5-minimum

Wersja dla Raspberry Pi 5, Raspberry Pi Global Shutter Camera (IMX296) i kopterów z ArduCopterem.

Pliki modułu są już rozpakowane. Fragmenty instrukcji wspominające rozpakowanie paczki można pominąć.

Uruchamiaj moduł bezpośrednio z katalogu `FOLLOW-RPi5-minimum/follow/`.

- [Opis modułu](follow/README.md)
- [Tutorial krok po kroku](follow/TUTORIAL.md)
- [Parametry do kalibracji](follow/KALIBRACJA.md)
- [Zakres i wyniki testów Gazebo](follow/TESTY_GAZEBO.md)
- [Weryfikacja wersji Raspberry Pi](follow/WERYFIKACJA.md)

Instalacja i kontrola konfiguracji na Raspberry Pi:

```bash
cd FOLLOW-RPi5-minimum/follow
./install.sh
source .venv/bin/activate
python bridge.py follow --check
python bridge.py landing --check
```

Komendy zakładają start w głównym katalogu sklonowanego repozytorium. Przed użyciem kamery i lotem wykonaj kalibrację oraz kroki opisane w tutorialu. Wyniki Gazebo dotyczą wcześniejszej symulacji; testy fizycznej kamery CSI i lotu na Raspberry Pi pozostają do wykonania.
