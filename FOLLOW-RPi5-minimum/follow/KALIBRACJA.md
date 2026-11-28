# Kalibracja i znaczenie parametrów

Ten dokument wskazuje, które wartości mierzy się na zestawie Raspberry Pi 5 z kamerą IMX296, które stroi się podczas prób i które należą do formatu komunikacji. Liczby poniżej opisują dostarczone profile `config/follow.toml` i `config/landing.toml` oraz przykładowe pliki kamery. Po zmianach sprawdź profil przez `python bridge.py follow --check` lub `python bridge.py landing --check`. Te polecenia walidują pliki. Zgodność z parametrami rzeczywistego FC sprawdza aktywny mostek przez odczyt.

Każda tabela podaje plik będący źródłem wartości. Profile TOML nadpisują pola klas konfiguracyjnych. Pominięte pola dziedziczą wartości z odpowiedniej klasy, dlatego usunięcie wpisu z TOML może zmienić efektywne ustawienie. Pliki JSON zachowują składnię JSON, a objaśnienia ich pól znajdują się poniżej.

## Optyka i fizyczny montaż

Zmierz czarny obrys wydrukowanego ArUco, ustaw ostrość i wykonaj serię szachownicy przy docelowej rozdzielczości. Następnie zmierz montaż względem układu drona. Zapisz wynik jako własny plik, np. `config/landing-camera.json`, i podaj go producentowi przez `--calibration`.

| Pole pliku kamery | Wartość w przykładzie | Jednostka | Sposób wyznaczenia i wpływ |
| --- | --- | --- | --- |
| `sensor_model` | `imx296` | nazwa | Porównaj z czujnikiem wykrytym przez Picamera2. Inny model przerywa otwarcie źródła. |
| `width`, `height` | 1456, 1088 | px | Rozmiar strumienia użytego do kalibracji. Klatka musi mieć te same wymiary. |
| `fx`, `fy` | 910, 910 | px | Wyznacza `calibrate.py fit`. Ogniskowa w pikselach wpływa na skalę odległości i kierunek promieni. |
| `cx`, `cy` | 727,5; 543,5 | px | Wyznacza `fit`. To punkt główny obiektywu w układzie pikseli użytego strumienia. |
| `distortion_coefficients` | pięć zer | bezwymiarowe | `fit` wyznacza dystorsję w kolejności OpenCV `k1,k2,p1,p2,k3`. Loader przyjmuje również modele OpenCV o 4, 8, 12 i 14 współczynnikach. Zera w przykładzie oznaczają model idealny. |
| `scaler_crop` | `null` | jednostki prostokąta libcamera | `capture` zapisuje rzeczywiste `ScalerCrop` jako `[x,y,width,height]`. `fit` kopiuje je do wyniku. Późniejsza zmiana kadrowania unieważnia zgodność kalibracji. |
| `measured` | `false` | bool | `fit` ustawia `true` po przejściu bramek jakości. Publikacja wymaga `true` oraz zapisanego `scaler_crop`. Wpisanie samego `true` ręcznie nie wyznacza parametrów optyki. |
| `pitch_down_deg` | 90 dla lądowania, 75 dla FOLLOW | ° poniżej poziomu | Zmierz oś optyczną przy wypoziomowanym dronie. 90° oznacza pionowo w dół, 75° daje pochylenie do przodu o 15° od pionu. Producent lądowania wymaga 90°. |
| `offset_frd_m` | `[0,0,0.15]` lądowanie, `[0.2,0,0.15]` FOLLOW | m | Zmierz położenie soczewki od początku BODY_FRD. Osie są dodatnie do przodu, w prawo i w dół. Pole wpływa na pozycję celu względem środka drona. |

Źródła pól i walidacji znajdują się w `config/camera.example.json`, `config/follow-camera.example.json`, `pi_camera.py` w `CameraModel` i `load_calibration` oraz w `calibrate.py`. Wynik `fit` aktualizuje optykę i kadrowanie, zachowując kąt oraz offset z użytego szablonu. Montaż wymaga osobnego pomiaru. Góra obrazu musi wskazywać przód drona, a prawa strona obrazu jego prawą stronę. Model montażu ma jedną oś pochylenia i zakłada zgodny obrót obrazu.

Aktywne centrowanie terminalne ma w kodzie wymóg kamery pod środkiem drona. Dlatego `PLND_CAM_POS_X/Y` i pierwsze dwie składowe `offset_frd_m` wynoszą 0. Zmierz pionowe odsunięcie Z i wpisz je zarówno w kalibracji kamery, jak i w `config/landing.toml` oraz FC. Walidator mostka egzekwuje zero X/Y dla aktywnego terminala. Sprawdź ręcznie zgodność JSON z TOML, ponieważ procesy wczytują te pliki oddzielnie. Źródłem tej zasady jest `gepard_landing/bridge.py` w `validate_parameters`.

| Pomiar lub opcja | Wartość domyślna | Jak ją wykorzystać |
| --- | --- | --- |
| Czarny bok ArUco | 0,64 m | Zmierz bok czarnego obrysu wewnątrz białej planszy 0,80 m. `pi_camera.py` w `make_detector` przekazuje `MarkerSpec(0, .64)`. Błąd skali wydruku daje błąd skali pozycji. Inny wymiar kodu wymaga spójnej zmiany specyfikacji detektora. |
| `calibrate.py PATTERN` | `(9,6)` | Liczba wewnętrznych przecięć szachownicy. Zgadza się z `assets/chessboard-a4.svg`. |
| `--square-mm` w `fit` | podawane jawnie | Zmierz kratkę po wydruku. Wzorzec ma nominalnie 22 mm. Skrypt przelicza mm na metry podczas budowy modelu szachownicy. |
| `--camera-num` | 0 | Wybierz czujnik z listy kamer Picamera2. Każdy egzemplarz i obiektyw mają własną kalibrację. |
| `--fps` producentów | 30 Hz | Żądana częstotliwość kamery. Dopuszczalne `(0,60]`. Zmierz rzeczywisty odstęp `capture_mono_ns` i `age_ms` przy pełnym obciążeniu. |
| `--exposure-us` producentów | automatyczna ekspozycja | Podaj czas w µs, np. 1000. Musi mieścić się w okresie klatki i zakresie czujnika. Sprawdź jasność, rozmycie i faktyczne `exposure_us` w logu kamery lądowania. |
| `--ground-amsl-m` w FOLLOW | podawane jawnie | Zmierz wysokość płaskiego obszaru w metrach n.p.m. Producent wysyła ją jako wysokość celu. Model przyjmuje stałe AMSL i zerowy ruch pionowy auta. |

Kalibracja przyjmuje co najmniej 14 ujęć. Rozrzut środków szachownicy ma obejmować co najmniej 30% szerokości i 30% wysokości kadru. Rozrzut składowych normalnych planszy w obu osiach musi wynieść co najmniej 0,22. Co czwarte ujęcie trafia do oceny poza dopasowaniem optyki. Próg RMS wynosi 1 px dla dopasowania i 1,5 px dla najgorszego odłożonego ujęcia. Te kryteria są zapisane w `calibrate.py` w `fit_views`.

## Opóźnienia i jakość danych

Źródłem czasu ekspozycji jest `SensorTimestamp`, przeliczony z `CLOCK_BOOTTIME` do lokalnego `CLOCK_MONOTONIC`. Zachowujemy wiek obrazu przez detekcję, filtrowanie i UDP. Zmierz rozkład `age_ms`, odstępy klatek i zaniki na rzeczywistym zestawie. Przy wzroście opóźnień najpierw ustal ich źródło w przetwarzaniu, kamerze lub łączu. Wartości bramek określają dopuszczalny błąd czasowy sterowania.

| Miejsce i parametr | Domyślnie | Znaczenie i sposób sprawdzenia |
| --- | --- | --- |
| `pi_camera.py MAX_AGE_NS`, `pi_telemetry.py MAX_EXPOSURE_NS` | 250 000 000 ns = 0,25 s | Maksymalny wiek klatki przy publikacji. Oceniaj `age_ms` po detekcji i synchronizacji. |
| `pi_telemetry.py MAX_POSE_GAP_NS` | 150 000 000 ns = 0,15 s | Maksymalna przerwa między próbkami otaczającymi ekspozycję w strumieniu postawy lub pozycji FC. |
| `pi_telemetry.py MAX_SYNC_RTT_NS` | 30 000 000 ns = 0,03 s | Maksymalny pełny obieg TIMESYNC. Dłuższa odpowiedź odpada z estymacji zegara. |
| `config/follow.toml [source] max_age_s` | 0,5 s | Odbiornik FOLLOW odrzuca starszy cel. Własny producent kamery ma wcześniejszy limit 0,25 s. |
| `[source] max_future_skew_s` | 0,02 s | Mała tolerancja czasu przyszłego przy odbiorze. Cel czeka z publikacją do faktycznego nadejścia swojej ekspozycji. |
| `[source] max_speed_mps`, `max_acceleration_mps2` | 13 m/s, 4 m/s² | Limity danych i filtru celu. Porównaj z pomiarem ruchu auta oraz skokami estymaty. |
| `config/follow.toml [safety] heartbeat_timeout_s`, `telemetry_timeout_s` | 2,5 s; 1 s | Wiek heartbeat i pozycji własnej FC. Przerwij oba strumienie oddzielnie i sprawdź reakcję w logu. |
| `[safety] hold_retry_s`, `startup_timeout_s` | 0,5 s; 20 s | Odstęp żądań LOITER i budżet pierwszej gotowości. |
| `config/landing.toml [bridge] max_age_s` | 0,25 s | Odbiornik obserwacji lądowania odrzuca starszy obraz. Walidator dopuszcza najwyżej 0,25 s. |
| `[bridge] max_distance_m` | 80 m | Maksymalna długość wektora soczewka–cel w odbiorniku. Sprawdź metrycznie na znanych odległościach. |
| `[bridge] max_reprojection_error_px` | 2,5 px | Bramka zgodności pomiaru w odbiorniku. Lokalny detektor dopuszcza maksymalnie 1,5 px. |
| `[bridge] heartbeat_timeout_s`, `parameter_max_age_s` | 2,5 s; 15 s | Ważność heartbeat i odpowiedzi z parametrami FC. |
| `[bridge] poll_hz`, `startup_timeout_s` | 100 Hz; 30 s | Częstość obsługi mostka i budżet pierwszej gotowości FC. |
| `config/follow.toml [runtime] publish_hz`, `control_hz` | 10 Hz; 50 Hz | Częstość publikacji celu oraz pętli sprawdzania warunków. Zwiększenie pętli nie zwiększa liczby ekspozycji. |

Dokładna walidacja jest w `gepard_follow/config.py`, `gepard_landing/bridge.py` oraz `pi_telemetry.py`. Detektor w `gepard_landing/vision.py` ma dodatkowe domyślne bramki `min_edge_px=12`, `max_reprojection_error_px=1.5`, `min_depth_m=0.05` i `max_depth_m=80`. Minimalna głębokość i maksymalna głębokość dotyczą osi optycznej kamery. Odbiornik `max_distance_m` ocenia normę wektora.

Dla filtru FOLLOW `FollowObservations` przekazuje dwa limity ruchu z TOML do `TargetEstimator`. Pozostałe wartości pochodzą z `gepard_vision/estimator.py` w `TargetEstimator.__init__`. Najważniejsze to `measurement_std_m=0.25 m`, `jerk_spectral_density=4 m²/s⁵`, `max_gap_s=0.8 s`, `warmup_s=0.5 s`, `min_observations=6`, `innovation_gate_sigma=4` oraz `heading_time_constant_s=0.2 s`. Szum pomiaru wyznacza się z rozrzutu celu nieruchomego, a reakcję filtru ocenia na przejazdach i hamowaniu. Zmiana tych ustawień wymaga edycji kodu, ponieważ obecny TOML nie udostępnia ich osobno.

## Strefa pracy i odstęp FOLLOW

Źródłem jest sekcja `[work_area]` w `config/follow.toml`, walidowana przez `gepard_follow/config.py` i wykonywana przez `WorkAreaGuard` w `gepard_follow/geofence.py`.

| Pole | Wartość profilu | Pomiar i wpływ |
| --- | --- | --- |
| `enabled` | `false` | Profil dostawy pozwala uruchomić dry-run. Aktywny FOLLOW wymaga jawnie opisanej i włączonej strefy. |
| `origin_lat_deg`, `origin_lon_deg` | do wpisania | WGS84, stopnie. Wyznacz początek lokalnych współrzędnych obszaru. |
| `north_min_m`, `north_max_m`, `east_min_m`, `east_max_m` | do wpisania | Cztery granice prostokąta w metrach względem początku. Północ i wschód są dodatnie. Włączona strefa wymaga wszystkich pól. |
| `margin_m` | 5 m | Stały zapas od granicy. Uwzględnij błąd pozycji oraz geometrię realnego obszaru. |
| `reaction_time_s` | 0,7 s | Zmierz czas od przyczyny zatrzymania do reakcji układu. Wiek pozycji FC jest doliczany osobno. |
| `braking_deceleration_mps2` | 1,5 m/s² | Zmierz skuteczne hamowanie w reprezentatywnym locie. Mniejsza wartość powiększa obliczony zapas. |

Zapas przy każdej granicy wynosi `margin + max(0, prędkość ku granicy) × (reaction_time + wiek_pozycji + prędkość_pozioma / (2 × braking_deceleration))`. Dodatkowo obszar musi pomieścić cel i wyliczony punkt FOLLOW. Ten model ocenia hamowanie według ustawionych parametrów.

W `[fc_parameters]` pola `FOLL_OFS_X/Y/Z=-6/0/-30 m` określają punkt za przodem auta i nad celem. `FOLL_OFS_TYPE=1` obraca poziomy odstęp z azymutem auta, a `FOLL_ALT_TYPE=0` używa AMSL. `FOLL_TIMEOUT=0.5 s` musi pokryć co najmniej dwa okresy publikacji i mieścić się do 1 s według walidatora modułu. `FOLL_ACCEL_NE=3 m/s²` oraz `FOLL_JERK_NE=3 m/s³` wygładzają poziomy ruch estymaty w FC. `FOLL_ACCEL_H=40 °/s²` i `FOLL_JERK_H=80 °/s³` dotyczą azymutu. `FOLL_YAW_BEHAVE=2` ustawia zgodny azymut drona i celu. Jednostki i znaczenia FC zweryfikowano względem Copter 4.7.1. [Źródło AP_Follow](https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.1/libraries/AP_Follow/AP_Follow.cpp)

## Centrowanie i końcowe lądowanie

Poniższe pola należą do `[terminal]` w `config/landing.toml`. Tabela podaje efektywne wartości dostawy. Pola nieobecne w TOML są dziedziczone z `TerminalConfig` w `gepard_landing/terminal.py`. Można wpisać je jawnie do tej sekcji. Zakresy w nawiasach są zakresami walidatora tej implementacji.

| Parametr | Domyślnie i zakres | Znaczenie i ocena |
| --- | --- | --- |
| `enabled` | `true` w profilu | Włącza sekwencję centrowania. Wymaga włączonej polityki RTL. |
| `entry_height_m` | 3 m (1–3) | Wysokość początku BODY_FRD nad planszą uruchamiająca przejście do GUIDED. Oceń wytracenie ruchu przed wyrównaniem. |
| `alignment_height_m` | 1,5 m (1–2) | Wysokość wyrównania od początku BODY_FRD w lokalnej osi NED dół. |
| `descent_speed_mps` | 0,25 m/s (0,05–0,3) | Prędkość zejścia po zaliczeniu stabilności. |
| `alignment_descent_speed_mps` | 0,15 m/s (0,05–0,3) | Maksymalna korekta pionowa podczas wyrównania. |
| `stable_duration_s` | 2 s (1–5) | Ciągły czas zaliczenia wszystkich bramek przed zejściem. |
| `center_tolerance_norm` | 0,04 (0,01–0,08) | Odchylenie środka obrysu od środka obrazu, osobno jako ułamek całej szerokości i wysokości. |
| `xy_tolerance_m` | 0,08 m (0,02–0,15) | Maksymalna norma poziomego błędu dron–plansza. |
| `relative_speed_tolerance_mps` | 0,10 m/s (0,03–0,2) | Różnica poziomej prędkości drona i oszacowanej platformy. |
| `tilt_tolerance_deg` | 4° (1–6) | Największa wartość bezwzględna roll/pitch. |
| `angular_rate_tolerance_deg_s` | 3°/s (1–6) | Największa wartość bezwzględna składowych prędkości kątowej. |
| `vertical_speed_tolerance_mps` | 0,08 m/s (0,02–0,15) | Względna prędkość pionowa podczas wyrównania. |
| `height_tolerance_m` | 0,08 m (0,03–0,15) | Dopuszczalny błąd wysokości wyrównania. |
| `horizontal_kp`, `vertical_kp` | 0,8 i 0,7 s⁻¹ (0,1–2) | Przeliczenie błędu położenia na żądaną prędkość. Oceń odpowiedź na skok pozycji i przeregulowanie. |
| `velocity_filter_tau_s` | 0,6 s (0,1–2) | Wygładzanie pochodnej względnej pozycji używanej do prędkości platformy. Większa wartość zwiększa wygładzenie i opóźnienie. |
| `max_horizontal_speed_mps` | 1,5 m/s (0,2–1,5) | Limit normy żądanej prędkości poziomej razem ze składnikiem ruchu platformy. |
| `max_horizontal_accel_mps2` | 0,4 m/s² (0,1–1) | Limit tempa zmiany żądanej prędkości poziomej. |
| `telemetry_timeout_s`, `landed_timeout_s` | 0,25 s (0,05–0,25), 0,5 s (0,2–0,5) | Ważność postawy/pozycji oraz stanu kontaktu FC. |
| `commit_camera_down_m` | 0,65 m (0,5–0,8) | Bazowy próg końcowego LAND, liczony od soczewki w lokalnej osi pionowej. |
| `commit_max_camera_down_m` | 0,9 m (0,65–0,9) | Górny limit adaptacyjnego progu wynikającego z aktualnego obrysu planszy. |
| `commit_frame_margin_norm` | 0,08 (0,04–0,12) | Margines od brzegu w ułamku całego wymiaru kadru. |
| `commit_stable_duration_s` | 0,5 s (0,3–2) | Wymagana stabilność pozioma przed końcowym LAND. |
| `commit_loss_timeout_s` | 5 s (2–5) | Budżet od ostatniego użytego obrazu do potwierdzenia kontaktu w końcowej fazie, według zegara FC. |
| `commit_max_duration_s` | 8 s (3–10) | Niezależny czas hosta od potwierdzenia końcowego LAND. Musi przewyższać `commit_loss_timeout_s`. |

Kontroler zapisuje poszczególne wyniki w `stability_gates` oraz `stable_for_s`. Oceń strojenie na tych danych wraz z fizycznym ruchem platformy i punktem kontaktu. Do wyznaczania wysokości wyrównania używa przesunięcia soczewki, natomiast próg końcowego LAND odnosi do samej soczewki. Gdy podczas zejścia przestają przechodzić bramki poziome, aktualna zmierzona wysokość staje się wysokością ponownego wyrównania.

W `[rtl_policy]` dostawa ma `enabled=true`, `acquisition_frame_fraction=0.5`, `target_loss_timeout_s=0.5`, `mode_retry_interval_s=0.5` oraz `mode_confirmation_timeout_s=5`. Pierwsza wartość geometryczna oznacza cały kod w centralnych 50% obu wymiarów obrazu. Trzy czasy odnoszą się odpowiednio do utraty wcześniej przejętego celu, ponawiania żądania trybu oraz potwierdzenia przez FC. Źródłem jest `RtlPolicyConfig` i `RtlLandingPolicy` w `gepard_landing/rtl_policy.py`.

`[expected_parameters]` opisuje zgodność z ustawieniami FC. Kalibrowane są przede wszystkim `PLND_CAM_POS_Z` w metrach i `PLND_LAG=0.1 s` jako wartość początkowa opóźnienia toru. Walidator dopuszcza `PLND_LAG` od 0,02 do 0,25 s. `PLND_XY_DIST_MAX=0.5 m` i `PLND_TIMEOUT=0.5 s` są progami natywnego kontrolera precyzyjnego. Dla obecnego aktywnego terminala walidator wymaga `LAND_SPD_MS=0.4`, `GUID_TIMEOUT=0.5` i `PSC_ANGLE_MAX=12`. Zmiana tych trzech wartości obejmowałaby również zmianę kontraktu i ponowną ocenę sterowania. Ograniczenie kąta FC ma wpływ także na inne tryby pozycyjne.

## Identyfikatory i kontrakt komunikacji

| Wartości | Rola i miejsce zmian |
| --- | --- |
| Źródła MAVLink 42/191 FOLLOW, 43/191 lądowanie, 44/191 odbiornik pozy | Adresy procesów. Pierwsze dwa są w TOML, trzecie w `pi_telemetry.py`. Dopasuj je do wolnych adresów sieci. `FOLL_SYSID` musi odpowiadać źródłu FOLLOW. |
| `fc_system=1`, `fc_component=1` | Adres kontrolera. Oba mostki i odbiornik pozy odczytują go z odpowiedniego profilu. |
| UDP 14551, 14552, 14553 | Oddzielne odnogi routera dla FOLLOW, lądowania i synchronizowanej pozy. Dopasuj je spójnie z `config/router-outputs.conf` i `--pose-port`. |
| UDP 15151, 14601 | Lokalny JSON celu i obserwacji lądowania. Producent i odbiornik muszą uzgodnić port oraz wspólny zegar hosta. |
| `car-1`, `landing-pad`, `session`, `seq` | Tożsamość wybranego celu, sesji i kolejność obserwacji. Restart producenta tworzy nową sesję i wymaga restartu odbiornika. |
| `schema_version=1`, `frame=BODY_FRD` | Format danych. Zmiana wymaga zgodnej implementacji po obu stronach. |
| `DICT_5X5_1000`, ID 0 | Rodzina i tożsamość wydruku. Muszą odpowiadać planszy i detektorowi. |
| `GUIDED=4`, `RTL=6`, `LAND=9`, `BRAKE=17`, `ON_GROUND=1`, `IN_AIR=2` | Numery stanów protokołu ArduCopter/MAVLink w kontrolerach. |
| 30, 33, 511 w `pi_telemetry.py` | Identyfikatory `ATTITUDE`, `GLOBAL_POSITION_INT` i komendy `MAV_CMD_SET_MESSAGE_INTERVAL`. Okres żądanych pomiarów wynosi 50 000 µs, czyli 20 Hz. |
| `PLND_ENABLED/TYPE/EST_TYPE=1`, `PLND_OPTIONS=5`, `PLND_STRICT=0`, `PLND_YAW_ALIGN=0` | Kontrakt dostarczonego profilu aktywnego lądowania. Walidator sprawdza ich wartości dokładnie. |
| `PLND_ALT_MIN/MAX=0`, `PLND_RET_MAX=0` | Kontrakt obsługi braku zweryfikowanego dalmierza i utraty celu w tej wersji. |
| `PLND_LAND_OFS_X/Y=0 cm` | Dla kamery centralnej oba przesunięcia wynoszą zero. Walidator wiąże je z `100 × PLND_CAM_POS_X/Y`. |

Rozróżnienie pól jest widoczne w komentarzach kodu oraz w walidatorach `gepard_follow/config.py`, `gepard_landing/bridge.py` i `gepard_landing/terminal.py`. Po kalibracji zachowaj użyte pliki JSON/TOML wraz z logiem próby, aby powiązać odczyty i reakcje sterowania z konkretnym zestawem parametrów.
