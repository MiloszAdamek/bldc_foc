# `foc_lib` — Biblioteka sterownika BLDC FOC (STM32G474 + DRV8353)

Biblioteka realizująca sterowanie wektorowe (FOC) silnikiem BLDC z regulacją momentu ($I_q$), prędkości i pozycji, obsługą enkodera inkrementalnego oraz absolutnego (AS5048A), brake chopperem, diagnostyką błędów oraz interfejsami UART i CAN (protokół ODrive-style przez `stm32_can_lib`).

---

## 1. Działanie sterownika

### Pętle sterowania (przerwania)
- **Pętla prądowa FOC (`10 kHz`, ADC Injected ISR)**: odczyt prądów fazowych i enkodera, transformacje Clarke/Park, regulatory PI dla $I_d/I_q$, ograniczenie prądu/napięcia, modulacja SVPWM (`active_algorithm.Update()` uruchamiane wyłącznie w stanie `STATE_RUN`).
- **Pętla prędkości i watchdog CAN (`1 kHz`, TIM)**: estymacja prędkości, regulator PI prędkości (z opcjonalną rampą), watchdog komunikacji CAN.
- **Pętla pozycji (`200 Hz`, TIM)**: regulator PI pozycji sterujący referencją prędkości.
- **Brake chopper (`1 kHz`, TIM)**: regulacja PI napięcia szyny DC z histerezą i zabezpieczeniem termicznym (włączany w konfiguracji profilu).
- **Pętla główna `while(1)`**: obsługa błędów sprzętowych (`MotorControl_OnFaultDetected()`), wykonywanie kalibracji (`MotorControl_Process()`), CLI UART (`Commander_Process()`) oraz wysyłanie ramek CAN Heartbeat / Telemetria.

---

## 2. Maszyna stanów i alignment

Sterownik pracuje w 4 aktywnych stanach (`g_motor_state`):

| Stan | PWM / Stopień mocy | Opis |
| :--- | :--- | :--- |
| **`STATE_IDLE`** | Wyłączone | Stan po resecie, po `Stop` i po udanej kalibracji. Działają pomiary ADC, ochrona VBUS/temp i CAN Heartbeat/Telemetria. |
| **`STATE_ALIGNMENT`** | Sterowane przez `motor_alignment.c` | Trwa procedura kalibracji sensora w `while(1)`. Wyjście SVPWM z pętli FOC jest zablokowane. |
| **`STATE_RUN`** | Włączone | Aktywna pętla FOC (tryb momentu, prędkości lub pozycji). |
| **`STATE_FAULT`** | Wyłączone | Zablokowany po błędzie. Komendy startu i ruchu są ignorowane do czasu skasowania błędów. |

### Zasady kalibracji (alignmentu)
1. **Po resecie MCU alignment nie uruchamia się automatycznie** — sterownik startuje w `STATE_IDLE` (`aligned = false`).
2. **Próba startu bez kalibracji** (`X`, `V`, `T`, `P` po UART lub `CLOSED_LOOP` / `VEL` / `TORQUE` po CAN) zgłasza błąd `MOTOR_FAULT_NOT_ALIGNED` (bit 14) i przechodzi w `STATE_FAULT`.
3. **Uruchomienie kalibracji na żądanie**:
   - **UART (Slave)**: komenda `A`
   - **CAN**: `ODRIVE_SET_AXIS_REQUESTED_STATE` (`0x07`) z wartością `7` (`AXIS_STATE_ENCODER_OFFSET_CALIBRATION`) lub `3` (`AXIS_STATE_FULL_CALIBRATION_SEQUENCE`)
   - **UART (Master)**: komenda `K <id>` lub `S <id> 7`
4. Żądanie ustawia flagę w `MotorControl_RequestCalibration()` (bezpieczne w ISR CAN), a właściwa procedura `MotorAlignment_AlignSensor()` wykonuje się w pętli głównej `MotorControl_Process()`. Po zakończeniu stopień mocy zostaje wyłączony i sterownik wraca do `STATE_IDLE` (lub `STATE_FAULT` w razie błędu enkodera). Kalibrację można wywołać ponownie w dowolnym momencie (rekalibracja).

---

## 3. Komendy UART (Slave Commander)

| Komenda | Działanie |
| :--- | :--- |
| `A` | Kalibracja / alignment sensora |
| `X` | Start silnika (`STATE_RUN`, wymaga wykonanego alignmentu) |
| `B` | Stop silnika (`STATE_IDLE`) |
| `V <rpm>` | Zadaj prędkość [RPM] |
| `T <amps>` | Zadaj prąd momentu $I_q$ [A] |
| `P <rad>` | Zadaj pozycję [rad] |
| `L <rpm> <amps>` | Ustaw limity prędkości i prądu |
| `I` | Wypisz aktywną konfigurację (`ControllerConfig_Print()`) |
| `G <name\|hex\|list>` | Odczytaj parametr (lub wypisz listę parametrów) |
| `M <name\|hex> <val>` | Zmień parametr w RAM i zaaplikuj (tylko poza `RUN`/`ALIGNMENT`) |
| `U <profil\|list>` | Załaduj profil z `motor_driver_config` do RAM i zaaplikuj |
| `S` | Zapisz pełną aktywną konfigurację do Flasha (tylko poza `RUN`/`ALIGNMENT`) |
| `D` | Przywróć domyślny preset z kompilacji i wykasuj stronę konfiguracji we Flashu |
| `step <d\|q> <A> [ms] [csv]` | Test odpowiedzi skokowej pętli prądu 10 kHz (metryki + wykres ASCII; `step csv` zrzuca ostatni bufor) |
| `F` | Wypisz aktywne błędy |
| `C` | Kasuj błędy (`Clear Faults`) |
| `R` | Restart MCU |

---

## 4. Konfiguracja i programowanie dla danego węzła (Node)

Wszystkie parametry zależne od konkretnego sterownika i silnika są przechowywane w strukturze runtime `ControllerConfig_t` (`g_cfg`, API w `App/controller_config.h`), a ich typy, lista parametrów (X-Macro `FOC_PARAM_LIST`), topologia robota oraz profile węzłów znajdują się we wspólnym submodułe **`libs/motor_driver_config`** (współdzielonym z Masterem bez konieczności dołączania `foc_lib`).

### Krok 1: Edycja parametrów węzła i topologii
- **Profile węzłów i silników**: `libs/motor_driver_config/src/node_profiles.c` (oraz szablony DRV8353/brake choppera w `libs/motor_driver_config/inc/node_profiles.h`).
- **Role robota i mapowanie CAN Node ID**: `libs/motor_driver_config/inc/robot_topology.h` i `src/robot_topology.c`.
- **Dodanie nowego parametru**: 1 pole w `ControllerConfig_t` (`foc_config_types.h`) + 1 linia w `FOC_PARAM_LIST` (`foc_param_defs.h`) — automatycznie trafia do protokołu CAN, tabeli deskryptorów Slave i `SlaveDriver_UploadProfile()` na Masterze.

Dla każdego węzła (`PROFILE_NODE_1` .. `PROFILE_NODE_5`, oraz szablonów `PROFILE_M8325S`, `PROFILE_D5312S`, `PROFILE_TL50M10`, `PROFILE_GM2804`, `PROFILE_TEST`) ustawiasz:
- `node_id` (CAN ID `1..63`) i `name`,
- `encoder_type` (`ENCODER_INCREMENTAL` lub `ENCODER_AS5048A_ABSOLUTE`),
- `motor` (`pole_pairs`, `torque_constant_kt`, `velocity_constant_kv`, `align_voltage`),
- `gains` (nastawy PI dla prądu, prędkości, pozycji i field weakening),
- `limits` (`voltage_supply`, `current_limit_A`, limity temperatur; `0.0f` w `speed_limit_rpm` i progach OV/UV wylicza wartości domyślne automatycznie),
- `brake_chopper` (`BRAKE_CHOPPER_DISABLED`, `BRAKE_CHOPPER_LAB_25V`, `BRAKE_CHOPPER_BATTERY_13S` lub własne nastawy),
- `drv8353` (konfiguracja drivera — wzmocnienie `CurrentSense` jest automatycznie dopasowywane do `csa_gain`).

### Krok 2: Budowanie wybranego węzła (CMake Presets)
Każdy sterownik ma własny preset w `projects/BLDC_FOC_DRV8353/CMakePresets.json` (`node1-debug` .. `node5-debug`, `DS5312S-debug`, `Debug`, `Release`) oraz osobny katalog wynikowy `build/<preset>/`, co eliminuje pomyłki przy wgrywaniu.

**W VS Code / Antigravity IDE:**
Wybierz preset w pasku CMake Tools (np. `Node 1 (Debug)`) i uruchom **Build** (lub `F5` z konfiguracją `STM32Cube: Launch ST-Link GDB Server`).

**Z terminala** (w katalogu `projects/BLDC_FOC_DRV8353`):
```powershell
cube-cmake --preset node1-debug
cube-cmake --build --preset node1-debug
```

### Krok 3: Wgrywanie (flashing)
Wynikowy plik binarny dla wybranego węzła znajduje się w:
```text
projects/BLDC_FOC_DRV8353/build/<preset>/BLDC_FOC_DRV8353.elf
```
Wgraj ten plik na odpowiadającą mu płytkę przez ST-Link (`STM32Cube: Launch ST-Link GDB Server` automatycznie wybiera `.elf` aktywnego presetu; konfiguracja `Cortex Debug` wskazuje na sztywno `build/Debug/`). Po uruchomieniu sterownik wypisze na UART aktywny profil, źródło konfiguracji (`DEFAULT` lub `FLASH`) oraz swoje CAN ID:
```text
=== Controller Profile: NODE_2 (Drive / M8325S) (CAN ID: 2, source: DEFAULT) ===
```

---

## 5. Zmiana parametrów w locie (CAN) i zapis do Flasha

### Zmiana parametrów w RAM (runtime)
- Parametry można odczytywać (`DRV_GET_PARAM`) i zmieniać (`DRV_SET_PARAM` + `DRV_CONFIG_CMD: APPLY`) po CAN z Mastera, gdy sterownik **nie** jest w stanie `STATE_RUN` ani `STATE_ALIGNMENT` (w `STATE_IDLE` oraz `STATE_FAULT` zmiana jest dozwolona — umożliwia to np. zmianę progów napięcia po przełączeniu zasilania z 13S na zasilacz 25 V, a następnie wywołanie `Clear Faults`).
- Zmiana samego `CAN_PARAM_LIMIT_VOLTAGE_SUPPLY` (`0x0300`) automatycznie i bez pośredniego zerowania przelicza `overvoltage_threshold` (`1.20 × Vbus`), `undervoltage_threshold` (`0.70 × Vbus`) oraz auto-wyliczany `speed_limit_rpm`.
- Zmiany przez `SET_PARAM` / `APPLY` oraz `SlaveDriver_UploadProfile()` działają **wyłącznie w RAM** — nie zużywają cykli Flash i znikają po resecie, dopóki nie zostanie wydana wyraźna komenda zapisu.

### Zapis pełnej konfiguracji do Flasha (STM32G474RE)
- Ostatnie **4 KB Flasha** (`0x0807F000`–`0x0807FFFF`) są zarezerwowane w linkerze `STM32G474XX_FLASH.ld` jako sekcja `FLASH_CONFIG` (`FLASH` skrócono do `508K`).
- Obsługiwane są automatycznie oba tryby banków STM32G474 (`FLASH->OPTR & FLASH_OPTR_DBANK`):
  - **Dual Bank** (strony 2 KB): Bank 2, Page 126 (`0x0807F000`),
  - **Single Bank** (strony 4 KB): Bank 1, Page 127 (`0x0807F000`).
- Zapisywany jest cały `ControllerConfig_t` jako rekord 8-bajtowo wyrównany (`FLASH_TYPEPROGRAM_DOUBLEWORD`) z polami `magic` (`"FOC1"`), `version`, `payload_size` oraz programową sumą kontrolną **CRC32**. Pole `name` jest przed zapisem zerowane (`NULL`), aby nie zapisywać surowego wskaźnika do `.rodata`.
- Jeśli zawartość Flasha jest już identyczna z `g_cfg`, kasowanie i zapis są pomijane.

### Kiedy następuje zapis i odczyt z Flasha
1. **Zapis (tylko na wyraźną komendę, gdy silnik stoi)**:
   - **CAN (Master)**: `SlaveDriver_SaveConfig(role, 500)` (`CAN_CONFIG_CMD_SAVE_FLASH = 3`), komenda CLI `P <id>` albo `U <id> <profil> save` (zapis tylko po pomyślnej weryfikacji całego profilu).
   - **UART (Slave)**: komenda `S`.
   - Przed zapisem wywoływane jest `MotorControl_ApplyConfig()` — jeśli walidacja lub konfiguracja sprzętowa (np. DRV8353) nie powiedzie się, Flash nie zostanie nadpisany.
2. **Odczyt przy starcie (`ControllerConfig_Init`)**:
   - Jeśli we Flashu jest poprawny rekord (`magic`, `version`, `payload_size`, `CRC32`), ładowany jest do `g_cfg` z zachowaniem `node_id` z wgranego presetu CMake i nazwą `"FLASH (saved)"`.
   - W przeciwnym razie (czysty Flash lub zmieniona `CFG_FLASH_VERSION`) ładowany jest domyślny profil z presetu CMake.
3. **Powrót do ustawień fabrycznych (`CAN_CONFIG_CMD_LOAD_DEFAULTS`)**:
   - Komenda `D <id>` na Masterze lub `D` na UART Slave'a przywraca domyślny profil z presetu w RAM, aplikuje go i **kasuje stronę Flasha**, dzięki czemu kolejne restarty wracają do presetu z kompilacji.
