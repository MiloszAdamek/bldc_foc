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
| `F` | Wypisz aktywne błędy |
| `C` | Kasuj błędy (`Clear Faults`) |
| `R` | Restart MCU |

---

## 4. Konfiguracja i programowanie dla danego węzła (Node)

Wszystkie parametry zależne od konkretnego sterownika i silnika są przechowywane w strukturze runtime `ControllerConfig_t` (`g_cfg`, zdefiniowanej w `App/controller_config.h`), dzięki czemu kod `foc_lib` jest wspólny dla wszystkich płytek (i gotowy pod przyszłą zmianę parametrów po CAN).

### Krok 1: Edycja parametrów węzła
Konfiguracja wszystkich 5 sterowników znajduje się w jednym pliku projektu:
`Projects/BLDC_FOC_DRV8353/Core/Inc/node_profiles.h`

Dla każdego węzła (`PROFILE_NODE_1` .. `PROFILE_NODE_5`) ustawiasz:
- `node_id` (CAN ID `1..63`) i `name`,
- `encoder_type` (`ENCODER_INCREMENTAL` lub `ENCODER_AS5048A_ABSOLUTE`),
- `motor` (`pole_pairs`, `torque_constant_kt`, `velocity_constant_kv`, `align_voltage`),
- `gains` (nastawy PI dla prądu, prędkości, pozycji i field weakening),
- `limits` (`voltage_supply`, `current_limit_A`, limity temperatur; `0.0f` w `speed_limit_rpm` i progach OV/UV wylicza wartości domyślne automatycznie),
- `brake_chopper` (`BRAKE_CHOPPER_DISABLED`, `BRAKE_CHOPPER_LAB_25V`, `BRAKE_CHOPPER_BATTERY_13S` lub własne nastawy),
- `drv8353` (konfiguracja drivera — wzmocnienie `CurrentSense` jest automatycznie dopasowywane do `csa_gain`).

### Krok 2: Budowanie wybranego węzła (CMake Presets)
Każdy sterownik ma własny preset w `Projects/BLDC_FOC_DRV8353/CMakePresets.json` (`node1-debug` .. `node5-debug`) oraz osobny katalog wynikowy `build/nodeX-debug/`, co eliminuje pomyłki przy wgrywaniu.

**W VS Code / Antigravity IDE:**
Wybierz preset w pasku CMake Tools (np. `Node 1 (Debug)`) i uruchom **Build**.

**Z terminala** (w katalogu `Projects/BLDC_FOC_DRV8353`):
```powershell
cmake --preset node1-debug
cmake --build --preset node1-debug
```

### Krok 3: Wgrywanie (flashing)
Wynikowy plik binarny dla wybranego węzła znajduje się w:
```text
Projects/BLDC_FOC_DRV8353/build/node<X>-debug/BLDC_FOC_DRV8353.elf
```
Wgraj ten plik na odpowiadającą mu płytkę przez ST-Link (STM32CubeProgrammer / debugger w IDE). Po uruchomieniu sterownik wypisze na UART aktywny profil oraz swoje CAN ID:
```text
=== Controller Profile: NODE_1 (...) (CAN ID: 1) ===
```
