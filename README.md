# BanditBLE_NRF52

Firmware for a Bluetooth Low Energy (BLE) tachometer designed for the **Suzuki Bandit** motorcycle. Runs on a **nRF52840 MCU**.
Target hardware: the **BanditBLE revA board** with a **Seeed XIAO nRF52840 Sense**.
- Board (KiCad project, connectors): [kicad/README.md](kicad/README.md)
- Assembly, wiring, calibration and tests: [HARDWARE_SETUP.md](HARDWARE_SETUP.md)

`platformio.ini` also has environments for the Makerdiary nRF52840 MDK dongle and the Nordic PCA10059 dongle, but the pins in `src/config.h` are those of the XIAO.


Measures engine RPM via a variable reluctance sensor (VRS) on the crankshaft, reads the current gear from an analog position sensor, measures the vehicle speed and the acceleration (both optional), and streams these values over BLE every 100 ms.

---

## Hardware

| Component | Description |
|---|---|
| MCU | nRF52840 (Seeed XIAO nRF52840 Sense) |
| RPM sensor | Variable reluctance sensor on crankshaft → MAX9924 → `CRANKSHAFT_INT_PIN` (D6) |
| Gear sensor | 0-5 V gear position signal → 68k / 100k divider → `GEAR_PIN` (D0 / A0) |
| Speed sensor (optional) | Speed signal → 100k + clamp → `WHEEL_INT_PIN` (D1) |
| Accelerometer (optional) | MPU6050 on I2C: SDA D4, SCL D5 |
| External flash | P25Q16H 2 MB QSPI (on Seeed XIAO Sense board only) |
| Onboard LEDs | Red = override active, green = USB serial open |
| External LED | `CONN_LED_PIN` (D2), on while a BLE client is connected |

### Build

```
pio run -e xiao-ble-sense
pio run -e xiao-ble-sense -t upload --upload-port COMx
```

---

## RPM Measurement

RPM is measured using a fully hardware-driven pipeline — the CPU is only involved when a timestamp needs to be recorded.

```
VRS sensor → GPIOTE (Hi→Lo edge) → PPI → TIMER2 counter
                                              │ every CRANKSHAFT_TEETH pulses
                                              ▼
                                      TIMER2_IRQHandler
                                      (timestamp in circular buffer)
```

### 1. GPIOTE — Edge detection
Channel 3 of GPIOTE monitors `CRANKSHAFT_INT_PIN` and generates a hardware event on every **falling edge** (Hi→Lo).

### 2. PPI — Zero-CPU routing
PPI channel 0 connects the GPIOTE event directly to `TIMER2 TASKS_COUNT`. Each falling edge increments TIMER2 without CPU involvement.

### 3. TIMER2 — Pulse counter
TIMER2 runs in **counter mode** (8-bit). When the count reaches `CRANKSHAFT_TEETH` (= 22, one crankshaft revolution), it fires a compare interrupt and auto-resets via a SHORT.

### 4. ISR — Circular timestamp buffer
`TIMER2_IRQHandler` records `micros()` into a power-of-2 circular buffer (size `RPM_TIMESTAMP_BUFFER_SIZE` = 4). The head/tail use bitmask arithmetic (`& (RPM_TIMESTAMP_BUFFER_SIZE-1)`) for efficiency. When the buffer is full the oldest entry is overwritten.

### 5. RPM Calculation
Called every `REFRESH_RATE` ms from the main loop:

```
RPM = (size - 1) × 6 000 000 / (t_head - t_tail)
```

- `size - 1` = number of complete revolution intervals in the buffer
- `t_head - t_tail` = elapsed time in microseconds
- Constant `6 000 000 = 60 s/min × 10⁶ µs/s ÷ 10`: **the result is the engine speed divided by 10** (300 = 3000 RPM)

If the last timestamp is older than **250 ms**, the buffer is reset and RPM returns 0 (engine stopped).

---

## Speed Measurement

GPIOTE channel 4 triggers an interrupt on every falling edge of `WHEEL_INT_PIN`, which records `micros()` in a second circular buffer.

```
Speed (km/h) = (size - 1) / WHEEL_ABS_TEETH × WHEEL_CIRCUMF_MM × 3600 / (t_head - t_tail)
```

If the last pulse is older than **500 ms**, the speed returns to 0. Results above 300 km/h are rejected (0).
`WHEEL_ABS_TEETH` (10 pulses per wheel turn) is an estimate and must be calibrated.

---

## Gear Detection

`GEAR_PIN` (A0) reads the gear position signal, which has a different voltage per gear, through a 68k / 100k divider. The ADC is read at 8-bit resolution every `REFRESH_RATE` ms.

| Reading | Gear | Default |
|---|---|---|
| below `GEAR1` | 1 | 102 |
| `GEAR1` to `GEAR2` | 2 | 131 |
| `GEAR2` to `GEAR3` | 3 | 164 |
| `GEAR3` to `GEAR4` | 4 | 195 |
| `GEAR4` to `GEAR5` | 5 | 219 |
| `GEAR5` to `GEAR6` | 6 | 234 |
| `GEAR6` and above | Neutral (0) | — |

The Default column is the upper threshold (`DEFAULT_GEAR1..6` in `config.h`).

**The defaults do not match the revA board.** By calculation, its divider limits the reading to about 211 for 5 V, so neutral is never detected. Calibrate the thresholds as described in [HARDWARE_SETUP.md](HARDWARE_SETUP.md).

A **debounce of 300 ms** (`3 × REFRESH_RATE`) filters transitions before updating the active gear.

---

## BLE

- **Device name**: `BANDIT`
- **Service UUID**: `2E290000-1EF9-11E9-AB14-D663BD873D93`
- **Characteristic UUID**: `2E290001-1EF9-11E9-AB14-D663BD873D93` (Read + Notify)
- **Notification interval**: `BLE_NOTIFY_PERIOD_MS` = 100 ms

### Characteristic payload (11 bytes)

| Bytes | Content | Notes |
|---|---|---|
| 0–1 | RPM (uint16_t LE) | Engine RPM ÷ 10 (300 = 3000 RPM) |
| 2 | Gear (uint8_t) | 0 = neutral, 1–6 = gear position |
| 3–4 | Speed (uint16_t LE) | Vehicle speed in km/h (or 0xFFFF if disabled) |
| 5–6 | AccelX (int16_t LE) | X-axis acceleration in milli-g (or 0xFFFF if disabled) |
| 7–8 | AccelY (int16_t LE) | Y-axis acceleration in milli-g (or 0xFFFF if disabled) |
| 9–10 | AccelZ (int16_t LE) | Z-axis acceleration in milli-g (or 0xFFFF if disabled) |

---

## Accelerometer (Optional)

The firmware supports dual accelerometer configurations via the `ENABLE_ACCELEROMETER` flag in [config.h](config.h).

### Supported IMUs

| IMU | Interface | I2C Bus | Address | Range | Notes |
|---|---|---|---|---|---|
| **LSM6DS3** (default) | Seeed XIAO onboard | Wire1 (I2C1) | 0x6A | ±8g | Software calibration, 104 Hz |
| **MPU6050** | External module (J3) | Wire (I2C0) | 0x68 | ±8g | Software calibration |

### Configuration

In [config.h](config.h):
- Uncomment `#define ENABLE_ACCELEROMETER` to enable
- Select one: `#define IMU_USE_LSM6DS3` OR `#define IMU_USE_MPU6050_DMP`
- `#define IMU_ZERO_CALIB` (MPU6050 only) calibrates at every startup: keep the bike still for the first seconds

### Calibration

Calibration runs **on demand** with the command `$IMU=!`, and at every startup with `IMU_ZERO_CALIB`:

1. Device reads 100 acceleration samples at rest (1 second, 10 ms per sample)
2. Computes average offset for each axis (works at any orientation, gravity included: the values are 0 at rest)
3. Stores offsets in settings as `imu_x`, `imu_y`, `imu_z` (milli-g units)
4. The offsets stay in RAM. `$<` saves them, but the next startup calibration replaces them

`$IMU=!` answers `!IMU,calibrating...`, then `!OK` when it is done. Reports and BLE notifications pause during this second.

It answers `!ERROR,IMU not found` if the IMU was not found at startup or no longer answers, and `!ERROR,IMU calibration failed` if it stops answering during the calibration. The offsets do not change. An IMU connected after startup is only seen after a restart.

**Note:** Calibration works at any bike orientation (upright, kickstand, etc.)

**Usage examples:**
```
$IMU=!                → Calibrate now (the bike must be at rest)
$IMU                  → Read current offsets (response: $IMU=x,y,z)
$IMU=-50,20,-100      → Manually set offsets
$<                    → Save to flash
```

---

## Serial Protocol

Text-based, line-terminated (`\n`). The first character of each line is the opcode.

**All commands work on both Serial (USB) and BLE UART simultaneously.** Responses are sent to both channels if a BLE client is connected.

### USB terminal

The USB serial port runs a terminal with a `bandit>` prompt. Open it with any ANSI terminal (PuTTY, Tera Term, `pio device monitor`) and type the commands below. `help` lists them.

| Key | Action |
|---|---|
| Left, Right, Home, End | Move in the line |
| Backspace, Delete | Delete a character |
| Up, Down | Previous and next commands (the last 6) |
| Page Up, Page Down | Oldest command, back to the line being typed |

Periodic reports, BLE events and responses to BLE commands are printed above the line being typed.

The terminal echoes what it receives and sends escape sequences. For a program that talks to the USB port, comment `ENABLE_USB_CONSOLE` in `config.h`: the port then carries the raw protocol, as BLE UART always does.

### `$` — Parameters

| Command | Description |
|---|---|
| `$$` | Read all parameters |
| `$GEAR1` | Read GEAR1 ADC threshold |
| `$GEAR1=102` | Write GEAR1 ADC threshold |
| `$IMU` | Read accelerometer calibration triplet (format: `$IMU=x,y,z`) |
| `$IMU=50,-20,100` | Write calibration offsets (x, y, z in milli-g) |
| `$IMU=!` | **Calibrate accelerometer** (100 samples, 1 second) |
| `$<` | Save settings to persistent storage |
| `$>` | Load settings from persistent storage |

Response format: `$PARAM=value`

### `?` — Report

Syntax: `?[*][value]`

| Command | Description |
|---|---|
| `?` | Single report: `>gear,rpm` (gear mode) |
| `?*` | Single report: `>*adc,rpm` (raw ADC mode) |
| `?500` | Periodic report every 500 ms (gear mode) |
| `?*500` | Periodic report `>*adc,rpm` every 500 ms (raw ADC mode) |
| `?[*]0` | Stop periodic report |

A single report is followed by `!OK` and does not change a running periodic report.
A periodic report requested over BLE stops when the client disconnects.

### `!` — Override

| Command | Description |
|---|---|
| `!2,350` | Force gear = 2, RPM = 3500 (test mode, RPM ÷ 10) |
| `!!` | Disable override |

When override is active the **red LED** is on and the real sensor inputs are ignored.
An override requested over BLE is disabled when the client disconnects.

### Response tokens

| Prefix | Meaning |
|---|---|
| `!OK` | Command accepted |
| `!ERROR,msg` | Command rejected |
| `>gear,rpm` | Report in gear mode (e.g., `>3,450` = gear 3, 4500 RPM) |
| `>*adc,rpm` | Report in raw ADC mode (e.g., `>*179,450` = ADC 179, 4500 RPM) |
| `#...` | Informational / boot messages |
| `$PARAM=val` | Parameter value |

---

## Settings

Settings are stored as a `settings_t` struct validated by a magic word and version number.

| Field | Default | Description |
|---|---|---|
| `gear1` | 102 | ADC threshold `GEAR1` |
| `gear2` | 131 | ADC threshold `GEAR2` |
| `gear3` | 164 | ADC threshold `GEAR3` |
| `gear4` | 195 | ADC threshold `GEAR4` |
| `gear5` | 219 | ADC threshold `GEAR5` |
| `gear6` | 234 | ADC threshold `GEAR6` |
| `imu_x` | 0 | X-axis accelerometer calibration offset (milli-g) |
| `imu_y` | 0 | Y-axis accelerometer calibration offset (milli-g) |
| `imu_z` | 0 | Z-axis accelerometer calibration offset (milli-g) |

### Storage backends

Controlled by `#define SETTINGS_USE_EXTERNAL_FLASH` in `config.h`:

| Define | Backend | Notes |
|---|---|---|
| defined | P25Q16H QSPI flash | Last 4 KB sector (`0x1FF000`). Sector erased before each write. |
| commented | `BLEBondStore` | nRF SoftDevice internal storage, slot 0. |

`setup()` calls `settings.init()` then `settings.load()`. On first boot (blank flash) settings default to the `DEFAULT_GEARx` values and are written automatically.

---

## Key Compile-time Defines

| Define | File | Default | Description |
|---|---|---|---|
| `CRANKSHAFT_TEETH` | `config.h` | 22 | VRS pulses per crankshaft revolution |
| `REFRESH_RATE` | `main.cpp` | 100 ms | Main loop update interval |
| `BLE_NOTIFY_PERIOD_MS` | `main.cpp` | 100 ms | BLE notification interval |
| `ENABLE_SPEED_SENSOR` | `config.h` | defined | Enable/disable speed measurement |
| `WHEEL_ABS_TEETH` | `config.h` | 10 | Speed pulses per wheel turn (to calibrate) |
| `WHEEL_CIRCUMF_MM` | `config.h` | 2150 | Tyre circumference in mm |
| `ENABLE_ACCELEROMETER` | `config.h` | defined | Enable/disable accelerometer |
| `IMU_USE_LSM6DS3` | `config.h` | defined | Select LSM6DS3 (Seeed onboard) |
| `IMU_USE_MPU6050_DMP` | `config.h` | — | Select MPU6050 (external module) |
| `IMU_ACCEL_SCALE` | `config.h` | 8 | LSM6DS3 range in g: 2, 4, 8 or 16 |
| `IMU_ACCEL_RANGE` | `config.h` | 2 | MPU6050 range: 0=±2g, 1=±4g, 2=±8g, 3=±16g |
| `IMU_DLPF_BW` | `config.h` | 4 | Digital Low Pass Filter mode (MPU6050 only) |
| `DEFAULT_GEAR1..6` | `config.h` | 102–234 | ADC thresholds for gear detection |
| `ENABLE_USB_CONSOLE` | `config.h` | defined | Terminal on the USB serial port (commented: raw protocol) |
| `SETTINGS_USE_EXTERNAL_FLASH` | `config.h` | defined | Select flash vs BLEBondStore |
| `SETTINGS_FLASH_ADDR` | `config.h` | `0x1FF000` | Flash address for settings page |

### Build Configuration Examples

Features are selected with `#define` lines in `src/config.h`, not with `build_flags`:

```cpp
// Disable speed measurement: comment this line
// #define ENABLE_SPEED_SENSOR

// Disable the accelerometer: comment this line
// #define ENABLE_ACCELEROMETER

// Select the accelerometer: uncomment one
// #define IMU_USE_LSM6DS3
#define IMU_USE_MPU6050_DMP
```
