# BanditBLE GSF650 - Hardware Setup Guide

## Overview
Assembly, wiring and testing of the **BanditBLE revA board** (30 x 70 mm, git tag `revA`):
- **Crankshaft RPM** via the VR (CKP) sensor and a MAX9924 (engine)
- **Gear position** via the 0-5V gear signal and a resistor divider
- **Speed** (optional) via the bike's speed signal, through a high-impedance input
- **Acceleration** (optional) via an MPU6050 module
- **BLE** link and connection-state LED, driven by a Seeed XIAO nRF52840 Sense

The schematic `kicad/BanditBLE.kicad_sch` is the reference for every part and connection below.
Values marked *(calculated)* come from the schematic or the firmware, not from a measurement.

---

## Bill of Materials (BOM)

### Main Components

| Ref | Qty | Value | Purpose |
|---|---|---|---|
| U1 | 1 | Seeed XIAO nRF52840 Sense | Main microcontroller |
| **12V Power** | | | |
| F1 | 1 | 500mA polyfuse, 1206 (1206L050/24WR) | Overcurrent protection |
| D1 | 1 | SS34, SMA | Reverse polarity protection |
| D2 | 1 | SMBJ16CA, SMB | Transient suppressor (TVS) |
| U2 | 1 | RECOM R-78E5.0-0.5 | 12V to 5V regulator |
| D3 | 1 | SS14, SMA | 5V to XIAO, blocks USB back-feed |
| C1 | 1 | 10µF/50V, 1206 | 12V bypass |
| C2 | 1 | 100nF/50V, 0805 | 12V bypass |
| C3 | 1 | 22µF/10V, 0805 | 5V bypass |
| C4 | 1 | 100nF, 0805 | 5V bypass |
| C5, C6 | 2 | 10µF + 100nF, 0805 | 3.3V bypass |
| **Crankshaft Interface** | | | |
| U3 | 1 | MAX9924AUB, MSOP-10 | VR sensor interface (Mode A2) |
| R10, R11 | 2 | 10kΩ, 0805 | VR+ / VR- series resistors |
| C10 | 1 | 1nF C0G, 0805 | Input filter |
| R14 | 1 | 10kΩ, 0805 | COUT pull-up to 3.3V |
| C14, C13, C15 | 3 | 10nF, 100nF, 1µF, 0805 | MAX9924 bypass (C14 closest) |
| **Gear Interface** | | | |
| R30 | 1 | 68kΩ 1%, 0805 | Divider, top |
| R31 | 1 | 100kΩ 1%, 0805 | Divider, bottom |
| D30 | 1 | BAT54S, SOT-23 | Clamp to 3.3V / GND |
| C30 | 1 | 100nF, 0805 | ADC filter |
| **Speed Interface** | | | |
| R20 | 1 | 100kΩ, 0805 | Series resistor |
| D20 | 1 | BAT54S, SOT-23 | Clamp to 3.3V / GND |
| C20 | 1 | 1nF, 0805 | Input filter |
| **Connection LED** | | | |
| Q1 | 1 | 2N7002, SOT-23 | Low-side driver |
| R50 | 1 | 220Ω, 0805 | LED current limit |
| R51, R52 | 2 | 100Ω, 100kΩ, 0805 | Gate resistor, gate pull-down |
| **Connectors and Button** | | | |
| J1 | 1 | 6-pin header, 2.54mm | Motorcycle harness |
| J2 | 1 | 2-pin female header, 2.54mm | Connection LED |
| J3 | 1 | JST ZH 1.5mm, 5 pins, **B5B-ZR-3.4** | MPU6050 (I2C) |
| J4 | 1 | JST ZH 1.5mm, 3 pins, **B3B-ZR-3.4** | UART |
| SW1 | 1 | SMD button TS-1088-AR02016 | Push button |

The JST headers need the 3.4mm soldering length because the board is 1.6mm thick.
Mating housings: ZHR-5 (J3) and ZHR-3 (J4).

### Do Not Populate (by default)

| Ref | Value | Fit only if |
|---|---|---|
| R21 | 10kΩ, 0805 | The speed sensor is open-collector, with no pull-up on the bike side |
| R40, R41 | 4.7kΩ, 0805 | The MPU6050 module has no I2C pull-ups (GY-521 modules have them) |

### Accessories

| Part | Qty | Purpose |
|---|---|---|
| MPU6050 module (GY-521) | 1 | Accelerometer (optional) |
| 5mm spacers + M2 screws | 2 | MPU6050 module mounting (optional) |
| 3mm red LED | 1 | Connection-state LED |
| 2.54mm headers | 2 x 7 pins | Only if the XIAO is plugged in instead of soldered |
| USB-C cable | 1 | nRF52 programming |
| Multimeter | 1 | Testing (an oscilloscope helps for the pulses) |

---

## Signal Path

```
        MOTORCYCLE            BanditBLE revA                          XIAO

J1-1  +12V ────→ F1 ─→ D1 ─→ (D2 TVS) ─→ U2 5V ─┬─→ D3 ───────────→ 5V pin
                                                └─→ MAX9924, LED

J1-2  GND  ────→ GND plane ───────────────────────────────────────→ GND

J1-3  GEAR ────→ R30 68k ─┬─ R31 100k to GND
                          ├─ D30 clamp, C30 100nF
                          └───────────────────────────────────────→ D0 / A0

J1-4  SPEED ───→ R20 100k ─┬─ D20 clamp, C20 1nF
                           └──────────────────────────────────────→ D1

J1-5  VR+  ────→ R10 10k ─┬─→ IN+ ┌─────────┐
                      C10 1nF     │ MAX9924 │ COUT ─┬─ R14 10k to 3.3V
J1-6  VR-  ────→ R11 10k ─┴─→ IN- └─────────┘       └─────────────→ D6
```

- **MAX9924 Mode A2**: ZERO_EN, INT_THRS and BIAS are tied to GND, and the chip uses its internal 2.5V reference.
- **COUT** is open-drain and pulled up to 3.3V: the XIAO never sees 5V on this pin.
- **SPEED** has no galvanic isolation. The 100kΩ resistor limits the current drawn from the bike's line to about 90µA at 12V *(calculated)*. The signal is not inverted.

---

## Pin Assignment

### XIAO nRF52840 Sense Pinout

| XIAO pin | Name | nRF pin | Signal | `src/config.h` |
|---|---|---|---|---|
| 1 | D0 / A0 | P0.02 | GEAR | `GEAR_PIN` |
| 2 | D1 | P0.03 | SPEED | `WHEEL_INT_PIN` |
| 3 | D2 | P0.28 | LED_CTRL | `CONN_LED_PIN` (active high) |
| 4 | D3 | P0.29 | MPU_INT | `IMU_INT_PIN` (not used by the firmware yet) |
| 5 | D4 | P0.04 | SDA | `IMU_I2C_SDA` |
| 6 | D5 | P0.05 | SCL | `IMU_I2C_SCL` |
| 7 | D6 | P1.11 | CRANK | `CRANKSHAFT_INT_PIN` |
| 8 | D7 | P1.12 | UART RX | - (not used by the firmware yet) |
| 9 | D8 | P1.13 | UART TX | - (not used by the firmware yet) |
| 10 | D9 | P1.14 | free | - |
| 11 | D10 | P1.15 | Button SW1 | `BUTTON_PIN` (not used by the firmware yet, pressed = LOW) |
| 12 | 3V3 | - | 3.3V output | - |
| 13 | GND | - | GND | - |
| 14 | 5V | - | 5V input, from D3 | - |

---

## Connection Details

### 1. J1 - Motorcycle Harness (left edge)

| Pin | Signal | Motorcycle side |
|---|---|---|
| 1 | +12V | 12V **after contact** (switched by the key) |
| 2 | GND | Motorcycle ground |
| 3 | GEAR | Gear position signal, 0-5V (wire to confirm on the service manual) |
| 4 | SPEED | Speed signal, optional (wire to confirm on the service manual) |
| 5 | VR+ | ECU pin 14, CKP+, black/yellow |
| 6 | VR- | ECU pin 31, CKP-, black/red |

Pin 1 is at the top. The pin names are printed on the bottom side.
VR+ and VR- are tapped in parallel with the ECU: do not cut the original wires.

### 2. J2 - Connection LED

| Pin | Signal |
|---|---|
| 1 (top) | Anode (LED+) |
| 2 (bottom) | Cathode (LED-) |

The 220Ω resistor is on the board: connect the LED directly. The LED is on while a BLE client is connected.

### 3. J3 - MPU6050 (I2C)

| Pin | Signal |
|---|---|
| 1 (top) | 3V3 |
| 2 | GND |
| 3 | SDA |
| 4 | SCL |
| 5 | INT |

Check the pin order printed on the module: it may differ from J3.

### 4. J4 - UART (right edge, 3.3V levels)

| Pin | Signal |
|---|---|
| 1 (bottom) | GND |
| 2 | RX (XIAO input) |
| 3 | TX (XIAO output) |

### 5. Test Pads (bottom side)

| Pad | Silkscreen | Signal |
|---|---|---|
| TP1 | IN+ | MAX9924 IN+ (after R10) |
| TP2 | IN- | MAX9924 IN- (after R11) |
| TP3 | OUT | MAX9924 COUT (0-3.3V pulses) |
| TP4 | GND | GND |

VR+ and VR- are measured on J1 pins 5 and 6.
The XIAO SWD signals (GND, RST, CLK, DIO) are on four plated holes under the module.

---

## Board Assembly

```
□ Solder the SMD parts (leave R21, R40 and R41 empty)
  ├─ Check the orientation of U3, D1, D3, D20, D30 and Q1
  └─ Check for solder bridges on U3 (0.5mm pitch)

□ Solder the XIAO BEFORE J3 and J4 (only 0.2mm between housings and pads)
  ├─ Antenna at the bottom edge, USB-C connector pointing up
  ├─ Soldered flat: fill the four SWD holes with solder from the bottom side
  └─ Or plugged in on 2.54mm headers: the SWD holes are then not connected

□ Solder U2, J1, J2, J3 and J4

□ Optional: mount the MPU6050 module on 5mm spacers (2 holes, right side)
```

---

## Firmware

```
pio run -e xiao-ble-sense
pio run -e xiao-ble-sense -t upload --upload-port COMx
pio device monitor -b 115200
```

Replace `COMx` with the port of your XIAO (default in `platformio.ini`: `COM60`).
On USB power alone, the MAX9924 and the connection LED are **not powered**: they need 12V on J1.

---

## Gear Threshold Calibration (required)

The default thresholds do not match the revA divider. With 5V on GEAR *(calculated)*:

```
V(A0) = 5V x 100k / (68k + 100k) = 2.98V
ADC   = 2.98V / 3.6V x 256       = ~211   (8-bit reading, 3.6V ADC range)
```

`DEFAULT_GEAR6` is 234 and neutral is any reading at or above it, so **neutral cannot be detected with the defaults**. The other gears may be wrong too.

1. Key ON, engine stopped. For each gear and neutral, measure the voltage on J1 pin 3.
2. Convert it: `ADC = V(J1 pin 3) x 42.3` *(calculated)*.
3. Set each threshold halfway between two neighbouring positions. The firmware expects readings in the order 1, 2, 3, 4, 5, 6, N:

| Threshold | Between |
|---|---|
| `GEAR1` | 1 and 2 |
| `GEAR2` | 2 and 3 |
| `GEAR3` | 3 and 4 |
| `GEAR4` | 4 and 5 |
| `GEAR5` | 5 and 6 |
| `GEAR6` | 6 and N |

4. Send the values over USB serial or BLE UART, one command per line:

```
$GEAR1=<value>     (same for GEAR2 to GEAR6)
$$                 read all parameters back
$<                 save to flash (otherwise lost at power-off)
```

5. Check each position with `?500` (reports `>gear,rpm` every 500 ms, 0 = neutral). `?0` stops the reports.

`?*500` reports the raw ADC value instead of the gear. The firmware only refreshes this value when the **detected gear changes**, so it can stay frozen while the thresholds are wrong. Do not calibrate from it alone.

---

## Testing Procedure

### Phase 1: Board Verification (not connected to the motorcycle, no USB)

```
□ Visual inspection
  ├─ Parts in the right place and orientation
  ├─ No solder bridges
  └─ R21, R40, R41 not fitted

□ Multimeter, no short circuit
  ├─ J1 pin 1 to GND
  ├─ XIAO 5V pin to GND
  └─ XIAO 3V3 pin to GND

□ Multimeter, resistance (from the schematic)
  ├─ J1 pin 5 to TP1: 10kΩ
  ├─ J1 pin 6 to TP2: 10kΩ
  ├─ J1 pin 3 to XIAO pin 1: 68kΩ
  ├─ J1 pin 4 to XIAO pin 2: 100kΩ
  └─ J1 pin 2 to TP4: ~0Ω
```

### Phase 2: Voltage Test (Key ON, engine stopped)

```
□ Power supply
  ├─ J1 pin 1: battery voltage
  ├─ U2 output: 5V
  ├─ XIAO 5V pin: 5V minus the D3 drop (to be measured)
  └─ XIAO 3V3 pin: 3.3V

□ Gear signal
  ├─ J1 pin 3: 0-5V depending on the gear (to be measured)
  └─ XIAO pin 1: 0.595 x the voltage on J1 pin 3 (calculated)

□ Firmware
  ├─ Serial output ends with "#Bandit BLE...started"
  ├─ With the module: "MPU6050 connection OK!"
  ├─ The phone finds the device "BANDIT"
  └─ The J2 LED turns on when the phone connects, off when it disconnects

□ Calibrate the gear thresholds (see above)
```

### Phase 3: Dynamic Test (engine idling, motorcycle stationary)

```
□ Crankshaft signal
  ├─ TP3 to TP4: 0-3.3V pulses
  ├─ Frequency = RPM x 22 / 60, e.g. 1100 Hz at 3000 rpm (calculated)
  └─ "?500" on the serial port: the RPM field follows the engine speed

□ The motorcycle itself
  ├─ Engine starts and idles as before (the VR sensor is shared with the ECU)
  └─ No dashboard warnings

□ Speed input (if wired)
  └─ BLE app: 0 km/h
```

The RPM value sent by the firmware is the engine speed **divided by 10** (300 = 3000 rpm) *(calculated from `getRPM()`)*. The app must multiply it by 10.

### Phase 4: Rolling Test (motorcycle in motion)

```
□ Gear
  └─ BLE app: correct gear in each position

□ RPM
  └─ BLE app matches the OEM tachometer

□ Speed (if wired)
  ├─ Expected frequency at 50 km/h: ~65 Hz (calculated, see below)
  └─ Note the pulse frequency and the OEM speed to calibrate WHEEL_ABS_TEETH

□ The motorcycle itself
  ├─ OEM speedometer still works normally
  ├─ Brakes (and ABS, if fitted) work normally
  └─ No dashboard warnings
```

**Speed is not usable yet:**
- `WHEEL_ABS_TEETH` (10 pulses per wheel turn, 2150mm tyre) is an estimate for the gearbox speed sensor, still to be calibrated.
- The formula in `getSpeed()` gives about 1/17 of the real speed *(calculated: ~3 km/h at 50 km/h)*. Fix it before validating the speed.
- The speed is only sent over BLE, not in the serial reports.

---

## Troubleshooting Matrix

| Symptom | Cause | Fix |
|---|---|---|
| Nothing works on 12V | No supply | Check J1 pins 1 and 2, then F1, D1 and U2 output |
| Works on USB, RPM = 0 | MAX9924 not powered | Connect 12V on J1 |
| RPM = 0, engine running | No signal from the VR sensor | Check J1 pins 5 and 6, then the pulses on TP3 |
| RPM 10 times too low | Value sent as RPM / 10 | Multiply by 10 in the app |
| Neutral never detected | Default thresholds | Calibrate the gear thresholds |
| Wrong gear | Thresholds not calibrated or not saved | Calibrate, then send `$<` |
| `?*500` value does not change | Only refreshed on a gear change | Measure J1 pin 3 instead |
| Speed = 0 always | No pulses on D1 | Check J1 pin 4. If the sensor is open-collector, fit R21 |
| Speed far too low | `getSpeed()` formula | Fix the firmware (see Phase 4) |
| `MPU6050 connection failed!` | Module missing or miswired | Check J3 and the module pin order |
| Connection LED always off | LED reversed or no 12V | Check the LED polarity and the 5V supply |

---

## Safe Integration Checklist (before first ride)

- [ ] Phases 1 to 3 completed
- [ ] +12V taken after contact (board off when the key is off)
- [ ] Motorcycle battery healthy (12.6V+ with engine off)
- [ ] Original CKP wires intact, engine starts and idles normally
- [ ] Gear thresholds calibrated and saved (`$<`)
- [ ] BLE connection stable (phone connects and reads data)
- [ ] RPM matches the OEM tachometer
- [ ] No dashboard warning lights after integration
- [ ] Brakes and OEM speedometer work normally
- [ ] Harness secured, away from hot and moving parts
- [ ] Road test at low speed (~20 km/h) in parking lot

---

## Final Installation

```
□ Protect the board from moisture and vibration (enclosure or conformal coat)
□ Keep the XIAO antenna (bottom edge) away from metal
□ Keep the USB-C connector reachable for updates
□ Strain relief on the harness
```

---

## Related Files

- `kicad/BanditBLE.kicad_sch` - Schematic, reference for all part values
- `kicad/BanditBLE.kicad_pcb` - Board layout
- `kicad/README.md` - Board description, connectors and mounting notes
- `kicad/fab/` - revA fabrication files and order options
- `doc/` - Datasheets (MAX9924, JST, XIAO)
- `src/config.h` - Firmware pin map and default thresholds
- `README.md` - Serial and BLE protocol
- `TEST_LOG.md` - Test log template (still written for the previous prototype)

---

## Next Steps

1. **Receive the revA boards** and order the parts from the BOM
2. **Assemble** one board
3. **Run Phases 1-2** with the motorcycle parked
4. **Calibrate** the gear thresholds
5. **Run Phase 3** with the engine idling
6. **First ride** (low speed, parking lot)
7. **Document results**

---

Last updated: 2026-12-28
Status: revA boards ordered, not yet assembled or tested
