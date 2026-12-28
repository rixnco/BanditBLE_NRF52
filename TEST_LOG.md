# BanditBLE Hardware Testing Log

Template for the **BanditBLE revA board**. The procedures are explained in `HARDWARE_SETUP.md`.
Values marked *(calculated)* come from the schematic or the firmware, not from a measurement.

**Date**: _______________  
**Tester**: _______________  
**Motorcycle**: Suzuki GSF650 / _______________  
**Location**: _______________  
**Board number**: _______________  
**Firmware commit**: _______________

---

## Pre-Assembly Checklist

- [ ] All parts received and verified against the BOM (`HARDWARE_SETUP.md`)
- [ ] Bare board inspected (no scratches, shorts or broken tracks)
- [ ] XIAO nRF52840 Sense tested with USB (bootloader works)
- [ ] Multimeter battery fresh and working
- [ ] Motorcycle battery healthy (test with multimeter)

---

## PHASE 1: Board Verification (Not Connected to the Motorcycle, No USB)

### Visual Inspection

```
Assembly
  └─ U3 (MAX9924) orientation correct, no bridges: ☐ YES ☐ NO
  └─ D1, D3 orientation correct (stripe = cathode): ☐ YES ☐ NO
  └─ D20, D30, Q1 seated correctly: ☐ YES ☐ NO
  └─ R21, R40, R41 not fitted: ☐ YES ☐ NO

XIAO
  └─ Antenna at the bottom edge, USB pointing up: ☐ YES ☐ NO
  └─ Mounting: ☐ Soldered flat ☐ On headers
```

### Resistance Testing (Multimeter)

| Connection | Expected | Measured | Pass? |
|---|---|---|---|
| J1 pin 1 (+12V) to GND | No short | ______ | ☐ |
| XIAO 5V pin to GND | No short | ______ | ☐ |
| XIAO 3V3 pin to GND | No short | ______ | ☐ |
| J1 pin 2 to TP4 (GND) | ~0Ω | ______ Ω | ☐ |
| J1 pin 3 (GEAR) to XIAO pin 1 | 68kΩ | ______ Ω | ☐ |
| J1 pin 4 (SPEED) to XIAO pin 2 | 100kΩ | ______ Ω | ☐ |
| J1 pin 5 (VR+) to TP1 (IN+) | 10kΩ | ______ Ω | ☐ |
| J1 pin 6 (VR-) to TP2 (IN-) | 10kΩ | ______ Ω | ☐ |

**Result**: ☐ PASS ☐ FAIL

---

## PHASE 2: Voltage Test (Motorcycle Key ON, Engine Stopped)

**Time**: _______________  
**Battery Voltage**: ______ V

### Power Supply Check

| Test Point | Expected | Measured | Pass? |
|---|---|---|---|
| J1 pin 1 | Battery voltage | ______ V | ☐ |
| J1 pin 1, key OFF | 0V | ______ V | ☐ |
| U2 output | 5V | ______ V | ☐ |
| XIAO 5V pin | 5V minus the D3 drop | ______ V | ☐ |
| XIAO 3V3 pin | 3.3V | ______ V | ☐ |

### Serial Monitor Check

```
Connect USB to the XIAO, open a serial terminal (115200 baud)
Copy output below:
_________________________________________________
_________________________________________________
_________________________________________________

Expected: ends with "#Bandit BLE...started"
          "MPU6050 connection OK!" (if the module is fitted)

Result: ☐ PASS ☐ FAIL
```

### BLE and Connection LED

| Check | Expected | Observed | Pass? |
|---|---|---|---|
| Phone scan | Device "BANDIT" found | ______ | ☐ |
| J2 LED, phone connected | ON | ______ | ☐ |
| J2 LED, phone disconnected | OFF | ______ | ☐ |

### Gear Calibration

ADC *(calculated)* = voltage on J1 pin 3 x 42.3. Read the raw ADC with `?*500`, stop with `?0`.

| Position | J1 pin 3 | ADC (calculated) | ADC (`?*500`) |
|---|---|---|---|
| Gear 1 | ______ V | ______ | ______ |
| Gear 2 | ______ V | ______ | ______ |
| Gear 3 | ______ V | ______ | ______ |
| Gear 4 | ______ V | ______ | ______ |
| Gear 5 | ______ V | ______ | ______ |
| Gear 6 | ______ V | ______ | ______ |
| Neutral | ______ V | ______ | ______ |

| Threshold | Between | Value set |
|---|---|---|
| `GEAR1` | 1 and 2 | ______ |
| `GEAR2` | 2 and 3 | ______ |
| `GEAR3` | 3 and 4 | ______ |
| `GEAR4` | 4 and 5 | ______ |
| `GEAR5` | 5 and 6 | ______ |
| `GEAR6` | 6 and N | ______ |

- [ ] Thresholds saved with `$<` and still correct after a power cycle
- [ ] Every position reported correctly with `?500` (0 = neutral)

### Accelerometer (if fitted)

| Check | Expected | Observed | Pass? |
|---|---|---|---|
| Board at rest since power-on | X, Y, Z close to 0 on the BLE app | ______ | ☐ |
| Board turned upside down | The vertical axis changes by ~2000 milli-g *(calculated)* | ______ | ☐ |

**Result**: ☐ PASS ☐ FAIL

---

## PHASE 3: Dynamic Test (Engine Idling, Motorcycle Stationary)

**Time**: _______________  
**Engine Status**: Idling at ______ RPM (OEM tachometer)  
**Environmental**: Temperature ______°C, Humidity ______%

### Crankshaft Signal (TP3 to TP4)

| Measurement | Tool | Expected | Measured | Pass? |
|---|---|---|---|---|
| Frequency | Oscilloscope or freq counter | RPM x 22 / 60 *(calculated)* | ______ Hz | ☐ |
| Voltage swing | Oscilloscope | 0-3.3V | 0-______ V | ☐ |
| Signal quality | Oscilloscope | Clean square | ☐ Good ☐ Noisy | ☐ |

### Crankshaft RPM Output

The firmware sends the engine speed divided by 10 (300 = 3000 rpm).

| Parameter | Expected | Measured | Pass? |
|---|---|---|---|
| RPM field (serial, `?500`) | OEM RPM / 10 | ______ | ☐ |
| RPM on BLE app | OEM RPM | ______ RPM | ☐ |
| Consistency | Stable at idle | Variance: ______ | ☐ |

### Speed Input (Wheel Stopped, if Wired)

| Measurement | Expected | Measured | Pass? |
|---|---|---|---|
| J1 pin 4 voltage | To be measured | ______ V | - |
| Speed on BLE app | 0 km/h | ______ km/h | ☐ |

### Motorcycle

| Check | Expected | Observed | Pass? |
|---|---|---|---|
| Engine start and idle | Same as before | ______ | ☐ |
| Dashboard warnings | None | ______ | ☐ |

**Result**: ☐ PASS ☐ FAIL

---

## PHASE 4: Rolling Test (Constant Speed Cruise)

### Test Parameters

- **Target Speed**: 50 km/h  
- **Test Duration**: 5 minutes minimum  
- **Road Conditions**: Safe, empty parking lot or test track  
- **Time**: _______________  

### Data Collection (every 30 seconds)

| Time | OEM Speed | BLE Speed | Delta | RPM | Gear | Pass? |
|---|---|---|---|---|---|---|
| 0:00 | _____ | _____ | _____ | _____ | _____ | ☐ |
| 0:30 | _____ | _____ | _____ | _____ | _____ | ☐ |
| 1:00 | _____ | _____ | _____ | _____ | _____ | ☐ |
| 1:30 | _____ | _____ | _____ | _____ | _____ | ☐ |
| 2:00 | _____ | _____ | _____ | _____ | _____ | ☐ |

**Average Delta**: ______ km/h  
**% Error**: ______ %

### Speed Sensor Calibration

`WHEEL_ABS_TEETH` (10 pulses per wheel turn) is an estimate. At a constant 50 km/h:

```
Expected frequency = 50 / 3.6 / 2.15m x 10 = ~65 Hz (calculated)

Measured frequency: ______ Hz
Real speed (GPS):   ______ km/h

Pulses per wheel turn = frequency x 2.15 x 3.6 / speed = ______
```

### Brakes, Speedometer and Warning Lights

```
  □ Brakes (and ABS, if fitted) work normally: ☐ YES ☐ NO
  □ OEM speedometer works normally: ☐ YES ☐ NO
  □ Warning lights OFF: ☐ YES ☐ NO
  □ Other: ___________________________
```

**Result**: ☐ PASS ☐ FAIL

---

## PHASE 5: Extended Validation (Optional)

### Speed Range Test

| Speed | OEM Value | BLE Value | Delta | Error % | Pass? |
|---|---|---|---|---|---|
| 20 km/h | _____ | _____ | _____ | _____ % | ☐ |
| 50 km/h | _____ | _____ | _____ | _____ % | ☐ |
| 80 km/h | _____ | _____ | _____ | _____ % | ☐ |
| 100 km/h | _____ | _____ | _____ | _____ % | ☐ |
| 120 km/h | _____ | _____ | _____ | _____ % | ☐ |

### Acceleration / Deceleration Response

```
Acceleration:
  └─ BLE speed follows smoothly: ☐ YES ☐ NO
  └─ No glitches in data: ☐ YES ☐ NO
  └─ RPM correlates with speed: ☐ YES ☐ NO

Deceleration (engine braking):
  └─ Speed drops smoothly: ☐ YES ☐ NO
  └─ Gear detection accurate: ☐ YES ☐ NO
```

### Environmental Tolerance

```
Test in various conditions:
  □ Full sunlight: ☐ Works ☐ Fails
  □ Heavy rain: ☐ Works ☐ Fails
  □ Cold (~5°C): ☐ Works ☐ Fails
  □ Heat (~35°C): ☐ Works ☐ Fails
  □ High vibration (rough road): ☐ Works ☐ Fails
```

**Result**: ☐ PASS ☐ FAIL

---

## FINAL ASSESSMENT

### Overall Result

```
☐ PASS - All phases completed, no critical issues
☐ PASS WITH NOTES - Minor issues documented below
☐ FAIL - See issues section
```

### Issues Encountered

```
Issue 1: ___________________________________________________________
  └─ Impact: ☐ Critical ☐ Major ☐ Minor
  └─ Solution: _____________________________________________________

Issue 2: ___________________________________________________________
  └─ Impact: ☐ Critical ☐ Major ☐ Minor
  └─ Solution: _____________________________________________________

Issue 3: ___________________________________________________________
  └─ Impact: ☐ Critical ☐ Major ☐ Minor
  └─ Solution: _____________________________________________________
```

### Changes for the Next Board Revision

```
_________________________________________________________________
_________________________________________________________________
```

---

## Sign-Off

**Tester Name**: _______________  
**Date**: _______________  
**Signature**: _______________  

**Reviewed By**: _______________  
**Review Date**: _______________  

---

## Attachments

- [ ] Photos of the assembled board
- [ ] Screenshots of BLE app data
- [ ] Oscilloscope capture (signal waveform)
- [ ] Serial log
- [ ] Notes from observations

---

**End of Test Log**
