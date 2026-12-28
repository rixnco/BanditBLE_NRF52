# BanditBLE GSF650 – KiCad project

KiCad project for the BanditBLE board, built from the spec in `../CLAUDE.md`, `src/config.h` and the MAX9924 datasheet.

Open `BanditBLE.kicad_pro` in KiCad 10 or newer (the files are in KiCad 10 format).

| File | Contents |
|---|---|
| `BanditBLE.kicad_sch` | Full schematic (A3, one sheet) |
| `BanditBLE.kicad_pcb` | **30 × 70 mm**, 2 layers. Fully routed, GND pour on both layers, DRC clean |
| `BanditBLE.kicad_sym`, `BanditBLE.pretty/` | Project symbols (XIAO nRF52840, MAX9924), XIAO hybrid footprint, MPU6050 area footprint (21 × 16 mm), 2.0 mm mounting hole |
| `BanditBLE.3dshapes/` | 3D models: XIAO nRF52840 Sense (from `doc/`, re-oriented to match the footprint), JST ZH headers J4 and J3 (KiCad ships none: official JST models from `doc/jst/`, re-oriented to match the footprints) |
| `BanditBLE_schematic.pdf`, `BanditBLE_pcb_preview.png` | Quick-look exports of the **first, unrouted version** (outdated: re-export from KiCad) |
| `fab/` | revA fabrication files sent to Seeed Fusion (git tag `hw-revA`): zip, Gerbers, order options |
| `generator/` | Python scripts that produced the files (`design.py` holds every part and net) |

## Board layout (x from the left edge, y from the top edge)

| Item | Side | Position |
|---|---|---|
| J1 harness header, 6 × 2.54 mm | top | left edge, x = 1.9, pins 1→6 top to bottom |
| 12 V input protection (F1, D1, D2) | top | top-left corner, stacked F1, D1, D2 (y = 2.5 / 5.5 / 9.75) |
| MAX9924 (U3) + its 0805 parts | top | lower left, facing J1 VR+ / VR− |
| R-78E 5 V regulator (U2) + C1–C4 | top | upper edge, x ≈ 11.5…23.5 (tall part, kept outside the MPU area) |
| SW1 push button, SMD 4 × 3 mm, 2 pads (XUNPU TS-1088-AR02016, 2.0 mm high) | top | upper edge, x ≈ 35.4, right next to D3, just outside the MPU area |
| D3 (5 V to the XIAO) | top | upper edge, x ≈ 27, right of U2 |
| J2 LED female header, 2 pins | top | x = 24, top-down, centred on the board height (pins at y = 13.73 / 16.27) |
| MPU6050 area 16 × 21 mm (H1) | top | x 26…42, y 4.5…25.5. Holes Ø 2.0 mm in its right corners: (39.46, 7.04) and (39.46, 22.96) |
| LED driver (Q1, R51, R52) | top | inside the MPU area, lower part (y ≈ 22.5). R50 is above J2, slightly to the right |
| I²C pull-ups (R40/R41, DNP) | top | x ≈ 40, left of J3 |
| Speed input (R20, D20, C20, R21 DNP) | top | inside the MPU area, middle (y ≈ 15) |
| J3 MPU6050 I²C connector, JST ZH 1.5 mm, 5 pins (**B5B-ZR-3.4**, vertical) | top | x = 44.44, between the MPU area and the XIAO, pin 1 (3V3) at the top |
| XIAO nRF52840 (U1) | top | right end, vertical: antenna at the bottom edge, USB-C pointing up, 7.7 mm inside the outline |
| USB access area | both | x 49.6…62.6, y 0…7.7: kept free of parts and tracks for the USB plug |
| J4 UART connector, JST ZH 1.5 mm, 3 pins (**B3B-ZR-3.4**, vertical) | top | right edge, x = 67.75, pin 1 (GND) at the bottom. The housing is flush with the board edge |
| C5/C6 3V3 decoupling | top | right edge, next to the XIAO 3V3 and GND pins |
| `XIAO_ANTENNA` keepout | both | x 50.1…62.1, y 25.95…30: no pour, tracks or vias under the XIAO antenna |
| Gear divider (R30, R31, D30, C30) | top | inside the MPU area, upper part (y ≈ 8.75) |
| TP1–TP4 test pads (Ø 1.5 mm) | **bottom** | TP1 (8.75, 16.5), TP2 (8.75, 23.5), TP3 (17.5, 24.25), TP4 (13, 27) |
| Main board holes H2–H5, Ø 2.0 mm | — | corners, 2 mm from the edges |

Bottom side rule: no component closer than 3 mm to the top and bottom edges (all bottom courtyards within y 3…27). The flat test pad TP4 is the only exception.

The MPU board sits 5 mm above the main board on spacers and has no parts underneath, so low SMD parts (< ~4 mm) are allowed in its area. Only the spacers (Ø 5 mm, top) and screw heads (Ø 4.4 mm, bottom) are kept clear.

## Harness connector J1

| Pin | Signal |
|---|---|
| 1 | +12 V after contact |
| 2 | GND |
| 3 | GEAR, 0–5 V |
| 4 | SPEED (optional) |
| 5 | VR+ (ECU pin 14, CKP+ B/Y) |
| 6 | VR− (ECU pin 31, CKP− B/R) |

The pin names are printed on the bottom side.

## JST ZH connectors J4 and J3

The board is 1.6 mm thick: order the headers with the 3.4 mm soldering length, **B3B-ZR-3.4** (J4) and **B5B-ZR-3.4** (J3). JST specifies the plain B3B-ZR / B5B-ZR (2.7 mm) for boards of 0.6 to 1.2 mm. Mating housings: ZHR-3 and ZHR-5.

## UART connector J4

| Pin | Signal |
|---|---|
| 1 | GND |
| 2 | RX (XIAO input, D7) |
| 3 | TX (XIAO output, D8) |

3.3 V levels. The firmware does not use it yet: call `Serial1.setPins(7, 8)` (RX, TX) before `Serial1.begin()`, because the default TX pin (D6) is used by CRANK.

## Test pads (bottom side)

`TP1 IN+  TP2 IN−  TP3 OUT (MAX9924 COUT)  TP4 GND`. The silkscreen shows the signal names.
VR+ and VR− are measured on J1 pins 5 and 6.

## Blocks

- **Power**: J1-1 12 V (net 12V_IN) → F1 1206L050/24WR polyfuse (12V_F) → D1 SS34 (reverse polarity) → D2 SMBJ16CA TVS → U2 RECOM R-78E5.0-0.5 → +5 V (MAX9924, LED) → D3 SS14 → XIAO 5V pin.
  D3 stops USB VBUS from back-feeding the regulator. On USB alone, the MAX9924 and the LED are unpowered. The R-78E accepts 7–28 V input.
- **Crank (VR)**: J1-5/6 → 10k/10k + 1 nF → MAX9924 Mode A2 (datasheet fig. 3: ZERO_EN = INT_THRS = BIAS = GND, internal 2.5 V reference). VCC bypass: C14 10 nF (closest), C13 100 nF, C15 1 µF. All resistors 0805.
  COUT is open-drain, pulled up to **3V3** (R14), so the nRF52 never sees 5 V. Input impedance is high (10k + 100k internal), so tapping the CKP in parallel with the ECU is fine.
- **Speed (optional)**: J1-4 → R20 100k → D1, with a BAT54S clamp (D20) to 3V3/GND and C20 1 nF to GND.
  High-impedance input: it draws only ~90 µA from the bike's speed line at 12 V, so it does not disturb the speedometer. 5 V or 12 V pulses are clamped to the 3V3 rail. τ = 0.1 ms, much shorter than the ~15 ms between pulses at 50 km/h (calculated with the 10 pulses per wheel turn of `src/config.h`, still to be calibrated). The signal is **not inverted**.
  R21 10k (pull-up from SPEED_IN to 3V3) is **DNP**: fit it only if the speed sensor is open-collector with no pull-up on the bike side.
- **Gear (0–5 V)**: J1-3 → fixed divider R30 68k / R31 100k (1 %) → A0. Ratio 0.595: 5 V gives 2.98 V, and 5.5 V (ECU sensor supply at +10 %) gives 3.27 V.
  It loads the ECU signal with only ~30 µA. The BAT54S clamps A0 to 3V3/GND, and C30 100 nF gives the ADC a low-impedance source (Thevenin ~40k, τ ≈ 4 ms).
  **Recalibrate the gear thresholds** (voltage on A0 = 0.595 × input voltage), see `../HARDWARE_SETUP.md`.
- **Connection-state LED**: J2 female header, pin 1 anode (top), pin 2 cathode. Driven by D2 through a 2N7002 on the low side (R51 100 Ω gate, R52 100k pull-down), powered from +5 V through R50 220 Ω (~13 mA for a red 3 mm LED).
- **Button**: SW1 connects D10 to GND when pressed. It has no external pull-up: the firmware must use `INPUT_PULLUP` and debounce it.
- **IMU**: J3 `3V3 GND SDA SCL INT`. R40/R41 4.7k I²C pull-ups are DNP because GY-521 boards already have them.

## Pin map (matches `src/config.h`)

| XIAO pin | nRF pin | Net | `src/config.h` |
|---|---|---|---|
| D0/A0 | P0.02 | GEAR | `GEAR_PIN PIN_A0` |
| D1 | P0.03 | SPEED | `WHEEL_INT_PIN 1`, **no internal pull-up** (it would defeat R20) |
| D2 | P0.28 | LED_CTRL | `CONN_LED_PIN 2`, `CONN_LED_ON HIGH` (the MOSFET is active-high) |
| D3 | P0.29 | MPU_INT | `IMU_INT_PIN 3` (declared, not used yet) |
| D4 / D5 | P0.04 / P0.05 | SDA / SCL | `IMU_I2C_SDA 4`, `IMU_I2C_SCL 5` |
| D6 | P1.11 | CRANK | `CRANKSHAFT_INT_PIN 6` |
| D7 / D8 | P1.12 / P1.13 | UART_RX / UART_TX | not used yet |
| D9 | P1.14 | free | |
| D10 | P1.15 | BTN | `BUTTON_PIN 10` (declared, not used yet), `INPUT_PULLUP`, pressed = LOW |

Keep fast signals (I²C at 400 kHz) on D4/D5: Nordic recommends low-frequency signals only (up to 10 kHz) on the other pins, to protect the radio sensitivity.

## XIAO mounting

`Seeed_XIAO_THT` is a hybrid footprint for the 21 × 17.8 mm module (2 × 7 pins, 2.54 mm pitch, rows at ±7.62 mm):
- **Soldered directly**: each pin has an SMD land 3.0 × 1.6 mm extending 1 mm outward (Seeed land pattern). The castellated half-holes on the module edges sit on these lands. The J4 and J3 housings are only 0.2 mm from the lands next to them: **solder the XIAO before J4 and J3**.
- **Plugged in on headers**: the same pins also have a THT pad (Ø 1.7 mm, drill 1.0 mm) for 2.54 mm headers.

If you solder it flat, keep the top copper under the module covered by solder mask (no vias, and no exposed pads except the four SWD holes): the XIAO has pads on its underside (battery, NFC, SWD). Keep tracks away from the USB shell tabs too: x 51.35…52.25 and 59.95…60.85, y 8.9…10.7 and 13.1…14.9.

**SWD pads**: four plated holes (pads 15–18 of U1, Ø 1.8 mm, drill 1.2 mm) sit under the XIAO bottom pads, at the positions given by Seeed for the nRF52840 (Sense) v1.0, and checked against its KiCad project of the v1.1. They do not fit the Plus versions without checking.

| U1 pad | XIAO pad | Signal | Position | Bottom label |
|---|---|---|---|---|
| 15 | TP1 | GND | (57.37, 13.17) | GND |
| 16 | TP2 | RST | (54.83, 13.17) | RST |
| 17 | TP3 | SWCLK | (57.37, 10.63) | CLK |
| 18 | TP5 | SWDIO | (54.83, 10.63) | DIO |

Solder the XIAO flat first, then fill the holes with solder from the bottom side: they become the SWD test pads. With the XIAO on headers they are not connected.

The USB-C connector sits 7.7 mm inside the board. A USB cable fits even with the module soldered flat, so the outline has no notch. Keep the USB access area free of parts.

## Net classes and copper

Net class patterns use wildcards: KiCad names local labels with a `/` prefix (`/12V_IN`), so exact names would not match.
`BanditBLE.kicad_dru` holds custom DRC rules: 0.15 mm between the pads of the MSOP-10 (U3), and J4/J3 allowed to overlap the courtyards next to them (XIAO, R40/R41).


| Net class | Nets | Track | Clearance |
|---|---|---|---|
| Power12V | `*12V*` (12V_IN, 12V_F, +12V) | 0.5 mm | 0.25 mm |
| Supply5V | `+5V`, `*5V_XIAO` | 0.3 mm | 0.2 mm |
| Default | everything else, incl. GND | 0.25 mm | 0.2 mm |

GND is mostly carried by the two pours (clearance 0.2 mm, thermal spokes 0.35 mm, isolated islands removed). GND stitching vias (0.6/0.3 mm) sit next to the SMD GND pads, plus some spread over the board. None are under the XIAO, the spacers or the mounting holes.

Passive references (R, C, D, Q, F) are on the fab layer to keep the silkscreen clean. Connector and IC references stay on the silkscreen.

## Still to do in KiCad

1. After any change: press **B** to fill the zones, then run ERC and DRC.
2. Check the XIAO footprint, the R-78E and the MPU hole positions against your modules (print 1:1).
3. For a new revision, regenerate the fabrication files (Gerber, drill). Those of revA are in `fab/`.

## Regenerating

`cd generator && python3 gen_sch.py ../BanditBLE.kicad_sch && python3 gen_pcb.py ..`
(needs KiCad 7's `pcbnew` Python module and `/usr/share/kicad` libraries). **Do not run these scripts any more**: they still describe the first version (pinout, Mode A1, six test pads) and would overwrite the schematic, the placement and the routing.
