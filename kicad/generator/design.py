"""BanditBLE GSF650 board: single source of truth for parts and nets.

Pin map (Seeed XIAO nRF52840, Arduino pin numbers):
  D0  (P0.02) CRANK    <- MAX9924 COUT   (firmware: CRANKSHAFT_INT_PIN 2 -> 0)
  D1  (P0.03) MPU_INT  <- MPU6050 INT    (new)
  D2/A2 (P0.28) GEAR   <- gear position sensor (GEAR_PIN PIN_A2, unchanged)
  D3  (P0.29) WHEEL    <- speed input, 100k + clamp (firmware: WHEEL_INT_PIN 5 -> 3)
  D4  (P0.04) SDA, D5 (P0.05) SCL -> MPU6050 header (IMU_I2C_SDA/SCL unchanged)
"""

G = 2.54


def g(x, y):
    return (round((x + 6) * G, 2), round(y * G, 2))


FP_R = "Resistor_SMD:R_0805_2012Metric"
FP_C = "Capacitor_SMD:C_0805_2012Metric"
FP_TB2 = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MPT-0,5-2-2.54_1x02_P2.54mm_Horizontal"

# ref, lib_id, value, footprint, pos, {pin: net or None (no-connect)}, opts
FP_PH = "Connector_PinHeader_2.54mm:PinHeader_1x%02d_P2.54mm_Vertical"
FP_TP = "TestPoint:TestPoint_Pad_D1.5mm"

PARTS = [
    # ---------------- Harness header (CLAUDE.md: 6 pins 2.54 mm, left side) ----------------
    ("J1", "Connector_Generic:Conn_01x06", "HARNESS", FP_PH % 6, g(10, 38),
     {"1": "12V_IN", "2": "GND", "3": "VRS_P", "4": "VRS_N", "5": "GEAR_IN", "6": "SPEED_IN"}, {}),

    # ---------------- Power: 12 V after contact -> fuse -> reverse diode -> TVS -> R-78E 5 V -> Schottky -> XIAO ----------------
    ("F1", "Device:Polyfuse", "500mA", "Fuse:Fuse_1206_3216Metric", g(18, 24), {"1": "12V_IN", "2": "12V_F"}, {}),
    ("D1", "Diode:SS34", "SS34", "Diode_SMD:D_SMA", g(26, 24), {"2": "12V_F", "1": "+12V"}, {}),
    ("D2", "Device:D_TVS", "SMBJ18CA", "Diode_SMD:D_SMB", g(34, 28), {"1": "+12V", "2": "GND"}, {}),
    ("C1", "Device:C", "10uF/50V", "Capacitor_SMD:C_1206_3216Metric", g(40, 24), {"1": "+12V", "2": "GND"}, {}),
    ("C2", "Device:C", "100nF/50V", FP_C, g(45, 24), {"1": "+12V", "2": "GND"}, {}),
    ("U2", "Regulator_Switching:R-78E5.0-0.5", "R-78E5.0-0.5", None, g(55, 24), {"1": "+12V", "2": "GND", "3": "+5V"}, {}),
    ("C3", "Device:C", "22uF/10V", FP_C, g(64, 24), {"1": "+5V", "2": "GND"}, {}),
    ("C4", "Device:C", "100nF", FP_C, g(69, 24), {"1": "+5V", "2": "GND"}, {}),
    ("D3", "Diode:SS14", "SS14", "Diode_SMD:D_SMA", g(55, 36), {"2": "+5V", "1": "+5V_XIAO"}, {}),
    ("#FLG01", "power:PWR_FLAG", "PWR_FLAG", "", g(34, 17), {"1": "+12V"}, {}),
    ("#FLG02", "power:PWR_FLAG", "PWR_FLAG", "", g(40, 17), {"1": "GND"}, {}),
    ("#FLG03", "power:PWR_FLAG", "PWR_FLAG", "", g(64, 34), {"1": "+5V_XIAO"}, {}),

    # ---------------- MCU ----------------
    ("U1", "BanditBLE:XIAO_nRF52840", "Seeed XIAO nRF52840 Sense", "BanditBLE:Seeed_XIAO_THT", g(108, 26),
     {"1": "CRANK", "2": "MPU_INT", "3": "GEAR", "4": "WHEEL", "5": "SDA", "6": "SCL", "7": "LED_CTRL",
      "8": None, "9": None, "10": None, "11": None, "12": "+3V3", "13": "GND", "14": "+5V_XIAO"}, {}),
    ("C5", "Device:C", "10uF", FP_C, g(128, 24), {"1": "+3V3", "2": "GND"}, {}),
    ("C6", "Device:C", "100nF", FP_C, g(133, 24), {"1": "+3V3", "2": "GND"}, {}),

    # ---------------- Crankshaft VRS -> MAX9924 (Mode A1) -> D0 ----------------
    ("TP1", "Connector:TestPoint", "VR+", FP_TP, g(0, 64), {"1": "VRS_P"}, {}),
    ("TP2", "Connector:TestPoint", "VR-", FP_TP, g(3, 64), {"1": "VRS_N"}, {}),
    ("TP3", "Connector:TestPoint", "IN+", FP_TP, g(6, 64), {"1": "VR_INP"}, {}),
    ("TP4", "Connector:TestPoint", "IN-", FP_TP, g(9, 64), {"1": "VR_INN"}, {}),
    ("TP5", "Connector:TestPoint", "COUT", FP_TP, g(12, 64), {"1": "CRANK"}, {}),
    ("TP6", "Connector:TestPoint", "GND", FP_TP, g(15, 64), {"1": "GND"}, {}),
    ("R10", "Device:R", "10k", FP_R, g(18, 60), {"1": "VRS_P", "2": "VR_INP"}, {}),
    ("R11", "Device:R", "10k", FP_R, g(23, 60), {"1": "VRS_N", "2": "VR_INN"}, {}),
    ("C10", "Device:C", "1nF C0G", FP_C, g(29, 60), {"1": "VR_INP", "2": "VR_INN"}, {}),
    ("U3", "BanditBLE:MAX9924", "MAX9924AUB", "Package_SO:MSOP-10_3x3mm_P0.5mm", g(48, 62),
     {"1": "VR_INP", "2": "VR_INN", "3": None, "4": "VBIAS", "5": "GND", "6": "+5V",
      "7": "CRANK", "8": None, "9": "+5V", "10": "+5V"}, {}),
    ("R12", "Device:R", "1k", FP_R, g(66, 56), {"1": "+5V", "2": "VBIAS"}, {}),
    ("R13", "Device:R", "1k", FP_R, g(66, 67), {"1": "VBIAS", "2": "GND"}, {}),
    ("C11", "Device:C", "10uF", FP_C, g(71, 67), {"1": "VBIAS", "2": "GND"}, {}),
    ("C12", "Device:C", "100nF", FP_C, g(76, 67), {"1": "VBIAS", "2": "GND"}, {}),
    ("C13", "Device:C", "100nF", FP_C, g(71, 55), {"1": "+5V", "2": "GND"}, {}),
    ("R14", "Device:R", "10k", FP_R, g(76, 55), {"1": "+3V3", "2": "CRANK"}, {}),

    # ---------------- Speed (optional): high-impedance input + clamp -> D3 ----------------
    ("R20", "Device:R", "100k", FP_R, g(102, 60), {"1": "SPEED_IN", "2": "WHEEL"}, {}),
    ("R21", "Device:R", "10k", FP_R, g(97, 55), {"1": "+3V3", "2": "SPEED_IN"}, {"dnp": True}),
    ("D20", "Diode:BAT54S", "BAT54S", None, g(112, 62), {"1": "GND", "2": "+3V3", "3": "WHEEL"}, {}),
    ("C20", "Device:C", "1nF", FP_C, g(122, 60), {"1": "WHEEL", "2": "GND"}, {}),

    # ---------------- Gear 0-12 V -> adjustable divider -> A2 ----------------
    ("R30", "Device:R", "68k 1%", FP_R, g(18, 92), {"1": "GEAR_IN", "2": "GEAR"}, {}),
    ("R31", "Device:R", "100k 1%", FP_R, g(24, 92), {"1": "GEAR", "2": "GND"}, {}),
    ("D30", "Diode:BAT54S", "BAT54S", None, g(36, 92), {"1": "GND", "2": "+3V3", "3": "GEAR"}, {}),
    ("C30", "Device:C", "100nF", FP_C, g(44, 92), {"1": "GEAR", "2": "GND"}, {}),

    # ---------------- MPU6050 reserved area + header ----------------
    ("H1", "Mechanical:MountingHole", "MPU6050_area_21x16", "BanditBLE:MPU6050_Area_21x16", g(118, 92), {}, {}),
    ("H2", "Mechanical:MountingHole", "M2 hole", "BanditBLE:MountingHole_2.0mm", g(126, 92), {}, {}),
    ("H3", "Mechanical:MountingHole", "M2 hole", "BanditBLE:MountingHole_2.0mm", g(132, 92), {}, {}),
    ("H4", "Mechanical:MountingHole", "M2 hole", "BanditBLE:MountingHole_2.0mm", g(126, 98), {}, {}),
    ("H5", "Mechanical:MountingHole", "M2 hole", "BanditBLE:MountingHole_2.0mm", g(132, 98), {}, {}),
    ("J5", "Connector_Generic:Conn_01x05", "MPU6050", FP_PH % 5,
     g(94, 92), {"1": "+3V3", "2": "GND", "3": "SDA", "4": "SCL", "5": "MPU_INT"}, {}),
    ("R40", "Device:R", "4.7k", FP_R, g(104, 90), {"1": "+3V3", "2": "SDA"}, {"dnp": True}),
    ("R41", "Device:R", "4.7k", FP_R, g(109, 90), {"1": "+3V3", "2": "SCL"}, {"dnp": True}),

    # ---------------- Connection-state LED (female header) ----------------
    ("J6", "Connector_Generic:Conn_01x02", "LED", "Connector_PinSocket_2.54mm:PinSocket_1x02_P2.54mm_Vertical", g(152, 26), {"1": "LED_A", "2": "LED_K"}, {}),
    ("R50", "Device:R", "220", FP_R, g(144, 21), {"1": "+5V", "2": "LED_A"}, {}),
    ("Q1", "Transistor_FET:2N7002", "2N7002", None, g(146, 34), {"1": "LED_G", "2": "GND", "3": "LED_K"}, {}),
    ("R51", "Device:R", "100", FP_R, g(138, 31), {"1": "LED_CTRL", "2": "LED_G"}, {}),
    ("R52", "Device:R", "100k", FP_R, g(138, 41), {"1": "LED_G", "2": "GND"}, {}),
]

POWER_NETS = {"GND": "power:GND", "+3V3": "power:+3V3", "+5V": "power:+5V", "+12V": "power:+12V"}

TEXTS = [
    (g(4, 6.5), 2.5, "BanditBLE GSF650 - nRF52840 XIAO telemetry board (30 x 70 mm)"),
    (g(4, 8.5), 1.5, "Per CLAUDE.md. MAX9924 Mode A1 (datasheet fig. 2). All MAX9924 resistors 0805."),
    (g(4, 15), 2.0, "POWER  12 V after contact -> fuse -> reverse diode -> TVS -> R-78E 5 V -> Schottky -> XIAO 5V"),
    (g(4, 32), 2.0, "HARNESS  J1 6-pin 2.54 mm header, left edge"),
    (g(16, 36), 1.27, "1 +12V (after contact)   2 GND   3 VR+   4 VR-\n5 GEAR (0-5 V)   6 SPEED (optional)"),
    (g(85, 15), 2.0, "MCU  Seeed XIAO nRF52840 Sense"),
    (g(85, 40), 1.27,
     "Pin map (Arduino numbering):\n"
     "D0 (P0.02)  CRANK   MAX9924 COUT      config.h: CRANKSHAFT_INT_PIN 2 -> 0\n"
     "D1 (P0.03)  MPU_INT MPU6050 INT       new define needed\n"
     "D2/A2 (P0.28) GEAR  gear divider      GEAR_PIN PIN_A2 (unchanged)\n"
     "D3 (P0.29)  WHEEL   speed input       config.h: WHEEL_INT_PIN 5 -> 3\n"
     "D4/D5       SDA/SCL MPU6050           IMU_I2C_SDA 4 / IMU_I2C_SCL 5 (unchanged)\n"
     "D6 (P1.11)  LED_CTRL connection LED  LED_PIN -> 6, LED_ON HIGH\n"
     "D3 Schottky prevents back-feeding USB VBUS. On USB only, MAX9924 and LED are unpowered."),
    (g(4, 50), 2.0, "CRANK  VR sensor -> MAX9924 Mode A1 (ZERO_EN = INT_THRS = VCC, BIAS = VCC/2)"),
    (g(4, 74), 1.27, "COUT is open-drain: pulled up to 3V3 by R14, so the GPIO never sees 5 V.\n"
     "TP1-TP6 test pads (bottom side): VR+, VR-, IN+, IN-, COUT, GND."),
    (g(85, 50), 2.0, "SPEED (optional)  -> R20 100k + BAT54S clamp + 1 nF -> D3 (high impedance, no opto)"),
    (g(85, 74), 1.27,
     "~90 uA from the sensor line at 12 V: does not load the bike's speed signal. Clamp limits D3 to 3V3, tau = 0.1 ms.\n"
     "R21 DNP: fit (10k to 3V3) only if the speed sensor is open-collector with no pull-up on the bike side. Signal not inverted."),
    (g(4, 84), 2.0, "GEAR  0-5 V -> fixed divider R30 68k / R31 100k -> A2 (5 V -> 2.98 V, 5.5 V -> 3.27 V)"),
    (g(4, 103), 1.27, "Ratio 0.595. BAT54S clamps to 3V3/GND, C30 = ADC reservoir (Thevenin 40k, tau 4 ms).\n"
     "Recalibrate DEFAULT_GEARx (ADC values = 0.595 x input voltage)."),
    (g(85, 84), 2.0, "IMU  MPU6050 21x16 mm area on 5 mm spacers (2 x 2 mm holes, right corners) + header on its right"),
    (g(85, 101), 1.27, "R40/R41 DNP: GY-521 modules already have 4.7k I2C pull-ups.\nH2-H5: main board 2 mm holes, corners, 2 mm from the edges."),
    (g(137, 15), 2.0, "LED  connection state"),
    (g(137, 50), 1.27, "2N7002 low side, 5 V via R50\n~20 mA for a red LED"),
]
