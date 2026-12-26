"""Project-specific symbols: Seeed XIAO nRF52840 and MAX9924."""

FONT = '(effects (font (size 1.27 1.27)))'
HID = '(effects (font (size 1.27 1.27)) hide)'


def _pin(typ, x, y, ang, name, num, length=2.54):
    return (f'(pin {typ} line (at {x} {y} {ang}) (length {length}) '
            f'(name "{name}" {FONT}) (number "{num}" {FONT}))')


def _sym(name, ref, value, fp, ds, desc, kw, body, pins, refpos, valpos):
    return f'''(symbol "{name}" (in_bom yes) (on_board yes)
  (property "Reference" "{ref}" (at {refpos[0]} {refpos[1]} 0) {FONT})
  (property "Value" "{value}" (at {valpos[0]} {valpos[1]} 0) {FONT})
  (property "Footprint" "{fp}" (at 0 0 0) {HID})
  (property "Datasheet" "{ds}" (at 0 0 0) {HID})
  (property "ki_description" "{desc}" (at 0 0 0) {HID})
  (property "ki_keywords" "{kw}" (at 0 0 0) {HID})
  (symbol "{name}_0_1" {body})
  (symbol "{name}_1_1" {" ".join(pins)})
)'''


RECT = '(rectangle (start -10.16 10.16) (end 10.16 -10.16) (stroke (width 0.254) (type default)) (fill (type background)))'

XIAO_PINS = [
    _pin("bidirectional", -12.7, 7.62, 0, "D0/A0", 1),
    _pin("bidirectional", -12.7, 5.08, 0, "D1/A1", 2),
    _pin("bidirectional", -12.7, 2.54, 0, "D2/A2", 3),
    _pin("bidirectional", -12.7, 0, 0, "D3/A3", 4),
    _pin("bidirectional", -12.7, -2.54, 0, "D4/SDA", 5),
    _pin("bidirectional", -12.7, -5.08, 0, "D5/SCL", 6),
    _pin("bidirectional", -12.7, -7.62, 0, "D6/TX", 7),
    _pin("bidirectional", 12.7, -7.62, 180, "D7/RX", 8),
    _pin("bidirectional", 12.7, -5.08, 180, "D8/SCK", 9),
    _pin("bidirectional", 12.7, -2.54, 180, "D9/MISO", 10),
    _pin("bidirectional", 12.7, 0, 180, "D10/MOSI", 11),
    _pin("power_out", 12.7, 2.54, 180, "3V3", 12),
    _pin("power_in", 12.7, 5.08, 180, "GND", 13),
    _pin("power_in", 12.7, 7.62, 180, "5V", 14),
]

MAX_PINS = [
    _pin("input", -12.7, 5.08, 0, "IN+", 1),
    _pin("input", -12.7, 2.54, 0, "IN-", 2),
    _pin("no_connect", 12.7, -5.08, 180, "NC", 3),
    _pin("input", -12.7, -2.54, 0, "BIAS", 4),
    _pin("power_in", 0, -12.7, 90, "GND", 5),
    _pin("input", 12.7, -2.54, 180, "ZERO_EN", 6),
    _pin("open_collector", 12.7, 5.08, 180, "COUT", 7),
    _pin("input", -12.7, -5.08, 0, "EXT", 8),
    _pin("input", 12.7, -7.62, 180, "INT_THRS", 9),
    _pin("power_in", 0, 12.7, 270, "VCC", 10),
]

XIAO = _sym("XIAO_nRF52840", "U", "Seeed_XIAO_nRF52840", "BanditBLE:Seeed_XIAO_THT",
            "https://wiki.seeedstudio.com/XIAO_BLE/",
            "Seeed Studio XIAO nRF52840 (Sense) module, 14 edge pins",
            "nRF52840 BLE XIAO Seeed", RECT + ' (text "USB-C" (at 0 7.62 0) (effects (font (size 1.27 1.27))))',
            XIAO_PINS, (0, 11.43), (0, -11.43))

MAX9924 = _sym("MAX9924", "U", "MAX9924", "Package_SO:MSOP-10_3x3mm_P0.5mm",
               "https://www.analog.com/media/en/technical-documentation/data-sheets/MAX9924-MAX9927.pdf",
               "Variable reluctance sensor interface, differential input, adaptive peak threshold, uMAX-10",
               "VRS VR crank sensor interface", RECT,
               MAX_PINS, (-7.62, 11.43), (-10.16, -11.43))

LIB_FILE = "(kicad_symbol_lib (version 20220914) (generator BanditBLE_gen)\n" + \
    XIAO + "\n" + MAX9924 + "\n)\n"
