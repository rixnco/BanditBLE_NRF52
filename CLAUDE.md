PCB Creation project



dimension: 30x70mm
on the left side: 6 pins header connector (2.54mm)
- 12V (after contact)
- GND
- GEAR
- SPEED (optional)
- VR+
- VR-


The GEAR  signal should be connected to an analog input of the XIAO thru a divider bridge. (signal is 0-5V)
The board should have a 2pin female header for a "connection's state" led driven by a XIAO GPIO. location: 24mm from the left side, centered. orientation top-down.

a reserved area of 21x16mm (for an optional MPU6050 board). orientation top-down
  - 2 holes (diam 2mm) 15.24mm appart and 2.54mm from the side to fix it with tampers and screws
- expose a 5 pins connector (JST ZH 1.5 mm) to connect a I2C from the XIAO to the MPU board. VCC,GND,SDA,SCL,INT


a reserved area for the xia board on the right side. orientation vertical: antenna on the bottom edge of the main board (no copper under it), USB connector pointing up. Does not extend outside the main board.
- The XIA could be either soldered or pluged-in using headers
- expose a 3 pins UART connector (JST ZH 1.5 mm) on the right edge: GND, RX, TX
- the XIAO SWD bottom pads (GND, RST, SWCLK, SWDIO) are reachable from the bottom side thru 4 plated holes (test pads, no connector)
- an SMD push button SW1 on the top edge, right next to the 5V protection diode, connected to XIAO pin 11 (D10)

The MAX9924 should be placed as close to the input header connector. test pads on the bottom side for IN+, IN-, COUT and GND (VR+ and VR- are measured on the header connector). MAX9924 in Mode A2
use SMD0805 resistor for the MAX9924 schema

