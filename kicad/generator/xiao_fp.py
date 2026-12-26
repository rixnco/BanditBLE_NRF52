"""Seeed XIAO footprint: 2x7 THT pads, 15.24 mm row spacing, USB-C toward -Y."""


def footprint():
    """Seeed XIAO hybrid footprint: 2 x 7 pins, 2.54 mm pitch, rows at +/-7.62 mm, USB-C toward -Y.
    Each pin = THT pad (O1.7, drill 1.0) for headers + an SMD extension 3.0 x 1.6 mm shifted 1 mm outward
    (Seeed land pattern) so the castellated half-holes can be soldered directly on the board.
    Module outline 17.8 x 21 mm."""
    W2, L2 = 8.9, 10.5
    pads = []
    for i in range(7):
        y = -7.62 + i * 2.54
        shape = "rect" if i == 0 else "circle"
        for num, x, sx in ((i + 1, -7.62, -1), (14 - i, 7.62, 1)):
            sh = shape if num == 1 else "circle"
            pads.append(f'  (pad "{num}" thru_hole {sh} (at {x} {y:.2f}) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask"))')
            pads.append(f'  (pad "{num}" smd roundrect (at {x + sx * 1.0:.2f} {y:.2f}) (size 3.0 1.6) (layers "F.Cu" "F.Mask" "F.Paste") (roundrect_rratio 0.25))')
    lines = []
    for (x1, y1, x2, y2) in [(-W2, -L2, W2, -L2), (W2, -L2, W2, L2), (W2, L2, -W2, L2), (-W2, L2, -W2, -L2)]:
        lines.append(f'  (fp_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type solid)) (layer "F.Fab"))')
    # silkscreen: only top/bottom edges (the long sides are covered by the pads)
    for (x1, y1, x2, y2) in [(-W2, -L2, W2, -L2), (W2, L2, -W2, L2)]:
        lines.append(f'  (fp_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))')
    for (x1, y1, x2, y2) in [(-4.5, -L2, -4.5, -11.5), (-4.5, -11.5, 4.5, -11.5), (4.5, -11.5, 4.5, -L2)]:
        lines.append(f'  (fp_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))')
    return f'''(footprint "Seeed_XIAO_THT" (version 20221018) (generator BanditBLE_gen)
  (layer "F.Cu")
  (descr "Seeed Studio XIAO nRF52840 (Sense), 21 x 17.8 mm. Hybrid: THT pads for 2.54 mm headers + SMD land pattern for direct soldering of the castellated half-holes")
  (tags "XIAO Seeed nRF52840 castellated")
  (attr through_hole)
  (fp_text reference "REF**" (at 0 0 90) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
  (fp_text value "Seeed_XIAO" (at 0 12.3) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  (fp_text user "USB-C" (at 0 -9.2) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))
  (fp_text user "Keep top copper under the module masked (XIAO bottom pads)" (at 0 4 90) (layer "F.Fab") (effects (font (size 0.6 0.6) (thickness 0.1))))
  (fp_rect (start -10.4 -11.75) (end 10.4 10.75) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
{chr(10).join(lines)}
{chr(10).join(pads)}
)
'''


def mpu_area():
    """MPU6050 area 16 x 21 mm (origin = centre). The MPU board sits 5 mm above on spacers with no parts
    underneath, so low SMD parts are allowed inside. Keep-outs only around the 2 x 2.0 mm holes
    (right corners, 2.54 mm from the edges): spacer O5 mm on top, screw head O4.4 mm on the bottom."""
    W, H = 16, 21
    hx = W / 2 - 2.54
    h1 = -H / 2 + 2.54
    h2 = H / 2 - 2.54
    def crt(x, y, r, layer):
        return f'  (fp_circle (center {x:.2f} {y:.2f}) (end {x + r:.2f} {y:.2f}) (stroke (width 0.05) (type solid)) (fill none) (layer "{layer}"))'
    return f'''(footprint "MPU6050_Area_21x16" (version 20221018) (generator BanditBLE_gen)
  (layer "F.Cu")
  (descr "MPU6050 board 16 x 21 mm on 5 mm spacers, 2 x 2.0 mm holes in its right corners 2.54 mm from the edges. Parts under the board must stay below ~4 mm")
  (tags "MPU6050 GY-521 mounting")
  (attr exclude_from_pos_files exclude_from_bom)
  (fp_text reference "REF**" (at -4 -8) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  (fp_text value "MPU6050_Area_21x16" (at -6.5 0 90) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  (fp_text user "MPU6050 (5 mm)" (at -6.8 0 90) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  (fp_rect (start {-W/2} {-H/2}) (end {W/2} {H/2}) (stroke (width 0.12) (type dash)) (fill none) (layer "F.SilkS"))
  (fp_rect (start {-W/2} {-H/2}) (end {W/2} {H/2}) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))
{crt(hx, h1, 2.5, "F.CrtYd")}
{crt(hx, h2, 2.5, "F.CrtYd")}
{crt(hx, h1, 2.2, "B.CrtYd")}
{crt(hx, h2, 2.2, "B.CrtYd")}
  (pad "" np_thru_hole circle (at {hx:.2f} {h1:.2f}) (size 2 2) (drill 2) (layers "*.Cu" "*.Mask"))
  (pad "" np_thru_hole circle (at {hx:.2f} {h2:.2f}) (size 2 2) (drill 2) (layers "*.Cu" "*.Mask"))
)
'''


def mounting_hole():
    """Main-board corner hole, 2.0 mm NPTH."""
    return '''(footprint "MountingHole_2.0mm" (version 20221018) (generator BanditBLE_gen)
  (layer "F.Cu")
  (descr "Mounting hole 2.0 mm, NPTH")
  (tags "mounting hole 2mm")
  (attr exclude_from_pos_files exclude_from_bom)
  (fp_text reference "REF**" (at 0 -2.5) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  (fp_text value "MountingHole_2.0mm" (at 0 2.5) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
  (fp_circle (center 0 0) (end 1 0) (stroke (width 0.15) (type solid)) (fill none) (layer "Cmts.User"))
  (fp_circle (center 0 0) (end 1.5 0) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))
  (fp_circle (center 0 0) (end 1.5 0) (stroke (width 0.05) (type solid)) (fill none) (layer "B.CrtYd"))
  (pad "" np_thru_hole circle (at 0 0) (size 2 2) (drill 2) (layers "*.Cu" "*.Mask"))
)
'''
