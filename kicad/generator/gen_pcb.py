"""Generate BanditBLE.kicad_pcb: footprints placed and netted, outline, GND pours (unrouted)."""
import json
import os
import sys

import pcbnew

import design
import symlib
import custom_lib
from sexpr import parse, find, first

OUTDIR = sys.argv[1]
FPDIR = "/usr/share/kicad/footprints"
uu = json.load(open(os.path.join(OUTDIR, "BanditBLE.kicad_sch.uuids.json")))
CUSTOM = {s[1]: s for s in find(parse(custom_lib.LIB_FILE), "symbol")}

# placement in mm relative to board origin (top-left), rotation in degrees
X0, Y0, W, H = 100.0, 100.0, 70.0, 30.0
# (x, y, rotation[, "B" = bottom side]) in mm from the board top-left corner
PLACE = {
    # TOP: power + RPM (MAX9924), speed, gear, LED driver, I2C pull-ups.  BOTTOM: test pads only.
    # Bottom keep-out: nothing closer than 3 mm to the top and bottom edges (y 3..27).
    # ---- mounting holes: corners, 2 mm from the edges ----
    "H2": (2, 2, 0), "H3": (68, 2, 0), "H4": (2, 28, 0), "H5": (68, 28, 0),
    # ---- top, left zone: harness, 12 V input protection, MAX9924, R-78E ----
    "J1": (1.9, 8.65, 0),                       # harness header, left edge, pins 1..6 top->bottom
    "F1": (6.5, 4.5, 0), "D1": (13.25, 4.5, 180), "D2": (19.5, 4.5, 90),
    "R10": (4.8, 9.4, 90), "R11": (7.0, 9.4, 90), "C10": (9.2, 9.4, 90),
    "R12": (12.6, 8.3, 0), "R13": (12.6, 10.6, 0), "C11": (15.9, 9.4, 90),
    "U3": (9.2, 14.0, 0), "C12": (15.9, 13.8, 90),
    "C1": (18.4, 13.5, 90), "C2": (20.9, 13.5, 90),
    "R14": (7.0, 17.6, 0), "C13": (11.0, 17.6, 0),
    "U2": (8.0, 27.0, 0),                       # R-78E 5 V (THT, tall: outside the MPU area)
    "C3": (18.2, 24.5, 90), "C4": (20.4, 24.5, 90), "D3": (23.6, 24.8, 90),
    # ---- LED header ----
    "J6": (24, 13.73, 0),                       # LED female header, 24 mm from left, centred, top-down
    # ---- top, MPU area x 26..42 (board 5 mm above, holes on the right): LED driver, I2C pull-ups ----
    "H1": (34, 15, 0),
    "Q1": (28.6, 7.5, 0), "R50": (32.6, 7.0, 0), "R51": (32.6, 9.6, 0), "R52": (28.6, 11.4, 0),
    "R40": (32.6, 12.2, 0), "R41": (28.6, 14.0, 0),
    # ---- top, MPU area lower half: speed input (100k + clamp + 1 nF, R21 pull-up DNP) ----
    "R20": (29.0, 21.0, 0), "D20": (29.0, 24.0, 0), "C20": (34.0, 23.6, 0), "R21": (34.0, 21.0, 0),
    # ---- top, MPU area column between the spacers: gear divider + clamp ----
    "R30": (38.0, 12.5, 90), "R31": (40.4, 12.5, 90), "D30": (39.4, 16.6, 0), "C30": (39.4, 19.4, 0),
    # ---- MPU I2C header, right of the MPU area ----
    "J5": (43.9, 9.92, 0),
    # ---- XIAO + 3V3 decoupling in the strip above it ----
    "U1": (58.25, 15, 270),
    "C5": (50, 3.0, 0), "C6": (54, 3.0, 0),
    # ---- BOTTOM: VR test pads, spaced 3 mm, under the MAX9924 zone ----
    "TP1": (6, 4.5, 0, "B"), "TP2": (9, 4.5, 0, "B"), "TP3": (12, 4.5, 0, "B"),
    "TP4": (15, 4.5, 0, "B"), "TP5": (18, 4.5, 0, "B"), "TP6": (21, 4.5, 0, "B"),
}

board = pcbnew.BOARD()
nets = {}


def net(name):
    if name not in nets:
        ni = pcbnew.NETINFO_ITEM(board, name)
        board.Add(ni)
        nets[name] = ni
    return nets[name]


def mm(x, y):
    return pcbnew.VECTOR2I(pcbnew.FromMM(X0 + x), pcbnew.FromMM(Y0 + y))


for ref, lib_id, value, fp, pos, pinnets, opts in design.PARTS:
    if ref.startswith("#"):
        continue
    if not fp:
        nick, name = lib_id.split(":")
        sym = CUSTOM[name] if nick == "BanditBLE" else symlib.load(lib_id)
        fp = [str(p[2]) for p in find(sym, "property") if p[1] == "Footprint"][0]
    lib, name = fp.split(":")
    path = os.path.join(OUTDIR, "BanditBLE.pretty") if lib == "BanditBLE" else os.path.join(FPDIR, lib + ".pretty")
    f = pcbnew.FootprintLoad(path, name)
    assert f, fp
    f.SetFPID(pcbnew.LIB_ID(lib, name))
    f.SetReference(ref)
    f.SetValue(value)
    f.SetPath(pcbnew.KIID_PATH("/" + uu["symbols"][ref]))
    if opts.get("dnp"):
        f.SetAttributes(f.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    x, y, r = PLACE[ref][:3]
    f.SetPosition(mm(x, y))
    board.Add(f)
    if len(PLACE[ref]) > 3 and PLACE[ref][3] == "B":
        f.Flip(f.GetPosition(), True)
    f.SetOrientationDegrees(r)
    pads = {}
    for pd in f.Pads():
        pads.setdefault(pd.GetNumber(), []).append(pd)
    for num, n in pinnets.items():
        assert num in pads, (ref, num, list(pads))
        if n:
            for pd in pads[num]:
                pd.SetNet(net(n))

# ---- silkscreen: keep refs of connectors/ICs/test pads, move passive refs to the fab layer ----
for f in board.GetFootprints():
    r = f.GetReference()
    t = f.Reference()
    if r[0] in "RCDQF" and not r.startswith("D1") or r in ("D30", "D20"):
        t.SetLayer(pcbnew.B_Fab if f.IsFlipped() else pcbnew.F_Fab)
    else:
        t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.8), pcbnew.FromMM(0.8)))
        t.SetTextThickness(pcbnew.FromMM(0.12))
for f in board.GetFootprints():
    if f.GetReference() in ("D1", "D2", "D3"):
        f.Reference().SetLayer(pcbnew.F_Fab)

# ---- GND stitching vias: one next to each SMD GND pad + a few spread over the board ----
import math
VIA_D, VIA_DRILL = 0.6, 0.3
board.BuildListOfNets()
for f in board.GetFootprints():
    f.BuildCourtyardCaches()
def fmm(v): return pcbnew.ToMM(v)
pads = [pd for f in board.GetFootprints() for pd in f.Pads()]
crt = []
for f in board.GetFootprints():
    for L in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
        s = f.GetCourtyard(L)
        if s.OutlineCount():
            crt.append((f.GetReference(), s))
vias = []
def free(x, y):
    if not (1.2 <= x <= W - 1.2 and 1.2 <= y <= H - 1.2):
        return False
    pt = mm(x, y)
    for pd in pads:
        bb = pd.GetBoundingBox()
        dx = max(fmm(bb.GetLeft()) - 100 - x, 0, x - (fmm(bb.GetRight()) - 100))
        dy = max(fmm(bb.GetTop()) - 100 - y, 0, y - (fmm(bb.GetBottom()) - 100))
        if math.hypot(dx, dy) < VIA_D / 2 + 0.25:
            return False
    for ref, s in crt:
        if ref.startswith("H") and ref != "H1":
            pass
        if s.Contains(pt):
            return False   # H1 courtyard = spacer/screw circles only, so the rest of the MPU area is allowed
    for vx, vy in vias:
        if math.hypot(vx - x, vy - y) < 1.5:
            return False
    return True
def add_via(x, y):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(mm(x, y))
    v.SetWidth(pcbnew.FromMM(VIA_D))
    v.SetDrill(pcbnew.FromMM(VIA_DRILL))
    v.SetNet(net("GND"))
    board.Add(v)
    vias.append((x, y))
for pd in pads:
    if pd.GetNetname() != "GND" or pd.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
        continue
    cx, cy = fmm(pd.GetPosition().x) - 100, fmm(pd.GetPosition().y) - 100
    if any(math.hypot(vx - cx, vy - cy) < 2.0 for vx, vy in vias):
        continue
    for r in (1.2, 1.5, 1.9, 2.3):
        done = False
        for a in range(0, 360, 30):
            x, y = cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))
            if free(x, y):
                add_via(round(x, 2), round(y, 2)); done = True; break
        if done:
            break
gx = 3.0
while gx < W - 2:
    gy = 3.0
    while gy < H - 2:
        if free(gx, gy) and all(math.hypot(vx - gx, vy - gy) > 5 for vx, vy in vias):
            add_via(gx, gy)
        gy += 2.5
    gx += 2.5
print("GND vias:", len(vias))

# outline
corners = [(0, 0), (W, 0), (W, H), (0, H)]
for i in range(4):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(mm(*corners[i]))
    s.SetEnd(mm(*corners[(i + 1) % 4]))
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(pcbnew.FromMM(0.1))
    board.Add(s)

# M3 mounting-hole keepout notes would go here; GND pours on both layers
for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net("GND"))
    z.SetLocalClearance(pcbnew.FromMM(0.2))
    z.SetMinThickness(pcbnew.FromMM(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(pcbnew.FromMM(0.25))
    z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.35))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    ol = z.Outline()
    ol.NewOutline()
    for c in corners:
        ol.Append(mm(c[0] + 0.5 if c[0] == 0 else c[0] - 0.5, c[1] + 0.5 if c[1] == 0 else c[1] - 0.5))
    board.Add(z)

# board name on the back silkscreen
t = pcbnew.PCB_TEXT(board)
t.SetText("BanditBLE GSF650 rev A")
t.SetPosition(mm(58, 19))
t.SetLayer(pcbnew.B_SilkS)
t.SetMirrored(True)
t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(1.2), pcbnew.FromMM(1.2)))
board.Add(t)

ds = board.GetDesignSettings()
ds.SetCopperLayerCount(2)
# zones are filled in KiCad with B (headless filler crashes in KiCad 7)
out = os.path.join(OUTDIR, "BanditBLE.kicad_pcb")
board.Save(out)
print("saved", out, len(nets), "nets")
