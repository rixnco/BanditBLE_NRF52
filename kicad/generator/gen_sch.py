"""Generate BanditBLE.kicad_sch (KiCad 7 format) from design.py."""
import math
import sys
import uuid
import copy

import symlib
from sexpr import parse, dump, Str, find, first, q
import custom_lib
import design

PROJ = "BanditBLE"
OUT = sys.argv[1]
ROOT = str(uuid.uuid4())
CUSTOM = {s[1]: s for s in find(parse(custom_lib.LIB_FILE), "symbol")}


def U():
    return str(uuid.uuid4())


def libsym(lib_id):
    nick, name = lib_id.split(":")
    if nick == "BanditBLE":
        s = copy.deepcopy(CUSTOM[name])
        s[1] = Str(lib_id)
        return s
    return symlib.load(lib_id)


lib_cache = {}


def get(lib_id):
    if lib_id not in lib_cache:
        lib_cache[lib_id] = libsym(lib_id)
    return lib_cache[lib_id]


items = []
pwr_n = [0]
symbol_uuids = {}  # ref -> uuid (for PCB path linking)


def rot(v, r):
    a = math.radians(r)
    x, y = v
    return (round(x * math.cos(a) + y * math.sin(a), 4), round(-x * math.sin(a) + y * math.cos(a), 4))


def fmt(v):
    return ("%.4f" % v).rstrip("0").rstrip(".")


def place(lib_id, ref, value, fp, pos, r=0, dnp=False):
    sym = get(lib_id)
    sx, sy = pos
    uid = U()
    out = ["symbol", ["lib_id", Str(lib_id)], ["at", fmt(sx), fmt(sy), str(r)], ["unit", "1"],
           ["in_bom", "no" if ref.startswith("#") else "yes"], ["on_board", "no" if ref.startswith("#") else "yes"],
           ["dnp", "yes" if dnp else "no"], ["uuid", Str(uid)]]
    for p in find(sym, "property"):
        name = str(p[1])
        if name.startswith("ki_"):
            continue
        at = first(p, "at")
        ox, oy = rot((float(at[1]), -float(at[2])), r)
        val = {"Reference": ref, "Value": value}.get(name, str(p[2]))
        if name == "Footprint" and fp:
            val = fp
        prop = ["property", Str(name), Str(val), ["at", fmt(sx + ox), fmt(sy + oy), at[3] if len(at) > 3 else "0"]]
        prop += [copy.deepcopy(x) for x in p if isinstance(x, list) and x[0] == "effects"]
        out.append(prop)
    for pin in symlib.pins(sym):
        out.append(["pin", Str(pin[0]), ["uuid", Str(U())]])
    out.append(["instances", ["project", Str(PROJ), ["path", Str("/" + ROOT), ["reference", Str(ref)], ["unit", "1"]]]])
    items.append(out)
    symbol_uuids[ref] = uid
    return sym


def wire(a, b):
    items.append(["wire", ["pts", ["xy", fmt(a[0]), fmt(a[1])], ["xy", fmt(b[0]), fmt(b[1])]],
                  ["stroke", ["width", "0"], ["type", "default"]], ["uuid", Str(U())]])


def label(net, p, d):
    ang, just = {(-1, 0): (180, "right"), (1, 0): (0, "left"), (0, -1): (90, "left"), (0, 1): (270, "right")}[d]
    items.append(["label", Str(net), ["at", fmt(p[0]), fmt(p[1]), str(ang)], ["fields_autoplaced"],
                  ["effects", ["font", ["size", "1.27", "1.27"]], ["justify", just, "bottom"]], ["uuid", Str(U())]])


def power(net, p, d):
    pwr_n[0] += 1
    if net == "GND":
        r = {(0, 1): 0, (1, 0): 90, (0, -1): 180, (-1, 0): 270}[d]
    else:
        r = {(0, -1): 0, (-1, 0): 90, (0, 1): 180, (1, 0): 270}[d]
    place(design.POWER_NETS[net], "#PWR%03d" % pwr_n[0], net, "", p, r)


STUB = 2.54
DIRS = {0: (-1, 0), 180: (1, 0), 90: (0, 1), 270: (0, -1)}

for ref, lib_id, value, fp, pos, nets, opts in design.PARTS:
    sym = place(lib_id, ref, value, fp, pos, 0, opts.get("dnp", False))
    pins = {p[0]: p for p in symlib.pins(sym)}
    assert set(nets) == set(pins), (ref, sorted(pins), sorted(nets))
    for num, net in nets.items():
        _, _, _, px, py, ang = pins[num]
        P = (pos[0] + px, pos[1] - py)
        if net is None:
            items.append(["no_connect", ["at", fmt(P[0]), fmt(P[1])], ["uuid", Str(U())]])
            continue
        d = DIRS[ang]
        E = (P[0] + d[0] * STUB, P[1] + d[1] * STUB)
        wire(P, E)
        if net in design.POWER_NETS:
            power(net, E, d)
        else:
            label(net, E, d)

for (x, y), size, txt in design.TEXTS:
    items.append(["text", Str(txt), ["at", fmt(x), fmt(y), "0"],
                  ["effects", ["font", ["size", str(size), str(size)]], ["justify", "left", "bottom"]], ["uuid", Str(U())]])

sch = ["kicad_sch", ["version", "20230121"], ["generator", "eeschema"], ["uuid", Str(ROOT)], ["paper", Str("A3")],
       ["title_block", ["title", Str("BanditBLE GSF650")], ["date", Str("2026-11-27")], ["rev", Str("A")],
        ["company", Str("BanditBLE_nrf52")], ["comment", "1", Str("XIAO nRF52840 + MAX9924 VRS + TLP291 VSS + gear ADC + MPU6050")]],
       ["lib_symbols"] + list(lib_cache.values())] + items + \
      [["sheet_instances", ["path", Str("/"), ["page", Str("1")]]]]

open(OUT, "w").write(dump(sch) + "\n")
import json
json.dump({"root": ROOT, "symbols": symbol_uuids}, open(OUT + ".uuids.json", "w"), indent=1)
print("wrote", OUT, len(items), "items")
