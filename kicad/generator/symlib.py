"""Load symbols from KiCad .kicad_sym libraries, flatten 'extends', list pins."""
import copy
import os
from sexpr import parse, Str, find, first

SYMDIR = "/usr/share/kicad/symbols"
_cache = {}


def _lib(path):
    if path not in _cache:
        _cache[path] = parse(open(path, encoding="utf-8").read())
    return _cache[path]


def _raw(lib, name):
    for s in find(lib, "symbol"):
        if s[1] == name:
            return s
    raise KeyError(name)


def _flatten(lib, name):
    s = copy.deepcopy(_raw(lib, name))
    ext = first(s, "extends")
    if not ext:
        return s
    parent = _flatten(lib, ext[1])
    pname = parent[1]
    out = [x for x in parent if not (isinstance(x, list) and x[0] == "property")]
    out[1] = Str(name)
    child_props = {p[1]: p for p in find(s, "property")}
    parent_props = [p for p in find(parent, "property")]
    props = []
    for p in parent_props:
        props.append(child_props.pop(p[1], p))
    props += list(child_props.values())
    # insert properties after header items
    head = [x for x in out if not isinstance(x, list) or x[0] in ("pin_numbers", "pin_names", "in_bom", "on_board", "power", "exclude_from_sim")]
    body = [x for x in out if isinstance(x, list) and x[0] == "symbol"]
    for b in body:
        b[1] = Str(b[1].replace(pname + "_", name + "_", 1))
    return head + props + body


def load(lib_id, path=None):
    """Return flattened symbol s-expr named with full lib_id."""
    nick, name = lib_id.split(":")
    path = path or os.path.join(SYMDIR, nick + ".kicad_sym")
    s = _flatten(_lib(path), name)
    s[1] = Str(lib_id)
    return s


def pins(sym):
    """[(number, name, type, x, y, angle)] for unit 1 / common."""
    res = []
    for sub in find(sym, "symbol"):
        unit = int(sub[1].rsplit("_", 2)[-2])
        if unit not in (0, 1):
            continue
        for p in find(sub, "pin"):
            at = first(p, "at")
            res.append((str(first(p, "number")[1]), str(first(p, "name")[1]), p[1],
                        float(at[1]), float(at[2]), int(float(at[3]) if len(at) > 3 else 0)))
    return res
