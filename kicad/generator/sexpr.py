"""Minimal S-expression parser/serializer for KiCad files."""
import re


class Str(str):
    """A quoted string atom."""


_tok = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))', re.S)


def parse(text):
    pos, stack, cur = 0, [], []
    n = len(text)
    while True:
        m = _tok.match(text, pos)
        if not m:
            if text[pos:].strip():
                raise ValueError("parse error at %d" % pos)
            break
        pos = m.end()
        lp, rp, s, a = m.groups()
        if lp:
            stack.append(cur)
            cur = []
        elif rp:
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif s is not None:
            cur.append(Str(re.sub(r'\\(.)', lambda m: '\n' if m.group(1) == 'n' else m.group(1), s)))
        elif a is not None:
            cur.append(a)
        if pos >= n:
            break
    return cur[0] if len(cur) == 1 else cur


def q(s):
    return '"' + str(s).replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n') + '"'


def dump(e, ind=0):
    if isinstance(e, list):
        simple = all(not isinstance(x, list) for x in e)
        if simple:
            return "(" + " ".join(dump(x) for x in e) + ")"
        out = "("
        for i, x in enumerate(e):
            if isinstance(x, list):
                out += "\n" + "  " * (ind + 1) + dump(x, ind + 1)
            else:
                out += ("" if i == 0 else " ") + dump(x)
        return out + "\n" + "  " * ind + ")"
    if isinstance(e, Str):
        return q(e)
    return str(e)


def find(e, key):
    return [x for x in e if isinstance(x, list) and x and x[0] == key]


def first(e, key):
    r = find(e, key)
    return r[0] if r else None
