"""Tiny KiCad 9 symbol-library reader: raw symbol text + pin geometry."""
import os, re

SYM_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "ext", "kicad",
                       "KiCad", "KiCad.app", "Contents", "SharedSupport", "symbols")


def tokenize(s):
    return re.findall(r'"(?:[^"\\]|\\.)*"|\(|\)|[^\s()"]+', s)


def parse(s):
    toks, pos = tokenize(s), 0

    def rd():
        nonlocal pos
        t = toks[pos]; pos += 1
        if t == "(":
            out = []
            while toks[pos] != ")":
                out.append(rd())
            pos += 1
            return out
        return t[1:-1] if t.startswith('"') else t
    return rd()


def _slice(t, name):
    i = t.index('\n\t(symbol "%s"\n' % name) + 1
    depth, j = 0, i
    while True:
        c = t[j]
        if c == '"':
            j = t.index('"', j + 1)
            while t[j - 1] == "\\":
                j = t.index('"', j + 1)
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                break
        j += 1
    return t[i:j + 1]


def raw_symbol(lib, name):
    """Exact text of top-level (symbol "name" ...) in lib file, plus its parsed tree. A derived symbol
    (extends "base") is flattened: base text renamed to the child, child's properties applied."""
    t = open(os.path.join(SYM_DIR, lib + ".kicad_sym")).read()
    text = _slice(t, name)
    tree = parse(text)
    ext = [x for x in tree if isinstance(x, list) and x and x[0] == "extends"]
    if ext:
        base = ext[0][1]
        btext, _ = raw_symbol(lib, base)
        btext = btext.replace('(symbol "%s"' % base, '(symbol "%s"' % name).replace('"%s_' % base, '"%s_' % name)
        for x in tree:
            if isinstance(x, list) and x and x[0] == "property":
                btext = re.sub(r'\(property "%s" "[^"]*"' % re.escape(x[1]), lambda m: '(property "%s" "%s"' % (x[1], x[2]), btext, count=1)
        text, tree = btext, parse(btext)
    return text, tree


def pins(tree):
    """[(number, name, etype, x, y, angle, hidden)] from every sub-unit."""
    out = []
    def walk(n):
        if isinstance(n, list) and n and n[0] == "pin" and len(n) > 3 and isinstance(n[1], str):
            d = {k[0]: k for k in n[3:] if isinstance(k, list)}
            at = d["at"]
            hidden = "hide" in n or any(k == ["hide", "yes"] for k in n if isinstance(k, list))
            out.append((d["number"][1], d["name"][1], n[1], float(at[1]), float(at[2]), int(at[3]), hidden))
        elif isinstance(n, list):
            for c in n:
                walk(c)
    walk(tree)
    return out
