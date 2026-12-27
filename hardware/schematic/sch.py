"""Shared schematic-generation infrastructure (KiCad 9 .kicad_sch writer). One sheet per process.
Net names that cross sheets are GLOBAL labels, so sheets connect by name."""
import json, math, os, re, sys, uuid
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from kicad_lib import raw_symbol, parse, pins as sym_pins

PINMAP = json.load(open(os.path.join(HERE, "..", "pinmap", "pinmap.json")))
NS = uuid.UUID("5b0e1f3e-0000-4000-8000-00000000f1c0")
_n = 0
def uid():
    global _n; _n += 1
    return str(uuid.uuid5(NS, SHEET + "-" + str(_n)))
ROOT = str(uuid.uuid5(NS, "root"))
PROJECT = "fc"
PROJECT_ROOT = str(uuid.uuid5(NS, "project-root"))
SHEET = ""
def sheet_uuid(name):
    return str(uuid.uuid5(NS, "sheet-" + name))

out, libs, lib_text = [], {}, {}
refcount = {}

def f(x):
    return ("%.4f" % x).rstrip("0").rstrip(".")

def use_lib(lib, name):
    key = lib + ":" + name
    if key not in libs:
        if lib == "fc_parts":
            import fc_parts
            text = fc_parts.SYMBOLS[name]
            tree = parse(text)
        else:
            text, tree = raw_symbol(lib, name)
        text = text.replace('(symbol "%s"' % name, '(symbol "%s"' % key, 1)
        libs[key] = (tree, sym_pins(tree)); lib_text[key] = text
    return libs[key]

class Sym:
    def __init__(s, lib, name, x, y, rot=0, ref=None, value=None, fp=None, power=False, extra=None):
        s.tree, s.pins = use_lib(lib, name)
        s.x, s.y, s.rot, s.key = x, y, rot, lib + ":" + name
        pre = ref or "U"
        if power:
            refcount["#PWR"] = refcount.get("#PWR", BASE) + 1
            s.ref = "#PWR%04d" % refcount["#PWR"]
        else:
            refcount[pre] = refcount.get(pre, BASE) + 1
            s.ref = "%s%d" % (pre, refcount[pre])
        s.value = value or name
        if fp is None:
            fpv = [x[2] for x in s.tree if isinstance(x, list) and len(x) > 2 and x[0] == "property" and x[1] == "Footprint"]
            fp = fpv[0] if fpv and fpv[0] else None
        s.fp = fp
        s.extra = extra or {}
        s.power = power
        out.append(s)
    def at(s, num):
        for n, name, t, px, py, a, h in s.pins:
            if n == str(num):
                th = math.radians(s.rot)
                rx = px * math.cos(th) - py * math.sin(th)
                ry = px * math.sin(th) + py * math.cos(th)
                return (round(s.x + rx, 4), round(s.y - ry, 4))
        raise KeyError((s.key, num))
    def out_angle(s, num):
        """label angle pointing away from the body at pin `num`"""
        for n, name, t, px, py, a, h in s.pins:
            if n == str(num):
                return (a + int(s.rot) + 180) % 360
        raise KeyError((s.key, num))
    def emit(s):
        hid = "(hide yes)"
        eff = "(effects (font (size 1.27 1.27)))"
        L = ['(symbol (lib_id "%s") (at %s %s %d) (unit 1) (exclude_from_sim no) (in_bom %s) (on_board %s) (dnp no) (uuid "%s")'
             % (s.key, f(s.x), f(s.y), s.rot, "no" if s.power else "yes", "no" if s.power else "yes", uid())]
        offs = 0 if s.power else 5.08
        L.append('(property "Reference" "%s" (at %s %s 0) (effects (font (size 1.27 1.27))%s))' % (s.ref, f(s.x + 3.81), f(s.y - offs), hid if s.power else ""))
        L.append('(property "Value" "%s" (at %s %s 0) (effects (font (size 1.27 1.27))%s))' % (s.value, f(s.x + 3.81), f(s.y - offs + 2.54), hid if s.power and s.key.endswith("PWR_FLAG") is False and False else ""))
        L.append('(property "Footprint" "%s" (at %s %s 0) (effects (font (size 1.27 1.27)) %s))' % (s.fp or "", f(s.x), f(s.y), hid))
        L.append('(property "Datasheet" "" (at %s %s 0) (effects (font (size 1.27 1.27)) %s))' % (f(s.x), f(s.y), hid))
        for k, v in s.extra.items():
            L.append('(property "%s" "%s" (at %s %s 0) (effects (font (size 1.27 1.27)) %s))' % (k, v, f(s.x), f(s.y), hid))
        seen = set()
        for n, *_ in s.pins:
            if n not in seen:
                seen.add(n); L.append('(pin "%s" (uuid "%s"))' % (n, uid()))
        L.append('(instances (project "%s" (path "/%s/%s" (reference "%s") (unit 1))))' % (PROJECT, PROJECT_ROOT, sheet_uuid(SHEET), s.ref))
        return "\n".join(L) + ")"

wires, junctions, labels, ncs = [], [], [], []
def wire(a, b):
    wires.append((a, b))
def junction(p):
    junctions.append(p)
def label(p, name, angle, glob=True):
    labels.append((p, name, angle, glob))
def nc(p):
    ncs.append(p)

def gnd(p):  return Sym("power", "GND", p[0], p[1], power=True, value="GND")
def v33(p):  return Sym("power", "+3V3", p[0], p[1], power=True, value="+3V3")
def flag(p): return Sym("power", "PWR_FLAG", p[0], p[1], power=True, value="PWR_FLAG")

CF = "Capacitor_SMD:C_0402_1005Metric"
CF6 = "Capacitor_SMD:C_0603_1608Metric"
RF = "Resistor_SMD:R_0402_1005Metric"

def cap(x, y, val, fp=CF):
    c = Sym("Device", "C", x, y, ref="C", value=val, fp=fp)
    return c
def res(x, y, val, rot=0):
    return Sym("Device", "R", x, y, rot=rot, ref="R", value=val, fp=RF)


BASE = 0
SHEET_BASE = {"mcu": 0, "power": 100, "sensors": 200, "comms": 300, "io": 400}

def begin(name):
    """Start a new sheet: reset all state; ROOT uuid derives from the sheet name."""
    global ROOT, _n, SHEET, BASE
    SHEET = name; _n = 0; BASE = SHEET_BASE[name]
    ROOT = str(uuid.uuid5(NS, "root-" + name))
    for c in (out, wires, junctions, labels, ncs):
        c.clear()
    libs.clear(); lib_text.clear(); refcount.clear()

def _emit_label(p, name, ang, glob):
    just = "left" if ang in (0, 90) else "right"
    eff = '(effects (font (size 1.27 1.27)) (justify %s))' % just
    if glob:
        return '(global_label "%s" (shape bidirectional) (at %s %s %d) %s (uuid "%s"))' % (name, f(p[0]), f(p[1]), ang, eff, uid())
    return '(label "%s" (at %s %s %d) %s (uuid "%s"))' % (name, f(p[0]), f(p[1]), ang, eff, uid())

def _split(wl):
    """Split every wire at junction points inside it, so T-joins are endpoint-to-endpoint."""
    res = []
    for a, b in wl:
        pts = [a, b]
        for j in junctions:
            if j not in pts and abs((b[0]-a[0])*(j[1]-a[1]) - (b[1]-a[1])*(j[0]-a[0])) < 1e-6 \
               and min(a[0], b[0]) - 1e-6 <= j[0] <= max(a[0], b[0]) + 1e-6 and min(a[1], b[1]) - 1e-6 <= j[1] <= max(a[1], b[1]) + 1e-6:
                pts.append(j)
        pts.sort(key=lambda p: (p[0] - a[0]) ** 2 + (p[1] - a[1]) ** 2)
        res += [(pts[i], pts[i + 1]) for i in range(len(pts) - 1) if pts[i] != pts[i + 1]]
    return res

SHARE = "${KIPRJMOD}/../../ext/kicad/KiCad/KiCad.app/Contents/SharedSupport"
SYM_LIBS = ["Connector", "Connector_Generic", "Device", "Jumper", "MCU_ST_STM32H7", "Power_Management", "Power_Protection", "Regulator_Switching",
            "Sensor_Magnetic", "Sensor_Motion", "Switch", "Transistor_FET", "power"]
FP_LIBS = ["Button_Switch_SMD", "Capacitor_SMD", "Connector_Card", "Connector_JST", "Connector_PinHeader_1.27mm", "Connector_PinHeader_2.54mm", "Connector_USB", "Jumper",
           "Crystal", "Diode_SMD", "Fuse", "Inductor_SMD", "LED_SMD", "Package_DFN_QFN", "Package_LGA", "Package_QFP", "Package_SO", "Package_SON", "Package_TO_SOT_SMD",
           "Resistor_SMD", "TestPoint"]

def write(name, title, paper="A1", note=""):
    import fc_parts
    parts = ['(kicad_sch (version 20250114) (generator "eeschema") (generator_version "9.0") (uuid "%s") (paper "%s")' % (ROOT, paper),
             '(title_block (title "%s") (comment 1 "GENERATED by hardware/schematic/gen_%s.py - do not edit by hand"))' % (title, name),
             "(lib_symbols"] + list(lib_text.values()) + [")"]
    parts += ['(wire (pts (xy %s %s) (xy %s %s)) (stroke (width 0) (type default)) (uuid "%s"))' % (f(a[0]), f(a[1]), f(b[0]), f(b[1]), uid()) for a, b in _split(wires)]
    parts += ['(junction (at %s %s) (diameter 0) (color 0 0 0 0) (uuid "%s"))' % (f(p[0]), f(p[1]), uid()) for p in junctions]
    parts += ['(no_connect (at %s %s) (uuid "%s"))' % (f(p[0]), f(p[1]), uid()) for p in ncs]
    parts += [_emit_label(*l) for l in labels]
    parts += [s.emit() for s in out]
    parts += ['(sheet_instances (path "/" (page "1")))', ")"]
    rows = "".join('  (lib (name "%s")(type "KiCad")(uri "%s/symbols/%s.kicad_sym")(options "")(descr ""))\n' % (n, SHARE, n) for n in SYM_LIBS)
    rows += '  (lib (name "fc_parts")(type "KiCad")(uri "${KIPRJMOD}/fc_parts.kicad_sym")(options "")(descr ""))\n'
    open(os.path.join(HERE, "sym-lib-table"), "w").write("(sym_lib_table\n  (version 7)\n%s)\n" % rows)
    rows = "".join('  (lib (name "%s")(type "KiCad")(uri "%s/footprints/%s.pretty")(options "")(descr ""))\n' % (n, SHARE, n) for n in FP_LIBS)
    rows += '  (lib (name "fc")(type "KiCad")(uri "${KIPRJMOD}/../footprints/fc.pretty")(options "")(descr ""))\n'
    open(os.path.join(HERE, "fp-lib-table"), "w").write("(fp_lib_table\n  (version 7)\n%s)\n" % rows)
    open(os.path.join(HERE, "fc.kicad_pro"), "w").write('{"meta":{"filename":"fc.kicad_pro","version":3}}\n')
    open(os.path.join(HERE, "fc_parts.kicad_sym"), "w").write(fc_parts.library_text())
    dst = os.path.join(HERE, name + ".kicad_sch")
    open(dst, "w").write("\n".join(parts) + "\n")
    print("wrote", dst, "| NC:", len(ncs), "| symbols:", len(out), "| wires:", len(wires), "| labels:", len(labels))
