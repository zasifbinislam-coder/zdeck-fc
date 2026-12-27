#!/usr/bin/env python3
"""Independent check of sheet 2 (power): connectivity from the exported netlist + the design equations, each with the
datasheet it comes from. Exit 1 on any problem."""
import os, sys, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from netlist import load
nets, parts, p2n = load("power")
errs = []
def net(ref, pin): return p2n.get((ref, str(pin)))
def find(value, pin=None, on=None):
    return [r for r, v in parts.items() if v == value and (on is None or on in [net(r, p) for p in (1, 2)])]
def one(value):
    r = [x for x, v in parts.items() if v == value]
    assert len(r) == 1, (value, r); return r[0]
def need(cond, msg):
    if not cond: errs.append(msg)
def val(v):  # "29.4k" -> 29400
    m = re.match(r"([\d.]+)([kMnuRp]?)", v); x = float(m.group(1))
    return x * {"k": 1e3, "M": 1e6, "R": 1, "": 1}.get(m.group(2), 1)
def rpair(top, bot):
    """value of the resistor between two nets"""
    for r, v in parts.items():
        if re.match(r"[\d.]+[kMR]?( link)?$", v or "") and {net(r, 1), net(r, 2)} == {top, bot} and r.startswith("R"):
            return val(v)
    errs.append("no resistor between %s and %s" % (top, bot)); return None

U = {v: r for r, v in parts.items() if r.startswith("U")}
mux, buck, sw = U["TPS2121RUXR"], U["TPS62130RGTR"], [r for r, v in parts.items() if v == "TPS2561DRCR"]
# --- mux (SLVSEA3F)
need(net(mux, 7) == "IN_A" and net(mux, 2) == "IN_B", "mux inputs")
need(net(mux, 1) == "5V_MOD" and net(mux, 8) == "5V_MOD", "mux outputs (both OUT pins)")
need(net(mux, 6) == "GND" and net(mux, 3) == "GND", "PR1 and CP2 must be low for highest-voltage mode")
need(net(mux, 12) == "GND", "mux GND")
need(net(mux, 10) == "ILIM_MUX" and net(mux, 11) == "SS_MUX", "ILIM/SS pins")
rl = rpair("ILIM_MUX", "GND"); ilm = 65.2 / (rl / 1e3) ** 0.861
need(18e3 <= rl <= 100e3, "RILM out of 18-100 k")
need(2.5 <= ilm <= 4.5, "mux current limit %.2f A not between 2.5 and 4.5 A" % ilm)
for a, ov in (("IN_A", "OV_A"), ("IN_B", "OV_B")):
    top, bot = rpair(a, ov), rpair(ov, "GND")
    trip_lo, trip_hi = 1.01 * (top + bot) / bot, 1.1 * (top + bot) / bot
    need(trip_lo > 5.5, "%s OV trip min %.2f V too close to a 5.3 V module" % (a, trip_lo))
    need(trip_hi < 6.5, "%s OV trip max %.2f V above the 6.5 V of TPS7A20/TPS2561" % (a, trip_hi))
# --- buck (SLVSAG7F eq. 6)
r1, r2 = rpair("3V3_BUCK", "FB_BUCK"), rpair("FB_BUCK", "GND")
vout = 0.8 * (1 + r1 / r2)
need(3.2 <= vout <= 3.4, "buck Vout %.3f V" % vout)
need(net(buck, 10) == "5V_SYS" and net(buck, 13) == "5V_SYS", "buck VIN/EN")
need(net(buck, 14) == "3V3_BUCK" and net(buck, 6) == "GND" and net(buck, 7) == "GND" and net(buck, 8) == "GND", "buck VOS/GND/FSW/DEF")
# inductor between SW and the output
L = [r for r, v in parts.items() if r.startswith("L")][0]
need({net(L, 1), net(L, 2)} == {"SW_BUCK", "3V3_BUCK"} and net(buck, 1) == "SW_BUCK", "inductor wiring")
# --- 3V3 rail reaches the supervisor and the link resistor
need(net(U["TPS3839K33DBZR"], 3) == "+3V3", "supervisor VDD")
need(net(U["TPS3839K33DBZR"], 2) == "SUP_RESET", "supervisor RESET")
need(rpair("SUP_RESET", "NRST") == 47e3, "47 k between TPS3839 RESET and NRST")
# --- LDOs
for rail in ("3V3_IMU1", "3V3_IMU2", "3V3_IMU3", "3V3_SENS"):
    ok = [r for r in parts if parts[r] == "TPS7A2033PDBVR" and net(r, 5) == "LDO_" + rail]
    need(len(ok) == 1, "no LDO for " + rail)
    if ok:
        r = ok[0]
        need(net(r, 1) == "5V_SYS" and net(r, 3) == "5V_SYS" and net(r, 2) == "GND", "LDO %s pins" % rail)
        need(rpair("LDO_" + rail, rail) == 0, "link between LDO and " + rail)
# --- switches: IN from the module rail only (so USB alone never powers the peripherals)
outs = []
for s in sw:
    need(net(s, 2) == "5V_MOD" and net(s, 3) == "5V_MOD", "%s IN must be 5V_MOD, not 5V_SYS" % s)
    need(net(s, 4) == "5V_MOD" and net(s, 5) == "5V_MOD", "%s EN" % s)
    il = [n for n in (net(s, 7),)][0]; rlim = rpair(il, "GND")
    need(20e3 <= rlim <= 187e3, "%s RILIM" % s)
    outs += [net(s, 9), net(s, 8)]
need(sorted(outs) == ["5V_CAN", "5V_GNSS", "5V_RADAR", "5V_RADIO"], "switch outputs %s" % outs)
# --- USB diode OR
ds = [r for r, v in parts.items() if r.startswith("D") and v.startswith("B5819W")]
need(sorted((net(d, 2), net(d, 1)) for d in ds) == [("5V_MOD", "5V_SYS"), ("VBUS_RAW", "5V_SYS")], "diode OR")
# --- protection per input
for t in "AB":
    fuse = [r for r, v in parts.items() if r.startswith("F") and {net(r, 1), net(r, 2)} == {"V%s_RAW" % t, "IN_%s" % t}]
    tvs = [r for r, v in parts.items() if v == "SMAJ6.0A" and net(r, 1) == "IN_" + t and net(r, 2) == "GND"]
    need(len(fuse) == 1 and len(tvs) == 1, "input %s needs fuse then TVS to GND (cathode on +5 V)" % t)
    hi, lo = rpair("IN_" + t, "PWR_GOOD_" + t), rpair("PWR_GOOD_" + t, "GND")
    v = 5.4 * lo / (hi + lo)
    need(2.31 < v < 3.6, "PWR_GOOD_%s level %.2f V" % (t, v))
v = 5.4 * rpair("RAIL_5V", "GND") / (rpair("5V_SYS", "RAIL_5V") + rpair("RAIL_5V", "GND"))
need(v < 3.3, "RAIL_5V divider %.2f V" % v)
# --- global names the MCU sheet drives
for g in ("BATTA_V", "BATTA_I", "BATTB_V", "BATTB_I", "PWR_GOOD_A", "PWR_GOOD_B", "RAIL_5V", "NRST", "VBUS_RAW"):
    need(g in nets, "missing net " + g)
print("nets:", len(nets), "| mux limit %.2f A | buck %.3f V | problems: %d" % (ilm, vout, len(errs)))
for e in errs: print(" -", e)
sys.exit(1 if errs else 0)
