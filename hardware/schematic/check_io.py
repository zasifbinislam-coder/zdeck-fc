#!/usr/bin/env python3
"""Independent check of sheet 5 + whole-design coverage: every MCU signal in pinmap.json reaches a part on some sheet, every
external line has ESD + the right conditioning, connector pinouts as designed, buffers wired per TI SCES381N."""
import os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from netlist import load
nets, parts, p2n = load("io")
errs = []
def clean(d): return {k.lstrip("/"): v for k, v in d.items()}
nets = clean(nets)
def net(r, p): return (p2n.get((r, str(p))) or "").lstrip("/")
def on(n): return nets.get(n, [])
def need(c, m):
    if not c: errs.append(m)
ext = sorted(n for n in nets if n.endswith("_EXT"))
def kind(r): return parts[r]
for e in ext:
    nodes = on(e)
    conns = [r for r, p in nodes if r.startswith("J")]
    esd = [r for r, p in nodes if kind(r) == "TPD4E05U06DQA"]
    need(len(conns) == 1, "%s: %d connector pins" % (e, len(conns)))
    if e == "RAIL_SERVO_EXT":      # 0-36 V input: TVS, never the 5.5 V ESD array
        need(not esd and [r for r, p in nodes if kind(r) == "SMAJ36A"], "RAIL_SERVO_EXT needs SMAJ36A and no 5.5 V ESD array")
        continue
    need(len(esd) == 1, "%s: %d ESD diodes (want 1; TI SLVS: channels are pins 1,2,4,5)" % (e, len(esd)))
    for r, p in nodes:
        if kind(r) == "TPD4E05U06DQA": need(p in ("1", "2", "4", "5"), "%s on ESD pin %s" % (e, p))
# motor outputs: 33R series, 10k pulldown on the MCU side
for grp in "AB":
    for i in range(1, 5):
        m = "MOTORS_%s_CH%d" % (grp, i)
        ser = [r for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {m, m + "_EXT"}]
        pd = [r for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {m, "GND"}]
        need(len(ser) == 1 and kind(ser[0]) == "33R", m + " series 33R")
        need(len(pd) == 1 and kind(pd[0]) == "10k", m + " 10k pull-down")
for m in ("PAYLOAD1", "PAYLOAD2", "PAYLOAD3", "PAYLOAD4", "PUMP_PWM", "ESC_PWR_EN", "SAFETY_LED"):
    pd = [r for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {m, "GND"} and kind(r) == "10k"]
    need(len(pd) == 1, m + " 10k pull-down (output must be off at reset)")
# inputs: ext -> 100k pull-up to 3V3 -> buffer -> MCU net
bufs = [r for r in parts if kind(r) == "SN74LVC2G17DBVR"]
inputs = ["GNSS1_RX", "GNSS2_RX", "RADAR_RX", "OBSTACLE_RX", "RC_RX", "TELEM_RX", "ESC_TEL_RX", "FLOW1", "FLOW2", "LID_SENSE", "TANK_CAP_SENSE", "SAFETY_SW"]
for m in inputs:
    ok = [(b, a, y) for b in bufs for a, y in (("1", "6"), ("3", "4")) if net(b, a) == m + "_EXT" and net(b, y) == m]
    need(len(ok) == 1, m + ": buffer A->Y path (SCES381N: 1A 1->1Y 6, 2A 3->2Y 4)")
    far = "GND" if m == "SAFETY_SW" else "+3V3"        # DS-009: the safety switch drives 3V3 when pressed -> pull-down
    pu = [r for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {far, m + "_EXT"} and kind(r) == "100k"]
    need(len(pu) == 1, m + " 100k to " + far)
for b in bufs:
    need(net(b, 5) == "+3V3" and net(b, 2) == "GND", "buffer %s power pins" % b)
# analog
for m, top, bot in (("TANK_LEVEL", "15k", "22k"), ("TANK_PRESSURE", "15k", "22k"), ("RAIL_SERVO", "100k", "10k")):
    t = [r for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {m + "_EXT", m + "_DIV"}]
    b = [r for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {m + "_DIV", "GND"}]
    need(len(t) == 1 and kind(t[0]) == top and len(b) == 1 and kind(b[0]) == bot, m + " divider")
    hi = 36.0 if m == "RAIL_SERVO" else 5.25
    v = hi * int(parts[b[0]][:-1]) / (int(parts[t[0]][:-1]) + int(parts[b[0]][:-1]))
    need(v < 3.3, "%s divider %.2f V" % (m, v))
# connector pinouts
conn = {parts[r]: r for r in parts if r.startswith("J")}
def pins(title): r = conn[title]; return [net(r, i) for i in range(1, 11) if net(r, i) or True]
def ser(title, rail, n): return (title, [rail, n + "_TX_EXT", n + "_RX_EXT", "", "", "GND"])     # DS-009 telemetry pinout, CTS/RTS floating
exp = dict([
 ("GNSS 1 + safety switch + buzzer (JST-GH 10)", ["5V_GNSS", "GNSS1_TX_EXT", "GNSS1_RX_EXT", "I2C1_SCL", "I2C1_SDA", "SAFETY_SW_EXT", "SAFETY_LED_EXT", "3V3_GPS", "BUZZ_N", "GND"]),
 ("GNSS 2 (JST-GH 6)", ["5V_GNSS", "GNSS2_TX_EXT", "GNSS2_RX_EXT", "I2C2_SCL", "I2C2_SDA", "GND"]),
 ser("Radar altimeter UART (JST-GH 6)", "5V_RADAR", "RADAR"), ser("Obstacle radar UART (JST-GH 6)", "5V_RADAR", "OBSTACLE"),
 ser("RC receiver (JST-GH 6)", "5V_RADIO", "RC"), ser("Telemetry radio (JST-GH 6)", "5V_RADIO", "TELEM"),
 ("Payload driver module: 3.3 V logic (JST-GH 6)", ["PAYLOAD1_EXT", "PAYLOAD2_EXT", "PAYLOAD3_EXT", "PAYLOAD4_EXT", "PUMP_PWM_EXT", "GND"]),
])
for t, want in exp.items():
    r = conn[t]; got = [net(r, i) for i in range(1, len(want) + 1)]
    need(got == want, "%s pinout %s" % (t, got))
r = conn["Motor outputs 1-8 + servo-rail sense (JST-GH 10)"]
need([net(r, i) for i in range(1, 11)] == ["RAIL_SERVO_EXT"] + ["MOTORS_A_CH%d_EXT" % i for i in (1, 2, 3, 4)] + ["MOTORS_B_CH%d_EXT" % i for i in (1, 2, 3, 4)] + ["GND"], "motor connector pinout")
# I2C pull-ups live on this sheet? (only the buses' own nets must reach connectors)
for n in ("I2C1_SCL", "I2C1_SDA", "I2C2_SCL", "I2C2_SDA"):
    need(len([1 for r, p in on(n) if r.startswith("J")]) == 1, n + " not on exactly one connector")
    pu = [r for r, p in on(n) if r.startswith("R") and kind(r) == "1.5k"]
    need(len(pu) == 1, n + " DS-009 1.5k pull-up to 3V3")
need(len([r for r in parts if r.startswith("R") and kind(r) == "0R link" and {net(r, 1), net(r, 2)} == {"+3V3", "3V3_GPS"}]) == 1, "3V3_GPS link")
need(not [r for r in parts if parts[r].startswith("Safety") or "Buzzer 5 V" in parts[r]], "old SAFETY/buzzer connectors must be gone")
# whole-design coverage: every pin-map function name is used by at least one non-MCU sheet
import json
pm = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pinmap", "pinmap.json")))
other = set()
for sheet in ("power", "sensors", "comms"):
    n2, _, _ = load(sheet); other |= {k.lstrip("/") for k in n2}
other |= set(nets)
names = set()
for fn, v in pm["functions"].items():
    for role, p in v.items():
        if role == "instance" or p["pin"] in ("PA9", "PA11", "PA12", "PA13", "PA14", "PH0", "PH1"): continue
        names.add(fn.upper() if role == "pin" else ("%s_%s" % (fn, role)).upper())
        # ("pwr_good_a" etc. are named identically)
missing = sorted(n for n in names if n not in other and n not in {k for k in nets})
need(not missing, "MCU signals with no other-sheet connection: %s" % missing)
print("nets:", len(nets), "| external lines:", len(ext), "| buffers:", len(bufs), "| MCU signals covered:", len(names) - len(missing), "/", len(names), "| problems:", len(errs))
for e in errs: print(" -", e)
sys.exit(1 if errs else 0)
