#!/usr/bin/env python3
"""Sheet 1 generator: MCU, clock, reset, boot, SWD  ->  mcu.kicad_sch

Every MCU I/O pin and its net name comes from hardware/pinmap/pinmap.json, so the schematic cannot
drift from the pin map. Run, then ERC:   python3 hardware/schematic/gen_mcu.py && sh hardware/schematic/erc.sh
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sch
from sch import *
sch.begin("mcu")
# ---------------------------------------------------------------- net names from pinmap.json
FIXED = {"PA9": "USB_VBUS", "PA11": "USB_DM", "PA12": "USB_DP", "PA13": "SWDIO", "PA14": "SWCLK",
         "PH0": "OSC_IN", "PH1": "OSC_OUT"}
netname = {}                               # MCU pin -> net label
for fn, v in PINMAP["functions"].items():
    for role, p in v.items():
        if role == "instance":
            continue
        pin = p["pin"]
        if pin in FIXED:
            nm = FIXED[pin]
        elif role == "pin":
            nm = fn.upper()
        else:
            nm = ("%s_%s" % (fn, role)).upper()
        assert pin not in netname, pin
        netname[pin] = nm
assert len(set(netname.values())) == len(netname), "duplicate net names"
assert set(netname) == set(PINMAP["pins"]), set(netname) ^ set(PINMAP["pins"])

# ---------------------------------------------------------------- the MCU
MX, MY = 320.04, 297.18                    # sheet is A1; centre on the 2.54 grid
U1 = Sym("MCU_ST_STM32H7", "STM32H743ZITx", MX, MY, ref="U", value="STM32H743ZIT6",
         fp="Package_QFP:LQFP-144_20x20mm_P0.5mm")
bynum = {}
for n, name, t, px, py, a, h in U1.pins:
    bynum.setdefault(n, (name, t, a))
assert len(bynum) == 144

used = set()
for pin, d in PINMAP["pins"].items():
    num = str(d["package_pin"])
    name, t, a = bynum[num]
    assert name.split("-")[0].split(" ")[0] == pin, "pin map says %s=%s, symbol says %s" % (num, pin, name)
    p = U1.at(num)
    # label points away from the body
    label(p, netname[pin], {0: 180, 180: 0, 90: 270, 270: 90}[a])
    used.add(num)

SUPPLY = {"VDD", "VSS", "VSSA", "VDDA", "VBAT", "VDD33_USB", "VCAP", "VREF+", "PDR_ON", "NRST", "BOOT0"}
for num, (name, t, a) in bynum.items():           # every pin not in the map and not a supply pin
    if num in used or name in SUPPLY:
        continue
    nc(U1.at(num)); used.add(num)

def ptn(name):
    return [(n, U1.at(n)) for n, (nm, t, a) in sorted(bynum.items(), key=lambda kv: int(kv[0])) if nm == name]

# ---- VDD bus on top: 11 VDD + VBAT + VDD33_USB, one 100 nF each, 4.7 uF bulk
top = [(n, p) for n, p in ptn("VDD") + ptn("VBAT") + ptn("VDD33_USB")]
top.sort(key=lambda t: t[1][0])
BUS_Y = round(top[0][1][1] - 7.62, 4)
xs = [p[0] for _, p in top]
caps_x = [xs[0] - 5.08 * (len(top) + 2 - i) + 40.64 for i in range(len(top) + 1)]
caps_x = [round(xs[0] - 25.4 + 5.08 * i, 4) for i in range(len(top) + 2)]
bus_x0, bus_x1 = min(caps_x[0], xs[0]) - 5.08, max(caps_x[-1], xs[-1])
wire((bus_x0, BUS_Y), (bus_x1, BUS_Y))
for n, p in top:
    wire(p, (p[0], BUS_Y)); junction((p[0], BUS_Y))
for i, cx in enumerate(caps_x):
    # AN4938: 100 nF per VDD pin + 4.7 uF for the package; VDD33USB additionally wants 1 uF
    val, fp = ("4.7u", CF6) if i == len(caps_x) - 1 else (("1u", CF6) if i == len(caps_x) - 2 else ("100n", CF))
    c = cap(cx, BUS_Y - 6.35, val, fp)
    wire(c.at(2), (cx, BUS_Y)); junction((cx, BUS_Y))
    gnd(c.at(1))
v33((bus_x0, BUS_Y)); junction((bus_x0, BUS_Y)) if False else None
wire((bus_x0 + 5.08, BUS_Y), (bus_x0 + 5.08, BUS_Y))  if False else None

# ---- VSS / VSSA on the bottom (stacked pins share one point)
for name in ("VSS", "VSSA"):
    n, p = ptn(name)[0]
    g = gnd((p[0], round(p[1] + 5.08, 4))); wire(p, (p[0], round(p[1] + 5.08, 4)))
vss_p = ptn("VSS")[0][1]
vssa_p = ptn("VSSA")[0][1]

# ---- VDDA: ferrite bead from 3V3, 1 uF + 100 nF, VREF+ tied to it with 1 uF + 100 nF
vdda = ptn("VDDA")[0][1]
vref = ptn("VREF+")[0][1]
FBX = round(vdda[0] + 10.16, 4)
ay = round(BUS_Y - 10.16, 4)                         # analog rail row
wire(vdda, (vdda[0], ay))
wire((vdda[0], ay), (FBX + 12.7, ay))
fb = Sym("Device", "FerriteBead", FBX, round(ay - 6.35, 4), ref="FB", value="BLM18PG221SN1D", fp="Inductor_SMD:L_0603_1608Metric")
# ferrite: vertical, pin1 top, pin2 bottom -> 3V3 on top, VDDA on bottom
wire(fb.at(2), (FBX, ay)); junction((FBX, ay)); wire((FBX, ay), (FBX + 0.0, ay)) if False else None
v33(fb.at(1))
jx = FBX + 7.62
for k, (val, fp) in enumerate([("1u", CF6), ("100n", CF)]):
    c = cap(round(jx + 5.08 * k, 4), round(ay + 6.35, 4), val, fp)
    # cap top pin on the analog rail, bottom to GND
    wire(c.at(1), (c.x, ay)); junction((c.x, ay)); gnd(c.at(2))
flag((round(FBX + 12.7 - 5.08, 4), ay))     # ferrite is passive: ERC needs a driver on the analog rail
VRX0 = None
VRX = round(vref[0] - 20.32, 4)
wire(vref, (VRX, vref[1]))
# VREF+ goes to the analog rail through a short route above the MCU left edge
ry = round(ay - 10.16, 4)
wire((VRX, vref[1]), (VRX, ry)); wire((VRX, ry), (FBX + 12.7, ry)); wire((FBX + 12.7, ry), (FBX + 12.7, ay))
junction((FBX + 12.7, ay))
for k, (val, fp) in enumerate([("1u", CF6), ("100n", CF)]):
    cx = round(VRX + 7.62 + 5.08 * k, 4)
    c = cap(cx, round(ry + 6.35 + 0.0, 4), val, fp)
    wire(c.at(1), (cx, ry)); junction((cx, ry)); gnd(c.at(2))

# ---- VCAP x2: 2.2 uF each to GND
for k, (n, p) in enumerate(ptn("VCAP")):
    label((round(p[0] - 5.08, 4), p[1]), "VCAP%d" % (k + 1), 180, glob=False)
    c = cap(round(p[0] - 12.7, 4), p[1] + 0.0, "2.2u", CF6)
    c.rot = 90
    # rotated 90: pin1 to the right, pin2 to the left
    wire(p, c.at(1)); gnd((c.at(2)[0] - 2.54, c.at(2)[1])); wire(c.at(2), (c.at(2)[0] - 2.54, c.at(2)[1]))

# ---- PDR_ON -> 3V3 (brown-out reset enabled)
n, p = ptn("PDR_ON")[0]
q = (round(p[0] - 5.08, 4), p[1]); wire(p, q); v33(q)

# ---- NRST: label + 100 nF + push button + SWD header reset, test point
n, p = ptn("NRST")[0]
label(p, "NRST", 180)
n, p = ptn("BOOT0")[0]
label(p, "BOOT0", 180)

# ================= blocks, left of the MCU, connected by labels =================
def lab(p, name, ang=0):
    label(p, name, ang)

# reset: NRST --+-- SW_Push -- GND ; 100 nF to GND
BX, BY = 120.0, 150.0
BX, BY = 127.0, 152.4
lab((BX, BY), "NRST", 180)
sw = Sym("Switch", "SW_Push", BX + 10.16, BY, ref="SW", value="RESET", fp="Button_Switch_SMD:SW_SPST_B3S-1000")
wire((BX, BY), sw.at(1)); gnd(sw.at(2))
wire((BX, BY), (BX + 0.0, BY))
c = cap(BX + 7.62, BY + 10.16, "100n"); wire((BX, BY), (BX, BY + 6.35 - 3.81 + 3.81 - 6.35 + 0)) if False else None
wire((BX, BY), (c.at(1)[0], BY)) if False else None
# neater: cap hangs off the NRST net below the switch row
junction((BX + 2.54, BY)); wire((BX, BY), (BX + 2.54, BY)); wire((BX + 2.54, BY), (BX + 2.54, BY + 6.35))
c.x = BX + 2.54; c.y = BY + 10.16
gnd(c.at(2))
tp = Sym("Connector", "TestPoint", BX - 5.08, BY + 7.62, ref="TP", value="TP_NRST", fp="TestPoint:TestPoint_Pad_D1.5mm")
# test point pin points down; hook to the net
wire((BX, BY), (BX - 5.08, BY)); wire((BX - 5.08, BY), tp.at(1))

# boot: BOOT0 -- 10k -- GND ; jumper BOOT0 <-> 3V3 (DFU)
BX2, BY2 = 127.0, 195.58
lab((BX2, BY2), "BOOT0", 180)
r = res(BX2 + 10.16, BY2 + 6.35, "10k")
wire((BX2, BY2), (BX2 + 10.16, BY2)); wire((BX2 + 10.16, BY2), r.at(1)); gnd(r.at(2))
junction((BX2 + 10.16, BY2))
jp = Sym("Connector_Generic", "Conn_01x02", BX2 + 25.4, BY2, ref="JP", value="BOOT0 -> 3V3 (DFU)",
         fp="Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical")
wire((BX2 + 10.16, BY2), jp.at(1)); v33(jp.at(2))
tp = Sym("Connector", "TestPoint", BX2 + 15.24, BY2 - 7.62, ref="TP", value="TP_BOOT0", fp="TestPoint:TestPoint_Pad_D1.5mm")
wire((BX2 + 5.08, BY2), (BX2 + 5.08, BY2 + 7.62 - 0)); junction((BX2 + 5.08, BY2))
tp.x, tp.y = BX2 + 5.08, BY2 + 7.62

# HSE: 8 MHz crystal (CL = 8 pF), C = 2*(CL - Cstray) = 2*(8 - 3) = 10 pF
HX, HY = 127.0, 241.3
y1 = Sym("Device", "Crystal_GND24", HX + 20.32, HY, ref="Y", value="8MHz CL8pF",
         fp="Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm")
lab((HX, HY), "OSC_IN", 180); wire((HX, HY), y1.at(1))
lab((HX + 40.64, HY), "OSC_OUT", 0); wire(y1.at(3), (HX + 40.64, HY))
gnd(y1.at(2)); wire(y1.at(2), y1.at(4)) if False else gnd(y1.at(4)) if False else None
wire(y1.at(2), y1.at(4))
for x0, side in ((HX + 5.08, y1.at(1)), (HX + 35.56, y1.at(3))):
    cc = cap(x0, HY + 10.16, "10p")
    wire((x0, HY), (x0, HY + 6.35)); junction((x0, HY)); gnd(cc.at(2))
    wire((x0, HY), side)

# SWD: 10-pin Cortex debug header 1.27 mm
SX, SY = 127.0, 285.75
sw1 = Sym("Connector", "Conn_ARM_JTAG_SWD_10", SX, SY, ref="J", value="SWD",
          fp="Connector_PinHeader_1.27mm:PinHeader_2x05_P1.27mm_Vertical_SMD")
v33(sw1.at(1)); gnd(sw1.at(3)); wire(sw1.at(3), sw1.at(5)) if False else None
gnd(sw1.at(9)) if False else None
wire(sw1.at(3), sw1.at(9))
for num, net in (("2", "SWDIO"), ("4", "SWCLK"), ("10", "NRST")):
    p = sw1.at(num); q = (round(p[0] + 7.62, 4), p[1]); wire(p, q); lab(q, net, 0)
nc(sw1.at(6)); nc(sw1.at(8))
nc(sw1.at(7))

sch.write("mcu", "Flight controller v1 - sheet 1: MCU, clock, reset, boot, SWD")
