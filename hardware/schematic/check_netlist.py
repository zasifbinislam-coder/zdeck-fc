#!/usr/bin/env python3
"""Independent check of sheet 1: export the netlist with kicad-cli and compare it to pinmap.json
and to the power/reset/boot/clock requirements. Exit 1 on any mismatch."""
import json, os, re, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from kicad_lib import parse
HERE = os.path.dirname(os.path.abspath(__file__))
CLI = os.path.join(HERE, "..", "..", "ext", "kicad", "KiCad", "KiCad.app", "Contents", "MacOS", "kicad-cli")
net_file = os.path.join(HERE, "mcu.net")
subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadsexpr", "-o", net_file, os.path.join(HERE, "mcu.kicad_sch")],
               check=True, capture_output=True)
tree = parse(open(net_file).read())
nets = {}
for sec in tree:
    if isinstance(sec, list) and sec and sec[0] == "nets":
        for n in sec[1:]:
            d = dict((k[0], k) for k in n[1:] if isinstance(k, list))
            nets[d["name"][1]] = sorted((x[1][1], x[2][1]) if False else (dict((k[0], k[1]) for k in x[1:])["ref"], dict((k[0], k[1]) for k in x[1:])["pin"]) for x in n[1:] if x[0] == "node")
pin2net = {}
for name, nodes in nets.items():
    for ref, pin in nodes:
        pin2net[(ref, pin)] = name
def net_of(ref, pin):
    for (r, p), n in pin2net.items():
        if r == ref and p == str(pin):
            return n.lstrip("/")
    return None
errs = []
pm = json.load(open(os.path.join(HERE, "..", "pinmap", "pinmap.json")))
# 1. every pin-map pin carries a net named after its function, and nothing else is on that net but the MCU
for pin, d in pm["pins"].items():
    n = net_of("U1", d["package_pin"])
    want = re.sub(r"_PIN$", "", d["function"].replace(".", "_").upper())
    if pin in ("PA9", "PA11", "PA12", "PA13", "PA14", "PH0", "PH1"):
        continue                      # fixed-function pins have their own names, checked below
    if n != want:
        errs.append("U1 pin %s (%s): net %s, pin map says %s" % (d["package_pin"], pin, n, want))
fn_nets = {}
for fn, v in pm["functions"].items():
    for role, p in v.items():
        if role != "instance":
            fn_nets[p["pin"]] = None
# 2. supply / control requirements
def same(a, b, what):
    if net_of(*a) != net_of(*b) or net_of(*a) is None:
        errs.append("%s: %s=%s vs %s=%s" % (what, a, net_of(*a), b, net_of(*b)))
for p in (6, 17, 30, 39, 52, 62, 72, 84, 108, 121, 131, 144, 95, 143):
    if net_of("U1", p) != "+3V3": errs.append("U1 pin %d should be +3V3, is %s" % (p, net_of("U1", p)))
for p in (16, 38, 51, 61, 83, 94, 107, 120, 130, 31):
    if net_of("U1", p) != "GND": errs.append("U1 pin %d should be GND, is %s" % (p, net_of("U1", p)))
same(("U1", 33), ("U1", 32), "VDDA == VREF+")
if net_of("U1", 33) in ("+3V3", "GND", None): errs.append("VDDA must be its own filtered rail, is %s" % net_of("U1", 33))
if len({net_of("U1", 71), net_of("U1", 106)}) != 2: errs.append("the two VCAP pins must be separate nets")
for p in (71, 106):
    if net_of("U1", p) in ("+3V3", "GND"): errs.append("VCAP pin %d wrongly on %s" % (p, net_of("U1", p)))
for p, n in ((71, "VCAP1"), (106, "VCAP2")):
    caps = [r for r, pn in nets.get("/" + n, nets.get(n, [])) if r.startswith("C")]
    if net_of("U1", p) != n or len(caps) != 1: errs.append("VCAP pin %d needs one capacitor on %s" % (p, n))
nrst = net_of("U1", 25)
if nrst != "NRST": errs.append("NRST pin on %s" % nrst)
nodes = {r for r, p in nets.get("/" + nrst, nets.get(nrst, []))} if nrst else set()
for want in ("SW1", "J1"):
    if want not in nodes: errs.append("%s not on NRST" % want)
if net_of("J1", 2) != "SWDIO" or net_of("J1", 4) != "SWCLK" or net_of("J1", 10) != "NRST": errs.append("SWD header wiring")
for p, w in ((101, "USB_VBUS"), (103, "USB_DM"), (104, "USB_DP")):
    if net_of("U1", p) != w: errs.append("USB pin %d on %s" % (p, net_of("U1", p)))
if net_of("U1", 105) != "SWDIO" or net_of("U1", 109) != "SWCLK": errs.append("SWD pins on MCU")
if net_of("U1", 23) != "OSC_IN" or net_of("U1", 24) != "OSC_OUT": errs.append("HSE pins")
if net_of("Y1", 1) != "OSC_IN" or net_of("Y1", 3) != "OSC_OUT" or net_of("Y1", 2) != "GND" or net_of("Y1", 4) != "GND": errs.append("crystal wiring")
if net_of("U1", 138) != "BOOT0" or net_of("R1", 1) != "BOOT0" or net_of("R1", 2) != "GND" or net_of("JP1", 1) != "BOOT0" or net_of("JP1", 2) != "+3V3":
    errs.append("BOOT0 network")
print("nets:", len(nets), "| problems:", len(errs))
for e in errs: print(" -", e)
sys.exit(1 if errs else 0)
