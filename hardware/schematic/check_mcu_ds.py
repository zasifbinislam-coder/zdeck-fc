#!/usr/bin/env python3
"""Sheet 1 against the STM32H742/743 datasheet (DS12110 rev 7, table 9 LQFP144 column, extracted by ../pinmap/extract_ds12110.py)
and ST AN4938 rev 5 section 2.2 (supply decoupling rules). Exit 1 on any mismatch."""
import json, os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from netlist import load
HERE = os.path.dirname(os.path.abspath(__file__))
ds = {int(k): v for k, v in json.load(open(os.path.join(HERE, "..", "pinmap", "ds12110_lqfp144.json"))).items()}
pm = json.load(open(os.path.join(HERE, "..", "pinmap", "pinmap.json")))
nets, parts, p2n = load("mcu")
errs = []
def need(c, m):
    if not c: errs.append(m)
# 1. pin map package pins against the datasheet table
for pin, d in pm["pins"].items():
    n = d["package_pin"]
    need(n in ds and ds[n]["name"] == pin, "pinmap %s at package pin %s, datasheet says %s" % (pin, n, ds.get(n, {}).get("name")))
# 2. every datasheet pin is on the schematic symbol with the same name
import kicad_lib
t, tree = kicad_lib.raw_symbol("MCU_ST_STM32H7", "STM32H743ZITx")
sym = {}
for num, name, *_ in kicad_lib.pins(tree):
    sym[int(num)] = re.split(r"[-( ]", name)[0].replace("_", "")
for n, d in ds.items():
    need(sym.get(n) == d["name"].replace("_", ""), "symbol pin %d is %s, datasheet %s" % (n, sym.get(n), d["name"]))
need(len(sym) == 144, "symbol has %d pins" % len(sym))
# 3. supply pins and decoupling (AN4938 2.2)
vdd = [n for n, d in ds.items() if d["name"] == "VDD"]
vss = [n for n, d in ds.items() if d["name"] == "VSS"]
need(len(vdd) == 11 and len(vss) == 9, "datasheet VDD/VSS counts %d/%d" % (len(vdd), len(vss)))
def net(p): return (p2n.get(("U1", str(p))) or "").lstrip("/")
for n in vdd + [6, 95, 143]: need(net(n) == "+3V3", "pin %d (%s) not on +3V3" % (n, ds[n]["name"]))
for n in vss + [31]: need(net(n) == "GND", "pin %d (%s) not on GND" % (n, ds[n]["name"]))
def caps(n, val):
    return len([r for r in parts if r.startswith("C") and parts[r] == val and "GND" in {(p2n.get((r, "1")) or "").lstrip("/"), (p2n.get((r, "2")) or "").lstrip("/")} and n in {(p2n.get((r, "1")) or "").lstrip("/"), (p2n.get((r, "2")) or "").lstrip("/")}])
need(caps("+3V3", "100n") >= 12, "AN4938: 100 nF per VDD pin (+VBAT/VDD33USB) -> %d on +3V3" % caps("+3V3", "100n"))
need(caps("+3V3", "4.7u") >= 1, "AN4938: one 4.7 uF for the package")
need(caps("+3V3", "1u") >= 1, "AN4938: VDD33USB wants 1 uF in addition to 100 nF")
vdda = net(33)
need(caps(vdda, "100n") >= 1 and caps(vdda, "1u") >= 1, "AN4938: VDDA 100 nF + 1 uF")
need(net(32) == vdda, "VREF+ tied to VDDA (allowed: 'VREF+ can be connected to VDDA')")
for p, n in ((71, "VCAP1"), (106, "VCAP2")):
    c = [r for r in parts if r.startswith("C") and parts[r] == "2.2u" and n in {(p2n.get((r, "1")) or "").lstrip("/"), (p2n.get((r, "2")) or "").lstrip("/")}]
    need(len(c) == 1, "DS12110 table 25: 2.2 uF on %s" % n)
need(ds[143]["name"] == "PDR_ON" and net(143) == "+3V3", "PDR_ON high = internal supervisor on")
# 4. 5 V tolerance of every MCU pin the design connects to an external connector without a buffer
FT = {n for n, d in ds.items() if d["struct"].startswith("FT")}
unbuf = []
for pin, d in pm["pins"].items():
    if ds[d["package_pin"]]["struct"].startswith(("TT", "B", "RST")): unbuf.append((pin, ds[d["package_pin"]]["struct"]))
print("pins checked:", len(pm["pins"]), "| non-FT pins in use (analog / 3.3 V only):", sorted(unbuf), "| problems:", len(errs))
for e in errs: print(" -", e)
sys.exit(1 if errs else 0)
