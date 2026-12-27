"""Every schematic pin must land on a pad of the chosen footprint (catches symbol/footprint pin-name mismatches)."""
import sys
from common import *
comps, nets = load_netlist()
bad, cache = [], {}
for ref, c in comps.items():
    if c["fp"] not in cache:
        fp = load_fp(c["fp"]); cache[c["fp"]] = {p.GetNumber() for p in fp.Pads()}
pins = {}
for n, nodes in nets.items():
    for ref, pin in nodes:
        pins.setdefault(ref, set()).add(pin)
for ref, ps in sorted(pins.items()):
    miss = ps - cache[comps[ref]["fp"]]
    if miss: bad.append((ref, comps[ref]["value"], comps[ref]["fp"], sorted(miss)))
print("components:", len(comps), "| footprints:", len(cache), "| symbol pins with no pad:", len(bad))
for b in bad: print(" ", b)
