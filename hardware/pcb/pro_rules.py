"""Write design rules + net classes into fc.kicad_pro (plain JSON; run after gen_pcb.py)."""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__))
f = os.path.join(HERE, "fc.kicad_pro")
p = json.load(open(f))
r = p["board"]["design_settings"]["rules"]
r.update({"min_clearance": 0.15, "min_track_width": 0.15, "min_via_diameter": 0.6, "min_through_hole_diameter": 0.3,
          "min_copper_edge_clearance": 0.4, "min_hole_clearance": 0.25, "min_via_annular_width": 0.15})
base = p["net_settings"]["classes"][0]
base.update({"clearance": 0.15, "track_width": 0.2, "via_diameter": 0.6, "via_drill": 0.3})
power = dict(base, name="Power", track_width=0.5, via_diameter=0.8, via_drill=0.4, priority=1)
p["net_settings"]["classes"] = [base, power]
pats = ["+3V3", "5V_*", "IN_?", "V?_RAW", "VBUS_RAW", "3V3_*", "LDO_*", "SW_BUCK", "HEAT_D", "BUZZ_N", "5V_MOD"]
p["net_settings"]["netclass_patterns"] = [{"netclass": "Power", "pattern": x} for x in pats]
json.dump(p, open(f, "w"), indent=2)
print("rules written: default 0.15/0.2 via 0.6/0.3, Power 0.5 via 0.8/0.4")
