#!/usr/bin/env python3
"""Board generator (stage 1: outline, stackup, rules, placement, planes).  Run with KiCad's python:
    sh hardware/pcb/build.sh
Reads the schematic netlist (fc.xml), loads every footprint from the KiCad / fc.pretty libraries, places them, adds the planes.
Routing is NOT done here (see README)."""
import math, os, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *

W, H = 100.0, 65.0                      # board size, mm (origin = top-left corner of the outline)
OX, OY = 60.0, 50.0                      # where the board sits on the KiCad page
comps, nets = load_netlist()
board = pcbnew.BOARD()
board.SetCopperLayerCount(6)
OX, OY = 90.0, 70.0
V = lambda x, y: pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))

# ---------------------------------------------------------------- nets
netinfo = {}
for name in nets:
    n = pcbnew.NETINFO_ITEM(board, name)
    board.Add(n); netinfo[name] = n
pad_net = {}
for name, nodes in nets.items():
    for ref, pin in nodes:
        pad_net[(ref, pin)] = name
net_of_ref = {}
for (ref, pin), n in pad_net.items():
    net_of_ref.setdefault(ref, set()).add(n)

# ---------------------------------------------------------------- footprints
fps, info = {}, {}
for ref, c in comps.items():
    fp = load_fp(c["fp"])
    fp.SetReference(ref); fp.SetValue(c["value"])
    for pad in fp.Pads():
        n = pad_net.get((ref, pad.GetNumber()))
        if n: pad.SetNet(netinfo[n])
    fps[ref] = fp
    cy = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
    if cy.GetWidth() == 0: cy = fp.GetBoundingBox(False, False)
    pads = [p for p in fp.Pads() if (ref, p.GetNumber()) in pad_net]
    tht = any(p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH) for p in fp.Pads())
    info[ref] = {"tht": tht, "w": pcbnew.ToMM(cy.GetWidth()), "h": pcbnew.ToMM(cy.GetHeight()),
                 "cx": pcbnew.ToMM(cy.GetX() + cy.GetWidth() / 2), "cy": pcbnew.ToMM(cy.GetY() + cy.GetHeight() / 2),
                 "pads": {p.GetNumber(): (pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)) for p in pads}}

def kind(ref):
    return "".join(ch for ch in ref if ch.isalpha() or ch == "#")

occ = {"F": [(0.0, 0.0, 8.0, 8.0), (W - 8.0, 0.0, W, 8.0), (0.0, H - 8.0, 8.0, H), (W - 8.0, H - 8.0, W, H)], "B": [(0.0, 0.0, 8.0, 8.0), (W - 8.0, 0.0, W, 8.0), (0.0, H - 8.0, 8.0, H), (W - 8.0, H - 8.0, W, H)]}   # mounting-hole keep-outs
pos = {}                                  # ref -> (x, y, angle, side)  (board mm)

def rect_of(ref, x, y, a):
    i = info[ref]; w, h = (i["h"], i["w"]) if int(a) % 180 else (i["w"], i["h"])
    # courtyard centre offset rotates with the part
    t = math.radians(a); ox = i["cx"] * math.cos(t) + i["cy"] * math.sin(t); oy = -i["cx"] * math.sin(t) + i["cy"] * math.cos(t)
    return (x + ox - w / 2, y + oy - h / 2, x + ox + w / 2, y + oy + h / 2)

def free(ref, x, y, a, side, margin=0.25):
    r = rect_of(ref, x, y, a)
    if r[0] < 1.0 or r[1] < 1.0 or r[2] > W - 1.0 or r[3] > H - 1.0: return False
    for q in (occ["F"] + occ["B"] if info[ref]["tht"] else occ[side]):
        if r[0] < q[2] + margin and r[2] > q[0] - margin and r[1] < q[3] + margin and r[3] > q[1] - margin: return False
    return True

def put_pref(ref, x, y, a=0):
    """put at the preferred spot if free, else the nearest free spot on F, then on B"""
    for side in ("F", "B"):
        for ring in range(0, 40):
            r = ring * 0.8
            for k in range(0, 24 if ring else 1):
                px = x + r * math.cos(math.radians(k * 15.0)); py = y + r * math.sin(math.radians(k * 15.0))
                if free(ref, px, py, a, side): return put(ref, round(px, 2), round(py, 2), a, side)
    raise RuntimeError("no space for " + ref)

def put(ref, x, y, a=0, side="F"):
    pos[ref] = (x, y, a, side); occ[side].append(rect_of(ref, x, y, a))
    if info[ref]["tht"]:                                   # through-hole parts block both sides
        occ["B" if side == "F" else "F"].append(rect_of(ref, x, y, a))

def pad_abs(ref, pin):
    x, y, a, side = pos[ref]; px, py = info[ref]["pads"][pin]
    if side == "B": px = -px
    t = math.radians(a)
    return (x + px * math.cos(t) + py * math.sin(t), y - px * math.sin(t) + py * math.cos(t))

# ---------------------------------------------------------------- anchors: fixed positions (board mm)
def rot_to(ref, local_dir, want):
    """angle (deg) so that local_dir (dx,dy) points along want (dx,dy)"""
    for a in (0, 90, 180, 270):
        t = math.radians(a); dx = local_dir[0] * math.cos(t) + local_dir[1] * math.sin(t); dy = -local_dir[0] * math.sin(t) + local_dir[1] * math.cos(t)
        if abs(dx - want[0]) < 0.1 and abs(dy - want[1]) < 0.1: return a
    return 0

byval = {}
for ref, c in comps.items(): byval.setdefault(c["value"], []).append(ref)
def one(v, n=0): return sorted(byval[v], key=lambda r: (len(r), r))[n]

def edge_connector(ref, edge, coord):
    """JST-GH / USB / header on a board edge, mating face outward. coord = position along the edge (mm)."""
    i = info[ref]
    pads = list(i["pads"].values()); pcx = sum(p[0] for p in pads) / len(pads); pcy = sum(p[1] for p in pads) / len(pads)
    mate = (0, 1) if pcy < i["cy"] else (0, -1)           # opening is opposite to the side where the solder tails are
    want = {"top": (0, -1), "bottom": (0, 1), "left": (-1, 0), "right": (1, 0)}[edge]
    a = rot_to(ref, mate, want)
    wd, ht = (i["h"], i["w"]) if a % 180 else (i["w"], i["h"])
    depth = ht if edge in ("top", "bottom") else wd
    if edge == "top": x, y = coord, depth / 2 + 0.2
    elif edge == "bottom": x, y = coord, H - depth / 2 - 0.2
    elif edge == "left": x, y = depth / 2 + 0.2, coord
    else: x, y = W - depth / 2 - 0.2, coord
    # courtyard is centred on the footprint origin for these parts, so x,y is the part centre
    put(ref, x, y, a)

jst = lambda title: [r for r in comps if comps[r]["value"] == title][0]
TOP = ["GNSS 1 + safety switch + buzzer (JST-GH 10)", "GNSS 2 (JST-GH 6)", "Radar altimeter UART (JST-GH 6)", "Obstacle radar UART (JST-GH 6)",
       "RC receiver (JST-GH 6)"]
BOT = ["Motor outputs 1-8 + servo-rail sense (JST-GH 10)", "Payload driver module: 3.3 V logic (JST-GH 6)", "ESC telemetry + power enable (JST-GH 3)",
       "Flow, tank and interlock sensors (JST-GH 8)", "Telemetry radio (JST-GH 6)"]
LEFT = ["POWER_A (JST-GH 6)", "POWER_B (JST-GH 6)", "CAN1 (JST-GH 4)"]
def row(titles, edge, start, gap=2.0):
    c = start
    for t in titles:
        r = jst(t); i = info[r]; wlen = i["w"]
        edge_connector(r, edge, c + wlen / 2); c += wlen + gap
row(TOP, "top", 9.0)
row(BOT, "bottom", 9.0)
row(LEFT, "left", 9.0, 2.0)
edge_connector(jst("USB-C (device)"), "right", 13.5)
edge_connector(jst("CAN2 (JST-GH 4)"), "right", 25.5)
edge_connector(jst("microSD (Hirose DM3AT)"), "right", 40.0)


# MCU, crystal-side parts, big power parts
mcu = one("STM32H743ZIT6"); put(mcu, 48.0, 33.0, 0)
fixed = {
  one("TPS2121RUXR"): (20.0, 20.0, 0), one("TPS62130RGTR"): (20.0, 46.0, 0), one("2.2uH, Isat >= 4.5 A"): (28.0, 50.0, 0),
  one("PTC 4A hold", 0): (19.0, 11.5, 0), one("PTC 4A hold", 1): (19.0, 30.0, 0),
  one("TPS2561DRCR", 0): (30.0, 13.0, 0), one("TPS2561DRCR", 1): (30.0, 22.0, 0),
  one("ICM-42688-P"): (78.0, 14.0, 0), one("BMI088"): (70.0, 32.0, 0), one("ICM-45686"): (78.0, 50.0, 0),
  one("FM25V02A-G"): (62.0, 15.0, 0), one("IST8310"): (84.0, 24.0, 0),
  one("BMP581", 0): (56.0, 56.0, 0), one("BMP581", 1): (64.0, 56.0, 0),
  one("TCAN1044VDDFR", 0): (12.0, 52.0, 0), one("TCAN1044VDDFR", 1): (86.0, 14.0, 0),
  [r for r in comps if comps[r]["value"] == "RESET"][0]: (36.0, 57.0, 0),
  one("SWD"): (80.0, 57.0, 0),
}
for ref, (x, y, a) in fixed.items(): put_pref(ref, x, y, a)
for k, ref in enumerate(sorted(byval["TPS7A2033PDBVR"], key=lambda r: (len(r), r))):
    put_pref(ref, [72.0, 62.0, 84.0, 48.0][k], [22.0, 42.0, 38.0, 52.0][k], 0)
hdr = jst("Spare I/O header (1x6)"); put_pref(hdr, 66.0, 48.0, 90)

# ---------------------------------------------------------------- satellites (passives, ESD, buffers, LEDs, test points)
anchors = set(pos)
RAILS = {"GND", "+3V3", "5V_SYS", "5V_MOD", "3V3_IMU1", "3V3_IMU2", "3V3_IMU3", "3V3_SENS", "VBUS_RAW", "IN_A", "IN_B", "3V3_BUCK"}
sheet_c = {}
def near_points(ref):
    """pads (abs) of already placed parts that share a non-rail net with ref; falls back to rails of the same sheet"""
    pts = []
    for n in net_of_ref[ref]:
        if n in RAILS: continue
        for r2, p2 in nets[n]:
            if r2 != ref and r2 in pos: pts.append((pad_abs(r2, p2), r2))
    return pts

def place_near(ref, targets, side="F"):
    for sd in ((side, "B") if side == "F" else (side,)):
        if _place_near(ref, targets, sd): return
    for sd in ("F", "B"):                                  # nothing near: any free spot on the board
        for yy in range(3, int(H) - 2):
            for xx in range(3, int(W) - 2):
                for a in (0, 90):
                    if free(ref, xx, yy, a, sd): return put(ref, xx, yy, a, sd)
    raise RuntimeError("no space for " + ref)

def _place_near(ref, targets, side="F"):
    tx = sum(p[0] for p, _ in targets) / len(targets); ty = sum(p[1] for p, _ in targets) / len(targets)
    best = None
    i = info[ref]
    for ring in range(0, 30):
        r = 0.6 + ring * 0.7
        for k in range(0, 24 if ring else 1):
            ang = k * 15.0
            x = tx + r * math.cos(math.radians(ang)); y = ty + r * math.sin(math.radians(ang))
            for a in (0, 90):
                if free(ref, x, y, a, side):
                    put(ref, round(x, 2), round(y, 2), a, side); return True
    return False

pending = [r for r in comps if r not in pos]
# 1. parts tied to placed parts through signal nets, most-connected first (iterate until no progress)
progress = True
while progress:
    progress = False
    scored = []
    for ref in pending:
        pts = near_points(ref)
        if pts: scored.append((len(pts), ref, pts))
    scored.sort(key=lambda t: (-t[0], t[1]))
    for _, ref, pts in scored[:60]:
        if ref in pos: continue
        place_near(ref, pts); progress = True
    pending = [r for r in pending if r not in pos]
# 2. remaining parts only touch power rails: put them next to the closest placed part on one of their rails (decoupling)
def rail_anchor(ref):
    best = None
    for n in net_of_ref[ref] - {"GND"}:
        for r2, p2 in nets[n]:
            if r2 != ref and r2 in pos and kind(r2) in ("U", "J", "Q", "L", "D", "F", "Y"):
                d = abs(pos[r2][0] - 64) + abs(pos[r2][1] - 46)
                # prefer a part from the same sheet
                if comps[r2]["sheet"] == comps[ref]["sheet"]: d -= 1000
                if best is None or d < best[0]: best = (d, r2, p2)
    return best
used_pads = set()
for ref in sorted(pending, key=lambda r: (comps[r]["sheet"], len(r), r)):
    b = rail_anchor(ref)
    if b is None: place_near(ref, [((W / 2, H / 2), "")]); continue
    _, r2, p2 = b
    # spread decoupling caps over the anchor's distinct supply pads
    cands = [p for (rr, p) in [(rr, pp) for n in net_of_ref[ref] - {"GND"} for rr, pp in nets[n] if rr == r2] if (r2, p) not in used_pads]
    p2 = cands[0] if cands else p2
    used_pads.add((r2, p2))
    side = "B" if r2 == mcu else "F"
    pa = pad_abs(r2, p2)
    if side == "B":                       # under the MCU: move toward the package centre
        cxm, cym = pos[mcu][0], pos[mcu][1]
        pa = (pa[0] + (cxm - pa[0]) * 0.35, pa[1] + (cym - pa[1]) * 0.35)
    place_near(ref, [(pa, r2)], side)

# ---------------------------------------------------------------- write into the board
for ref, (x, y, a, side) in pos.items():
    fp = fps[ref]
    board.Add(fp)
    fp.SetPosition(V(x, y))
    if side == "B": fp.Flip(V(x, y), False)
    fp.SetOrientationDegrees(a if side == "F" else -a)
# mounting holes M3
for (hx, hy) in ((4.0, 4.0), (W - 4.0, 4.0), (4.0, H - 4.0), (W - 4.0, H - 4.0)):  # connectors keep clear of these
    h = pcbnew.FootprintLoad(lib_path("MountingHole"), "MountingHole_3.2mm_M3")
    h.SetReference("H%d" % (len([f for f in board.GetFootprints() if f.GetReference().startswith("H")]) + 1)); h.SetPosition(V(hx, hy)); board.Add(h)
# outline
def edge_line(x1, y1, x2, y2):
    s = pcbnew.PCB_SHAPE(board); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.1))
    s.SetStart(V(x1, y1)); s.SetEnd(V(x2, y2)); board.Add(s)
for a, b in (((0, 0), (W, 0)), ((W, 0), (W, H)), ((W, H), (0, H)), ((0, H), (0, 0))): edge_line(*a, *b)
# planes: L2 and L5 GND, L3 3V3
def plane(layer, net):
    z = pcbnew.ZONE(board); z.SetLayer(layer); z.SetNet(netinfo[net]); z.SetMinThickness(MM(0.15))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL); z.SetLocalClearance(MM(0.2))
    o = z.Outline(); o.NewOutline()
    for (x, y) in ((0.3, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (0.3, H - 0.3)): o.Append(MM(OX + x), MM(OY + y))
    board.Add(z)
plane(pcbnew.In1_Cu, "GND"); plane(pcbnew.In4_Cu, "GND"); plane(pcbnew.In2_Cu, "+3V3")
# zones are filled by KiCad on load (ZONE_FILLER segfaults without a GUI app)
out = os.path.join(HERE, "fc.kicad_pcb")
pcbnew.SaveBoard(out, board)
print("placed", len(pos), "of", len(comps), "| board %gx%g mm | saved %s" % (W, H, out))
