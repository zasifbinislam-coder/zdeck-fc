#!/usr/bin/env python3
"""Footprints KiCad does not ship. Every dimension is read off the manufacturer's land-pattern drawing (page noted).
Run:  python3 hardware/footprints/gen_fc_footprints.py   -> fc.pretty/*.kicad_mod
Check by eye against the drawing:  kicad-cli fp export svg --output out fc.pretty   (the file's header says which page)."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fc.pretty")

def fmt(v): return ("%.4f" % v).rstrip("0").rstrip(".")

def footprint(name, descr, pads, body, court, pin1, mask_margin):
    """pads: [(num, x, y, w, h)] in mm, KiCad coordinates (y down), seen from the top of the board."""
    L = ['(footprint "%s"' % name, '\t(version 20240108)', '\t(generator "gen_fc_footprints")', '\t(layer "F.Cu")',
         '\t(descr "%s")' % descr, '\t(tags "fc")', '\t(attr smd)']
    cy = court[1] + 1.0
    L.append('\t(property "Reference" "REF**" (at 0 %s 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))' % fmt(-cy))
    L.append('\t(property "Value" "%s" (at 0 %s 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))' % (name, fmt(cy)))
    L.append('\t(property "Footprint" "" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1.27 1.27))))')
    L.append('\t(property "Datasheet" "" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1.27 1.27))))')
    L.append('\t(property "Description" "" (at 0 0 0) (layer "F.Fab") (hide yes) (effects (font (size 1.27 1.27))))')
    bw, bh = body
    L.append('\t(fp_rect (start %s %s) (end %s %s) (stroke (width 0.1) (type default)) (fill no) (layer "F.Fab"))' % (fmt(-bw / 2), fmt(-bh / 2), fmt(bw / 2), fmt(bh / 2)))
    cw, ch = court
    L.append('\t(fp_rect (start %s %s) (end %s %s) (stroke (width 0.05) (type default)) (fill no) (layer "F.CrtYd"))' % (fmt(-cw / 2), fmt(-ch / 2), fmt(cw / 2), fmt(ch / 2)))
    px, py = pin1
    L.append('\t(fp_circle (center %s %s) (end %s %s) (stroke (width 0.15) (type default)) (fill solid) (layer "F.SilkS"))' % (fmt(px), fmt(py), fmt(px + 0.12), fmt(py)))
    for num, x, y, w, h in pads:
        L.append('\t(pad "%s" smd roundrect (at %s %s) (size %s %s) (layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.2) (solder_mask_margin %s))'
                 % (num, fmt(x), fmt(y), fmt(w), fmt(h), fmt(mask_margin)))
    L.append(')')
    return "\n".join(L) + "\n"

# ---- TPS2121 RUX0012A (VQFN-HR 12, 2.0 x 2.5 mm body) -- TI SLVSEA3F page 39 "EXAMPLE BOARD LAYOUT", land pattern example.
# pins 1,2 left big pads, 3-6 bottom row left->right, 7,8 right big pads (7 lower), 9-12 top row right->left.
tps = []
tps.append((1, -0.675, -0.35, 1.05, 0.4)); tps.append((2, -0.675, 0.35, 1.05, 0.4))
for i, x in enumerate((-0.75, -0.25, 0.25, 0.75)):
    tps.append((3 + i, x, 1.15, 0.2, 0.6))
tps.append((7, 0.675, 0.35, 1.05, 0.4)); tps.append((8, 0.675, -0.35, 1.05, 0.4))
for i, x in enumerate((0.75, 0.25, -0.25, -0.75)):
    tps.append((9 + i, x, -1.15, 0.2, 0.6))
open(os.path.join(OUT, "TPS2121_VQFN-HR-12_RUX0012A.kicad_mod"), "w").write(
    footprint("TPS2121_VQFN-HR-12_RUX0012A", "TI RUX0012A VQFN-HR 12, land pattern from SLVSEA3F p.39 (NSMD, 0.05 mask)",
              tps, (2.0, 2.5), (3.0, 3.6), (-1.35, -1.45), 0.05))

# ---- BMP581 LGA-10 2.0 x 2.0 mm -- Bosch BST-BMP581-DS004-13: pad positions p.68 fig.30 (bottom view), land pattern p.69 fig.32
# (package pad + 25 um per side: row pads 0.30 x 0.325, side pads 0.325 x 0.30).  The drawings are BOTTOM views: seen from the
# board top the numbering is mirrored left/right, giving counter-clockwise numbering from the top-left side pad.
R, S = 0.7625, 0.25
bmp = [(1, -R, -S, 0.325, 0.30), (2, -R, S, 0.325, 0.30),
       (3, -0.5, R, 0.30, 0.325), (4, 0.0, R, 0.30, 0.325), (5, 0.5, R, 0.30, 0.325),
       (6, R, S, 0.325, 0.30), (7, R, -S, 0.325, 0.30),
       (8, 0.5, -R, 0.30, 0.325), (9, 0.0, -R, 0.30, 0.325), (10, -0.5, -R, 0.30, 0.325)]
open(os.path.join(OUT, "Bosch_LGA-10_2x2mm_BMP581.kicad_mod"), "w").write(
    footprint("Bosch_LGA-10_2x2mm_BMP581", "Bosch BMP581 LGA-10, 2.0 x 2.0; pads per DS004-13 p.68-69, no mask under the sensor",
              bmp, (2.0, 2.0), (2.8, 2.8), (-1.2, -1.2), 0.02))
print("wrote", os.listdir(OUT))
