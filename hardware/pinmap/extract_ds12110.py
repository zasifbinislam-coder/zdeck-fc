#!/usr/bin/env python3
"""Extract the LQFP144 column of the STM32H742/743 pin-definition table (DS12110 rev 7, table 9) from the datasheet text.
    swift pdf2txt (PDFKit)  ->  text;   python3 extract_ds12110.py DS12110.txt  ->  ds12110_lqfp144.json
Row layout in the text: LQFP100 TFBGA100 LQFP144 UFBGA169 UFBGA176 LQFP176 LQFP208 TFBGA240 <name> <type> <I/O structure> ..."""
import json, re, sys
rows = {}
lines = open(sys.argv[1], encoding="utf-8", errors="ignore").read().split("\n")
TYPES = ("I/O", "S", "I", "O")
for n, line in enumerate(lines):
    t = line.split()
    if len(t) in (8, 9) and t[2].isdigit() and re.fullmatch(r"[\d-]+|[A-Z]+\d+|-", t[0]):
        # long name wrapped onto the next lines: take the first piece as the name, the type + I/O structure further down
        nxt = [l.split() for l in lines[n + 1:n + 7]]
        name = t[8] if len(t) == 9 else nxt[0][0]
        if name == "VDD33": name = "VDD33USB"
        typ = next((x for l in nxt for x in l if x in TYPES), None)
        st = "-"
        for l in nxt:
            if typ in l and l.index(typ) + 1 < len(l):
                st = l[l.index(typ) + 1]; break
        if typ:
            rows.setdefault(int(t[2]), {"name": re.split(r"[-(]", name)[0], "type": typ, "struct": st})
        continue
    if len(t) >= 11 and t[9] in ("I/O", "S", "I", "O") and t[2].isdigit() and re.match(r"[A-Z]", t[8]):
        name = re.split(r"[-(]", t[8])[0]
        rows.setdefault(int(t[2]), {"name": name, "type": t[9], "struct": t[10]})
for v in rows.values():
    if v["name"] == "VD": v["name"] = "VDD"      # "VDD" wraps over two lines in the PDF text
json.dump({str(k): v for k, v in sorted(rows.items())}, open(sys.argv[2] if len(sys.argv) > 2 else "ds12110_lqfp144.json", "w"), indent=1)
print(len(rows), "LQFP144 pins")
