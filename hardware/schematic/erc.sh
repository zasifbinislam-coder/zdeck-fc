#!/bin/sh
# ERC for the generated sheets. Usage: sh hardware/schematic/erc.sh [sheet.kicad_sch]
D="$(cd "$(dirname "$0")" && pwd)"
CLI="$D/../../ext/kicad/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
S="${1:-$D/fc.kicad_sch}"
"$CLI" sch erc --severity-all --format json -o "$D/erc_report.json" "$S"
python3 -I - "$D/erc_report.json" <<'P'
import json, sys, collections
r = json.load(open(sys.argv[1]))
c = collections.Counter()
for s in r["sheets"]:
    for v in s["violations"]:
        c[(v["severity"], v["type"])] += 1
        if "-v" in sys.argv or True:
            pass
for k, n in sorted(c.items()):
    print("%-8s %-28s %d" % (k[0], k[1], n))
print("total", sum(c.values()))
P
