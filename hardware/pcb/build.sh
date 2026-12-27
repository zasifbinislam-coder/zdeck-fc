#!/bin/sh
# Regenerate the netlist from the schematic and (re)build the placed board.  Usage: sh hardware/pcb/build.sh
D="$(cd "$(dirname "$0")" && pwd)"
KC="$D/../../ext/kicad/KiCad/KiCad.app/Contents"
(cd "$D/../schematic" && for g in mcu power sensors comms io; do python3 -I gen_$g.py >/dev/null; done && python3 -I gen_root.py >/dev/null)
"$KC/MacOS/kicad-cli" sch export netlist --format kicadxml -o "$D/fc.xml" "$D/../schematic/fc.kicad_sch" >/dev/null 2>&1
"$KC/Frameworks/Python.framework/Versions/3.9/bin/python3" "$D/gen_pcb.py" 2>&1 | grep -v -i -E "fontconfig|assert"
python3 "$D/pro_rules.py"
"$KC/Frameworks/Python.framework/Versions/3.9/bin/python3" - <<PY 2>&1 | grep -v -i -E "fontconfig|assert"
import pcbnew
b = pcbnew.LoadBoard("$D/fc.kicad_pcb")
print("DSN exported:", pcbnew.ExportSpecctraDSN(b, "$D/fc.dsn"))
PY
