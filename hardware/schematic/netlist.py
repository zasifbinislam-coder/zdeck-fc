"""Export a sheet's netlist with kicad-cli and return helpers."""
import os, subprocess
from kicad_lib import parse
HERE = os.path.dirname(os.path.abspath(__file__))
CLI = os.path.join(HERE, "..", "..", "ext", "kicad", "KiCad", "KiCad.app", "Contents", "MacOS", "kicad-cli")

def load(sheet):
    import shutil, tempfile
    tmp = tempfile.mkdtemp()                      # a lone copy: inside the project KiCad drops unnamed nets from the export
    shutil.copy(os.path.join(HERE, sheet + ".kicad_sch"), tmp)
    net_file = os.path.join(tmp, sheet + ".net")
    subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadsexpr", "-o", net_file,
                    os.path.join(tmp, sheet + ".kicad_sch")], check=True, capture_output=True)
    tree = parse(open(net_file).read())
    shutil.rmtree(tmp)
    nets, parts = {}, {}
    for sec in tree:
        if isinstance(sec, list) and sec and sec[0] == "nets":
            for n in sec[1:]:
                d = {k[0]: k for k in n[1:] if isinstance(k, list)}
                nets[d["name"][1].lstrip("/")] = [(dict((k[0], k[1]) for k in x[1:])["ref"], dict((k[0], k[1]) for k in x[1:])["pin"]) for x in n[1:] if x[0] == "node"]
        if isinstance(sec, list) and sec and sec[0] == "components":
            for c in sec[1:]:
                d = {k[0]: k[1] for k in c[1:] if isinstance(k, list) and len(k) > 1}
                parts[d["ref"]] = d.get("value")
    pin2net = {(r, p): n for n, nodes in nets.items() for r, p in nodes}
    return nets, parts, pin2net
