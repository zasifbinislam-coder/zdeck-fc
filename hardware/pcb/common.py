"""Shared helpers: KiCad python (pcbnew) must run this:  ext/kicad/.../Python.framework/Versions/3.9/bin/python3"""
import os, xml.etree.ElementTree as ET
import pcbnew
HERE = os.path.dirname(os.path.abspath(__file__))
SHARE = os.path.join(HERE, "..", "..", "ext", "kicad", "KiCad", "KiCad.app", "Contents", "SharedSupport", "footprints")
FC_LIB = os.path.join(HERE, "..", "footprints", "fc.pretty")
MM = pcbnew.FromMM

def lib_path(lib):
    return FC_LIB if lib == "fc" else os.path.join(SHARE, lib + ".pretty")

def load_netlist(path=os.path.join(HERE, "fc.xml")):
    r = ET.parse(path).getroot()
    comps = {}
    for c in r.find("components"):
        sp = c.find("sheetpath")
        comps[c.get("ref")] = {"value": c.find("value").text, "fp": c.find("footprint").text,
                               "sheet": (sp.get("names") if sp is not None else "/").strip("/").split("/")[0]}
    nets = {}
    for n in r.find("nets"):
        nets[n.get("name")] = [(x.get("ref"), x.get("pin")) for x in n]
    return comps, nets

def load_fp(fpid):
    lib, name = fpid.split(":")
    fp = pcbnew.FootprintLoad(lib_path(lib), name)
    if fp is None:
        raise RuntimeError("cannot load " + fpid)
    return fp
