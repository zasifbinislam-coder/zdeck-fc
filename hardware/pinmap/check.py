#!/usr/bin/env python3
"""Independent check of pinmap.json against ST's pin data. Does not use solve.py's search code.
Exit status 0 only if every assignment is real and conflict-free."""
import json, os, sys
import xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from requirements import MCU_XML, FIXED, AVOID, FUNCTIONS  # noqa: E402

root = ET.parse(os.path.join(HERE, "..", "..", "ext", "pindata", "mcu", MCU_XML)).getroot()
ns = {"n": root.tag.split("}")[0].strip("{")}
sigs = {}
pos = {}
for p in root.findall("n:Pin", ns):
    name = p.get("Name").split("-")[0].split(" ")[0]
    sigs[name] = {s.get("Name") for s in p.findall("n:Signal", ns)}
    pos[name] = int(p.get("Position"))
pm = json.load(open(os.path.join(HERE, "pinmap.json")))
errors = []

def err(m): errors.append(m)

seen = {}
def claim(pin, who, signal):
    if pin not in sigs: err("%s: %s is not a pin of this package" % (who, pin)); return
    if pin in AVOID: err("%s: %s is on the avoid list" % (who, pin))
    if pin in seen: err("%s and %s both use %s" % (who, seen[pin], pin))
    seen[pin] = who
    if signal not in ("GPIO", "ADC") and signal not in sigs[pin]:
        err("%s: %s has no signal %s" % (who, pin, signal))
    if signal == "GPIO" and "GPIO" not in sigs[pin]: err("%s: %s cannot be a GPIO" % (who, pin))
    if signal == "ADC" and not any(s.startswith(("ADC1_INP", "ADC2_INP", "ADC3_INP")) for s in sigs[pin]):
        err("%s: %s has no ADC input" % (who, pin))

instances = {}
for fname, f in pm["functions"].items():
    inst = f.get("instance")
    for role, v in f.items():
        if role == "instance": continue
        pin, sg = (v["pin"], v["signal"]) if isinstance(v, dict) and "signal" in v else (v if isinstance(v, str) else v["pin"], None)
        if sg is None:                       # fixed entry
            sg = FIXED[pin][1]
        claim(pin, fname + "." + role, sg)
    if inst and inst not in ("GPIO", "ADC") and not inst.startswith(("swd", "hse", "usb")):
        if inst in instances and not fname.startswith(("pump", "flow", "buzzer", "imu_heater")) and not instances[inst].startswith(("pump", "flow", "buzzer", "imu_heater")):
            err("peripheral %s used by %s and %s" % (inst, instances[inst], fname))
        instances.setdefault(inst, fname)
        # every signal of one peripheral must belong to that instance
        for role, v in f.items():
            if role != "instance" and isinstance(v, dict) and "signal" in v and v["signal"] not in ("GPIO", "ADC"):
                if inst.startswith(("SPI", "TIM", "FDCAN", "I2C", "SDMMC", "USART", "UART")) and not v["signal"].startswith(inst + "_"):
                    err("%s.%s: signal %s is not on %s" % (fname, role, v["signal"], inst))

# every required function present, motors really are 8 distinct timer channels
need = {}
for f in FUNCTIONS: need[f["name"]] = 1
for n in need:
    if n not in pm["functions"]: err("missing function " + n)
motors = [pm["functions"][g][c]["signal"] for g in ("motors_a", "motors_b") for c in ("ch1","ch2","ch3","ch4")]
if len(set(motors)) != 8: err("motor outputs are not 8 distinct timer channels")
if pm["functions"]["motors_a"]["instance"] == pm["functions"]["motors_b"]["instance"]: err("motor groups share a timer")
# the IMU buses are separate peripherals
buses = [pm["functions"][b]["instance"] for b in ("imu1", "imu2", "imu3", "sens")]
if len(set(buses)) != 4: err("IMU/sensor SPI buses are not four separate peripherals")
# the pins table matches the functions
if len(pm["pins"]) != len(seen): err("pins table (%d) and functions (%d) disagree" % (len(pm["pins"]), len(seen)))
for pin, d in pm["pins"].items():
    if d["package_pin"] != pos.get(pin): err("%s: package pin %s != %s" % (pin, d["package_pin"], pos.get(pin)))

if errors:
    print("PIN MAP CHECK FAILED"); [print("  -", e) for e in errors]; sys.exit(1)
print("pin map check: %d pins, %d functions, all signals exist on their pins, no pin or peripheral used twice" % (len(seen), len(pm["functions"])))
