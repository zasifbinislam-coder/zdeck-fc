#!/usr/bin/env python3
"""Pin-map solver for the flight controller MCU (STM32H743ZIT6, LQFP144).

Reads ST's official pin data (ext/pindata, STM32_open_pin_data) and assigns every function in
REQUIREMENTS.py to a real pin: each signal must exist on that pin, no pin is used twice, no
peripheral instance is used twice. Output: hardware/pinmap/pinmap.json and pinmap.md.

    python3 hardware/pinmap/solve.py

The result is only as right as the requirements; `check.py` re-verifies the written pin map
independently of this search. AF numbers are NOT in this data: they are checked in check.py
against ChibiOS's STM32H7 headers when the board file is generated.
"""
import itertools
import json
import os
import re
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from requirements import MCU_XML, FIXED, FUNCTIONS, AVOID, DMA_SPI  # noqa: E402

XML = os.path.join(HERE, "..", "..", "ext", "pindata", "mcu", MCU_XML)


def load():
    r = ET.parse(XML).getroot()
    ns = {"n": r.tag.split("}")[0].strip("{")}
    pin_signals, signal_pins, position = {}, {}, {}
    for p in r.findall("n:Pin", ns):
        if p.get("Type") != "I/O":
            continue
        name = p.get("Name").split("-")[0].split(" ")[0]
        position[name] = p.get("Position")
        sigs = [s.get("Name") for s in p.findall("n:Signal", ns)]
        pin_signals[name] = sigs
        for s in sigs:
            signal_pins.setdefault(s, []).append(name)
    return pin_signals, signal_pins, position


def instances(spec, signal_pins):
    """every way to realise one function: list of (instance_id, {role: [candidate pins]})"""
    out = []
    kind = spec["kind"]
    if kind == "periph":                       # SPI / UART / I2C / FDCAN: choose an instance number
        for n in spec["from"]:
            roles = {}
            ok = True
            for role, tmpl in spec["roles"].items():
                sig = tmpl.format(n=n)
                cands = signal_pins.get(sig, [])
                if not cands:
                    ok = False
                    break
                roles[role] = (sig, cands)
            if ok:
                out.append((n if isinstance(n, str) else spec["family"] + str(n), roles))
    elif kind == "fixed_periph":               # one named instance with all signals
        roles = {}
        for role, sig in spec["roles"].items():
            if sig not in signal_pins:
                raise SystemExit("signal %s not in MCU data" % sig)
            roles[role] = (sig, signal_pins[sig])
        out.append((spec["family"], roles))
    elif kind == "timer4":                     # a timer with four output channels (DShot group)
        for n in spec["from"]:
            roles = {}
            ok = True
            for ch in range(1, 5):
                sig = "TIM%d_CH%d" % (n, ch)
                if sig not in signal_pins:
                    ok = False
                    break
                roles["ch%d" % ch] = (sig, signal_pins[sig])
            if ok:
                out.append(("TIM%d" % n, roles))
    elif kind == "timer_ch":                   # one timer channel (PWM output / capture)
        for n in spec["from"]:
            for ch in spec.get("channels", [1, 2, 3, 4]):
                sig = "TIM%d_CH%d" % (n, ch)
                if sig in signal_pins:
                    out.append(("TIM%d" % n, {"pin": (sig, signal_pins[sig])}))
    elif kind == "adc":                        # analog input on any ADC1/2/3 channel
        roles = {"pin": ("ADC", [p for s, ps in signal_pins.items()
                                  if re.match(r"ADC[123]_INP\d+$", s) for p in ps])}
        out.append(("ADC", roles))
    elif kind == "gpio":
        roles = {"pin": ("GPIO", None)}
        out.append(("GPIO", roles))
    return out


def inst_id(spec, n):
    return n if isinstance(n, str) else spec["family"] + str(n)


def solve(seed=0, budget=4000, restarts=400):
    import random
    pin_signals, signal_pins, position = load()
    gpio_pool = [p for p, sg in pin_signals.items() if "GPIO" in sg and p not in AVOID]

    # expand repeated functions
    funcs = []
    for f in FUNCTIONS:
        for k in range(f.get("count", 1)):
            g = dict(f)
            g["name"] = f["name"] if f.get("count", 1) == 1 else "%s%d" % (f["name"], k + 1)
            funcs.append(g)
    tier = {"periph": 0, "timer4": 0, "timer_ch": 1, "adc": 2, "gpio": 3}
    funcs.sort(key=lambda f: tier[f["kind"]])

    fixed_used = {}
    fixed_assign = {}
    for pin, (function, signal) in FIXED.items():
        if signal not in pin_signals.get(pin, []):
            raise SystemExit("fixed %s: %s is not available on %s" % (function, signal, pin))
        fixed_used[pin] = function
        fixed_assign["fixed_" + pin] = {"function": function, "pin": pin, "signal": signal}

    rng = random.Random(seed)
    for attempt in range(restarts):
        used = dict(fixed_used)
        inst_used = set()
        assign = {}
        nodes = [0]

        def place(i):
            if i == len(funcs):
                return True
            nodes[0] += 1
            if nodes[0] > budget:
                return False
            f = funcs[i]
            options = instances(f, signal_pins)
            if f["kind"] == "gpio":
                options = [("GPIO", {"pin": ("GPIO", gpio_pool)})]
            rng.shuffle(options)
            for inst, roles in options:
                if f["kind"] in ("periph", "timer4") and inst in inst_used:
                    continue
                if inst.startswith("SPI") and inst[3:].isdigit() and int(inst[3:]) in DMA_SPI:
                    continue
                names = list(roles)
                lists = []
                for r in names:
                    c = [p for p in roles[r][1] if p not in used and p not in AVOID]
                    rng.shuffle(c)
                    lists.append(c[:6])             # a few candidates per signal is plenty
                for combo in itertools.islice(itertools.product(*lists), 12):
                    if len(set(combo)) != len(combo):
                        continue
                    for c, r in zip(combo, names):
                        used[c] = f["name"] + "." + r
                    if f["kind"] in ("periph", "timer4"):
                        inst_used.add(inst)
                    assign[f["name"]] = {"instance": inst, **{r: {"pin": c, "signal": roles[r][0]}
                                                               for c, r in zip(combo, names)}}
                    if place(i + 1):
                        return True
                    for c in combo:
                        del used[c]
                    inst_used.discard(inst)
                    del assign[f["name"]]
                    if nodes[0] > budget:
                        return False
            return False

        if place(0):
            assign.update({k: {"instance": v["function"], "pin": {"pin": v["pin"], "signal": v["signal"]}} for k, v in fixed_assign.items()})
            return assign, used, position, pin_signals, attempt + 1
    raise SystemExit("no conflict-free pin assignment found in %d restarts: the requirements do not fit" % restarts)


def main():
    assignment, used, position, pin_signals, tries = solve()
    print("solved after %d attempt(s)" % tries)
    out = {"mcu": MCU_XML.replace(".xml", ""), "package": "LQFP144", "functions": {}, "pins": {}}
    for name, a in sorted(assignment.items()):
        out["functions"][name] = a
    for pin, who in sorted(used.items(), key=lambda kv: int(position[kv[0]])):
        out["pins"][pin] = {"package_pin": int(position[pin]), "function": who}
    with open(os.path.join(HERE, "pinmap.json"), "w") as f:
        json.dump(out, f, indent=1)

    lines = ["# Pin map: %s %s\n" % (out["mcu"], out["package"]),
             "Generated by `solve.py` from ST's pin data. Do not edit by hand.\n",
             "| Pkg pin | MCU pin | Function |", "|---|---|---|"]
    for pin, d in out["pins"].items():
        lines.append("| %d | %s | %s |" % (d["package_pin"], pin, d["function"]))
    free = [p for p in pin_signals if p not in used]
    lines.append("\n%d of %d I/O pins used, %d free.\n" % (len(used), len(pin_signals), len(free)))
    with open(os.path.join(HERE, "pinmap.md"), "w") as f:
        f.write("\n".join(lines))
    print("assigned %d pins (%d functions); %d I/O pins free" % (len(used), len(out["functions"]), len(free)))


if __name__ == "__main__":
    main()
