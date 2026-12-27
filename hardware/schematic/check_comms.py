#!/usr/bin/env python3
"""Independent check of sheet 4: SD, USB-C, CAN x2 against datasheet pin tables and the MCU sheet's pinmap-driven nets."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from netlist import load
nets, parts, p2n = load("comms")
mnets, _, _ = load("mcu")
errs = []
def net(r, p): return (p2n.get((r, str(p))) or "").lstrip("/")
def ref(v): return [r for r, x in parts.items() if x == v]
def need(c, m):
    if not c: errs.append(m)
def val(v):
    return float(v[:-1]) * {"k": 1e3, "R": 1}[v[-1]]
def rbetween(a, b):
    return [parts[r] for r in parts if r.startswith("R") and {net(r, 1), net(r, 2)} == {a, b}]
sd = ref("microSD (Hirose DM3AT)")[0]
for pin, n in {1: "SD_D2", 2: "SD_D3", 3: "SD_CMD", 4: "+3V3", 5: "SD_CK", 6: "GND", 7: "SD_D0", 8: "SD_D1", 10: "SD_DETECT", 9: "GND"}.items():
    need(net(sd, pin) == n, "SD pin %s on %s, want %s" % (pin, net(sd, pin), n))
for n in ("SD_CMD", "SD_D0", "SD_D1", "SD_D2", "SD_D3"):
    need(rbetween("+3V3", n) == ["47k"], "pull-up on " + n)
need(rbetween("+3V3", "SD_DETECT") == ["10k"], "card-detect pull-up")
usb = ref("USB-C (device)")[0]
for pin in ("A4", "A9", "B4", "B9"): need(net(usb, pin) == "VBUS_RAW", "VBUS pin " + pin)
for pin in ("A1", "A12", "B1", "B12", "S1"): need(net(usb, pin) == "GND", "GND pin " + pin)
for pin in ("A6", "B6"): need(net(usb, pin) == "USB_DP", "D+ " + pin)
for pin in ("A7", "B7"): need(net(usb, pin) == "USB_DM", "D- " + pin)
need(rbetween("CC1_N", "GND") == ["5.1k"] and rbetween("CC2_N", "GND") == ["5.1k"], "CC pull-downs 5.1k (device)")
need(net(usb, "A5") == "CC1_N" and net(usb, "B5") == "CC2_N", "CC pins")
esd = ref("TPD2EUSB30A")[0]
need(net(esd, 1) == "USB_DP" and net(esd, 2) == "USB_DM" and net(esd, 3) == "GND", "ESD diode pins (TI SLVSAC2G table 5-1: D1+ 1, D1- 2, GND 3)")
hi, lo = val(rbetween("VBUS_RAW", "USB_VBUS")[0]), val(rbetween("USB_VBUS", "GND")[0])
vmax, vmin = 5.25 * lo / (hi + lo), 4.4 * lo / (hi + lo)
need(vmax < 3.3 and vmin > 2.31, "VBUS divider %.2f..%.2f V" % (vmin, vmax))
for k in (1, 2):
    t = [r for r in ref("TCAN1044VDDFR") if net(r, 1) == "CAN%d_TX" % k]
    need(len(t) == 1, "no transceiver for CAN%d" % k)
    if not t: continue
    t = t[0]
    # TI SLLSFG2: 1 TXD, 2 GND, 3 VCC, 4 RXD, 5 VIO, 6 CANL, 7 CANH, 8 STB
    for pin, n in {4: "CAN%d_RX" % k, 2: "GND", 3: "5V_SYS", 5: "+3V3", 7: "CAN%d_H" % k, 6: "CAN%d_L" % k, 8: "GND"}.items():
        need(net(t, pin) == n, "CAN%d TCAN1044V pin %s on %s, want %s" % (k, pin, net(t, pin), n))
    need(rbetween("CAN%d_H" % k, "TERM%d" % k) == ["120R"], "CAN%d termination resistor" % k)
    j = [r for r in ref("CAN%d (JST-GH 4)" % k)][0]
    need([net(j, p) for p in (1, 2, 3, 4)] == ["5V_CAN", "CAN%d_H" % k, "CAN%d_L" % k, "GND"], "CAN%d connector pinout (Pixhawk: 5V, H, L, GND)" % k)
mn = {x.lstrip("/") for x in mnets}
for n in nets:
    n = n.lstrip("/")
    if n.startswith(("SD_", "CAN1_T", "CAN1_R", "CAN2_T", "CAN2_R", "USB_")) and n not in mn:
        errs.append("net %s is not on any MCU pin" % n)
print("nets:", len(nets), "| VBUS sense %.2f-%.2f V | problems: %d" % (vmin, vmax, len(errs)))
for e in errs: print(" -", e)
sys.exit(1 if errs else 0)
