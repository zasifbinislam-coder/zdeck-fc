#!/usr/bin/env python3
"""Sheet 4 generator: microSD (SDMMC1 4-bit), USB-C device port, CAN x2  ->  comms.kicad_sch
Signal names come from pinmap.json via sheet 1 (asserted). USB VBUS reaches the MCU through a divider; the full VBUS net
(VBUS_RAW) is what the power sheet ORs into 5V_SYS."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sch
from sch import *
sch.begin("comms")

FIXED = {"PA9": "USB_VBUS", "PA11": "USB_DM", "PA12": "USB_DP"}
MCU_NETS = set(FIXED.values())
for fn, v in PINMAP["functions"].items():
    for role, p in v.items():
        if role != "instance" and p["pin"] not in ("PA9", "PA11", "PA12", "PA13", "PA14", "PH0", "PH1"):
            MCU_NETS.add(fn.upper() if role == "pin" else ("%s_%s" % (fn, role)).upper())
RAILS = {"5V_SYS", "5V_CAN", "VBUS_RAW"}
GLOBALS = MCU_NETS | RAILS
CF6 = "Capacitor_SMD:C_0603_1608Metric"
CF0805 = "Capacitor_SMD:C_0805_2012Metric"

def tie(s, nums, net):
    for num in (nums if isinstance(nums, (list, tuple)) else [nums]):
        p = s.at(num)
        if net == "GND": gnd(p)
        elif net == "+3V3": v33(p)
        else: label(p, net, s.out_angle(num), glob=net in GLOBALS)
def C(x, y, val, top, bot="GND", fp=CF):
    c = Sym("Device", "C", x, y, ref="C", value=val, fp=fp); tie(c, 1, top); tie(c, 2, bot); return c
def R(x, y, val, top, bot, fp=RF):
    r = Sym("Device", "R", x, y, ref="R", value=val, fp=fp); tie(r, 1, top); tie(r, 2, bot); return r

# ================================================================ microSD, SDMMC1 4-bit
x, y = 63.5, 101.6
sd = Sym("Connector", "Micro_SD_Card_Det_Hirose_DM3AT", x, y, ref="J", value="microSD (Hirose DM3AT)",
         fp="Connector_Card:microSD_HC_Hirose_DM3AT-SF-PEJM5")
for pin, net in ((1, "SD_D2"), (2, "SD_D3"), (3, "SD_CMD"), (5, "SD_CK"), (7, "SD_D0"), (8, "SD_D1")):
    tie(sd, pin, net)
tie(sd, 4, "+3V3"); tie(sd, 6, "GND"); tie(sd, 11, "GND")
tie(sd, 9, "GND"); tie(sd, 10, "SD_DETECT")          # card-detect switch closes to GND when a card is inserted
R(x + 40.64, y - 20.32, "10k", "+3V3", "SD_DETECT")
for k, net in enumerate(("SD_CMD", "SD_D0", "SD_D1", "SD_D2", "SD_D3")):   # SD spec: pull-ups on CMD and all data lines
    R(x + 40.64 + 12.7 * k, y + 7.62, "47k", "+3V3", net)
C(x + 40.64, y + 30.48, "10u", "+3V3", fp=CF0805); C(x + 53.34, y + 30.48, "100n", "+3V3")

# ================================================================ USB-C, device only, full speed through the MCU's internal PHY
x, y = 63.5, 218.44
usb = Sym("Connector", "USB_C_Receptacle_USB2.0_16P", x, y, ref="J", value="USB-C (device)",
          fp="Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal")
tie(usb, ["A4", "A9", "B4", "B9"], "VBUS_RAW")
tie(usb, ["A1", "A12", "B1", "B12", "S1"], "GND")
tie(usb, ["A6", "B6"], "USB_DP"); tie(usb, ["A7", "B7"], "USB_DM")
for pin in ("A8", "B8"): nc(usb.at(pin))
R(x + 40.64, y - 12.7, "5.1k", "CC1_N", "GND"); R(x + 53.34, y - 12.7, "5.1k", "CC2_N", "GND")   # device (sink) Rd on each CC
tie(usb, "A5", "CC1_N"); tie(usb, "B5", "CC2_N")
esd = Sym("Power_Protection", "TPD2EUSB30A", x + 76.2, y, ref="U", value="TPD2EUSB30A", fp="Package_TO_SOT_SMD:Texas_DRT-3")
tie(esd, 1, "USB_DP"); tie(esd, 2, "USB_DM"); tie(esd, 3, "GND")
# VBUS sense for the MCU: 15k / 22k -> 3.1 V at 5.25 V, 2.6 V at 4.4 V
R(x + 40.64, y + 17.78, "15k", "VBUS_RAW", "USB_VBUS"); R(x + 40.64, y + 30.48, "22k", "USB_VBUS", "GND")
C(x + 53.34, y + 30.48, "100n", "USB_VBUS"); C(x + 66.04, y + 17.78, "4.7u", "VBUS_RAW", fp=CF6)

# ================================================================ CAN x2 (TCAN1044V: VCC 5 V from 5V_SYS, VIO 3.3 V, STB low = normal)
for k in (1, 2):
    x, y = 190.5, 101.6 + 101.6 * (k - 1)
    u = Sym("fc_parts", "TCAN1044V", x, y, ref="U", value="TCAN1044VDDFR")
    tie(u, 1, "CAN%d_TX" % k); tie(u, 4, "CAN%d_RX" % k); tie(u, 8, "GND")
    tie(u, 3, "5V_SYS"); tie(u, 5, "+3V3"); tie(u, 2, "GND")
    tie(u, 7, "CAN%d_H" % k); tie(u, 6, "CAN%d_L" % k)
    C(x + 40.64, y - 10.16, "100n", "5V_SYS"); C(x + 53.34, y - 10.16, "100n", "+3V3")
    # 120 ohm termination behind a solder jumper (open = unterminated; close it on the end-of-bus unit)
    R(x + 66.04, y + 7.62, "120R", "CAN%d_H" % k, "TERM%d" % k)
    jp = Sym("Jumper", "SolderJumper_2_Open", x + 66.04, y + 22.86, rot=90, ref="JP", value="CAN%d TERM" % k,
             fp="Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm")
    tie(jp, 1, "TERM%d" % k); tie(jp, 2, "CAN%d_L" % k)
    # DroneCAN / Pixhawk CAN connector, JST-GH 4: 1 = 5 V, 2 = CAN_H, 3 = CAN_L, 4 = GND
    j = Sym("Connector_Generic", "Conn_01x04", x + 101.6, y, ref="J", value="CAN%d (JST-GH 4)" % k,
            fp="Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal")
    tie(j, 1, "5V_CAN"); tie(j, 2, "CAN%d_H" % k); tie(j, 3, "CAN%d_L" % k); tie(j, 4, "GND")
    C(x + 101.6, y + 20.32, "10u", "5V_CAN", fp=CF0805)

need = {"SD_CK", "SD_CMD", "SD_D0", "SD_D1", "SD_D2", "SD_D3", "SD_DETECT", "USB_DM", "USB_DP", "USB_VBUS",
        "CAN1_TX", "CAN1_RX", "CAN2_TX", "CAN2_RX"}
assert need <= MCU_NETS, need - MCU_NETS
sch.write("comms", "Flight controller v1 - sheet 4: SD, USB, CAN")
