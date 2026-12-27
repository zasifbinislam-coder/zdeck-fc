#!/usr/bin/env python3
"""Sheet 2 generator: power (docs/POWER.md)  ->  power.kicad_sch

Two Pixhawk power modules -> fuse + TVS -> TPS2121 highest-voltage mux -> 5V_MOD; USB VBUS joins through a diode
as 5V_SYS (logic only). 5V_SYS -> TPS62130 buck (3V3) and four TPS7A20 LDOs (IMU1-3, SENS). 5V_MOD -> two TPS2561
dual switches (GNSS, radar, radio, CAN 5 V). TPS3839 supervisor on NRST. Monitors for the ADC.
Net names that other sheets use are GLOBAL labels. Every value below is traced to the datasheet named in the comment.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sch
from sch import *
sch.begin("power")

GLOBALS = {"5V_SYS", "3V3_IMU1", "3V3_IMU2", "3V3_IMU3", "3V3_SENS", "5V_GNSS", "5V_RADAR", "5V_RADIO", "5V_CAN",
           "VBUS_RAW", "BATTA_V", "BATTA_I", "BATTB_V", "BATTB_I", "PWR_GOOD_A", "PWR_GOOD_B", "RAIL_5V", "NRST"}
CF0805 = "Capacitor_SMD:C_0805_2012Metric"
_done = set()

def tie(s, nums, net):
    """connect pin(s) of symbol s to a net: GND / +3V3 get power symbols, others a label"""
    for num in (nums if isinstance(nums, (list, tuple)) else [nums]):
        p = s.at(num)
        if (p, net) in _done:
            continue
        _done.add((p, net))
        if net == "GND":
            gnd(p)
        elif net == "+3V3":
            v33(p)
        else:
            label(p, net, s.out_angle(num), glob=net in GLOBALS)

def C(x, y, val, top, bot="GND", fp=CF):
    c = Sym("Device", "C", x, y, ref="C", value=val, fp=fp)
    tie(c, 1, top); tie(c, 2, bot)
    return c

def R(x, y, val, top, bot, fp=RF):
    r = Sym("Device", "R", x, y, ref="R", value=val, fp=fp)
    tie(r, 1, top); tie(r, 2, bot)
    return r

def TP(x, y, net, name=None):
    t = Sym("Connector", "TestPoint", x, y, ref="TP", value="TP_" + (name or net), fp="TestPoint:TestPoint_Pad_D1.5mm")
    tie(t, 1, net)
    return t

def pwrflag(net, x, y):
    """PWR_FLAG on a net (diode-OR, filtered or inductor-fed rails have no power-output pin)."""
    f_ = Sym("power", "PWR_FLAG", x, y, power=True, value="PWR_FLAG")
    if net == "GND":
        gnd((x, y))
    elif net == "+3V3":
        v33((x, y))
    else:
        label((x, y), net, 90, glob=net in GLOBALS)

# ================================================================ inputs A and B
def power_input(tag, ox, oy):
    """Pixhawk power-module connector (JST-GH 6): 1,2 = 5V, 3 = CURRENT, 4 = VOLTAGE, 5,6 = GND."""
    raw, vin = "V%s_RAW" % tag, "IN_%s" % tag
    j = Sym("Connector_Generic", "Conn_01x06", ox, oy, ref="J", value="POWER_%s (JST-GH 6)" % tag,
            fp="Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal")
    tie(j, 1, raw); tie(j, 2, raw)
    tie(j, 3, "%s_CURR_RAW" % tag); tie(j, 4, "%s_VOLT_RAW" % tag)
    tie(j, 5, "GND"); tie(j, 6, "GND")
    # resettable fuse (POWER.md: 4 A per input) then TVS SMAJ6.0A (unidirectional: cathode on +5 V)
    fu = Sym("Device", "Polyfuse", ox + 25.4, oy, ref="F", value="PTC 4A hold", fp="Fuse:Fuse_2920_7451Metric")
    tie(fu, 1, raw); tie(fu, 2, vin)
    d = Sym("Device", "D_Zener", ox + 40.64, oy, rot=90, ref="D", value="SMAJ6.0A", fp="Diode_SMD:D_SMA")
    # D_Zener rotated 90: pin 1 (K) up, pin 2 (A) down
    tie(d, 1, vin); tie(d, 2, "GND")
    # power-good divider (5.3 V -> 3.2 V, MCU 3.3 V logic)
    R(ox + 55.88, oy, "10k", vin, "PWR_GOOD_" + tag)
    R(ox + 55.88, oy + 12.7, "15k", "PWR_GOOD_" + tag, "GND")
    # analog outputs of the module -> ADC, 1 k + 100 nF
    for k, (raw_n, out_n) in enumerate((("%s_CURR_RAW" % tag, "BATT%s_I" % tag), ("%s_VOLT_RAW" % tag, "BATT%s_V" % tag))):
        x = ox + 71.12 + 20.32 * k
        R(x, oy, "1k", raw_n, out_n)
        C(x, oy + 12.7, "100n", out_n)
    pwrflag(vin, ox + 48.26, oy - 7.62)

power_input("A", 40.64, 50.8)
power_input("B", 40.64, 114.3)

# ================================================================ TPS2121 mux, highest-voltage mode (SLVSEA3F fig. 10-15)
MX, MY = 177.8, 81.28
u = Sym("fc_parts", "TPS2121", MX, MY, ref="U", value="TPS2121RUXR")
tie(u, 7, "IN_A"); tie(u, 2, "IN_B")
tie(u, 5, "OV_A"); tie(u, 4, "OV_B")          # overvoltage supervisors: trip = 1.06 V x (23.7k + 5.11k) / 5.11k = 5.98 V
tie(u, 6, "GND"); tie(u, 3, "GND")            # PR1 and CP2 low -> highest input voltage wins
tie(u, 12, "GND")
tie(u, 1, "5V_MOD"); tie(u, 8, "5V_MOD")
tie(u, 9, "GND")                              # ST (open drain, unused): "connect to GND if not required"
tie(u, 10, "ILIM_MUX"); tie(u, 11, "SS_MUX")
# RILM = 29.4 k  ->  I_LM = 65.2 / R^0.861 = 3.5 A typ (datasheet eq. 2; table: 29.8 k = 3.0 / 3.5 / 4.0 A)
R(MX + 40.64, MY - 5.08, "29.4k", "ILIM_MUX", "GND")
C(MX + 55.88, MY - 5.08, "100n", "SS_MUX")     # CSS 100 nF: 780 V/s slew at 5 V -> < 100 mA inrush into 22 uF (sec. 10.2.4.3)
for k, (a, ov) in enumerate((("IN_A", "OV_A"), ("IN_B", "OV_B"))):
    R(MX - 55.88 - 15.24 * k, MY + 20.32, "23.7k", a, ov)
    R(MX - 55.88 - 15.24 * k, MY + 33.02, "5.11k", ov, "GND")
    C(MX - 25.4 - 15.24 * k, MY + 20.32, "10u", a, fp=CF0805)      # input bypass
C(MX + 40.64, MY + 15.24, "22u", "5V_MOD", fp=CF0805)
C(MX + 55.88, MY + 15.24, "100n", "5V_MOD")
TP(MX + 71.12, MY + 5.08, "5V_MOD")

# ================================================================ USB OR-ing, 5V_SYS
DX, DY = 177.8, 160.02
d1 = Sym("Device", "D_Schottky", DX, DY, ref="D", value="B5819W (1 A, 40 V)", fp="Diode_SMD:D_SOD-123")
tie(d1, 2, "5V_MOD"); tie(d1, 1, "5V_SYS")
d2 = Sym("Device", "D_Schottky", DX, DY + 12.7, ref="D", value="B5819W (1 A, 40 V)", fp="Diode_SMD:D_SOD-123")
tie(d2, 2, "VBUS_RAW"); tie(d2, 1, "5V_SYS")
pwrflag("5V_SYS", DX + 20.32, DY - 7.62)
C(DX + 40.64, DY, "10u", "5V_SYS", fp=CF0805)
C(DX + 55.88, DY, "100n", "5V_SYS")
TP(DX + 71.12, DY, "5V_SYS")

# ================================================================ 3V3 buck, TPS62130 (SLVSAG7F fig. 9-1, table 9-1)
BX, BY = 177.8, 233.68
b = Sym("Regulator_Switching", "TPS62130", BX, BY, ref="U", value="TPS62130RGTR", fp="Package_DFN_QFN:VQFN-16-1EP_3x3mm_P0.5mm_EP1.1x1.1mm")
tie(b, 10, "5V_SYS"); tie(b, 13, "5V_SYS")    # AVIN/PVIN, EN tied high
tie(b, 6, "GND"); tie(b, 8, "GND"); tie(b, 7, "GND")   # DEF low = nominal; FSW low = 2.5 MHz
tie(b, 9, "SS_BUCK"); C(BX - 25.4, BY, "3.3n", "SS_BUCK")
tie(b, 1, "SW_BUCK"); tie(b, 14, "3V3_BUCK"); tie(b, 5, "FB_BUCK"); tie(b, 4, "BUCK_PG")
L1 = Sym("Device", "L", BX + 40.64, BY - 12.7, rot=90, ref="L", value="2.2uH, Isat >= 4.5 A", fp="Inductor_SMD:L_Bourns_SRP5030T")
tie(L1, 1, "SW_BUCK"); tie(L1, 2, "3V3_BUCK")
# Vout = 0.8 V x (1 + R1/R2) = 0.8 x (1 + 316k/100k) = 3.33 V   (eq. 6)
R(BX + 25.4, BY + 15.24, "316k", "3V3_BUCK", "FB_BUCK"); R(BX + 25.4, BY + 27.94, "100k", "FB_BUCK", "GND")
R(BX + 40.64, BY + 15.24, "100k", "3V3_BUCK", "BUCK_PG")
C(BX - 10.16, BY - 30.48, "10u", "5V_SYS", fp=CF0805); C(BX + 5.08, BY - 30.48, "100n", "5V_SYS")
C(BX + 55.88, BY, "22u", "3V3_BUCK", fp=CF0805); C(BX + 71.12, BY, "22u", "3V3_BUCK", fp=CF0805)
lk = R(BX + 86.36, BY - 12.7, "0R link", "3V3_BUCK", "+3V3")
TP(BX + 101.6, BY, "+3V3", "3V3")
pwrflag("+3V3", BX + 96.52, BY - 20.32)

# ================================================================ low-noise LDOs (SBVS338H: CIN 1 uF, COUT 1 uF)
for k, rail in enumerate(("3V3_IMU1", "3V3_IMU2", "3V3_IMU3", "3V3_SENS")):
    x, y = 304.8, 63.5 + 50.8 * k
    l = Sym("fc_parts", "TPS7A20_DBV", x, y, ref="U", value="TPS7A2033PDBVR", fp="Package_TO_SOT_SMD:SOT-23-5")
    tie(l, 1, "5V_SYS"); tie(l, 3, "5V_SYS"); tie(l, 2, "GND"); tie(l, 5, "LDO_" + rail)
    C(x - 25.4, y, "1u", "5V_SYS", fp=CF6)
    C(x + 25.4, y + 10.16, "1u", "LDO_" + rail, fp=CF6)
    R(x + 40.64, y, "0R link", "LDO_" + rail, rail)
    pwrflag(rail, x + 48.26, y - 7.62)
    TP(x + 55.88, y, rail)

# ================================================================ 5 V peripheral switches (TPS2561: RILIM 61.9 k = 0.9 A per channel)
for k, (outs, name) in enumerate(((("5V_GNSS", "5V_RADAR"), "SW1"), (("5V_RADIO", "5V_CAN"), "SW2"))):
    x, y = 439.42, 63.5 + 66.04 * k
    s = Sym("fc_parts", "TPS2561", x, y, ref="U", value="TPS2561DRCR")
    tie(s, 2, "5V_MOD"); tie(s, 3, "5V_MOD")
    tie(s, 4, "5V_MOD"); tie(s, 5, "5V_MOD")      # EN1/EN2 high: on whenever a power module is present
    tie(s, 7, "ILIM_" + name); tie(s, 1, "GND"); tie(s, 11, "GND")
    tie(s, 9, outs[0]); tie(s, 8, outs[1])
    nc(s.at(10)); nc(s.at(6))
    R(x - 38.1, y + 5.08, "61.9k", "ILIM_" + name, "GND")
    C(x - 25.4, y - 12.7, "100n", "5V_MOD"); C(x - 38.1, y - 12.7, "10u", "5V_MOD", fp=CF0805)
    for j, o in enumerate(outs):
        C(x + 33.02 + 15.24 * j, y + 12.7, "10u", o, fp=CF0805)
        TP(x + 33.02 + 15.24 * j, y - 12.7, o)

# ================================================================ supervisor: reset when 3V3 falls below 2.93 V
SX, SY = 304.8, 281.94
sp = Sym("fc_parts", "TPS3839_DBZ", SX, SY, ref="U", value="TPS3839K33DBZR", fp="Package_TO_SOT_SMD:SOT-23")
tie(sp, 3, "+3V3"); tie(sp, 1, "GND"); tie(sp, 2, "SUP_RESET")
C(SX - 25.4, SY, "100n", "+3V3")                 # SBVS193D 9.2.2.1: 0.1 uF at VDD
R(SX + 25.4, SY - 7.62, "47k", "SUP_RESET", "NRST")   # SBVS193D 9.2.2.2 fig. 16: 47 k into a bidirectional reset pin

# ================================================================ 5 V monitor for the ADC (x 1/3, max 1.8 V)
MX2, MY2 = 304.8, 330.2
R(MX2, MY2, "20k", "5V_SYS", "RAIL_5V"); R(MX2, MY2 + 12.7, "10k", "RAIL_5V", "GND"); C(MX2 + 15.24, MY2 + 12.7, "100n", "RAIL_5V")

# PWR_FLAGs: GND, and the module-fed rails (connector pins are passive)
pwrflag("GND", 40.64, 25.4)

sch.write("power", "Flight controller v1 - sheet 2: power (docs/POWER.md)")
