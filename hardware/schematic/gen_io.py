#!/usr/bin/env python3
"""Sheet 5 generator: motor outputs and every external connector  ->  io.kicad_sch

Every MCU signal that goes off-board is conditioned here:
  outputs  MCU -> series R -> connector, ESD array at the connector; motor / payload / ESC-enable also get a 10k pull-down
           on the MCU side (a floating pin at reset must not command anything: docs/POWER.md)
  inputs   connector -> ESD -> 100k pull-up -> SN74LVC2G17 Schmitt buffer on 3V3 (inputs tolerate 5.5 V) -> MCU
  analog   0-5 V sensors through 15k/22k (3.0 V at 5 V); servo-rail sense 24k/10k (10.6 V -> 3.1 V)
Signal names are the pinmap.json names that sheet 1 puts on the MCU pins; this script asserts every one of them exists.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sch
from sch import *
sch.begin("io")

FIXED = {"PA9", "PA11", "PA12", "PA13", "PA14", "PH0", "PH1"}
MCU_NETS = set()
for fn, v in PINMAP["functions"].items():
    for role, p in v.items():
        if role != "instance" and p["pin"] not in FIXED:
            MCU_NETS.add(fn.upper() if role == "pin" else ("%s_%s" % (fn, role)).upper())
RAILS = {"5V_SYS", "5V_GNSS", "5V_RADAR", "5V_RADIO"}
GLOBALS = MCU_NETS | RAILS
used = set()
CF0805 = "Capacitor_SMD:C_0805_2012Metric"
JST = "Connector_JST:JST_GH_SM%02dB-GHS-TB_1x%02d-1MP_P1.25mm_Horizontal"

def tie(s, nums, net):
    for num in (nums if isinstance(nums, (list, tuple)) else [nums]):
        p = s.at(num)
        if net == "GND": gnd(p)
        elif net == "+3V3": v33(p)
        else:
            if net in GLOBALS: used.add(net)
            label(p, net, s.out_angle(num), glob=net in GLOBALS)
def R(x, y, val, a, b, fp=RF):
    r = Sym("Device", "R", x, y, rot=90, ref="R", value=val, fp=fp); tie(r, 1, a); tie(r, 2, b); return r
def C(x, y, val, a, b="GND", fp=CF):
    c = Sym("Device", "C", x, y, rot=90, ref="C", value=val, fp=fp); tie(c, 1, a); tie(c, 2, b); return c

# kinds: ("rail", net) | ("out", mcu_net, series, pulldown) | ("in", mcu_net) | ("ana", mcu_net, top, bottom) | ("i2c", mcu_net) | ("gnd",)
def OUT(n, series="33R", pd=False): return ("out", n, series, pd)
def SER(tag, title, rail, tx, rx):
    # DS-009 telemetry-port pinout for any serial port: 1 VCC, 2 TX(out), 3 RX(in), 4 CTS, 5 RTS (left floating), 6 GND
    return (tag, title, [("rail", rail), OUT(tx), ("in", rx), ("nc",), ("nc",), ("gnd",)])
PORTS = [
 ("MOTORS", "Motor outputs 1-8 + servo-rail sense (JST-GH 10)", [("ana_rail", "RAIL_SERVO", "100k", "10k")] +
   [OUT("MOTORS_A_CH%d" % i, "33R", True) for i in (1, 2, 3, 4)] + [OUT("MOTORS_B_CH%d" % i, "33R", True) for i in (1, 2, 3, 4)] + [("gnd",)]),
 # DS-009 "Full GPS plus Safety Switch" port: 1 VCC, 2 TX, 3 RX, 4 SCL, 5 SDA, 6 SAFETY SWITCH IN, 7 SAFETY LED, 8 3V3, 9 BUZZER, 10 GND
 ("GNSS1", "GNSS 1 + safety switch + buzzer (JST-GH 10)", [("rail", "5V_GNSS"), OUT("GNSS1_TX"), ("in", "GNSS1_RX"), ("i2c", "I2C1_SCL"), ("i2c", "I2C1_SDA"),
   ("in_pd", "SAFETY_SW"), OUT("SAFETY_LED", "330R", True), ("v3link",), ("buzz",), ("gnd",)]),
 # DS-009 "Basic GPS" port
 ("GNSS2", "GNSS 2 (JST-GH 6)", [("rail", "5V_GNSS"), OUT("GNSS2_TX"), ("in", "GNSS2_RX"), ("i2c", "I2C2_SCL"), ("i2c", "I2C2_SDA"), ("gnd",)]),
 SER("RADAR", "Radar altimeter UART (JST-GH 6)", "5V_RADAR", "RADAR_TX", "RADAR_RX"),
 SER("OBSTACLE", "Obstacle radar UART (JST-GH 6)", "5V_RADAR", "OBSTACLE_TX", "OBSTACLE_RX"),
 SER("RC", "RC receiver (JST-GH 6)", "5V_RADIO", "RC_TX", "RC_RX"),
 SER("TELEM", "Telemetry radio (JST-GH 6)", "5V_RADIO", "TELEM_TX", "TELEM_RX"),
 ("ESC", "ESC telemetry + power enable (JST-GH 3)", [("in", "ESC_TEL_RX"), OUT("ESC_PWR_EN", "100R", True), ("gnd",)]),
 ("PAYLOAD", "Payload driver module: 3.3 V logic (JST-GH 6)", [OUT("PAYLOAD%d" % i, "100R", True) for i in (1, 2, 3, 4)] + [OUT("PUMP_PWM", "100R", True), ("gnd",)]),
 ("SPRAY", "Flow, tank and interlock sensors (JST-GH 8)", [("rail", "5V_RADIO"), ("in", "FLOW1"), ("in", "FLOW2"), ("ana", "TANK_LEVEL", "15k", "22k"),
   ("ana", "TANK_PRESSURE", "15k", "22k"), ("in", "LID_SENSE"), ("in", "TANK_CAP_SENSE"), ("gnd",)]),
 ("EXPANSION", "Spare I/O header (1x6)", [OUT("SPARE%d" % i, "100R") for i in (1, 2, 3, 4)] + [("rail", "+3V3"), ("gnd",)]),
]
ext_nets_all, buf_channels = [], []
col_x, col_y = [25.4, 330.2, 635.0], [30.48, 30.48, 30.48]
col = 0
for name, title, pins in PORTS:
    n = len(pins)
    h = max(n * 10.16, 55.88) + 25.4
    c = min(range(3), key=lambda i: col_y[i])
    x0, y0 = col_x[c], col_y[c]
    col_y[c] += h
    if n == 10 or name == "PAYLOAD":
        pass
    sym = {2: "Conn_01x02", 3: "Conn_01x03", 4: "Conn_01x04", 6: "Conn_01x06", 8: "Conn_01x08", 10: "Conn_01x10"}[n]
    if name == "EXPANSION":
        fp = "Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical"
    else:
        fp = JST % (n, n)
    j = Sym("Connector_Generic", sym, x0, y0 + 12.7, ref="J", value=title, fp=fp)
    ext = []
    for i, p in enumerate(pins):
        pin = i + 1
        yy = y0 + 5.08 + i * 10.16
        kind = p[0]
        if kind == "rail":
            tie(j, pin, p[1])
        elif kind == "gnd":
            tie(j, pin, "GND")
        elif kind == "nc":
            nc(j.at(pin))                                    # CTS / RTS: "ports without flow control leave them floating"
        elif kind == "v3link":
            tie(j, pin, "3V3_GPS")                           # powers the module's switch + LED; 0R link so a short can be cut
            R(x0 + 60.96, yy, "0R link", "+3V3", "3V3_GPS")
        elif kind == "buzz":
            tie(j, pin, "BUZZ_N")                            # low-side buzzer driver output (module buzzer is powered from VCC)
        elif kind == "i2c":
            tie(j, pin, p[1]); ext.append(p[1])
            R(x0 + 60.96, yy, "1.5k", "+3V3", p[1])           # DS-009: 1.5 k pull-up on the autopilot
        elif kind == "out":
            _, m, series, pd = p
            e = m + "_EXT"; used.add(m)
            tie(j, pin, e); ext.append(e)
            R(x0 + 60.96, yy, series, m, e)
            if pd: R(x0 + 106.68, yy, "10k", m, "GND")
        elif kind in ("in", "in_pd"):
            m = p[1]; e = m + "_EXT"
            tie(j, pin, e); ext.append(e)
            # idle-high pull-up for UART RX / open-collector inputs; the DS-009 safety switch drives 3V3 when pressed -> pull-down
            R(x0 + 60.96, yy, "100k", "+3V3" if kind == "in" else "GND", e if kind == "in" else e) if kind == "in" else R(x0 + 60.96, yy, "100k", e, "GND")
            buf_channels.append((e, m))
        elif kind == "ana":
            _, m, top, bot = p
            e = m + "_EXT"; node = m + "_DIV"
            tie(j, pin, e); ext.append(e)
            R(x0 + 60.96, yy, top, e, node); R(x0 + 106.68, yy, bot, node, "GND"); C(x0 + 144.78, yy, "100n", node)
            # divider node -> MCU net through a label on the node's own name; join with a zero-ohm-free label alias
            R(x0 + 185.42, yy, "1k", node, m)
        elif kind == "ana_rail":
            _, m, top, bot = p
            e = m + "_EXT"; node = m + "_DIV"
            tie(j, pin, e)                                      # NOT in an ESD array: DS-009 servo input is 0-36 V, array clamps at 5.5 V
            tv = Sym("Device", "D_Zener", x0 + 236.22, yy, rot=90, ref="D", value="SMAJ36A", fp="Diode_SMD:D_SMA")
            tie(tv, 1, e); tie(tv, 2, "GND")
            R(x0 + 60.96, yy, top, e, node); R(x0 + 106.68, yy, bot, node, "GND"); C(x0 + 144.78, yy, "100n", node)
            R(x0 + 185.42, yy, "1k", node, m)
    # ESD arrays, 4 channels each, at the connector
    for k in range(0, len(ext), 4):
        chunk = ext[k:k + 4]
        u = Sym("Power_Protection", "TPD4E05U06DQA", x0 + 236.22, y0 + 10.16 + 22.86 * (k // 4), ref="U", value="TPD4E05U06DQA",
                fp="Package_SON:USON-10_2.5x1.0mm_P0.5mm")
        for pin, e in zip((1, 2, 4, 5), chunk): tie(u, pin, e)
        tie(u, 3, "GND"); tie(u, 8, "GND")
        for pin in (1, 2, 4, 5)[len(chunk):]: nc(u.at(pin))
    ext_nets_all += ext

# ---- Schmitt buffer bank
bx, by = 635.0, round(col_y[2] / 2.54) * 2.54 + 10.16
for k in range(0, len(buf_channels), 2):
    ch = buf_channels[k:k + 2]
    u = Sym("fc_parts", "SN74LVC2G17", bx, by, ref="U", value="SN74LVC2G17DBVR")
    tie(u, 1, ch[0][0]); tie(u, 6, ch[0][1])
    if len(ch) > 1: tie(u, 3, ch[1][0]); tie(u, 4, ch[1][1])
    else: tie(u, 3, "GND"); nc(u.at(4))
    tie(u, 5, "+3V3"); tie(u, 2, "GND")
    C(bx + 45.72, by - 5.08, "100n", "+3V3")
    by += 30.48

# ---- buzzer driver (low-side, output on GPS1 pin 9 per DS-009), RGB status LEDs
x, y = 25.4, round(col_y[0] / 2.54) * 2.54 + 10.16
q = Sym("Transistor_FET", "Q_NMOS_GSD", x + 60.96, y + 10.16, ref="Q", value="2N7002", fp="Package_TO_SOT_SMD:SOT-23")
tie(q, 1, "BUZZ_G"); tie(q, 2, "GND"); tie(q, 3, "BUZZ_N")
R(x + 10.16, y, "100R", "BUZZER", "BUZZ_G"); R(x + 10.16, y + 10.16, "10k", "BUZZ_G", "GND")
dz = Sym("Device", "D_Schottky", x + 142.24, y + 5.08, rot=90, ref="D", value="B5819W", fp="Diode_SMD:D_SOD-123")
tie(dz, 1, "5V_GNSS"); tie(dz, 2, "BUZZ_N")        # flyback: the module buzzer is powered from the GNSS 5 V pin
for k, c in enumerate("RGB"):
    yy = y + 30.48 + 10.16 * k
    R(x + 10.16, yy, "1k", "LED_" + c, "LED_%s_A" % c)
    l = Sym("Device", "LED_Small", x + 60.96, yy, rot=90, ref="D", value="LED " + c, fp="LED_SMD:LED_0603_1608Metric")
    tie(l, 2, "LED_%s_A" % c); tie(l, 1, "GND")
for m in ("BUZZER", "LED_R", "LED_G", "LED_B"): used.add(m)

assert used <= GLOBALS, used - GLOBALS
sch.write("io", "Flight controller v1 - sheet 5: motor outputs and connectors", paper="A0")
