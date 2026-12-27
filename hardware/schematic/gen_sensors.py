#!/usr/bin/env python3
"""Sheet 3 generator: IMU x3, barometer x2, FRAM, IMU heater  ->  sensors.kicad_sch

Signal net names are the ones sheet 1 puts on the MCU pins (from pinmap.json); this script asserts every one exists there.
IMU1 ICM-42688-P, IMU2 BMI088, IMU3 ICM-45686 on separate SPI buses and separate LDO rails (3V3_IMU1..3).
Baro 1 and baro 2 BMP581, magnetometer IST8310 on I2C1, and the FRAM share the "sens" SPI bus on 3V3_SENS / 3V3.
"""
import os, sys, re
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sch
from sch import *
sch.begin("sensors")

# net names sheet 1 produces (same rule as gen_mcu.py)
FIXED = {"PA9", "PA11", "PA12", "PA13", "PA14", "PH0", "PH1"}
MCU_NETS = set()
for fn, v in PINMAP["functions"].items():
    for role, p in v.items():
        if role != "instance" and p["pin"] not in FIXED:
            MCU_NETS.add(fn.upper() if role == "pin" else ("%s_%s" % (fn, role)).upper())
RAILS = {"3V3_IMU1", "3V3_IMU2", "3V3_IMU3", "3V3_SENS", "5V_SYS"}
MCU_NETS |= {"I2C1_SCL", "I2C1_SDA"}
GLOBALS = MCU_NETS | RAILS
used_globals = set()

def tie(s, nums, net):
    for num in (nums if isinstance(nums, (list, tuple)) else [nums]):
        p = s.at(num)
        if net == "GND":
            gnd(p)
        elif net == "+3V3":
            v33(p)
        else:
            if net in GLOBALS:
                used_globals.add(net)
            label(p, net, s.out_angle(num), glob=net in GLOBALS)

def C(x, y, val, top, bot="GND", fp=CF):
    c = Sym("Device", "C", x, y, ref="C", value=val, fp=fp); tie(c, 1, top); tie(c, 2, bot); return c
def R(x, y, val, top, bot, fp=RF):
    r = Sym("Device", "R", x, y, ref="R", value=val, fp=fp); tie(r, 1, top); tie(r, 2, bot); return r
def NCs(s, nums):
    for n in nums:
        nc(s.at(n))
CF6 = "Capacitor_SMD:C_0603_1608Metric"

# ---------------------------------------------------------------- IMU1: ICM-42688-P (DS-000347: C1 0.1 uF + C2 2.2 uF on VDD, C3 10 nF on VDDIO)
def spi_imu(u, tag, rail):
    tie(u, 12, tag + "_CS"); tie(u, 13, tag + "_SCK"); tie(u, 14, tag + "_MOSI"); tie(u, 1, tag + "_MISO"); tie(u, 4, tag + "_INT")
    tie(u, 8, rail); tie(u, 5, rail); tie(u, 6, "GND")

x, y = 63.5, 76.2
u1 = Sym("fc_parts", "ICM-42688-P", x, y, ref="U", value="ICM-42688-P")
spi_imu(u1, "IMU1", "3V3_IMU1"); tie(u1, 9, "GND"); tie(u1, 7, "GND"); NCs(u1, (2, 3, 10, 11))
C(x + 40.64, y - 7.62, "100n", "3V3_IMU1"); C(x + 53.34, y - 7.62, "2.2u", "3V3_IMU1", fp=CF6); C(x + 66.04, y - 7.62, "10n", "3V3_IMU1")
R(x - 45.72, y - 10.16, "10k", "3V3_IMU1", "IMU1_CS")

# ---------------------------------------------------------------- IMU2: BMI088 (accel CSB1 / gyro CSB2, both data-out pins on MISO)
x, y = 63.5, 160.02
u2 = Sym("fc_parts", "BMI088", x, y, ref="U", value="BMI088")
tie(u2, 14, "IMU2_ACC_CS"); tie(u2, 5, "IMU2_GYR_CS"); tie(u2, 8, "IMU2_SCK"); tie(u2, 9, "IMU2_MOSI")
tie(u2, 15, "IMU2_MISO"); tie(u2, 10, "IMU2_MISO")
tie(u2, 7, "GND")                                    # PS low = SPI
tie(u2, 16, "IMU2_ACC_INT"); tie(u2, 12, "IMU2_GYR_INT")   # accel INT1, gyro INT3 (DNC for the unused INT2/INT4)
NCs(u2, (1, 13))
tie(u2, 3, "3V3_IMU2"); tie(u2, 11, "3V3_IMU2"); tie(u2, 4, "GND"); tie(u2, 2, "GND"); tie(u2, 6, "GND")
C(x + 40.64, y - 7.62, "100n", "3V3_IMU2"); C(x + 53.34, y - 7.62, "100n", "3V3_IMU2")
R(x - 50.8, y - 15.24, "10k", "3V3_IMU2", "IMU2_ACC_CS"); R(x - 63.5, y - 15.24, "10k", "3V3_IMU2", "IMU2_GYR_CS")

# ---------------------------------------------------------------- IMU3: ICM-45686 (DS-000577 BOM: 0.1 uF on VDD, 0.1 uF on VDDIO)
x, y = 63.5, 251.46
u3 = Sym("fc_parts", "ICM-45686", x, y, ref="U", value="ICM-45686")
spi_imu(u3, "IMU3", "3V3_IMU3"); NCs(u3, (9, 7, 2, 3, 10, 11))
C(x + 40.64, y - 7.62, "100n", "3V3_IMU3"); C(x + 53.34, y - 7.62, "100n", "3V3_IMU3")
R(x - 45.72, y - 10.16, "10k", "3V3_IMU3", "IMU3_CS")

# ---------------------------------------------------------------- shared "sens" SPI bus
def spi_bus(u, cs, sck, mosi, miso):
    tie(u, cs[0], cs[1]); tie(u, sck, "SENS_SCK"); tie(u, mosi, "SENS_MOSI"); tie(u, miso, "SENS_MISO")

x, y = 198.12, 76.2
b1 = Sym("fc_parts", "BMP581", x, y, ref="U", value="BMP581")          # baro 1: Bosch BST-BMP581-DS004 table 28 (DPS310 dropped: obsolete, no land pattern in its datasheet)
spi_bus(b1, (6, "BARO1_CS"), 2, 4, 5)
tie(b1, 7, "GND")
tie(b1, 10, "3V3_SENS"); tie(b1, 1, "3V3_SENS"); tie(b1, 3, "GND"); tie(b1, 8, "GND"); tie(b1, 9, "GND")
C(x + 40.64, y - 7.62, "100n", "3V3_SENS"); C(x + 53.34, y - 7.62, "100n", "3V3_SENS")
R(x - 45.72, y - 10.16, "10k", "3V3_SENS", "BARO1_CS")

x, y = 198.12, 160.02
b2 = Sym("fc_parts", "BMP581", x, y, ref="U", value="BMP581")          # baro 2: Bosch BST-BMP581-DS004 table 28
spi_bus(b2, (6, "BARO2_CS"), 2, 4, 5)
tie(b2, 7, "GND")                                                     # INT unused: "connect to GND rather than leave floating"
tie(b2, 10, "3V3_SENS"); tie(b2, 1, "3V3_SENS"); tie(b2, 3, "GND"); tie(b2, 8, "GND"); tie(b2, 9, "GND")
C(x + 40.64, y - 7.62, "100n", "3V3_SENS"); C(x + 53.34, y - 7.62, "100n", "3V3_SENS")
R(x - 45.72, y - 10.16, "10k", "3V3_SENS", "BARO2_CS")

x, y = 198.12, 251.46
fr = Sym("fc_parts", "FM25V02A", x, y, ref="U", value="FM25V02A-G")     # FRAM: Infineon 001-90865 pin definitions
spi_bus(fr, (1, "FRAM_CS"), 6, 5, 2)
tie(fr, 3, "+3V3"); tie(fr, 7, "+3V3")                                 # WP "must be tied to VDD if not used"; HOLD tied high
tie(fr, 8, "+3V3"); tie(fr, 4, "GND")
C(x + 40.64, y - 7.62, "100n", "+3V3"); C(x + 53.34, y - 7.62, "4.7u", "+3V3", fp=CF6)
R(x - 45.72, y - 10.16, "10k", "+3V3", "FRAM_CS")

# ---------------------------------------------------------------- magnetometer IST8310 on I2C1 (iSentek datasheet V1.8 fig. 2)
x, y = 330.2, 160.02
mg = Sym("Sensor_Magnetic", "IST8310", x, y, ref="U", value="IST8310", fp="Package_LGA:LGA-16_3x3mm_P0.5mm")
tie(mg, 1, "I2C1_SCL"); tie(mg, 16, "I2C1_SDA")                    # 1.5 k pull-ups live on the GNSS 1 connector block (sheet 5)
tie(mg, 2, "3V3_SENS"); tie(mg, 13, "3V3_SENS"); tie(mg, 7, "3V3_SENS")   # AVDD, DVDD, VPP -> DVDD ("connection to DVDD is suggested")
tie(mg, 9, "GND"); tie(mg, 11, "GND")
tie(mg, 5, "GND"); tie(mg, 6, "3V3_SENS")                          # CAD0 = VSS, CAD1 = VDD -> 7-bit address 0x0E
tie(mg, 10, "MAG_C1"); C(x + 40.64, y, "4.7u", "MAG_C1", fp=CF6)   # set/reset capacitor 4.7 uF, C1 pin to GND
C(x + 55.88, y - 7.62, "100n", "3V3_SENS"); C(x + 68.58, y - 7.62, "100n", "3V3_SENS")
NCs(mg, (14, 15, 3, 4, 8, 12))                                     # RSTN (internal pull-up), DRDY unused, NC pins

# ---------------------------------------------------------------- IMU heater: ~0.5 W from 5 V (POWER.md), low-side N-MOSFET
hx, hy = 330.2, 76.2
rows = []
for k in range(4):                                    # 4 x 200 ohm in parallel = 50 ohm: 0.5 W total, 0.125 W each
    R(hx + 12.7 * k, hy - 10.16, "200R 1206", "5V_SYS", "HEAT_D", fp="Resistor_SMD:R_1206_3216Metric")
q = Sym("Transistor_FET", "Q_NMOS_GSD", hx + 20.32, hy + 20.32, ref="Q", value="2N7002", fp="Package_TO_SOT_SMD:SOT-23")
tie(q, 3, "HEAT_D"); tie(q, 2, "GND"); tie(q, 1, "HEAT_G")
R(hx - 12.7, hy + 20.32, "100R", "IMU_HEATER", "HEAT_G")
R(hx - 12.7, hy + 33.02, "10k", "HEAT_G", "GND")         # gate pull-down: a floating pin at reset must not heat

# the MCU nets used here must exist on sheet 1
missing = {n for n in used_globals if n not in GLOBALS}
need = {"IMU1_CS", "IMU1_SCK", "IMU1_MOSI", "IMU1_MISO", "IMU1_INT", "IMU2_ACC_CS", "IMU2_GYR_CS", "IMU2_SCK", "IMU2_MOSI",
        "IMU2_MISO", "IMU2_ACC_INT", "IMU2_GYR_INT", "IMU3_CS", "IMU3_SCK", "IMU3_MOSI", "IMU3_MISO", "IMU3_INT", "SENS_SCK",
        "SENS_MOSI", "SENS_MISO", "BARO1_CS", "BARO2_CS", "FRAM_CS", "IMU_HEATER"}
assert need <= MCU_NETS, need - MCU_NETS
assert not missing

sch.write("sensors", "Flight controller v1 - sheet 3: IMU x3, baro x2, FRAM")
