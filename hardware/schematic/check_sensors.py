#!/usr/bin/env python3
"""Independent check of sheet 3: every sensor pin against its datasheet pin table, every SPI net against sheet 1 (pinmap)."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from netlist import load
nets, parts, p2n = load("sensors")
mnets, mparts, mp2n = load("mcu")
errs = []
def net(r, p): return (p2n.get((r, str(p))) or "").lstrip("/")
def U(v): return [r for r, x in parts.items() if x == v][0]
def expect(ref, table, what):
    for pin, want in table.items():
        got = net(ref, pin)
        if got != want: errs.append("%s pin %s: %s, datasheet/pinmap wants %s" % (what, pin, got, want))
# TDK DS-000347 table 10
expect(U("ICM-42688-P"), {12: "IMU1_CS", 13: "IMU1_SCK", 14: "IMU1_MOSI", 1: "IMU1_MISO", 4: "IMU1_INT", 8: "3V3_IMU1", 5: "3V3_IMU1",
                          6: "GND", 7: "GND", 9: "GND"}, "ICM-42688-P")
# TDK DS-000577 section 4.1
expect(U("ICM-45686"), {12: "IMU3_CS", 13: "IMU3_SCK", 14: "IMU3_MOSI", 1: "IMU3_MISO", 4: "IMU3_INT", 8: "3V3_IMU3", 5: "3V3_IMU3", 6: "GND"}, "ICM-45686")
# Bosch BMI088 table 14: PS low = SPI, accel INT1, gyro INT3, SDO1+SDO2 on MISO
expect(U("BMI088"), {14: "IMU2_ACC_CS", 5: "IMU2_GYR_CS", 8: "IMU2_SCK", 9: "IMU2_MOSI", 15: "IMU2_MISO", 10: "IMU2_MISO", 7: "GND",
                     16: "IMU2_ACC_INT", 12: "IMU2_GYR_INT", 3: "3V3_IMU2", 11: "3V3_IMU2", 4: "GND", 2: "GND", 6: "GND"}, "BMI088")
# Bosch BMP581 table 28 (two of them: baro 1 and baro 2)
bmps = [r for r, x in parts.items() if x == "BMP581"]
for cs in ("BARO1_CS", "BARO2_CS"):
    r = [b for b in bmps if net(b, 6) == cs]
    if len(r) != 1: errs.append("no BMP581 on " + cs); continue
    expect(r[0], {6: cs, 2: "SENS_SCK", 4: "SENS_MOSI", 5: "SENS_MISO", 7: "GND", 10: "3V3_SENS", 1: "3V3_SENS", 3: "GND", 8: "GND", 9: "GND"}, "BMP581/" + cs)
# iSentek IST8310 datasheet V1.8 table + fig.2: SCL 1, AVDD 2, CAD0 5, CAD1 6, VPP 7 (-> DVDD), VSS 9/11, C1 10 (4.7 uF), DVDD 13
m = U("IST8310")
expect(m, {1: "I2C1_SCL", 16: "I2C1_SDA", 2: "3V3_SENS", 13: "3V3_SENS", 7: "3V3_SENS", 9: "GND", 11: "GND", 5: "GND", 6: "3V3_SENS", 10: "MAG_C1"}, "IST8310")
if not [r for r in parts if r.startswith("C") and parts[r] == "4.7u" and {net(r, 1), net(r, 2)} == {"MAG_C1", "GND"}]: errs.append("IST8310 C1 needs 4.7 uF to GND")
# Infineon 001-90865: WP and HOLD high, VDD 3V3
expect(U("FM25V02A-G"), {1: "FRAM_CS", 6: "SENS_SCK", 5: "SENS_MOSI", 2: "SENS_MISO", 3: "+3V3", 7: "+3V3", 8: "+3V3", 4: "GND"}, "FM25V02A")
# each chip select has a pull-up to its own rail
for cs, rail in (("IMU1_CS", "3V3_IMU1"), ("IMU2_ACC_CS", "3V3_IMU2"), ("IMU2_GYR_CS", "3V3_IMU2"), ("IMU3_CS", "3V3_IMU3"),
                 ("BARO1_CS", "3V3_SENS"), ("BARO2_CS", "3V3_SENS"), ("FRAM_CS", "+3V3")):
    ok = [r for r in parts if r.startswith("R") and parts[r] == "10k" and {net(r, 1), net(r, 2)} == {rail, cs}]
    if len(ok) != 1: errs.append("no 10k pull-up %s -> %s" % (cs, rail))
# decoupling: each supply net has a capacitor to GND at every chip
def caps_on(n):
    return [parts[r] for r in parts if r.startswith("C") and {net(r, 1), net(r, 2)} == {n, "GND"}]
for rail, want in (("3V3_IMU1", {"100n", "2.2u", "10n"}), ("3V3_IMU2", {"100n"}), ("3V3_IMU3", {"100n"}), ("3V3_SENS", {"100n"})):
    if not want <= set(caps_on(rail)): errs.append("%s decoupling %s, wants %s" % (rail, sorted(caps_on(rail)), sorted(want)))
if len(caps_on("3V3_IMU2")) < 2 or len(caps_on("3V3_IMU3")) < 2 or len(caps_on("3V3_SENS")) < 6: errs.append("too few bypass caps (VDD and VDDIO each need one)")
# heater: low side, gate pulled down
q = [r for r, v in parts.items() if v == "2N7002"][0]
if net(q, 2) != "GND" or net(q, 3) != "HEAT_D" or net(q, 1) != "HEAT_G": errs.append("heater FET pins")
if not [r for r in parts if parts[r] == "10k" and {net(r, 1), net(r, 2)} == {"HEAT_G", "GND"}]: errs.append("heater gate pull-down")
if not [r for r in parts if parts[r] == "100R" and {net(r, 1), net(r, 2)} == {"IMU_HEATER", "HEAT_G"}]: errs.append("heater gate resistor")
heat = [r for r in parts if parts[r] == "200R 1206"]
if len(heat) != 4 or any({net(r, 1), net(r, 2)} != {"5V_SYS", "HEAT_D"} for r in heat): errs.append("heater resistors")
P = 5.4 ** 2 / (200 / 4); 
if P / 4 > 0.25: errs.append("heater resistor %.2f W" % (P / 4))
# every signal label here exists on the MCU sheet and every other label's partner is the MCU pin
for n in nets:
    n = n.lstrip("/")
    if n.startswith(("IMU", "BARO", "FRAM", "SENS_", "I2C1")) and n not in {x.lstrip("/") for x in mnets}:
        errs.append("net %s is not on any MCU pin" % n)
print("nets:", len(nets), "| heater %.2f W at 5.4 V | problems: %d" % (P, len(errs)))
for e in errs: print(" -", e)
sys.exit(1 if errs else 0)
