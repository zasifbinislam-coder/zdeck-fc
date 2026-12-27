"""Symbols that KiCad's stock libraries lack. Every pin number/name comes from the manufacturer's datasheet pin table
(noted per part). Generated into fc_parts.kicad_sym by sch.write()."""

def make_symbol(name, ref, value, footprint, datasheet, left, right, descr=""):
    """left/right: lists of (number, name, electrical_type). Pins at 2.54 pitch; body width fixed."""
    n = max(len(left), len(right))
    half_h = 2.54 * (n // 2 + 1)
    W = 10.16
    def eff(h=""):
        return '(effects (font (size 1.27 1.27))%s)' % h
    L = ['\t(symbol "%s"' % name, '\t\t(exclude_from_sim no)', '\t\t(in_bom yes)', '\t\t(on_board yes)']
    for k, v, hide in (("Reference", ref, False), ("Value", value, False), ("Footprint", footprint, True),
                       ("Datasheet", datasheet, True), ("Description", descr, True)):
        y = half_h + 2.54 if k == "Reference" else (-half_h - 2.54 if k == "Value" else 0)
        L.append('\t\t(property "%s" "%s" (at 0 %s 0) %s)' % (k, v, y, eff(" (hide yes)" if hide else "")))
    L.append('\t\t(symbol "%s_0_1"' % name)
    L.append('\t\t\t(rectangle (start %s %s) (end %s %s) (stroke (width 0.254) (type default)) (fill (type background)))' % (-W, half_h, W, -half_h))
    L.append('\t\t)')
    L.append('\t\t(symbol "%s_1_1"' % name)
    def pins(items, x, ang):
        for i, (num, pname, et) in enumerate(items):
            y = half_h - 2.54 * (i + 1)
            L.append('\t\t\t(pin %s line (at %s %s %d) (length 2.54) (name "%s" %s) (number "%s" %s))' % (et, x, y, ang, pname, eff(), num, eff()))
    pins(left, -W - 2.54, 0)
    pins(right, W + 2.54, 180)
    L.append('\t\t)')
    L.append('\t)')
    return "\n".join(L)

SYMBOLS = {}
def add(*a, **k):
    SYMBOLS[a[0]] = make_symbol(*a, **k)

# TPS2121 power mux, RUX VQFN-HR-12.  Pin table: TI SLVSEA3F section 6 (IN1 7, IN2 2, OUT 1+8, ST 9, ILIM 10, SS 11,
# GND 12, PR1 6, OV1 5, OV2 4, CP2 3).  Pins 1 and 8 are both OUT: modelled as two pins on the same net.
add("TPS2121", "U", "TPS2121RUXR", "fc:TPS2121_VQFN-HR-12_RUX0012A", "https://www.ti.com/lit/ds/symlink/tps2121.pdf",
    left=[("7", "IN1", "power_in"), ("2", "IN2", "power_in"), ("5", "OV1", "input"), ("4", "OV2", "input"),
          ("6", "PR1", "input"), ("3", "CP2", "input"), ("12", "GND", "power_in")],
    right=[("1", "OUT", "power_out"), ("8", "OUT", "passive"), ("9", "ST", "passive"), ("10", "ILIM", "passive"),
           ("11", "SS", "passive")],
    descr="4.5 A dual-input power mux with priority / highest-voltage mode, 2.8-22 V")

# TPS7A20 300 mA ultra-low-noise LDO, DBV SOT-23-5.  Pin table: TI SBVS338H "Pin Functions: X2SON, SOT-23"
# (IN 1, GND 2, EN 3, NC 4, OUT 5).  Orderable TPS7A2033PDBVR = 3.3 V.
add("TPS7A20_DBV", "U", "TPS7A2033PDBVR", "Package_TO_SOT_SMD:SOT-23-5", "https://www.ti.com/lit/ds/symlink/tps7a20.pdf",
    left=[("1", "IN", "power_in"), ("3", "EN", "input"), ("2", "GND", "power_in")],
    right=[("5", "OUT", "power_out"), ("4", "NC", "no_connect")],
    descr="300 mA ultra-low-noise LDO, 3.3 V")

# TPS3839 voltage supervisor, DBZ SOT-23-3.  Pin table: TI SBVS193D (GND 1, RESET 2, VDD 3).  K33 = 2.93 V threshold.
add("TPS3839_DBZ", "U", "TPS3839K33DBZR", "Package_TO_SOT_SMD:SOT-23", "https://www.ti.com/lit/ds/symlink/tps3839.pdf",
    left=[("3", "VDD", "power_in"), ("1", "GND", "power_in")],
    right=[("2", "RESET", "output")],
    descr="Supervisor, 2.93 V threshold, push-pull active-low reset")

# TPS2561 dual 2.5 A power switch, DRC VSON-10.  Pin table: TI SLVSBA2 (rev. 2022) Table 6-1: GND 1, IN 2+3, EN1 4 (active
# high on the 2561), EN2 5, FAULT2 6, ILIM 7, OUT2 8, OUT1 9, FAULT1 10, thermal pad = GND.
add("TPS2561", "U", "TPS2561DRCR", "Package_SON:VSON-10-1EP_3x3mm_P0.5mm_EP1.65x2.4mm", "https://www.ti.com/lit/ds/symlink/tps2561.pdf",
    left=[("2", "IN", "power_in"), ("3", "IN", "passive"), ("4", "EN1", "input"), ("5", "EN2", "input"), ("7", "ILIM", "passive"),
          ("1", "GND", "power_in"), ("11", "PAD", "passive")],
    right=[("9", "OUT1", "power_out"), ("8", "OUT2", "power_out"), ("10", "FAULT1", "open_collector"), ("6", "FAULT2", "open_collector")],
    descr="Dual channel current-limited power switch, 2.5 V - 6.5 V, active-high enable")

# ICM-42688-P, LGA-14 2.5x3 mm.  Pin table: TDK DS-000347 rev 1.6 table 10 (1 AP_SDO, 2/3 RESV, 4 INT1, 5 VDDIO, 6 GND, 7 RESV(GND),
# 8 VDD, 9 INT2/FSYNC/CLKIN (GND if FSYNC unused), 10/11 RESV, 12 AP_CS, 13 AP_SCLK, 14 AP_SDI).
add("ICM-42688-P", "U", "ICM-42688-P", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", "https://invensense.tdk.com/products/motion-tracking/6-axis/icm-42688-p/",
    left=[("12", "AP_CS", "input"), ("13", "AP_SCLK", "input"), ("14", "AP_SDI", "input"), ("1", "AP_SDO", "tri_state"),
          ("4", "INT1", "output"), ("9", "INT2/FSYNC/CLKIN", "passive")],
    right=[("8", "VDD", "power_in"), ("5", "VDDIO", "power_in"), ("6", "GND", "power_in"), ("7", "RESV", "passive"),
           ("2", "RESV", "passive"), ("3", "RESV", "passive"), ("10", "RESV", "passive"), ("11", "RESV", "passive")],
    descr="6-axis IMU, SPI, 1.71-3.6 V")

# ICM-45686, LGA-14 2.5x3 mm.  Pin table: TDK DS-000577 rev 1.0 section 4.1 (same pin positions as ICM-42688-P; RESV pins may be left
# unconnected, pin 9 may be left unconnected or tied to VDDIO).
add("ICM-45686", "U", "ICM-45686", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", "https://invensense.tdk.com/products/motion-tracking/6-axis/icm-45686/",
    left=[("12", "AP_CS", "input"), ("13", "AP_SCLK", "input"), ("14", "AP_SDI", "input"), ("1", "AP_SDO", "tri_state"),
          ("4", "INT1", "output"), ("9", "INT2/FSYNC/CLKIN", "passive")],
    right=[("8", "VDD", "power_in"), ("5", "VDDIO", "power_in"), ("6", "GND", "power_in"), ("7", "RESV", "passive"),
           ("2", "RESV", "passive"), ("3", "RESV", "passive"), ("10", "RESV", "passive"), ("11", "RESV", "passive")],
    descr="6-axis IMU, SPI, 1.71-3.6 V")

# DPS310, PG-VLGA-8.  Pin table: Infineon DPS310 v1.2 table 2 (1 GND, 2 CSB, 3 SDI, 4 SCK, 5 SDO, 6 VDDIO, 7 GND, 8 VDD).
# NOTE: Infineon marks DPS310 not-recommended-for-new-design (DPS368 is the successor).
add("DPS310", "U", "DPS310XTSA1", "", "https://www.infineon.com/",
    left=[("2", "CSB", "input"), ("4", "SCK", "input"), ("3", "SDI", "input"), ("5", "SDO", "tri_state")],
    right=[("8", "VDD", "power_in"), ("6", "VDDIO", "power_in"), ("1", "GND", "power_in"), ("7", "GND", "power_in")],
    descr="Barometric pressure sensor, SPI/I2C, VDD 1.7-3.6 V")

# BMP581, LGA-10.  Pin table: Bosch BST-BMP581-DS004-13 table 28 (1 VDDIO, 2 SCK, 3 VSS, 4 SDI, 5 SDO, 6 CSB, 7 INT, 8 VSS, 9 VSS, 10 VDD).
add("BMP581", "U", "BMP581", "fc:Bosch_LGA-10_2x2mm_BMP581", "https://www.bosch-sensortec.com/products/environmental-sensors/pressure-sensors/bmp581/",
    left=[("6", "CSB", "input"), ("2", "SCK", "input"), ("4", "SDI", "input"), ("5", "SDO", "tri_state"), ("7", "INT", "passive")],
    right=[("10", "VDD", "power_in"), ("1", "VDDIO", "power_in"), ("3", "VSS", "power_in"), ("8", "VSS", "passive"), ("9", "VSS", "passive")],
    descr="Barometric pressure sensor, SPI/I2C/I3C, VDD 1.71-3.6 V")

# FM25V02A F-RAM 256 kbit, SOIC-8.  Pin table: Infineon 001-90865 rev *G (1 CS, 2 SO, 3 WP, 4 VSS, 5 SI, 6 SCK, 7 HOLD, 8 VDD).
add("FM25V02A", "U", "FM25V02A-G", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "https://www.infineon.com/",
    left=[("1", "CS", "input"), ("6", "SCK", "input"), ("5", "SI", "input"), ("2", "SO", "tri_state"), ("3", "WP", "input"), ("7", "HOLD", "input")],
    right=[("8", "VDD", "power_in"), ("4", "VSS", "power_in")],
    descr="256 kbit SPI F-RAM, 2.0-3.6 V, 40 MHz")

# BMI088, LGA-16 4.5x3 mm.  Pin table: Bosch BST-BMI088-DS001 rev 1.9 table 14.  Same pins as KiCad's symbol, but SDO1/SDO2
# are tri-state (shared MISO) and the two ground pins are both marked as ground.
add("BMI088", "U", "BMI088", "Package_LGA:Bosch_LGA-16_4.5x3mm_P0.5mm_LayoutBorder7x1y_ClockwisePinNumbering",
    "https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf",
    left=[("14", "CSB1", "input"), ("5", "CSB2", "input"), ("8", "SCK", "input"), ("9", "SDI", "input"), ("15", "SDO1", "tri_state"),
          ("10", "SDO2", "tri_state"), ("7", "PS", "input"), ("16", "INT1", "passive"), ("1", "INT2", "passive"),
          ("12", "INT3", "passive"), ("13", "INT4", "passive")],
    right=[("3", "VDD", "power_in"), ("11", "VDDIO", "power_in"), ("4", "GNDA", "power_in"), ("2", "GNDA", "passive"), ("6", "GNDIO", "power_in")],
    descr="6-axis IMU (accel + gyro, separate chip selects), VDD 2.4-3.6 V")

# TCAN1044V CAN FD transceiver, DDF SOT-23-8.  Pin table: TI SLLSFG2 section 5 (1 TXD, 2 GND, 3 VCC, 4 RXD, 5 VIO, 6 CANL, 7 CANH,
# 8 STB).  VCC 4.5-5.5 V, VIO 1.7-5.5 V, bus pins fault protected to +-58 V.
add("TCAN1044V", "U", "TCAN1044VDDFR", "Package_TO_SOT_SMD:SOT-23-8", "https://www.ti.com/lit/ds/symlink/tcan1044v.pdf",
    left=[("1", "TXD", "input"), ("8", "STB", "input"), ("4", "RXD", "output")],
    right=[("3", "VCC", "power_in"), ("5", "VIO", "power_in"), ("2", "GND", "power_in"), ("7", "CANH", "passive"), ("6", "CANL", "passive")],
    descr="CAN FD transceiver, 5 V supply, 3.3 V logic")

# SN74LVC2G17 dual Schmitt-trigger buffer, DBV SOT-23-6.  Pin table: TI SCES381N section 6 (1A 1, GND 2, 2A 3, 2Y 4, VCC 5, 1Y 6).
# Inputs accept 0-5.5 V whatever VCC is (VI max 5.5 V recommended), so a 3.3 V supply makes it a 5 V-tolerant input stage.
add("SN74LVC2G17", "U", "SN74LVC2G17DBVR", "Package_TO_SOT_SMD:SOT-23-6", "https://www.ti.com/lit/ds/symlink/sn74lvc2g17.pdf",
    left=[("1", "1A", "input"), ("3", "2A", "input")],
    right=[("6", "1Y", "output"), ("4", "2Y", "output"), ("5", "VCC", "power_in"), ("2", "GND", "power_in")],
    descr="Dual Schmitt-trigger buffer, 1.65-5.5 V, 5.5 V tolerant inputs")

def library_text():
    return '(kicad_symbol_lib (version 20241209) (generator "gen") (generator_version "9.0")\n' + "\n".join(SYMBOLS.values()) + "\n)\n"
