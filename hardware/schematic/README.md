# Flight controller schematic (generated)

Sheets are generated from `../pinmap/pinmap.json` so the schematic cannot drift from the pin map. Do not edit `*.kicad_sch` by hand.

    cd hardware/schematic
    for g in mcu power sensors comms io; do python3 -I gen_$g.py; done; python3 -I gen_root.py
    sh erc.sh                      # kicad-cli ERC on the whole design (fc.kicad_sch)
    for c in check_netlist check_mcu_ds check_power check_sensors check_comms check_io; do python3 -I $c.py; done
    python3 ../footprints/gen_fc_footprints.py     # TPS2121 + BMP581 footprints (fc.pretty), read off the datasheet drawings

| file | sheet |
|---|---|
| gen_mcu.py | 1: MCU, clock, reset, boot, SWD |
| gen_power.py | 2: power (docs/POWER.md) |
| gen_sensors.py | 3: IMU x3, baro x2, FRAM, IMU heater |
| gen_comms.py | 4: microSD, USB-C, CAN x2 |
| gen_io.py | 5: motor outputs, all other connectors, buzzer, LEDs |
| sch.py / fc_parts.py | writer / symbols KiCad lacks (pins from datasheet tables) |

Each `check_*.py` re-reads the exported netlist and compares it with the datasheet pin tables / design equations quoted in its comments.

Expected ERC output: 0 errors; `lib_symbol_mismatch` warnings only (derived KiCad symbols are flattened when embedded).
Net names crossing sheets are global labels. Unique reference ranges per sheet: 1.., 101.., 201.., 301.., 401.. (`SHEET_BASE` in sch.py).
Do not put PWR_FLAG on the same net on two sheets (two power outputs = ERC error).

## Verification status (what was checked against what)

| item | source | status |
|---|---|---|
| MCU pin numbers/names, pinmap.json | DS12110 rev 7 table 9 (LQFP144 column, `../pinmap/ds12110_lqfp144.json`) | all 97 used + all supply pins match (`check_mcu_ds.py`) |
| VDD/VDDA/VDD33USB/VBAT/VCAP/PDR_ON decoupling | ST AN4938 rev 5 section 2.2, DS12110 table 25 | matches (VDD33USB 1 uF added) |
| Connector pinouts (serial, GPS 6/10, CAN, power module) | Pixhawk DS-009 | matches; motor connector: Holybro baseboard doc (pin 1 VDD_SERVO, 2-9 CH1-8, 10 GND) |
| TPS2121 / TPS62130 / TPS7A20 / TPS2561 / TPS3839 / TCAN1044V / TPD2EUSB30A / TPD4E05U06 / SN74LVC2G17 | TI datasheets | pin tables + equations checked |
| ICM-42688-P, ICM-45686, BMI088, BMP581, FM25V02A, IST8310 | TDK / Bosch / Infineon / iSentek datasheets | pin tables checked |
| Footprints TPS2121 (RUX0012A), BMP581 | land-pattern drawings, rendered and compared by eye | built in `../footprints/fc.pretty` |
| Everything else (KiCad stock footprints, 2N7002, LEDs, JST-GH footprints, PTC, inductor MPN) | not checked | PCB-stage review |

Decisions: no UART bootloader header on v1 (rescue = SWD header + USB-C DFU with the BOOT0 jumper); baro 1 is a BMP581 (DPS310 is
obsolete and its datasheet has no land pattern); RM3100 not placed (PNI manual not obtained).
