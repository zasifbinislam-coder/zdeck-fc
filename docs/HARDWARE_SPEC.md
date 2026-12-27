# Hardware Spec — "Superset" Flight Controller

Rule: every sensor/interface found on any mainstream FC (Cube Orange/Orange+, Pixhawk 6X/6C,
Holybro Kakute/H7, Matek H743, CUAV X7/V5+, Durandal, Navio, DJI A3/N3/Agras FC) is either
ONBOARD or reachable through a standard connector. Then add what none of them have.

Strategy for sensor count: board is modular. Core board (MCU + IMUs + baro + power + I/O) +
populate-options and an expansion connector. Not everything must be soldered on one board;
extra weight, heat and vibration hurt more than missing parts.

## A. Everything the market has (parity list)

### IMU (accel+gyro) — 3 onboard, different vendors, so one bug/batch can't kill all
| Part | Seen on | Role |
|---|---|---|
| ICM-42688-P | Pixhawk 6X, Matek, Kakute | primary, low noise |
| ICM-45686 | newer boards (2024+) | primary option, better vib. rejection |
| BMI088 | Cube Orange+, Pixhawk 6C | vibration-robust, 2nd vendor |
| BMI270 | Matek, Kakute | cheap fallback |
| ICM-20649 / ICM-20602 / ICM-20948 / MPU6000 / MPU9250 | Cube Orange, older | legacy support in driver only |
| LSM6DSV / LSM6DSO | Some Holybro | driver support |
| ADIS16470 / ADIS16507 (tactical grade) | high-end CUAV, Durandal option | OPTIONAL populate: ultra-low drift |
**Ours:** 3 populated (ICM-42688 + BMI088 + ICM-45686) on isolated, heated sub-board; footprint
for 4th (ADIS165xx) on the expansion; driver library covers ALL above.

### Barometer — 2 onboard
MS5611 (Cube, Pixhawk), BMP388/BMP390 (Matek, Kakute), DPS310 (Pixhawk 6X), ICP-20100, BMP581, LPS22HB.
**Ours:** DPS310 + BMP581 (+MS5611 footprint), foam-covered, light-shielded (props wash).

### Magnetometer
IST8310, QMC5883L, LIS3MDL, AK09916 (inside ICM-20948), RM3100 (best, Pixhawk 6X), MMC5983MA.
**Ours:** RM3100 + IST8310 onboard; plus external via GNSS puck (CAN/I2C). Ag note: pumps/ESC/
motors wreck compass -> dual-antenna GNSS heading is primary yaw source, mag is backup.

### GNSS
u-blox NEO-M8N, M9N, M10, ZED-F9P (RTK), ZED-F9H (heading), Unicore UM980/UM982 (dual-antenna RTK),
Septentrio mosaic-H, Trimble/Here4 (CAN).
**Ours:** 2x UART + CAN GNSS ports; reference puck: dual F9P/UM982 with RTK and PPS time sync.
Driver for UBX, Unicore, NMEA, SBF, DroneCAN.

### Power / ADC
Power module with V/I sense (Pixhawk standard 6-pin, I2C digital: INA226/INA228/AUAV),
analogue ADC for 2 batteries, 5V/3V3 sense, servo rail voltage monitor, ideal-diode ORing (LTC4412/LM66100).
**Ours:** 2x redundant digital power inputs (2S–14S sense up to 100V via INA238), per-rail monitoring,
brown-out detect, rail overcurrent e-fuse, plus ESC/pump current via CAN.

### Memory / logging
microSD (Cube, all), FRAM FM25V02 (params), FRAM for crash-safe state, SPI NOR flash (Matek blackbox).
**Ours:** industrial microSD + FRAM + 128 Mbit NOR flash (black-box: survives card loss).

### Comms / buses
- UART x8, I2C x2-4, SPI x2 external, FDCAN x2 (DroneCAN), USB-C (CDC+DFU), PPM/SBUS in,
  SBUS out, DSM/Spektrum, CRSF/ELRS, Ethernet (Pixhawk 6X, Cube+ carrier).
**Ours:** 8 UART, 3 I2C, 2 SPI, 2 CAN-FD (isolated), Gigabit-class Ethernet PHY (100M RMII enough), USB-C, SBUS/CRSF/ELRS/PPM/DSM.

### Outputs
8 main PWM + 6 AUX (Cube), 12-14 total (6X). DShot150-1200, bidirectional DShot, Oneshot, PWM; SBUS out; ESC telemetry RX.
**Ours:** 16 outputs (timers DMA-driven, per-group timer config), bidirectional DShot for RPM filter,
ESC telemetry on 4 UART lines, plus 4 isolated "payload" outputs (pump/valve).

### Misc found across boards
- Buzzer, RGB LED (NCP5623/ WS2812), safety switch, SD-activity LED
- OSD (AT7456E / MSP / DisplayPort) — FPV boards
- Camera trigger / hot-shoe
- Airspeed (MS4525, SDP3x), rangefinders (TFmini, LW20, Benewake, MaxBotix), optical flow (PMW3901, CX-OF)
- IMU heater resistor + temp control (Cube, 6X)
- Vibration isolation (Cube damped IMU board)
- Independent IO coprocessor (STM32F100/F103) for failsafe PWM — Cube/Pixhawk
- Secure boot / crypto (ATECC608, STSAFE)
- Dual-core MCU H757 (Cube Orange)
- Temperature sensors per IMU, RTC + backup battery, USB-C PD-less
**Ours:** ALL of above supported, either on-board or via expansion.

## B. Things NO market FC has (our differentiators)

| # | Feature | Why it matters for ag |
|---|---|---|
| 1 | **Flow-meter input x2** (pulse counter, hardware timer capture) + 4-20mA/0-5V ADC for tank level/pressure | Real spray-rate closed loop, empty-tank detect |
| 2 | **Pump/valve driver stage onboard** with current sense, flyback protection, stall detect, PWM + analogue | No extra spray controller box needed (DJI has this) |
| 3 | **Dedicated radar altimeter + obstacle radar ports** (CAN-FD + UART, 24/77 GHz, shared power rail with filtering) | Terrain-follow + obstacle avoid over crops |
| 4 | **Dual-antenna RTK heading as first-class** (dual GNSS UART + PPS timestamp capture into DMA) | Heading w/o compass near pumps/motors |
| 5 | **Per-motor current + temperature monitoring** (CAN ESC data + optional shunt channels) | Detect motor/ESC fault early, adaptive mixer |
| 6 | **Slosh/liquid-load sensing**: 4th IMU low-noise on frame + load-cell (HX711/NAU7802) on tank | Adaptive control as tank mass shifts/empties |
| 7 | **Triple-redundant independent power rails + 2 independent sensor buses** (IMU1/IMU2 on separate SPI + LDOs) | One short doesn't kill the FC |
| 8 | **Lockstep dual-MCU** (main H743 + independent safety MCU STM32G4/G0 with its own IMU & baro) that can land the aircraft alone | Hardware-level failsafe, beats Cube's IO coprocessor |
| 9 | **Wind sensor input** (ultrasonic anemometer RS485/CAN) | Spray drift limit, auto no-fly in wind |
| 10 | **Conformal-coat/IP67-ready design** + sealed connectors + corrosion-resistant finish + chemical (pesticide) compatibility | Ag environment kills ordinary boards |
| 11 | **Ethernet + MIPI/USB link to companion computer (NPU)** | Vision crop/weed detection, spot spraying |
| 12 | **LTE/4G + RTK NTRIP + Remote ID + ADS-B in** | Regulatory, telemetry, base-less RTK |
| 13 | **Time-sync sensor fusion** (GNSS PPS -> hardware timer capture for every IMU/radar/camera sample) | Better EKF, lower latency than anyone |
| 14 | **Onboard high-rate "vibration scope"** (accel FFT stored in FRAM, per-motor RPM FFT) | Predictive maintenance for operators |
| 15 | **Hardware-verified secure boot + signed firmware + anti-tamper** | Fleet/commercial safety |
| 16 | **Battery health**: smart-battery (SMBus/CAN) + internal-resistance estimation + cell-level via CAN | Mid-field return decisions |
| 17 | **Door/prop/arm-sense inputs, tilt sensor, lid-open sensor, tank-cap sensor** (digital inputs) | Safety interlocks, DJI-style |
| 18 | **Night-ops: LED/strobe/spotlight drivers** | Night spraying |

## C. Top-level block diagram (text)

```
              +-----------------------+      +---------------------+
 3x IMU(SPI)--|  MAIN MCU STM32H743   |<---->| SAFETY MCU (G4)     |-- own IMU/baro, PWM failsafe
 2x Baro      |  480MHz, DMA, FDCAN   |      +---------------------+
 2x Mag       |                       |
 FRAM/NOR/SD  +-----------------------+
 8 UART(GNSS x2, RC, telemetry, radar, ESC tele)  2x CAN-FD  Ethernet  USB-C
 16 outputs (DShot/PWM)  4 payload outputs (pump/valves)  flow/level inputs  power x2
```

## D. Practical caution (read this)
1. More sensors != better. Each extra IMU adds SPI traffic/power/heat; EKF lane switching
   code complexity grows. 3 IMU + 2 baro + 2 mag is the proven sweet spot; extras on expansion.
2. Radar/RF and switching regulators: layout and shielding decide EMC pass/fail, not sensor choice.
3. Pesticide environment: coat and seal EVERYTHING; test with salt-fog/chemical exposure.
4. Chip availability: choose parts with 10+ year lifecycle, check Mouser/DigiKey stock for each.

## E. Next hardware deliverables
- [ ] Pinout spreadsheet (MCU pin <-> function <-> connector) — hardware/pinout.md
- [ ] BOM v0 with MPNs and prices — hardware/bom.csv
- [ ] KiCad project: power -> MCU core -> IMU board -> I/O -> payload driver
