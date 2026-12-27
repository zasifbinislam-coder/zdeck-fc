# Power design, hardware v1

Status: **design, not yet checked against datasheets.** Every part below is a candidate. Each one is
verified against its current datasheet when its schematic sheet is drawn (rule: no part is placed
without the datasheet's own typical-application circuit and its absolute-maximum table checked).

## Decision: no high voltage on the board

The battery (6S–14S, up to 58.8 V) never reaches the flight controller. Two Pixhawk-standard power
modules (external, 5 V out + analogue voltage and current) feed it, as on a Cube / Pixhawk 6X.
Why: the high-voltage stage is where first-print boards fail (spikes above the rating, a dead
short, fire). It is easy to add in v2 once everything else flies. Any 14S pack works because the
module, not our board, handles the pack voltage. (Pick a module rated for the pack: check its
input-voltage range and its voltage/current scale, which are set in firmware: `BATT_V_MULT`,
`BATT_A_PER_V`.)

## Power tree

```
 Power module A ──6-pin──┐                          ┌─ 3V3 (digital)  buck 1 A ─ MCU, FRAM, SD, CAN xcvr, level shifters
 (5 V, V, I)             ├─ OR / mux ─ 5V_SYS ──────┼─ 3V3_IMU1  LDO ─ IMU 1 (own LDO: noise isolation)
 Power module B ──6-pin──┘  (+ USB VBUS             ├─ 3V3_IMU2  LDO ─ IMU 2
                             through a diode)       ├─ 3V3_IMU3  LDO ─ IMU 3
                                                    ├─ 3V3_SENS  LDO ─ baro 1/2, magnetometer, I2C
                                                    ├─ 5V_PERIPH (current limited) ─ GNSS 1/2, radar, telemetry, receiver
                                                    └─ 5V_CAN   (current limited) ─ CAN connector power
```

| Block | Function | Candidate | Note |
|---|---|---|---|
| Input connectors | 2 × JST-GH 6-pin | Pixhawk power-module pinout: 5V, 5V, CURR, VOLT, GND, GND | 5 V is the module's output, ~5.3 V |
| Input OR | picks the higher input, blocks back-flow, no drop under load | TPS2121 (power mux, 4 A) or two ideal diodes | verify |
| Input protection | reverse, spikes | TVS SMAJ6.0A at each input, 4 A resettable fuse or e-fuse per input | a module fault must not take down the other |
| USB | VBUS through a diode OR | BAT54-class or ideal diode | USB alone powers the logic, not the 5 V peripherals |
| 3V3 digital | 5 V → 3.3 V, ~0.5 A peak | synchronous buck (TPS62130-class) | LDO would dissipate 0.85 W |
| IMU / sensor rails | ultra-low-noise, one per IMU | low-noise LDOs (TPS7A20-class) | a short on one IMU rail leaves the others alive |
| 5V peripheral | switched, current-limited | load switch with limit (TPS2065-class) per group | a shorted GPS cable must not brown out the MCU |
| Supervisor | reset when 3V3 is low | STM32 PVD + external reset IC | |
| Monitor | 5 V, 3V3 and each input to ADC | divider, 8 ADC channels already in the pin map | `rail_5v`, `battA/B_v/i` |

## Current budget (worst case, mA)

| Rail | Loads | mA |
|---|---|---|
| 3V3 digital | STM32H743 @480 MHz 250, microSD write peak 150, FRAM 5, CAN xcvr ×2 20, logic 30 | **455** |
| each IMU rail | IMU 10, margin | 30 |
| 3V3_SENS | baro ×2 2, mag 3, margin | 30 |
| 5V peripheral | GNSS ×2 (F9P ~130 each) 260, radar 150–250, telemetry radio 300, receiver 100, spare 100 | **~1100** |
| 5V CAN | external CAN devices (GNSS puck, ESC) | 500 (limited) |
| **5V_SYS total** | digital via buck ~0.31 A in + above | **~2 A peak**, one module delivers 3 A |

A single power module can carry the whole board; the second is redundancy.

## Things that make a first print survive (apply on the schematic)

- Test point on every rail and every important signal; 0 Ω / solder-bridge link to cut any rail, so a
  short can be isolated with a soldering iron instead of a new board.
- Every IC: decoupling exactly as its datasheet shows; one 100 nF per supply pin right at the pin.
- Motor output pins: 10 kΩ pull-down each (a floating pin at reset must not command a motor), 33 Ω
  series, ESD diode array.
- Payload (pump / valve) is **not switched on this board in v1**: four 3.3 V logic outputs go to a
  separate relay/MOSFET driver module. Moves 12–60 V loads off the FC.
- BOOT0 pin: pull-down + a pad and jumper for the ST bootloader (DFU), so a bad firmware never bricks it.
- SWD header (10-pin Cortex debug, 1.27 mm) and USB-C DFU through the BOOT0 jumper: even a blank
  board can be rescued. (A UART-bootloader header was dropped in v1: the ROM bootloader's UART pins on the H743 are
  PA9/PA10 (USB VBUS sense / spare) and the other options are taken; USB DFU is on PA11/PA12.)
- Crystal: load capacitors computed from the crystal's datasheet CL and board stray (~3 pF); 8 MHz.
- Every connector pinout copies the Pixhawk Autopilot Bus / DroneCAN / JST-GH standard so common
  GNSS, power modules and radios plug in without a custom cable.

## Open points (for the schematic step)

- Choose the exact power-mux and buck parts from current datasheets and stock (10-year availability).
- Decide whether USB-only power should run the IMU rails (bench updates) or only the 3V3 digital.
- Heater (IMU temperature control) current: 0.5 W at 5 V → 100 mA, through a MOSFET on `imu_heater`.
