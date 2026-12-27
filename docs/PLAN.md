# Agri-Drone Flight Controller — Master Plan

Goal: Own flight controller hardware + own firmware, targeting agricultural spray drones
(DJI Agras class), with reliability/feature level at or above Cube Orange + ArduCopter.

## 0. Honest framing
- Cube Orange/ArduCopter = ~15 years of flight hours. "Best in the world" is earned by
  flight hours + failsafe maturity, not by a better chip. Hardware is the easy 20%.
- DJI Agras advantage = integration (RTK dual-antenna, radar, flow meter, app, mission UX).
  So the product is: FC + GNSS/radar/spray subsystem + ground station.
- Strategy: DO NOT write everything from zero first. Phase-gate it so you always have a
  flying aircraft (on ArduPilot/Cube) while your own stack matures.

## 1. Target specs (v1)
| Item | Target |
|---|---|
| MCU | STM32H743 (480 MHz M7) — same class as Cube Orange (H757 M7 core) |
| IMUs | 3x, different vendors (ICM-42688-P, BMI088, ICM-45686), vibration-isolated, heated |
| Baro | 2x (MS5611 / DPS310) |
| Mag | 1x onboard (RM3100) + external via GNSS |
| GNSS | Dual-antenna RTK heading (u-blox F9P x2 or Unicore UM982) — critical for fields near metal/pumps |
| Power | Dual redundant power bricks, ideal-diode ORing, 2S-14S voltage/current sense |
| Comms | 2x CAN (DroneCAN/FDCAN), 5+ UART, 2x I2C, 2x SPI ext, USB-C, Ethernet optional |
| Outputs | 12-16 PWM/DShot (bidirectional DShot for RPM), separate pump/valve PWM |
| Safety | Independent IO/failsafe co-processor (STM32F103 style) + hardware watchdog |
| Storage | microSD + FRAM for params/logs |
| Ag extras | Radar altimeter (terrain follow), forward obstacle radar, flow meter, tank level, pump driver |

## 2. Phases
### Phase 0 — Foundations (Month 0-2)
- Learn: ArduPilot architecture (AP_HAL, EKF3, AC_AttitudeControl, AP_Motors), PX4 for comparison.
- Buy: Cube Orange+ / Pixhawk 6X, F9P RTK, radar altimeter, 1 ag frame (10-16L), bench power.
- Set up SITL (ArduPilot) + this repo's sim loop. Fly one real ag aircraft on ArduCopter -> baseline.
- Deliverable: baseline logs from a stock ArduCopter ag drone to beat.

### Phase 1 — Own firmware core in simulation (Month 1-6, parallel)
Build from the bottom, host-testable C (no hardware needed):
1. Math lib (vec3, quaternion, filters)            <- started (firmware/core)
2. Rate PID + attitude controller (quaternion)     <- started
3. Motor mixer (quad/hex/octo, thrust linearization, saturation handling)  <- started
4. Estimator: complementary -> EKF (attitude, then position/velocity w/ GNSS+baro)   <- done
5. Flight modes: Stabilize, AltHold, Loiter, Auto (waypoint), RTL, Land             <- done
6. Failsafe state machine (RC loss, GNSS loss, battery, motor fail, geofence)       <- done except motor fail
7. Logging (binary, high rate, replayable) + MAVLink v2 telemetry                  <- done (DataFlash format, exact EKF replay; MAVLink checked against pymavlink)
8. SITL harness: plug firmware core into a physics model (Python/C), tune on PC.   <- done (firmware/sitl over UDP)

### Phase 2 — Hardware v1 (Month 3-9)
- Schematic + 6-layer PCB in KiCad: H743 + 3 IMU + baro + FRAM + SD + CAN + power.
- Reference: open Pixhawk FMUv6 / ArduPilot "Orange Cube" docs (Pixhawk Autopilot Bus open standard).
- Fab small batch (JLCPCB/PCBWay assembly), bring-up: power -> clock -> SWD -> IMU SPI -> everything.
- Bring up with ArduPilot ChibiOS first (write hwdef) so hardware is proven BEFORE your firmware flies on it.

### Phase 3 — Firmware on hardware (Month 6-14)
- RTOS/HAL: ChibiOS or Zephyr (recommend ChibiOS for proven FC timing) + STM32 drivers.
  <- portable drivers done and host-tested (ICM-42688, MS5611, UBX, DShot, TF rangefinder, geo);
     thread/priority design in docs/RTOS_PORT.md; board code not started (no ARM toolchain yet)
- Drivers: IMU SPI DMA @ 8 kHz sampling, baro, GNSS (UBX), DShot DMA, CAN/DroneCAN, SD/FRAM.
- Scheduler: 1 kHz+ rate loop hard real-time, 400 Hz attitude, 50 Hz nav, rest background.
- HIL tests, bench motor tests (props OFF), tethered hover rig.

### Phase 4 — Flight test ladder (Month 12-20)
Tethered hover -> low hover -> Stabilize -> AltHold -> Loiter -> Auto -> loaded (water) flights
-> wind -> failsafe injection (kill GNSS, RC loss, motor out). Every step needs log review before next.

### Phase 5 — Ag features (Month 10-22)
- A-B line, polygon field survey, auto lane planning, spray-rate control vs ground speed (flow PID)
  <- done in simulation (polygon fields with obstacles, cell decomposition, geofence)
- Terrain following with radar, slosh compensation (liquid mass moves -> adaptive controller)
  <- terrain following done in simulation; ag radar UART protocol still needed
- Break-point resume (low battery / empty tank -> return -> resume exact point)
- Obstacle avoidance radar, RTK-loss behavior, night mode, nozzle/pump fault handling
- Ground station app (Android + web): field mapping, mission, logs

### Phase 6 — Reliability & compliance (Month 18-30)
- Hardware: EMC/ESD tests, vibration, temp/humidity/dust/chemical (pesticide) resistance, IP rating
- Software: static analysis (MISRA subset), unit + SITL regression in CI, fault injection, 100+ hr soak
- Regulatory: Bangladesh CAAB drone rules, CE/FCC for product, spraying regulations
- Open decision: open-source (ArduPilot-style, community testing) vs closed.

## 3. Decisions to confirm (defaults chosen)
1. MCU: STM32H743 (default). Alternatives: H757 dual-core, i.MX RT1170 (more power, harder).
2. Firmware base long-term: own stack on ChibiOS, reusing ArduPilot as reference/benchmark.
3. Team: realistically you need 1 embedded, 1 hardware/PCB, 1 controls/estimation, 1 flight test.
   Solo is possible but 3-4x longer.
4. Budget rough: prototypes + test aircraft + sensors ~ USD 8-15k first year; crashes included.

## 4. Safety rules (non-negotiable)
- Props off for all bench tests. Tether/net for early flights. Kill switch always on separate radio link.
- No pesticide flights until failsafe ladder passes. Never test over people/roads.

## 5. Repo layout
- docs/      plans, architecture, test logs
- hardware/  KiCad schematics, BOM, pinout
- firmware/core/   portable C control code (no hardware deps)
- firmware/drivers/ sensor/actuator protocols (portable)
- firmware/link/   MAVLink + ground-station protocol + parameters
- firmware/log/    flight log
- firmware/tests/  host unit tests
- sim/       physics model + SITL (UDP MAVLink)
- tools/     ground-station check script (pymavlink)
