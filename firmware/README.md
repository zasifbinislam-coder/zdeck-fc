# Firmware core

Portable C99, no hardware dependencies. Everything runs and is tested on a PC against a
6-DOF simulator (`../sim/`). The RTOS / STM32 port calls into this code: see `../docs/RTOS_PORT.md`.

```
make test      # builds and runs every test in tests/ (22 suites, ~30 s)
make sitl      # the simulated aircraft speaking MAVLink over UDP, logging to sitl.bin
./sitl --speedup 10 --gcs 127.0.0.1:14550 [--hills]     # then open QGroundControl
python3 ../tools/gcs_check.py 14550                      # scripted ground station (needs pymavlink)
```

| Folder | |
|---|---|
| `core/` | estimation, control, modes, failsafes, missions, terrain, fields, fence |
| `drivers/` | sensor / actuator protocols, tested against fake devices |
| `link/` | MAVLink 2 and the ground-station protocol, parameters |
| `log/` | binary flight log (ArduPilot DataFlash format) and its reader |
| `port/h743_nucleo/` | ChibiOS board program for STM32H743 (`make` there; see docs/RTOS_PORT.md) |

## Modules (`core/`)

| File | What it does |
|---|---|
| `fc_core` | PID (derivative on measurement, anti-windup), motor mixer (quad X, hexa X) with saturation handling |
| `fc_att` | Quaternion math; attitude error -> body rate setpoint (shortest path) |
| `fc_est` | Mahony attitude filter (fallback), tilt-compensated mag heading, pre-arm gyro calibration, compass-motor calibration fit |
| `fc_filter` | Biquad low-pass and notch; notch frequency can move every loop without a jump |
| `fc_imu` | IMU front end at sensor rate (2 kHz): gyro low-pass + per-motor RPM notch (rotor and 2x), accel low-pass + average, clipping count |
| `fc_ekf` | 15-state error-state EKF: attitude, velocity, position, gyro bias, accel bias. GNSS (with receiver-delay compensation; velocity and position gated separately), baro, heading. GNSS reset after 5 s of rejections, baro reset after 2 s, vibration mode while the accelerometer clips, `fc_ekf_pos_ok` health |
| `fc_alt` | Altitude hold / climb-rate control, learns hover thrust, tilt compensation |
| `fc_pos` | Horizontal position and velocity control -> desired attitude; learns steady wind |
| `fc_mission` | Waypoints, straight-line track following, stop at every waypoint (flies on round a point of interest, nose on it: orbits), photo legs (a picture every so many metres, nose along the line), break-point resume, end at home, landing or hovering at the last point, A-B field lane planner |
| `fc_terrain` | Radar terrain following: canopy height in the EKF altitude frame; a sudden rise is believed after 0.1 s, a sudden drop (crop gap, ditch) is held for 1 s, carrying on along the current slope; climb-rate feed-forward |
| `fc_poly` | Polygon geometry: inside / signed distance, segment-stays-inside test, shortest path through a field with no-fly holes (visibility graph over the corners that stick in) |
| `fc_survey` | Spray lanes over any field shape with obstacles: lanes split into cells where a notch or obstacle cuts them, cells flown back and forth nearest-first, every transit kept inside the field; outer swaths flush with the edge; optional strict edge (no swath over the boundary) |
| `fc_fence` | Geofence: allowed polygon, up to 4 no-fly polygons, ceiling, radius; route home inside the fence |
| `fc_spray` | Speed-proportional flow target (L/ha), flow-meter closed loop, dry-tank detection |
| `fc_vehicle` | Top level: arming + pre-arm checks, modes (Stabilize, AltHold, Loiter, RTL, Land, Auto), failsafes (RC, GNSS, battery, tank, vibration, radar, fence). Landing follows a falling altitude target. Ground-station requests (arm, mode, take off) go through the same checks as the pilot's switches |
| `drivers/fc_bus` | SPI binding (function pointers + context) and register helpers; the board layer or test fakes fill it in |
| `drivers/fc_icm42688` | ICM-42688-P: probe, reset, ±2000 dps / ±16 g at 8 or 2 kHz, FIFO packet-3 burst read, mounting rotation, clip count, overflow / bad-header resync |
| `drivers/fc_ms5611` | MS5611: PROM with CRC4, non-blocking D1/D2 conversions, first- and second-order compensation, pressure altitude |
| `drivers/fc_ubx` | u-blox UBX stream parser, NAV-PVT (RTK float/fixed), NAV-RELPOSNED (dual-antenna heading), frame and CFG-VALSET builders |
| `drivers/fc_dshot` | DShot frame and CRC (bidirectional inverted), timer DMA compare buffer, GCR eRPM reply decode/encode, rotor Hz |
| `drivers/fc_range` | Benewake TF rangefinder UART parser (an ag mmWave radar parser still has to be written from its datasheet) |
| `drivers/fc_crsf` | CRSF / ExpressLRS receiver: frame parser with resync, 16 channels, link statistics; stick and switch mapping to the vehicle inputs |
| `drivers/fc_batt` | Power-module voltage / current: scaling, filtering, mAh |
| `drivers/fc_fm25` | FM25V02 SPI F-RAM (parameters) |
| `link/fc_param_store` | Parameters saved by name in two CRC-checked slots; survives power loss mid-save and firmware changes |
| `drivers/fc_geo` | WGS-84 lat/lon/height ↔ local NED (tangent plane, under 1 mm over 2 km) |
| `link/fc_mavlink` | MAVLink 2 framing (v1 accepted), CRC, 26 message types by hand; byte-identical to pymavlink |
| `link/fc_gcs` | Ground-station protocol: telemetry streams, commands with ACKs, parameter list/set, mission + fence upload/download, onboard lane planning command, status texts on events |
| `link/fc_param` | 30 named, range-checked parameters bound to the vehicle |
| `log/fc_log` | DataFlash-format log through a non-blocking RAM ring; every EKF input logged so a flight replays exactly; reader |

## Failsafe policy

| Event | Action |
|---|---|
| RC lost > 0.5 s | RTL if position is good, else Land. Stays in Land if critical battery or clipping forced it. On the ground: disarm |
| RC back | Stay in the failsafe mode until the pilot moves the mode switch |
| GNSS / EKF position lost | Loiter -> AltHold (pilot keeps control). RTL / Auto -> Land |
| Battery low (2 s) | RTL (Land without position). Stays in Land if clipping forced it |
| Battery critical (1 s) | Land; pilot cannot leave Land |
| Tank dry (in Auto) | Save break point where the liquid stopped, RTL |
| Leaving Auto for any reason | Save break point; Auto again resumes there, spray off on the way. The ground station's Pause (hold in Loiter) and Resume use this |
| Accelerometer clipping (2 s average > 80 % of samples) | Land; pilot can only choose Land |
| Radar lost > 1 s in a terrain-following mission | Break point, RTL (Land without position). Auto refused until the radar is back |
| Outside the geofence (polygon, no-fly area, ceiling, radius) | RTL along a route inside the fence and round no-fly areas (Land without position). Acts again if the aircraft goes 10 m further out. Before it comes to that: arming refused outside the fence, missions leaving it refused, Loiter stops 2 m inside and slides along it, climb stops 2 m under the ceiling |

## Tests (`tests/`)

| Test | Covers |
|---|---|
| `test_core`, `test_att` | PID, mixer, quaternions, closed-loop attitude step |
| `test_est` | Mahony convergence, gyro bias, accel gating, gyro calibration |
| `test_loop`, `test_hover` | Estimator in the loop; Mahony's known ~10 deg error under sustained acceleration |
| `test_ekf` | EKF flight with accel bias, wrong initial attitude, 2 s GNSS glitch |
| `test_loiter` | Position hold in 5 m/s wind, wind reversal, point-to-point |
| `test_modes` | Arming refusals and every failsafe, from the ground to disarm, 10 noise seeds |
| `test_mission` | A-B spray field: track error, dose, tank-dry break point + resume, RC loss in Auto, 5 seeds |
| `test_gnss` | 200 ms receiver delay, outage, permanent 15 m jump, touchdown, GNSS loss in RTL, 5 seeds |
| `test_disturb` | Vibration, accelerometer clipping, compass interference, liquid slosh: each with and without its countermeasure, 3 seeds |
| `test_terrain` | 6 % slope with rolls, a bund, a crop gap, a false echo, radar failure mid-field, and the same field without terrain following (flies into the hill), 3 seeds |
| `test_survey` | Geometry; lane plans for rotated rectangle, L, U (both directions), triangle, field with pond + pole, irregular 12-corner field: coverage, spray outside the field, all legs inside; an L-shaped field with a pond flown |
| `test_fence` | Arming outside, pilot pushed into fence / no-fly house / ceiling, AltHold drift out → RTL round the house, Stabilize through the ceiling, missions inside / leaving the fence, 3 seeds |
| `test_drivers` | Each driver against a fake device or hand-built frames (datasheet examples where they exist) |
| `test_rc` | CRSF frame from a real receiver (CRC 0xAD), channel round trip, junk / bit errors, mapping, link loss, battery |
| `test_pstore` | Parameter save/load on a fake F-RAM: two slots, corrupted slot, power cut mid-save, unknown names, out-of-range values |
| `test_bidir` | Bidirectional DShot reply from captured edge times: jitter, timer wrap, lost edges rejected |
| `test_mavlink` | 12 message types byte-for-byte against pymavlink frames (`tests/data/`), GCS frames v1/v2, corrupted and junk input |
| `test_gcs_mission` | Mission upload through the ground-station link: frames 3/6 (relative) and 10/11 (terrain) taken alike, mixed or above-sea-level refused |
| `test_gcs_flight` | Whole flights by MAVLink commands: pause mid-leg and mid-climb, resume, pause refused during a critical landing, fly here (new target on the way, pilot takes over, refused outside the fence or too far), orbits (radius, no stops, nose on the centre), photo surveys (spacing, nose along the line, none between lines or while paused), mission ending in Land or hover |
| `test_log` | A terrain-following mission logged and parsed back; EKF replayed from the log matches to the bit; ring overflow drops whole records only |
| `../tools/gcs_check.py` | (with the SITL) full ground-station session in pymavlink: params, fence, mission round trips, onboard planning, arm, take off, Auto to the end, RTL, landing |

`tests/harness.h` is the shared closed-loop world (sim + noisy sensors + EKF + vehicle + pump/tank).

## Disturbances: what the simulation showed

| Disturbance | Without countermeasure | With it |
|---|---|---|
| Rotor vibration (57 Hz rotor, 115 Hz blade pass) | motor command jumps ~11 % every loop | 2 kHz front end + RPM notch: ~0.1 %. A plain 20 Hz low-pass also worked with these (gentle) gains |
| Accelerometer clipping, most samples | height runs away by hundreds of metres | EKF vibration mode holds height and position; above 80 % clipping the vibration failsafe lands it |
| Compass error ~16 deg from motor + pump current | with the compass trusted at 3 deg the EKF rejected GNSS and the mission failed | trusting it at 10 deg: mission done, yaw error up to 10 deg at take-off; compass-motor calibration or dual-antenna GNSS heading: < 2 deg |
| Liquid slosh (60 % of liquid free, bare tank) | no measurable harm in this model | none needed here |

Tried and rejected (kept in the code comments): freezing attitude updates while clipping (attitude
drifted on gyro alone), and distrusting only the vertical accelerometer (horizontal is biased by
clipping too; GNSS got rejected).

## Terrain following, fields, fence: what the simulation showed

| | Result |
|---|---|
| Terrain following, 70 m lanes, ground rising 4.6 m with 16 % rolls, 5 m/s | height above crop error mean 0.10 m, max 0.32 m; never closer than 2.1 m |
| Same field at a fixed height | flies into the hill at n ≈ 48 m |
| 3 m crop gap on a slope | dips 0.34 m (0.21 m from the slope alone); without the hold: 0.83 m |
| Radar fails mid-lane | RTL after 1.0 s, break point kept, resumes after repair |
| Lane planner, 7 field shapes | coverage 96–100 % (strict edge 93–100 %), no spray on obstacles, every transit inside |
| Pilot pushes into the fence at full stick | stops 2.0 m inside, slides along it, stops 2 m short of a no-fly house |
| AltHold drift out at the far end of an L | RTL route round the house; after re-entry never closer than 1.0 m to the fence |

## Known weaknesses

- An IMU that stops delivering in flight only stops the filter update and blocks arming; there is no
  failsafe action for it yet.
- The heading is aligned from the first reading only. A large heading error that appears later is
  rejected and never recovered.
- The barometer reset (after 2 s of rejects) still accepts any pressure inside the sensor's range.
- The board port has no flow meter input, so a spray leg ends as "tank empty" after about 1 s.
- Not checked: whether the SD card's DMA can reach the memory region (SRAM3) the log buffers are in.
- Under near-total clipping the vibration-failsafe landing touches down at up to ~1.2 m/s
  (normal landings ~0.5 m/s). A climb-rate-only descent was gentler but hovered for 90 s in one run.
- Detecting heavy clipping takes 5-8 s; the threshold (80 %) comes from these simulations only.
- The slosh model is one horizontal spring-mass with a hard wall. Real slosh needs a flight test with water.
- Vibration is added to the sensors only; the airframe itself does not shake.

- Terrain following sees only below the aircraft: a hill or tree AHEAD needs the forward obstacle
  radar (HARDWARE_SPEC B3), not written yet. RTL keeps 3 m over what the radar sees below.
- The lane planner keeps lanes parallel; long thin cells in very irregular fields could be planned
  more efficiently with per-cell lane directions.
- The RTL route and lane planning run inside the control loop on the PC; on the aircraft they must
  move to a background thread (docs/RTOS_PORT.md).
- MAVLink: no message signing yet; a corrupted frame can hide the frame after it (the parser does
  not rescan a bad frame for a new start byte).

## Not modelled yet (results on real hardware will be worse)

- Sensor sample-rate jitter; baro error from prop wash and ground effect
- Uneven ground, crash/flip on landing
- Gains are for the simulated airframes, not for any real aircraft
