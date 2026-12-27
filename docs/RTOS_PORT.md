# RTOS / STM32H743 port

Status: **builds and links, not yet run on hardware.** `firmware/port/h743_nucleo/` targets the ST
Nucleo-H743ZI bring-up board on ChibiOS 21.11 (`ext/ChibiOS`) with Arm GNU 13.3
(`ext/arm-gnu-toolchain`):

    cd firmware/port/h743_nucleo && make        # -> build/fc.bin (121 kB flash)

| Function | Peripheral | Nucleo pins (Zio) |
|---|---|---|
| ICM-42688-P, MS5611 | SPI1 12.5 MHz, mode 3, via non-cacheable SRAM3 | PA5 SCK, PA6 MISO, PB5 MOSI, CS PD14 / PD15 |
| 4 motors, DShot600 | TIM1 CH1–4, DMA burst | PE9, PE11, PE13, PE14 |
| Pump (servo PWM 1–2 ms) | TIM4 CH1 | PD12 |
| Camera shutter (3.3 V, high 0.1 s per picture; use an optocoupler or the camera's trigger adapter) | GPIO | PD13 |
| MAVLink | USART3 = ST-Link virtual COM (USB) | — |
| GNSS (u-blox, 115200) | USART2 | PD5 TX, PD6 RX |
| Radar / rangefinder | USART6 | PC6 TX, PC7 RX |
| RC: CRSF / ExpressLRS (420 kbaud) | UART4 | PD0 RX, PD1 TX |
| Battery voltage / current | ADC1 INP15 / INP10, 10 Hz | PA3 / PC0 |
| microSD log (FatFS, LOGnnn.BIN) | SDMMC1 4-bit | PC8–PC11 D0–D3, PC12 CK, PD2 CMD |

RC map (fc_rc_map_default): AETR, ch5 arm, ch6 mode (low AltHold / mid Loiter / high Auto),
ch7 RTL, ch8 kill. Battery scale factors in main.c are placeholders: measure the power module.

| Parameters (FM25V02 F-RAM) | SPI1, CS PD11 | loaded at boot; saved 1 s after the last change, two slots |

Still missing: compass, CRSF telemetry back to the transmitter, and the capture half of
bidirectional DShot. Never run on a chip: bring up step by step (below), props off.

### Bidirectional DShot: what is left (do it with a scope and ESCs on the bench)

Done and tested on the PC: `fc_dshot_edges_to_raw` (edge times -> reply bits),
`fc_dshot_decode_reply`, `fc_dshot_rotor_hz`, and the RPM notch in `fc_imu` that uses them.
To do on the board, per motor channel:
1. Send frames with the inverted CRC (`fc_dshot_packet(..., bidir = 1)`) and inverted output
   polarity (CCxP), so the line idles high.
2. When the output DMA finishes (stream interrupt), switch the channel to input capture on both
   edges, with a DMA stream per channel (TIM1_CH1..4 requests) writing CCRx into a 32-entry
   buffer. The ESC answers about 30 us after the frame, at 5/4 of the bit rate.
3. About 80 us later, switch back to output for the next frame. Decode the captured times in the
   fast thread, then `fc_imu_set_rpm` with the rotor frequencies.
Check on the scope: the frame, the reply and the switch-over gap, at full throttle too.

## Choice: ChibiOS

ChibiOS has the same scheduler and HAL that ArduPilot runs on H743 boards (Cube Orange, Pixhawk 6X).
It gives SPI/UART/TIM DMA drivers, FDCAN, SDMMC with FatFS, and microsecond-level thread timing.
A Phase 2 board first runs ArduPilot (hwdef), so the pin map and DMA map can be copied from a
proven hwdef.

## Threads

| Priority | Thread | Rate / trigger | Calls | Hands over |
|---|---|---|---|---|
| highest | **imu** | ICM-42688 data-ready (or 2 kHz timer) | `fc_icm42688_read` → `fc_imu_push` (RPM notch from bidirectional DShot) | filtered sample + clip ratio → control (lock-free ring) |
| high | **control** | 400 Hz, released by imu | `fc_imu_read`, `fc_ekf_predict` + queued `fuse_*`, `fc_vehicle_update`, DShot write, `fc_log_*`; every 8th loop: `fc_gcs_receive/update` | motor DMA buffer; log ring |
| high | **rc** | UART idle-line DMA | CRSF/SBUS parser (to write) | sticks + `rc_ok` → control |
| mid | **gnss** | UART DMA, 10 Hz fixes | `fc_ubx_parse`, `fc_ubx_decode_pvt/relpos`, `fc_geo_to_ned` | timestamped fix → control |
| mid | **radar** | UART DMA, 20–50 Hz | `fc_range_tf_parse` (ag radar parser to write) | `range_m` + `range_new` → control |
| mid | **baro** | 100 Hz timer | `fc_ms5611` state machine | altitude → control |
| low | **planner** | on request | `fc_survey_poly`, large `fc_region_path` searches | finished mission swapped in by control |
| low | **logger** | when ≥ 4 kB waiting | `fc_log_read` → FatFS on SDMMC (+ NOR black box) | — |
| idle | **watchdog** | — | kick the IWDG only if control ran in the last 10 ms | — |

Rules:
- **Only the control thread touches `fc_vehicle` / `fc_ekf`.** Other threads post timestamped
  samples to single-producer rings. The GCS link runs inside control at 50 Hz, so it needs no
  locks. The MAVLink UART is DMA in both directions, so this costs microseconds.
- **Sensor samples carry hardware timestamps** (32-bit TIM2 at 1 MHz). GNSS fixes go in with
  their delay (`fc_ekf_fuse_gnss_delayed`). Later, the PPS capture refines the receiver latency.
- **Heavy work leaves the control loop.** RTL route search (at most ~10⁵ segment tests) and lane
  planning (milliseconds) run in **planner**. Control keeps flying the old route until the new
  one is ready. On the PC they run inline. On the aircraft, RTL entry flies straight until the
  route arrives (first loop).

## Timing budget (estimates, to be measured with a GPIO toggle + logic analyser)

| Work at 400 Hz | Estimate @ 480 MHz (FPU, -O2, caches on) |
|---|---|
| EKF predict (15×15 covariance) | 20–40 µs |
| GNSS / baro / yaw fusion (when present) | 10–30 µs |
| Vehicle + mixer + spray | < 10 µs |
| Logging (~10 records) | < 10 µs |
| **Total per 2500 µs loop** | **< 100 µs (< 5 %)** |

## Board bindings to write (`firmware/port/h743/`)

| Binding | Fills | Notes |
|---|---|---|
| `fc_bus` SPI | `transfer` = `spiSelect` + `spiExchange` + `spiUnselect` | IMU1 / IMU2 on separate SPI buses (HARDWARE_SPEC #7); ICM-42688 ≤ 24 MHz |
| UART ports | GNSS ×2, radar, RC, telemetry, ESC telemetry | DMA + idle-line interrupt; ring per port |
| DShot | `fc_dshot` compare buffer → TIM DMA burst (`DMAR`) | bidirectional: input capture on the same pin, `fc_dshot` GCR decode |
| Pump / valves | TIM PWM | flow meter → TIM input capture (pulse counting) |
| Storage | FatFS on SDMMC1, FRAM (params) on SPI | logger thread only |
| Time | TIM2 32-bit µs | timestamps for every sample |

## STM32H7 pitfalls (each has cost other projects weeks)

1. **D-cache vs DMA.** Put every DMA buffer in a non-cacheable MPU region (or clean/invalidate by
   cache line). Otherwise the stale data is silent and looks like sensor noise.
2. **DTCM is not reachable by DMA1/DMA2.** DMA buffers go in AXI SRAM or SRAM1–3. Keep the EKF and
   the stacks in DTCM for speed.
3. **BDMA serves only SRAM4** (SPI6, LPUART1, I2C4).
4. **SPI FIFO thresholds** differ from F4/F7. Use the HAL's H7 SPI driver, not ported F7 code.
5. **Brown-out and flash ECC.** Enable the BOR level. Handle a flash ECC double-error fault with a
   safe reboot into the failsafe co-processor's control.

## Bring-up order (hardware v1)

1. Clocks + SWD + LED blink + TIM2 µs counter
2. USB CDC MAVLink: heartbeat to QGroundControl (`fc_gcs` runs unchanged)
3. SPI IMU: `fc_icm42688_init` with WHO_AM_I. **Check every register marked VERIFY in
   `drivers/` against the datasheet first.**
4. 2 kHz IMU thread + 400 Hz control, attitude in QGC, props off
5. Baro, GNSS (UBX), radar, RC
6. DShot to ESCs on a test stand (props off), bidirectional RPM into the notch
7. SD logging, then the replay check (`tests/test_log.c` style) on a real log
8. Tethered hover (PLAN.md Phase 4)

## Before the first compile

- ARM GNU toolchain (arm-none-eabi-gcc 13+) and ChibiOS 21.11.x
- The SITL (`firmware/sitl`) stays the reference: every behaviour change is tried there and in
  `make test` before it goes on the aircraft.
