# zdeck-fc

A flight controller being built from scratch for agricultural spray drones: the
firmware, a flight simulator to test it in, and the design of the board it will run on.

> **⚠️ Do not fly this.** The firmware has only ever flown in simulation. It has not been run on a
> real board or a real aircraft, and its tuning is for the simulated drone. A drone can seriously
> injure people. If you try it on hardware, do it on a bench with the propellers off.

## Status

| Part | State |
|---|---|
| Firmware | Flies complete missions in the simulator; 22 test suites |
| STM32H743 port (Nucleo-H743ZI, ChibiOS) | Compiles and links; never run on a chip |
| Schematic | Drawn, with scripts that check it against the datasheets |
| PCB (90 × 60 mm, 6 layers) | Parts placed, **not routed**; cannot be manufactured yet |

![3D render of the board with its parts placed](hardware/pcb/images/top_3d_angle.png)

*Computer render. No board has been made.*

## What the firmware does

- **Flight modes:** Stabilize, AltHold, Loiter, Return to launch, Land and Auto
- **Missions:** waypoints with pause and resume, orbits, photo surveys, and "fly here"
- **Spraying:** plans lanes over a field, keeps the dose constant as speed changes, and picks up
  where it stopped after a refill
- **Terrain following** with a downward radar
- **Safety:** geofence with no-fly areas, and failsafes for lost radio, lost position, low battery,
  empty tank and heavy vibration
- **Ground station link:** MAVLink 2
- **Logs** in ArduPilot's DataFlash format

## Try it in the simulator

Running it needs a [paid license](#license). You also need a C compiler and `make`. No drone or board is needed.

```sh
git clone https://github.com/zasifbinislam-coder/zdeck-fc.git
cd zdeck-fc/firmware
make test     # run all the tests
make sitl     # build the simulated drone
./sitl --gcs 127.0.0.1:14550
```

Then open a MAVLink ground station listening on UDP port 14550, such as
[zdeck](https://github.com/zasifbinislam-coder/zdeck), the ground station developed alongside this
project.

Building for the STM32 board also needs ChibiOS and the Arm GNU toolchain, which are not in this
repository. See [docs/RTOS_PORT.md](docs/RTOS_PORT.md).

## Where things are

| Folder | Contents |
|---|---|
| [`firmware/`](firmware/README.md) | Flight code, drivers, tests and the board port. Its README lists every module, the test results and the known weaknesses |
| `sim/` | The flight simulator |
| `hardware/` | [Schematic](hardware/schematic/README.md), [PCB](hardware/pcb/README.md) and pin map |
| `docs/` | [Plan](docs/PLAN.md), [hardware specification](docs/HARDWARE_SPEC.md), [power design](docs/POWER.md) and [board port](docs/RTOS_PORT.md) |
| `tools/` | A scripted ground station that checks the simulator from outside |

## License

Copyright 2026 Zasif Bin Islam. All rights reserved.

You can read this repository for free. **Any other use needs a paid license**, whether or not it is
commercial: running it, copying it, changing it, or building hardware or products from it. To get
one, [open an issue](https://github.com/zasifbinislam-coder/zdeck-fc/issues). The full terms are in
[LICENSE](LICENSE).

The files listed in [NOTICE](NOTICE) belong to others and keep their own licenses. Building for the
STM32 board also links in the ChibiOS kernel, which is not in this repository and is under the GPL
version 3.
