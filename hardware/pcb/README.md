# PCB (stage 1: placed, not routed)

    sh hardware/pcb/build.sh        # schematic -> netlist -> fc.kicad_pcb  (uses KiCad's bundled python, pcbnew)
    kicad-cli pcb drc --severity-all --format json -o drc.json fc.kicad_pcb

State: **90 x 60 mm** (JIYI K++-style single compact board; 70x45 does not fit the requested ports), 6 copper layers, 4 x M3 holes, 308 parts placed on F+B (all footprints load, every schematic pin lands on a pad:
`check_pads.py`), planes defined (In1 + In4 GND, In2 +3V3, unfilled until opened in KiCad). **No tracks yet: ~500 connections unrouted.**
Placement is a first pass (edge connectors fixed, MCU centre, decoupling caps under the MCU, satellites near their anchors) and
needs a human layout review before routing: IMU position vs the buck inductor, connector order, MCU decoupling under the package.

Not done, in order: review placement -> route (power first, then USB / SPI / CAN, ground stitching) -> fill planes -> DRC clean ->
stackup + impedance with the fab's numbers -> BOM with MPNs -> gerbers / pick-and-place -> prototype bring-up.
Routing tool: Freerouting 2.5.0 CLI is in ext/freerouting (checksum matches the release file) but running it was blocked by the
session's permission rules; without it the board must be routed by hand in KiCad.

Routing: `java -jar freerouting-2.5.0.jar -de fc.dsn -do fc.ses` (Java 25, ext/java; the native freerouting-cli crashes: GraalVM serialization bug). Old 120x90 attempt kept as *_120x90_old*.
