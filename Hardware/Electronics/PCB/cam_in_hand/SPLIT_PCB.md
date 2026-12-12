# Armothy vision • two active KiCad projects

**Engineering hold.** The split supersedes single-wrist stereo. Neither layout is cleared for ordering, power-up or installation. The existing routed VIS-B conflicts with the seven-axis controller. Keep it disconnected.

| View | Board | Schematic | Candidate parts | CAD state |
|---|---|---|---|---|
| Hand | [Armothy_Hand](hand/Armothy_Hand.kicad_pcb) | [Circuit](hand/Armothy_Hand.kicad_sch) | [Schedule](hand/COMPONENTS.csv) | 56 × 52 mm, 119 footprints, 312 open connections |
| Overhead | [Armothy_Overhead](overhead/Armothy_Overhead.kicad_pcb) | [Circuit](overhead/Armothy_Overhead.kicad_sch) | [Schedule](overhead/COMPONENTS.csv) | 72 × 36 mm, 103 footprints, routed, zero open connections |

## Hand placement

Face the camera with U40 up. Dimensions start at the upper left in mm. U40 is the only VL53L9CX at (28, 8.3), turned 90 degrees to put transmission above reception. J4 at (28, 31) carries one OV9281 CSI flex. U30 at (28, 45) is the MLX90640 thermal array. U1 at (15, 35) is the local ESP32-P4. J1 USB and J2 power are on the rear at (18, 48.65) and (44, 47.5). Verify cable exit, flex registration, jaw visibility and focus at 200 mm on the installed assembly.

The U40 STEP envelope uses a 12.83 × 6.10 × 4.64 mm body with illustrative optical marks. Do not cut apertures from this model. Camera geometry is provisional. TP1–TP8 and H1–H4 are board features outside the hand placement export. C82, C85, C86 and C87 need exact capacitor selections. Both schedules separate camera flexes from sockets. Supplier and lifecycle fields are candidates pending revalidation.

## Electrical gates

1. Complete hand routing with continuous reference planes, constrained CSI and USB pairs, local rail returns and crystal clearance. The first automatic trial failed clearance, track width and connectivity checks and was rejected.
2. Confirm U40 I3C support and bandwidth at the ESP pins. Interrupt is exposed at TP8. Prove trigger timing, range validity, thermal timing and power sequencing.
3. Overhead retains two OV9281 candidates at 42 mm nominal baseline with a separate ESP32-P4. Verify simultaneous DVP and CSI capture and measure exposure alignment. Requalify accuracy at actual overhead working distances.
4. Provide independent high-speed USB paths and regulated power. Three uncompressed 640 × 480 monochrome streams at 60 fps require 442.368 Mbit/s before overhead. Do not branch the carrier USB pair. Cross-board clock alignment and a compatible carrier remain open.
5. Re-run ERC and DRC with schematic parity and all severities on saved and refilled copper. Require zero opens, exclusions and ignored rules. Existing A4, A5, A5_L9 and VIS-B evidence applies only to those comparison designs. Earlier tracking entries require fresh verification for each affected board.
