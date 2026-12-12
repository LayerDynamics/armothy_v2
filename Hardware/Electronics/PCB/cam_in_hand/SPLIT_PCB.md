# Armothy vision • two active KiCad projects

**Engineering hold.** The split supersedes single-wrist stereo. Neither layout is cleared for ordering, power-up or installation. The existing routed VIS-B conflicts with the seven-axis controller. Keep it disconnected.

| View | Board | Schematic | Candidate parts | CAD state |
|---|---|---|---|---|
| Hand | [Armothy_Hand](hand_H2_2/Armothy_Hand.kicad_pcb) | [Circuit](hand_H2_2/Armothy_Hand.kicad_sch) | [Schedule](hand_H2_2/COMPONENTS.csv) | 56 × 52 mm, 119 footprints, H2.2 routed, zero open connections |
| Overhead | [Armothy_Overhead](overhead/Armothy_Overhead.kicad_pcb) | [Circuit](overhead/Armothy_Overhead.kicad_sch) | [Schedule](overhead/COMPONENTS.csv) | 72 × 36 mm, 103 footprints, routed, zero open connections |

The original hand/ project preserves the unrouted placement. Select hand_H2_2/Armothy_Hand.kicad_pcb and look for ARMOTHY H2.2 on the front silk. The hand_H1/ project preserves the first routed checkpoint. H2 is the original power layout and H2.1 is an intermediate return-path trial. All PCB editors can share a title.

## Hand placement

Face the camera with U40 up. Dimensions start at the upper left in mm. U40 is the only VL53L9CX at (28, 8.3), turned 90 degrees to put transmission above reception. J4 at (28, 31) carries one OV9281 CSI flex. U30 at (28, 45) is the MLX90640 thermal array. U1 at (15, 35) is the local ESP32-P4. J1 USB and J2 power are on the rear at (18, 48.65) and (44, 47.5). Verify cable exit, flex registration, jaw visibility and focus at 200 mm on the installed assembly.

The U40 STEP envelope uses a 12.83 × 6.10 × 4.64 mm body with illustrative optical marks. Do not cut apertures from this model. Camera geometry is provisional. TP1–TP8 and H1–H4 are board features outside the hand placement export. C82, C85, C86 and C87 need exact capacitor selections. Both schedules separate camera flexes from sockets. Supplier and lifecycle fields are candidates pending revalidation.

## Electrical gates

1. Verify the fabrication stack and impedances, ground reference continuity, rail capacity and local decoupling. H2.2 retains two ground pours on In1 and In4. See the power and return measurements below.
2. Confirm U40 I3C support and bandwidth at the ESP pins. Interrupt is exposed at TP8. Prove trigger timing, range validity, thermal timing and power sequencing.
3. Overhead retains two OV9281 candidates at 42 mm nominal baseline with a separate ESP32-P4. Verify simultaneous DVP and CSI capture and measure exposure alignment. Requalify accuracy at actual overhead working distances.
4. Provide independent high-speed USB paths and regulated power. Three uncompressed 640 × 480 monochrome streams at 60 fps require 442.368 Mbit/s before overhead. Do not branch the carrier USB pair. Cross-board clock alignment and a compatible carrier remain open.
5. Re-run ERC and DRC with schematic parity and all severities on saved and refilled copper. Require zero opens, exclusions and ignored rules. Existing A4, A5, A5_L9 and VIS-B evidence applies only to those comparison designs. Earlier tracking entries require fresh verification for each affected board.

## Historical H2 routing and placement checkpoint

H2 uses the same circuit and parts as H1. The camera, ToF, thermal sensor, processor, mounting holes and rear connectors stayed in place. C29 and C44 now provide separate 10 µF placements for pins 75 and 77. Recheck the effect of moving C44 away from the thermal pull-up region and C29 away from J4. No new capacitance was added.

| U1 pin | Capacitor | Pad centers, mm | Target, mm |
|---|---|---:|---:|
| 41 | C38 | 1.076 | ≤2 |
| 41 | C37 | 2.456 | ≤3 |
| 51 | C40 | 1.480 | ≤2 |
| 51 | C43 | 1.705 | ≤3 |
| 75 | C29 | 0.985 | ≤3 |
| 77 | C44 | 2.013 | ≤3 |

Pin 77 reaches C44 on the front. Pin 75 uses a local supply via at (119.15, 111.10) in KiCad absolute coordinates to reach rear C29. The 10 nF parts are on the rear and include through-board transitions. XY separation excludes via length and return current. Verify these loops with the actual stack and biased capacitance.

Each USB conductor measures 11.3238 mm with one via. Each CSI conductor has two vias and measures 22.8388–22.8750 mm. The crystal signals stay on the front. These lengths exclude barrels and package paths. CSI D0 uses In3 and D1 and clock use In2. Check propagation delay, adjacent via voids and the measured worst 3.10 mm CSI signal-to-ground via distance. No manufacturer dielectric construction is assigned yet. USB 90 Ω and CSI 100 Ω remain targets. H2 had two main regulator switch vias. H2.2 removes both. The core regulator switch node stays on the front.

## H2.2 power and high-speed routing

Board SHA-256 `297a96b9b49b2aed096d923cc5d05ec1b55c4aa9b51982c1fb1a6c45343ff7e9`. The schematic, schedule, sensor locations and six capacitor measurements above carry through. The PCB remains on engineering hold.

| Check | H2 | H2.2 |
|---|---:|---:|
| U1 pin 26 narrowest copper | 0.127 mm | 0.200 mm |
| Main switch planar length | 6.4915 mm, two vias | 2.6259 mm, rear only |
| Core switch planar length | 2.6759 mm | 2.6759 mm, front only |
| Maximum CSI signal via to nearest ground via | 3.097 mm | 2.172 mm |
| Maximum spread across six CSI tracks | 0.03621 mm | 0.03621 mm |

U3 and L2 are rotated. C1 connects directly to [TLV62569 DBV](https://www.ti.com/lit/ds/symlink/tlv62569.pdf) VIN pin 4 over 1.8125 mm of 0.55 mm copper. The narrow 0.22 mm branch feeds enable pin 1. The return uses a direct rear connection and local stitching. Nearest ground via distances are 0.9175 mm at U3 pin 2 and 0.700 mm at C1 pin 2. Verify ripple and step load response at the pins. The switch trace length alone does not establish the input loop inductance.

Core copper at 0.508 mm totals 48.24 of 74.91 mm drawn across branches. About 26.67 mm remains narrower, including 2.95 mm at 0.20 mm. The 1.8 V net retains 0.94 mm at 0.20 mm. Extract branch currents and ground drop under simultaneous loads before accepting either rail.

### Candidate construction and limits

Use [JLC06161H-2116A](https://jlcpcb.com/impedance) for analysis only. No approved stack is embedded. Model outer copper at 35 µm over 116.4 µm dielectric and inner copper at 15.2 µm with 130 µm to adjacent ground. The alternative 3313 construction places those inner signals 550 µm from ground. Confirm the actual stack and [Espressif routing requirements](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32p4/pcb-layout-design-esp32p4.html) before release.

Run `python3 -B hand_sections.py` with NumPy and SciPy. The symmetric odd-mode calculation uses a 5 µm base mesh, assumed dielectric constant 4.2 and 12 µm cover above copper with dielectric constant 3.5. Sensitivity combines width ±5 µm at fixed pitch, adjacent dielectric thickness ∓5% and dielectric constant ±0.2. These scenarios are assumptions. They omit bends, width transitions, actual neighboring copper, drilling and connectors.

| Representative section | Width / pitch µm | Nominal Ω | Sensitivity Ω |
|---|---:|---:|---:|
| USB outer | 160 / 350 | 91.87 | 86.99–96.89 |
| CSI inner | 105 / 255 | 99.59 | 93.90–105.65 |
| CSI inner | 105 / 262 | 100.60 | 94.87–106.71 |
| CSI separated inner | 165 / 1200 | 101.48 | 95.42–107.86 |
| CSI example outer escape | 125 / 350 | 104.38 | 98.84–110.08 |

The example escape reaches beyond 110 Ω. Obtain an actual transition model and fabricator tolerances. Check 0.40 mm pads with 0.20 mm drills and 0.10 mm nominal annular rings for registration margin. The saved-fill screen samples centers and both edges at ≤10 µm intervals. It reports voids within 0.45 mm of each conductor's own via separately. No other void samples were found. Verify the transitions, reference current and channel on the finished stack.

Run from this directory with KiCad CLI on PATH and a fresh evidence directory. The check covers ERC, saved and refilled DRC with schematic parity, component schedule correspondence, signal lengths, via counts, ground layer assignments and capacitor proximity. It does not qualify the board electrically.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 -B verify_hand.py hand_H2_2 "$HOME/.codex/artifacts/armothy-v2/hand-H22-$(date +%Y%m%d-%H%M%S)"
```
