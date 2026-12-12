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

Board SHA-256 `ea0c2428961fee3b453c2c662c5377fc622b0cfbd4aec956b78015bb86029ea5`. The schematic, schedule, sensor locations and six capacitor measurements above carry through. The PCB remains on engineering hold.

| Check | H2 | H2.2 |
|---|---:|---:|
| U1 pin 26 narrowest copper | 0.127 mm | 0.200 mm |
| Main switch planar length | 6.4915 mm, two vias | 2.6259 mm, rear only |
| Core switch planar length | 2.6759 mm | 2.6759 mm, front only |
| Maximum CSI signal via to nearest ground via | 3.097 mm | 1.600 mm |
| Maximum spread across six CSI tracks | 0.03621 mm | 0.03621 mm |

U3 and L2 are rotated. C1 connects directly to [TLV62569 DBV](https://www.ti.com/lit/ds/symlink/tlv62569.pdf) VIN pin 4 over 1.8125 mm of 0.55 mm copper. The narrow 0.22 mm branch feeds enable pin 1. The return uses a direct rear connection and local stitching. Nearest ground via distances are 0.9175 mm at U3 pin 2 and 0.700 mm at C1 pin 2. Verify ripple and step load response at the pins. The switch trace length alone does not establish the input loop inductance.

### H2.2 in-place power changes

Use the hash above for this revision. The earlier H2.2 at commit a69bd8b began with hash 297a96b9. The 437 pad records are unchanged. Two 0.85 mm back-layer feeds supply opposite sides of the processor from L1. The old narrow section beside CLK_CENTER was removed. Total core copper across all branches rose from 74.91 to 113.71 mm. The regression test now requires both rear feeds and checks every narrow section against the four U1 pins. The former total-length bound described a single feed.

| Routed copper | Earlier H2.2 | Current H2.2 |
|---|---:|---:|
| Core length below 0.508 mm | 26.669 mm | 3.282 mm, confined to the four U1 exits |
| 1.8 V length below 0.254 mm | 0.941 mm | 0 mm |
| 3.3 V length below 0.254 mm | 17.718 mm | 0 mm, minimum 0.254 mm |

The 3.3 V network includes a 1.35 mm rear trunk and additional vias at the regulator output. Reworked the U1.51 exit, U1.77 bend, U1.96 branch and U6/U7 supply approaches. Compared with 5f6dc12 this removes 6.748 mm of sub-0.254 mm routing. The revised stack model gives 43.83 mV at U7. The [Espressif layout guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32p4/pcb-layout-design-esp32p4.html) calls for 20 mil on VDD_LDO and VDD_DCDCC. The local exits still need review. Do not infer current capacity from total copper length.

The pin 26 revision widens portions of In2 from 0.508 mm to 0.95 and 1.31 mm. C20 now has a 0.60 mm supply branch and a 0.48 mm return to the ground via at (113.65, 117.70) mm. The exposed pad link is 0.48 mm. The rear feed from C23 toward pin 91 is 0.90 mm. This preserves the local QFN exits. The comparison below uses the earlier a69bd8b baseline. For the immediate before/after comparison see [pin 26 verification](HAND_QUALIFICATION.md).

### Copper drop calculation

The table gives modeled forward voltage loss at 20 °C in millivolts. Both boards use identical illustrative pin currents. These are stress scenarios, with no claim that measured peak loads match them.

| Load | Earlier | Current |
|---|---:|---:|
| Core pin 26 | 66.95 | 19.37 |
| Core pin 54 | 26.18 | 4.52 |
| Core pin 76 | 49.52 | 19.17 |
| Core pin 91 | 59.83 | 15.58 |
| 1.8 V worst modeled load | 17.13 | 7.12 |
| 3.3 V worst modeled load | 202.87 | 43.83 |
| 3.3 V pin 75 | 120.89 | 26.07 |
| 3.3 V pin 77 | 120.84 | 25.99 |

The finite difference model uses 30 µm cells for the positive conductors. The return model uses 40 µm traces and 200 µm plane cells. It includes both saved ground pours. U1 exposed pad potential relative to U3 ground is 3.40 mV before and 3.40 mV after. With U2 ground at 0.612 mV, the current worst core loop estimate is 22.16 mV. This precision is for reproducibility only.

Assumptions include 1 A divided evenly among core pins, 250 mA on 1.8 V and 1.675 A on 3.3 V. See hand_dc.py for individual currents and return assignments. Model limitations include rectangular pad envelopes, discrete contact points, solid via lands, 20 µm assumed barrel plating, a 0.20 mm through-hole proxy, fixed copper temperature and ideal converter output contacts. The calculation omits harness, switching transients, package impedance, capacitor bias and regulator dynamics. Measure actual loads, feedback point error, hot rail drop and transient response before release.

### Construction and transition assessment

Use the [JLC06161H-2116A published stack](https://jlcpcb.com/impedance) for analysis. Fabricator approval and a confirmed native stack remain open. Outer copper is 35 µm over 116.4 µm prepreg. Inner copper is 15.2 µm with 130 µm core to the nearest reference. The middle gap is 932.8 µm. The copper and dielectric sum is 1.5564 mm before mask. DC and via models use this sum instead of the 1.6 mm nominal finished thickness. See [H2.2 qualification](HAND_QUALIFICATION.md). Model dielectric constants are 4.16 for 2116, 4.6 for core and 3.8 for mask. Mask above trace is 15.24 µm and between traces is 30.48 µm.

| Representative section | Width / pitch µm | Nominal Ω | Sensitivity Ω |
|---|---:|---:|---:|
| USB outer trunk | 170 / 350 | 90.27 | 85.39–95.30 |
| USB rear fanout | 210 / 1000 | 92.47 | 86.98–98.16 |
| CSI processor | 140 / 350 | 100.55 | 95.12–106.13 |
| CSI processor fanout | 150 / 450 | 102.56 | 96.86–108.44 |
| CSI camera | 150 / 400 | 100.31 | 94.82–105.97 |
| CSI inner | 105 / 255 | 97.07 | 91.60–102.85 |
| CSI inner | 105 / 262 | 98.05 | 92.52–103.87 |
| CSI separated inner | 165 / 1200 | 98.17 | 92.42–104.19 |

hand_sections.py applies width ±5 µm at fixed pitch, adjacent dielectric thickness ∓5% and dielectric constant ±0.2. These assumed corners are not supplier tolerances. The odd-mode cross sections exclude neighboring conductors, bends, via fields and connectors. The most widely separated portions and asymmetric breakouts need full channel extraction.

Saved-fill sampling covers centers and both edges at ≤10 µm increments. It reports voids within 0.45 mm of each conductor's own via separately. No other void samples were found. USB changes reference planes with 0.70 mm nearest ground spacing. CSI CK and D1 use In2 with In1 reference on both sides of the transition. D0 changes reference from In1 to In4 and has a maximum nearest ground distance of 1.400 mm. The largest CSI distance is 1.600 mm on CK_P. A new ground via at (116.850, 121.201) mm supports the processor breakout. CK_N moved 0.180 mm toward U1 with length compensation on In2. Verify this asymmetric bend and the new via field separately from the uniform sections. The nominal unused through-via lengths from the inner signal layers to the rear copper center are approximately 1.235 mm on CK/D1 and 0.29 mm on D0. Check these stubs and return inductance with a three-dimensional model or measured channel. Verify the 0.10 mm minimum nominal annular ring with the manufacturer.

### Reproduction

Use KiCad Python for hand_extract.py with the board path and a new external JSON output path. With NumPy and SciPy installed, run hand_dc.py with that JSON and 0.03 for forward loss, then 0.04 loaded for the return solution. Run hand_sections.py for the impedance sweep. Save raw outputs under the authorized external artifact directory.

Run from this directory with KiCad CLI on PATH and a fresh evidence directory. The check covers ERC, saved and refilled DRC with schematic parity, component schedule correspondence, signal lengths, via counts, ground layer assignments and capacitor proximity. It does not qualify the board electrically.

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 -B verify_hand.py hand_H2_2 "$HOME/.codex/artifacts/armothy-v2/hand-H22-$(date +%Y%m%d-%H%M%S)"
```
