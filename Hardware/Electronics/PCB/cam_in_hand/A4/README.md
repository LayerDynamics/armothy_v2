# Armothy A4 • wrist camera assembly

**Engineering prototype. Hold fabrication and purchases.** Use [the KiCad project](Armothy_A4.kicad_pro), [circuit](Armothy_A4.kicad_sch), [board](Armothy_A4.kicad_pcb), [mechanical assembly](Armothy_A4_assembly.step) and [component schedule](BOM.csv) together. Keep the local libraries and library tables alongside the project. The parent directory contains a different A3 circuit.

## Optical datums

The component side faces the scene. Measure X right and Y down in millimetres from the top left. Use (36, 12.3) as the stereo midpoint, with nominal parallel axes normal to the board. The grasp point lies 200 mm forward of the lens plane. The board midpoint is 5.7 mm below the stereo midpoint.

| Feature | X | Y | Role |
|---|---:|---:|---|
| J3 left lens | 15 | 12.3 | Global shutter, 8-bit parallel capture |
| J4 right lens | 57 | 12.3 | Global shutter, two-lane CSI-2 |
| U40 transmit | 36 | 2.6 | Active near-IR illumination for ranging |
| U40 receive | 36 | 6.6 | Multi-zone time of flight |
| U30 optical axis | 36 | 18 | Passive thermal array |
| J3 and J4 socket centres | 15 and 57 | 20.3 | Matched folded camera assemblies |

The [KLT module drawing](https://kailaptech.net/KLT/EN/PDF/KLT-E4MPF-OV9281%20V8.0%201MP%20OmniVision%20OV9281%20Global%20Shutter%20MIPI%20and%20DVP%20Interface%20Fixed%20Focus%20Camera%20Module.pdf) is the basis for the OV9281 assemblies. Each J3/J4 STEP includes one socket and the mated camera envelope. Use a supported lens seat to establish the 42 mm baseline. The socket spacing alone cannot constrain flexible lenses. The 1.5 mm fold radius, mated height, orientation, real focus range, lens tolerance and gripper clearance require confirmation. The modeled front lens tops stand 16.24 mm above the PCB. Confirm the [DF30 socket lifecycle](https://www.hirose.com/product/p/CL0684-1111-0-82) before locking the flex procurement. Confirm U40 orientation against [ST’s drawing](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf). Keep separate clear apertures for ToF transmit and return. The thermal sensor requires its own long-wave IR optical path.

## Capture and power

1. Y2 distributes 24 MHz through R15 and R16. J3 pin 1 drives VSYNC through R17 to FRAME, U1 pin 55 and TP5. R18 carries FRAME to J4 pin 1 as FSIN. TP4 is a separate TRIG probe. Configure the two SID straps as different SCCB addresses. Verify the left output and right input configuration before enabling the link.
2. U1 is the wrist [ESP32-P4NRW32X](https://documentation.espressif.com/esp32-p4_datasheet_en.pdf). U4 holds boot firmware. The design assigns DVP and CSI to [separate capture interfaces](https://docs.espressif.com/projects/esp-idf/en/latest/esp32p4/api-reference/peripherals/camera_driver.html). Confirm simultaneous operation and identical exposure windows on a pulsed moving target. Pair by exposure time and sequence number. Record timestamps and validity flags separately for the MLX90640 subpages and VL53L5CX zones. Calibrate both to the rectified stereo coordinates and robot pose at several depths. Mask the jaws through full travel.
3. J1 connects to [VIS-A J38](../../armothy_carrier_vision/USB_HARNESS.md). Pins 1–5 carry VBUS sense, D−, D+, return and shield. J2 pin 1 requires a separate regulated 5 V supply and pin 2 is ground. Check return continuity, inrush, rail sequence, brownout, boot straps, backfeed and [P4 reference power requirements](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32p4/schematic-checklist-esp32p4.html) before applying power. Verify the wrist load with both imagers, ranging and USB active. Measure U30 drift due to U1 and regulator heating.
4. Target 640 × 480 × 8 bits × 2 × 30 frames/s as an initial transport test, giving 147.456 Mbit/s before overhead. Full 1280 × 800 at the same rate requires 491.52 Mbit/s before overhead. USB 2.0 high-speed cannot deliver that raw mode.

## Routing and assembly limits

The six-layer provisional layout uses In1 for ground and In2 for 3.3 V, core and 1.8 V distribution plus local CSI ground. F.Cu, In3, In4 and B.Cu carry routes. In4 also has a ground pour interrupted by signal tracks. USB runs on the front. Each CSI conductor uses two through vias and runs across In3. The minimum configured track and gap are 0.10 mm. Vias are 0.40 mm with a 0.20 mm bore. Confirm annular ring, drill registration, solder-mask webs and via tenting with a fabricator. Inspect the nine exposed-pad land sections of U1 and stencil coverage. Verify register and ribbon clearance with the assembled camera supplier.

Equal drawn lengths alone cannot qualify propagation delay. Model 90 Ω USB and 100 Ω CSI differential impedance using a chosen dielectric stack, via discontinuities, return paths and the actual cable. Check the CSI reference to the local In2 ground region, decoupling, DVP clock timing, switch-current loops, flash timing and crystal startup. Verify USB enumeration, eye quality and sustained simultaneous streaming with the motors running before release.

## Review status

The routed version contains 77 front and 38 rear footprints. Seven test pads and four M4 mounting holes are board features. The 104 remaining footprints each link to a STEP model. Some component bodies are engineering envelopes. In the PCB editor, press Alt+3 for the camera assemblies.

| Copper measurement | First routing | Revised |
|---|---:|---:|
| Summed trace length, excluding vias | 1925.84 mm | 1846.89 mm |
| Vias | 283 | 270 |
| Front segments | 942 | 777 |
| Input supply routing | 29.59 mm | 9.99 mm |
| Main and core switch nets | 3.36 / 3.52 mm | 2.88 / 2.68 mm |
| Core feedback | 21.91 mm | 9.24 mm |
| USB D− / D+ | 9.535 / 11.533 mm | 13.005 / 13.005 mm |
| CSI clock − / + | 25.874 / 26.250 mm | 28.670 / 28.670 mm |
| CSI data 0 − / + | 28.096 / 27.872 mm | 28.670 / 28.669 mm |
| CSI data 1 − / + | 27.309 / 26.894 mm | 28.670 / 28.670 mm |

## Electrical and mechanical verification

KiCad 10 reports zero DRC violations, unconnected pads and footprint differences. All five formerly ignored PCB rules and four schematic rules are enabled as errors, with no exclusions. The Y2 library name matches the oscillator filter. This holds for the saved fills and a fresh refill. Schematic ERC reports zero errors and warnings. Recheck from this directory with the project's configured rules.

```sh
set -e
mkdir -p "$HOME/.codex/artifacts/armothy-v2"
out=$(mktemp -d "$HOME/.codex/artifacts/armothy-v2/A4-check.XXXXXXXX")
echo "$out"
kicad-cli pcb drc --severity-all --all-track-errors --schematic-parity --refill-zones --exit-code-violations -o "$out/board.rpt" Armothy_A4.kicad_pcb
kicad-cli sch erc --severity-all --exit-code-violations -o "$out/schematic.erc" Armothy_A4.kicad_sch
```

KiCad transferred 99 descriptions, 16 datasheets and four mounting-hole BOM settings from the schematic. TP1–TP7, U3 and U40 were refreshed from their footprint libraries. All 1,256 segments, 269 vias, three zones and 115 placement and pad-net records were preserved across that sync. Subsequent routing brought the totals to 1,274 segments, 270 vias and 12 zones. The source schematic includes the board features in its schedule. Exclude H1–H4 and TP1–TP7 from procurement and placement exports. Only 104 positions need components. Each J3/J4 station also needs one separately purchased camera.

### Stack and returns

Use [JLC06161H-3313](https://jlcpcb.com/impedance) as a candidate for quotation. The published 1.6 mm construction uses 35 µm external and 15.2 µm internal copper. Dielectric intervals from front to back are 99.4 / 550 / 108.8 / 550 / 99.4 µm. KiCad now stores these intervals. Including two assumed 10 µm masks, the modeled thickness is 1.5584 mm. Confirm finished thickness and material properties before mechanical release. No fabricator has signed off the board.

A 2D electrostatic finite-difference screen used rectangular copper, no mask, relative permittivity 4.0–4.4 and 3 and 5 µm grids. It estimated differential impedance from twice the odd-mode impedance using vacuum and dielectric capacitances. The 0.16 mm USB traces at 0.14 mm gap gave 87.6–91.3 Ω. The 0.10 mm close CSI clock section at 0.137 mm gap gave 93.7–98.3 Ω. Representative 0.12 mm CSI sections at 0.18–0.33 mm gaps gave 91–104 Ω. At relative permittivity 4.5 the closest D1 section at 0.12 mm width originally estimated 89.75–89.90 Ω. The revised D1 pair uses 0.11 mm on ten In3 segments per conductor, preserving centerlines and increasing its minimum gap to about 0.183 mm. The 5 µm model at 0.184 mm gap gives 93.81 Ω at 4.5 and 99.50 Ω at 4.0. Treat the remaining 0.12 mm data sections at 0.18 mm gap as marginal at 4.5 (90.41–90.64 Ω). These uniform sections assume uninterrupted references and omit etch, mask, tuning bends, antipads, flexes and launches. Require a fabricator solution for 90 Ω USB and 100 Ω CSI on the actual stack.

The six CSI conductors span 28.669399–28.669980 mm. The clock and both data pair means are within 0.00004 mm of one another. This meets the [Espressif length guidance](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32p4/pcb-layout-design-esp32p4.html#mipi) on PCB centerlines. Flex, package, via delay and coupling still affect electrical timing.

Both wrist USB trace widths project onto In1 ground. [VIS-A](../../armothy_carrier_vision/USB_HARNESS.md) has a dedicated return under both USB traces. In3 CSI now references a local 135.14 mm² In2 ground region. All six tracks project onto ground outside 0.40 mm radii at their transition centers. The unreferenced In3 centerline totals are 0.701–0.789 mm per conductor within those radii. In4 still contains routed signals and supply copper. Nearest ground vias are 0.57–0.89 mm away at J4 and 0.56–2.22 mm away at U1. Check the transition fields, especially D1+, and the secondary plane cuts in the final stack.

### Processor power

Supplementary copper connects L1 and the core vias on F.Cu, In3, In2 and In4. An inward offset of connected fill and traces gives main core distribution widths of 0.514 mm on In3, 0.535 mm on In2 and 0.521 mm on In4. The 1.8 V distribution measures 0.330 mm on In2 and 0.680 mm on the back. These planar widths exclude drill holes, via barrels and local escapes down to 0.10 mm. Verify current density and ripple at the pin escapes.

A DC mesh at 22 µm pitch compared supply copper before and after the changes. With 250 mA at each of U1 pins 26, 54, 76 and 91, worst core drop decreased from 101.7 to 13.6 mV. With 20 mA each at U1 pins 21 and 62, J3 pin 7 and J4 pins 7 and 18, worst 1.8 V drop decreased from 19.0 to 6.7 mV. Assumptions include 35/15.2 µm outer/inner copper, 20 µm assumed barrel plating, 0.20 mm drills, nominal room temperature copper and ideal point sources at L1.2 and U5.5. These are sensitivity cases. Check actual currents, return drop, transient response and loaded voltage at every supply pin during simultaneous capture.

### Clock and synchronization

XTAL_N and XTAL_P now use only F.Cu with zero vias and continuous In1 ground under their centerlines. Their summed trace lengths including load capacitor branches are 9.639 and 11.776 mm respectively. PCLK and RST_L have moved out from under Y1. Supply copper still passes underneath. Check crystal load, startup and frequency against the [candidate crystal](https://media.digikey.com/pdf/Data%20Sheets/NextGen%20Components%20PDFs/XF40M00000S408.pdf) and actual parasitics.

FRAME spans 80.469 mm of branched copper and four vias. An ngspice sensitivity study approximated the network with lossless lines at 6 ps/mm, a 1.8 V source, R17 at 33 Ω, R18 at 22 Ω and 1 pF at TP5. The 24 cases swept 0.35/1.5/4 ns rise time, 15/45 Ω driver, 45/70 Ω line and 3/10 pF loads. Maximum modeled separation of the rising 0.9 V crossings at U1 and J4 was 0.436 ns. Peak J4 voltage reached 1.98 V. This simplified model excludes flexes, via parasitics, input clamps and actual sensor timing. Check overshoot, threshold recrossings, pulse widths and margins with both flexes installed.

Follow the [Espressif concurrent capture discussion](https://github.com/espressif/esp-idf/issues/18937). First capture both sensors to independent raw buffers without USB or JPEG. Check frame counters, corruption and drops. Then enable USB, thermal and ranging loads. Sweep a pulsed light through the exposure interval to determine actual exposure overlap and fixed frame offsets. A VSYNC edge alone cannot establish this. At 200 mm and 0.5 m/s transverse motion, a 100 µs exposure offset represents 0.05 mm motion and about 0.24 mm first-order depth bias along the baseline. Replace the example speed with measured wrist motion.

### Optics and thermal drift

The nominal common pinhole rectangle at 200 mm is about 426 × 208 mm from the vendor's 99° × 55° field and 42 mm baseline. Distortion and rectification reduce usable coverage. The closest modeled camera-to-neighbor distances are 1.326 mm to R17 and R18 at the assumed 1.5 mm bend radius. Confirm minimum static radius, mated height and focus tolerance with KLT. Require a focus chart at 200 mm and check near and far working limits on each eye.

The PCB model lacks a measured wrist mounting transform. Sweep the jaw opening from 0 to 40 mm and project the jaws into both rectified eyes, ToF and thermal frames at the installed pose before relying on the overlap. U40 pad B4 connects through a 5.716 mm² front ground spreader to two adjacent ground vias outside the pad. Review heat spreading with the assembler against [ST AN5657](https://www.st.com/resource/en/application_note/an5657-pcb-thermal-guidelines-for-the-vl53l5cx-timeofflight-ranging-sensor-with-multiobject-detection-stmicroelectronics.pdf). Include U40 heating in the U30 evaluation. For thermal drift, view a stable, uniform known-temperature target filling the field, record ambient, U30 internal temperature and per-pixel errors from cold start through equilibrium, then repeat with both cameras, USB, ToF and the motors active. Compare edge and central pixels separately. No thermal correction or accuracy claim is established.

### Procurement

[BOM.csv](BOM.csv) gives linked candidates for all 87 resistor and capacitor positions. R3 and R4 now use 162 kΩ and 36 kΩ. This preserves 3.300 V nominal at 0.600 V feedback and increases divider current from 6.0 to 16.7 µA. Combining independent 1% resistor limits with the [TLV62569 feedback limits](https://www.ti.com/lit/ds/symlink/tlv62569.pdf) of 0.588–0.612 V gives 3.182–3.422 V before temperature drift, bias current, ripple and transients. Verify startup and load response, capacitor bias derating and the rail limits of every load. Also check [inductor ratings and land dimensions](https://xonstorage.blob.core.windows.net/pdf/tdk_tfm252010alm1r0mtaa_xonjuly20_12_link.pdf).

[DigiKey](https://www.digikey.com/en/products/detail/hirose-electric-co-ltd/DF30FC-24DS-0-4V-82/685417) listed the socket at USD 1.25 in singles. Hirose schedules production end for October 31, 2027. Confirm V8.0 flex sample supply, pin modes and pricing in writing. No substitute revision is approved.

[JLCPCB standard assembly](https://jlcpcb.com/help/article/pcb-assembly-price) lists USD 51.12 setup and 16.42 stencil for both sides. A planning subtotal using 404 SMT pad instances at 0.0016 and six through-hole pads at 0.0164 is USD 67.54 per lot plus 0.7448 per board. This gives USD 14.25 each at five or 7.50 each at ten. Pad count is a proxy for billed joints. Excludes boards, components, camera flexes, inspection, pre-reflow, feeding, manual setup, panelization, shipping and taxes. Obtain a vendor quote before using this as a cost commitment.
