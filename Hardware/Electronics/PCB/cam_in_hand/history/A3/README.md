# Archived A3 reference only

Do not source or export from this directory. [Current revision](../../README.md)

## A3 vertical IR reference

**Hold fabrication.** Open cam_in_hand.kicad_pro with both local library tables present. Turn on F.Fab for the lens crosshairs and F.CrtYd for the complete flex and lens envelopes. The red A3 notes supersede the historic A0 headings and section 04 in the schematic. Fit SC0893 standard lenses at 42 mm spacing. [Populated assembly](Armothy_A3_assembly.step) and [model sources and checksums](Models.csv) accompany the board. [Optical placement](Optics.svg) and [sourcing list](BOM.csv) belong to this revision.

## Optical datums

Component view in mm, measured right and down from the top left of the 72 × 36 board. The KiCad drawing origin for that corner is (100, 80).

| Part | Footprint center | Nominal optical center | Function |
|---|---|---|---|
| J102 | 13.70, 7.30 | 15, 18 | left visible |
| U40 | 35.9, 4.9 | RX 36, 6.60 and TX 36, 2.60 | active 940 nm ranging |
| U30 | 36, 18 | 36, 18 | passive thermal |
| J202 | 55.70, 7.30 | 57, 18 | right visible |

The [normal-field flex drawing](https://pip-assets.raspberrypi.com/categories/1207-design-files/documents/RP-009993-DS-1-camera-module-3-sensor-assembly-noir-normalfov-datasheet.pdf) used as a dimensional reference gives 1.3 and 10.7 mm reference offsets. With both flexes extending down, lens center is socket center plus (1.3, 10.7). Align each 10.8 ±0.15 mm body to its corner marks using a fixture. Do not rely on the flex to locate the lens. Support the module backs on equal insulating surfaces, clear of exposed copper. Confirm socket stack height, bend, adhesive thickness, lens travel and clear apertures on actual assemblies. Keep the U30 tab toward the upper edge. Keep all three axes normal to the board. Four Ø4.3 holes on 63.4 × 26 centers provide symmetric support. Use coplanar seats and isolate cable loads from the optical plane. Check fastener head clearance and board bow after tightening.

## 200 mm grasp plane

The center target is on the normal through (36,18). The two eyes see it at ±5.99° off axis. For parallel rectified cameras aim for matched focus on that target, about 201.1 mm slant range. Calibrate several matched focus settings for the required ranges. Switch together and reject frames during settling. The PCB locates the bodies. Lens position, principal point and actual field after cropping must be measured.

Using nominal 66° × 41° cameras, stereo overlap width is 2Z tan(33°) minus baseline. The [thermal array](https://media.melexis.com/-/media/files/documents/datasheets/mlx90640-datasheet-melexis.pdf?rev=639294097830000000) covers 55° × 35°. At equal optical plane heights and Z = 200 mm, stereo shares 217.76 × 149.55 mm and thermal spans 208.23 × 126.12 mm. A 42 mm baseline leaves 4.77 mm per side. A 48 mm baseline leaves 1.77 mm. The chosen margin trades some disparity for coverage. Below about 163 mm the nominal thermal width exceeds the shared image width. Even at 200 mm, an angular misalignment of 1.36° can consume the lateral margin. Check the assembled fields at the required focus and resolution.

At 1280 pixels across the full 66° field, f ≈ 986 pixels and center disparity ≈ 207 pixels. Allow at least this search range plus near-object margin. A hypothetical 0.25 pixel error contributes about 0.24 mm in depth. A 0.1 mm baseline error alone contributes 0.48 mm without calibration. Thermal sampling averages 6.5 × 5.3 mm per cell at 200 mm. These are geometry estimates. Validate with held-out visible and heated targets at the center and edges after warm-up. Measure baseline, rotation and thermal parallax per assembly. Independent clocks and rolling shutters limit moving capture. The separate emitter is part of U40.

## Dynamic operation and overlap

[ST DS13754](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf) figures 5, 21, 24 and 28 define the active circuit, apertures, exclusion cones and solder lands. The 45° × 45° detection region is smaller than the 65° diagonal specification suggests. Intersect the two rectified camera fields, thermal and active IR rectangles at each Z. Use the offsets in the table. For each axis take the smallest upper edge minus the largest lower edge, with half size Z tan(half angle). Dimensions below assume common entrance plane height, no crop, flat targets and parallel axes.

| Z mm | Shared by all four, mm | Stereo disparity at 1280 px | Depth term for 0.25 px, mm |
|---:|---:|---:|---:|
|100|83 × 62|414|0.06|
|150|124 × 95|276|0.14|
|200|166 × 126|207|0.24|
|300|249 × 189|138|0.54|
|500|414 × 315|83|1.51|
|1000|828 × 631|41|6.04|

These are test distances, not a qualified operating range. The thermal can stands higher than U40. The 90° rotation puts ST’s 55.5° exclusion angle along board Y. With a conservative 1 mm apex height and a thermal rim at Z = 11.5, nominal margin is 18 − 6.6 − 4.65 − 10.5 tan(27.75°) = 1.23 mm. The tab is below that apex. Confirm worst-case stack height and cover scattering. The IR field and cameras do not have identical viewpoints. Project each calibrated zone onto the stereo surface at its current range and reject occlusions. Use an asymmetric warm target to establish row and column orientations.

1. The legacy A3 links require separate camera hosts or ports. A3 uses [IR-cut cameras](https://www.raspberrypi.com/products/camera-module-3-sensor-assembly/) to reduce 940 nm contamination. Test residual response with U40 alternating on and off. J40 pin 1 is the pulled-up U40 INT signal, pin 2 ground. Confirm a free 3.3 V host input before connecting. GPIO21 is reserved for an optional external stop. Poll status on J30 if no input is available.
2. U40 uses 7-bit 0x29. U30 uses 0x33. Start with 400 kHz on J30, a dedicated regulated 3.3 V feed and common ground. Budget at least 150 mA peak for U40 alone from ST table 14 and peak notes. Add U30, line losses and margin before sizing the feed. Check effective bus pull-ups and concurrent load from the arm. No camera rail powers either range or heat sensing.
3. [ST UM2884](https://www.st.com/resource/en/user_manual/um2884-a-guide-to-using-the-vl53l5cx-multizone-timeofflight-ranging-sensor-with-a-wide-field-of-view-ultra-lite-driver-uld-stmicroelectronics.pdf) supports 4 × 4 up to 60 Hz for motion or 8 × 8 up to 15 Hz for detail. Read range, return rate and target status. Reduce output fields to stay inside the shared bus budget. At 400 kHz the theoretical ceiling is 44.4 kB/s before addressing, status and contention. Example budget for 16 thermal subpages/s at 1664 bytes each leaves less than 17.9 kB/s for all other devices, about 297 bytes per 60 Hz sample. Measure actual payload and latency. Reduce thermal rate first if needed.
4. Timestamp J40 and estimate integration midpoint using measured delay. Associate each thermal subpage with its own timestamp and transform all observations using the arm pose at capture time. The ready edge cannot trigger simultaneous exposures. At 100 mm/s, 10 ms misalignment produces 1 mm translation. A 1 ms stereo skew along the baseline can bias depth by about 0.48 mm at 200 mm. Reject stale combinations and test both translation and rotation. Thermal and ToF cannot replace subpixel depth precision. Do not average a coarse zone across a depth edge.
5. Check for thermal drift from U40 through the shared copper planes. Compare a stable target after warm-up with active ranging idle, at 15 Hz and at 60 Hz. B4 connects to ground by two adjacent vias. Verify heat flow against [AN5657](https://www.st.com/resource/en/application_note/an5657-pcb-thermal-guidelines-for-the-vl53l5cx-timeofflight-ranging-sensor-with-multiobject-detection-stmicroelectronics.pdf). Preserve ST's optical package and remove its protective liner per the datasheet.

## A3 model and routing checks

The [BOM](BOM.csv) identifies 72 populated positions plus two mated SC0893 lens flexes. Exclude the four mounting holes. Six locally drawn dimensional STEP models supplement KiCad 10 library parts. The camera model uses standard optics and the flex reference above with an assumed 0.6 mm support. DF37NC uses an 8.22 mm housing envelope from the Hirose series drawing. Molex 2005280150 uses the fabrication outline and assumed 1.9 mm actuator height. The [oscillator](https://www.ecsxtal.com/store/pdf/ECS-2520MV.pdf) uses a 2.5 × 2 × 0.8 body. U30 uses Melexis figure 36 with 0.25 mm seating allowance and untrimmed leads. Check the BAB variant against the drawing. U40 uses ST figures 21 and 28. The model colors identify receive and transmit apertures. Verify actual package and flex geometry before manufacture.

KiCad 10 reported zero ERC violations, zero PCB DRC violations and zero opens after rotation. Full schematic parity reported 64 description, 12 datasheet and four mounting-hole attribute warnings. The assembly reopened with 368 solids. No intersection above 0.00001 mm³ was found between modeled parts. The optical area was explicitly rerouted after the original Freerouting pass. The following lengths apply only to the obsolete A3 camera links.

| Pair | Negative / positive centerline mm |
|---|---|
| L D0 | 22.6745 / 22.6745 |
| L D1 | 23.4201 / 23.4201 |
| L CK | 26.1290 / 26.0296 |
| R D0 | 25.9882 / 25.9882 |
| R D1 | 25.2426 / 25.2426 |
| R CK | 23.1053 / 23.0059 |

Two vias per conductor. These lengths exclude connectors, barrels and cables. Confirm the actual 0.15 mm trace and nominal 0.31 mm edge spacing on the paired runs against the fabricator's four-layer dielectric and copper stack for 100 Ω differential ±10%. Resolve the breakout discontinuities, return paths, via tenting under optics and lane-to-clock skew with the selected stack and cable.
