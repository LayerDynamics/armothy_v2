# Armothy OH3 · direct-solder stereo

### Active gripper tracking study

Run `beacon_visibility.py` and `beacon_visibility.py --roll` with the repository Python. The candidate is a separate powered light ring on the moving housing, rigid relative to the tool frame and independent of jaw opening. No PCB or power allocation has been made. The assumed light centers lie at radius 45 mm, local Y −26 mm in the J7 frame. Positive cant points toward the wrist. The ring rotates with the tool. Use a fixed physical index and calibrated light identities to infer roll. Repeating identical lights alone leave a rotational ambiguity. The monochrome stream requires intensity or pattern coding. Avoid saturated points and reject uncertain identities.

The comparison camera at (275, −180, 875) mm uses a 42 mm baseline and ideal equidistant 1.4 mm optics at native pitch cropped to VGA. Each point needs clear rays through the scene including collision proxies in both eyes, 3 px edge margin, at least 4 px separation from other visible points and the assumed emission angle. At 25° cant and 60° half-angle, 16 emitters with zero phase yielded at least three visible centers at all 27 nominal open-jaw approach samples. Replacing each sample's J7 angle with −175° through +175° in 5° steps reduced that to 1725 of 1917. A 75° usable half-angle yielded 1917 of 1917 for 16 emitters and 1650 for 12. No collision or trajectory feasibility is implied by the roll sweep.

These are geometric counts. The scene lacks H2.2, ring hardware and cabling. LED angular output, reflected light, exposure, usable brightness codes, timing, identity, pose accuracy, fit and interference remain unverified. A datasheet viewing angle alone cannot establish usable angular coverage. Do not use these counts as a tracking confidence estimate.

**Engineering hold. Do not order, fabricate or energize.** Open [PCB](Armothy_Overhead.kicad_pcb), [schematic](Armothy_Overhead.kicad_sch) and [parts schedule](COMPONENTS.csv). Look for OH3 M12. The OH1 flex board, OH2 integrated optics and the machined bridge study are historical. This overhead revision leaves the hand and carrier unchanged.

## Assembly geometry

All coordinates in mm from KiCad's absolute origin, positive Y down. Both cameras face forward with A1 at upper left. CSP origin and image center differ. The body STEP is a simplified nominal package based on the [preliminary v1.1 drawing](https://w2.electrodragon.com/Chip-dat/OmniVision-dat/OV9281-dat/OV9281-DataSheet.pdf). The Antmicro sensor solid exceeds the published height range, so it is excluded.

| Eye | Package center | Nominal optical axis | 2 mm NPTH pair |
|---|---|---|---|
| U10 left, DVP | 114.7525, 92.264 | 115, 92.3 | H5 and H6 at 105 and 125, Y 92.3 |
| U11 right, CSI | 156.7525, 92.264 | 157, 92.3 | H7 and H8 at 147 and 167, Y 92.3 |

Each [CLA021-LCP](https://commonlands.com/products/m12-lens-mount-20mm-spacing-cla021) model is linked to the left hole of its pair. The holder manufacturer STEP is inverted and rotated so the 20 mm screw spacing runs along X. H5 and H7 each count once as PCB holes. OPT1 counts the two separately installed holders. Fit the holders after sensor reflow and optical inspection. No printed alignment structure or camera cable is used.

M1.7 fastener length, back-side head clearance, pilot fit, torque and focus lock require qualification. The 2 mm clearance holes do not guarantee lens alignment. Use an assembly fixture to center lenses over the active arrays before tightening, verify focus in both eyes, then lock and calibrate each pair. Measure baseline, rectification and focus again after mechanical and thermal cycling. Both H5 and H7 locate a CIL914 catalog envelope and two screw studies in addition to the CLA021 holder. The outline represents the maximum diameter of the head and a smooth M12 barrel. It omits optical surfaces, thread form and adhesive. The [CIL914](https://commonlands.com/products/200deg-minifisheye-m12-lens-cil914) is a candidate with IR cut. Evaluate distortion and common depth coverage at the real overhead height before locking lens selection. No macro lens has been qualified.

### Supplier cross-check

[JLCPCB C5182169](https://jlcpcb.com/partdetail/5842493-100_OmniPixel3_GS/C5182169) lists OV09281-H64A in CSP-64, MSL 3 and required X-ray inspection. Inventory, lifecycle, ordering suffix and assembly process remain unconfirmed. Save the [EasyEDA component record](https://easyeda.com/api/products/C5182169/components?version=6.5.22) externally and run `python3 -B compare_sensor.py /absolute/path/to/record.json`. The tested record SHA-256 was `a6d548215133399e1b596f43f18c06801aee8fe578bc331ffa01867fc0c22f1f`.

After rotating and centering the catalog array, all 128 local pad positions and diameters agreed within 0.12 µm of saved OH3. This reflects rounding in CAD data. It gives no physical placement tolerance. All 64 primary symbol names agreed. The catalog calls B5 FSIN/IVSYNC while OH3 labels it FSIN_VSYNC. C3, D4 and D6 omit additional ROI or context aliases in OH3. Confirm B5 direction and phase from the actual production configuration. The catalog comparison does not establish alternate function behavior, package origin relative to the active array, production land approval or stencil dimensions.

## Electrical qualification

U1 remains the dedicated ESP32-P4. Left B5 must supply DVP VSYNC. The routed R17 / FRAME / R18 link uses left VSYNC as right FSIN, with U1 configured for input. Verify the right exposure midpoint against the left within 100 µs under motion. Never drive the shared line against an active sensor output. The shared reference clock alone cannot establish synchronized exposures. Validate independent SCCB addressing, rail sequencing, reset, simultaneous DVP and CSI capture at 60 VGA pairs/s and USB high speed with a real pair. J2 sits on the rear with pin 1 VIN5 and pin 2 ground. J1 remains front USB.

The [Antmicro design](https://github.com/antmicro/ov9281-camera-board) is a component reference only. Recheck the exact ordered sensor, solder land and stencil geometry, current loops and via process before release. Retain all DRC and ERC diagnostics. Verify 90 Ω USB and 100 Ω CSI, continuous returns and length matching against an approved stack.

## OH3 routed checkpoint · 2026-12-12

Use Armothy_Overhead.kicad_pcb only. OH3_before_sync is a recovery copy. Exclude it from any assembly export.

Board SHA-256 `a185e4dbf86205be7a4f3a384e80c68065fd39eb34621167183bd6d59b51aa36`. KiCad 10.0.8 ERC, saved DRC and refilled DRC passed with zero warnings, errors, opens, parity issues, library mismatches, ignored categories and configured exclusions. All 130 board references match the schedule. All 149 checked sensor and support net assignments match. Six bare test points have no separate bodies. The previous 151 violations and 164 opens belong to the obsolete placement checkpoint.

### Package and assembly hold

The [manufacturer brief](https://www.ovt.com/wp-content/uploads/2024/05/OV9281-PB-v1.4-WEB.pdf) identifies OV9281-H64A. The [preliminary data sheet](https://w2.electrodragon.com/Chip-dat/OmniVision-dat/OV9281-dat/OV9281-DataSheet.pdf) identifies OV09281-H64A. Reconcile ordering code, die revision and current production documents before release. Section 9 gives 0.64 × 0.50 mm ball pitch and 0.22–0.28 mm balls. Ball diameter alone does not establish the land.

Both 64-site arrays use provisional 0.20 mm circular copper per the [Antmicro component reference](https://github.com/antmicro/hardware-components/blob/2efa39671a166337538e6bef02a3d69a87babb95/kicad-footprints/ov9281/OV9281.kicad_mod). A 0.10 mm escape with 0.10 mm clearance per side consumes the full 0.30 mm channel. Obtain fabricator etch and registration limits and assembler approval for mask, paste volume, stencil apertures, finish, inspection and underfill. The reference library's positive paste margin has not been adopted. Verify actual paste deposition and X-ray joint quality. Avoid contamination of the sensor cover glass.

Section 9.2 provides preliminary lead-free guidance. Ramp to 150 °C at at most 3 °C/s, soak 150–200 °C for 90–150 s, ramp from 217 °C at at most 3 °C/s, keep time above 217 °C within 30–120 s and peak at 240–245 °C for at most 30 s. Limit total time to peak to eight minutes. Cool to 217 °C at at most 3 °C/s and then at most 2 °C/s. Limit to three reflows. The data sheet recommends nitrogen or oxygen below 500 ppm and recommends underfill. Reconcile the separate 10 s peak solder dwell rating before programming an oven. Measure on the populated assembly. Mount optics after reflow.

### Sensor plot audit

With KiCad CLI on PATH, run `python3 -B audit_sensor_plot.py "$OUT"` with a new absolute evidence directory outside the checkout. The audit exports three local engineering layers. It checks the nominal sensor flashes and selected X2 net labels. It does not verify actual electrical continuity, plating, the final processed CAM image or registration tolerances.

The 128 copper, mask and paste flashes per respective layer measured Ø0.20, Ø0.30 and Ø0.20 mm, respectively. The nominal mask expansion is 50 µm per side. The [Indium circular aperture calculation](https://www.indium.com/blog/stencil-printing-for-smt-assembly-success-part-2-print-metrics/) gives D/(4t). The current paste plot gives 0.500 at 100 µm foil and 0.667 at 75 µm. A 0.66 screening threshold implies at most 75.76 µm nominal foil with this opening. This leaves little tolerance even at 75 µm. Obtain assembler approval for local stencil thickness, wall finish, paste type, transfer efficiency and deposited volume across both CSPs and the other top-side components. Do not apply a board-wide thickness change from this calculation alone.

### Copper and synchronization

A dedicated In2 camera DV1V2 area feeds both breakouts. The revised In2 GND area references the In3 CSI routes. The original HP_CORE, switch nodes, feedback, flash, PSRAM, PHY_2V5, CSI_REF, USB and crystal track and via geometries were compared by net, UUID, endpoints, layer and width. Plane redistribution still requires voltage-drop, transient and power sequencing tests.

| Pair | Negative mm | Positive mm | Absolute skew mm | Vias per conductor |
|---|---:|---:|---:|---:|
| CSI D0 | 33.46356 | 33.47777 | 0.01421 | 2 |
| CSI CK | 33.44994 | 33.45004 | 0.00010 | 2 |
| CSI D1 | 33.51945 | 33.52106 | 0.00161 | 2 |
| USB | 13.00527 | 13.00497 | 0.00030 | 0 |

Lengths exclude vertical barrels and package delays. CSI uses 0.10–0.11 mm copper and In3 trunks. Check the [Espressif layout recommendations](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32p4/pcb-layout-design-esp32p4.html) including spacing, clock shielding and transition stitching. A 25 µm maximum step scan of trace center and edges found no missing adjacent filled ground outside a 0.40 mm radius around each conductor's own vias. This does not test high frequency current paths, neighboring copper or via impedance. The 2D trial model at nominal Dk 4.5 gives about 100.2 Ω for 110 µm conductor and 305 µm edge gap on In3, but about 84.1 Ω at 110 µm gap. These are uniform cross-section examples. Full tolerance and transition simulation, finished stack confirmation, coupons and assembled measurements remain required. Do not infer controlled impedance from length matching.

FRAME contains 94.19 mm total copper and six vias including branches. Scope U10 B5, TP5 and U11 B5 with a common timebase. Confirm polarity and startup state, then measure optical exposure windows independently. E1 connects to ground on U10 and V1V8 on U11. Verify 7-bit addresses 0x60 and 0x10 separately. Use [OH3 bench firmware](../firmware/README.md) with a supplier-validated OH3_PROFILE. The default image is disarmed. Simulator fixtures and DMA completion times cannot certify exposure pairing.

### Mechanical hold and bench acceptance

The [Commonlands catalog, p. 7](https://mmx.prnewswire.com/media/2748615/CommonlandsM12LensCatalog2025MayCompressed.pdf?p=pdf#page=7) gives a CIL914 family drawing. The provisional stack uses C4 = 0.295 mm from the OV9281 preliminary package drawing, 2.2 mm from image plane to barrel rear and 5.5 mm from rear to shoulder. The Ø16 mm head reaches Z = 13.495 mm relative to the PCB front. Confirm the exact filtered suffix, coverglass correction, solder collapse, focus travel and tolerances before release.

At nominal focus the shoulder sits 0.745 mm above the 7.25 mm holder. The [Basler 2000035198](https://www2.baslerweb.com/media/downloads/documents/accessories_datasheets/other_accessories/DG00216203000_Tech_Spec_for_SAP_2000035198.pdf) ring requires 2 mm. Even the favorable preliminary dimensional extremes (0.340 + 2.5 + 5.8 − 7.25 = 1.39 mm, fixed holder) fall short. Exclude rings from assembly. The historical ring model is for interference studies only.

OPT4 is a [Dymax lens-fixturing adhesive candidate](https://ect.dymax.com/content/download/7883/file/24fc2d67d1f7d2ab352eab80d1e518c8.pdf). Bench-qualify access at the exposed barrel, LCP and finished metal adhesion, curing under the overhang, dose, contamination, outgassing and focus shift before specifying a production process. Never assume the shadowed thread can be light cured. The M1.7 × 4 screw model uses a nominal 3.2 mm head, 1.1 mm head height and simplified root. Verify thread form, 1.6 mm pilot, engagement, torque and clamp load.

Require simultaneous 640 × 480 at 60 pairs/s and 1280 × 800 at 15 pairs/s, measured exposure midpoint skew ≤100 µs, no silent losses or corrupted pairs, and calibrated depth with held-out targets. Use the measured overhead height and workspace, fisheye-compatible calibration and moving targets. Record coverage, p95 error and warm-state drift against the agreed operating envelope. Repeat after locking both lenses. No bench or robot result is claimed.

## Split-system engineering checks

The fixed OH3 transform now uses base_from_left. See [receiver and calibration](../host/README.md) and [timing inputs](../firmware/README.md). The optional fixed-exposure mode uses observed GPIO26 edges and measured, profile-bound delay limits. U10 and U11 B6 STROBE pads are unconnected on this revision. Establish shutter timing with a common optical time reference before enabling calibrated metadata. No timing or register values have been qualified.

Run workspace.py in the Armothy MuJoCo environment. The workbench scene places the optical midpoint at (0, −220, 980) mm and the 900 × 700 mm bench center at (0, −180, 0) mm. The tool uses the initial model pose, rays from both eyes to 10 mm cell centers, and ideal rectilinear projection. It includes obstacles in the scene and excludes points hidden from either eye. Its 3 µm centered VGA crop is one hypothesis. Confirm actual sensor readout, distortion and rectification losses before lens selection. It does not model the CIL914 fisheye.

For the full bench at tabletop level the analytical upper bound on focal length is 3.015 mm for 1280 × 800 and 1.809 mm for the centered VGA crop. At 50 mm above the tabletop these limits fall to 2.862 and 1.717 mm. A 2.8 mm rectilinear lens covers the entire tabletop geometrically at full resolution, but just 3,150 of 6,300 sample points in that VGA crop. Even with full angular coverage, only 5,463 points have clear rays in both eyes at tabletop height. This is scene visibility, not disparity accuracy or measured depth coverage. Compare a wide readout with resampling against cropping on both interfaces. Keep CIL914 provisional pending mounted height, calibrated projection, usable thread and working-distance evidence.

### Approach visibility and placement limits

Run `approach.py`, `bounded_placement.py` and `tilted_replay.py` with the repository Python environment from this folder. All positions are simulated. No robot commands are sent. The three vial locations use the existing pick waypoint generator, a 40 mm gap, nine joint-space samples from hover to descent and a stationary vial. Count 145 points spaced 2 mm apart inside the top disk. Both eyes must first hit the requested surface. Evaluate visual meshes with scene objects and repeat including collision proxies. Use the smaller count. The hand electronics and cables are absent. The sampled poses have no dynamic or interference qualification.

The nominal vertical position (0, −220, 980) mm leaves as few as 15 red, 48 green and 19 blue points visible. Moving to (375, −170, 880) mm aimed at (0, −180, 100) improves these minima to 112, 122 and 107. This pushes 2,432 of 6,300 tabletop cells beyond 1,000 mm axial depth in the ideal VGA replay.

The bounded search checks a 25 mm grid, six heights, three aim fractions and 10 mm perimeter samples at 0, 50 and 200 mm above the surface. Require axial depths from 100 to 1,000 mm and a provisional nine native pixels of edge margin. This margin alone cannot ensure valid rectified support. Of 725 retained trials the best minimum visibility occurred at **(275, −180, 875) mm**, aimed at (137.5, −180, 100) mm. This is a comparison candidate only. Worst visibility was 51 red, 122 green and 106 blue points. The limiting view still loses most of the red target. The search covers only positive X and discrete poses.

For this candidate, three ideal VGA textures per plane gave at least 6,289 / 6,290 / 6,020 valid cells of 6,300 at heights 0 / 50 / 200 mm, respectively. Worst p95 axial error across seeds was 7.54 / 7.22 / 4.14 mm. The replay projects each sensor independently onto a textured plane and scores the rounded rectified ray. These results exclude the robot, optical blur, real distortion and sensor noise. The 90% textured depth goal and optical visibility count measure different things. Require separate hand-camera registration and occlusion-aware fusion before using these positions. No physical mount is approved.

### Overhead readout and lens comparison

Table 2-1 of the [preliminary sensor specification](https://w2.electrodragon.com/Chip-dat/OmniVision-dat/OV9281-dat/OV9281-DataSheet.pdf#page=22) describes VGA as a crop. Its 4:1 subsampled mode produces 640 × 400, which does not meet the dynamic profile. Confirm crop offsets and the same framing on DVP and CSI. The wide case in workspace.py assumes a hypothetical centered 4:3 region with full 800-row height and 0.6× resizing. It requires a separate processing and bandwidth demonstration. Do not assume it is available.

The comparison uses ideal 1.4 mm equidistant [CIL914](https://commonlands.com/products/200deg-minifisheye-m12-lens-cil914) and 2.2 mm rectilinear [CIL023](https://commonlands.com/products/wide-angle-no-distortion-m12lens) projections. Neither lens has measured distortion coefficients. The manufacturer indicates a 2,000-piece minimum for CIL914 after stock runs out. Confirm exact suffix supply before selection. CIL023 is a comparison only. Its holder compatibility and mass impact require review.

| Height above bench mm | Clear in both eyes of 6,300 | CIL914 VGA inside both and clear | CIL023 VGA inside both and clear | CIL023 full inside both and clear |
|---:|---:|---:|---:|---:|
| 0 | 5,463 | 5,463 | 4,489 | 5,463 |
| 50 | 5,688 | 5,688 | 4,156 | 5,688 |
| 200 | 5,868 | 5,868 | 3,230 | 5,868 |

At tabletop depth the calculated local p95 sensitivity to 0.25 pixel right-image horizontal error with fixed left ray is 14.79 mm for the fisheye and 7.80 mm for the rectilinear lens on the visible native VGA areas. These are different areas and a hypothetical error, so do not use them as measured accuracy. CIL914 remains the better coverage candidate under the specified crop. Test the actual pair for corner detail and consider a second source before release.

Run ../host/optics_replay.py with the host dependencies to check the rectifier and matcher on synthetic textured planes separately from robot occlusion. For the ideal VGA tabletop, valid reconstruction covered 6,300 cells for CIL914 and 4,870 for CIL023. At 200 mm object height the counts were 6,300 and 3,100. No robot, glass, motion, optical blur, exposure noise or real distortion is present. A full synthetic grid does not imply a clear installed view.

The candidate [JLC six-layer construction](https://cart.jlcpcb.com/client/template/placeOrder/impedance.html) requires confirmation of finished core dimensions including copper. The board models 0.55 mm as dielectric alone. Avoid counting foil thickness twice.

### In3 routing update

Only 24 track segments on the clock and D1 nets changed. All vias, track widths, D0, processor power conductors and USB tracks stayed fixed. The original 107 µm gaps over 3.606 and 2.687 mm of clock and 1.626 mm of D1 were revised as follows.

| In3 section | Parallel length mm | Edge gap µm | Model Ω at Dk 4.5 | Model Ω at Dk 4.1 |
|---|---:|---:|---:|---:|
| Original tight geometry | various | 107 | 85.86 | 89.95 |
| Camera clock | 3.748 | 298 | 102.51 | 107.39 |
| Processor clock | 2.758 | 249 | 100.38 | 105.16 |
| Processor D1 | 1.669 | 234 | 99.55 | 104.30 |

These are local 2D quasi-TEM estimates with actual unequal 100 and 110 µm widths, rectangular 15.2 µm copper, 108.8 and 550 µm dielectric gaps, ideal reference planes and homogeneous material. The two Dk values are sensitivity trials. A 0.141 mm clock overlap still reaches 107 µm gap near the processor bend. The model omits neighboring copper, vias, source and load, and frequency-dependent losses. The local models cannot establish full-channel impedance or transmission quality. Obtain the fabricator stack and tolerances and verify the launch and return paths before release.

### CSI transition sensitivity study

Keep the existing copper. The proposed extra ground via at (156.500, 96.014) mm changed the predicted reflection less than changing the numerical mesh. This does not resolve the return-path risk. The longest nearest-ground distance observed in the extraction was 2.487 mm at processor D1_P. The camera clock distances were 2.115 and 2.294 mm.

The first sweep on a185e4db is historical. The new breakout changed the sampled In1 and In4 masks in all three camera-side coupons. All six sites were re-extracted and rerun. The 3D coupons include local In1, In2 and In4 ground masks, local ground barrels, ideal 0.24 mm diameter solid conductors, 0.4 mm lands and 100 Ω differential lumped ports. The In3 exit is at 0.8137 mm with 0.6897 mm unused barrel. The dielectric is homogeneous and lossless at Dk 4.5. Ports span the lands, including the unusually wide D1 camera launch. Results exclude trace launches, other signals, packages, loss and mode conversion. The trial adds a ground barrel with fixed masks.

The historical vertex-sampled sweep rejected four of 18 runs at 40 µm. Three diverged and one reported unused copper primitives. The revised sweep samples at cell centers and puts conductor boundaries on mesh lines. Six additional cells continue the boundary cross section beyond each side of the extracted area so varying plane edges do not end within the four-cell lateral absorbers. Both changes were applied together. Their individual contributions have not been isolated. Fresh extraction from the saved OH3 board reproduced the complete via list and all six sets of reference masks exactly.

| Camera end | Peak change in complex S11 with stitch on 50 µm grid | Peak change in complex S11 with mesh alone | Mesh comparison |
|---|---:|---:|---|
| Clock | 0.001425 | 0.013036 | 50 to 40 µm |
| D1 | 0.002824 | 0.013746 | 50 to 45 µm |

All 18 historical runs across 10 MHz to 4 GHz passed the numerical screen, including final energy decay to −50 dB and zero reported solver warnings. Fourteen cases exceeded unity. The maximum normalized outgoing power was 1.0036787, indicating residual numerical error. D1 without the trial stitch changed by 0.015735 in complex reflection magnitude of the difference when refining from 45 to 40 µm. This exceeds the change from 50 to 45 µm. Convergence remains unproven. No ground via change is supported by these comparisons. Model the real board edge and dielectric extent, use measured materials and full launches, and require convergence and physical verification of the loaded channel before release.

### Six-layer ground land study

Use the model below for new comparisons. The prior calculation represented ground barrels without lands and omitted a D0 comparison. The new model places Ø0.4 mm ground lands at all six layer centers, with the same idealized 20 µm land thickness as the signal vias. Drill voids, plating profile and copper roughness remain unmodeled. Each inserted through via has a 0.2 mm specified drill. The conductive cylinder remains a solid 0.24 mm diameter approximation.

The trial adds one ground via at absolute (156.500, 96.014) mm to an in-memory board and refills zones. It leaves the saved PCB unchanged. An isolated saved copy passed DRC with and without refill, including parity and no ignored checks. All six X2 copper layers matched 306 via locations each for the original and 307 for the trial. Compare exported X2 layers against the corresponding extraction with `python3 -B audit_via_lands.py GEOMETRY_JSON GERBER_DIRECTORY`. Export with `kicad-cli pcb export gerbers --layers F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,B.Cu --no-protel-ext` using an explicit output directory and the matching board file.

The added via lies inside all three sampled ground planes. None of the sampled bits changed after refill in the three camera patches at 10 µm spacing. That sample comparison does not prove polygon identity at smaller scales. The candidate reduces nearest ground distances for clock P/N from 2.115/2.294 to 1.107/0.583 mm, D0 P/N from 1.481/1.669 to 1.414/1.669 mm and D1 P/N from 0.912/1.350 to 0.912/0.850 mm.

#### Current result for a185e4db

All 20 calculations passed the limited solver checks. Fourteen produced maximum normalized outgoing power above unity at some frequency. The highest value was 1.0035157. This nonphysical result prevents any claim of exact energy conservation. D1 absolute complex reflection changed more on the finer mesh step (0.019587 from 45 to 40 µm versus 0.014970 from 50 to 45 µm without the trial). Absolute convergence is open.

Compare each trial with its control at the same grid spacing. Absolute mesh changes can include errors common to both runs. The table shows the range of trial minus control in reflected amplitude (S11 in dB) across the tested grids. Positive means more reflection.

| Camera end | Grids (µm) | At 1 GHz (dB) | At 4 GHz (dB) |
|---|---|---:|---:|
| Clock | 50, 40 | +0.0951 to +0.0972 | +0.0882 to +0.0904 |
| D0 | 50, 40 | +0.0003 to +0.0016 | −0.0011 to +0.0005 |
| D1 | 50, 45, 40 | −0.2612 to −0.1335 | −0.2206 to −0.1792 |

The peak change in the paired complex D1 reflection effect fell from 0.0009281 to 0.0001649 over the two refinements. This suggests a repeatable direction of change within the coupon model at the four sampled frequencies. The proposed via improves modeled D1 reflection while worsening the clock result. D0 is nearly unchanged. Leave the via off the active board pending channel analysis with actual trace launches, realistic stackup, source and receiver loads, mode conversion and measured margin. The 4 GHz sample is for sensitivity and does not specify camera signaling rate.

### Bidirectional CSI channel study — rejected for design decisions

OH3 a185e4db retains the original ground pattern. Re-extract all six unbranched U11–U1 routes from the saved board. D0 differs by only 0.0142 mm overall, yet the conductors distribute about 1.505 mm differently between outer and inner copper. A length check alone misses the change of propagation medium.

For each transition, drive both directions and reconstruct the two-port scattering matrix from measured incident and reflected wave matrices at 100 Ω differential. Include residual incident waves at the undriven ends. Cascade camera and processor transitions in physical order with sampled quasi-TEM trace sections. The 180 diagnostic combinations span three lanes, two transition grids, two ground patterns, five cross-section sampling and cover cases, and three hypothetical differential shunts at each end (0, 0.5 or 1 pF). The extra 45 µm D1 grid only checks transition sensitivity.

All 40 drives completed the solver checks. 27 exceeded unity outgoing power under the directional screen. For arbitrary coherent excitation, the largest squared singular value must stay at or below one for a passive network. All 20 transition models and all 180 cascades failed at one or more sampled frequencies. Peaks were 1.02116 and 1.12498 respectively. These values show a modeling problem. They do not measure gain on the board. Keep the nonzero channel exit and raw spectra. Never clip or normalize away the failure.

The 10 µm cover case at 2 µm field spacing and 12.5 µm route sampling flagged the inner clock minimum near 89.56 Ω and the camera D1 outer maximum near 113.78 Ω. Treat both as investigation sites. The differential approximation uses mean delay and ideal references. It omits mode conversion, real package loads, neighboring conductors, loss and calibrated de-embedding at the land boundaries. Validate port calibration against a known line, demonstrate mesh convergence and passivity, then repeat with fabricator data and actual terminations before choosing copper changes.

A separate D1 camera control shortened the source to two grid cells with ideal extensions. At 40 µm the reciprocity residual fell from 0.000873 to 0.00000977, yet peak power ratio increased from 1.01948 to 1.01990. Changing the source alone did not restore passivity. Keep this trial separate from the board study.

Run the following in a POSIX shell from this directory with KiCad Python in P, NumPy and SciPy Python in PY, an empty external evidence directory in OUT, and openEMS and octave-cli on PATH. The channel calculation requires all 40 directional solves. The transition summary checks configuration, solver diagnostics, decay and wave data. A successful solver check alone leaves channel acceptance open.

```sh
SRC="$PWD"
"$P" -B transition_extract.py "$OUT/oh3.json" || exit 1
"$P" -B transition_extract.py "$OUT/stitched.json" --stitch || exit 1
for site in CSI_CK_0 CSI_CK_1 CSI_D0_0 CSI_D0_1 CSI_D1_0 CSI_D1_1
do
    grids="50 40"
    variants=0
    case "$site" in CSI_CK_1|CSI_D0_1|CSI_D1_1) variants="0 1" ;; esac
    if [ "$site" = CSI_D1_1 ]; then grids="50 45 40"; fi
    for grid in $grids; do
        for trial in $variants; do
            input="$OUT/oh3.json"
            if [ "$trial" = 1 ]; then input="$OUT/stitched.json"; fi
            for port in 1 2; do
                dir="$OUT/${site}_${grid}_${trial}_${port}"
                mkdir "$dir" || exit 1
                (cd "$dir" && OH3_SIDE=PML_4 OH3_DK=4.5 OH3_STITCH="$trial" OH3_PORT="$port" octave-cli -qf "$SRC/transition.m" "$input" "$site" "$grid" >out.log 2>&1) || exit 1
            done
        done
    done
done
"$PY" -B transition_summary.py "$OUT" || exit 1
"$P" -B channel_extract.py "$OUT/routes.json" || exit 1
"$PY" -B -W error -m unittest -v test_channel || exit 1
"$PY" -B -W error channel.py "$OUT" "$OUT/connected"
```

### Transmission-line controls

Run in a fresh external directory with SRC pointing here and PY set as above. Both cases use the same raw voltage and current extraction as channel.py. Both drive directions must finish with no warnings and decay to −90 dB.

```sh
set -e
mkdir holdout
for h in 50 25 12.5; do
    for drive in 1 2; do
        sub="${h}_${drive}"
        mkdir "$sub" "holdout/$sub"
        (cd "$sub" && octave-cli -qf "$SRC/tem_reference.m" "$h" "$drive" >out.log 2>&1)
        (cd "holdout/$sub" && octave-cli -qf "$SRC/tem_reference.m" "$h" "$drive" holdout >out.log 2>&1)
    done
done
"$PY" -B -W error "$SRC/tem_reference.py" .
```

Both lossless parallel-plate controls use 0.6 mm spacing and relative permittivity 4.5. The 1 mm wide line spans 6 mm with 0.3 mm open extensions. Its continuum impedance and in-between delay are 106.555 Ω and 42.456 ps. An independent 0.8 mm wide case spans 4 mm with 0.5 mm extensions, yielding 133.194 Ω and 28.304 ps. These are simulation controls only.

| Geometry | Maximum complex S error at 50 / 25 / 12.5 µm | Peak apparent power ratio |
|---|---|---:|
| First | 0.051245 / 0.025422 / 0.012660 | 1.00004056 |
| Second | 0.051756 / 0.025696 / 0.012805 | 1.00004521 |

The analytic reference includes open stubs on both ends. The raw error approximately halves on each refinement. A separate hypothesis moves each magnetic wall half a cell inward and excludes a cell of displacement current at each port. It predicts both runs within 0.000029 in complex S, including the second geometry, without altering the extracted waves. This hypothesis uses uniform TEM fields and cannot correct a three-dimensional via. The script still rejects both references for apparent gain. The D1 transition error is much larger and remains unresolved.

A separate D1 camera trial expanded all six absorbers from four to eight cells and extended the domain by four cells on each face, retaining the original distance to the beginning of the absorber. The six drives at 40, 45 and 50 µm reached 45,000 steps with last reported decay of −39.37 to −45.17 dB. All failed the −50 dB requirement. These spectra are excluded from design comparisons. Resolve long-lived fields and test the absorber independently before a further channel solve.

## Camera breakout verification

Run KiCad Python with `-B audit_escape.py "$OUT"` and KiCad CLI on PATH. Use a new absolute evidence folder outside the checkout. The check exports the three sensor layers and drills, matches via drills one to one and measures round sensor openings against nominal front via copper, drills and unrelated front track segments. It excludes pours, non-via holes and same-net traces from these distance metrics. Keep the full board DRC as a separate check.

Revision 2024d885 had 13 openings extending onto same-net via copper. Moving 14 vias and adjusting 42 segments on six nets retained all pad positions and widths. The least opening-to-via copper separation is now 12.5 µm at U10.E1/F1. The least opening-to-drill separation is 112.5 µm. The audit enforces nominal regression limits only.

The [candidate fabricator](https://jlcpcb.com/capabilities/pcb-capabilities) lists ±75 µm hole position tolerance. A 75 µm shift toward an opening would leave only 37.5 µm before drill diameter, mask registration and expansion errors. Confirm the tolerance convention and combined limits with the factory. A 12.5 µm mask offset could already expose annular copper. Confirm the via tenting or fill process and exact sensor land before production. Screen ENIG for the small lands using the vendor's BGA guidance pending explicit CSP approval.

### S01 assembly process selection

OH3 has a 72 × 36 mm finished outline. The KiCad edge stroke adds 0.05 mm to both displayed bounding dimensions. There are 77 front and 44 rear footprints containing SMD pads, including any test lands. These counts are not placement quantities. Both image sensors and the processor are front side.

Based on [JLCPCB's assembly capabilities](https://jlcpcb.com/capabilities/pcb-assembly-capabilities) and the preliminary OV9281 section 9.2 cited above, retain a hold on both processes pending supplier evidence.

| Process | Compatibility decision |
|---|---|
| Economic | Reject. Single-sided placement is insufficient. The stated 250–260 °C interval lies entirely above the provisional 245 °C sensor peak limit. |
| Standard | Double-sided candidate only. The stated 235–245 °C interval overlaps the preliminary sensor window only from 240 to 245 °C. Require measured package profiles on U10 and U11, including dwell, atmosphere, rework history and the effect of the thermal mass of U1. |
| Alternate optical assembler | Request the same evidence plus control of sensor contamination, placement accuracy, underfill, glass protection, lens installation and focus locking. |

The Standard service lists a minimum 70 × 70 mm assembly size. For estimating only, two boards stacked along Y, a 2 mm routed separation and 8 mm perimeter rails give 88 × 90 mm. Use the [rail and fiducial guidelines](https://jlcpcb.com/help/article/how-to-add-edge-rails-fiducials-for-pcb-assembly-order). Require panel approval for tool diameter, fiducial keepouts, breakaway locations, connector overhang, support tooling, warpage and minimum order basis. Keep panel hardware outside finished board coordinates. No panel drawing is released.

Prefer rear-first reflow subject to underside component retention during the front pass. Require solder paste inspection, hidden-joint inspection on both sensors, optical cleanliness inspection and separately verified underfill application. Specify the sequence of depanelization and cleaning so debris cannot contact the optical surfaces. Secure the holders after reflow and depanelization. Calibrate after final installation. Obtain approval for the exact production part and process before assigning yield or unit cost.

### Isolated boundary test

Use an empty external directory per sweep. Set SRC to this directory, PY to the project interpreter and RUN to the external output root. Use MODE=narrow for the 0.15 × 0.3 mm section or MODE=wide for 0.6 × 1 mm.

```bash
args=()
flags=()
if [ "$MODE" = narrow ]; then args=(narrow); flags=(--narrow); fi
for h in 50 25; do
  for wall in PEC PMC PML_4 PML_8; do
    dir="$RUN/${h}_$wall"
    mkdir -p "$dir" && (cd "$dir" && octave-cli -qf "$SRC/absorber_reference.m" "$h" "$wall" "${args[@]}" >out.log 2>&1) || exit 1
  done
done
"$PY" -B -W error "$SRC/absorber_reference.py" "$RUN" "${flags[@]}"
```

The homogeneous line uses relative permittivity 4.5. Separate forward and reverse voltage waves at 1 and 5 mm, verify the 3 mm sample independently and refer reflection to 6 mm. Compare against −1 for PEC, +1 for PMC and zero for an ideal absorber from 10 MHz through 4 GHz. Reject warnings and runs without measured decay to −120 dB.

Nine of sixteen runs met the solver checks. Seven reached the step limit, including all eight-cell trials and wide 50 µm PMC, 25 µm PEC and 25 µm four-cell trials. Both sweeps therefore return failure. Peak four-cell reflection magnitude was 0.11241 wide and 0.11239 narrow at 50 µm, falling to 0.07014 narrow at 25 µm. Narrow PEC and PMC peak absolute errors stayed below 0.000035 and 0.00887 respectively. This identifies a mesh-sensitive reflection in the control. The effect on via passivity remains unresolved. Preserve copper until a converged channel supports a change.

### D1 boundary and excitation sensitivity

Repeat the narrow sweep above in a fresh directory with walls MUR and CUBIC_8 and add `--alternates` to the analysis. The dielectric-speed Mur end reflected peak voltage fractions of 0.002053 and 0.001456 at 50 and 25 µm. Both eight-cell cubic grading trials failed the −120 dB decay check. The original two sweeps reproduced their recorded results after adding XML and tap time checks.

For the actual D1 camera patch, Mur on the four lateral faces with the original Gaussian reached the 30,000 step cap on the first 50 µm drive at −40.48 dB. Stop that batch and discard the spectra. The lateral Mur conditions use the solver's material handling on the mixed stack. The vertical faces retain four-cell PML. The homogeneous line test only probes normal incidence.

To compare lateral terminations, drive the same geometry with two opposite Gaussian lobes at 160 and 260 ps with 20 ps standard deviation. Their low frequency cancellation makes extraction particularly sensitive at 10 MHz. Compare to the reference Gaussian separately. Set BASE to the original two-direction extraction containing oh3.json and the corresponding solver directories. Use a new external RUN directory and absolute SRC and PY paths.

```bash
set -e
for side in PML_4 MUR; do
  for h in 50 40; do
    for port in 1 2; do
      dir="$RUN/$side/CSI_D1_1_${h}_0_$port"
      mkdir -p "$dir"
      (cd "$dir" && OH3_PULSE=balanced OH3_SIDE="$side" OH3_DK=4.5 OH3_STITCH=0 OH3_PORT="$port" octave-cli -qf "$SRC/transition.m" "$BASE/oh3.json" CSI_D1_1 "$h" >out.log 2>&1)
    done
  done
done
"$PY" -B -W error "$SRC/boundary_comparison.py" "$BASE" "$RUN/PML_4" "$RUN/MUR"
```

The comparison checks the active board hash, solver settings, unchanged geometry, pulse samples and balance, boundary type and decay. Standard channel extraction rejects diagnostic pulses. The comparison exits unsuccessfully for missing drives or apparent gain. Each reported power ratio is the largest squared singular value of the reconstructed two-port matrix.

| Camera D1 lateral boundary and excitation | 50 µm peak | 40 µm peak |
|---|---:|---:|
| Four-cell PML, Gaussian | 1.001117 | 1.019476 |
| Four-cell PML, balanced | 1.001104 | 1.019499 |
| Mur, balanced | 1.005442 | 1.005621 |

All eight balanced drives reached −50 dB. Every two-port in the table still exceeded unity at all 400 frequencies. At 40 µm and 4 GHz, changing pulse shape with fixed PML shifted the largest complex element difference by 0.0000199. Changing the lateral boundary at fixed balanced excitation shifted it by 0.0037464. The sensitivity to side boundaries is material on this grid. Neither boundary passed. At 50 µm the Mur peak was at 10 MHz, where the balanced source is weak. Keep all results diagnostic. Test lateral domain size while holding the central mesh, pulse, ports and absorber start geometry relative to the added outer cells controlled. No copper revision follows from these failures.

### D1 lateral domain and current sampling controls

Repeat the balanced PML_4 setup for CSI_D1_1 with stitch 0 and both drive directions at 50 and 40 µm. Set OH3_TAPS=1 and OH3_EXTRA_CELLS to 0 and 6. Store the normal run directories under e0 and e6 respectively. Run `python tap_study.py RUN_ROOT ORIGINAL_BALANCED_PML_ROOT`. The original reference must have neither diagnostic variable set. The checker compares the overlapping time records at zero extension, the interior geometry and the center probe against its corresponding tap. Distributed current is a length-weighted mean of the contours across each voltage path.

| Grid | Added cells per lateral wall | Center peak power ratio | Distributed peak power ratio |
|---|---:|---:|---:|
| 50 µm | 0 | 1.001105 | 1.001360 |
| 50 µm | 6 | 1.001081 | 1.001334 |
| 40 µm | 0 | 1.019498 | 1.019438 |
| 40 µm | 6 | 1.011111 | 1.011092 |

All peaks occur at 4 GHz. The analyzer exits with rejection because every case exceeds unity. Changing the lateral domain has a larger effect on the 40 µm peak than averaging port currents. Extending the domain changes the outer material extent too. These runs cannot isolate absorber reflection or establish convergence. Keep S04 open and preserve the copper.
