# Armothy H3 hand ring

**Engineering hold.** The [PCB](Armothy_Hand.kicad_pcb), [schematic](Armothy_Hand.kicad_sch) and [schedule](COMPONENTS.csv) replace the H2.2 hand design. The separate OH3 pair remains the stereo source.

## Registration

Use KiCad coordinates in millimetres, front view with Y increasing down. Both Edge.Cuts circles share (145, 105). The 108 mm outside diameter and 66 mm central opening give a 21 mm radial band. The Ø64 nominal central housing leaves 1 mm per side before tolerances. The PCB carries no jaw load.

| Feature | X | Y | Definition |
|---|---:|---:|---|
| H7/H8 midpoint | 145 | 61.486 | M12 center, 20 mm between holes |
| U11 | 144.7525 | 61.450 | Package datum offset per OH3 |
| U40 | 175.759145 | 135.759145 | ToF package, 90° |
| U30 | 114.240855 | 135.759145 | Thermal package, 45° |
| U1 | 166 | 68 | ESP32-P4, −90° |
| J1 | 161 | 59 | USB, rear |
| J2 | 189 | 111 | Power, rear |

The camera group moved 0.014 mm radially from nominal to align the CSP escape grid. Confirm the active area against production drawings. U11 takes the OH3 CSI circuit, C110–C118, R110/R111 and holder holes H7/H8. H2.2 J4 and the mated flex are retired. All 132 board references are in the schedule. OPT1–4 cover the optical mount, candidate lens envelope, fastening and retention. The production lens is undecided. Keep U30 BAB pending near-field evaluation. The ToF model has illustrative aperture markings. Do not machine the shell from those markings.

## Qualification work

1. Recheck fabrication tolerances, CSP paste, local via escapes, sensor rails and power sequencing. The six-layer route has In1 and In4 ground references and In3 with a local DV1V2 region. HP_SW and MAIN_SW use 0.508 mm. HP_CORE, VIN5 and V1V8 retain 0.10 mm sections. Verify DC and transient limits or rebuild those paths.
2. Retune the high-speed pairs before release. Planar copper length in mm from saved routing, excluding via barrels, is USB P/N 20.24/16.47, CSI D0 25.37/22.26, D1 19.77/19.61 and clock 20.34/20.68. D1 has asymmetric transitions. No impedance or timing acceptance follows from basic DRC.
3. The STEP assembly has 325 solids. The Ø66 cylinder has zero volumetric intersection. The U30 tab overlaps the flange within its own model by 0.02373 mm³. The two J2 pins intersect the rigid board model by 0.06157 mm³ total. Check the [JST PH drawing](https://www.jst-mfg.com/product/pdf/eng/ePH.pdf), clinch, actual finished holes and insertion fit before assembly. Retain nominal 0.75 mm holes pending evidence. Sweep the actual wrist, jaw cartridge, enclosure, harness and screw access. Do not infer installed clearance from the bare opening.
4. Test at 200 mm and near contact with measured aperture geometry, field of view, focus, thermal drift and per-assembly timing and calibration. Update simulation from the installed revision. Keep the existing incompatible carrier disconnected.
