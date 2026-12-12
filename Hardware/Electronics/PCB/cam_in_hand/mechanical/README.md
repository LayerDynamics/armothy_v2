# A5 twin-camera registration seat · mechanical trial

**Hold installation.** Open [the combined study](A5_seat_on_A4_study.step) for clearance review or [the one-piece support](A5_seat.step) for the proposed seat alone. The study uses the frozen A4 board in the PCB STEP frame. Any A5 part movement, camera revision, flex stack or changed board thickness requires a new registration and collision check. These files do not replace the board assembly.

## Layout and assembly intent

Coordinates in mm use the PCB upper left, rightward X and downward Y. STEP Y is inverted. The camera centers are (15,12.3) and (57,12.3). The support shares the upper M4 board holes at (4.3,5) and (67.7,5). Its bridge projects **3.5 mm past the top edge**, keeping the active IR path open. Verify this extra envelope, underside supports, bolt heads, fastener lengths, strain relief and tool access in the wrist before release.

1. Seat the support on the board mounting lands with the center arch above the active IR package. Verify seating without board bow. The support assumes a 1.5534 mm front-face Z from the A4 STEP.
2. Mate both camera tails with the lens assemblies clear of the pockets. Keep the rear openings free for the folded flex. Verify engagement, access and the actual supplier bend limit before routing a physical tail.
3. Register the backs of both 8 mm camera stiffeners against the 3.74 mm-high lands above the board face. The 8.5 mm-wide open pockets provide lateral guides. The 5 × 5 × 0.2 mm recess in each land is a proposed low-shrink adhesive well. Use an external optical alignment fixture to hold both axes parallel at the specified 42 mm centers while bonding. Confirm material compatibility, bond line and retention load before assembly.
4. Measure intrinsics and the actual relative pose after cure and again after thermal cycling and wrist movement. An 8.5 mm opening around a nominal 8 mm carrier permits ±0.25 mm lateral float per eye without a fixture. Opposite offsets could change spacing by 0.5 mm and cause about 2.4 mm depth bias at 200 mm if a fixed 42 mm calibration were assumed. No adhesive or fastener is yet qualified.

## Geometric limits

The [KLT V8.0 drawing, page 6](https://kailaptech.net/KLT/EN/PDF/KLT-E4MPF-OV9281%20V8.0%201MP%20OmniVision%20OV9281%20Global%20Shutter%20MIPI%20and%20DVP%20Interface%20Fixed%20Focus%20Camera%20Module.pdf#page=6) gives the 6.5 mm flex neck. Both straight runs and the bend use this width in the study. Connector and camera stiffeners stay unchanged. The original bend profile and endpoint transitions remain simplified. Confirm the actual 35 mm assembly, tolerances, free length and mating geometry before locking the folded shape.

[ST DS13754 Rev 13, figures 21 and 24](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf#page=29) defines the package and optical exclusions. The trial uses 55.5° along the package length and 61° across it, with apex depths 0.630 mm for transmit and 0.450 mm for receive. The new seat clears both nominal exclusions. An intentionally wider 70° included square field with 0.5 mm initial half-width clips the thermal rim on the receiver side. This is a sensitivity test. Check as-built placement, surface reflections, contamination and any cover before claiming optical clearance. Keep the thermal lens and both camera front faces unobstructed.

## Regenerate

Run `build_seat.py` with a FreeCAD 1.x-compatible Python environment containing the FreeCAD and Part modules. The tested environment is FreeCAD 26.3 RC1. The script overwrites the two adjacent STEP outputs. It checks the exact A4 input hash, validates both reopened solids and counts, tests seat interference down to 0.00001 mm³, checks bolt clearance and evaluates optical exclusion across neighboring elevated components. A failed check invalidates generated outputs. Verify against the physical build separately.

## Rear-entry trial • separate mechanical alternative

[Open the 72 × 48 mm STEP](Rear_entry_72x48_fit_only.step). Run `rear_fit.py` in the FreeCAD environment above with KiCad 10 3D libraries. This partial assembly includes optical envelopes, registration seat, four mounting holes and two connector models. Only the existing native A5 has full board population. The lower edge is a proposed cable exit pending installed wrist clearance and the 0–40 mm jaw sweep.

All coordinates retain the old top left datum. Add 6 mm to each Y for the new top edge. Extending the short dimension by 6 mm above and below increases rectangular area by 33.3% while retaining bolt locations and lens spacing. Recheck stiffness, mass and torque. The 1.2 mm wide bridge above the sensor needs deflection and aperture checks.

| Part | X, Y in mm | Trial |
|---|---|---|
| ToF body | 36, 2.384 | [ST DS14879 rev 9, Fig 23](https://www.st.com/resource/en/datasheet/vl53l9cx.pdf#page=36) rotated with TX above RX. Body 6.10 × 12.83 × 4.64. Recesses mark optical centers only |
| TX group / RX | 36, −0.566 / 36, 6.600 | Receiver datum preserved. Two VCSELs within one transmitter group. Verify rotated field and optical exclusions |
| USB J1 | 48, 39.4 | Rear JST SH 5-pin horizontal. Redesign pair launches, shield, ESD and return transitions |
| Power J2 | 14, 39.5 | Rear JST GH SM04B-GHS-TB 4-pin horizontal trial. Evaluate dual supply and return contacts. Requires a new harness and connector qualification |

The study assumes 0.05 mm solder stand-off. Allow at least the modeled 4.295 mm rear projection plus tolerances, plug removal access and cable swept volume. The initial PH through-hole right-angle model intersected the nominal drill at the retention kink. Do not enlarge the drill to hide the conflict. GH requires current sharing, crimp, retention, voltage drop and failure tests. Keep the camera sockets front-mounted pending flex validation. Reserve rear probe access and local processor bypass room.

The fit trial now includes the processor, inherited component bodies, four thermal leads and four 0.90 mm holes. R22, R23, R41–R44, C41 and C42 occupy revised mechanical reservations. The script checks new objects against the inherited group and one another. It does not revalidate all inherited pairs or model the revised L9 support circuit, mating harness or attachment hardware.

## Placement reproduction

Use the FreeCAD Python environment above. Run `grasp_study.py` to regenerate and reopen the rejected 45° comparison with six open gripper parts. Run `jaw_visibility.py 200` and `jaw_visibility.py 110` for exact solid intersections along individual center rays. Run `area_visibility.py` with VTK for the two-model comparison. Capture CSV output externally, omitting the FreeCAD init.py banner.

The area test moves each jaw inward by half the reduction from 40 mm per the MJCF joint signs. The grooved tip gap at the TCP section is 43 mm at nominal full opening. Commanded opening and local groove separation differ. The test uses finite segments from two lens faces, TX group, RX and heat to 121 locations in tool XY at Z = 0. Sampling is 2 mm. Tool TCP is (0,−88,0) mm. Every tested point is counted, even where fingers occupy the target. The mesh center classification matched the solid result on 328 shared cases. See [placement limits](../VISION_IMPLEMENTATION.md). No field-of-view or optical calibration is implied.
