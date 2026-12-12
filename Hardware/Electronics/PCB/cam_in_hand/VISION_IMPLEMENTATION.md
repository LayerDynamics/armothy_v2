# Armothy Vision · changes under review

**Active PCB work** — [Hand and overhead designs](SPLIT_PCB.md) are on engineering hold. Earlier single-wrist plans and results below are historical comparisons.

**Hold power, installation and manufacture.** The original review describes cb76f38. It cannot qualify these changes. Neither schematic below has a matching PCB. Keep the routed boards for comparisons only.

## Placement decision · E01, E04–E08, D04, G03

Use a rigid datum on the tool side of J7. Roll moves the sensors with the fingers. Grip motion changes the occlusion mask without moving the calibration datum. Never put the board in the jaw gap. The registration seat controls the two lenses, not the attachment to the robot. No bracket has been qualified. Keep 42 mm between parallel optical axes and one central transmitter group above its receiver.

[Mechanical reproduction and limits](mechanical/README.md) · [45° rejected comparison](mechanical/Grasp_200mm_45deg_study.step). In tool coordinates +Y is rearward and +Z above. Lens midpoint relative to TCP is (0, D cos θ, D sin θ). D is axial distance from the lens-face midpoint. Optical principal planes require calibration. Moving to 110 mm changes the original 200 mm requirement. No such change is approved.

Geometric visibility across all five paths at 40 mm commanded opening, 200 mm axial distance, 121 points in a 20 × 20 mm square around TCP.

| Pitch | Local STEP | MuJoCo visual geometry |
|---|---:|---:|
| 35° | 4 | 0 |
| 40° | 68 | 0 |
| 45° | 112 | 0 |
| 55° | 121 | 35 |
| 60° | 121 | 77 |
| 65° | 121 | 112 |
| 70° | 121 | 121 |

At 70° the lens midpoint sits 68.4 mm rearward and 187.9 mm above TCP. At 20, 10 and 0 mm commanded opening, shared visibility falls to 99, 55 and 22 points in both models. Both lose the center at closure. Do not extrapolate the full-open result through a grasp. The 110 mm comparison at 65° clears 121 points in both models with open jaws, with 46.5 mm rearward and 99.7 mm above TCP. Qualify focus, overlap and depth before considering it.

Resolve the geometry source first. The STEP jaws reach Y = −96 mm, consistent with component bounds observed in Fusion v22. The simulation visual jaws reach −111.5 mm, with a larger housing. Local STEP Z = 728 mm and Fusion component Z ≈ 668 mm are distinct frame origins. The simulation camera at (0,−35,42) mm is an independent virtual view. Reconcile installed datums, then test support stiffness, inertia, cable bend, whole wrist motion, target volumes, lens apertures, field limits, gripper masks and measured registration before assigning an installation pose.

## Electrical alternatives · A02–A07, B01–B11, C01–C09, D01, D09

[Open the L9 schematic](A5_L9/Armothy_A5.kicad_sch). U1 remains ESP32-P4NRW32X. U40 is one VL53L9CX. The project contains a 42-land footprint. Its orientation, optical tolerances, model and support circuit need independent review. Do not transfer the former L5 pad or via result. Inspect B4–B9 and D4–D9 on the new layout. Resolve inherited annotations and U41 text crowding.

[ST DS14879](https://www.st.com/resource/en/datasheet/vl53l9cx.pdf) gives I3C or CSI-2 output. Use I3C on GPIO32/33 at 1.8 V as the candidate. CSI is reserved for the right camera. U30 has its own thermal bus. GPIO31 TRIG connects to D12. Check polarity, edge timing and rate division against actual camera FSIN. TP8 is only a probe for INTR. Prove polling deadlines or route a processor interrupt. Verify U41 reset and idle state, clock start and Y2 loading with three branches. Check 3.3 V AVDD configuration and sequencing of U8's dedicated 1.2 V rail.

First-pass current screen for U3 assumes linear downstream conversion. Replacing 250 mA in the previous 1182.4 mA estimate with 40 + 120 + 10 + 250 + 250 mA gives 1602.4 mA. At 1.5 times those sensor currents the estimate reaches 1937.4 mA, leaving only 62.6 mA below 2 A before additional loads and derating. Table 18 conditions do not qualify all profiles. Recalculate rail splits, losses, power entry and load transients before layout.

At six normalized bytes per zone, 54 × 42 gives 13608 bytes per observation. At 15, 60 and 100 Hz that is 1.633, 6.532 and 10.886 Mbit/s. The last exceeds 80% of 12.5 Mbit/s even before overhead. This is host payload sizing. Measure actual ST wire format, duty cycle and supported resolution/rate combinations. Thermal read payload with acknowledgments alone uses 16 × 832 × 2 × 9 / 400000 = 59.904% of its separate bus. No simultaneous exposure or rate claim.

## Integration · D02, D05–D08, F01–F09, G01–G08

[Seven-axis carrier schematic](../armothy_carrier_vis_b/seven_axis/README.md) corrects the logical assignments only. [Replay](host/README.md) now checks fresh measurements, motion windows, spread, coverage and disagreement. Type 7 supports a normalized full grid in offline tests. Sensor firmware, a real transfer, aligned exposures, timing and metrology remain unproven. Thermal subpages retain separate times.

Do not combine the two schematic studies, the rear-entry fit trial and existing board exports into one manufacturing package. Require the M1 acquisition demonstration, integration review, new routing, strict saved/refilled checks, updated sourcing and physical qualification. The original 18 carrier fabrication outputs remain historical.

## Dynamic use · acceptance still open

At 65° and 40 mm opening, both models show binocular paths to 121/121 samples. The simulation shows all five paths to only 112/121. The other nine can still support stereo if image quality and timing permit. A missing temperature sample must remain unknown. For a task requiring thermal clearance, withhold that decision until the relevant surface is measured.

During approach, measure valid stereo coverage over the predefined textured region and independently require support for the actual alignment features. During closure, mask each finger at each acquisition time. If a necessary correction loses support, withhold guidance and request reacquisition. Never infer grasp success from a blocked view. At 0.5 m/s uncompensated relative motion, a stale 10 ms position can shift by 5 mm. Evaluate tracking loss, reacquisition time, maximum blind travel and unexpected target motion on the actual wrist. No controller behavior is implemented here.
