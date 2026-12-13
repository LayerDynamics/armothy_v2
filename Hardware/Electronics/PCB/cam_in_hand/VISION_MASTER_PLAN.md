# Armothy Vision · OH3 and H3

[Active boards and source files](SPLIT_PCB.md) · **Engineering hold** · Keep the incompatible routed VIS-B disconnected.

Qualify a fixed overhead global-shutter pair with a calibrated 42 mm nominal baseline and an independent hand camera with triangular camera, active range and thermal placement around the gripper drive. Each PCB retains its embedded ESP. Require 60 VGA pairs/s and 15 full-resolution pairs/s with measured exposure midpoint separation ≤100 µs. Measure useful stereo depth across the installed workspace. The 200 mm hand target does not set overhead focus. Map each hand integration window to the overhead clock and measured wrist pose. Withhold fusion when motion or timing uncertainty exceeds the spatial budget.

Use the S-series entries in the register and verification matrix for split-specific findings. Retain the original performance, electrical, acquisition, manufacturing and safety tests where applicable. Repeat them against the installed split product. No historical pass transfers automatically.

## S08 · Active gripper orientation and trajectory tracking — OPEN

- [ ] Evaluate one LED at the gripper's local top and a pair at its bottom, rigidly attached to the rotating housing independently of H3. Determine roll from the asymmetric pattern in monochrome. Test whether a single visible group can be identified reliably. Withhold ambiguous poses.
- [ ] Compare opposite sides against a single visible triangular cluster or repeated uniquely identifiable groups. Test both eyes through wrist rotation, 0–40 mm jaw travel, motion blur, changing illumination and occlusion. Check mounting, power, exposure, reflections and interference with ranging and thermal imaging.
- [ ] Calibrate the lights to the tool center point. Fuse timestamped observations with joint feedback and hand measurements. Measure pose and prediction errors against independent ground truth at 10, 25, 50 and 100 ms. Report losses and reacquisition. Preserve motion-control isolation.

Initial opposite-side simulation found all three lights visible to both eyes in 0 of 1,917 sampled poses for each tested arrangement. [The replay check](host/README.md#optional-overhead-wrist-marker-check) rejects one or two visible lights. With three visible asymmetric lights, 1.5 mm transverse conflicts were vetoed or withheld, while 1.5 mm axial errors frequently escaped detection. Partial tracking and prediction remain open. No LED layout is approved. See [S08](VISION_REMEDIATION_TRACKER.csv) and [V-S08](VISION_VERIFICATION_MATRIX.csv).

## S09 · Local grasp positioning with separate viewing distances — OPEN

Direct stereo points covered 5.28–39.07% of the simulated central hand region across 12 combinations. A complete sensor record can still miss the local 2 mm p95 goal. Keep the hand range estimate diagnostic. The [two-distance replay](host/README.md#separate-overhead-and-hand-distances) includes separate motion, range and area coverage checks.

- [ ] Calibrate the actual receiver and hand camera axes to the tool center point and test common range bias at several temperatures.
- [ ] Verify the global-to-local handoff on measured flat, stepped, reflective and partly occluded targets at 200 mm during approach. Report positioning error, rejected measurements and valid workspace coverage separately.
- [ ] Keep unsupported locations unavailable and compare every accepted estimate against independent metrology.

## Historical single-wrist baseline

**Active PCB work** — [Hand and overhead designs](SPLIT_PCB.md) are on engineering hold. Earlier single-wrist plans and results below are historical comparisons.

**Engineering hold.** The routed VIS-B conflicts with the seven-axis controller. Keep it disconnected. See [current implementation and placement limits](VISION_IMPLEMENTATION.md) for the separate single-ToF and carrier schematics. Routed design descriptions below apply only to the comparison boards.

**Goal** — Demonstrate simultaneous global shutter stereo, active IR and thermal sensing on a moving Armothy wrist, with calibrated pose and measurement time at the host. Qualify the exact manufacturing revision against the tests below. [Register](VISION_REMEDIATION_TRACKER.csv) · [Test matrix](VISION_VERIFICATION_MATRIX.csv) · [Release](VISION_RELEASE.md) · [Decisions](VISION_DECISIONS.md)

## Product contract

| ID | Required outcome |
|---|---|
| REQ-01 | One rigid wrist PCB with power, clock, flash, embedded processor and sensors |
| REQ-02 | Matched lens-equipped global shutters with hardware exposure synchronization |
| REQ-03 | No Raspberry Pi camera, camera connector or camera-port dependency |
| REQ-04 | Dedicated ESP handles capture, timing, buffering and transport |
| REQ-05 | Rigid 42 mm nominal parallel optical baseline |
| REQ-06 | Primary grasp at 200 mm from lens plane |
| REQ-07 | Dynamic depth across the full distance table |
| REQ-08 | Central active IR emitter above receiver |
| REQ-09 | Independent spatial thermal array |
| REQ-10 | Host receives images, range, confidence, temperature and measurement times |
| REQ-11 | Dedicated carrier USB path and separate regulated wrist supply |
| REQ-12 | All fitted components, mating parts and mechanical envelopes accounted for |
| REQ-13 | Obtainable, economical documented parts and costed alternatives |
| REQ-14 | All checks enabled, no violations, warnings or exclusions |
| REQ-15 | Preserve original carrier fabrication and historical sources |
| REQ-16 | Preserve motion timing, load retention, safety and mechanical range |

## Order of work and release decisions

| Stage | Required exit evidence | Findings |
|---|---|---|
| M0 | Isolate the archive, freeze hashes, reopen tracked projects from a clean export | A01 F05 F06 F08 F09 |
| M1 | Prove both raw pipelines simultaneously, shared clock, measured exposure, DMA headroom and recovery | A02–A07 C07 C08 G01 |
| M2 | Approve pin assignments, sensing schedule, power tree, regulator startup and decoupling | B01–B11 D01 C09 |
| M3 | Route against actual dielectric and tolerance data, repeat all design checks | C01–C06 B04 B05 |
| M4 | Verify registration seat, flex, strain relief, mass and full gripper sweep | E01–E09 D04 |
| M5 | Reconcile suppliers, costs and manufacturing export with the approved CAD | F01–F09 |
| M6 | Inspect and test assembled power, boot, USB, synchronization and fault recovery | A02–A07 B06 C06–C09 G01 G05 |
| M7 | Calibrate stereo, IR, thermal and robot transformations against reference targets | D01–D09 E02 G02–G04 |
| M8 | Qualify movement, operator telemetry, endurance and motion-controller isolation | E05–E07 G05–G08 |
| M9 | Independently reproduce final results and resolve every remaining finding | All |

Independent preparatory analysis is permitted throughout. Defer production routing that depends on the capture topology until M1. No fabrication submission, external correspondence or order is authorized.

## Functional qualification

| Profile | Per eye, mono8 | Pairs/s | Payload Mbit/s | p95 delivery | p95 absolute depth error at 200 mm |
|---|---|---:|---:|---:|---:|
| Dynamic | 640 × 480 | 60 | 294.912 | ≤50 ms | ≤2 mm |
| Precision | 1280 × 800 | 15 | 245.760 | ≤100 ms | ≤1 mm |

Do not lower these targets to pass. Dual full resolution at 30 Hz requires 491.52 Mbit/s before overhead and is excluded. Verify with both buffers active, then enable transport, 8×8 ToF at 15 Hz, eight complete thermal images/s and motion. Record exposure midpoint skew ≤100 µs by common pulsed target, synchronized device/host time, latency, queue depth, corruption, epoch changes, sequence gaps and every dropped pair. Require zero silent loss, mispairing, unexpected resets or unexplained corruption. Disconnect and reconnect each input and host independently. Verify stale data remains invalid.

| Dynamic target distance (mm) | 100 | 150 | 200 | 300 | 500 | 750 | 1000 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Maximum p95 absolute error (mm) | 2 | 2 | 2 | 4 | 10 | 25 | 45 |

Test each distance static and transverse up to 0.5 m/s within approved motion limits. Freeze a textured region before testing and require ≥90% valid depth in it. Report transparent, reflective, dark, textureless and occluded results separately. Record calibration revision, pose, timing and masks. Evaluate position, local plane and roughness, width, relative velocity, clearance and temperature only where supported. Withhold uncertain outputs. Validate jaw masks across 0–40 mm. Repeat registration after 10,000 representative cycles and run eight hours under full load. These establish initial endurance only.

## Thermal series

Observe a stable calibrated target filling the field. Record ambient, device and regulator temperatures, elapsed time and per-pixel errors at T01 cold start, T02 CPU idle, T03 dual cameras, T04 ranging, T05 USB, T06 all, T07 moving motors, T08 equilibrium. Measure stabilized incremental load drift ≤1 °C and absolute error ≤2 °C across the declared target range. Warm-up and out-of-range data remain invalid. Compare edge and center pixels before changing copper or adding isolation slots.

## Release procedure

One KiCad writer per revision. Check saved and freshly refilled zones with all track errors, parity and all severities, no exclusions. Inspect native views and reopen STEP. Reconcile every pad, fitted part, mating assembly and local library. Require independent electrical, optical, integration and adversarial reviews against final hashes. Attach Gerbers, drills, stack and impedance drawing, native sources, assembly drawings, schematic PDF, STEP, BOM, positions, programming, harness, probe map, calibration and inspection procedures plus checksums to the same revision. Keep previous carrier outputs immutable. Only verified findings or independently validated replacements satisfy closure. Any changed dependency reopens affected results.
