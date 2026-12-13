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

## Near-field limitation

The flat H3 layout fails the nominal shared-view screen near the fingertips.
Run `.armothy-runtime/venv/bin/python -Werror Hardware/Electronics/PCB/cam_in_hand/hand_H3/sightlines.py "$HOME/.codex/artifacts/armothy-v2/h3-visibility"` from the repository root.
The test uses the saved Fusion fork v22 front plate, housing and jaw meshes in J7 coordinates. Forward station is minus local Y in mm. The nominal jaw command is independent of measured groove separation or verified rack engagement.

At rear station 55 with a 40 mm command, all 121 points on a 20 mm square at station 115 clear the four sample paths. Zero remain in the optimistic joint angular envelope. At 200 mm forward of the camera envelope all 121 survive that screen. Passing this screen does not establish visibility, focus or range validity. The program uses outer cones through nominal field corners from [MLX90640 table 15](https://media.melexis.com/-/media/files/documents/datasheets/mlx90640-datasheet-melexis.pdf) and [VL53L9CX table 3](https://www.st.com/resource/en/datasheet/vl53l9cx.pdf). The receiver and transmitter use the asymmetric centers in DS14879 Rev 9 Fig 23, matching the KiCad STEP marks. The lens entrance pupil remains provisional. Only the outer-cone screen in `visibility.csv` omits camera field limits.

`flat.csv` compares 33 rear stations at full opening. It assumes an ideal equidistant [CIL914](https://commonlands.com/products/200deg-minifisheye-m12-lens-cil914) on the 3 µm [OV9281](https://www.ovt.com/products/ov9281/) full array, rectangular detector fields rotated with the packages, and clear Tx and Rx paths. It does not model measured distortion, illumination, return quality, target reflectance or calibration. At station 55, target 115, the current BAB and L9 combination has zero shared samples. The wide BAA and [L7](https://www.st.com/resource/en/datasheet/vl53l7cx.pdf) trial has 30 of 121 there and at best 75 across all stations. The L7 trial assumes the same package center and square coverage at both ports. Its 8 × 8 grid, package and interface differ from the L9. Its minimum usable distance was not established. Keep the L9 pending a viable near-field design.

The MuJoCo workbench uses a provisional H3 trial with rear station 55, calibration revision 9 for simulated hand records, and a 65 degree vertical pinhole camera. The five visual mesh groups come from the populated STEP via `tools/h3_visuals.py`. They carry zero mass and no contact forces. The 54 × 42 precision range model rejects returns below 50 mm and requires a clear path from the separate Tx center to the Rx hit. Its noise and thermal outputs are synthetic. Run `.armothy-runtime/venv/bin/python Control/sim/test_h3_workbench.py -v` from the repository root. Do not use these simulated extrinsics for hardware.

`aim.csv` tests hypothetical inward pointing at fixed origins with the jaws open. At station 50 and 30 degrees inward, the wider BAA thermal option yields 97, 121, 121 and 106 of 121 samples clear and inside the test cones at stations 100, 115, 150 and 265.09. The camera would need at least 56.421 degrees of full circular coverage in this test. The current flat board cannot produce those angles by rotating footprints in plane. This is a direction for optical design, not an approved component change. Verify actual Tx/Rx centers, illumination, lens, package clearances, target response and jaw motion before revising copper.

## Wrist motion trial

Only the workbench models a candidate six-axis IMU at rear (189, 90) mm, equivalent to (44, 0.5, 15) mm relative to the ring rear datum in J7 axes. The orange box is a virtual measurement site. No IMU is installed in the H3 PCB or BOM. The 8 mm square passed a footprint bounding-box, rear track and via screen only. Verify vibration, flexure, mounting strain, supply noise, SPI routing and interrupt timing before adoption. The [LSM6DSO](https://www.st.com/resource/en/datasheet/lsm6dso.pdf) is a candidate.

The simulation returns trial_wrist_accel in m/s² and trial_wrist_gyro in rad/s, with suffix _sensor for the original axes. These are ideal measurements at the offset package location. Account for tangential and centripetal acceleration when translating them to the optical centers. Kinematic replay excludes simulated wrist inertial measurements. The v22 observation path computes wrist poses from simulated joint positions and rejects disagreement with the compiled model. These positions have higher precision than physical encoder counts. The compact production chain still differs and must stay isolated from this trial.

## Qualification work

### Wrist lens study in MuJoCo

The default workbench camera remains the revision 9 pinhole. For offline trials, use
`Control/sim/teleop_record.py --workbench-sensors "$OUT" --wrist-profile portrait-105-full`
with the project Python and a new output directory outside the checkout.
The trial rotates the sensor frame 90 degrees around the optical axis and retains native scan order in AVIS.
The physical PCB and the interactive renderer still have the original orientation.
The host registration accepts the fisheye calibration. The optional pinhole-only parallax diagnostic is unavailable in this mode.

Run `.armothy-runtime/venv/bin/python -W error::RuntimeWarning Control/sim/wrist_optics.py "$OUT"`
with a separate new directory for the geometric comparison. The CSV counts first hits on the red vial and tests 360 samples on each cylinder rim against the image bounds.
The fixed vial moves between trials by ±5 mm in X or ±10 mm in Y. Each trial samples 31 approach poses followed by 10 jaw positions.
These are geometric stress cases with fixed objects. They do not establish contact feasibility.

| Profile | Simulation revision | Sampled rims inside image out of 205 |
|---|---:|---:|
| standard | 9 | 0 |
| portrait-140-vga | 10 | 40 |
| portrait-105-vga | 11 | 156 |
| portrait-140-full | 12 | 130 |
| portrait-105-full | 13 | 191 |

All four portrait trials see part of the vial at every sample. The 1.05 mm full-array trial clips the +10 mm Y case at 14 samples.
VGA assumes a 3.2 × 2.4 mm central crop resampled to 640 × 480. Full uses 3.84 × 2.4 mm at 1280 × 800.
Both use ideal equidistant projection restricted to forward rays. Verify the actual readout window, lens mapping, focus, image circle, entrance pupil, occlusion and throughput before changing the layout.

### Folded camera and ring placement trial

The unified sensor export supports two additional simulation profiles. Run the following with a new output directory outside the checkout.

```sh
.armothy-runtime/venv/bin/python Control/sim/teleop_record.py --workbench-sensors "$OUT" --wrist-profile h3-36-folded-oh3-oblique
```

Use `h3-36-folded` for the same wrist with the original vertical OH3. Both profiles use hand calibration 14 and horizontally reverse the portrait scan to compensate for the mirror. Unsupported rays outside the aperture are masked. The oblique trial moves both OH3 meshes and both optical centers to Y = −560 mm at Z = 980 mm and pitches the complete assembly +20° about X. The baseline remains 42 mm. The oblique calibration is overhead revision 4, while vertical remains revision 3. These are offline calibration identities only.

The static bench diagnostic uses a level patch at X = −100 ± 45 mm and Y = −350 ± 95 mm. Only time-matched ToF and stereo records are eligible. It fits a common radial bias and plane height from variation in ray direction, then checks agreement with the median stereo height. The diagnostic is unavailable without adequate common surface support. It cannot identify arbitrary calibration, angle or material errors. A flag above 2 mm is experimental. It does not correct the sensor, clear a rejected snapshot or authorize a grasp.

The v22 simulation screened a rear PCB face at station 36 mm, rotated −8° about J7 local +Y. The nominal camera used a 2.1 mm portrait pinhole and a first-surface mirror redirecting the central ray by 37.5°. The reflecting plane crosses the optical axis 7 mm in front of the assumed pupil. The 11.5 × 16.5 mm clear aperture is centered 2.1 mm along the mirror toward the jaws from that crossing. This is an offline trial. Keep the saved station 55 model and installed calibration distinct from it.

The fixed Ø28 × 50 mm vial was sampled at center, ±5 mm X and ±10 mm Y over 41 approach and closure configurations each. Exclude 26 of 205 poses where either the MuJoCo jaw box or the native jaw surface intrudes into the stationary vial. Even the centered nominal 28 mm gap had about 0.016 mm intrusion. Contact dynamics and grasp success remain untested.

* At least one visible vial sample per sensor occurred in 179/179 remaining poses, versus 145/179 at station 55 with zero ring rotation and a 60° fold. Both placement and mirror angle changed.
* Only 64/179 had any valid simulated ToF hit with clear sight to the same surface point from the reflected camera and thermal array, inside both fields and with the nearest thermal ray also hitting the vial. None of the 34 retained poses from the final approach endpoint through closure met that condition.
* During closure, separate surface observations may support an object estimate. Keep their origins, times, uncertainties and visibility masks separate. Directly applying the range or temperature of one face to a hidden face is unsupported.

The trial uses ideal geometry, provisional apertures and a stationary target. Validate the actual pupil, mirror support, focus, thermal footprint, optical leakage, cable clearances, synchronized observations and moving contact before selecting the mounting station.

### Dynamic free-vial benchmark

Run from the repository root with the project Python. All modes use the same nine initial positions, simulated joint bias compensation and free vial. The first keeps the nominal target. The second fits the known 14 mm radius to simulated sidewall measurements, then refines the nearby grasp pose while retaining the original orientation. Unsupported fits stop the benchmark before descent.

```sh
.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --nominal
.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --grids 3
.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --multiview
```

The third mode uses oblique OH3 and folded H3. At the final grid time, three simultaneous simulated mono8 images and ideal robot masks provide independent silhouette fits of a uniform upright 28 × 50 mm cylinder on the table. The center patch must sample the object near nominal XY. A candidate needs 55% unmasked projected area, 85% visible silhouette intersection over union and a center within 12 mm of the nominal pick. Stop before descent if any fit is unavailable or any two XY estimates differ by more than 1 mm. Average the two OH3 estimates, then weight that result, H3 camera and ToF equally. These are simulation heuristics. Keep the inferred center separate from measured depth. The trial freezes physics for image acquisition and does not update the target after hover.

The default uses three grids at 66, 134 and 200 ms during a stationary hover. Each grid uses its own joint feedback. Average only zones supported throughout the window. Reject timing gaps, stale last samples and median world displacement above 1 mm. This screen can miss motion and systematic range bias. Use `--grids 1` for the single-frame comparison. Six and nine grids extend hover to 400 and 600 ms respectively. These are stationary-object experiments.

The reported closing error measures the simulated TCP relative to the initial requested grasp point 40 mm above the table. The vial can move during closure. The bilateral count samples both jaw contacts at 20 Hz over 1.5 s of lift and hold. The contact model uses box proxies with compliant limits. Record gap overshoot separately. The trial assumes an isolated, upright cylinder at a known table height and uses ideal joint measurements. It does not exercise the physical control stack, transport, thermal registration or dense stereo matching. Keep the station-36 trial isolated from hardware commands.

Before calibration the vision workbench checks the saved v22 export identity and all seven compiled joint frames against the observation model. The compact controller has a different wrist rotation and different pivots. Its zero-pose TCP differs by 145 mm along Y. Retain the cross-stack failure until the physical geometry and controller agree. Replays without declared geometry are unverified reprojections.

### Disturbance during descent

Run `.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --push 14` and repeat with `--push -14` and `--push 0`. Each pair begins with the same multiview hover fit. At 300 ms a 50 ms force along X acts 22 mm below the vial center. Its magnitude is mass times the supplied acceleration in m/s². The first run retains its hover aim. The second checks all three images and one fresh range grid nine times at approximately 15 Hz over the first 600 ms of descent. The fixed OH3 crops and quarter-sampled H3 rays use correspondingly adjusted intrinsics. Only the simulator owns the applied force and reference object pose.

Two successive combined positions within 0.5 mm allow a correction. Changes over 0.25 mm blend into the approach over 200 ms. Large shifts over 1 mm after 500 ms of descent or loss of stable agreement at the final check terminate the offline trial. Later movement through closure and lift remains uncorrected. Simulation time stops for computation. This does not establish a hardware stop behavior, a 15 Hz processing rate or support for continuously moving targets.

The score compares the planned XY and preclosure TCP with the vial's XY at 750 ms and a 40 mm grasp height. Check contact timing and settling again for any change in force or geometry. The reported lift is displacement from the initial vial center. The 30 contact samples span the lift and hold.

### H3 retention monitor in the simulator

Run `.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --retention 0.5` for a multiview grasp with a simulated downward force of 0.5 N from 3.55 to 3.75 s. Use 0 for the control. The other supported forces are 0.15, 0.3 and 1 N. These are sensitivity probes of the MuJoCo contact model. No load rating follows from them.

After descent, the monitor samples the folded H3 image and registered 54 × 42 grid together at 15 Hz in simulation time. It uses the last three stable postclosure samples as a reference. Wrist joint feedback and the v22 calibration place range points relative to the tool center. The near region is a 15.5 mm radius cylinder from 36 mm below the TCP to its height. The image reference uses every fourth pixel along both axes and assumes a uniform cap centered 10 mm above the TCP.

* `consistent` means the observations remain similar to the reference. Grip force and actual jaw contact remain unknown.
* `changed` includes a greater than 5% outline area change. Occlusion, lighting and motion can all cause it.
* `loss_candidate` requires less than 70% brightness agreement on the visible template, a median range increase over 10 mm across valid reference zones and fewer than 35% of the original near-zone count. Two consecutive candidates latch `lost` for this trial.
* `unknown` withholds a new verdict for missing support. A gap over 70 ms clears the reference. A previously latched loss persists.

During lift and hold, `optical_motion` adds camera samples between the 15 Hz paired observations. Each additional render uses a separate MuJoCo state at the live joint and object positions. The 30 Hz advisory measures the displacement of the visible left outline from the closure template. At least 30 shared rows and a 30–36 ms interval are required for velocity. A positive shift of at least two sampled pixels and a median rate of at least 45 sampled pixels/s raise a warning. Units refer to the quarter-sampled image. Null means unavailable. Optical warnings never increment the two-observation loss counter or trigger corrective motion.

The contact score uses a separate pose calculation every 2 ms during lift and hold. Compare `first_contact_free_step_s` with `first_five_free_steps_s`, the start of the first run of five consecutive samples with neither jaw touching the vial. The five-sample criterion is a diagnostic for intermittent gaps. The legacy `first_contact_free_sample_s` uses only the 20 Hz output samples and can miss early release. Compare both warning channels against the same trial. Acquisition times exclude host computation and transport. To vary force timing, use `retention_trial(bench, 0.4, onset=3.05)` with the oblique workbench. Force is applied for 200 ms starting on the first physics step at or after onset.

These thresholds were developed on the same simulated vial and load cases. Validate independently before use. The monitor observes only. It sends no corrective grip commands. Contact samples and final vial position are separate scoring outputs. A range shift measures what the same rays now encounter, which may include the table. It does not measure how far the vial fell.

Run `.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --retention 1.0 --compare-rates` for nested 30, 60 and 120 Hz wrist sampling during lift and hold. Each rate uses the same physics replay and the same quarter-sampled 640 × 480 region starting at (448,160) in the corrected full frame. Range stays at 15 Hz. The advisory excludes readout, transmission and processing delays. At 1 N the first sustained gap starts at 3.568 s and even the 120 Hz warning arrives at 3.576 s. Camera firmware, crop calibration and sustained Pi 5 delivery remain unverified.

### Close-focus selection for the station 36 trial

Keep the full sensor field during approach. Compare 60 and 70 mm focus settings on a wide M12 lens before locking focus. With the 37.5° fold, the vial rim spans 43–101 mm axial depth at closure and 122–179 mm at hover. The five XY offsets (center, ±5 mm X, ±10 mm Y) each use 31 approach positions including endpoints and ten closing steps to a 28 mm gap. The ideal 2.1 mm projection fits both rims in 205/205 poses, 3.6 mm in 127/205 and 6 mm in 16/205. This checks detector bounds only. Measure edge sharpness through the mirror, field distortion, occlusion and actual barrel clearance before selecting OPT2. Use the installed lens calibration for the full frame and any crop.

Run `.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --retention 1 --compare-rates --lens 65 2.4 1` to include defocus and motion in the retention images. Arguments are focus in mm, f-number and exposure in ms. Repeat with 200 mm focus. With the legacy --lens option alone, hover and descent remain ideal. The dedicated focus profiles below apply optics throughout guidance. The renderer averages eight finite pupil samples at two times within the preceding physics step. The end of that step is the reported observation time. It extrapolates backward with constant terminal velocity, keeps the chief-ray calibration fixed and rejects pixels masked at any sample. The estimator receives no object identity or ground-truth depth. This model omits measured distortion, breathing, photon noise, diffraction and exposure-dependent brightness. It cannot select a production lens.

At 1 N and 120 Hz the simulated 65 mm focus gives one sampled pixel of median edge displacement at 3.566 s. The 200 mm setting gives two at the same time. The threshold changes the first alert from 3.576 to 3.566 s even though the physics is identical. The first contact gap at 3.552 s precedes both. Require measured subpixel edge stability and false-alarm testing before relying on an alert.

### H3 close-focus candidate and mirror clearance

OPT2 is a sourcing study. The [CIL821](https://commonlands.com/products/short-2mm-m12-lens) M12C650 variant has an IR cut filter. Verify ToF rejection spectrally and with the emitter operating. The vendor page showed two US units of that variant on 2026-12-12. Confirm availability and assembly dimensions before release. Do not substitute the NIR variant without a separate optical test. The KiCad CIL914 catalog envelope and simulated cap datum are historical references. Neither represents a verified CIL821 assembly. Obtain the M12C drawing, installed entrance pupil at close focus, calibrated field mapping, thread engagement and measured sharpness over the grasp volume before changing the assembly model.

The [CLA021-LCP](https://commonlands.com/products/m12-lens-mount-20mm-spacing-cla021) STEP at H7 has 20 mm axis spacing and a 7.25 mm body height. Resolve the 7.4 mm catalog height before fixing the focus stack. H7 and H8 are 20 mm apart. No change to these holes follows from the aperture study.

A v22 simulation sensitivity study used the station 36 pose and the same five vial offsets. Of 205 configurations, 26 interfered with the jaw mesh or proxy. For the remaining 179, trace 360 points on each vial rim and both jaw proxy tip centers through 32 perimeter samples of a circular 2.1 mm f/2.4 entrance pupil. Recess the pupil from the assumed cap plane along the optical axis while keeping the mirror fixed. With 2 mm recession the 37.5° trial admits every sampled ray in 105 poses. A 38° ray deflection with the mirror crossing 10 mm ahead of the cap and an 11.5 × 20 mm clear aperture centered 0.25 mm toward the jaws admits all 179 at sampled recessions of 0, 0.25, 0.5, 0.75, 1, 1.5 and 2 mm. At 2 mm the minimum sampled edge reserve is 0.33 mm. At 3 mm only 155 poses retain all rays. The nearer aperture edge is just 0.78 mm ahead of the assumed cap plane. Check mirror substrate, mounting, jaw motion, optical window and enclosure before adoption.

This is an aperture screen only. It includes hidden points, assumes an ideal pupil and omits scene occlusion, focus quality, lens barrel clipping and real distortion. Keep calibration 14 tied to the original 37.5° trial. A different fold requires new camera calibration and a fresh multisensor replay.

### Remaining qualification

1. Recheck fabrication tolerances, CSP paste, local via escapes, sensor rails and power sequencing. The six-layer route has In1 and In4 ground references and In3 with a local DV1V2 region. HP_SW and MAIN_SW use 0.508 mm. HP_CORE, VIN5 and V1V8 retain 0.10 mm sections. Verify DC and transient limits or rebuild those paths.
2. Retune the high-speed pairs before release. Planar copper length in mm from saved routing, excluding via barrels, is USB P/N 20.24/16.47, CSI D0 25.37/22.26, D1 19.77/19.61 and clock 20.34/20.68. D1 has asymmetric transitions. No impedance or timing acceptance follows from basic DRC.
3. The STEP assembly has 325 solids. The Ø66 cylinder has zero volumetric intersection. The U30 tab overlaps the flange within its own model by 0.02373 mm³. The two J2 pins intersect the rigid board model by 0.06157 mm³ total. Check the [JST PH drawing](https://www.jst-mfg.com/product/pdf/eng/ePH.pdf), clinch, actual finished holes and insertion fit before assembly. Retain nominal 0.75 mm holes pending evidence. Sweep the actual wrist, jaw cartridge, enclosure, harness and screw access. Do not infer installed clearance from the bare opening.
4. Test at 200 mm and near contact with measured aperture geometry, field of view, focus, thermal drift and per-assembly timing and calibration. Update simulation from the installed revision. Keep the existing incompatible carrier disconnected.

### Moving mirror trials in the v22 workbench

Run from the repository root with the simulation interpreter. The examples exercise separate paths. The recorder runs simulated AVIS transport and host reconstruction with pinhole rays. The retention trial uses finite-aperture wrist crops during manipulation and scores contact independently of the image observer. It omits transport latency.

```sh
.armothy-runtime/venv/bin/python Control/sim/teleop_record.py --workbench-sensors "$HOME/.codex/artifacts/armothy-v2/h3-$(date +%s)" --wrist-profile h3-36-m20-r2-oh3-oblique
.armothy-runtime/venv/bin/python Control/sim/h3_grasp.py --wrist-profile h3-36-m20-r2-oh3-oblique --retention 1 --compare-rates --lens 65 2.4 1
```

| Wrist profile | Simulated hand revision | Clear length | Deflection | Crossing from cap | Pupil recession |
|---|---:|---:|---:|---:|---:|
| h3-36-folded-oh3-oblique | 14 | 16.5 mm | 37.5° | 7 mm | 0 mm |
| h3-36-m20-oh3-oblique | 15 | 20 mm | 38° | 10 mm | 0 mm |
| h3-36-m20-r2-oh3-oblique | 16 | 20 mm | 38° | 10 mm | 2 mm |
| h3-39-m20-r2-oh3-oblique | 17 | 20 mm | 38° | 10 mm | 2 mm |

All four use oblique OH3 revision 4. Revision 17 translates the entire ring 3 mm forward from revision 16. The entrance pupil positions are hypotheses. Keep the physical installation unassigned. New workbench NPZ samples carry the episode calibration hash. Regenerate older episodes for learning_samples, which rejects unbound or mixed calibration data.

For revisions 14–16 at 65 mm focus, f/2.4 and 1 ms, three separate simulated grasps per profile used the same initial task and load schedule with vision-dependent corrections. Their realized trajectories can differ. All no-load grasps remained consistent without warnings. At 0.5 N, the first 60 Hz warning preceded five consecutive contact-free steps (timed at the start of that interval) by 46, 46 and 38 ms respectively. Each first warning followed an earlier brief contact interruption. At 1 N, warnings were 16 ms late at 60 Hz and 8 ms late at 120 Hz for every profile. All loaded trials lost the vial. These are diagnostic warnings without automatic recovery. Keep the original profile as the comparison baseline.

### Wrist focus during grasping (simulation only)

Run `Control/sim/h3_grasp.py --multiview --wrist-profile h3-39-m20-r2-oh3-oblique` and repeat with the 36 mm station. Both maintained bilateral contact throughout nine scripted unloaded lifts each. Revision 17 has no loaded qualification. Neither station had a common camera, thermal and ToF surface sample during closure in the centered guided runs. Associate observations at object level where supported. Never transfer one face's temperature or depth onto another.

For one centered 28 mm vial per station, sample the first visible vial hits every fourth row and column at 50 ms intervals. Use optical axial depth z from the virtual pupil, focus distance u, both in mm, and ideal defocus diameter in pixels = 2.1² × |1/z − 1/u| / (2.4 × 0.003 × (1 − 2.1/u)). Pool hits within each phase. This weights larger apparent target areas more heavily. The figures exclude diffraction, lens aberrations, motion blur and assembly tolerances.

| H3 simulation | Median closure depth | Closure p95 blur at 50 / 65 / 200 mm focus | Hover p95 blur at the same settings |
|---|---:|---:|---:|
| 16 | 50.8 mm | 0.58 / 3.18 / 9.54 px | 7.90 / 4.90 / 1.79 px |
| 17 | 48.1 mm | 1.05 / 3.96 / 10.31 px | 7.81 / 4.81 / 1.88 px |

Test 50 mm close focus for final contact against 65 mm for continuous approach. Retain wide coverage. Verify the overhead handoff before relying on the close setting. A focus adjustment cannot clear an obstruction. No PCB, holder or production lens change is implied.

### Dedicated close-range wrist profiles

Use the fixed 50 mm setting as the initial manipulation trial and 65 mm as the wider working-distance comparison. Both keep OH3 at revision 4. These are alternative focus locks on separate simulated assemblies. Do not switch focus on a fixed lens during a grasp.

| Simulated wrist profile | Hand calibration | Ring station | Focus |
|---|---:|---:|---:|
| h3-36-m20-r2-oh3-oblique-focus50 | 18 | 36 mm | 50 mm |
| h3-36-m20-r2-oh3-oblique-focus65 | 19 | 36 mm | 65 mm |
| h3-39-m20-r2-oh3-oblique-focus50 | 20 | 39 mm | 50 mm |
| h3-39-m20-r2-oh3-oblique-focus65 | 21 | 39 mm | 65 mm |

Run from the checkout with a fresh output directory. The physics recording uses centered 1 ms simulated wrist exposures at 30 Hz. The grasp benchmark uses trailing 1 ms exposures to avoid future feedback. Both use eight pupil samples, two time samples and f/2.4. The benchmark samples a reduced grid during descent. Its 120 Hz crop is a simulation sensitivity study. Real sensor throughput is unqualified.

```sh
profile=h3-36-m20-r2-oh3-oblique-focus50
python_bin=.armothy-runtime/venv/bin/python
"$python_bin" Control/sim/teleop_record.py --workbench-sensors "$HOME/.codex/artifacts/armothy-v2/$profile-$(date +%s)" --wrist-profile "$profile"
"$python_bin" Control/sim/h3_grasp.py --wrist-profile "$profile" --multiview
"$python_bin" Control/sim/h3_grasp.py --wrist-profile "$profile" --retention 0.5 --compare-rates
```

In one centered tracked trial per profile the unloaded vial retained bilateral contact for all 30 lift samples. Closure errors against the nominal target were 0.303, 0.291, 0.306 and 0.298 mm respectively. These are four simulated results for a known target. They do not establish a percentile or real accuracy. Both 36 mm workbench exports preserved the same nine stereo clouds and produced four different wrist frames each. None of the nine records in either run met full snapshot criteria. Keep asynchronous observations separate.

An isolated retention comparison used revisions 16 and 17 with ideal approach and finite aperture from closure onward. At 0.5 N, changing 65 to 50 mm brought the first 60 Hz alert forward by 16 ms at both stations. At 1 N both alerts followed sustained separation by 16 ms. Every loaded trial lost the vial. No automatic intervention was enabled.

#### Assembly and validation

Set focus through the installed mirror using a structured target across 45, 50, 55, 60, 65, 75, 100, 130 and 200 mm optical depths. Reference the calibrated optical path, not the PCB face. Measure contrast and localization at the center and at the jaw-side edges, check mirror clipping and repeat with ToF active. For an ideal thin lens, extension from infinity is f²/(u−f). At 2.1 mm this gives approximately 92 and 70 micrometers at 50 and 65 mm respectively. The difference is about 16 degrees on a 0.5 mm pitch thread. This is only a sensitivity estimate. Establish the actual setting optically, verify thread engagement and clearances, then remeasure after focus lock, warmup and cycling. Store calibration by serial number and installed focus. The vendor specifies −19% TV distortion at a 6.7 mm image circle. Measure the mapping on the actual sensor before replacing the ideal projection. No minimum working distance is established by that specification.

### Single-array thermal startup

Retain one MLX90640ESF-BAB-000-TU at U30. The close-focus physics profiles run 125 ms of simulated thermal acquisition with the initial arm target held before starting the approach. The physics solver advances during this interval. Its end pose may differ from the cold-start run. The simulated 16 Hz chess stream places its second half at the first stereo midpoint. Its first half is 62.5 ms older. Subsequent pages follow the independent 16 Hz clock. The simulated 1 ms thermal window and phase alignment lack physical validation. The first wrist and ToF samples align with that frame and continue independently at 30 Hz and 15 Hz. Recorded feedback replay has no invented prehistory.

Read `thermal_observation.pages` in `sensor.snapshot_json`. For half h, unpack the 384 values in row-major order where (row + column) modulo 2 equals h. Centidegrees Celsius are signed. Null cells remain unknown. Each half has its own source, acquisition midpoint, exposure window radius, pose, age and motion bound. Count unique source records only. The host can withhold either half on startup, reset, invalid timing, missing poses or dropout. Two available pages do not imply simultaneous exposure, a valid current surface temperature or a complete fused snapshot. A physical implementation must wait for two identified measurements, not just a timer.


### Thermal visibility in the close-focus simulation

The host tests spatial assignments in `reconstruct.screen_thermal` before counting coverage. With `thermal.vertical_clearance_mm` enabled, each time-eligible thermal page needs mutually time-compatible ToF data. The screen compares stereo and ToF support and samples the ray against the range grid over a vertical interval from 60 mm to 6 mm above the ToF centroid at 1 mm steps. The 8 mm centroid tolerance and 2 mm range margin are simulation hypotheses. This screen cannot certify the untested segment, mixed pixels or missing foreground. `thermal_h_candidate` and `thermal_h_visible` are masks before and after screening, where h is 0 or 1. A support centroid is not the measured thermal ray intersection. Keep the original time-stamped ray even if its spatial assignment is withheld.

In the rev 18 close-focus replay the first aligned page had 374 valid readings, 231 stereo candidates and only two surviving table cells. No vial cells survived. The complementary page was too old for the current motion bound. This profile remains unqualified for closed-loop use.

### Camera-axis visibility check for E05

For the H3 revision 18 simulation with 50 mm focus and Fusion fork v22 meshes, the tool center projects to pixel (846.27, 399.50) at 59.995 mm virtual camera depth. It lies outside both rectified auxiliary grids. MuJoCo first hits and direct ray-triangle tests on the identified meshes agree on the following obstructions across 41 commanded jaw positions at 1 mm intervals.

| Path toward tool center | Obstruction |
|---|---|
| Virtual camera | Left grooved jaw at commands 0–2 mm. Clear at 3–40 mm. |
| U40 transmit and receive | Gripper housing at all tested commands |
| U30 thermal | Front retaining faceplate at all tested commands |

Intersecting the three ideal rectangular projection frusta gives first contact at 90.47 mm axial depth. At that limit the intersection has no area. The result excludes obstruction, aperture and sensor response. For the obstruction screen, sample pixels (8 + 16i, 8 + 16j) over the 1280 × 800 image, transform each virtual ray to the given depth, check mirror support and mesh visibility, require range ≥50 mm, and check both ToF lines plus thermal visibility. Of 4,000 directions per plane, the fully open command gave 0 at 50 and 65 mm, 32 at 95 mm, 72 at 100 mm, 142 at 125 mm, 124 at 150 mm and 99 at 200 mm. This is potential geometric overlap on an empty workbench approach with arm joints at zero. The denominator is the entire image grid. It does not establish textured target coverage, actual return quality, continuous physical travel or simultaneous visibility of an installed object.

Keep E05 open. Aiming the sensors alone cannot clear the fixed housing. Check surface visibility at approach and contact separately after any change. Recheck the real assembly before release.

### Vial visibility comparison for E05

These are optical hypotheses only. The saved KiCad board retains its original footprints. For the Fusion v22 replay, compare the revision 18 camera model at 80 recorded poses of a 28 mm diameter, 50 mm tall vial. Hold the camera and the entire gripper mechanism fixed relative to their recorded positions. For radius r = 48 or 52 mm, place the U40 receiver at 17° and U30 at −33° around the wrist. Use wrist coordinates (r sin θ, −54, r cos θ) mm. Rotate each forward axis by the shortest rotation from −Y toward (0, −88, 0) mm, rotating the transmitter rigidly with the receiver. These angles require a mounting solution beyond footprint rotation.

Count distinct thermal cells for which a valid vial ToF center return at ≥50 mm has a clear transmitter path, unobstructed visibility from both camera and thermal, camera mirror support, and a nearest thermal center ray hitting that vial. Use ideal rectified rays, all thermal cells and simultaneous frozen poses. This does not test chess timing, mixed cells, calibrated accuracy or live tracking.

| Trial | Poses with any shared cell | Closing poses | Distinct cells during closure | Maximum package radius |
|---|---:|---:|---:|---:|
| Existing | 16/80 | 0/14 | 0 | — |
| 48 mm | 80/80 | 14/14 | 85–88 | 60.09 mm |
| 52 mm | 80/80 | 14/14 | 151–156 | 64.17 mm |

The nominal PCB radius is 54 mm. Moving the existing package meshes with the trial optics reproduced the aperture-only counts. No attachment geometry, routed connection or tolerance allowance was included. The 52 mm solution has better closure coverage in this single trajectory and a larger radial envelope. No optical placement is released. Check off-center and moving targets, package clearances, the actual mounting method, illumination cones, pose uncertainty and thermal stability before selecting geometry.

### Controlled E05 replay

MuJoCo v22, H3 simulation revision 18. At 2.00 s the nominal wrist ToF has 112 in-range vial returns. All 112 rays from the virtual camera to those points encounter the vial closer to the camera. From the thermal origin, 100 encounter nearer vial geometry and 12 encounter the tool. A wider image alone cannot expose those points. Over the 14 closure poses, moving just U30 or just U40 to the 52 mm radius, 54 mm forward trial yields zero shared returns in either case. Moving both gives 386–395 shared returns per pose. Returns can share a thermal pixel. With only one chess parity sampled, the geometric ceiling during closure spans 73–75 even or 78–81 odd cells. No temperatures or time synchronization are inferred.

Of 324 frozen object poses, 12 place a 28 × 18.2 mm box rotated 30 degrees and offset laterally by 4 mm into a jaw mesh. All 12 clear when centered or separately when the rotation is removed. These impossible starting poses are recorded separately from visibility. The other 312 include suspended targets with equal top height. At a modeled 50 mm range cutoff both R52 stations (54 and 51 mm forward) cover at least one cell in each parity in 312/312. Requiring four per parity leaves 310 and 301 cases respectively. Raising the cutoff to 53 mm leaves 309 and 312 cases with any cell across both parities combined. In a separate 144-case tabletop sample at nominal cutoff, the original geometry covers 18 cases and each trial covers 144 by the latter metric. These are sampled sightlines with ideal apertures. Mechanical support, electrical feasibility, dynamic tracking, finite integration and alignment uncertainty remain open.
