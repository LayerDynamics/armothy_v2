# Armothy Real Firmware + Physics Simulator (`Control/sim`)

Runs the **exact C++17 firmware core** (`Control/esp32/include/armothy_core.hpp`) compiled natively with `clang++`/`g++`, coupled to a 7-DOF MuJoCo rigid-body physics plant (`ur6dof` / `workbench`, or the legacy 2-DOF `j1_j2` Lagrangian dynamics fallback) behind a **real POSIX PTY** (`/dev/ttysXXX` on macOS, `/dev/pts/X` on Linux) or an in-process transport fallback when PTY names are unavailable.

## How It Works
1. `Control/esp32/include/armothy_core.hpp` is compiled verbatim into both the ESP32 PlatformIO binary (`Control/esp32/src/main.cpp`) and `Control/sim/libarmothy_fw.dylib` (`Control/sim/armothy_sim_bridge.cpp`, built on demand for the host architecture).
2. `run_sil.py` opens a real POSIX PTY and steps the C++ firmware + physics plant at 1 kHz:
   - Every C++ `STEP`/`DIR` pulse drives the simulated `J1–J7` actuators (`6:1`, `36:1`, `4:1`, `24:1`, `4:1`, `4:1`, `1:1`) plus the equality-coupled `24BYJ-48` parallel-jaw gripper.
   - Physical joint angles generate real Gray-code A/B optical encoder edges (`36`-slot on `J1/J2`, `24`-slot on `J3–J7`) and mechanical home-switch signals fed directly back into the C++ firmware (`J1/J2`) and Pi 5 GPIO controller (`J3–J7` + home switches).
   - Dropping `EN_GRAVITY` causes gravity-loaded pitch axes (`J2/J4/J5`) to physically fall under gravity; `FAULT_HOLD` keeps `EN_GRAVITY` energized so the arm holds its pose.

## Run Interactive Simulator

Ordinary `workbench` launches, teleoperation camera previews, policy previews,
and the default offline workbench export load the current H4 wrist and OH4
overhead geometry. H4 uses the 36 mm station and -8 degree ring tilt; OH4
uses the 20 degree overhead fixture. Historical H3/OH3 optical studies select
their switches or wrist profiles explicitly.

**Sensor physics boundary:** these sensor meshes support rendering and ray
queries. H4 has zero modeled mass and its contacts are disabled; overhead
sensor contacts are also disabled. Payload mass, inertia, sensor-to-scene
contact behavior, mounting strength, and installed optics remain unqualified.
Simulated grasp scores do not qualify the sensor payload or physical robot.
The plant exposes these limits in `sensor_physics`.

```bash
# Uses MuJoCo automatically if installed (defaults to 7-DOF workbench in CLI, ur6dof in ArmothySilRunner)
.armothy-runtime/venv/bin/python Control/sim/run_sil.py

# With live 3D MuJoCo viewer (use mjpython on macOS; python3 on Linux)
.armothy-runtime/venv/bin/mjpython Control/sim/run_sil.py --physics mujoco --model workbench --viewer
```

Then connect the unmodified Pi 5 CLI or ROS 2 bridge to the printed `/dev/ttysXXX` path:

```bash
python3 Control/firmware/commission.py --port /dev/ttysXXX home ALL
python3 Control/firmware/commission.py --port /dev/ttysXXX sync-move 45 30
```

## Run Automated End-to-End Verification

```bash
.armothy-runtime/venv/bin/python tools/verify_control.py
# The same current-PCB stage, without unrelated firmware/frontend checks:
.armothy-runtime/venv/bin/python tools/verify_control.py --only-geometry
```

The standard verifier runs pytest for current PCB launch/clearance checks,
source/STEP provenance failure cases, and H4/OH4 behavior tests. Historical
unittest coverage also remains in full verification.

## Refresh current PCB geometry

```sh
.armothy-runtime/venv/bin/python tools/export_vision_pcbs.py
PYTHONPATH=/Applications/FreeCAD-26.3RC1.app/Contents/Resources/lib \
  /Applications/FreeCAD-26.3RC1.app/Contents/Resources/bin/python -B tools/vision_pcb_meshes.py
```

The first command invokes KiCad for the current boards and creates
`.step.source.json` product receipts binding board and STEP hashes. The mesh
exporter checks those receipts before loading CAD or writing meshes. Editing
a PCB and re-running only the mesh command is rejected. Runtime also verifies
the receipt and the mesh manifest; interrupted refreshes fail closed.

The ordinary `teleop_record.py --demo-gif` run currently reaches waypoint 6
and reports `fault_hold_active` with both current and historical sensor
geometry. This full-demo failure is separate from sensor selection and must
not be reported as a successful transfer.

## H4 offline vial transfer

Run from the project root with the simulation environment.

```sh
export PATH="/opt/homebrew/bin:$PATH"
.armothy-runtime/venv/bin/python Control/sim/h4_place.py --offset 3 -4
```

The two offset arguments move the initial vial in millimeters. Use
`--output /absolute/path/to/new-file.npz` to keep the 20 Hz trajectory,
final overhead pair, mask, fitted XY and score. The file must be new.
`--tof-only` ablates the approach cameras. Final inspection still requires stereo.

This benchmark uses the v22 workbench, H4 macro optical proxy, known upright
28 × 50 mm cylinder, fixed pick station and calibrated tray top at Z = 8 mm.
The multiview approach uses simulated hand range, wrist and overhead images.
Transfer follows joint targets with ideal bias compensation. After release the
arm lifts and rotates 15 degrees away for inspection. A fresh stereo silhouette
fit must find a single candidate within 5 mm of tray center and agree with
simulation XY within 1 mm. Physics independently scores lift, two-jaw contact,
tray support, release, withdrawal and the final half second of stability.
Checks sample at 20 Hz and cannot exclude shorter transients.

Tabletop fits from the H4 host replay assume Z = 0. Keep those model estimates
separate from measured disparity and from the tray inspection, which uses
the known support height. This task bypasses the firmware bridge and policy
pipeline. It exercises no hardware and provides no real-world motion approval.

During lift and transfer the H4 trial checks a wrist crop and range grid
at 15 Hz. A changed or unavailable grip signature interrupts the simulated
trajectory and observes the held joint command for another 0.8 seconds.
Use `--load-n 0.8` to exercise a failed transfer. A failed task exits with
status 1. This tests detection, without promising recovery of the object.

Run `Control/sim/texture_trial.py` with the same interpreter to compare
block matching and semi-global matching on identical simulated geometry.
The added projector is hypothetical. The test compares pixel error against
simulation geometry, independently of perceived confidence. The H4 host's
scene_range_faces field instead indexes measured cloud vertices in each
eligible raised ToF patch. Triangle interiors are estimated. Missing samples,
inconsistent neighboring surfaces and incomplete cells leave holes.

### OH4 color inspection

Run `.armothy-runtime/venv/bin/python Control/sim/h4_place.py --oh4-rgb`
for the OH4 overhead and H4 macro trial. This selects the OH4 KiCad STEP
meshes and the third optical frame, with an ideal 52 degree vertical field
at VGA and equal pupil heights. The RGB camera sits 24 mm from the stereo
midpoint, along the board extension. Full VGA frames check color at hover and after
retreat. The trial also saves a 320 × 240 center crop every 50 ms of simulated
time in rgb_crops, with aligned projections and observations in rgb_events.
The known red vial must track within nine pixels of its predicted bearing.
During transport the prediction assumes an upright grasp and ideal tool pose.
Two nearby fragments can count together only while held with yellow jaw
pixels between them. This scene-specific heuristic cannot disambiguate all
lookalikes. Release requires three consecutive matches while lowering and
a consistent H4 retention sample no older than 69 ms. These asynchronous
checks do not establish simultaneous exposure or real-time throughput. The simulated station task expects red and fails
closed on a missing or ambiguous color. The detector operates on pixel
values, without object IDs. The scene uses ideal diffuse colors, no Bayer
pipeline, rolling shutter, ambient illumination, color calibration or USB
timing. This is a separate simulation profile. The original OH3 path remains
available for comparative replay.

### Combined OH4 and H4 workbench recording

Run `.armothy-runtime/venv/bin/python Control/sim/teleop_record.py --workbench-sensors "$HOME/.codex/artifacts/armothy-v2/oh4-workbench-run" --oh4-rgb` with an unused output directory. This selects H4 macro and the oblique OH4 geometry. The physics example schedules RGB on every fourth VGA stereo trigger to coincide with the 15 Hz range opportunity. All times are simulated. This path exercises AVIS encoding, host reconstruction, learning_samples and the four-camera input contract. It leaves incomplete samples visible and withholds model input on failed sensor checks. The independent h4_place color tracker uses a different 20 Hz sampling schedule.

The combined OH4/H4 trial uses the experimental dominant-bench-v1 surface model. The host retains raw stereo and one-way zone comparisons, fits a near-level table from current stereo measurements, then checks measured support in both views. The surface tensor contains the fit-use mask, reverse visibility, residual, residual validity and three support coordinates in mm. Missing stereo correspondence leaves a valid ToF observation independent. Combined inputs at common triggers show sensor availability. They do not certify object coverage, grasp accuracy, physical synchronization or permission to move.

### Simulated manipulation challenges

Run `.armothy-runtime/venv/bin/python Control/sim/vision_tasks.py sort_green "$HOME/.codex/artifacts/armothy-v2/sort-green.npz"` with an unused output path. The cases left_slot and right_slot use prescribed destinations and shifted targets near another vial. The paired sort_red and sort_green cases share geometry and exchange the two vial materials. The camera selects the destination. The body identifiers stay fixed for scoring. At hover a synchronized simulated stereo silhouette and wrist range check require at least five stable cylinder intersections with at most 8 mm peak disagreement. The tasks use the direct offline sensor path, ideal feedback and a known 28 × 50 mm vial. They do not run a trained policy or physical USB acquisition.

In range_bias and lost_view the expected response is an interruption. A passing command for those cases means the expected stop occurred. The task success flag remains false. The score checks sampled bystander displacement at 20 Hz. This is not a continuous collision analysis.
