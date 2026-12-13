# Armothy

A 3D-printed 6-DOF robot arm and parallel gripper built from spare 3D printer parts.

![Armothy 6-DOF Hero Render](Docs/media/armothy-6dof-hero-cutout.png)

Nothing is printed, wired, or powered up yet. The canonical Fusion v34 design contains the compact J3/J4 reorientation at the existing joint center and the serviceable J5 M8 steel-journal cartridge, with smooth cylindrical housings and no projecting fastening flanges. J5 passed 73 native poses and six sampled service-removal routes; the installed original J3 +135° / J4 +110° fold passed across all 84 printed instances. All six original output limits remain enabled. The J1/J2 release screen passed all 867 sampled poses with zero unresolved printed intersections. Current v34 print inputs are installed and checked: 67 STEP parts, 65 standalone F3D parts and the full assembly archive, totaling 84 printed pieces. Orca slicing is user-owned; the manifest is awaiting_user_slicing and existing Orca jobs are preserved. The simulation visuals also use saved v34 geometry (401 occurrences / 1,903 body meshes), with seven registration/coverage tests passing. CAD checks do not establish physical fit, switch operation, cable travel or powered load capacity.

## About the build

I'm building this out of parts I already had from an old Ender 3 Pro and a few extra steppers (NEMA 17s, A4988 drivers, cheap H2010/LM393 optical sensors, stock endstops, a 24 V MeanWell PSU, an ESP32, and a Raspberry Pi 5) rather than buying servos or magnetic encoders. All the printed parts fit on a Bambu Lab P1S (256 × 256 × 256 mm).

Every joint has its own printed coaxial planetary gearbox, 96-slot optical disk, two optical sensors, and an endstop inside the housing, with wires routed through hollow bores in the links. The electronics all fit in the base (Pi 5, ESP32, six A4988s, buck converters, cooling fan, and a custom KiCad carrier board) with the 24 V PSU bolted underneath.

The ESP32 handles step timing in C++17 and watches a 1-second heartbeat from the Pi. The driver enable pins are split so if the Pi drops out or faults, the shoulder, elbow, and wrist pitch joints (J2–J4) stay powered and hold the arm up while the rest shut off. The Pi 5 runs the FastAPI backend, React 3D web UI, 6-DOF kinematics, J3–J6 encoders and switches, gripper, and two ADXL345 accelerometers.

The same ESP32 C++ firmware also compiles to run on a Mac or Linux host against MuJoCo over a virtual serial port, so I can test the web UI, ROS 2 Jazzy, and LeRobot ACT training on Apple Silicon (MPS) before printing.

| Base Plinth Electronics (Top Cutaway) | Plinth & Under-Mounted PSU (3D Cutaway) |
| :---: | :---: |
| ![Base Plinth Electronics Top Cutaway](Docs/media/armothy-plinth-electronics-top.png) | ![Base Plinth 3D Cutaway and MeanWell PSU](Docs/media/armothy-plinth-electronics-iso.png) |

| Wrist & Parallel-Jaw Gripper | Full 6-DOF Cross-Section |
| :---: | :---: |
| ![Wrist and Gripper Closeup](Docs/media/armothy-wrist-gripper-closeup.png) | ![Full 6-DOF YZ Cross-Section](Docs/media/armothy-6dof-yz-section.png) |

## Joints

| Axis | Motor | Drive | Range |
| --- | --- | --- | --- |
| J1 (Base Yaw) | Creality 42-40 | 6:1 coaxial planetary | ±180° |
| J2 (Shoulder Pitch) | StepperOnline 17HE15-1504S | 16:1 two-stage planetary (180 mm upper arm) | ±90° |
| J3 (Elbow Pitch) | StepperOnline 17HE15-1504S | 12:1 two-stage planetary (180 mm forearm) | ±135° |
| J4 (Wrist 1 Pitch) | StepperOnline 17HE15-1504S | 4:1 coaxial planetary | ±110° |
| J5 (Wrist 2 Yaw) | Creality 42-34 | 4:1 planetary (slip-on hub over stock 2GT pulley) | ±180° |
| J6 (Wrist 3 Roll) | Creality 42-34 | 1:1 direct (slip-on hub over stock 2GT pulley) | ±180° |
| Gripper | 5 V 24BYJ-48 + ULN2003 | Rack-and-pinion parallel jaws | 0–40 mm |

Pinouts, power rails, VREF setup, and the full BOM are in [Control/firmware/WIRING_AND_ARCHITECTURE.md](Control/firmware/WIRING_AND_ARCHITECTURE.md) and [Hardware/Electronics/ComponentList.md](Hardware/Electronics/ComponentList.md).

## Repo layout

| Path | Contents |
| --- | --- |
| [CAD/UR_Coaxial/](CAD/UR_Coaxial/) | Saved/reopened v31 Fusion archive and 62 native STEP inputs (79 copies); awaiting user-owned slicing, with the mechanical findings above still open |
| [CAD/fusion_print_map.json](CAD/fusion_print_map.json) & [Print/Orca/manifest.json](Print/Orca/manifest.json) | Bambu P1S print manifests across 3 filament plates |
| [Hardware/Electronics/](Hardware/Electronics/) | BOM and custom KiCad carrier board ([PCB/armothy_carrier/](Hardware/Electronics/PCB/armothy_carrier/)) |
| [Control/esp32/](Control/esp32/) | C++17 firmware core (`armothy_core.hpp`) and PlatformIO ESP32 project (`armothy-esp32-v4`) |
| [Control/firmware/](Control/firmware/) | Pi 5 GPIO driver, 6-DOF FK/IK, ESP32 serial bridge, wiring guide, and commissioning CLI |
| [Control/sim/](Control/sim/) | C++17 + MuJoCo PTY simulator (`run_sil.py`), teleop/dataset recorder, and policy evaluator |
| [Control/learning/](Control/learning/) | Apple Silicon (MPS) LeRobot ACT training script |
| [Control/web-portal/](Control/web-portal/) | FastAPI backend and React Three Fiber 3D web UI |
| [Control/ros2/](Control/ros2/) | ROS 2 Jazzy `armothy_bringup` package (URDF, MuJoCo XMLs, Gazebo/RViz configs) |
| [tools/](tools/) | Spec sync, verification scripts, CAD manifest check, and Pi 5 rsync deploy |
| [Docs/media/](Docs/media/) | CAD renders, motion GIFs, cross-sections, and carrier PCB renders |

## Running it

### Web UI + ESP32 firmware + MuJoCo simulator

This compiles the ESP32 C++17 code and connects it to MuJoCo over a virtual serial port (`/dev/ttysXXX`):

```bash
# Terminal 1: firmware + MuJoCo workbench sim
python3 Control/sim/run_sil.py --physics mujoco --model workbench

# Terminal 2: FastAPI backend + built React UI
cd Control/web-portal/backend
ARMOTHY_PORT=/dev/ttysXXX ARMOTHY_AUTOCONNECT=1 uvicorn app:app --host 0.0.0.0 --port 8080
```

Go to `http://localhost:8080`, click **Take Control → Home ALL**, and you can move all six joints and the gripper under gravity.

### Teleop & LeRobot training (macOS Apple Silicon)

The workbench scene (`Control/ros2/armothy_bringup/sim/armothy_workbench.xml`) has a tabletop, colored vials, a tray, and three cameras (`hero_cam`, `overhead_cam`, `wrist_cam`):

```bash
# Record teleop episodes and save a preview GIF
mjpython Control/sim/teleop_record.py --demo-gif

# Train an ACT policy on Apple Silicon (MPS)
bash Control/learning/train_act.sh

# Run a trained checkpoint closed-loop through the C++17 firmware + MuJoCo
mjpython Control/sim/eval_policy.py --checkpoint outputs/train/armothy_act/checkpoints/last/pretrained_model
```

### Local checks

```bash
python3 tools/sync_specs.py
python3 tools/verify_control.py
python3 tools/check_current.py
```

### Hardware setup (ESP32 + Pi 5)

1. Flash [Control/esp32/](Control/esp32/) to a 38-pin ESP32 DevKit in PlatformIO and wire the plinth following [Control/firmware/WIRING_AND_ARCHITECTURE.md](Control/firmware/WIRING_AND_ARCHITECTURE.md). Check the buck voltages, optical sensor levels, and A4988 VREF before plugging in motors.
2. Build the portal with `cd Control/web-portal/frontend && npm run build`, then run `tools/deploy-pi.sh --check-local` to verify build freshness and dependency inputs without contacting the Pi. Preview deployment with `tools/deploy-pi.sh --check`, then apply with `tools/deploy-pi.sh --apply`. Apply deletes obsolete application files, preserves excluded backend data and the Pi virtualenv, installs the backend/Pi requirements, checks Python dependency consistency, restarts `armothy-portal.service`, and waits for API readiness. Workstation `tools/`, `Hardware/`, CAD, print files and audit checklists are excluded. For first-time provisioning use `--apply --setup`; the local setup script is streamed over SSH, so `tools/` is not copied to the Pi. `ARMOTHY_PI_ROOT` must be a non-root absolute path without shell metacharacters or dot segments. A dry-run never installs dependencies or restarts the service.
3. Run `python3 Control/firmware/commission.py --port /dev/ttyUSB0 home ALL` on the bench, or install [armothy-portal.service](Control/web-portal/deploy/armothy-portal.service) to start the web UI on boot.
