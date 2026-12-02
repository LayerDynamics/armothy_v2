# Armothy — UR-Style Coaxial 6-DOF Robot Arm

**Armothy** is a modular, 3D-printed **6-DOF UR-style coaxial robot arm + grooved rack-and-pinion parallel gripper** built around a zero-dollar on-hand motor fleet, 100% internal optical sensing, an ESP32 C++17 real-time motion core (`armothy-esp32-v4`), a Raspberry Pi 5 + React 3D web portal, and a native **macOS Apple Silicon (MuJoCo + LeRobot MPS)** simulation and policy-learning stack.

![Armothy 6-DOF All-Internal Hero Render](Docs/media/armothy-6dof-hero.png)

## Internal Packaging, Plinth Electronics & Gripper Detail

| Base Plinth Electronics Bay (Top Cutaway) | Base Plinth & Under-Mounted 24 V PSU (3D Cutaway) |
| :---: | :---: |
| ![Armothy Base Plinth Electronics Top Cutaway](Docs/media/armothy-plinth-electronics-top.png) | ![Armothy Base Plinth 3D Cutaway and MeanWell PSU](Docs/media/armothy-plinth-electronics-iso.png) |

| Wrist & Grooved Parallel-Jaw Gripper | Full 6-DOF YZ Cross-Section (Internal Encoders, Switches & PSU) |
| :---: | :---: |
| ![Armothy Wrist and Gripper Closeup](Docs/media/armothy-wrist-gripper-closeup.png) | ![Armothy YZ Cross-Section Showing Internal Encoders and Switches](Docs/media/armothy-6dof-yz-section.png) |

## Hardware & Mechanical Architecture

All six joints (`J1–J6`) and the parallel-jaw gripper use **100% internal sensing and routing**—zero external encoder brackets, zero exposed limit switches, and all 49 unique printed parts (`66` total pieces) fit within the `256 × 256 × 256 mm` Bambu Lab P1S build envelope.

| Axis | Function | Motor | Reduction / Drive | Internal Sensing |
| --- | --- | --- | --- | --- |
| **J1** | Base Yaw (`Ø104 mm`, `±180°`) | Creality `42-40` | `6:1` coaxial planetary (`12T/24T/60T M1.0`), `19,200` µsteps/rev | Internal `Ø68 mm` 96-slot disk + `2× H2010/LM393` + Ender 3 home switch |
| **J2** | Shoulder Pitch (`Ø90 mm`, `±90°`, `180 mm` upper arm) | StepperOnline `17HE15-1504S` | `16:1` two-stage coaxial planetary (`18T M1.25`), `51,200` µsteps/rev | Internal `Ø50 mm` 96-slot disk + `2× H2010/LM393` + Ender 3 home switch |
| **J3** | Elbow Pitch (`Ø78 mm`, `±135°`, `180 mm` forearm) | StepperOnline `17HE15-1504S` | `12:1` two-stage coaxial planetary (`20T/30T M1.0`), `38,400` µsteps/rev | Internal `Ø40 mm` 96-slot disk + `2× H2010/LM393` + Ender 3 home switch |
| **J4** | Wrist 1 Pitch (`Ø68 mm`, `±110°`) | StepperOnline `17HE15-1504S` | `4:1` coaxial planetary (`18T M1.0`), `12,800` µsteps/rev | Internal `Ø30 mm` 96-slot disk + `2× H2010/LM393` + Ender 3 home switch |
| **J5** | Wrist 2 Yaw (`Ø66 mm`, `±180°`) | Creality `42-34` (intact 2GT pulley) | `4:1` slip-on printed GT2 hub, `12,800` µsteps/rev | Internal `Ø30 mm` 96-slot disk + `2× H2010/LM393` + Ender 3 home switch |
| **J6** | Wrist 3 Tool Roll (`Ø64 mm`, `±180°`) | Creality `42-34` (intact 2GT pulley) | `1:1` direct slip-on GT2 hub, `3,200` µsteps/rev | Internal `Ø28 mm` 96-slot disk + `2× H2010/LM393` + Ender 3 home switch |
| **Gripper** | Parallel Jaw (`Ø64 mm`, `0–40 mm` stroke) | `24BYJ-48` (`5 V` via `ULN2003` + LM2596 buck #1) | `12T M1.25` pinion (`43.46` half-steps/mm, `100 ms` auto-coil-off) | Internal `-Z` Ender 3 home switch inside `Gripper_Housing` |

- **Real-Time Safety (`armothy-esp32-v4`):** Split driver enables keep `PIN_EN_GRAVITY` (`GPIO 4`, covering `J2`, `J3`, `J4`) holding under `FAULT_HOLD` so the arm never drops under gravity, while `PIN_EN_OTHER` (`GPIO 23`) de-energizes non-gravity axes.
- **Compute & Plinth Electronics:** **ESP32 DevKit (38-pin)** real-time motion MCU + **Raspberry Pi 5 (8 GB)** host seated inside the base plinth, MeanWell `24 V` PSU bolted underneath `Base_Bottom_Plate` (cleared by `34 mm` foot rails), `2× LM2596` buck converters (`5.00 V` gripper rail + `3.30 V` dedicated logic rail), `6× A4988` drivers with a `4010` cooling fan, `ULN2003`, and `2× ADXL345` accelerometers (`0x53` base, `0x1D` upper arm).
- **3D Printing:** Bambu Lab P1S baseline (`0.4 mm` nozzle, matte black / matte yellow filament plates), tracked across `49` standalone `.step` parts (`66` pieces) in [CAD/fusion_print_map.json](CAD/fusion_print_map.json) and [Print/Orca/manifest.json](Print/Orca/manifest.json).
- **Build Status:** CAD, firmware, kinematics, and MuJoCo/web-portal simulation are verified on host; physical parts have not yet been printed, wired, or powered.

## Repository Layout

| Path | Description |
| --- | --- |
| [CAD/UR_Coaxial/](CAD/UR_Coaxial/) | Canonical Fusion assembly (`Armothy_UR_Coaxial_Modular_Full_6DOF.f3d`) and `49` standalone modular `.f3d`/`.step` parts across `parts/{base_j1,j2_shoulder,j3_elbow,j4_j5_j6_wrist,gripper,hardware}/` |
| [CAD/fusion_print_map.json](CAD/fusion_print_map.json) & [Print/Orca/manifest.json](Print/Orca/manifest.json) | Synced Bambu P1S print manifests grouped into 3 color-coded filament plates (`66` printed pieces) |
| [Hardware/Electronics/](Hardware/Electronics/) | Electronics BOM (`ComponentList.md`) and KiCad carrier board project (`PCB/armothy_carrier/`) |
| [Control/esp32/](Control/esp32/) | Shared C++17 `armothy-esp32-v4` motion core (`include/armothy_core.hpp`: `MOVE_ALL`, `GRIP`, `GRIP_ZERO`, gravity-safe `FAULT_HOLD`) and PlatformIO firmware (`src/main.cpp`) |
| [Control/firmware/](Control/firmware/) | Pi 5 joint configs, 6-DOF FK/IK (`kinematics.py`), Pi 5 GPIO encoder/switch/gripper driver (`pi5_gpio.py`), trajectory planner, safety supervisor, `ESP32` serial bridge, wiring guide, and `commission.py` CLI |
| [Control/sim/](Control/sim/) | Compiled C++17 + MuJoCo POSIX PTY simulator (`run_sil.py` with `--model j1_j2`, `--model ur6dof`, `--model workbench`), interactive teleop/recorder (`teleop_record.py`), and policy evaluator (`eval_policy.py`) |
| [Control/learning/](Control/learning/) | Apple Silicon MPS training script (`train_act.sh`) for LeRobot ACT policies on recorded MuJoCo episodes |
| [Control/web-portal/](Control/web-portal/) | LAN controller: FastAPI + 20 Hz WebSocket backend (`MOVE_ALL`, `GRIP`, `GRIP_ZERO`, `ARMOTHY_PI5_GPIO` integration) and React + `@react-three/fiber` matte-black/matte-yellow 6-DOF 3D twin |
| [Control/ros2/](Control/ros2/) | ROS 2 Jazzy `armothy_bringup` package (`armothy_ur_coaxial_6dof.urdf.xacro`, `armothy_ur_coaxial_6dof.xml`, `armothy_workbench.xml`, Gazebo Harmonic & RViz2 configs) |
| [tools/](tools/) | Spec sync (`sync_specs.py`), control/sim verification (`verify_control.py`), CAD/manifest validation (`check_current.py`), and Raspberry Pi 5 rsync deployment (`deploy-pi.sh`) |
| [Docs/media/](Docs/media/) | Current 6-DOF Fusion studio & cutout hero renders, plinth electronics cutaways, wrist/gripper close-up, and full YZ cross-section |

## Quick Start

### 1. Live 6-DOF Web Portal + Compiled C++17 Firmware + MuJoCo Simulator (macOS / Linux)
No physical hardware is required—the simulator compiles the exact C++17 ESP32 core (`armothy_core.hpp`) and couples it to MuJoCo behind a real POSIX serial PTY (`/dev/ttysXXX`).

```bash
# Terminal 1 — start the compiled C++17 firmware + 6-DOF MuJoCo workbench simulator
python3 Control/sim/run_sil.py --physics mujoco --model workbench

# Terminal 2 — start the FastAPI backend (serves API/WS and the built React 6-DOF 3D UI)
cd Control/web-portal/backend
ARMOTHY_PORT=/dev/ttysXXX ARMOTHY_AUTOCONNECT=1 uvicorn app:app --host 0.0.0.0 --port 8080
```

Open **http://localhost:8080**, click **Take Control → Home ALL**, and drive all 6 joints (`J1–J6`) plus the `0–40 mm` parallel-jaw gripper under `9.81 m/s²` gravity.

### 2. macOS Apple Silicon (M4 Pro / MPS) Teleop, Dataset Recording & LeRobot ACT Training
Armothy's workbench scene (`Control/ros2/armothy_bringup/sim/armothy_workbench.xml`) provides a tabletop with 3 colored vials, a target tray, and 3 cameras (`hero_cam`, `overhead_cam`, `wrist_cam`) for native Apple Silicon simulation and imitation learning—no NVIDIA GPU or Isaac Sim required.

```bash
# Record scripted or keyboard teleop episodes + render a MuJoCo preview GIF natively on macOS
mjpython Control/sim/teleop_record.py --demo-gif

# Train an ACT policy on Apple Silicon Metal (MPS) via LeRobot
bash Control/learning/train_act.sh

# Evaluate a trained policy closed-loop through the real C++17 firmware + MuJoCo plant
mjpython Control/sim/eval_policy.py --checkpoint outputs/train/armothy_act/checkpoints/last/pretrained_model
```

### 3. Run the Full Verification Suite
```bash
python3 tools/sync_specs.py
python3 tools/verify_control.py
python3 tools/check_current.py
```

### 4. Deploy to Physical Hardware (ESP32 + Raspberry Pi 5)
1. **Flash ESP32:** Open [Control/esp32/](Control/esp32/) in PlatformIO and flash to a 38-pin ESP32 DevKit (`460800` baud). Wire the `6× A4988` drivers, `ULN2003` gripper driver (`5.00 V` from LM2596 buck #1), `3.30 V` dedicated logic rail (LM2596 buck #2), internal `H2010/LM393` optical interrupters, and Ender 3 home switches per [Control/firmware/WIRING_AND_ARCHITECTURE.md](Control/firmware/WIRING_AND_ARCHITECTURE.md). Verify MeanWell `115V/230V` selection, buck output voltages under no load, `H2010/LM393` `OUT <= 3.3 V`, and A4988 `VREF` before connecting motors.
2. **Sync to Raspberry Pi 5:** Preview and apply the root-owned rsync deploy via `tools/deploy-pi.sh --check` and `tools/deploy-pi.sh --apply`.
3. **Bench Commission:** Run `python3 Control/firmware/commission.py --port /dev/ttyUSB0 home ALL`.
4. **Run LAN Web Portal on Pi 5:** Install [Control/web-portal/deploy/armothy-portal.service](Control/web-portal/deploy/armothy-portal.service) (`ARMOTHY_PI5_GPIO=1`) to serve the 3D controller at `http://<pi-ip>:8080` on boot.

## CAD & Printing Workflow
The canonical Fusion 360 assembly is **`Armothy - UR Coaxial 6-DOF All-Internal Complete`** in project `armothy_v2`, mirrored locally at [CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d](CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d). All `49` standalone `.step` parts (`66` total printed pieces) are mapped in [CAD/fusion_print_map.json](CAD/fusion_print_map.json) and [Print/Orca/manifest.json](Print/Orca/manifest.json) for batch slicing on a Bambu Lab P1S.
