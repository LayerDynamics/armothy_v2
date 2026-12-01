# Armothy — Agent Operating Rules (UR-Style Coaxial 6-DOF All-Internal)

Armothy is a physical 6-DOF UR-style coaxial robot arm + grooved rack-and-pinion parallel-jaw gripper built around a `$0` on-hand hardware fleet, 100% internal optical sensing, an ESP32 C++17 real-time controller (`armothy-esp32-v4`), a Raspberry Pi 5 (8 GB) host + React 3D web portal, and a macOS Apple Silicon (M4 Pro, 36 GB) MuJoCo + LeRobot MPS simulation/learning stack.

---

## 1. Canonical Project Sources & Boundaries

- **Canonical Fusion Cloud Document:** `Armothy - UR Coaxial 6-DOF All-Internal Complete` (Project: `armothy_v2`, Lineage: `urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw`).
- **Fusion Cloud Slot Limit (`10 of 10` Editable Documents Used):** Edit the canonical document **strictly in place**—never create new Fusion Cloud documents or duplicates.
- **Local Fusion Archive Mirror:** `CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d`
- **Standalone Printable Parts:** `CAD/UR_Coaxial/parts/{base_j1,j2_shoulder,j3_elbow,j4_j5_j6_wrist,gripper}/` (`.step` / `.f3d`), mapped in `CAD/fusion_print_map.json` and `Print/Orca/manifest.json`.
- **Real Electronics Reference Library:** `CAD/UR_Coaxial/parts/hardware/` (sourced from read-only legacy doc `Armothy - integrated J1 J2 upper arm`, lineage `urn:adsk.wipprod:dm.lineage:xcXe9Jv2QoW8wvwPsPKo2A`, and cloud component `stepper 24BYJ-48 kew`, lineage `urn:adsk.wipprod:dm.lineage:bsav-ttBQhOx21ApL7Nnjw`).
- **`Docs/` Folder Freeze:** Do **not** modify `/Users/ryanoboyle/armothy-v2/Docs/` until the user explicitly lifts the freeze.
- **No Contradictory Docs or Stale Content Moving Forward:** Whenever you make a change or discover any documentation, manifest, config, script, comment, or other repository content that contradicts the current 6-DOF design or latest changes, update it immediately so the repository stays consistent with the active version (flagging any contradictions inside `Docs/` until its freeze is lifted).
- **Full Session Handoff & Open Work:** Tracked in `HANDOFF_COMPLETE.md`.

---

## 2. Locked Hardware, Mechanical & Sensing Constraints

1. **$0 Extra Spend (Strictly On-Hand Hardware):** Never suggest buying additional ESP32s, external I2C expanders, expensive shaft encoders (`AMT102-V`), or canceled magnetic encoders (`AS5600`).
2. **100% Internal Sensing & Routing:** Zero external encoders, zero external brackets, zero exposed limit switches. All 6 joints use internal printed 96-slot disks + `2×` on-hand 3-pin `H2010/LM393` optical interrupters (`GND/OUT/VCC`, `3.3 V` logic) + `1×` internal Ender 3 Pro home switch; the gripper uses `1×` internal `-Z` Ender 3 Pro home switch inside `Gripper_Housing`.
3. **Locked 7-Motor Fleet & Coaxial Planetary Drives (`1/16` Microstepping):**
   - `J1` (`±180°`, `6:1` planetary `12T/24T/60T`, `19,200` µsteps/rev): Creality `42-40` (removable gear).
   - `J2` (`±90°`, `16:1` two-stage planetary `18T M1.25`, `51,200` µsteps/rev, `180 mm` upper arm): StepperOnline `17HE15-1504S` (`1.5 A`, `0.42 N·m`).
   - `J3` (`±135°`, `12:1` two-stage planetary `20T/30T M1.0`, `38,400` µsteps/rev, `180 mm` forearm): StepperOnline `17HE15-1504S`.
   - `J4` (`±110°`, `4:1` planetary `18T M1.0`, `12,800` µsteps/rev): StepperOnline `17HE15-1504S`.
   - `J5` (`±180°`, `4:1` planetary `18T M1.0` slip-on GT2 hub, `12,800` µsteps/rev): Creality `42-34` (keep pressed-on `2GT` pulley intact).
   - `J6` (`±180°`, `1:1` direct slip-on GT2 flange, `3,200` µsteps/rev): Creality `42-34` (keep pressed-on `2GT` pulley intact).
   - `Gripper` (`0–40 mm` symmetric grooved rack-and-pinion parallel jaws, `12T M1.25` `Ø15 mm` pinion, `43.46012` nominal half-steps/mm, `63.68395:1` actual ratio): `24BYJ-48` (`5 V` via `ULN2003`, `100 ms` auto-coil-off).
   - *(1 spare press-fit Creality `42-40` remains unused.)*
4. **ALL Electronics Must Be Modeled in Fusion (`Electronics:1`) Using Real Footprints:**
   - Real full-fidelity assemblies required: `existing_populated_pi:1` (Pi 5 + NVMe + case + fans, seated flush inside the `-Y` plinth port opening), `41 Saved MeanWell - directly bolted underneath:1` (bolted underneath `Base_Bottom_Plate`, cleared by `Base_Foot_Rail_Front/Rear` at `Z = [-34.0, 0.0] mm`), `2× 40 Saved LM2596 - open carrier` (`#1: 5.00 V` for `ULN2003`, `#2: 3.30 V` dedicated logic rail), and `6× 42 Correct A4988 Driver - user supplied` (red `35 V 2 A` `1/16` microstepping carriers with heatsinks).
   - Plus `ESP32_DevKit`, `ULN2003_Gripper_Driver`, `Star_GND_Power_Bus_Block`, `VMOT_100uF_Decoupling_Cap_Bank`, `IEC_C14_Fused_AC_Inlet` (`+Y` wall), `A4988_Cooling_Fan_4010` + intake/exhaust louvers, and `2× ADXL345` (`0x53` base, `0x1D` upper arm).
5. **Bambu Lab P1S Print Baseline:** `256 × 256 × 256 mm` envelope, `0.4 mm` nozzle, 3 walls, 3 top/bottom layers, 15% gyroid infill, 5 mm outer brim / 0.1 mm gap, matte-black / matte-yellow filament plates. Every printed part must be a clean single-body solid `<= 256 mm`. **Never suggest test-print coupons**—the printer is already calibrated.

---

## 3. Native Fusion 360 CAD Rules & macOS API Guardrails

1. **Browser Organization:** Keep all components organized under `Base`, `Segment`, `Electronics`, `Hardware`, and `Grip`.
2. **Mandatory Visual Verification:** After any CAD cut, layout move, or motion change, capture and **open/inspect** viewport screenshots (`client:view_file`) plus run live B-Rep interference and timeline health checks (`0` errors). Never claim a cut, fit, or render succeeded without visually inspecting it.
3. **Symmetric Gripper Coupling:** Maintain native `MotionLinks` coupling `Gripper Pinion (24BYJ48)` (`0–152.79°`) to `Gripper Left Jaw` (`0..+20.0 mm`, `+X`) and `Gripper Right Jaw` (`-20.0..0 mm`, `-X`, reversed). Keep matching `<mimic>` in URDF and `<equality>` in MuJoCo MJCFs.
4. **Physical Joint Limits:** Keep active rotation limits enabled on `J1–J6` (`±180°`, `±90°`, `±135°`, `±110°`, `±180°`, `±180°`).
5. **Critical Fusion macOS Python API Rules:**
   - **NEVER call `occ.deleteMe()`** on existing jointed occurrences (freezes Fusion's main thread). Hide superseded occurrences (`isLightBulbOn = False`) instead.
   - **ALWAYS call `design.snapshots.add()` (Capture Position)** after changing `occ.transform2` and BEFORE adding `asBuiltJoints`, or Fusion reverts pending transforms to `(0, 0, 0)`.
   - **ALWAYS set `participantBodies = [target_body]`** on `CutFeatureOperation` extrudes (or roll before existing features with `ef.timelineObject.rollTo(True)`), or Fusion cuts through adjacent electronics/bodies.
   - **Keep Fusion scripts fast (`< 8 s`):** Split heavy STEP imports, interference scans, and exports across short calls to avoid the ~25 s timeout.
   - **`ValueInput.createByReal()` always takes centimeters (`cm`):** `1.0` = `10 mm`.
6. **Keep Print Manifests & STEPs in Sync:** Whenever a printable body changes, export its `.step` to the exact filename referenced by `CAD/fusion_print_map.json` and `Print/Orca/manifest.json` (do not create mismatched duplicate filenames), and re-export `CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d`.

---

## 4. Electronics, Wiring & Firmware Rules (`$0` Split Architecture)

Full pinout and power distribution live in `Control/firmware/WIRING_AND_ARCHITECTURE.md` and `Hardware/Electronics/ComponentList.md`:

- **ESP32 DevKit (38-pin, `460800` baud USB-Serial to Pi 5, `armothy-esp32-v4`):**
  - Owns deterministic `10 kHz` hardware timer stepping for all `6× A4988` (`J1–J6` STEP/DIR: `13/14`, `27/26`, `25/33`, `32/19`, `18/5`, `17/16`), split enables (`PIN_EN_GRAVITY = GPIO 4` active LOW for **J2/J3/J4**; `PIN_EN_OTHER = GPIO 23` active LOW for **J1/J5/J6**), `J1/J2` optical encoder interrupts (`34/35`, `36/39` — input-only, `3.3 V` max), `J1/J2` home switches (`21`, `22`), `1000 ms` host watchdog, and local gravity-safe `FAULT_HOLD`.
  - **Safety Invariant:** Never de-energize `GPIO 4` (`EN_GRAVITY`) during `FAULT_HOLD`—only explicit `ESTOP_DROP` drops gravity holding torque. Never test `ESTOP_DROP` with an unsupported arm.
- **Raspberry Pi 5 (8 GB, dedicated `5 V / 5 A` USB-C PD):**
  - Runs FastAPI + 20 Hz WebSocket + React 6-DOF 3D web portal (`Control/web-portal/`), FK/IK, safety supervisor, dual I2C-1 `ADXL345` (`GPIO 2/3`: `0x53` base, `0x1D` upper arm), `ULN2003` gripper (`GPIO 17, 27, 22, 23`), `J3–J6` optical encoders (`5/6`, `13/19`, `26/12`, `16/20`), and `J3–J6`/Gripper home switches (`4, 24, 25, 8, 7`).
- **Power Safety:** Verify MeanWell `115V/230V` switch before AC power; dial `LM2596` to `5.00 V` under no load before connecting `ULN2003`; verify `H2010/LM393` `OUT <= 3.3 V` before connecting to ESP32/Pi 5 GPIOs; budget the `~220–290 mA` `3.3 V` rail explicitly; set A4988 `VREF` (`I_max = VREF / (8 × R_sense)`) before plugging in motors; never disconnect a stepper while `24 V VMOT` is live.

---

## 5. Simulation, Learning & Verification Rules

- **Runtime Environment:** Use `.armothy-runtime/venv/bin/python` with `/opt/homebrew/bin` on `PATH` for host verification.
- **Required Control Checks After Any `Control/` Edit:**
  ```bash
  export PATH="/opt/homebrew/bin:$PATH"
  .armothy-runtime/venv/bin/python tools/sync_specs.py
  .armothy-runtime/venv/bin/python tools/verify_control.py
  ```
- **Kinematics Alignment:** Keep `Control/ros2/armothy_bringup/urdf/armothy_ur_coaxial_6dof.urdf.xacro`, `Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml`, `Control/ros2/armothy_bringup/sim/armothy_workbench.xml`, `Control/firmware/kinematics.py`, and `Control/web-portal/frontend/src/components/Arm3DViewport.tsx` synced to the real CAD link lengths (`J2→J3 = 180 mm`, `J3→J4 = 180 mm`) and base height (`J2 = 216.0 mm` above workbench with `34 mm` foot rails).
- **macOS MuJoCo Rendering Note:** Offscreen OpenGL inside sandboxed shells fails with `CGLError` (no WindowServer). Run `.armothy-runtime/venv/bin/mjpython Control/sim/teleop_record.py --demo-gif` from a regular macOS terminal to verify MuJoCo camera renders.
- **Evidence Standard:** Compilation or simulation passes never substitute for physical print fit, wiring polarity, `VREF` measurement, or powered hardware testing. Distinguish clearly between CAD/sim-verified results and untested physical hardware.
