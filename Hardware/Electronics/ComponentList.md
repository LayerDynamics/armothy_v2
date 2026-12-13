# Armothy UR-Style Coaxial 6-DOF — Electronics & Hardware Component List

All electronics components below are modeled in `Electronics:1` and `Hardware:1` of `Armothy - UR Coaxial 6-DOF All-Internal Complete` (`CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d`).

## Base Plinth Electronics (`Electronics:1`)

| Component | Qty | Specification / Role |
| --- | :---: | --- |
| **MeanWell 24 V DC PSU** | 1 | `LRS-350-24` footprint (`215 × 131 × 30 mm`), `24 V` motor rail (`VMOT`) + buck input |
| **IEC C14 Fused AC Inlet + Rocker** | 1 | Panel-mount fused `120 V AC` inlet (`L / N / PE`) on rear plinth wall |
| **LM2596 Buck Converter (#1 — 5.00 V)** | 1 | `24 V → 5.00 V` regulated rail for `ULN2003` + `24BYJ-48` gripper (dial no-load first) |
| **LM2596 Buck Converter (#2 — 3.30 V)** | 1 | `24 V → 3.30 V` dedicated logic rail (`~220–290 mA`) for `12× H2010/LM393`, `6× A4988 VDD`, `2× ADXL345` (dial no-load first) |
| **A4988 Cooling Fan (`4010`, `24 V`)** | 1 | `40 × 40 × 10 mm` `24 V` axial fan across the `6× A4988` heatsink row |
| **Raspberry Pi 5 (8 GB)** | 1 | High-level host (FastAPI 3D web portal, FK/IK, I2C ADXL345, J3–J6 sensors, ULN2003); powered via dedicated `5 V / 5 A` USB-C PD |
| **ESP32 DevKit (38-pin)** | 1 | Real-time `10 kHz` motion controller (`armothy-esp32-v4`, `460800` baud USB-Serial) |
| **A4988 Stepper Motor Driver** | 6 | Red carrier, `35 V 2 A`, `1/16` microstepping, with heatsink (`J1–J6`) |
| **ULN2003 Driver Board** | 1 | `5 V` unipolar half-step driver for `24BYJ-48` gripper (`100 ms` auto-coil-off) |
| **Armothy 6-DOF Carrier PCB v1.0 (`Armothy_Carrier_PCB_v2`)** | 1 | `144 × 88 mm` 2-layer KiCad 10 carrier board (`Hardware/Electronics/PCB/armothy_carrier/`, `B.Cu` solid `/GND` pour); integrates star-GND + `24 V / 5 V / 3.3 V` power distribution, `ESP32` (`U1A/U1B`) & `6× A4988` (`A1L–A6R`) sockets, Pi 5 40-pin IDC (`J5`), `6×` 2P `5.08 mm` power terminals (`J1–J4, J34, J35`), JST-XH motor/sensor/switch/E-Stop headers (`J6–J33, J36`), `SMBJ26A` TVS (`D1`), rail LEDs (`D2–D4`), and `100 nF` decoupling (`C7–C19`); supersedes discrete Star GND & Power Bus Block |
| **VMOT 100 µF / 50 V Cap Bank (`C1–C6`, on Carrier PCB v1.0)** | 6 | Bulk electrolytic decoupling (`100 µF / 50 V`, `Ø8 × 11.5 mm`, `3.5 mm` pitch, LCSC `C346971`) populated on Carrier PCB v1.0 next to the 6× A4988 drivers (`600 µF` total, `> 2×` derating above `24 V` + `SMBJ26A` `42.1 V` max clamp margin) |
| **ADXL345 Accelerometer** | 2 | I2C-1 on Pi 5: `0x53` (base plinth) and `0x1D` (upper arm) |

## Actuators, Internal Sensors & Bearings (`Hardware:1`)

| Component | Qty | Assignment |
| --- | :---: | --- |
| **Creality `42-40` NEMA 17** | 1 | `J1` Base Yaw (`6:1`, removable gear) |
| **StepperOnline `17HE15-1504S` NEMA 17** | 3 | `J2` Shoulder (`16:1`), `J3` Elbow (`12:1`), `J4` Wrist 1 (`4:1`) |
| **Creality `42-34` NEMA 17 (intact 2GT pulley)** | 2 | `J5` Wrist 2 (`4:1`), `J6` Wrist 3 Tool Roll (`1:1`) |
| **`24BYJ-48` (`5 V`) Geared Stepper** | 1 | Parallel-jaw rack-and-pinion gripper (`12T M1.25` pinion, `0–40 mm` stroke) |
| **3-Pin `H2010/LM393` Optical Interrupters** | 12 | `2×` internal quadrature readers per joint (`J1–J6`, `3.3 V` logic) on 96-slot printed disks |
| **Ender 3 Pro Mechanical Home Switches** | 7 | `1×` internal per joint (`J1–J6`) + `1×` internal `-Z` pocket in `Gripper_Housing` |
| **`608-ZZ` Ball Bearings** | 12 | `J1` (3× slew), `J2–J5` (2× each), `J6` (1× front) |
