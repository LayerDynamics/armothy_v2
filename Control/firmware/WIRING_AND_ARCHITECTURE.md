# Armothy 6-DOF Control Architecture & Complete Wiring Plan

**Hardware Baseline ($0 Extra Spend — Base Plinth `Electronics:1`):**
- **1× MeanWell 24 V DC PSU** (`215 × 131 × 30 mm`, e.g., `LRS-350-24`)
- **2× LM2596 Buck Converters:**
  - **Buck #1 (`24 V → 5.00 V`):** Adjusted under no-load before connecting loads; powers `ULN2003` + `24BYJ-48` gripper.
  - **Buck #2 (`24 V → 3.30 V`):** Adjusted under no-load before connecting loads; dedicated `3.3 V` logic rail (`~220–290 mA` continuous) powering `6× A4988 VDD`, `2× ADXL345`, and `12× H2010/LM393` optical interrupters.
- **1× Raspberry Pi 5 (8 GB)** (powered from its own dedicated `5 V / 5 A` USB-C PD supply)
- **1× ESP32 DevKit (38-pin, 3.3 V logic)** (connected to Pi 5 via USB-A → ESP32 USB at `460800` baud)
- **6× A4988 Stepper Motor Driver Modules** (`35 V 2 A`, `1/16` microstepping, red carrier with heatsink)
- **1× ULN2003 Driver Board** (for the `5 V` `24BYJ-48` parallel-jaw gripper motor)
- **12× On-Hand 3-Pin `H2010/LM393` Optical Interrupters** (`GND / OUT / VCC`, internal 96-slot disks on `J1–J6`)
- **7× Ender 3 Pro Mechanical Home Switches** (internal on `J1–J6` + `Gripper_Housing`)
- **2× ADXL345 Accelerometers** (`0x53` base plinth, `0x1D` upper arm)

---

## 1. Split Control Architecture (Pi 5 + Single ESP32)

| Controller | Responsibilities |
| --- | --- |
| **ESP32 DevKit (38-pin)** | Deterministic `10 kHz` hardware timer ISR driving all **6× A4988** (`J1–J6` STEP/DIR + split `EN_GRAVITY`/`EN_OTHER`), hardware quadrature interrupts for **J1 & J2** optical encoders, **J1 & J2** home switches, `1000 ms` host watchdog, and local gravity-safe `FAULT_HOLD`. |
| **Raspberry Pi 5 (8 GB)** | Runs FastAPI + 20 Hz WebSocket + React 6-DOF 3D web portal (`armothy-portal.service`), FK/IK & trajectory planning, dual **ADXL345** I2C acquisition, **J3–J6** internal optical encoders, **J3–J6 + Gripper** internal home switches, **ULN2003** `24BYJ-48` gripper drive, and optional ROS 2 / LeRobot policy inference. |

---

## 2. Power Distribution (MeanWell 24 V PSU → Rails)

1. **AC Mains (`120 V AC`):** Wire a fused IEC C14 inlet with rocker switch to MeanWell `L` (Line), `N` (Neutral), and `PE` (Earth Ground) using insulated spade terminals and strain relief. **Double-check the side `115V / 230V` selector switch on the MeanWell PSU before plugging in.**
2. **24 V Motor Rail (`MeanWell +V / -V`):**
   - Terminal Pair 1 → **6× A4988 `VMOT` & `GND`** bus (with a `100 µF / 35 V` electrolytic decoupling capacitor across `VMOT` and `GND` near the drivers, plus a `24 V` cooling fan blowing across the A4988 heatsinks).
   - Terminal Pair 2 → **`LM2596` Buck `IN+ / IN-`**.
3. **5.0 V Regulated Rail (`LM2596 OUT+ / OUT-`):**
   - **Adjust the LM2596 trimpot with a multimeter to `5.00 V` BEFORE connecting any downstream board.**
   - Feeds the **`ULN2003` `+5V / GND`** power header (drives the `24BYJ-48` gripper; firmware auto-de-energizes coils `100 ms` after motion stops).
   - *(Keep the Raspberry Pi 5 on its own dedicated `5 V / 5 A` USB-C PD adapter so motor current transients never brown out the Pi.)*
4. **3.3 V Regulated Logic Rail (`LM2596 Buck #2 OUT+ / OUT-`):**
   - **Adjust LM2596 Buck #2 trimpot with a multimeter to `3.30 V` under no-load BEFORE connecting any downstream board.**
   - Feeds all **6× A4988 `VDD`**, `MS1/MS2/MS3` (tied HIGH for `1/16` microstepping), the **2× `ADXL345`** boards, and all **12× `H2010/LM393`** optical interrupter `VCC` pins (`~220–290 mA` continuous total—never pull this from the ESP32 onboard `AMS1117` or Pi 5 header `3.3 V` pin).
   - **Critical `3.3 V` check:** Power `H2010/LM393` modules from `3.30 V` and verify with a multimeter that `OUT` stays `<= 3.3 V` and cleanly toggles HIGH/LOW when a slot passes through. Never feed `5 V` into ESP32 or Pi 5 GPIOs.
5. **Common Star Ground:** Tie `MeanWell -V`, `LM2596 OUT-`, `A4988 GND`, `ULN2003 GND`, `ESP32 GND`, and `Pi 5 GND` (Pin 6/9/14/20/25/30/34/39) together at a single ground bus in the plinth.

---

## 3. Red A4988 StepStick Pinout & VREF Tuning (`35 V 2 A`, `1/16` Microstepping)

For each of the 6 red A4988 modules:
- **Left row:** `ENABLE` → `EN_GRAVITY` (`GPIO 4`) for **J2/J3/J4** or `EN_OTHER` (`GPIO 23`) for **J1/J5/J6**; `MS1/MS2/MS3` → `3.3 V`; **`RESET` bridged to `SLEEP`**; `STEP` & `DIRECTION` → ESP32 GPIOs below.
- **Right row:** `VMOT`/`GND` → `24 V` bus + `100 µF` cap; `1A/1B` & `2A/2B` → NEMA 17 coils; `VDD`/`GND` → `3.3 V` + star ground.
- **VREF Formula:** `I_max = VREF / (8 × R_sense)` (measure `R_sense` on your board — typically `R100 = 0.10 Ω` on red carriers, or `R068` / `R050`):
  - **J2, J3, J4 (`17HE15-1504S`, `1.50 A` rated):** Target `1.05–1.20 A` → `VREF ≈ 0.84–0.96 V` (at `0.10 Ω`).
  - **J1 (`42-40`) & J5, J6 (`42-34`):** Target `0.75–0.90 A` → `VREF ≈ 0.60–0.72 V` (at `0.10 Ω`).
- **Rule:** Never disconnect or connect a stepper motor while `24 V VMOT` is live.

---

## 4. Joint Scaling Baseline (`armothy-esp32-v4`)

| Axis | Motor | Ratio | Microsteps / Rev (`1/16`) | Internal Encoder (`96-slot ×4`) | Gravity-Loaded? |
| --- | --- | ---: | ---: | ---: | :---: |
| **J1** | Creality `42-40` | `6:1` | `19,200` | `384` counts/rev (`Ø68 mm`) | No (`EN_OTHER`) |
| **J2** | `17HE15-1504S` | `16:1` | `51,200` | `384` counts/rev (`Ø50 mm`) | **Yes (`EN_GRAVITY`)** |
| **J3** | `17HE15-1504S` | `12:1` | `38,400` | `384` counts/rev (`Ø40 mm`) | **Yes (`EN_GRAVITY`)** |
| **J4** | `17HE15-1504S` | `4:1` | `12,800` | `384` counts/rev (`Ø30 mm`) | **Yes (`EN_GRAVITY`)** |
| **J5** | Creality `42-34` | `4:1` | `12,800` | `384` counts/rev (`Ø30 mm`) | No (`EN_OTHER`) |
| **J6** | Creality `42-34` | `1:1` | `3,200` | `384` counts/rev (`Ø28 mm`) | No (`EN_OTHER`) |
| **Gripper** | `24BYJ-48` (`5 V`) | `12T M1.25` | `43.46` half-steps/mm (`0–40 mm`) | Internal `-Z` Ender 3 home switch | `100 ms` auto-off |

---

## 5. ESP32 DevKit (38-Pin) GPIO Map — 20 Safe Pins Used

Avoids boot-strapping pins (`0, 2, 12, 15`) and internal flash pins (`6–11`).

| Function | ESP32 GPIO | Direction | Notes |
| --- | :---: | :---: | --- |
| **J1 STEP / DIR** | `13` / `14` | Output | A4988 CH1 |
| **J2 STEP / DIR** | `27` / `26` | Output | A4988 CH2 (gravity-loaded) |
| **J3 STEP / DIR** | `25` / `33` | Output | A4988 CH3 (gravity-loaded) |
| **J4 STEP / DIR** | `32` / `19` | Output | A4988 CH4 (gravity-loaded) |
| **J5 STEP / DIR** | `18` / `5` | Output | A4988 CH5 |
| **J6 STEP / DIR** | `17` / `16` | Output | A4988 CH6 |
| **EN_GRAVITY (active LOW)** | `4` | Output | Ties to **J2, J3, J4** A4988 `ENABLE` — stays LOW in `FAULT_HOLD` |
| **EN_OTHER (active LOW)** | `23` | Output | Ties to **J1, J5, J6** A4988 `ENABLE` — de-energizes on fault |
| **J1 Optical Encoder A / B** | `34` / `35` | Input | Input-only (`3.3 V` max; external pull-up if open-collector) |
| **J2 Optical Encoder A / B** | `36 (VP)` / `39 (VN)` | Input | Input-only (`3.3 V` max; external pull-up if open-collector) |
| **J1 / J2 Home Switches** | `21` / `22` | Input | `INPUT_PULLUP`, active LOW to GND |

---

## 6. Raspberry Pi 5 (40-Pin Header) GPIO & USB Map — 19 Safe Pins Used

| Function | Pi 5 BCM GPIO | Physical Pin | Direction | Notes |
| --- | :---: | :---: | :---: | --- |
| **ESP32 Real-Time MCU** | USB-A → ESP32 USB | USB | Serial | `/dev/ttyUSB0`, `460800` baud JSON-Lines |
| **ADXL345 #1 & #2 (I2C-1)** | `GPIO 2` (SDA) / `GPIO 3` (SCL) | `3` / `5` | I2C | `0x53` Base (`SDO→GND`), `0x1D` Upper Arm (`SDO→3.3V`) |
| **Gripper `ULN2003` IN1–IN4** | `17`, `27`, `22`, `23` | `11`, `13`, `15`, `16` | Output | `3.3 V` logic drives `ULN2003` Darlington inputs (`5 V` coils from LM2596) |
| **J3 Optical Encoder A / B** | `5` / `6` | `29` / `31` | Input | `3.3 V` `H2010/LM393` internal 96-slot disk |
| **J4 Optical Encoder A / B** | `13` / `19` | `33` / `35` | Input | `3.3 V` `H2010/LM393` internal 96-slot disk |
| **J5 Optical Encoder A / B** | `26` / `12` | `37` / `32` | Input | `3.3 V` `H2010/LM393` internal 96-slot disk |
| **J6 Optical Encoder A / B** | `16` / `20` | `36` / `38` | Input | `3.3 V` `H2010/LM393` internal 96-slot disk |
| **J3 / J4 / J5 / J6 Home Switches** | `4`, `24`, `25`, `8` | `7`, `18`, `22`, `24` | Input | Internal pull-up, active LOW to GND |
| **Gripper Home Switch** | `7` | `26` | Input | Internal `-Z` cavity inside `Gripper_Housing`, active LOW to GND |
| **Optional External E-Stop (`J36`)** | `21` | `40` | Input | Optional normally-open E-Stop button (`EXT_ESTOP_IN`), active LOW to GND |

---

## 7. Firmware & Runtime Safety (`armothy-esp32-v4`)

- **Transport:** `460800` baud UART0 (`8N1`, ASCII newline-delimited commands, `20 Hz` JSON-Lines telemetry).
- **Deterministic Stepping:** Dedicated `10 kHz` hardware timer ISR (`100 µs` period) invokes `ArmothyCore::step_tick()` under a `portMUX_TYPE` spinlock.
- **Gravity-Safe `FAULT_HOLD`:** Following error, quadrature fault, `1000 ms` host watchdog timeout, homing timeout, or `ESTOP` stops motion while keeping `EN_GRAVITY` (`GPIO 4`) asserted so `J2/J3/J4` hold load. Only explicit `ESTOP_DROP` de-energizes `EN_GRAVITY`.
- **LAN Web Portal on Pi 5:** Install `Control/web-portal/deploy/armothy-portal.service` via `systemd` so `uvicorn app:app --host 0.0.0.0 --port 8080` starts automatically on boot and serves the 6-DOF 3D controller at `http://<pi-ip>:8080`.
