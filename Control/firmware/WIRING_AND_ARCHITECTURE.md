# Armothy 7-DOF Control Architecture & Complete Wiring Plan

**Hardware Baseline (7-DOF Redundant Coaxial — Base Plinth `Electronics:1`):**
- **1× MeanWell 24 V DC PSU** (`215 × 131 × 30 mm`, e.g., `LRS-350-24`)
- **2× LM2596 Buck Converters:**
  - **Buck #1 (`24 V → 5.00 V`):** Adjusted under no-load before connecting loads; powers `ULN2003` + `24BYJ-48` gripper.
  - **Buck #2 (`24 V → 3.30 V`):** Adjusted under no-load before connecting loads; dedicated `3.3 V` logic rail (`~250–330 mA` continuous) powering `7× A4988 VDD`, `2× ADXL345`, and `14× H2010/LM393` optical interrupters.
- **1× Raspberry Pi 5 (8 GB)** (powered from its own dedicated `5 V / 5 A` USB-C PD supply)
- **1× ESP32 DevKit (38-pin, 3.3 V logic)** (connected to Pi 5 via USB-A → ESP32 USB at `460800` baud)
- **7× A4988 Stepper Motor Driver Modules** (`35 V 2 A`, `1/16` microstepping, red carrier with heatsink; `A1–A6` on Carrier PCB v1.0 + `A7` breakout or Carrier PCB v2.0)
- **1× ULN2003 Driver Board** (for the `5 V` `24BYJ-48` parallel-jaw gripper motor)
- **14× 3-Pin `H2010/LM393` Optical Interrupters** (`GND / OUT / VCC`, internal printable slotted disks: `36`-slot on `J1/J2`, `24`-slot on `J3–J7`)
- **8× Ender 3 Pro Mechanical Home Switches** (internal on `J1–J7` + `Gripper_Housing`)
- **2× ADXL345 Accelerometers** (`0x53` base plinth, `0x1D` upper arm)

---

## 1. Split Control Architecture (Pi 5 + Single ESP32)

| Controller | Responsibilities |
| --- | --- |
| **ESP32 DevKit (38-pin)** | Deterministic `10 kHz` hardware timer ISR driving all **6× A4988** (`J1–J6` STEP/DIR + split `EN_GRAVITY`/`EN_OTHER`), hardware quadrature interrupts for **J1 & J2** optical encoders, **J1 & J2** home switches, `1000 ms` host watchdog, and local gravity-safe `FAULT_HOLD`. |
| **Raspberry Pi 5 (8 GB)** | Runs FastAPI + 20 Hz WebSocket + React 6-DOF 3D web portal (`armothy-portal.service`), FK/IK & trajectory planning, dual **ADXL345** I2C acquisition, **J3–J6** internal optical encoders captured through one libgpiod v2 kernel edge queue, **J3–J6 + Gripper** internal home switches, **ULN2003** `24BYJ-48` gripper drive, and optional ROS 2 / LeRobot policy inference. |

---

## 2. Power Distribution (MeanWell 24 V PSU → Rails)

1. **AC Mains (`120 V AC`):** Wire a fused IEC C14 inlet with rocker switch to MeanWell `L` (Line), `N` (Neutral), and `PE` (Earth Ground) using insulated spade terminals and strain relief. **Double-check the side `115V / 230V` selector switch on the MeanWell PSU before plugging in.**
2. **24 V Motor Rail (`MeanWell +V / -V`):**
   - Trim the MeanWell `LRS-350-24` output to **`24.0 V`** (never above `24.5 V`) to preserve voltage margin below the A4988 `35 V` absolute maximum.
   - Terminal Pair 1 → **6× A4988 `VMOT` & `GND`** bus on the Armothy Carrier PCB v1.0 (`6× 100 µF / 50 V` radial electrolytics `C1–C6`, `600 µF` total, `CP_Radial_D8.0mm_P3.50mm` / LCSC `C346971`, plus `D1` `SMBJ26A` TVS: `V_RWM = 26 V`, `V_BR = 28.9–31.9 V`, `V_C = 42.1 V @ 14.3 A`, and a `24 V` `4010` cooling fan blowing across the A4988 heatsinks). The `50 V` cap rating provides `> 2×` DC derating and survives full `SMBJ26A` peak clamping; keep firmware deceleration ramps smooth so regenerative back-EMF is absorbed by the `600 µF` bulk bank before reaching `35 V`.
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
- **Right row:** `VMOT`/`GND` → `24 V` bus + `100 µF / 50 V` cap (`C1–C6`); `1A/1B` & `2A/2B` → NEMA 17 coils; `VDD`/`GND` → `3.3 V` + star ground.
- **VREF Formula:** `I_max = VREF / (8 × R_sense)` (measure `R_sense` on your board — typically `R100 = 0.10 Ω` on red carriers, or `R068` / `R050`):
  - **J2, J3, J4 (`17HE15-1504S`, `1.50 A` rated):** Target `1.05–1.20 A` → `VREF ≈ 0.84–0.96 V` (at `0.10 Ω`).
  - **J1 (`42-40`) & J5, J6 (`42-34`):** Target `0.75–0.90 A` → `VREF ≈ 0.60–0.72 V` (at `0.10 Ω`).
- **Strict Insulated `VREF` Probing Procedure (`A1–A6` `16.0 mm` Pitch / `0.76 mm` Gap):**
  - On Carrier PCB v1.0, `A1–A6` are socketed on a `16.0 mm` pitch (`0.76 mm` edge-to-edge gap between `15.24 mm` StepStick boards), and `VREF` is not brought out to the 16-pin StepStick header.
  - **Unplug all stepper motors (`J6–J11`) and leave `24 V VMOT` OFF** — the A4988 `VREF` trimpot divider runs directly off the `3.3 V VDD` logic rail, eliminating any `24 V` short-circuit hazard during calibration.
  - **Seat one A4988 module at a time** (or remove adjacent modules) in the female sockets while adjusting `VREF`, clip the multimeter black lead to `TP4` (`TP_GND`), and probe/adjust the trimpot wiper with an insulated-tip probe or ceramic screwdriver.
- **Rule:** Never disconnect or connect a stepper motor while `24 V VMOT` is live.

---

## 4. Joint Scaling Baseline (`armothy-esp32-v5` — 7-DOF Redundant Coaxial)

| Axis | Function | Motor | Ratio | Microsteps / Rev (`1/16`) | Internal Encoder (Printable ×4) | Gravity-Loaded? |
| --- | --- | --- | ---: | ---: | ---: | :---: |
| **J1** | Base Yaw (`+Z`) | Creality `42-40` | `6:1` | `19,200` | `36`-slot / `144` counts/rev (`Ø68 mm`) | No (`EN_OTHER`) |
| **J2** | Shoulder Pitch (`+Y`) | `17HE15-1504S` | `36:1` | `115,200` | `36`-slot / `144` counts/rev (`Ø50 mm`) | **Yes (`EN_GRAVITY`)** |
| **J3** | Upper-Arm Roll (`+Z`) | Creality `42-40` (press-fit GT2) | `4:1` | `12,800` | `24`-slot / `96` counts/rev (`Ø40 mm`) | No (`EN_OTHER`) |
| **J4** | Elbow Pitch (`+Y`) | `17HE15-1504S` | `24:1` | `76,800` | `24`-slot / `96` counts/rev (`Ø40 mm`) | **Yes (`EN_GRAVITY`)** |
| **J5** | Wrist 1 Pitch (`+Y`) | `17HE15-1504S` | `4:1` | `12,800` | `24`-slot / `96` counts/rev (`Ø30 mm`) | **Yes (`EN_GRAVITY`)** |
| **J6** | Wrist 2 Yaw (`+Z`) | Creality `42-34` (press-fit GT2) | `4:1` | `12,800` | `24`-slot / `96` counts/rev (`Ø30 mm`) | No (`EN_OTHER`) |
| **J7** | Wrist 3 Roll (`-Y`) | Creality `42-34` (press-fit GT2) | `1:1` | `3,200` | `24`-slot / `96` counts/rev (front `J7_GT2_Hub`) | No (`EN_OTHER`) |
| **Gripper** | Parallel Jaws | `24BYJ-48` (`5 V`) | `12T M1.25` | `43.25` actual (`43.46` nom.) half-steps/mm (`0–40 mm`) | Internal `-Z` Ender 3 home switch | `100 ms` auto-off |

---

## 5. ESP32 DevKit (38-Pin) GPIO Map — 20 Safe Pins Used (All 7× A4988 STEP/DIR)

GPIO 5 (J5 DIR) is an ESP32 strapping pin with an internal pull-up sampled at reset. The A4988 DIR input must not override that strap. Keep both active-LOW enable nets HIGH throughout reset and boot using external pull-ups, and verify this on the assembled carrier. Firmware preloads the enable output latches HIGH before configuring outputs, then initializes STEP/DIR before enabling motion. GPIOs `0, 2, 12, 15` and internal flash pins `6–11` are avoided.

| Function | ESP32 GPIO | Direction | Notes |
| --- | :---: | :---: | --- |
| **J1 STEP / DIR** | `13` / `14` | Output | A4988 CH1 (Base Yaw) |
| **J2 STEP / DIR** | `27` / `26` | Output | A4988 CH2 (Shoulder Pitch, gravity-loaded) |
| **J3 STEP / DIR** | `25` / `33` | Output | A4988 CH3 (Upper-Arm Roll) |
| **J4 STEP / DIR** | `32` / `19` | Output | A4988 CH4 (Elbow Pitch, gravity-loaded) |
| **J5 STEP / DIR** | `18` / `5` | Output | A4988 CH5 (Wrist 1 Pitch, gravity-loaded) |
| **J6 STEP / DIR** | `17` / `16` | Output | A4988 CH6 (Wrist 2 Yaw) |
| **J7 STEP / DIR** | `21` / `22` | Output | A4988 CH7 (Wrist 3 Tool Roll — reassigned from J1/J2 home) |
| **EN_GRAVITY (active LOW)** | `4` | Output | Ties to **J2, J4, J5** A4988 `ENABLE` — stays LOW in `FAULT_HOLD` |
| **EN_OTHER (active LOW)** | `23` | Output | Ties to **J1, J3, J6, J7** A4988 `ENABLE` — de-energizes on fault |
| **J1 Optical Encoder A / B** | `34` / `35` | Input | Input-only (`3.3 V` max; external pull-up if open-collector) |
| **J2 Optical Encoder A / B** | `36 (VP)` / `39 (VN)` | Input | Input-only (`3.3 V` max; external pull-up if open-collector) |

---

## 6. Raspberry Pi 5 (40-Pin Header) GPIO & USB Map — 24 Safe Pins Used (1 Spare: BCM 18)

| Function | Pi 5 BCM GPIO | Physical Pin | Direction | Notes |
| --- | :---: | :---: | :---: | --- |
| **ESP32 Real-Time MCU** | USB-A → ESP32 USB | USB | Serial | `/dev/ttyUSB0`, `460800` baud JSON-Lines |
| **ADXL345 #1 & #2 (I2C-1)** | `GPIO 2` (SDA) / `GPIO 3` (SCL) | `3` / `5` | I2C | `0x53` Base (`SDO→GND`), `0x1D` Upper Arm (`SDO→3.3V`) |
| **Gripper `ULN2003` IN1–IN4** | `17`, `27`, `22`, `23` | `11`, `13`, `15`, `16` | Output | `3.3 V` logic drives `ULN2003` Darlington inputs (`5 V` coils from LM2596) |
| **J3 Optical Encoder A / B** | `9` / `10` | `21` / `19` | Input | `3.3 V` `H2010/LM393` internal 24-slot disk (Upper-Arm Roll) |
| **J4 Optical Encoder A / B** | `5` / `6` | `29` / `31` | Input | `3.3 V` `H2010/LM393` internal 24-slot disk (Elbow Pitch) |
| **J5 Optical Encoder A / B** | `13` / `19` | `33` / `35` | Input | `3.3 V` `H2010/LM393` internal 24-slot disk (Wrist 1 Pitch) |
| **J6 Optical Encoder A / B** | `26` / `12` | `37` / `32` | Input | `3.3 V` `H2010/LM393` internal 24-slot disk (Wrist 2 Yaw) |
| **J7 Optical Encoder A / B** | `16` / `20` | `36` / `38` | Input | `3.3 V` `H2010/LM393` front `J7_GT2_Hub` 24-slot disk (Wrist 3 Roll) |
| **J1 / J2 Home Switches** | `14`, `15` | `8`, `10` | Input | Internal pull-up, active LOW to GND (disable Linux serial console on UART0) |
| **J3 / J4 / J5 / J6 / J7 Home Switches** | `11`, `4`, `24`, `25`, `8` | `23`, `7`, `18`, `22`, `24` | Input | Internal pull-up, active LOW to GND |
| **Gripper Home Switch** | `7` | `26` | Input | Internal `-Z` cavity inside `Gripper_Housing`, active LOW to GND |
| **Optional External E-Stop (`J36`)** | `21` | `40` | Input | Optional normally-open E-Stop button (`/EXT_ESTOP_IN`), active LOW to GND. |

### J5 service-cartridge encoder channel assignment

The revised J5 cartridge holds the 96-slot code ring stationary and mounts both
readers on the moving J5 output. Relative optical motion reverses compared with
the previous moving-disk arrangement. Keep the readers in their assigned mounting
positions and connect their `OUT` leads using these logical channel names:

| Original CAD source module | New logical channel | `OUT` to Pi BCM GPIO | Pi physical header pin | Carrier net |
| --- | :---: | :---: | :---: | --- |
| `J5_H2010_Internal_A_Service:1` (source A) | **B** | `12` | `32` | `ENC_J5_B` |
| `J5_H2010_Internal_B_Service:1` (source B) | **A** | `26` | `37` | `ENC_J5_A` |

Swap only the two `OUT` assignments; retain each module's `VCC` and `GND`
connections. The source A/B names identify the original CAD reference modules;
the new logical A/B names identify the signals received by the controller.
Relabel the moving modules and their removable supports consistently with this
table. Renaming a CAD component alone does not swap its electrical signal.

Keep `PI5_ENCODER_PINS["J5"] = (26, 12)` in logical `(A, B)` order and
`PI5_ENCODER_SIGN["J5"] = +1`. The quadrature decoder, 384 counts per revolution,
and signed engineering J5 angle convention remain unchanged. Do not add another
software sign reversal after this channel swap. After assembly, verify that
positive engineering J5 motion increases the encoder count without quadrature
faults; the host decoder replay does not establish physical optical polarity.

---

## 7. Firmware & Runtime Safety (`armothy-esp32-v4`)

- **Command framing:** Send `@HHHH command\n`, with four uppercase hex digits containing CRC-16/CCITT-FALSE (polynomial 0x1021, initial 0xFFFF) over the exact command bytes. End frames with LF. Firmware rejects missing or invalid checksums before dispatch or watchdog refresh. Install matching firmware and host software together. Telemetry and replies remain JSON Lines.
- **Transport:** `460800` baud UART0 (`8N1`, checksummed ASCII commands, `20 Hz` JSON-Lines telemetry).
- **Deterministic Stepping:** Dedicated `10 kHz` hardware timer ISR (`100 µs` period) invokes `ArmothyCore::step_tick()` under a `portMUX_TYPE` spinlock.
- **Gravity-Safe `FAULT_HOLD`:** Following error, quadrature fault, `1000 ms` host watchdog timeout, homing timeout, or `ESTOP` stops motion while keeping `EN_GRAVITY` (`GPIO 4`) asserted so `J2/J3/J4` hold load. Only explicit `ESTOP_DROP` de-energizes `EN_GRAVITY`.
- **LAN Web Portal on Pi 5:** Deploy via `tools/deploy-pi.sh --apply --setup` (uses `tools/setup-pi5.sh`, `99-armothy-pi5.rules` for `/dev/armothy_esp32` & `/dev/gpiochip*`, `StateDirectory=armothy`, and `armothy-portal.service`).

---

## 8. Pi 5 Electrical Safety Rules (Rev 1.0) & Carrier PCB Rev 1.1 Roadmap

1. **Strict Rev 1.0 Power Sequencing (Prevent RP1 Back-Powering):** Always power **Raspberry Pi 5 ON before 24 V PSU ON**, and **24 V PSU OFF before Raspberry Pi 5 OFF** so `LM2596 #2` `+3V3` never back-powers unpowered Pi 5 RP1 GPIOs (`BCM 2, 3, 5, 6, 12, 13, 16, 19, 20, 26`).
2. **Rev 1.0 Assembly Notes (`R7`/`R8` & `J36`):** Do **NOT** populate `R7`/`R8` (`4.7 kΩ` I2C pull-ups) on Carrier PCB v1.0 — Pi 5 already has onboard `1.8 kΩ` pull-ups on I2C-1 (`GPIO 2/3`). For External E-Stop `J36` (`BCM 21`), add an external `4.7 kΩ` pull-up + `100 nF` RC filter and use Normally-Closed (`NC`) fail-safe wiring (`ARMOTHY_EXT_ESTOP_NC=1`) where practical.
3. **Rev 1.0 Mechanical Check:** Verify 40-pin IDC female plug + 180° ribbon bend clearance inside the `10.07 mm` gap between `Pi5_Case_IDC_Ribbon_Exit_Notch` and `J5` (clear of the Pi 5 Active Cooler shroud) during physical assembly.
4. **Rev 1.1 Carrier PCB Planned Upgrades:**
   - Widen/pour-connect the `J1` `24 V` GND return path to eliminate motor-current ground bounce into `J5` GND pins, and mark `R7`/`R8` explicitly `dnp` in KiCad.
   - Add `1 kΩ` series protection / ESD diodes on Pi 5 GPIO lines and P-MOSFET `+3V3` logic rail gating enabled by Pi 5 `3.3 V` (`J5:1`).
   - Route Pi 5 `J5:8` (`BCM 14` TX) and `J5:10` (`BCM 15` RX) directly to ESP32 `UART2` on the Carrier PCB to eliminate the external USB cable loop.
   - Add an I2C bus buffer (`PCA9615` or `P82B715`) + shielded twisted pair + `CS` pull-up for the moving `50–70 cm` upper-arm `J14` (`ADXL345 0x1D`) run.
   - Wire a hardware E-Stop interlock directly to the ESP32 / enable latch (and optionally offload `J3–J6` encoders + `ULN2003` onto a dedicated co-processor MCU if the `$0` freeze is lifted).

### Pi 5 J3–J7 encoder capture

`pi5_gpio.py` uses `pi5_encoder_events.py` with `gpiod>=2.2,<3` (installed by
`tools/setup-pi5.sh`). One exclusive request captures both edges on all ten
encoder pins with monotonic kernel timestamps, `250 µs` default glitch debounce
(`ARMOTHY_ENCODER_GLITCH_US`), and disabled internal bias (external 3.3 V pull-ups).
The RP1 chip is selected by `pinctrl-rp1` label;
`ARMOTHY_GPIOCHIP=/dev/gpiochipN` can override the path for a known board.
GPIOZero retains home switches, E-Stop and gripper outputs, without claiming the
encoder lines.

Keep joints stationary during startup: motion during the initial bulk phase
snapshot causes initialization to fail rather than accepting an ambiguous datum.
The consumer replays each queued edge level without sampling live A/B pins.
Encoder reset excludes events timestamped before the reset while retaining their
phase transitions. A sequence gap, timestamp reversal, inconsistent edge, or I/O
failure latches encoder faults on all five axes for the existing supervisor
FAULT_HOLD path. A capture failure requires restarting the controller; CLEAR_FAULT
and encoder reset cannot make a stopped reader healthy.

The requested 1,024-event kernel queue is finite and the kernel may adjust its
size. Python still consumes events; sufficiently long scheduling stalls can
overflow the queue. This is not a guarantee of lossless RP1 electrical capture.
Qualification requires known-count quadrature input on all five axes at the
maximum intended rate under portal/inference load, plus an induced queue-loss
test confirming FAULT_HOLD. Host queue tests do not establish that physical gate.
