# Armothy A5 · M1 dual-camera bench firmware

**Engineering hold.** This ESP-IDF v6.1.0 application targets the wrist P4 on the A4 electrical pinout. The default build keeps CAM_PWR and both reset outputs low. A build alone cannot establish simultaneous image quality, exposure timing or host throughput. Keep this target isolated from the motor controller.

## Reproduction

Use an activated ESP-IDF v6.1.0 shell in this directory and a fresh external build directory for each profile. The local build default requires silicon revision 3.1 or later and hex PSRAM. Check the actual chip marking, memory and strap circuit before deployment. Do not substitute a generic development board pinout. The UART monitor runs on GPIO37/38 at **1.8 V** through TP6/TP7. Do not attach 3.3 V logic directly.

```sh
python3 -B test_mode.py
export IDF_COMPONENT_MANAGER=0 IDF_TARGET=esp32p4
d=$(mktemp -d "$HOME/.codex/artifacts/armothy-v2/m1.XXXXXXXX")
python "$IDF_PATH/tools/idf.py" -B "$d/build" -D SDKCONFIG="$d/sdkconfig" reconfigure build
```

Set KLT_PROFILE to an absolute JSON filename before configuration only after the supplier confirms the following profile. Changing or unsetting this variable requires reconfiguration. Verify the printed profile SHA-256 against the intended file and preserve the specific image digest. An absent profile produces an explicit halt. Invalid fields fail configuration. Scripts are trusted hardware inputs. Validation checks syntax, numeric bounds and gross bandwidth only.

| JSON field | Semantics |
|---|---|
| module | KLT-E4MPF-OV9281 V8.0 |
| xclk_hz | 24000000 supplied by Y2 |
| width, height, fps | 640, 480, 60 or 1280, 800, 15 for each eye |
| lane_mbps | Integer CSI bit rate per lane from the exact supplier mode |
| rail_ms, reset_release_ms | Positive minimum rail and reset settling times from supplier |
| left_dvp8_vsync | Configure J3 as DVP D2–D9, VSYNC source, standby |
| right_csi2_raw8_fsin | Configure J4 for two-lane RAW8, FSIN follower, standby |
| arm_right | Arm J4 for external timing once both DMA controllers are running |
| start_left | Start J3 last |

Each of the four scripts is a nonempty ordered array of integer triples [16-bit register address, 8-bit value, delay in milliseconds]. Scripts must match the clock polarity, synchronization and line packet configuration of the fixture. No guessed sensor programming table is bundled. The test module uses synthetic inputs only. Treat the shared CAM_PWR rail sequence and address conventions as bench checks before integration. CHIP_ID alone cannot authenticate flex revision or sensor mode.

## Evidence and limits

The [KLT drawing, page 6](https://kailaptech.net/KLT/EN/PDF/KLT-E4MPF-OV9281%20V8.0%201MP%20OmniVision%20OV9281%20Global%20Shutter%20MIPI%20and%20DVP%20Interface%20Fixed%20Focus%20Camera%20Module.pdf) gives the interface and SID address bytes. The diagnostic interprets these as seven-bit 0x60 and 0x10. Verify both on the bus. The [Linux OV9282 family driver](https://github.com/torvalds/linux/blob/master/drivers/media/i2c/ov9282.c) uses 0x300a and 0x9281 for the two-byte ID. A mismatch halts initialization before script execution. See the [ESP-IDF camera API](https://docs.espressif.com/projects/esp-idf/en/latest/esp32p4/api-reference/peripherals/camera_driver.html) and the pinned SDK's esp_driver_cam/test_apps/csi/main/test_csi_ov5647.c for LDO3 at 2500 mV and CSI initialization. The ISP is bypassed for monochrome RAW8.

DMA ownership is per eye, with five aligned PSRAM slots each and IDF backup buffers. Record cumulative frame counts, completion timestamps, CRC, backup drops and CSI errors via UART. Divide count deltas by elapsed time for rate. A one-second stall, malformed frame, bus fault or CSI error halts the session and requires a bench reset. Completion timestamps have no measured exposure flag. CRC computation uses the shared AVIS header. The default build omits USB. No verified exposure association, automatic restart, ToF or thermal acquisition is implemented by this diagnostic. A repeated or changed CRC cannot independently prove image integrity. M1 still requires inspecting both simultaneous raw streams on a common pulsed, moving target at each requested rate and measuring exposure separation at or below 100 µs.

**Power caveat.** CAM_PWR only disables U6 and U7. U5 EN remains tied to 3.3 V, so V1V8, Y2 XCLK and camera-control pullups can remain energized. Confirm this sequence and any partial-power current with the exact KLT revision before connecting hardware.

## Optional USB bulk diagnostic

The tested component versions are Espressif esp_tinyusb 2.4.0 and tinyusb 0.21.0~6. Resolve these with the ESP-IDF component manager outside the checkout. From this firmware directory, in an activated IDF shell, use the following commands with fresh scratch directories. Leave KLT_PROFILE unset to build the disabled image. No assigned USB identity is supplied. Provide authorized fixture IDs using the CMake settings BENCH_VID and BENCH_PID in 0xNNNN form when available. Both default to zero and block installation.

```sh
set -e
d=$(mktemp -d "$HOME/.codex/artifacts/armothy-v2/usb-m1.XXXXXXXX")
mkdir -p "$d/deps/main" "$d/components"
printf '%s\n' 'cmake_minimum_required(VERSION 3.22)' 'include($ENV{IDF_PATH}/tools/cmake/project.cmake)' 'project(usb_probe)' > "$d/deps/CMakeLists.txt"
echo 'idf_component_register()' > "$d/deps/main/CMakeLists.txt"
printf '%s\n' 'dependencies:' '  espressif/esp_tinyusb: "==2.4.0"' '  espressif/tinyusb: "==0.21.0~6"' > "$d/deps/main/idf_component.yml"
export IDF_TARGET=esp32p4
(cd "$d/deps" && IDF_COMPONENT_MANAGER=1 python "$IDF_PATH/tools/idf.py" reconfigure)
for name in esp_tinyusb tinyusb; do
    ln -s "$d/deps/managed_components/espressif__$name" "$d/components/$name"
done
export VISION_USB_COMPONENTS="$d/components" IDF_COMPONENT_MANAGER=0
python "$IDF_PATH/tools/idf.py" -B "$d/build" -D SDKCONFIG="$d/sdkconfig" reconfigure build
```

U1 GPIO7 monitors VBUS for the self-powered HS port. Interface 0 uses bulk IN 0x81, OUT 0x01 unused. Only high-speed connections stream. The optional path retains five slots per eye plus IDF backup buffers. It uses one queued pair, a single writer, one global wire sequence, a new random epoch on USB attach and increasing transport pair IDs. Replacing a queued pair releases both old buffers. The UART counters distinguish camera backup drops and USB transport losses. An interrupted transfer can leave an incomplete record. The host must check CRC and resynchronize.

Transport pair IDs group only nearby DMA completions within half the target frame period. Bit 1 is always clear, exposure and calibration are zero. The host should retain these raw records and reject them for fused output. The UART CRC in USB mode samples only the first 128 bytes while each bulk header carries the full payload CRC. Actual sustained throughput, power sequencing, exposure overlap, signal integrity, USB recovery and both operating profiles remain unverified.
