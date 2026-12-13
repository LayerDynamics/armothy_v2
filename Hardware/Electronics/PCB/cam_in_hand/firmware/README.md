# Armothy OH3 · dual-camera bench firmware

**Engineering hold.** This ESP-IDF v6.1.0 application supports the overhead P4 pin assignment and the historical A4 bench configuration. The hand project uses separate hardware. The default build keeps CAM_PWR and both reset outputs low. A build alone cannot establish simultaneous image quality, exposure timing or host throughput. Keep this target isolated from the motor controller.

## Reproduction

Use an activated ESP-IDF v6.1.0 shell in this directory and a fresh external build directory for each profile. The local build default requires silicon revision 3.1 or later and hex PSRAM. Check the actual chip marking, memory and strap circuit before deployment. Do not substitute a generic development board pinout. The UART monitor runs on GPIO37/38 at **1.8 V** through TP6/TP7. Do not attach 3.3 V logic directly.

```sh
python3 -B test_mode.py
export IDF_COMPONENT_MANAGER=0 IDF_TARGET=esp32p4
d=$(mktemp -d "$HOME/.codex/artifacts/armothy-v2/m1.XXXXXXXX")
python "$IDF_PATH/tools/idf.py" -B "$d/build" -D SDKCONFIG="$d/sdkconfig" reconfigure build
```

For OH3, unset KLT_PROFILE and set OH3_PROFILE to an absolute JSON filename before configuration only after the supplier confirms the following profile. Changing or unsetting this variable requires reconfiguration. Verify the printed profile SHA-256 against the intended file and preserve the specific image digest. An absent profile produces an explicit halt. Invalid fields fail configuration. Scripts are trusted hardware inputs. Validation checks syntax, numeric bounds, gross bandwidth and the OH3 standby conditions below.

| JSON field | Semantics |
|---|---|
| board | OH3 |
| module | OV09281-H64A |
| sccb_7bit | [96, 16] from E1 straps |
| sync | U10_VSYNC_TO_U11_FSIN |
| xclk_hz | 24000000 supplied by Y2 |
| width, height, fps | 640, 480, 60 or 1280, 800, 15 for each eye |
| lane_mbps | Integer CSI bit rate per lane from the exact supplier mode |
| rail_ms, reset_release_ms | Positive minimum rail and reset settling times from supplier |
| left_dvp8_vsync | Configure U10 as DVP D2–D9, VSYNC source, standby |
| right_csi2_raw8_fsin | Configure U11 for two-lane RAW8, FSIN follower, standby |
| arm_right | Arm U11 for external timing once both DMA controllers are running |
| start_left | Start U10 last |

Each of the four scripts is a nonempty ordered array of integer triples [16-bit register address, 8-bit value, delay in milliseconds]. Scripts must match the clock polarity, synchronization and line packet configuration of the fixture. No guessed sensor programming table is bundled. The test module uses synthetic inputs only. Treat the shared CAM_PWR rail sequence and address conventions as bench checks before integration. CHIP_ID alone cannot authenticate flex revision or sensor mode.

## OH3 standby checks

The [preliminary OV9281 sheet](https://w2.electrodragon.com/Chip-dat/OmniVision-dat/OV9281-dat/OV9281-DataSheet.pdf) describes B5 direction and source in section 2 and external vertical synchronization in section 7. Figure 2-2 note 9 gives the SID strap values. Confirm against the ordered silicon revision.

The direct-write bench profile must explicitly set all eight checked bytes per eye after the last software reset. Register 0x0100 bit 0 stays clear. U10 sets 0x3006 bit 1 for VSYNC output, U11 keeps it clear for FSIN input. Both clear 0x3027 bit 1 for the normal path. U11 alone sets 0x3823 bit 5 for external vertical sync. Registers 0x3808 through 0x380B must match width and height in big-endian order. Grouped writes and forced B5 output selection are unsupported. Each start script contains only a 0x0100 write of 1 with its delay. These are implementation constraints for this bench mode.

The firmware sets up U11 first and reads it back before configuring U10. It then reads both sensors again. A mismatched masked value or transport failure halts startup before capture. With both receivers configured, U11 is armed before U10 starts. The host-side C fixture injects a mismatch and bus failure at each byte in both eyes and resolutions. No supplier script is bundled. Verify pulse width, trigger edge, phase, row timing, RAW8 format and actual exposure with bench measurements before enabling calibrated output.

## Evidence and limits

OH3 checks cover a subset of register behavior. The register scripts and timing measurements remain outstanding. Never deploy the KLT configuration on OH3. The legacy A4 build alone uses KLT_PROFILE with module KLT-E4MPF-OV9281 V8.0.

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

Without timing calibration, transport pair IDs group only nearby DMA completions within half the target frame period. In this diagnostic mode bit 1 stays clear, exposure and calibration are zero. The host should retain these raw records and reject them for fused output. The UART CRC in USB mode samples only the first 128 bytes while each bulk header carries the full payload CRC. Actual sustained throughput, power sequencing, exposure overlap, signal integrity, USB recovery and both operating profiles remain unverified.

## Optional OH3 fixed-exposure timing

USB builds can use GPIO26 rising edges as the common event after optical and electrical characterization. The optional timing object binds device (CRC32 of eFuse MAC), revision (nonzero calibration ID), fixed_exposure=true, profile_sha256 and left/right windows. Hash the JSON without timing using Python json.dumps(profile,sort_keys=True,separators=(",",":")).encode(). Each eye requires signed midpoint_offset_us relative to the captured edge, duration_us, min_eof_us, max_eof_us and uncertainty_us including interrupt latency, sensor jitter and measurement uncertainty. Use only measured fixed settings. Validate across load, temperature and startup. Do not use automatic exposure with this scheme.

Both completions must resolve uniquely to the same observed trigger in the USB epoch. The build rejects worst-case skew above 100 µs. Validate that GPIO26 also retains its DVP input and the edges are captured without loss. No qualified timing or register file ships with this project. Synthetic fixture data are solely for regression testing.

### Verify a calibrated profile against a separate optical run

1. Measure trigger to exposure offsets independently first. The collector stores one pending image per eye. The entire span from the earliest allowed completion in either eye to the latest in either eye must fit strictly within one nominal period rounded down to integer microseconds. Measure actual jitter and verify the order again on the device.
2. For the USB OH3 bench build above add `-D OH3_TIMING_TRACE=ON` to the IDF configuration command. Keep the same exact profile file and record the firmware digest. Only calibrated pairs successfully submitted by the USB writer enter a 32-entry diagnostic queue. A lower-priority UART task logs decimal device, calibration revision, USB epoch, trigger number, captured edge, left EOF, right EOF and cumulative trace drops. The edge is recovered from the calibrated left timestamp and its configured offset. Capture the boot profile line and every OH3TIME line through a single continuous session. A gap or reported trace drop invalidates comparison. Check first and last frame IDs against the independent stimulus and host recording too. Missing endpoints cannot be inferred from an isolated log.
3. Observe both actual exposure intervals with a calibrated optical time reference in both images and an independent recording of its timing relative to GPIO26. Match by independently identifiable stimulus and frame IDs. Map optical endpoints into the device clock, including the measurement and clock conversion error in each eye's bound. Never generate endpoints from the profile, EOF, or a nominal frame period. A single flash observed in both eyes only establishes overlap.
4. Supply a CSV with this exact header. Enter positive decimal integers in microseconds for timestamps and conservative endpoint error bounds rounded up. Copy the full printed profile digest into each row. This digest covers the entire input file including timing, unlike the inner timing object's digest.

```csv
profile_sha256,device,revision,epoch,trigger,edge_us,left_open_us,left_close_us,left_error_us,left_eof_us,right_open_us,right_close_us,right_error_us,right_eof_us
```

5. Run `python3 -B check_exposure.py profile.json optical.csv uart.log` using external measurement paths. The checker compares both logs one to one, tests exposure durations, midpoint uncertainties, completion order and the 100 µs inclusive bound. It reports observed trigger frequency separately. Repeat with both profiles, motion, temperature, restarts and load. Compare with trace disabled to quantify logging interference. Check host image integrity, sustained rate, clock drift and USB losses separately. A successful run covers only the supplied observations and cannot authenticate optical measurements or qualify the device by itself.

### Bench clock query

An attached USB bench device accepts a read-only vendor request (0xc0,
0x43, 28 bytes). wValue and wIndex contain the low and high halves of a
host nonce. The reply contains CLK1, echoed nonce, AVIS device ID, attach
epoch, esp_timer_get_time in microseconds and IEEE CRC32 over the first
24 bytes. Fields after the magic are little-endian uint32 except for the
uint64 timer. This measures timer correspondence only. No camera settings,
exposure flags or calibration data change. OH4 and H4 support is unverified.
