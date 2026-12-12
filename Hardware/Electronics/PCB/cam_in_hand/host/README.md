# Wrist data receiver and replay

Run in an isolated Python 3.11+ environment with requirements.txt and libusb. No commands are sent to the motor controller. Use unique external archive paths. At VGA60 raw images alone use 36.864 MB/s or about 1.06 TB in eight hours. Check free space before recording.

1. Run `python stream.py --usb "$VID_PID" --archive "$RAW"` with the authorized VID:PID in hex. Reconnect by starting a fresh archive. Replay with `python stream.py --replay "$RAW" --archive "$COPY"`. JSON counters report receiver throughput and skew. A timing-unknown pair stays in the raw archive and is refused for depth.
2. Use `python reconstruct.py "$RAW" calibration.json poses.json masks.npz "$NEW_OUTPUT" --truth 200 --roi roi.npy` for offline rectified stereo in mm. Omit both truth arguments for unscored data. Nonzero exit on rejected, incomplete or missing calibrated outputs. Field data are required for qualification.
3. Run `VISION_FIXTURE="$EVIDENCE/wire" python -B -W error -m unittest -v` to test C and Python agreement plus synthetic geometry. The fixture path must be an unused executable path in the evidence directory.

## Calibration inputs

Use one device, epoch series and profile per archive. JSON calibration needs integer device and nonzero revision, size [width,height], K_left and K_right (3×3 OpenCV pinhole), D_left and D_right (distortion vectors), right_from_left and wrist_from_left (4×4 rigid transforms in mm), and max_gap_us. Use fusion.hand_eye with synchronized base_from_wrist and camera_from_target matrices for a static target. Verify against independent poses. Images must match the calibration crop and binning.

Poses JSON maps each decimal epoch string to ascending [device_us,base_from_wrist] samples already transformed into the device clock. Do not substitute packet arrival. Masks NPZ contains one boolean rectified exclusion mask per device-epoch-pair string. Missing masks or unbracketed poses withhold results. The fixed boolean ROI includes every assessed pixel, including invalid ones in the coverage denominator.

Optional range and thermal calibration objects each require wrist_from_sensor, K for a rectified zone grid, max_gap_us, max_age_us, min_support and max_spread_mm. Register each half at its own measured time. Range residuals assume radial distance in mm. Validate this convention, distortion, mounting orientation and scene motion before use. No object tracking or controller integration is authorized by this replay.

## AVIS v1

Little endian 56-byte header per protocol/vision.h. Type 1/2 is left/right mono8. Type 3 is 64 row-major 6-byte zones (unsigned mm, unsigned sigma mm, count byte, status byte). Type 4 is a parity byte and 384 row-major signed centidegree values in MLX chess mode with -32768 invalid. Type 5/6 are calibration/health records retained as opaque bytes. Flags 1 valid, 2 measured acquisition midpoint, 4 precision profile. CRC32 covers payload and first 52 header bytes separately. Epoch changes invalidate pending observations. Sequence advances globally. Restart epoch before pair ID wraps. EOF times from bench firmware lack midpoint validity. They cannot qualify synchronization. Auxiliary encoders and physical clock alignment are still required.

The ROI result scores stereo only. Use `--require-aux` to reject outputs missing valid range and both thermal subpages. This checks availability, not thermal accuracy. Pair-ID gaps are counted independently of transport sequence gaps. Same-epoch exposure time must increase for both eyes.

## Motion-aware snapshot replay

Supply a calibration object named `timing` containing `uncertainty_us` (bounds for left, right, range and thermal), `residual_mm_s` (upper bound on uncorrected relative scene speed including angular motion) and `budget_mm` (permitted spatial displacement). Establish these from measured clocks, exposures and the motion envelope. Never set speed to zero solely because pose interpolation is enabled.

Replay considers only the latest received sample per auxiliary channel in the same session and calibration. A sequence gap clears the cache. Supply measured midpoint flags and nonzero integration durations covering all constituent scans. Timing error plus absolute midpoint offset plus half-duration, multiplied by residual speed, must fit the budget. The worst-case binocular skew including both clock bounds must stay within 100 µs. Without timing calibration, stereo-only diagnostics remain possible and auxiliary measurements are withheld.

Inspect `timing_json` for each channel's original offset, sequence, window and eligibility. A complete snapshot requires fresh range and both thermal halves, timing eligibility and explicit calibration policy under `snapshot`. Supply positive max_sigma_mm, max_residual_mm and max_subpage_gap_us plus positive integer min_range_zones and min_thermal_cells_per_half. Contradictions and insufficient coverage withhold completion. Inspect snapshot_json and range_usable. At unequal rates most stereo pairs cannot have a new thermal frame. Use --require-aux only when every pair must qualify.

AVIS v1 type 7 uses a single 54-column × 42-row grid and requires range.grid = [54,42]. Type 3 remains 8 × 8. Each normalized radial observation uses little-endian uint16 mm, uint16 sigma mm, uint8 count and uint8 status. Status 5 denotes valid single return in the host encoding. Confirm native status mapping, range convention and grid orientation before implementing device conversion. Neither replay nor timestamp association proves simultaneous integration.
