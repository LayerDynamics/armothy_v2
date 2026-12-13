# OH3 and hand receiver and replay

## OH3 and H4 optical simulation

Use the explicit calibration profile `sensor_profile=H4-optical-v1`. The host
reserves hand revisions 0x48040001 through 0x4804ffff for this trial.
The first revision represents the 50 mm simulated lens. No thermal fields
or packets are permitted. Legacy profiles still require both thermal pages.
An optical snapshot requires fresh mapped hand imagery and L9 range with
valid synchronous stereo, coverage, agreement and timing checks. The trial
IMU is separate diagnostic data. This is an offline profile without a
validated device calibration or physical USB timing.

From the checkout root, choose an unused output directory outside the checkout.

```sh
.armothy-runtime/venv/bin/python Control/sim/teleop_record.py --workbench-sensors "$EPISODE" --wrist-profile h4-36-m20-r2-oh3-oblique-focus50
.armothy-runtime/venv/bin/python Hardware/Electronics/PCB/cam_in_hand/host/benchmark_split.py --h4 --moving --overlap --seconds 2 --threads 4
```

The benchmark uses a synthetic textured plane. Build the optional native
projector below for latency comparisons. The workbench uses H3 mechanical
proxies with the thermal body disabled and identical physics settling time.
It retains a trial IMU. It does not model an as-built H4 assembly.

`sensor.scene_tool_surfaces` is a diagnostic array in the recorded episodes.
Each row gives the frame-local patch label, median observed XYZ in tool mm,
nearest sampled distance to the tool center in mm, zone count, wrist image
projection count and stereo agreement count. Empty rows mean no fresh
eligible patch. A median of visible samples can be far from the object's
center. Never use it as a grasp target. Each frame is segmented independently.
Motion authorization remains disabled.


## H4 tabletop vial diagnostics

For accepted overhead pairs in H4 scene replay, the host fits simulated
flat grayscale silhouettes in both VGA eyes to an upright 28 mm diameter,
50 mm high cylinder resting on the base Z=0 plane. The left score excludes
the arm mask. The right score includes occlusion. The fit assumes aligned
undistorted stereo and a stationary tabletop object. A fitted Z center of
25 mm follows from the prior. It cannot establish lift, tilt, color identity,
or the presence of a vial on physical hardware.

Recorded `sensor.scene_vial_centers_base_mm`, `scene_vial_gray` and
`scene_vial_fit_iou` give each candidate's center, brightness and left/right
silhouette overlap. `scene_vial_surface_base_mm` gives visible left-ray
intersections with the fitted cylinder. `scene_vial_surface_index` points
to the center row and `scene_vial_pixel` to the flattened left pixel. These
arrays may be empty or absent after a veto. They are excluded from measured
clouds, coverage, policy eligibility and motion authorization.

## Wrist images between stereo pairs

`reconstruct(..., hand_frame=callback)` offers each accepted wrist image in
device time before the stereo path chooses its latest sample. The callback
receives an immutable AVIS record. A `None` event invalidates local temporal
history on discontinuities, including a sequence gap, a restart or invalid
image metadata. Start each replay with fresh history. The callback runs
synchronously. Bound its work and count any downstream queue losses. This
interface does not authorize a robot-space position or a motion command.
The split clock model, pose support and snapshot checks still apply to fusion.
AVIS v1 has no crop origin. The assembly revision must identify the exact
calibrated crop and mirror orientation before any physical use.

Run `python benchmark_split.py --seconds 2 --moving --hand-hz 120 --overlap`
with the native library described below. The synthetic plane test checks the
payload and timestamp of every wrist frame, including images superseded for
stereo association. It checks the projected wrist grid only at stereo cadence.
The separate split-distance scenarios retain their 30 Hz geometry.

The 60 and 120 Hz plane trials enable `hand.camera.stable_raster`. This optional
mode resolves near-half-pixel ties in locally aligned 1:1 rows and columns.
It requires both source neighbors within 0.1 px of the same phase, within
0.1 px across the scan line and within 1 mm of the central depth or the
configured spread limit, whichever is smaller. Each axis can differ from the
projected center by up to 0.6 px. The algorithm preserves masks and rejects
conflicting depths before and after assignment. It never creates a new XYZ
sample. Compare support and error on installed optics before enabling the
mode in deployment. Rebuild the C library for `project_stable_v1`. Older
libraries use the Python implementation for this option.

## Thermal observation history

With scene history enabled, a calibrated rectified thermal array may opt into
`thermal.ray_model = "rectified_pinhole"`. Only use this with a verified pixel map.
Each `async_thermal_{0,1}_` prefix denotes one previously acquired checkerboard
page. The six integers in `source` are device, acquisition epoch, sequence,
original device time in microseconds, integration duration in microseconds and
calibration revision. Deduplicate by device, epoch and sequence across bundles.
`us` is the mapped midpoint. `age_us` is relative to the stereo reference.
`window_us` includes the half exposure and timing uncertainty.

Each valid cell carries apparent temperature in `C` and a base-frame unit
`direction` from `origin_mm` at acquisition. Missing cells remain NaN.
These rays have no measured depth. Keep them separate from registered surface
temperatures. `stereo_time_usable` only describes timing. Neither that flag nor
the presence of both pages qualifies a snapshot or permits motion. Offline
workbench samples expose the pages under `observation.history.thermal_{0,1}_`.

## Observation-only policy input

With scene history enabled, `reconstruct.py --policy-latest` publishes the latest eligible registered bundle by atomic hard link replacement inside its new output directory. This requires a filesystem supporting hard links. It preserves original left and right monochrome images, wrist image, registered metric arrays and timing. The optional portal JPEG preview is independent. Capture currently archives USB streams. A continuously running registered scene producer, live robot time alignment and physical H2.2 acquisition remain open.

On the reconstruction host, `Control/sim/eval_policy.py` accepts `--portal-url URL --vision-input PATH/policy-latest.npz --vision-clock CLOCK.json --onnx MODEL`. This configuration reads robot state and prints predictions without acquiring a control lease or sending actions. Use only a measured clock mapping. The JSON requires `identity` [OH3 device, epoch, calibration], `valid_us` [first, last] in OH3 time, `host_start_us` in local monotonic microseconds corresponding to first, `scale` in host µs per OH3 µs and `uncertainty_us`. The hand-to-overhead clock fit is separate. Old archives cannot substitute for live observations. Stale, repeated and mismatched bundles abort evaluation. The default stereo delivery bound is 50000 µs. Each auxiliary exposure must remain within the configured history limit and all channels must still satisfy the calibrated motion budget through the time of reading. Robot state is read separately and has no proven temporal alignment to the scene.

A coverage-only failure can publish local observations when independent hand range feedback remains available. The final timing field identifies this case. The complete snapshot remains false. The hand tensor includes projected zone index, optical Z and validity. Thermal channels retain raw temperatures, separate stereo and ToF support coordinates and validity per subpage. Position at a zone centre is an estimate over a finite field. A missing stereo pair still prevents publication.

The ONNX input contract uses batched float32 arrays. State holds seven joint angles and jaw opening. Three raw camera inputs named `observation.images.overhead_cam`, `observation.images.overhead_right_cam` and `observation.images.wrist_cam` use channel-first replicated grayscale divided by 255. Five `observation.vision.*` inputs follow the exact channel order in `Control/sim/vision_inputs.py` function `features`. The scene is rectified. Raw image indices differ from rectified depth indices. Models must use the matched calibration. ACT uses declared image keys only. No released model is qualified for the new observations.

## Whole-scene observations for model evaluation

Set `scene_history_us` in split replay calibration to a positive integer to enable the rolling map. `split_distance.py` uses 150000 µs for synthetic history only. This is a retention limit. It grants no permission to use an old observation for motion. Replay needs fixed overhead stereo, hand registration, timing, snapshot limits and calibrated rectified radial range for independent ToF positions. Keep historical recording short because full-resolution arrays add substantial storage.

1. Use `base_mm`, `confidence`, `scene_live` and `scene_jaw_mask` for the current overhead observation. `scene_base_mm` also retains last-seen points along each ray. `scene_age_us` is zero for live points and NaN for unknown history. A jaw mask indicates expected self-occlusion. Other holes have unknown cause.
2. After a return, inspect `scene_delta_z_mm` and `scene_prior_age_us`. Positive change means a farther surface along the fixed rectified ray. Either motion or an association error can produce a change. No identity or velocity is assigned.
3. Each scene layer (hand_camera, range, thermal_0, thermal_1) retains the latest registered evidence separately in base mm. Check its `new`, `sequence`, `anchor_us`, signed `age_us` and `within_budget` fields. Positive age means earlier acquisition. A repeated layer carries no new evidence. Never treat a timing check alone as validation of position. Range stereo support codes +1, 0 and −1 mean agreement under snapshot limits, no corroboration and conflict. Conflict points remain in raw observations and are withheld from the scene range layer. Hand intensity is indexed by flattened hand pixel. Its registered depth and stereo-based thermal placement inherit stereo support.
4. Keep predictions in a separate output with time, uncertainty and source. Evaluate them against independently observed reveals. Never write predictions into the sensor inputs, direct coverage or grasp qualification. Live policy ingestion and learned scene inference are unimplemented. No control commands are issued.

#### Current measured cloud

With scene history enabled, `scene_cloud_base_mm` is an N × 3 float32 array in robot-base millimeters. Row-aligned `scene_cloud_source` values denote live stereo (0), independent wrist ToF (1), and wrist ToF with stereo agreement (2). Rows retain distinct measurements even where views overlap. Do not count overlapping rows as independent object detections. `scene_cloud_source_index` indexes the flattened rectified left image for 0 and the flattened range grid otherwise. `scene_cloud_wrist_pixel` is the row-major wrist pixel or −1 when no eligible projection exists. Projection does not establish line of sight or surface identity.

Use `scene_cloud_stereo_confidence` for stereo and `scene_cloud_range_sigma_mm` for ToF. The other field is NaN. Look up stereo time via `reference_us` and the two windows in `timing_json`, and wrist times via `range_observed_us` and `hand_us`. Retain `overhead_identity` and `aux_sources_json` with the cloud. Historical layers stay separate. A veto drops wrist contributions and pixel links. Raw disagreements remain diagnostic. A populated cloud never overrides `snapshot_complete` or authorizes movement.

The workbench saves these fields under `sensor.scene_cloud_*`. Its learning reader exposes them under `observation.history.cloud_*` as variable-length measurements, outside fixed policy tensors.

Run `python -B -W error -m unittest test_scene_map test_overhead` in this directory. Use `python -B split_distance.py --model CIL023 --depth 930 --width 640 1280 --seconds 2 --overlap` for paced synthetic evaluation. A geometry failure exits nonzero even when layer counts are correct.

Run in an isolated Python 3.11+ environment with requirements.txt and libusb. No commands are sent to the motor controller. Use unique external archive paths. At VGA60 raw images alone use 36.864 MB/s or about 1.06 TB in eight hours. Check free space before recording.

1. Run `python stream.py --usb "$VID_PID" --archive "$RAW"` with the authorized VID:PID in hex. Reconnect by starting a fresh archive. Replay with `python stream.py --replay "$RAW" --archive "$COPY"`. JSON counters report receiver throughput and skew. A timing-unknown pair stays in the raw archive and is refused for depth.
2. Use `python reconstruct.py "$RAW" calibration.json poses.json masks.npz "$NEW_OUTPUT" --truth 200 --roi roi.npy` for offline rectified stereo in mm. Omit both truth arguments for unscored data. Nonzero exit on rejected, incomplete or missing calibrated outputs. Field data are required for qualification.
3. Run `VISION_FIXTURE="$EVIDENCE/wire" python -B -W error -m unittest -v` to test C and Python agreement plus synthetic geometry. The fixture path must be an unused executable path in the evidence directory.

## Calibration inputs

Use one overhead profile per replay. Interleave complete AVIS records only. Each USB connection needs its own byte decoder. JSON calibration needs nonzero unsigned 32-bit integer device and revision fields, size [width,height], K_left and K_right (3×3 OpenCV intrinsics), D_left and D_right (distortion vectors), right_from_left and base_from_left (4×4 rigid transforms in mm), and max_gap_us. OH3 uses a fixed left-to-base transform. Only historical moving stereo calibrations use mount="wrist" and wrist_from_left instead of base_from_left. Verify against independent poses. Images must match the calibration crop and binning.

Poses JSON maps each decimal epoch string to ascending [device_us,base_from_wrist] samples already transformed into the device clock. Do not substitute packet arrival. Masks NPZ contains one boolean rectified exclusion mask per device-epoch-pair string. Missing masks withhold stereo. Missing poses withhold hand registration or historical moving stereo. The fixed boolean ROI includes every assessed pixel, including invalid ones in the coverage denominator.

Optional range and thermal calibration objects each require wrist_from_sensor, K for a rectified zone grid, max_gap_us, max_age_us, min_support and max_spread_mm. Register each half at its own measured time. Range residuals assume radial distance in mm. Validate this convention, distortion, mounting orientation and scene motion before use. No object tracking or controller integration is authorized by this replay.

## AVIS v1

Little endian 56-byte header per protocol/vision.h. Type 1/2 is left/right mono8. Type 3 is 64 row-major 6-byte zones (unsigned mm, unsigned sigma mm, count byte, status byte). Type 4 is a parity byte and 384 row-major signed centidegree values in MLX chess mode with -32768 invalid. Type 5/6 are calibration/health records retained as opaque bytes. Flags 1 valid, 2 measured acquisition midpoint, 4 precision profile. CRC32 covers payload and first 52 header bytes separately. Epoch changes invalidate pending observations. Sequence advances globally. Restart epoch before pair ID wraps. EOF times from bench firmware lack midpoint validity. They cannot qualify synchronization. Auxiliary encoders and physical clock alignment are still required.

The ROI result scores stereo only. Use `--require-aux` to reject outputs missing valid range and both thermal subpages. This checks availability, not thermal accuracy. Pair-ID gaps are counted independently of transport sequence gaps. Same-epoch exposure time must increase for both eyes.

## Motion-aware snapshot replay

Supply a calibration object named `timing` containing `uncertainty_us` (bounds for left, right, range and thermal), `residual_mm_s` (upper bound on uncorrected relative scene speed including angular motion) and `budget_mm` (permitted spatial displacement). Establish these from measured clocks, exposures and the motion envelope. Never set speed to zero solely because pose interpolation is enabled.

Replay considers only the latest received sample per auxiliary channel in the same session and calibration. A sequence gap clears the cache. Supply measured midpoint flags and nonzero integration durations covering all constituent scans. Timing error plus absolute midpoint offset plus half-duration, multiplied by residual speed, must fit the budget. The worst-case binocular skew including both clock bounds must stay within 100 µs. Without timing calibration, stereo-only diagnostics remain possible and auxiliary measurements are withheld.

Inspect `timing_json` for each channel's original offset, sequence, window and eligibility. A complete snapshot requires fresh range and both thermal halves, timing eligibility and explicit calibration policy under `snapshot`. Supply positive max_sigma_mm, max_residual_mm and max_subpage_gap_us plus positive integer min_range_zones and min_thermal_cells_per_half. Apply max_subpage_gap_us to the worst midpoint separation. The nominal gap plus both timestamp error bounds includes sensor and clock mapping uncertainty. No cancellation is assumed. Contradictions and insufficient coverage withhold completion. Inspect snapshot_json and range_usable. At unequal rates most stereo pairs cannot have a new thermal frame. Use --require-aux only when every pair must qualify.

AVIS v1 type 7 uses a single 54-column × 42-row grid and requires range.grid = [54,42]. Type 3 remains 8 × 8. Each normalized radial observation uses little-endian uint16 mm, uint16 sigma mm, uint8 count and uint8 status. Status 5 denotes valid single return in the host encoding. Confirm native status mapping, range convention and grid orientation before implementing device conversion. Neither replay nor timestamp association proves simultaneous integration.

## Two-board replay

All hand measurements require pose coverage across the complete integration interval expanded by timestamp uncertainty. The pose index rejects nonfinite or unordered times and checks gaps and transforms within the window. Each sensor uses its own midpoint pose. A valid midpoint sample alone is insufficient. The maximum age constraint includes the half-duration and timestamp uncertainty.

Within one stereo pair, up to four workers register independent channels. The host joins them before deciding whether a snapshot is complete. Once a complete split snapshot uses a sample, later products retain its source metadata and omit its derived arrays until a fresh sample arrives. Inspect already_fused and snapshot_json. The latest-record policy counts superseded_hand_camera, superseded_range and superseded_thermal between received pairs. Inspect pending_aux at end of input and discarded_on_restart, discarded_on_disconnect or discarded_on_gap for interruptions. These counters describe replay selection. The raw archive remains the source for all received observations.

Pass `--overlap` to reconstruct.py to process the next stereo pair while the previous pair finishes registration and delivery. With overlap=True the Python output callback runs on a single ordered worker. Its exceptions propagate to the caller. The decoder waits for the pending result before reusing freshness state, crossing epochs or returning. Serial delivery remains the default for callers that require main-thread callbacks.

Use merged.avis with the matching version of the host tools. On a disconnect after an identified record, capture_split.py inserts a host-only type 9 boundary into the merged archive. This record identifies the affected device and epoch with the other header values zeroed and one zero payload byte. Device input rejects type 9. Reconnection requires a new nonzero epoch from that endpoint. Previously seen epochs are retired, including after an unplug. Raw files retain the original bytes, including rejected records. Inspect events.jsonl for stale_epoch, decoder errors and raw byte boundaries. Replaying concatenated raw files or older merged files without boundaries cannot prove disconnect isolation.

Type 10 is a host-only gap marker. The capture process writes it in order when a decoder detects damage or rejects a stale or zero epoch. It uses the affected device ID, the last active epoch (zero if unknown), zero remaining fields and one zero payload byte. USB readers reject type 10. A gap clears the affected device's incomplete images and all cached hand observations. Damage in the merged bytes clears both devices' pending images because its source is unknown. Epoch retirement and timestamp checks remain active. A later complete pair can still be inspected. Any recorded gap makes reconstruct.py exit nonzero, including damage after the last valid pair. Use --require-aux to reject incomplete multisensor products as well.

Capture also records a gap when a connection ends with partial bytes, including a deliberate Ctrl-C mid-record. Review trailing byte counts in events.jsonl to distinguish a truncated capture from a failed payload checksum. Older archives can omit decoder failures. Compare raw files and events.jsonl with the merged data.

### Mixed-rate benchmark

With the native library enabled as described below, run `python -B -W error benchmark_split.py --seconds 5`. This feeds encoded VGA stereo at 60 pairs/s or full stereo at 15 pairs/s into reconstruction with independent synthetic VGA hand imaging at 30 Hz, 54 × 42 range at 15 Hz and alternating thermal halves at 16 Hz. Hand rates, 50 µs exposures, 1000 µs sensor windows and clock bounds are test inputs. The scene is an ideal stationary plane at 200 mm. It exercises neither the installed overhead workspace nor physical motion. The central 40% of width and height constitute the stereo evaluation region.

The benchmark checks distinct observation identities, profile counts, superseded hand frames and timing decisions. With a 1 mm displacement budget it expects eight complete snapshots per second at a residual motion bound of 5 mm/s and none at 500 mm/s. The latter is a rejection test. A residual speed bound describes uncorrected motion after compensation and requires separate measurement. A robot speed of 500 mm/s does not itself establish this bound.

Service time measures handoff to decoding through arrival at the in-memory output callback. By default queued latency models periodic serial processing. Use `--paced` to schedule actual packet delivery from a monotonic clock or `--overlap` for the same schedule with overlapping processing. Both paced modes measure queued latency from each scheduled release through callback entry. Late input, packet preparation and previous-frame scoring can delay subsequent results. final_backlog_ms measures only the last result's excess beyond one frame period. Inspect input lateness, peak delay, per-second p95 and late output counts to catch temporary stalls. An overlapping result can span more than one period without an accumulating queue.

No mode measures USB transport, archive I/O, robot application contention or device acquisition delay. Verify timing on the installed host. A successful benchmark exit checks association semantics only. Examine backlog and latency independently.

### Moving hand check

Run `python -B -W error benchmark_split.py --seconds 1 --moving --overlap` with the native library. The simulated wrist translates ±50 mm at 500 mm/s with ideal instantaneous reversals. At each 30 Hz camera sample the image shifts by a known integer number of pixels. The scorer identifies the shift directly from texture and checks 1,296 hand pixel locations against the reconstructed world coordinates on a plane at 200 mm. It requires ≥90% support and ≤2 mm p95 error in every scored projection. An 8 ms injected pose lag failed spatial accuracy. At 10 ms, half-pixel rounding also reduced support.

In moving-gap.jsonl the worst frame p95 was 0.2234 mm or less at VGA and 0.4793 mm or less at full resolution. At 5 mm/s residual motion the replay scored 30 distinct images in 56 projections at VGA and 15 distinct images in 15 projections at full resolution. Both delivered eight complete snapshots. At 500 mm/s residual both withheld all complete snapshots. All four runs missed latency targets while solver jobs were active. The 5 mm/s residual cases reached 3644.90 and 3000.50 ms queued p95 respectively. Scoring adds work. Use the static benchmark for baseline timing.

The updated moving replay also samples a fixed temperature gradient of 0.05 °C/mm along base X. It scores both checkerboard halves independently using their own acquisition positions. Range zone centers follow the known camera path at 15 Hz. Only complete snapshots contribute to these two scores. The synthetic 200 mm plane gives a 10 mm thermal cell pitch and 6.25 mm range pitch. A submillimeter error in the center of support does not imply submillimeter sensor resolution.

In spatial-v1.jsonl the worst per-page p95 thermal support error was 0.3121 mm or less at VGA and 0.1632 mm or less at full resolution. Corresponding range bounds were 0.2533 and 0.1276 mm. At 5 mm/s residual, eight snapshots qualified per profile and queued p95 was 594.22 and 313.31 ms respectively, both failing. Fault injection shifted each sensor mounting transform by 6 mm independently. The replay scorer detected both errors using known ground truth. Live registration cannot infer an unknown mount error from a uniform target alone.

This verifies ideal translation and clock association only. Integer shifts avoid subpixel blur. Physical pose uncertainty, rotation, occlusion, depth edges, thermal drift and target-host latency still need measurement.

### Robot-frame sensor support

Rebuild the optional native library before use. Both project_grid_v2 and zone_medians_v1 are required. The latter computes the exact median of accepted radial distances per zone in place. Rejected zones retain NaN. Older libraries lack the median entry point. Reconstruction returns range_support_base_mm, thermal_0_support_base_mm and thermal_1_support_base_mm as H × W × 3 arrays. Each row and column indexes the corresponding sensor measurement. Each XYZ tuple is the arithmetic center of the valid stereo points in that zone in robot coordinates, weighted by stereo pixel count. Sparse zones, invalid readings and excessive depth spread yield NaN. The center can be biased by partial visibility. It describes the sampled surface region and cannot locate a feature within the zone. Retain the original observation and timestamp. Check range_usable, range_disagreement, timing_json and snapshot_complete before use. Diagnostic centers may exist for measurements rejected by subsequent confidence checks.

### Native range association timing

On the development Mac, run the native build instructions below and repeat `benchmark_split.py --moving --overlap --seconds 5`. The before and after runs matched in coverage, accuracy, association counts and snapshot decisions across all four ideal workloads. The new full-resolution low-residual case still had two late outputs. At 500 mm/s residual motion, both profiles withheld all complete snapshots because the thermal sampling windows exceeded the spatial budget.

The three-second split-distance sweep after this change met the p95 latency target in 11/12 cases. All 12 failed geometry. With CIL023 at 930 mm and VGA the measured queued p95 was 56.28 ms. Repeating that configuration in original, revised, revised, original order gave 157.51, 53.35, 22.26 and 93.51 ms. Mean registration and delivery fell from 5.40–5.78 to 3.06–3.22 ms. Stereo alone averaged 14.59–15.42 ms against a 16.67 ms period. Timing varied with host load. Keep qualification open. See V-S07 for raw records.

### Separate overhead and hand distances

Use `python -B -W error split_distance.py --model CIL914 --overlap --seconds 3` and repeat with CIL023 for a paced screen. Check geometry_passed and latency_passed separately. The combined result requires both geometry and p95 queued time to the output callback within 50 ms at VGA or 100 ms at full resolution. Without --overlap, latency_passed is null and passed covers geometry only. Review final_backlog_ms, per-second latency and late_outputs separately. No result qualifies installed throughput. The clock starts at scheduled input and includes queueing behind previous processing and scoring. Capture, USB and robot control are outside the timed path.

The three-second development-host sweep in `~/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/moving-1797111922888/CIL*.jsonl` produced 1,350 pairs across twelve configurations. All missed both screens under concurrent system load. Seven configurations produced 24 complete snapshots per three simulated seconds despite these failures. At 930 mm with full-resolution CIL023, direct hand support was about 27.4% with 2.097 mm worst-frame p95 hand error. Treat the optical result separately from machine-dependent timing. An alternating comparison of a reusable buffer trial in interleaved.jsonl showed no consistent improvement. The original matcher remains in use.

Run `python -B -W error split_distance.py --model CIL914` and repeat with CIL023. Both exit unsuccessfully if any configuration misses a geometry screen. Use the native library above for development speed. The screen checks a stationary textured plane at 780, 930 and 980 mm from the stereo midpoint and 200 mm from the translating hand. Both optics use the same texture. Coordinates refer to the initial hand camera, positive Z toward the scene. The assumed ToF and thermal Y offsets of −22.7 and +14 mm are differences between PCB reference centers. The real receive window, lens center, rotation, standoffs and distortion require calibration. The simulated wrist moves at 500 mm/s with perfect known poses and a 5 mm/s bound on remaining motion. Range windows are 4 ms at 15 Hz. At this speed the housing traverses 2 mm per window. The renderer samples midpoints without integration blur, gripper obstruction or hardware noise.

The screen retains the 90% textured workspace coverage goal. It additionally tests whether 90% of a 180 × 180 pixel hand region has a direct supporting stereo point and whether registered points meet 2 mm p95. The hand percentage is a diagnostic for dense transfer, separate from workspace coverage. No hole filling. It counts all distinct hand images used at the selected stereo cadence and requires eight complete snapshots in one second. All 12 configurations failed. A complete snapshot means fresh associated channels met the configured checks. It carries no guarantee of grasp accuracy.

| Lens approximation | Profile | Workspace coverage | Minimum direct hand support across heights | Worst hand p95 | Complete snapshots at 780 / 930 / 980 mm |
|---|---|---:|---:|---:|---:|
| CIL914 | VGA | 100% | 8.25% | 5.93 mm | 8 / 0 / 0 |
| CIL914 | Full | 99.98–100% | 5.28% | 10.39 mm | 0 / 0 / 0 |
| CIL023 | VGA | 49.21–77.30% | 24.60% | 4.35 mm | 8 / 8 / 8 |
| CIL023 | Full | 100% | 24.60% | 4.33 mm | 8 / 8 / 8 |

### Grasp region and sampling limits

Configure `hand.direct_roi` as integer [x, y, width, height] in hand image pixels. The split screen uses [230, 150, 180, 180]. Count only directly projected correspondences, including masked and missing pixels in the denominator. Each configured result includes hand_direct_roi, hand_direct_fraction and hand_direct_covered. A missing projection contributes zero. The CLI fails the configured screen if any registered image falls below 90% or no complete snapshot meets the coverage threshold. The counters covered_snapshots and sparse_snapshots partition complete snapshots. Without this configuration no regional coverage claim is available. A coverage pass alone says nothing about depth error or permission to move.

Run `python -B -W error sampling_study.py` with the native library. This generates four diagnostic projections over one full lateral cycle for each of the twelve lens, height and resolution cases. The perfect case projects every rectified pixel at true depth. The second case keeps only the matcher's valid pixels at true depth. The third also rounds ideal disparity to the nearest sixteenth of a pixel. The final case uses reconstructed points. The first three controls depend on ground truth and cannot be used for online reconstruction. Compare to split_distance.py for the original measurements. The simulation assumes equal pixel pitch in both overhead modes and the same hand optics throughout. Actual sensor crop and binning remain unconfirmed.

For parallel, aligned views of this flat target, changing focal length or height alone cannot satisfy both coverage screens. At least 5,670 of 6,300 bench points must be in frame. For each possible count of columns c and rows r with c × r ≥ 5,670, the square rectified pixel pitch must span at least the larger of 10(c−1)/width and 10(r−1)/height mm. Minimizing that bound gives 1.3542 mm at VGA and 0.775 mm at full resolution. The hand region spans 120 mm per axis. Even counting both endpoints, at most 89 or 155 direct samples fit per axis, respectively. This gives optimistic limits of 24.45% and 74.15% for perfect depth when the bench requirement also holds. These limits do not cover tilted mounts, other hand optics or a second local depth source.

CIL023 at 930 mm and VGA landed 27.56% with perfect depth and 27.39% in replay, but covered only 68.13% of the bench with valid depth. Worst-frame p95 hand errors were 0.404 mm for perfect depth, 0.455 mm for rounded ideal disparity and 2.098 mm for actual matching. Changing the number of samples and improving depth precision are distinct problems. Across the one-second split tests all 56 complete snapshots had sparse direct support. Keep the separate workspace and hand diagnostics open.

### Local range diagnostics

For a calibrated rectified radial input, set `range.distance_model` to `rectified_radial_mm`. The result includes `range_observed_base_mm` at `range_observed_us`. It back-projects each valid single-target radial observation along a normalized zone-center ray. Invalid status, excess sigma and multiple targets give NaN. These are local observations independent of stereo support. They remain diagnostic even on stereo disagreement. Check the supplier's zone orientation, validity encoding and any firmware distortion correction before interpreting physical results.

Optional `hand.axis_diagnostic` parameters for the simulated plane are `{"max_residual_mm":1,"max_neighbor_mm":10,"min_cosine":0.8}`. The camera-axis intersection uses the nine nearby valid returns. It requires an unmasked principal point, a bounded mutual timing window, an enclosing quadrilateral, small neighbor steps and a consistent plane. Inspect `diagnostic_axis_base_mm`, `diagnostic_axis_normal_base`, `diagnostic_axis_center_zone`, `diagnostic_axis_max_residual_mm` and `diagnostic_axis_window_us`. No point is returned on failed geometric support. This diagnostic never upgrades snapshot status. The camera axis and grasp point require separate registration.

Each trial produced 15 ideal range maps and 15 axis estimates. The largest axis error was 0.18 mm on this one synthetic plane. A common +6 mm injected range bias left the plane residual below 1 mm while shifting the estimate by over 5 mm. A small residual cannot bound absolute position. The [ST VL53L9CX datasheet, Rev 9, §§8.3–8.4](https://www.st.com/resource/en/datasheet/vl53l9cx.pdf#page=30) describes radial conversion and reports short-range indoor center accuracy under 8 mm in its 54 × 42 precision test at 4 ms. The averaged metric cannot establish a 2 mm p95 bound. Qualify sensor-specific offsets, temperature, reflective surfaces, edges, occlusion and motion against independent ground truth before use.

### Independent hand image check on a stationary surface

Run `python -B -W error split_distance.py --model CIL914 --parallax --overlap` and repeat with CIL023. The optional replay policy is `hand.parallax = {"max_age_us":200000,"min_baseline_mm":30,"max_disagreement_mm":2}`. These provisional limits apply to the synthetic trial. The policy requires the axis diagnostic, time gating and rectified hand images with zero distortion and an integer principal point.

The host finds a 17 × 17 textured patch at the current principal point in a previous hand image. The previous view is selected by transverse displacement using registered wrist poses. A 100–350 mm depth interval defines the search region independently of the measured range. Weak, ambiguous, masked and poorly intersecting matches are withheld. The history holds at most 12 images. Timing bounds include both exposure half-windows and clock errors. The residual speed and spatial budget can shorten the allowed history. Gaps, restarts and disconnects reset it.

Inspect `parallax_base_mm`, `parallax_previous_us`, `parallax_baseline_mm`, `parallax_ray_miss_mm`, `axis_disagreement_mm` and `axis_corroborated`. With this policy enabled a missing or inconsistent estimate vetoes snapshot completeness. Other freshness and coverage checks still apply. A repeated unconsumed image may retain its original comparison. It never counts as a second view.

This diagnostic assumes a stationary, locally textured surface visible from both poses. It does not locate the tool center, certify object motion or establish absolute accuracy. A 3% overestimate of the camera translation can make a 200 mm target appear 206 mm away, agreeing with a biased range sensor. Check pose scale against independent metrology. Never infer grasp authorization from sensor agreement.

In `~/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/parallax-final-1797112464544/long-*.jsonl`, the five-second 780 mm trials corroborated 74 of 75 distinct range maps at VGA and 73 at full resolution. The replay yielded 39 of 40 required complete snapshots in both CIL023 profiles and CIL914 VGA. CIL914 full produced zero. The shortfall remains counted from startup. The trials assume ideal wrist poses, a stationary plane and a 5 mm/s residual motion bound. The reported latency ends at the in-memory callback on the development machine.

### Optional overhead wrist marker check

Run `python -B -W error test_markers.py` for the synthetic sweep and `python -B -W error -m unittest -v test_markers` for regression checks. The sweep assumes three visible monochrome spots on one face, a stationary front-facing plate, 12 image-plane rotations, 780/930/980 mm distances, and independent 0 or 0.1 pixel RMS jitter per coordinate. Resolution variants reuse each optical model's focal length in pixels and random draws. They are correlated. These are simulation inputs and no installation is approved.

The optional top-level calibration block used for the trial is

```json
{"markers":{"wrist_mm":[[-18,9,0],[16,9,0],[-18,-11,0]],"threshold":90,"edge_tolerance_mm":1.5,"reprojection_px":0.6,"pose_error_px":0.35,"max_age_us":100}}
```

Replay requires calibrated fixed stereo and timing. Only use with isolated marker imagery. Exactly three isolated unsaturated spots must be visible in each raw image. The detector rejects additional bright regions, missing points, poorly separated side lengths and multiple acceptable assignments. A unique rigid fit uses both images before consulting the two exposure-time wrist poses. The maximum pixel residual against those poses determines the veto. On a veto replay clears cached hand measurements and parallax history, marks the snapshot incomplete and returns nonzero from the CLI.

`marker_status=projection_only` means the projections agreed within tolerance. Inspect `marker_pixels`, `marker_fit_px`, `marker_pose_error_px` and `diagnostic_marker_base_from_wrist` where present. The diagnostic never drives motion, corrects poses or certifies orientation. A false match from reflections remains possible. The one-top/two-bottom arrangement cannot identify full pose from one or two lights alone under this method. Mechanical visibility, real roll and jaw travel, lens calibration, timing under motion, marker identification amid clutter and trajectory prediction are unqualified.

### Clock fit

Run `python clock_fit.py events.json` to produce one entry for hand.clocks. Supply at least three observations of the same numbered physical events captured independently on both devices. Each object in events needs positive integer hand_device, overhead_device, hand_epoch, overhead_epoch, event, hand_us and overhead_us. Use consecutive event numbers within one session. Device and epoch IDs must fit in 32 bits. Event numbers and timestamps must be below 2^48. Include two positive integer bounds alongside events in the JSON object.

* relative_rate_ppm bounds the instantaneous departure of the overhead clock rate from unity relative to the hand clock.
* event_error_us bounds the combined timestamp error in overhead microseconds including trigger skew, capture latency and quantization.

The fit uses endpoint slope, worst event residual, timestamp uncertainty, drift to the nearest event and a 1 µs numerical allowance. It requires continuous clocks without jumps. Independently verify both bounds and event identities before use. USB arrival timestamps cannot establish these bounds. Map each restart separately and do not extrapolate.

AVIS v1 type 8 carries a raw mono8 hand image with pair ID zero, valid and midpoint flags, measured exposure duration and the hand device's sequence, epoch and calibration revision. The precision flag selects 1280 × 800 instead of 640 × 480. These are replay formats pending selection and measurement of actual H2.2 acquisition modes. A complete split snapshot requires a fresh hand image, type 7 range and both thermal halves. Historical type 3 data can provide diagnostic residuals only in this mode. The proposed maximum clock mapping uncertainty is 1000 µs even for stationary scenes.

Supply hand.camera with size [width,height], K, D, projection (pinhole or fisheye), wrist_from_sensor, max_gap_us, max_age_us and max_spread_mm. Set timing.uncertainty_us.hand_camera and snapshot.min_hand_pixels. The pose series must cover the exposure including uncertainty. Provide a raw boolean exclusion mask named hand-DEVICE-EPOCH-SEQUENCE in masks.npz using decimal hand IDs. True excludes that pixel. Generate the mask independently for the installed gripper, occlusions and calibrated lens field.

The product contains hand_mono8, mapped hand_us, base_from_hand_camera and hand_stereo_index. Each entry is a flattened row-major index into the rectified overhead base_mm grid. A value of -1 means no association. The closest projected depth wins within the allowed spread. Larger disagreement invalidates the pixel. Projection assumes a static scene after pose compensation. A match alone cannot establish hand visibility or local positioning accuracy. Treat incomplete snapshots and their intermediate arrays as diagnostics.

The optional native projector handles four-term fisheye and four- or five-term pinhole distortion. Other supported models use OpenCV. From this directory, use a trusted external build directory for EVIDENCE and run both versions of the regression suite.

```sh
cc -O3 -std=c11 -Wall -Wextra -Werror -ffp-contract=off -fPIC -shared hand_projection.c -lm -o "$EVIDENCE/hand.so"
unset ARMOTHY_HAND_PROJECTOR
VISION_FIXTURE="$EVIDENCE/wire-reference" python -B -W error -m unittest discover -v
export ARMOTHY_HAND_PROJECTOR="$EVIDENCE/hand.so"
VISION_FIXTURE="$EVIDENCE/wire-native" python -B -W error -m unittest discover -v
```

For OH4/H4, rebuilding also enables zero-distortion RGB projection, fixed-camera scene history and raster-order stereo point packing. Nonzero RGB distortion uses OpenCV. Older builds without these symbols use the Python paths. Run the pytest cases as well as the firmware fixture tests. Use the Pi's own compiler and record its model, OpenCV build, CPU throttling and results on the Pi.

```sh
VISION_FIXTURE="$EVIDENCE/fixture" python -B -m pytest -p no:cacheprovider -q
for matcher in bm sgbm; do
    python -B benchmark_split.py --require-pi5 --oh4 --h4 --moving --overlap --seconds 30 --threads 4 --matcher "$matcher" > "$EVIDENCE/$matcher.jsonl" || exit 1
done
```

For a paired comparison, repeat with `--reference-cloud` and distinct output filenames. Keep the same shared library loaded. Check `host.native_projector` and `host.native_cloud_enabled` in each record. The latter reports availability for compatible arrays. Other layouts and types use NumPy. Compare queued_ms_p95, late_outputs and the per-second latency trend with each profile's deadline. Check complete snapshots, coverage and error together. This paced synthetic plane replay excludes physical acquisition, transport and manipulation decisions.

The native test compares projected indices against OpenCV on seeded distorted scenes at both resolutions. This does not guarantee identical rounding at every pixel boundary. Recheck with field data before deployment.

Rebuild the same shared library for grid support. The optional project_grid_v2 path groups double-precision stereo points into the rectified range and thermal grids. It uses the original minimum support and radial spread tests and selects the exact middle value or mean of the two middle values for range. Thermal subpages keep their separate poses and validity masks. test_grid_equivalence compares both masks and numeric results with the NumPy implementation. The full split replay includes more work than benchmark_stereo.py. Measure sustained paired acquisition and latency separately on the target host.

Provide hand.device, hand.revision and hand.clocks in the calibration JSON. Each clocks key uses the decimal hand epoch, a slash and the overhead epoch. The value must repeat hand_device, overhead_device, hand_epoch and overhead_epoch as nonzero unsigned 32-bit integers matching both sources. Regenerate older clock entries with clock_fit.py from the original event records. Renaming an entry to a new epoch cannot establish timing. The value requires valid_us as a two-element hand-clock interval, overhead_start_us at its start, positive scale in overhead microseconds per hand microsecond and uncertainty_us bounding mapping error across the interval. Measure these parameters independently for each session. The hand window must fit inside this interval. Missing maps and excessive timing uncertainty withhold association. The timing budget must include the calibrated trigger uncertainty for each eye. The archive retains original records and aux_sources_json preserves device, epoch, sequence, raw time, duration and revision for mapped samples. Keys identify normalized range (3, 0), hand image (8, 0) and thermal (4, subpage). A hand restart never retires the overhead session.

A single stream.py invocation reads one USB endpoint. For parallel reads use python capture_split.py "$NEW_OUTPUT" --overhead "$OH_VID_PID" "$OH_PORT" "$OH_ID" --hand "$HAND_VID_PID" "$HAND_PORT" "$HAND_ID". Ports are decimal bus and port chain separated by dots. IDs are AVIS device numbers in decimal or 0x notation. Use merged.avis for replay and inspect both raw files and events.jsonl for decoder errors or disconnects. Raw plus merged capture approximately doubles disk bandwidth and capacity needs. Ctrl-C stops both readers. Physical USB operation, measured clock accuracy and live fusion remain unverified. Offline replay requires the hand observations before the corresponding stereo pair completes. Do not treat unsynchronized archives as a shared clock.

Set projection to fisheye with four OpenCV fisheye coefficients per eye only for a validated equidistant model. The default is pinhole. Measure residuals and coverage after rectification.

## Stereo search margins

At 2.2 mm EFL with a 3 µm pixel and 42 mm nominal baseline, a 90 mm near search limit requires 352 disparity bins after rounding. The two OpenCV search margins previously eliminated all shared VGA columns for a 31 px disparity. Each directional matcher now receives its own replicated search margin outside the image, then results are cropped and checked against real remap support for both eyes. Match centers and reverse checks must land in supported regions. Repetition at an edge can still influence path costs. Validate actual occluding boundaries before relying on edge measurements.

Run `python -B -m unittest test_overhead` and `python -B optics_replay.py`. The latter uses a stationary synthetic plane with a 2 mm texture interval and the nominal simulation pose. It tests the host matcher independently of electrical capture, USB and gripper occlusion. Match times include rectification and reprojection, exclude transport and are sensitive to concurrent CPU load. The new OH3 matcher met the two frame periods in the local synthetic benchmark below. Installed throughput remains open.

## Overhead matcher and speed check

Both matchers now withhold depth around locally smooth regions in either eye. A 7 × 7 intensity span below nine mono8 counts marks a weak patch. An 11 × 11 minimum filter extends rejection through the uncertain silhouette. BM also uses a 9 × 9 local mean for brightness agreement. These values are simulation heuristics. Sensor noise, glare and narrow features need separate tests. Invalid depth is NaN with zero confidence. Preserve the raw images for object detection and keep inferred positions separate from stereo measurements.

The timing table below predates the local contrast check. Rerun the benchmark for the installed host and calibration before using its rates.

The overhead default is now `"matcher": "bm"`. Set `"matcher": "sgbm"` explicitly to replay with semi-global matching. The historical wrist defaults to SGBM. Outputs identify the selected matcher. Pin the method with each calibration when comparing results. The SGBM comparison accepted false disparity on a synthetic repeating texture. Withhold robot guidance until ambiguity handling is tested on installed targets.

BM uses a 15 × 15 block. Left and mirrored reverse searches share a stacked image. Eight pixels of guard on each side of the join protect the block and gradient support. The reverse consistency limit remains one pixel. Compare locally filtered brightness after disparity alignment and remove small connected regions after reciprocal filtering. This favors textured surfaces and can lose narrow features. Confidence is a consistency score, not a probability of correct depth. The precomputed rays assume a horizontal baseline and zero-disparity rectification. Both camera remaps use floating-point coordinates. Preserve double precision for robot transforms.

Run `python -B benchmark_stereo.py --count 120` in the host environment. Each case warms up four pairs, then replays 120 encoded pairs cycling through three static textured planes at 780, 930 and 980 mm. The principal timer runs from packet availability through decoding, timing checks, rectification, stereo reconstruction and robot transform to the output callback. Consumer throughput also includes scoring the 6,300-cell synthetic grid. Lag is modeled from individual compute durations at the specified arrival period.

| Local OpenCV 4.13.0, 14 reported threads | Mean ms | p95 ms | Consumer pairs/s | Over period |
|---|---:|---:|---:|---:|
| VGA SGBM | 33.96 | 48.51 | 29.32 | 120/120 |
| VGA BM | 11.84 | 12.64 | 83.56 | 0/120 |
| Full SGBM | 93.90 | 96.54 | 10.63 | 120/120 |
| Full BM | 34.35 | 40.34 | 28.99 | 0/120 |

No USB, physical motion, hand observations, disk output, contention from the robot software or Pi timing is included. Benchmark both profiles on the installed host and repeat on low-texture and reflective targets and moving depth edges. The central 40% by 40% ROI in test_overhead.py assesses near and far accuracy separately from whole-bench visibility.

## Off-axis rectification decision

Use floating-point maps for the active path. Run `python -B -W error rectification_check.py` to compare against OpenCV's fixed-point representation on the target host. The study synthesizes raw views by intersecting rotated rays with a known textured plane. It compares the central 40% by 40% region on identical pairs. The maximum difference in p95 absolute depth error across twelve development-machine cases was 0.0382 mm. Validity decisions matched within those regions. Fixed-point maps showed no consistent timing benefit. Pixel equality alone is insufficient to decide. Repeat on measured calibration, image corners, moving depth discontinuities and real hardware before changing the representation.

The comparison also reports paired changes in the central region and across the full image. Lost and gained count transitions from floating to fixed maps. The maximum absolute depth difference uses only points valid in both reconstructions. This is a difference between methods, separate from error against the known plane. The full frame includes areas outside the qualification region.

On the 1280 × 800 synthetic fisheye plane at 200 mm with OpenCV 4.13.0, 2,098 points lost validity and 2,159 gained it outside the center. Of 845,205 jointly valid points, 65,751 changed depth by up to 0.5211 mm. Compare spatial validity masks and local depth changes even when total coverage barely moves. These development-host observations are diagnostic and do not establish which method is more accurate on physical lenses.

### Split pipeline timing and native parity

#### Overload recovery

Run both commands with the same loaded projector and thread settings. Add
`--require-pi5` for target runs. Save each JSONL stream separately.

```sh
python -B benchmark_split.py --seconds 4 --moving --oh4 --h4 --overlap --threads 4 --matcher bm --stall-ms 250
python -B benchmark_split.py --seconds 4 --moving --oh4 --h4 --overlap --threads 4 --matcher bm --stall-ms 250 --drop-expired
```

The synthetic producer pauses after stereo on the first pair of the second
half. In deadline mode verify `stall_injected`, `offered == pairs + dropped`,
`late_outputs`, and a fresh complete ID after `stall_pair`. Compare
`complete` with `expected_complete`. Delivered latency excludes dropped pairs.
The producer accounts for every scheduled input while it catches up. A
recovery run with drops cannot qualify sustained camera throughput.

By default reconstruction preserves all eligible observations. The optional
`deadline_ns(left, right)` callback must supply a conservative absolute
deadline in the host perf-counter clock domain for that device, epoch and
pair, or return None when the mapping is unavailable. Never substitute USB
arrival time for acquisition. The synthetic test uses scheduled timestamps
and 50 ms or 100 ms budgets. It has no physical clock calibration. The
deadline applies to reconstructed stereo products. The independent raw
wrist callback remains diagnostic and requires its own age check before
any downstream use. Recheck the deadline at consumption after any queue.

#### Stage timing

The StereoBM path reuses its search buffers per matcher instance and keeps
the floating-point rectification maps. Rebuild the projector to read padded
matching results directly. Older libraries copy the cropped disparities.
The stereo stage includes matching and consistency checks. RGB projection
now runs alongside wrist registration and uses the mask captured for that
pair. Its cost contributes to registration and delivery, so compare total
queued latency across revisions. Mapping time alone omits that work.

Rebuild the shared library above after updating hand_projection.c. Native reciprocal_v1 checks packed stereo correspondences and xyz_v1 projects filtered disparities. The off-axis tests compare pinhole and fisheye results at both resolutions against the Python implementation. Rectification keeps floating-point maps.

Run `python -B -W error benchmark_split.py --seconds 5 --overlap` with the rebuilt library. Use `--threads` to vary OpenCV concurrency. The stages_ms field separates decode, stereo, mapping, waiting for the previous output and registration plus delivery. Overlapping stages can run concurrently. Use queued_ms_p95 for latency.

In hand-stream-qualification/packedPaced.jsonl, the 5 mm/s residual case had 4252.84 ms VGA and 4732.59 ms full p95 delays. After solver runs ended, packedRepeat.jsonl recorded 20.12 and 76.36 ms on the development machine with 14 threads. The repeat ended with 1.30 ms VGA backlog and zero full backlog. Each profile returned 40 complete observations at the low residual bound and zero at 500 mm/s. One full-resolution output exceeded 100 ms at the high bound. These synthetic runs demonstrate variability. Neither establishes sustained robot-host throughput or physical motion accuracy.

### Independent wrist surface observations

For the 54 × 42 time-gated range grid, SceneMap also reports diagnostic relief relative to a dominant, near-horizontal measured surface in robot-base millimetres. This supports level workspaces only. It uses the acquisition pose already applied to the range points. It reads no simulator object identity, mesh or depth truth. Reject insufficient support or excessive tilt. No missing zone is interpolated.

* `scene_range_relief_plane` stores [x0, y0, a, b, c] with z = a(x − x0) + b(y − y0) + c. `scene_range_relief_inliers` counts supporting observations. A fitted surface can be the wrong support if another level surface dominates.
* `scene_range_relief_height_mm` preserves signed vertical differences and invalid samples. The `scene_range_relief_label` grid assigns positive, frame-local labels to patches above 6 mm with at least six measured zones. Links require four-neighbour adjacency and no more than 15 mm 3D separation. These thresholds are provisional.
* `scene_range_relief_patches` row i corresponds to label i+1. Columns are median observed X, Y, Z, p95 observed relief, total zones, stereo agreements and stereo conflicts. Remaining zones lack stereo corroboration. Patches may touch the field boundary, represent only part of an object, split one surface or merge nearby surfaces. Do not use their medians as grasp centers.
* Read with `scene_range_stereo_support`, sequence, age, motion bound, new and within-budget flags. Repeated sequence numbers describe the same acquisition. Scene resets and vetoes clear these observations. The offline workbench exposes this information under `observation.history.range_*`. It stays separate from synchronized policy features. No conflict is cleared and no motion is authorized.

On the v22 simulated workbench (OH3 calibration 4, H3 calibration 16), two range acquisitions at 266066 and 332733 µs produced two patches each. Scoring against separately captured first-hit geometry found 171/171 and 133/134 valid returns above 6 mm respectively. Both clouds contained only tabletop stereo matches. The test scene provides deterministic center rays and millimetre rounding. It does not model installed range noise, reflectivity, multipath or full zone footprints.

### OH4 color on AVIS v1

Type 11 carries 320 × 240 packed RGB888 from VGA origin (160,120), row-major. Sequence shares the overhead counter. Pair ID is zero. Flags must indicate valid and measured midpoint. The exposure interval must cover the full crop including row timing. This is a proposed normalized wire format. The C fixture tests bytes only. Physical OV5640 capture and timing remain open.

Send color before the corresponding pair completes. The receiver considers the latest crop once. It checks the device, epoch, calibration revision, increasing acquisition time, both eye windows, uncertainty and the motion bound. Set rgb.size to [640,480], rgb.K to full-frame intrinsics, rgb.D to five OpenCV distortion coefficients, rgb.base_from_rgb to the rigid transform in mm, timing.uncertainty_us.rgb and rgb_max_window_us to measured limits. Output rgb_source holds device, epoch, sequence, midpoint µs, duration µs and revision. rgb_nearest_stereo_index maps crop pixels to flat base_mm indices with -1 for no measured candidate. Occlusion by surfaces absent from stereo remains unknown. No RGB measurement creates a depth sample. Check rgb_required and the presence of overhead_rgb8 independently of the original stereo and wrist snapshot verdict.

### OH4 work surface trial

The opt-in surface_model value dominant-bench-v1 requires a fixed overhead camera and H4 calibrated radial range grid. This is an offline trial for a dominant near-level textured bench. No nominal height, material ID, simulator depth or ToF sample enters the stereo plane fit. Its thresholds are experimental. An elevated plane covering most of the image can dominate the fit. Thin relief, low texture, shadows, specular returns and clutter require independent evaluation.

The original stereo cloud stays in base_mm. The first one-way zone median and centroid remain in range_raw_residual_mm and range_raw_support_base_mm. For each valid ToF endpoint the host checks visibility in the rectified stereo grid. The plane branch requires both the measured endpoint and the independent ray-plane intersection to project to supported interior pixels. It also checks the number and radial spread of fitted stereo samples projecting into the actual ToF cell. Distinct coherent patches retain the measured comparison. Missing or mixed support has no paired residual. If no dominant plane fits, only the reverse visibility check applies to the raw comparison.

range_plane_used and range_plane_count describe the fit. range_reciprocal alone indicates only a measured stereo pixel at the projected endpoint. range_support_base_mm may be model-derived. Preserve the mask with it. range_residual_mm is measured radial range minus the predicted range. The existing 8 mm threshold applies to supported comparisons. An independent return is not proof of agreement. A complete snapshot does not certify object visibility.

For the known upright 28 by 50 mm vial trial, scene_vial_range_index points to the stereo silhouette hypothesis whose first predicted surface the ray hits. Minus one means no stable assignment. scene_vial_expected_mm and scene_vial_range_error_mm are diagnostics, excluded from snapshot eligibility, raw geometry and motion control. The silhouette model assumes the vial rests on z=0. Do not use it during lifting or for unrelated shapes.

### Host latency measurements with a compatible bench device

Add `--clock-probe overhead` to capture_split.py for the updated USB bench
firmware. Probing defaults off. Use hand or both only after those devices
implement CLK1. events.jsonl contains clock_probe records with host
perf_counter_ns bounds around each successful USB transaction. The outer
event timestamp is logging time. A failed request emits clock_error.
Synchronous probes can delay reads. Compare throughput with probing off.

For a live consumer, construct usb_clock.LiveDeadline from at least three
consecutive Probe objects from one connection. Specify measured bounds
for relative clock rate in ppm, maximum extrapolation age in microseconds
and per-eye midpoint uncertainty in microseconds. Pass the callable as
deadline_ns to reconstruct. Refresh the window as probes arrive and discard
it on errors or detach. A mapping failure must return None from the callback.
Removing the callback completely enables offline replay without a time gate.
The capture utility only archives samples. It does not run live fusion.

The interval intersection assumes bounded relative rate throughout the
window and makes no symmetric USB delay assumption. Deadlines use the
earliest plausible start of either exposure. Never apply saved host ticks
to another boot or use this probe as evidence of exposure synchronization,
inter-board calibration or device throughput.
