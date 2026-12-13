# Armothy V2 vision handoff

**Paused by Ryan on 2026-12-13. Engineering hold.** The current MuJoCo rerun stopped after five successful box trials. Fifteen cases remain unverified on this checkout. Resume only when requested. No procurement, fabrication, flashing or robot motion is authorized by this handoff.

## Current design

- OH4 overhead board provides synchronized monochrome stereo with a nominal 42 mm baseline and an independent RGB view. RGB has its own camera pose and exposure interval.
- H4 ring sits inside the wrist facing outward. It combines a close-range monochrome camera and active ToF. Thermal was removed. The initial wrist focus target is 50–65 mm.
- The Raspberry Pi 5 is the deployment host. The Mac runs MuJoCo and development tests. Keep vision separate from motion control and preserve gravity hold, watchdogs and fault handling.
- Treat the board descriptions as design intent. The available ESP32-P4 firmware is a bench implementation. Physical camera synchronization, installed calibration, electrical margins and sustained OH4/H4 operation through the carrier remain open.

## Six requested improvements

| Work | Implementation and limits |
|---|---|
| Noise-tolerant extraction | `Hardware/Electronics/PCB/cam_in_hand/host/vial_stereo.py` and `Control/sim/shape_tasks.py` use local variation, gradient or connected-region checks and geometry. Known upright objects remain a constrained test set. |
| RGB segmentation | `Control/sim/oh4_rgb.py` and `search_tasks.py` implement color comparison, paint fitting, confidence checks and tracking. Measure false positives on absent and unfamiliar objects separately. |
| Simulation fidelity | `Control/sim/camera_conditions.py` varies illumination, shadows, blur, noise, exposure, highlights, grain and obstruction. These are procedural effects without measured camera response. |
| Spatial association | `shape_tasks.py`, `vial_retention.py`, `h4_place.py` and host `reconstruct.py` cover survey, wrist checks, placement and registration. Persistent right-view obstruction uses repeated left plus RGB silhouette estimates with wrist ToF confirmation. Keep inferred geometry distinct from measured stereo depth. |
| Task performance | Five current box trials reported success. Repeat the full matrix below before carrying forward any earlier aggregate. Target selection uses shape priors in this suite. Grasp success alone cannot establish recognition accuracy. |
| Deployment speed | Pi 5 measurements remain open. The hostname `armothy.local` did not resolve. No physical end-to-end latency measurement exists from this work. |

## Evidence and revision boundary

Local evidence root on Ryan’s machine is `/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4`. Keep raw runs there. This handoff lives in the project root. Leave `Docs/` frozen and preserve unrelated checkout edits.

1. **Current run** under `clock10/final/` covers the box under reference, lit, hard, transient and persistent conditions. Each profile log reported success before the workers were stopped. Use completed log entries when checking partial files. Source hashes are in `clock10/current.sha256`.
2. **Historical run** under `opt6/` improved from 16/20 to 20/20 transfers. The 20 archive hashes and recorded contact checks passed. Median and 95th percentile XY localization errors were 0.053 and 0.366 mm. Placement errors were 0.835 and 0.963 mm. The earlier source manifest differs in `Control/sim/workbench_vision.py`, `run_sil.py`, `pcb_geometry.py` and `Control/ros2/armothy_bringup/meshes/vision/current_pcbs.json`. These scores apply only to the archived scenes. [Historical simulation video](/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4/opt6/recovery.mp4) · [Measurements](/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4/opt6/measurements.csv)
3. **Mac synthetic replay** recorded 8/720 revised VGA pairs over 50 ms and 11/180 precision pairs over 100 ms. [Run comparison](/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4/perf9/timing.png)
4. **Timing work** in `Hardware/Electronics/PCB/cam_in_hand/` includes the CLK1 read-only USB probe in `protocol/vision.h` and `firmware/main/bulk.c`, identity wiring in `bulk.h` and `acquisition.c`, optional capture logging in `host/capture_split.py`, and a bounded deadline callback in `host/usb_clock.py`. Capture archives probes only. Live fusion still needs a consumer that refreshes bounds, invalidates them on disconnect or errors and supplies measured drift and exposure uncertainty. Clock correspondence alone cannot verify exposure synchronization.
5. **Tests** passed for 102 host tests and 34 subtests each with native and reference projection. Firmware mode checks passed 8 tests and 41 subtests. The disabled ESP32-P4 image built with the callback linked. A synthetic drift experiment bounded 950/950 samples. [Clock plot](/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4/clock10/bounds.png) · [Native log](/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4/clock10/native.log) · [Reference log](/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4/clock10/reference.log)

## Resume order

1. Check the current source hashes and rerun the same optical matrix in a new directory. Preserve the partial run. From the repository root on the simulation Mac use the following commands.

```sh
export PATH="/opt/homebrew/bin:$PATH"
export PYTHONPATH="$PWD/Control/sim:$PWD/Hardware/Electronics/PCB/cam_in_hand/host:$PWD/Control/firmware:$PWD"
O="/Users/ryanoboyle/.codex/artifacts/armothy-v2/vision-01a26866/split-boards/hand-stream-qualification/oh4"
shasum -a 256 -c "$O/clock10/current.sha256"
run=$(mktemp -d "$O/resume.XXXXXXXX")
.armothy-runtime/venv/bin/python -B Control/sim/optical_trials.py "$run/trials" > "$run/trials.log"
```

2. Verify all five profiles for the box, cylinder, textured hexagon and untextured hexagon rotated 10°. Check both jaw contacts during transport, wrist residuals, recovery attempts, wrong-object detections, withheld grasps and release error. Inspect fresh video from the completed runs. Separate texture and orientation in further trials because the last case changes both.
3. On the actual Pi 5, follow the host README native build and `benchmark_split.py --require-pi5` instructions for BM and SGBM with OH4, H4, motion and overlap. Record latency, drops, recovery and sustained throughput at 640 × 480 × 60 pairs/s and 1280 × 800 × 15 pairs/s. Keep synthetic processing and physical transport measurements separate.
4. Verify both actual board implementations, camera exposure windows, timing reference, per-assembly calibration and transport before using fused data for autonomous motion. Maintain engineering hold until the physical requirements are demonstrated.
