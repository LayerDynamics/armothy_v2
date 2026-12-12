# Engineering hold · A5 + VIS-B · 2026-12-12

**Active PCB work** — [Hand and overhead designs](SPLIT_PCB.md) are on engineering hold. Earlier single-wrist plans and results below are historical comparisons.

**Engineering hold.** The routed VIS-B conflicts with the seven-axis controller. Keep it disconnected. See [current implementation and placement limits](VISION_IMPLEMENTATION.md) for the separate single-ToF and carrier schematics. Routed design descriptions below apply only to the comparison boards.

**No approved manufacturing or assembly revision.** M1 simultaneous acquisition has not been demonstrated. Do not submit the development revisions for production. The original carrier package remains specific to the original carrier.

| Component | PCB SHA-256 |
|---|---|
| A5 | d5676dea2f6fb50e7c264b37f532bea9e486bb6e44e0eb68fdedf6a7a201755f |
| VIS-B | 3ddbbe4fb189f50fba5fc5cbf9bcfc02b3815b72e94b15304f6bdeba61a3e0f1 |

Both boards retain the electrical topology of the preserved baselines. New native markings identify the revisions and carrier USB endpoints. Older schematic annotations remain alongside the hold notices. See [master plan](VISION_MASTER_PLAN.md), [register](VISION_REMEDIATION_TRACKER.csv) and [matrix](VISION_VERIFICATION_MATRIX.csv). The top-level mechanical study is separate from the inherited KiCad envelope. Requalify after electrical placement changes.

## Evidence boundaries

- KiCad 10 validation includes all rules and both copper states. Reproduce with `python3 verify.py --strict "$HOME/.codex/artifacts/armothy-v2/a5-check"`. The [baseline manifest](baseline.sha256) covers A4, VIS-A and the 18 original fabrication files.
- A5 modeled U1 maximum positive supply drop 6.759 mV and maximum ground rise 1.925 mV at assumed 1.1824 A total 3.3 V demand. A 4.75 V source, 0.25 Ω cable loop and 4.336 W constant load predict 4.510 V at J2. This DC screen excludes transient behavior. Local PHY and regulator placement findings remain open. GPIO8 gates U6/U7 only. 1.8 V and the shared clock can be active with camera analog and core supplies off. Confirm sequencing before energizing.
- Full USB trace projections passed the In1 check on both boards. The smaller A5 margin is only 0.0114 mm. Verify launches and fabrication tolerance. No impedance or USB eye measurement exists.
- [Firmware](firmware/) builds for diagnostic use. A verified KLT profile, board revision, appropriate USB identifiers and actual hardware are prerequisites for a powered trial. The host rejects uncalibrated acquisition times. No live exposure alignment or sensor rate, thermal, robot or endurance result exists.
- Only [synthetic reconstruction](host/) has been exercised. No robot motion or production approval follows from these checks.

## Next milestone

Obtain the exact matched KLT V8.0 DVP8, CSI RAW8, slave arm and master start sequences and reset timing. Confirm the 24 MHz oscillator and rail ordering. Run each camera independently, then both into independent buffers on a compatible P4 fixture. Compare raw data, frame counters and exposure timing on a pulsed target before selecting production topology. Preserve the 60-pair/s target.

The original carrier fabrication tree already differed between Git and the workspace when development began. The workspace uses a GBR drill map and Git uses PDF. No legacy files were replaced or staged. Verification recognizes either exact 18-file set, reports which is present and rejects mixed sets. Use [the Git manifest](carrier_git.sha256) only for the original repository version.

[Rear-entry alternative and clearance issues](mechanical/README.md#rear-entry-trial--separate-mechanical-alternative) · mechanical trial only
