# Engineering hold · OH4 RGB trial and H4 wrist

**[OH4 overhead RGB](overhead_OH4/README.md)** is the working three-camera revision. The RGB connections are routed. Physical acquisition and electrical qualification remain open. OH3 is the preserved stereo baseline. H4 remains the wrist. No fabrication or ordering.

**H4 optical wrist · engineering hold.** Thermal imaging is removed from the product requirements. Keep the direct OV9281, VL53L9CX, ESP32-P4 and OH3 stereo. [H4 board and schematic](hand_H4/README.md) pass saved and refilled DRC with parity and schematic ERC. H3 is the preserved simulation and electrical baseline. Its thermal gates remain applicable to H3 replays only. H4 optical replay is experimental. Firmware, assembly and cross-device registration remain unqualified. No release or ordering.


[Active boards and source files](SPLIT_PCB.md) · **Engineering hold** · Keep the incompatible routed VIS-B disconnected.

| Saved PCB | SHA-256 |
|---|---|
| OH3 | a185e4dbf86205be7a4f3a384e80c68065fd39eb34621167183bd6d59b51aa36 |
| [H4](hand_H4/README.md) | 92716087da249105b32282493e1a2b49afba095ebf011448ac1056077408702b |
| Historical [H3](hand_H3/README.md) | 7ccde897f3017e71122e7f5cd63c6dcaf6af81779ac96a1b4ecbe64efb7529fa |
| Historical H2.2 | ea0c2428961fee3b453c2c662c5377fc622b0cfbd4aec956b78015bb86029ea5 |

OH3 passes saved and refilled KiCad DRC with parity and schematic ERC. The lens and screw envelopes pass nominal solid clearance only. Do not release until production sensor tooling, optics, carrier compatibility, electrical margins, synchronized acquisition and installed performance are verified. See [OH3 evidence limits](overhead_OV9281_M12/README.md).

## Historical single-wrist baseline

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
