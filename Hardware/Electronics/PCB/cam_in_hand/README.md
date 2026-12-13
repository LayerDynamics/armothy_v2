# Armothy vision · engineering hold

**[OH4 overhead RGB](overhead_OH4/README.md)** is the working three-camera revision. The RGB connections are routed. Physical acquisition and electrical qualification remain open. OH3 is the preserved stereo baseline. H4 remains the wrist. No fabrication or ordering.

**Active PCB work** — [Hand and overhead designs](SPLIT_PCB.md) are on engineering hold. Earlier single-wrist plans and results below are historical comparisons.

**Engineering hold.** The routed VIS-B conflicts with the seven-axis controller. Keep it disconnected. See [current implementation and placement limits](VISION_IMPLEMENTATION.md) for the separate single-ToF and carrier schematics. Routed design descriptions below apply only to the comparison boards.

Use **A5 + VIS-B** for development. Both boards inherit the experimental A4 acquisition topology. No production release exists. No orders or fabrication submissions.

1. Open the [A5 wrist](A5/Armothy_A5.kicad_pro) and [VIS-B carrier](../armothy_carrier_vis_b/armothy_carrier_vis_b.kicad_pro) in KiCad. Use only [A5 placements](A5/BOM.csv) and the [separated procurement schedule](A5/PURCHASING.csv).
2. Both OV9281 global shutter flexes terminate at the wrist ESP32-P4. J3 uses DVP and J4 uses CSI-2. J1 carries USB data to J38 on the carrier. J37 connects to host USB. J2 is the separate 5 V supply. See [harness](../armothy_carrier_vis_b/USB_HARNESS.md).
3. Use the [acquisition firmware](firmware/), [host tools](host/), [mechanical study](mechanical/) and [verification matrix](VISION_VERIFICATION_MATRIX.csv). Read [release status](VISION_RELEASE.md) before physical work.

[Master plan](VISION_MASTER_PLAN.md) · [Findings](VISION_REMEDIATION_TRACKER.csv) · [Decisions](VISION_DECISIONS.md)

## Historical designs

[A3 archive](history/A3/) is incompatible with the active hardware. [A4](A4/) and [VIS-A](../armothy_carrier_vision/) are frozen engineering baselines. [Old placement studies](history/A4-notes.md) predate routing. Exclude all historical designs from production exports.
