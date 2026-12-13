# Camera retention and electrical evidence

**Engineering hold · 2026-12-12.** Applies to H2.2 J4 and overhead J3/J4. Each camera head needs mechanical support independent of its cable and connector. Do not release the seat, flex fold or high-speed channel until a shipped assembly matches the mechanical and electrical evidence below. No supplier communication or order has been sent.

## Asset manifest

| Item | Primary source and applicability | Status |
|---|---|---|
| Kai Lap KLT-E4MPF-OV9281 V8.0 | [Exact product](https://www.kailaptech.com/Product.aspx?id=2881&l1=) and [manufacturer PDF, p. 6](https://kailaptech.net/KLT/EN/PDF/KLT-E4MPF-OV9281%20V8.0%201MP%20OmniVision%20OV9281%20Global%20Shutter%20MIPI%20and%20DVP%20Interface%20Fixed%20Focus%20Camera%20Module.pdf#page=6). Drawing revision V8.0, 2023-04-01, changed connector to top view. | Drawing checked. V5, V7 and V9 excluded. No guaranteed stock, installed geometry or 200 mm focus data established. |
| Hirose DF30FC-24DS-0.4V(82), CL0684-1111-0-82 | [Exact receptacle](https://www.hirose.com/en/product/p/CL0684-1111-0-82) and [DF30 catalog D48588_en, pp. 1–3, 5–7](https://www.hirose.com/product/document?clcode=CL0684-1111-0-82&documentid=D48588_en&documenttype=Catalog&lang=en&productname=DF30FC-24DS-0.4V%2882%29&series=DF30). | Scheduled discontinuation 2027-10-31. Confirm last order and allocation separately. TraceParts CAD link on product page provides no evidence of electrical behavior. |
| DF30FC-24DP-0.4V on KLT drawing | [Hirose (82) plug CL0684-1140-8-82](https://www.hirose.com/en/product/p/CL0684-1140-8-82) discontinued 2014-04-01. Hirose names [DF30RC-24DP-0.4V(82), CL0684-1270-3-82](https://www.hirose.com/en/product/p/CL0684-1270-3-82) as replacement. | Conflict. KLT omits suffix. Actual shipped MPN unknown. The RC page offers STEP and IGES but these cannot establish the FC fit. No substitute approved. |
| Mated interface and KLT flex | Exact part pages above, reviewed 2026-12-12. | No public revision-specific Touchstone, impedance profile, receiver waveform, trace artwork, certified installed STEP or bend limit located. No numerical supplier model imported. |

The previously retained PDF is `~/.codex/artifacts/armothy-v2/vision-01a26866/klt.pdf`, 5,851,188 bytes, 26 pages, SHA-256 `86c41fa847d7c1925d942157bdd6e430d67f650487a3bb1a8f068a9f1f9f61d0`. The linked PDF URL preserves the source filename. Local file dated 2026-12-12. Both board-local `ArmothyVision.3dshapes/DF30FC-24DS.step` files inspected at baseline were 383,837 bytes each, SHA-256 `bd3525f3b1b7004634e637ebb699af8cfa9b74f794e34a93e1916b237667f966`. Those baseline models are authored envelopes, unsuitable as supplier metrology. External pages reviewed online only. Vendor rights retained, redistribution permission unknown.

## Design constraints and unresolved limits

- **E01, E03, E04.** KLT p. 6 shows an 8.00 ±0.15 mm square head, Ø10 and Ø9 barrel features and 12.50 ±0.30 mm assembly depth. The 6.50 mm square pattern is the spacing of four Ø0.55 features. No structural rating for these features is shown. The neck is 8.00 ±0.10 mm wide and 0.12 ±0.03 mm thick. Overall length is 35.00 ±0.20 mm. Connector end is 10.00 ±0.10 × 5.20 ±0.10 mm. Two steel grounding plates are called out at 0.20 ±0.05 mm. The plug and optics share a face. A board-front installation aiming outward must reverse orientation. Confirm fold direction, straight lengths and curvature with KLT. Index on approved head datums and constrain rotation without clamping the lens barrel or relying on cable tension. Hirose p. 5 calls for separate support and securing the mated connector and FPC against external load. Provide compliant capture at the stiffener and leave parallel mating access.
- **A04.** KLT pp. 6 and 8 identify nominal analog 2.8 V at pin 2, I/O 1.8 V at 7 and externally supplied core 1.2 V at 8. Ground pins are 9, 17, 19 and 21. Clock +/− is 14/16, D1 +/− is 20/22, D0 +/− is 13/15. Pin 18 selects address. Verify address convention before bus use. The sensor brief's 156 mW active value cannot size the finished module's peak rail currents. Neither the optical field nor a fixed-focus label guarantees focus or alignment at 200 mm.
- **C06, F02.** Hirose DF30 family pp. 1–2 give 0.4 mm pitch, 0.9 mm mated height, 0.3 A rating, 30 V AC rating and 100 mΩ maximum contact resistance at 100 mA. The durability test is 50 mating cycles, distinct from wrist motion cycles. These limits cannot demonstrate CSI performance or identify the installed plug. Keep [the H2.2 channel analysis](HAND_CSI_CHANNEL.md) conditional.

## Draft for Sales@KaiLapTech.com

**Subject — KLT-E4MPF-OV9281 V8.0 mechanical registration and interface confirmation**

Hello Kai Lap engineering team,

We are evaluating three matched V8.0 camera modules for a robot, two in a rigid stereo frame and one on a moving wrist. Please provide the following information for currently shipping parts.

1. Confirm V8.0 availability, exact fitted plug MPN with suffix, compatible receptacle and pin-1 orientation. Your drawing identifies DF30FC-24DP-0.4V. Hirose lists a discontinued (82) variant and RC replacement. Please identify the actual fitted part and any approved long-term alternative.
2. Please supply controlled STEP and tolerance drawings covering the optical-axis offset and tilt, sensor plane, 200 mm focus performance, permitted support and clamp surfaces, retention loads, grounding, stiffener stack, minimum static and dynamic fold radii, no-bend zones and bend life. Are the four Ø0.55 features approved for locating?
3. Please provide actual flex stackup, shield terminations, differential impedances, CK/D0/D1 lengths and skew, plus calibrated, fixture-removed mixed-mode or multiport Touchstone data from the sensor lands through the mated pair to the PCB lands. Please identify reference planes, port order, termination, fold and temperature. We use 10 MHz to 4 GHz and welcome wider original data.
4. Please confirm rail tolerances, current peaks, sequencing, SCCB addressing, DVP and dual-lane RAW8 operation, clock requirements and FSIN timing for 640 × 480 at 60 fps and 1280 × 800 at 15 fps. Please include supported lane rates and configuration tables.

Thank you.

## Draft for [Hirose support](https://www.hirose.com/en/product/p/CL0684-1111-0-82)

**Subject — CL0684-1111-0-82 mating, channel data and lifecycle**

Hello Hirose engineering team,

Please confirm the approved 24-position plug variants for DF30FC-24DS-0.4V(82), including legacy DF30FC and current DF30RC compatibility. Please supply controlled drawings and STEP for both halves, allowable mating offsets and FPC retention loads, high-speed multiport Touchstone or TDR data including test boards and reference planes, and the recommended migration path with final order dates. We are evaluating a camera assembly with clock on contacts 14/16 and D1 on 20/22. Please identify any limitations or grounding requirements for this assignment.

Thank you.
