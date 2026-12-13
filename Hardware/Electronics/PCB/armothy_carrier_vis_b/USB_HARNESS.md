# Armothy carrier VIS-B • camera harness

The [seven-axis dual USB schematic](seven_axis/README.md) assigns J37–J38 to H2.2 and adds J42–J43 for OH3 using the same five pin functions. Each path has its own USBLC6-2SC6. No carrier layout implements both. The physical orientation notes below apply only to the older routed design.

**Engineering hold.** The routed VIS-B conflicts with the seven-axis controller. Keep it disconnected. See [current implementation and placement limits](../cam_in_hand/VISION_IMPLEMENTATION.md) for the separate single-ToF and carrier schematics. Routed design descriptions below apply only to the comparison boards.

Use this revision’s **J37 HOST USB** and **J38 WRIST USB** for one USB 2.0 device. This is a passive interconnect with ESD protection. The Pi is the USB host. The motor controller has no connection to the five new nets. VIS-B inherits the six driver positions of the original carrier. It adds no seventh motor channel.

## Cable map

Both headers use JST SM05B-SRSS-TB. With the component side facing you and the connector mouths toward the bottom edge, circuit 1 is the leftmost electrical tail on each header. The two larger end tabs are mechanical. Verify the housing’s circuit numbers by continuity before connecting equipment. The mating face and wire-entry views are reversed.

| Host plug | J37 | J38 | Wrist cable function |
|---|---:|---:|---|
| USB-A pin 1 | 1 | 1 | VBUS presence sense only |
| USB-A pin 2 | 2 | 2 | D− |
| USB-A pin 3 | 3 | 3 | D+ |
| USB-A pin 4 | 4 | 4 | USB signal return |
| USB-A shell | 5 | 5 | Shield drain |

Use two short shielded cable sections with a nominal 90 Ω differential twisted pair. Preserve twist and shield to the termination, strain-relieve the flex loops and keep them clear of stepper wiring. Map the wrist end by function. Never assume the same numbering for a different receptacle. Use SHR-05V-S housings and SSH-003T-P0.2-H contacts on compatible 28–32 AWG wires with 0.4–0.8 mm insulation diameter. See the [JST SH drawing and contact table, pages 1–3](https://www.jst-mfg.com/product/pdf/eng/eSH.pdf). The SH contacts have no enclosing shield. The VIS-B J37 and J38 tabs are unconnected. On the wrist, J1 tabs connect to SHIELD. Continue the drain through pin 5.

Feed the wrist from its own regulated 5 V distribution pair. Keep this supply separate from pin 1. Verify that wrist power cannot feed the host VBUS and that signal return does not serve as the motor or wrist supply return. The shield passes straight through on its own net. The board provides no galvanic isolation. U2 uses the [ST USBLC6-2SC6 top-view circuit on page 1](https://www.st.com/resource/en/datasheet/usblc6-2.pdf) with D− on 1/6, D+ on 3/4, return on 2 and VBUS on 5.

## Qualification before release

1. Confirm all five end-to-end functions on the unpowered harness. Check for pin swaps, shorts and incorrect bonding. Check connector seating inside the plinth and cable clearance over full arm travel.
2. Use the four-layer VIS-B build for quotation. The proposed [JLC04161H-3313](https://jlcpcb.com/impedance) construction uses 35 µm outer copper, 99.4 µm outer dielectrics, 15.2 µm internal copper and a 1.265 mm core. The 17.9 µm mask per face is assumed. The extra layers increase cost. Keep USB_RET separate from motor ground. D− and D+ are 0.20 mm wide on the front, with lengths of 19.63038 and 19.63036 mm. Their full track widths project onto continuous In1 USB_RET with minimum margins of 0.3554 and 0.1995 mm after subtracting the three via drills. A preliminary 2D odd-mode calculation at 0.40–1.70 mm gaps and relative permittivity 4.0–4.5 gives 85.45–92.48 Ω. This assumes rectangular copper without mask. Have the fabricator solve for 90 Ω including process tolerance. Check pad overhang, plane edges, ESD and JST launches, cable transitions and the rear VBUS sense branch.
3. With the intended cables, check impedance and the USB high-speed eye. Confirm 480 Mb/s enumeration on the Pi with `lsusb -t`, then stream the full camera load through repeated wrist motion and motor activity. Record dropped frames, resets, thermal conditions and supply behavior. Successful enumeration alone cannot establish data integrity.

The original carrier fabrication files apply only to the original board. VIS-B requires its own reviewed release.


## VIS-B library and validation

Only on VIS-B, J39 and J40 are the left and right ESP header rows formerly called U1A and U1B. The project-local Connector_Armothy library holds J37/J38 and A1–A6. Keep the socket variant with 1.70 mm pads, 1.00 mm holes, and two 1×8 socket models spaced 12.70 mm apart. The stock module land pattern has smaller drills. The pre-existing motor carrier and its fabrication outputs retain their original identifiers.

All nine previously ignored DRC and ERC checks are enabled at error severity. Run the full [wrist validation commands](../cam_in_hand/verify.py) from this folder with the armothy_carrier_vis_b stem. Confirm zero findings and no ignored checks in both reports. The return-path and bench requirements above remain open.

The legacy J37 schematic note refers to the same USB host endpoint. This board only implements a passive USB connection. The inherited six driver positions cannot be assumed to implement all seven Armothy axes. Fit the vision link independently of any motor carrier migration until the complete motor interface is reconciled.
