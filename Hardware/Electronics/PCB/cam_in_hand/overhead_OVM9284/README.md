# OH2 HOLD · overhead stereo placement

Open [the OH2 board](Armothy_Overhead.kicad_pcb), [schematic](Armothy_Overhead.kicad_sch) and [candidate schedule](COMPONENTS.csv). The OH1-displaced file is a historical checkpoint only. The original overhead/ project retains the old flex architecture. The hand board is separate.

**Do not fabricate, populate or order.** U10 and U11 are padless, pinless package envelopes. Neither is electrically connected. OH1 camera copper still ends at former sockets. The electrical checks cannot count missing pins. Keep all isolated labels and dangling traces visible until rerouted. The library template has a stale hidden default Value. The two placed instances identify OVM9284-RGPA-Z. Replace the entire envelope library part before routing.

## Assembly intent

Use two factory-integrated monochrome cameras soldered on the front side with identical orientation. No separate lens carrier, printed bracket, flex, socket or daughterboard. U10 and U11 nominal centers in KiCad coordinates are (115, 92.3) and (157, 92.3) mm. The difference is 42 mm. Optical center offsets, package rotation and tolerances need the vendor drawing. Use serial-specific calibration.

The [manufacturer overview](https://www.ovt.com/products/ovm9284/) confirms integrated optics and reflow. The [product brief](https://www.ovt.com/wp-content/uploads/2022/01/OVM9284-PB-v1.0-WEB.pdf) gives 63° diagonal field, 3.73 mm focal length, 1.2/1.8/2.8 V rails and DVP and MIPI capability. The [presentation, slide 7](https://f.hubspotusercontent10.net/hubfs/4890868/Awards%202020%20-%20Supporting%20Documents/OmniVision_OVM9284-Presentation.pdf) gives 6.5 × 6.5 × 6.2 mm. The STEP recess is illustrative. The 0.5 mm courtyard allowance is provisional.

## Release blockers

1. Obtain controlled OVM9284-RGPA-Z drawings, ball map, pin 1, optical axis, recommended lands, stencil, reflow profile and handling instructions. Confirm availability, price, focus range, illumination and filter response at actual overhead height.
2. Obtain the application circuit, power sequence, external clock requirements, register tables, SCCB address control and FSIN timing. Verify both interface modes are bonded out. Never transfer OV9281 pads or register assumptions.
3. Replace both envelope symbols and footprints. Rebuild camera power, bypass, reset, clock and sync paths and route left DVP and right CSI to the onboard ESP32-P4. Recheck the complete channel and power integrity. Require zero saved and refilled DRC, ERC, exclusions and ignored checks and audit each physical pin.
4. Measure concurrent 640 × 480 mono capture at 60 pairs/s, exposure midpoint difference ≤100 µs and sustained USB delivery. Calibrate installed baseline, distortion and usable common coverage over the workspace.
