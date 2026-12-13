# OH4 overhead stereo and RGB

**Engineering hold.** Open [Armothy_Overhead.kicad_pro](Armothy_Overhead.kicad_pro) in this directory. OH3 remains the two-camera baseline. H4 is the wrist. Keep VIS-B disconnected.

U10 and U11 retain the 42 mm monochrome stereo baseline. The intended U12 color optical center is 24 mm above their midpoint. The OV5640 footprint is an engineering interpretation of the [package drawing](https://akizukidenshi.com/goodsaffix/OV5640_datasheet.pdf). H9 and H10 locate a commercial holder. Confirm sensor order code, land pattern, optical registration, lens clearance, filter, focus, retention and assembly process. [Component schedule](COMPONENTS.csv) covers 148 board references and five mechanical or process lines. Unqualified entries cannot be ordered from this schedule.

## Electrical integration

The earlier seven opens are resolved in the OH4 schematic and PCB. The new assignments keep the four RGB control and frame signals off the crowded east side of U1. The [ESP32-P4 datasheet](https://documentation.espressif.com/esp32-p4_datasheet_en.pdf) identifies the power domains in table 2-1 and the recommended voltage in table 5-2. VDD_IO_5 and VDD_IO_6 use 1.8 V with C13 and C14. GPIO53 and GPIO54 share the latter domain and must remain compatible with 1.8 V.

| Image interface | U1 GPIO | Package pin |
|---|---|---|
| U12 D2 through D9 in bit order | 39 through 46 | 80–84, 86–88 |
| HREF | 47 | 89 |
| PCLK | 48 | 90 |
| RGB_CLK through R305 to XVCLK | 49 | 92 |
| PWDN | 50 | 93 |
| RESETB | 51 | 94 |
| VSYNC | 52 | 95 |
| SCCB SCL and SDA | 27 and 28 | 56 and 57 |

The proposed PARLIO acquisition path needs hardware validation in parallel with DVP, CSI, memory and USB traffic. Establish DOVDD before AVDD, check startup pin levels and qualify the power-up sequence before enabling camera operation. Confirm RGB clock quality, return currents, pixel timing, rail impedance, load transients and thermal behavior. Validate per-camera exposure timestamps before associating dynamic observations. The RGB stream has no demonstrated hardware exposure lock to the stereo pair.

## Simulation

`Armothy_Overhead_OH4_assembly.step` contains the current populated PCB.
The OH4 simulation verifies board, STEP and mesh hashes from
`Control/ros2/armothy_bringup/meshes/vision/current_pcbs.json` before loading.
Meshes use millimeters and the maintained 16 mm lens pupil datum above the
STEP PCB plane. The 20 degree overhead fixture rotation is applied to the
complete assembly and its camera frames together. This is a simulated
placement, not physical mounting or optical qualification.
`tools/export_vision_pcbs.py` creates the source-bound STEP receipt before
mesh generation. Normal workbench launches select H4/OH4. Sensor contacts
and payload mass properties remain unqualified.

From the repository root run `.armothy-runtime/venv/bin/python Control/sim/h4_place.py --oh4-rgb`. The trial checks color at hover and after retreat using projections from stereo and a provisional VGA optical model. It records 20 Hz center crops in simulation time and checks the red vial against its predicted bearing. Release also requires fresh H4 confirmation. It assumes a 52 degree vertical field and equal pupil heights. It cannot establish physical image quality, continuous capture or color-only depth on a smooth surface.

## Reproduce the OH4 CAD check

From this folder with KiCad 10 on PATH, run the following command.

```sh
python3 verify_oh4.py "$HOME/.codex/artifacts/armothy-v2/oh4-connectivity"
```

This checks saved and recalculated fills, board and schematic parity, ERC, exclusions, the 148 reference and footprint assignments and the RGB pin mapping. It does not validate the package against a production drawing or test hardware.

For PCB SHA-256 `36e6c58490bb8e0e451143618530c6be8527e673f55c36744bbbd981961bc441`, the top extension uses a local In2 ground region for In3 routing. A centerline sample every 25 µm or less checked F.Cu against In1, In3 against In2 and B.Cu against In4. RGB clock, pixel clock, HREF, VSYNC and data samples lacking ground were within 0.41 mm of their own vias. RGB_RST and RGB_PWDN still have gaps over the power region. Check edges, return transitions, core supply impedance and crosstalk separately before release. These measurements do not establish characteristic impedance or timing margin.
