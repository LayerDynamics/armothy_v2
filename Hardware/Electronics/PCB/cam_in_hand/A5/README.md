# A5 • engineering hold

[Project](Armothy_A5.kicad_pro) · [Board](Armothy_A5.kicad_pcb) · [Schematic](Armothy_A5.kicad_sch) · [Placement schedule](BOM.csv) · [Procurement](PURCHASING.csv) · [Qualification](../VISION_MASTER_PLAN.md)

This is the A4 circuit with a new development identity. The A4 heading in the schematic refers to the inherited circuit. See [frozen reference](../A4/README.md) for the original pin map, coordinates and model assumptions. The included STEP is the inherited board-only envelope. Use the [seat and flex study](../mechanical/) for corrected flex widths pending installed registration. No production layout approval. Check [the register](../VISION_REMEDIATION_TRACKER.csv) and [carrier wiring](../../armothy_carrier_vis_b/USB_HARNESS.md).

## Placement review

Local board coordinates in mm from upper left. The B.Cu initial search puts 0402 candidates at (39.62,34.08) and (35.53,35.17) near pins 51 and 41 and a 0603 at (40.78,22.87) near pin 77. These are search seeds only. Pin 51 bulk has no direct drop-in site and pin 75 needs neighboring components moved. The 0.10 mm escape near pin 78 needs a changed fanout. Preserve sensor-local capacitors when adding dedicated regulator capacitance. Check real courtyards, copper, via drills, return paths and board-edge constraints. Do not substitute the earlier DC screen for this review.

## Costing

Run `python3 ../economics.py`. Enter complete USD lot amounts for each quantity in COST_INPUTS.csv, including explicit zero only when established. PURCHASING.csv uses per-position unit pricing. Duplicate the input schedules externally for quantity-specific supplier breaks. The [standard double-sided assembly rates](https://jlcpcb.com/help/article/pcb-assembly-price) assume $51.12 setup, $16.42 stencil, $0.0016 per SMT joint and $0.0164 per manual joint. Pad counts are a proxy. Confirm minimum orders and panelization. The single assembly scenario is a planning calculation only. A missing input leaves landed cost unknown.
