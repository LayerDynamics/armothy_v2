# Seven-axis logic study · schematic only

**Do not power or fabricate.** [Native schematic](armothy_carrier_vis_b.kicad_sch). The parent board does not implement this circuit. A3 uses EN_OTHER, A5 uses EN_GRAVITY. Gravity group J2/J4/J5 must hold through faults. GPIO21/22 supply J7 STEP/DIR. J1/J2 homes move to J5 pins 8/10. Verify UART conflicts, voltage domains and physical header orientation.

J41 pins 1 through 7 carry GND, J7_STEP, J7_DIR, EN_OTHER, ENC_J7_A, ENC_J7_B and HOME_J7 respectively. This proposed interface supplies no power. A separate driver, conditioning, harness, physical safety validation and load tests are outstanding. Do not connect the six-axis PCB using this map.

From this directory run `python3 -B ../check_interfaces.py --schematic armothy_carrier_vis_b.kicad_sch`. Omit the argument to reproduce discrepancies on the original VIS-B.

The check depends on the seven-axis working versions of Control/esp32/include/armothy_core.hpp and Control/firmware/pi5_gpio.py. The earlier Git versions fail the axis and gravity guard. Preserve that failure until the controller changes are reviewed and versioned separately.
