# H2.2 electrical qualification • engineering hold

Applies only to Armothy_Hand.kicad_pcb SHA-256 `ea0c2428961fee3b453c2c662c5377fc622b0cfbd4aec956b78015bb86029ea5`. Keep the copper unchanged pending the evidence below. All values here are analytical or simulated. No manufactured sample has passed these tests.

## Processor supply

The [Espressif schematic checklist](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32p4/schematic-checklist-esp32p4.html) specifies the fitted pair of 499 kΩ resistors and 22 pF feedforward capacitor for revision 3.0 and later. Verify silicon revision before assembly. U2 must be TLV62569DBVR. The 0.99–1.30 V range is an outer envelope. Determine the actual minimum and maximum at the selected clock, power state and silicon revision before approving margins.

| U1 pin | Narrow length mm | Segment resistance mΩ at 20 °C | Loss mW at 0.55 A, 85 °C | 1 A equal load loop mV |
|---|---:|---:|---:|---:|
| 26 | 0.7981 | 1.856 | 0.705 | 22.798 |
| 54 | 0.9477 | 1.592 | 0.605 | 7.954 |
| 76 | 0.8450 | 2.081 | 0.790 | 22.604 |
| 91 | 0.6913 | 1.341 | 0.509 | 19.007 |

Segment estimates use 35 µm copper, 17.24 nΩ m and 0.00393/K, including overlap into pads. Temperature is imposed. No copper temperature rise, solder joint limit, package current split or ampacity is established. The four-pin DC loop column models only the core from L1.2 to U2 ground through the exposed pad. The [combined rail model](SPLIT_PCB.md) includes other loads and converter return currents. They are different experiments.

The step model applies an incremental 0.8 A and its inverse. Equal means four equal shares. Skew assigns 55% to pin 26 and 15% each to the others. The table gives worst incremental droop at pin 26. Release produces equal simulated overshoot because the model is linear.

| Effective C | Edge ns | Converter delay / ramp µs | Equal mV | Skew mV |
|---|---:|---:|---:|---:|
| 100% | 100 | 0.1 / 0.5 | 24.60 | 30.17 |
| 50% | 10 | 0.1 / 0.5 | 33.71 | 38.53 |
| 50% | 10 | 1 / 1 | 89.47 | 95.21 |

The model combines extracted multiport copper resistance with C4, C45 and C20–23. Assumed series resistance is 5, 8 and 20 mΩ respectively and inductance is 1, 1 and 2 nH. Converter current follows a prescribed ramp. Missing effects include closed-loop recovery, nonlinear saturation, shared path inductance, die capacitance, package response and measured bias curves. For illustration, a 95.21 mV upward excursion from 1.200 V would leave just 4.79 mV beneath 1.300 V. The actual starting voltage remains unknown. Measure pin 26 first. Prioritize the complete supply and return loop over further widening inside the pad.

### Pin 26 comparison against a2e8aff

With the same load assumptions, equal-share pin 26 loop loss fell from 27.152 to 22.798 mV. The 55% case fell from 38.099 to 29.922 mV. Positive core loss fell from 16.402 to 14.660 mW. The most demanding step case fell from 101.72 to 95.21 mV. This does not establish voltage margin. At pin 54 the equal-share, fast-edge case increases slightly from 27.21 to 27.45 mV. All four pins still need measurement.

C20 to U1 differential resistance uses equal and opposite test currents at each pair of terminals. Ground plane sampling remains at 200 µm across these three conductor grids.

| Grid µm | Supply before / after mΩ | Return before / after mΩ | Loop before / after mΩ |
|---|---:|---:|---:|
| 40 | 6.824 / 6.526 | 3.072 / 2.252 | 9.896 / 8.778 |
| 30 | 6.821 / 6.491 | 3.210 / 2.307 | 10.031 / 8.798 |
| 20 | 7.043 / 6.679 | 3.179 / 2.342 | 10.222 / 9.020 |

## Construction

[JLCPCB’s published JLC06161H-2116A construction](https://jlcpcb.com/impedance) gives copper centers at 0.0175, 0.1590, 0.3042, 1.2522, 1.3974 and 1.5389 mm. [Impedance control](https://jlcpcb.com/blog/beginners-guide-to-impedance-control-in-pcb) must be explicitly selected for the published ±10% tolerance. Require H2.2-specific approval of USB 81–99 Ω, CSI 90–110 Ω, finished widths and spacings on each layer, dielectric heights, material data, etch compensation, mask, via plating, 0.10 mm annular rings and coupon TDR results. Obtain review of any CAM change before accepting it. No fabrication submission or supplier signoff exists.

## Seven differential transitions • comparison data from a2e8aff

The seven pairs below were characterized on the prior board. The pin 26 update preserved all via coordinates, high-speed tracks and sampled local plane masks. Only the two camera transitions studied below were rerun with refined electromagnetic models on the current board.

Local electric field extraction uses 3 × 3 mm windows, actual copper centers, trace and pad approximations, 10 µm ground masks and plated barrel envelopes. Electrostatic energies include short pieces of surrounding routing with unrelated nets grounded. Values are local differential equivalents, not isolated via capacitance. The 50 to 30 µm mesh change was at most 2.77%.

The separate openEMS models rotate each pair onto the port axis and retain actual pitch, active layers, full barrels and nearby ground via locations. They approximate planes with circular reliefs, homogeneous relative permittivity 4.4, perfect conductors and 90 or 100 Ω lumped differential ports. They omit neighboring signal launches, mask, actual antipad contours, package, connector and cable. Frequencies are exploratory. No operating lane rate is inferred.

| Pair and end | Local fF | S11 dB at 1 GHz, 65 / 50 µm mesh | S11 dB at 4 GHz, 65 / 50 µm mesh |
|---|---:|---:|---:|
| Clock processor | 323.32 | −30.15 / −33.78 | −17.41 / −20.75 |
| Clock camera | 316.45 | −26.75 / −27.97 | −14.44 / −15.65 |
| D0 processor | 335.02 | −34.01 / −36.94 | −21.99 / −24.62 |
| D0 camera | 303.18 | −33.92 / −38.70 | −22.05 / −26.13 |
| D1 processor | 326.40 | −28.63 / −30.85 | −16.16 / −18.19 |
| D1 camera | 319.35 | −26.91 / −28.83 | −14.60 / −16.47 |
| USB | 370.09 | −32.81 / −33.39 | −21.16 / −21.45 |

Rejected the unstable 70 µm USB run with reflecting side boundaries. Both reported sweeps use absorbing layers on all faces. The time-domain decay check passed but mesh convergence remains open. Some calculated power sums slightly exceed unity. Treat small insertion losses as numerically unresolved. Prioritize camera clock and D1 in the full launch model. Include mode conversion, actual port references, connector and harness before comparing to channel masks.

## Camera clock and D1 on the current H2.2 board

Retain the drawn camera vias for now. The alternative consistently reduces simulated reflection but requires fabricator confirmation of nonfunctional pad removal and channel analysis with the flex and connector. No measurement establishes a channel failure or an eye margin gain. Preserve the existing matched traces and stitching until those checks establish a reason to change them.

The refined openEMS runs sample the saved In1 and In4 ground openings on a 10 µm grid, rotate the local patch into pair coordinates and map it onto each mesh. Ground barrels within ±1.6 mm on each axis are included. Bond and core relative permittivities are assumed to be 4.16 and 4.6. Both port edges follow the pad boundaries across meshes. The alternative omits unused inner signal lands only, retaining the through barrels, outer lands, active breakout and the same plane reliefs.

Differential S11 in dB at 0.24 / 1 / 4 GHz. More negative means less reflection. Mesh sizes are nominal.

| Camera end | µm | Saved via | Without unused inner lands |
|---|---:|---:|---:|
| Clock | 50 | -41.151 / -28.735 / -16.376 | -42.708 / -30.292 / -17.931 |
| Clock | 40 | -40.219 / -27.812 / -15.525 | -41.837 / -29.430 / -17.142 |
| Clock | 32 | -41.370 / -28.955 / -16.609 | -42.934 / -30.519 / -18.168 |
| D1 | 50 | -41.465 / -29.047 / -16.661 | -43.039 / -30.621 / -18.232 |
| D1 | 40 | -40.622 / -28.213 / -15.899 | -42.224 / -29.816 / -17.501 |
| D1 | 32 | -41.530 / -29.113 / -16.741 | -43.146 / -30.730 / -18.351 |

The same-mesh improvement at 1 and 4 GHz is 1.55–1.62 dB, larger than the observed spread of up to 1.15 dB for a fixed design at these frequencies. The mesh response is nonmonotonic. This comparison supports the direction of the change without bounding its absolute error. All twelve runs completed without solver warnings. Ideal conductors, simplified barrels, discretized ground edges and lumped ports limit accuracy. The model excludes connecting traces, connector, flex and mode conversion. The frequency samples are probes, not an acceptance mask.

Reproduce in a separate empty external directory per run with `octave-cli -qf "$SRC/hand_fdtd.m" "$OUT/field53.json" "$key" "$mesh" "$mode" >result.log`. Cross keys CSI_CK_1 and CSI_D1_1 with meshes 50, 40 and 32 and modes filled and no_inner_lands. Keep waves.txt for complex port results and solver.log for decay and warnings.

## Clock and D1 channel follow-up

The [end-to-end sensitivity study](HAND_CSI_CHANNEL.md) adds both directions of the processor and camera transitions, ordered PCB sections, a parametric DF30 mating pair and a KLT flex model. Use it for the copper decision. The earlier local S11 comparison alone cannot predict the voltage or sample timing at the ESP receiver. Mated electrical data, installed geometry and live operating measurements remain open.

## Physical test sequence

1. Record PCB hash, assembly serial, silicon revision, firmware, cable, host, ambient, probe settings and calibration. Confirm rail isolation, polarity and unpowered USB backfeed behavior before applying current-limited power.
2. Capture startup, reset, brownout, shutdown and USB reconnect with VDD_HP at C20–23 and L1 output, U2 input, enable, 3.3 V and exposed-pad return. Confirm pad association on CAD. Use short differential probing, record bandwidth and loading, then repeat cold and hot. Reject out-of-limit voltage at any operating point. Capture inductor current, regulator temperature, localized heating and rail settling.
3. Measure controlled impedance and transitions on representative launches. Check USB high-speed enumeration and eye through VIS-B and the moving harness. Measure CSI clock, both data lanes, lane skew and packet errors at the actual operating rate. Store traces and instrument reports.
4. Run H2.2 camera, VL53L9CX, MLX90640 and USB together. Record frame counts, exposure timing, ToF status, thermal subpage times, bus utilization, queue peaks, temperature drift, corruption, resets and explicit drops. Add overhead streams on a separate path. Verify the independent motion controller remains unaffected. An eight-hour loaded run and 10,000 controlled cycles remain unperformed.

## Reproduction

Use KiCad Python to run `hand_extract.py hand_H2_2/Armothy_Hand.kicad_pcb "$OUT/field53.json" --patches` with a new external output path. Run `hand_step.py` and `hand_via.py` with the JSON as their only argument using NumPy and SciPy. For each key CSI_CK_0, CSI_CK_1, CSI_D0_0, CSI_D0_1, CSI_D1_0, CSI_D1_1 and USB_D_0, run `octave-cli -qf "$SRC/hand_fdtd.m" "$OUT/field53.json" "$key" "$mesh"` from a separate empty external directory for each mesh of 65 and 50 µm. SRC is this directory. Set openEMS on PATH. Retain solver logs, mesh settings, XML and complex port data. Repeat after any stack, copper, model or port change.
