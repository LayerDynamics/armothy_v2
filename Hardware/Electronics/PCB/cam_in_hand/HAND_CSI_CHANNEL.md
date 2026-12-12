# H2.2 camera clock and D1 channel

**Engineering hold.** This is a sensitivity analysis for the [H2.2 hand board](hand_H2_2/Armothy_Hand.kicad_pcb), SHA-256 `ea0c2428961fee3b453c2c662c5377fc622b0cfbd4aec956b78015bb86029ea5`. The board is unchanged. The electrical behavior of the actual mated camera assembly is unverified.

## Copper decision

**Keep the existing camera vias.** Removing both sets of unused inner lands did not consistently improve the simulated opening or timing. At the finer 40 µm mesh, the following changes are relative to saved copper. Negative changes reduce the modeled opening or available time.

| Mbit/s per lane | Reference opening before → after | Opening change over 1,458 cases, percentage points | Cases with smaller opening | Change in nearer timing boundary, ps |
|---:|---:|---:|---:|---:|
| 480 | 98.959% → 98.967% | −0.012 to +0.026 | 218 | −0.209 to +0.177 |
| 800 | 98.708% → 98.762% | −0.0005 to +0.102 | 278 | −0.2175 to +0.180 |
| 1,000 | 97.777% → 97.846% | −0.023 to +0.156 | 156 | −0.1755 to +0.216 |

The 50 µm mesh also produced changes of both signs at all three rates. Across both meshes, changing CK alone moved the timing boundary by up to 1.26 ps and D1 alone by up to 1.17 ps. Changing both moved it by less than 0.22 ps. Their delays partly cancel at the clock-referenced sample. These are simulated differences, not measured timing resolution.

Hold all other inputs fixed and change one factor at a time. At 40 µm, varying flex impedance among 85, 100 and 115 Ω moved the timing boundary by up to 3.04 ps. Including the wider geometry stress cases raised that figure to 11.71 ps. Changing D1 length offset moved it by up to 7.02 ps. Connector cases changed the 1,000 Mbit/s opening by up to 2.43 percentage points. Prioritize measuring flex impedance, lane delay and the mated assembly. These rankings depend on the assumed ranges.

The 40 µm reference peak input reflections over 10 MHz–4 GHz were −5.07 dB on CK and −5.23 dB on D1. Some modeled cases approached −3.24 dB. The high normalized center samples for the assumed edge do not clear this broadband risk. Verify the actual edge spectrum and endpoints.

All 24 openEMS runs reached at least 50 dB energy decay without solver warnings. Maximum absolute complex reciprocity discrepancy was 0.000228. Maximum singular value was 1.002012, slightly above the passive limit of one. No gain correction was applied. The mesh change shifted baseline opening by up to 0.075 percentage points and timing by 0.268 ps. Even the paired copper changes varied between meshes by up to 0.054 percentage points and 0.077 ps. Tiny improvements remain unresolved. Neither spatial convergence nor physical passivity has been demonstrated.

## Physical path

CSI high-speed transmission starts at the OV9281. The ESP32-P4 receives the data. [KLT V8.0 drawing, sheet on PDF page 6](https://kailaptech.net/KLT/EN/PDF/KLT-E4MPF-OV9281%20V8.0%201MP%20OmniVision%20OV9281%20Global%20Shutter%20MIPI%20and%20DVP%20Interface%20Fixed%20Focus%20Camera%20Module.pdf#page=6) identifies the DF30FC-24DP-0.4V plug and the matching DF30FC-24DS-0.4V socket. [Hirose DF30](https://www.hirose.com/en/product/c/DF30) specifies 0.4 mm pitch and 0.9 mm mating height. Clock and D1 use adjacent contacts within the even row, with SID at 18 between the pairs. On H2.2, 18 is strapped to 1.8 V. The ground contacts at 9, 17, 19 and 21 are on the opposite row. No assumption of an intervening same-row ground is warranted.

Trace lengths in mm follow each conductor from pad center to pad center through the two launches. Vertical transitions are modeled separately.

| Signal | KLT | J4 | Front to via | In2 | Front to U1 | U1 |
|---|---|---:|---:|---:|---:|---:|
| CK+ | MCP | 14 | 0.962843 | 20.138440 | 1.737487 | 44 |
| CK− | MCN | 16 | 1.128823 | 20.915449 | 0.796066 | 45 |
| D1+ | MDP1 | 20 | 2.782132 | 19.060440 | 0.996777 | 47 |
| D1− | MDN1 | 22 | 2.782132 | 18.381628 | 1.675355 | 46 |

The nearly equal total trace lengths include unequal portions on different layers. The simulation uses layer-specific propagation and averages across each differential pair. It does not solve common-mode conversion or individual leg skew.

## What is known and what is assumed

1. **Flex.** The drawing shows a 35 mm length, 8 mm head, 8 mm wide double EMI neck, 10 × 5.2 mm connector end and 0.12 ± 0.03 mm flex. Nominal planar center separation is 35 − 4 − 2.6 = 28.4 mm. Sweep 0, 1.6 and 4 mm additional electrical routing length and −1, 0 and +1 mm D1 offset relative to CK. Use effective permittivity 3.2. Sweep 85, 100 and 115 Ω plus three hypothetical shielded sections. The electrostatic solver assumes continuous symmetric shields, 12 µm copper, 75 µm edge gap and 2 µm nominal grid. Width / shield separation in µm of 75/90, 40/120 and 30/150 yield 64.76, 102.99 and 121.98 Ω. These deliberately use the external thickness range as a stress scenario. The drawing does not give actual shield spacing, foil widths, adhesive properties, return bonds, folds or trace lengths. These values are neither supplier limits nor a probability distribution.
2. **Mated connector.** Use a differential line through both contacts with shunt capacitance at both ends. The three cases use (total path mm, Ω, pF per end) of (1.2, 80, 0.14), (1.8, 100, 0.075) and (2.4, 120, 0.035), with effective permittivity 3.1. The 0.9 mm height establishes the separation. Contact detours and parasitics are estimates. This model excludes individual 3D spring shapes, contact wear, D0 coupling, shield discontinuity and neighboring supply noise.
3. **Board.** Trace widths and ordered lengths come from KiCad. The nominal odd-mode sections use representative pitches from [hand_sections.py](hand_sections.py), scaled by 0.94, 1 and 1.06. Front and In2 effective permittivities are 3.25 and 4.4. Frequency-proportional loss estimates at 1 GHz are 0.035, 0.065 and 0.08 dB/cm for board, flex and contacts. There is no fitted dispersion, copper roughness or fabricator tolerance model. The local via models have lumped ports without full launch de-embedding. Pad overlap, bends and coupling near the transitions remain approximate.
4. **Endpoints.** Assume differential shunts of 0.25 pF at the sensor and 0.35 pF at the processor. Source/load cases in Ω are 100/100, 85/110 and 115/90. These are illustrative high-speed linear terminations. The actual D-PHY driver, receiver equalization, jitter, noise, low-power transitions and package models are outside the simulation. [Firmware](firmware/main/mode.py) expects a supplied lane rate. The three analyzed rates are scenarios, independent of frame rate and USB speed.
5. **Calculation.** Two directions of openEMS excitation give the four complex differential scattering terms of each via pair from 10 MHz to 4 GHz at 10 MHz intervals. Port 1 is front copper. Reverse the processor transition before cascading. Keep both outer pads, inner breakout and through barrel in every case. Compare saved construction, removal of unused internal lands on both camera pairs, CK only and D1 only. Evaluate each of the 1,458 parameter combinations per mesh at each rate. The first case uses 100 Ω flex, 30 mm routing, middle connector, zero relative offset, nominal board and 100 Ω endpoints.
6. **Sampling.** Assume aligned clock and data transitions at the source, Gaussian 350 ps 10–90% edges and one clock period per two bits. Find the received clock crossing from odd harmonics. Sample data half a bit later. Normalize voltage to the direct resistive divider. Subtract the absolute contributions of 16 earlier and 16 later symbols from the main pulse. The timing screen measures the nearer phase shift at which this opening falls to 50% of ideal, with interpolated 1% bit steps. This threshold is an analysis choice. The 4 GHz cutoff, unity DC extrapolation and finite tap count limit resolution. No compliance eye, BER or receiver setup/hold guarantee follows.

## Replace assumptions with real data

Request the exact V8.0 copper and dielectric drawing, installed fold, shield bonding, as-built lane lengths, DF30 contact model and differential measurements from the OV9281 land through the flex and mated connector to the H2.2 J4 land. Confirm sensor mode, lane rate, edge distribution and actual P4 termination. For the isolated passive assembly, use calibrated differential measurements with fixture launches removed and other lanes appropriately terminated. Retain original multiport files to evaluate coupling and mode conversion. Repeat with representative wrist folds. Do not infer physical margins from a mechanical STEP envelope.

Use `--measured DIRECTORY` to substitute the combined flex and connector network. Supply CK.csv and D1.csv with the same time reference and camera-side port 1. Each file has 400 headerless rows of Hz, real and imaginary S11, S12, S21 and S22 in that order, referenced to 100 Ω differential. Preserve propagation delay. Use the defined 10 MHz grid. Import checks cover shape, frequencies, finiteness and gross gain. Review calibration, passivity, causality and DC behavior independently. Endpoint shunts and the modeled board remain. Validate the assembled channel at the receiver with simultaneous sensor activity, moving flex, temperature and supply corners before release.

## Reproduce

Use the extraction in [HAND_QUALIFICATION.md](HAND_QUALIFICATION.md#reproduction). Set SRC to this directory, OUT to the external directory containing field53.json and RUN to a new external directory. Use the openEMS and Octave paths in hand_fdtd.m and a Python environment with NumPy and SciPy. Each solve has its own working directory.

```bash
set -eu
mkdir "$RUN"
for mesh in 50 40; do
  for pair in CK D1; do
    for spec in 0:filled 1:filled 1:no_inner_lands; do
      key="CSI_${pair}_${spec%:*}"
      mode="${spec#*:}"
      for port in 1 2; do
        dir="$RUN/$key-$mesh-$mode-$port"
        mkdir "$dir"
        (cd "$dir" && HAND_PORT="$port" octave-cli -qf "$SRC/hand_fdtd.m" "$OUT/field53.json" "$key" "$mesh" "$mode" >result.log 2>&1)
      done
    done
  done
  python3 -B "$SRC/hand_channel.py" "$OUT/field53.json" "$RUN" "$mesh" > "$RUN/analysis$mesh.log"
done
python3 -B "$SRC/hand_channel_compare.py" "$RUN"
```

The JSON rows contain the flex Ω / extra mm / contact index / D1 offset key, board scale, source Ω, load Ω and the four metric arrays in the comparison order above. Each array holds peak CK and D1 reflection in dB across the sweep, normalized CK and D1 voltage transfer at 240 MHz in dB, three opening percentages, three clock crossing delays in ps and three half margins in ps. Rates in each group are 480, 800 and 1,000 Mbit/s. A synthetic through line checks delay, transfer and the analytical Gaussian timing window. An asymmetric shunt and line check matrix ordering.
