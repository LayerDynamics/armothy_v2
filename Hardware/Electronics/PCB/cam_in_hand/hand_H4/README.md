# Armothy H4 wrist ring

**Engineering hold.** Use [Armothy_Hand_H4.kicad_pro](Armothy_Hand_H4.kicad_pro), [schematic](Armothy_Hand_H4.kicad_sch), [PCB](Armothy_Hand_H4.kicad_pcb) and [component schedule](COMPONENTS.csv) together. H3 is the historical thermal baseline. The overhead OH3 pair provides stereo.

H4 retains the 108 mm OD, 66 mm bore, six-layer stack, U1 ESP32-P4, U11 OV9281 and U40 VL53L9CX. The MLX90640 at U30, its sole dedicated pull-ups R22 and R23, both sensor nets, their routing and the two local pull-up supply branches are removed. Remaining shared supply bypass capacitors stay in place. GPIO2 and GPIO3 on U1 are intentionally unconnected. A future wrist IMU would require its own electrical and mechanical review. The dedicated U40 bus remains on GPIO32 and GPIO33. H4 has no thermal acquisition channel.

KiCad 10.0.8 reopened 129 populated or mechanical board references, all represented in the schedule with four additional optical assembly entries. The thermal removal retained all 1,800 other copper track and via objects. Saved and recalculated fills passed DRC with schematic parity, and the schematic passed ERC, including all severities and no ignored checks.

The H7 assembly still displays the inherited CIL914 envelope. OPT2 is a separate CIL821 sourcing trial. Neither establishes the installed close-focus lens geometry. U40 aperture markings are illustrative. Confirm lenses, mounts, optical alignment, electrical performance, source availability, software integration and physical operation before release. Do not fabricate from these design checks alone.

## S10 · Optical replay and target visibility

The [host instructions](../host/README.md) select the H4 simulation profile.
The H4 profile loads the populated current H4 STEP geometry, replacing all
five H3 solid groups, including the removed thermal device. The v22 robot
kinematic baseline and 50 mm folded camera trial remain. The saved PCB has no IMU. Trial inertial data in simulation
are not an installed device. The simulated mirror and focus are unqualified.

`tools/export_vision_pcbs.py` exports `Armothy_Hand_H4_assembly.step` from
the current PCB with KiCad's `pcb export step --subst-models --no-dnp` and
records the source-bound `.step.source.json` receipt. `tools/vision_pcb_meshes.py` generates
the MuJoCo meshes at 0.1 mm tessellation using FreeCAD's native STEP kernel.
`Control/ros2/armothy_bringup/meshes/vision/current_pcbs.json` records board,
STEP, export receipt and mesh hashes. Both mesh generation and the H4 runtime
reject stale PCB/STEP pairs. Normal workbench launches now select H4/OH4;
historical H3 studies select their baseline explicitly. The sensor meshes
have unqualified mass/contact dynamics; optical replay is not payload validation.

In the first 150 ms physics recording, three of nine stereo pairs coincide
with both new hand and range measurements. All three fail range agreement.
The other six lack a fresh range measurement. Separate MuJoCo ray scoring
found only tabletop geometry at accepted left-eye stereo pixels on those
three frames. The hand returns still yield two, two and three raised patches
respectively after excluding conflicts. The final two patches on one vial
illustrate why the patch count is not an object count. No grasp is authorized.
Resolve S10 before treating any visible-surface median as positioning evidence.
