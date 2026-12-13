---
name: armothy-fusion
description: "Work on Armothy as an integrated physical robot: native Fusion mechanisms, print production, electronics, control, and physical validation. Use for Armothy design changes, troubleshooting, release, or Fusion MCP operation."
---

Treat Armothy as a robot, not a software-only repository. Read the current root `AGENTS.md`. Identify which domains the requested result affects: mechanism/CAD, printing, electronics/power, control/sensing, and physical validation. Carry every affected domain through its relevant checks. Do not expand a narrow task into unrelated improvements.

Use the existing Fusion cloud lineage `urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw`. Native geometry, joints, interference geometry, and mesh generation happen in Fusion. Orca owns slicing. Python and MCP are ways to control those tools, not replacement CAD or proof of physical correctness.

Before motion, establish the mechanical zero from actual occurrence axes. A
saved 30° inspection pose can have transient joint coordinate 0°. J2's maintained
±90° range is relative to upright: moving hub +Z aligned with fixed housing +Z.
Use the explicit motion-target datum and retain both engineering and transient
coordinates. Inspect endpoint images and measured occurrence rotation. Preserve
the exact original pose and document state after the check.

## Required reference and visual workflow

Read applicable `Reference/Principles/` material before mechanical decisions, including relevant PDF pages/diagrams. Consult comparable mechanisms in `Reference/robots/` and state which source informed the decision and why it applies. Preserve Armothy requirements. Empty `IntegratedRobotJoint.md` and unsupported assertions establish nothing; resolve conflicts with primary evidence and calculations.

Use `fusion_inspect_geometry`, `fusion_capture_views`, `fusion_measure_geometry`, `fusion_check_interference` and `fusion_check_motion` through the repo client. Open the captured images with the host image viewer: inspect assembly views, close-ups and internal sections and describe observed features against requirements. Image generation alone is incomplete. Bounding boxes, hashes and volume cannot prove interfaces, positive retention or tool access. Measure native geometry and retain witnesses, units, source state, scope and intended-contact justifications.

Batch related repairs, then check the affected geometry and coupled motion once. Reuse still-applicable observed evidence. Do not rerun tool-install qualification, a whole-assembly screen, or the print pipeline for each edit. Run a full mechanism acceptance screen only when requested or when the change can invalidate its existing result: J1 −180°..+180°, J2 −90°..+90°, individual samples every 1° and combined poses every 15°. Verify actual occurrence movement and applicable reversed 6:1 J1 / same-direction 8:1 J2 links. Restore starting pose/camera/visibility/analysis state and report actual coverage. Samples are not continuous collision proof or safe powered travel. Retain exact physical measurements still needed.

## Native Fusion operations

Use `fusion_get_session` before editing. Confirm lineage, dirty state, and a fresh state fingerprint. Use entity tokens returned by inspection and resolve them through Fusion; do not compare token strings as identity. Keep one task writing Fusion at a time. Another chat using the app blocks live tests until it releases the document.

Use `fusion_apply_changes` for supported typed edits. Reuse the same `operation_id` after a lost response. Poll `fusion_get_job`; queued/running is not failure. A conflict or unknown interrupted state requires inspection, not a new ID and blind replay. Only queued jobs can be cancelled.

The managed MCP deliberately exposes no arbitrary Python execution. Add a bounded, reviewed handler to the repo when another native capability is needed. Do not bypass the path guard through the raw Autodesk server. The standard Fusion server remains the transport used internally.

`fusion_verify_assembly` observes structure, joint endpoints, links, pose, body metrics, and health. It does not prove clearance, a collision-free motion sweep, service access, fit, strength, or physical behavior. `fusion_save_and_verify` compares saved/reopened state. Browser changes still require the project's J1/J2 motion verification before release.

## Connection and live recovery

Use the MCP URL actually displayed in Fusion's General → API preferences; it can differ from the numeric port field. The repo installer preserves `FUSION_MCP_URL` in the project configuration. Codex configuration discovery, MCP protocol initialization, native reads, and completed native jobs are separate checks.

If tool discovery works but native requests stall, inspect modal dialogs before changing the model or restarting Fusion. Scripts and Add-Ins can block execution while the assembly window remains visible. Retain the request/job and inspect its state after closing the dialog.

Use `root_component: true` for root inspection and root attribute edits. This Fusion version returns a root token that `findEntityByToken` cannot resolve. Do not replace token resolution with name matching.

The bootstrap retains the script that owns native event handlers, including after a safe source reload. Preserve that lifecycle: a queued job without a delivered callback is not successful execution. Use `live_test.py` for reversible qualification and `call.py TOOL JSON --wait` to keep a mutation client alive while polling its job. Use `review_geometry.py` for the current geometry workflow. These clients use the project's actual MCP configuration; current geometry and toolkit evidence uses the fixed host diagnostic root.

## Deliverable evidence

- Mechanism/CAD: native geometry and assembly behavior; check fastener engagement, retained parts, moving clearances, and assembly/service access when affected.
- Manufacturing: the existing native release workflow in `CAD/fusion_release.py`, `tools/release_package.py`, and `tools/slice_current.py`; current STEP + Orca + manifest must agree. Inspect orientation/supports in Orca. `tools/check_current.py` must pass before claiming package readiness.
- User-owned slicing: if the user says they will slice, stop automated Orca work and continue native CAD/STEP work. Publish verified native inputs with `tools/release_package.py install-steps`; preserve Orca files and the explicit `awaiting_user_slicing` state. Provide the mapped files under `CAD/UR_Coaxial/parts/` immediately. Do not represent that intermediate state as a completed sliced release.
- Electronics/control: verify actual pin mappings, supply/driver/sensor interfaces, firmware behavior, and commanded motion as relevant. Compilation establishes only software buildability.
- Physical: distinguish measured observations from CAD calculations and assumptions. Do not claim fit, load capacity, backlash, or successful motor/sensor operation without the corresponding measurement or observation.

## Source, runtime and host evidence

Keep maintained source, skills, plugin/hook definitions and application environments in this checkout. Use `.armothy-runtime/` for application runtime. Host-owned agent reports, command receipts, scratch and diagnostic images follow the active host policy under `~/.codex/`; bounded tools use `~/.codex/artifacts/armothy/geometry-toolkit`. Product CAD/print deliverables retain their prescribed project paths. Resolve symlinks before accepting destinations. Never use `/tmp` or `/private` for Armothy-controlled files.

Run shell work through `python3 -B plugins/armothy/repo_run.py -- COMMAND ARGS` (or `--shell TEXT`). It permits this checkout and the fixed host diagnostic root for its child process on macOS. The project hook wraps supported shell calls once reviewed/trusted by Codex. Already-running Codex/Fusion/macOS applications manage their own storage; never claim an OS-wide sandbox.

For installation and tool coverage, read `../../README.md`. State separately what software checks pass, what was observed in Fusion/Orca/hardware, and what remains blocked. Resume the actual engineering task after infrastructure work.
