# Armothy native tools

Armothy is an integrated robot project. Read the root `AGENTS.md` for the design,
print-orientation, assembly, electrical, control and physical-evidence requirements.
This package supplies native Fusion access and repeatable workflow controls.

## Install and run

From this checkout on macOS:

```sh
python3 -B plugins/armothy/repo_run.py -- python3.12 -B plugins/armothy/install.py
```

The installer puts the Python environment, caches and installation state in
`.armothy-runtime/`, writes project `.codex/config.toml` and `.codex/hooks.json`,
and exposes the skill through `.agents/skills/armothy-fusion`. The MCP source is
loaded directly from this repo. The installer does not edit global Codex settings
or install a plugin copy into an external cache. Re-run it after moving a checkout
to update the project configuration's absolute paths.

Fusion's built-in server must be enabled at **Preferences > General > API > Fusion
MCP Server**. Use the URL displayed by Fusion: the live URL can differ from the
port field. The live endpoint was `http://127.0.0.1:27182/mcp` on 2026-11-28;
an earlier session displayed `http://127.0.0.1:52476/mcp`. The repo client and
project MCP configuration must use the live endpoint. Set `FUSION_MCP_URL` when
running the installer; reinstall preserves the configured endpoint. Do not interrupt another
task using Fusion to change preferences or run the live test.

Codex must reload project configuration to discover a new MCP server. Project
hooks also require review/trust in Codex's hook UI before they run. Do not bypass
that host requirement. Typed MCP path validation operates without hook trust.

## Source layout

| Source | Responsibility |
| --- | --- |
| `server.py`, `contracts.py` | Official MCP SDK, typed schemas and Autodesk native-server client |
| `native.py` | Main-thread native Fusion inspection, edits, export and save/reopen handlers |
| `jobs.py` | Durable jobs, same-ID retry handling and one queued/running writer |
| `policy.py`, `repo_run.py` | Resolved output paths, local temporary settings and macOS write sandbox |
| `hooks/` | Repo path guard for supported Codex tool calls |
| `skills/armothy-fusion/` | Integrated robot workflow and evidence boundaries |
| `plugin.json`, `mcp.json` | Portable package definitions; repo marketplace points here |
| `tests/`, `check_protocol.py` | Reliability, path policy and real SDK protocol tests |

The repo's existing `tools/git-hooks/pre-commit` and
`.github/workflows/current-package.yml` own print-release checks. This package
does not replace them. The existing StepScribe submodule remains a separate
repo-owned integration; it is not the current Fusion geometry source.

## Principles, visual inspection and complete toolkit

Mechanical decisions require applicable `Reference/Principles/` pages/diagrams
and comparison with relevant `Reference/robots/` examples. Identify the source,
its applicability and the resulting design decision. Empty `IntegratedRobotJoint.md`
supplies no evidence. Preserve established Armothy requirements when examples or
unsupported reference assertions conflict.

Install all 14 requested repositories, their isolated application environments,
12 Fusion entries, nine thread XML definitions, material library workflow, two
assembly-guide skill wrappers and bounded stlToSolid MCP configuration:

```sh
python3.12 -B plugins/armothy/repo_run.py --toolkit-registration -- python3.12 -B plugins/armothy/toolkit_install.py install
python3.12 -B plugins/armothy/repo_run.py --toolkit-registration -- python3.12 -B plugins/armothy/toolkit_install.py verify
```

`toolkit_install.py plan` lists exact destinations. `uninstall` restores backed-up
registration/data files and refuses to delete entries changed outside the
installer. It retains application environments and user results. Native source
adaptations are reproducibly applied to runtime copies, never submodule source.
Dependency constraints are pinned separately for the CPU NeRF and mesh runtimes.
The OS runner grants only exact Fusion registration filenames to this installer;
it does not enable arbitrary external writes. Host receipts and diagnostic output
use `~/.codex/artifacts/armothy/geometry-toolkit/`.

The fixed inventory in `toolkit_inventory.py` covers `360FusionNeRF`,
`assembly-guide`, `ChangeComparer_Python`, `CustomThreads`, `cycloidal-gears`,
`Fusion-360-FDM-threads`, `fusion2urdf`, `fusion2urdf-ros2`, `Fusion360`,
`Fusion360-Scripts`, `Fusion360CaptiveJointAddin`, `Fusion360DevTools`,
`Fusion360PrinterMaterials` and `stlToSolid`. Registration and import are separate
from representative native qualification. Read the recorded fixture results;
never infer that every feature is qualified because installation succeeded.

Qualify all requested entries on first installation. After a tooling change,
qualify only the affected entries with `toolkit-qualify --names REPOSITORY`.
Mechanical edits do not require reinstalling or requalifying unrelated tools.
Batch related repairs and run one scoped geometry check afterwards; a complete
motion grid is a separate acceptance operation, not a per-edit default.

Installation receipts record each checkout revision and dirty status separately
from staged source-file hashes, dependency versions, registration destinations
and live fixture results. Repeat staging preserves generated user outputs and
backs up conflicting runtime source files. `verify` checks helper sources as
well as entry points, installed dependencies and the active Fusion build's
ThreadData destination. `toolkit-load` reloads the selected actual add-ins so
updated helper files become active in Fusion.

Run `review_geometry.py` with the managed runtime through `repo_run.py`:
`toolkit-register`, `toolkit-load`, `toolkit-qualify`, `inventory`, `capture`,
`interference`, or `motion --batch 0`, `1`, `2`. `--scope Base` or `Segment`
narrows geometry by an exact inspected occurrence. Motion batches use J1 ±180°
at 1°, J2 ±90° at 1°, and their combined 15° grid. These are CAD diagnostic
samples, not safe powered travel or continuous collision proof.

For the current repair batch, `review_geometry.py affected-check` makes one
scoped native check of the carrier, home-stand fasteners, and motor/pinion
interfaces at six declared poses, with measurements and returned images. It
does not run the complete assembly grid. Narrow motion scopes include only
measurements and intended contacts belonging to that scope.

OPEN returned PNGs and examine assembly views, close-ups and sections. State
what is visible and compare native measurements/intersections with the design
requirement, including bearing/race fits, transmission, retention, fasteners,
tool access, sensors and modeled cable routes. Capturing images alone is
incomplete. Repair demonstrated defects and repeat the relevant checks. State
exact missing physical measurements without inventing them.

`qualify_research.py` tests the upstream NeRF forward/render/sampling path and
bundled CLIP tokenizer on CPU without pretrained downloads; it does not train a
scene. `qualify_mesh.py` exercises the real stlToSolid MCP and checks a known
6,000 mm³ box conversion and four-view preview. The assembly guide's fly-in
animation supplies visualization and does not detect collisions.

### Observed installation qualification — 2026-11-28

All 14 requested repositories are installed. The following are representative
runtime acceptance results, not assertions that every upstream feature or a
robot mechanism is physically qualified. Source revisions, dirty-source hashes,
installed entry points and dependencies are recorded separately from native
fixture results under the host evidence root. The consolidated evidence index is
`qualification/installation-summary.json`; registration/dependency verification
is in `installation/state.json` and its verification receipts.

| Repository | Observed acceptance case |
| --- | --- |
| `360FusionNeRF` | CPU imports, tiny upstream forward/render/sampling case and bundled CLIP tokenizer; no dataset training or pretrained downloads. |
| `assembly-guide` | Both Armothy skill wrappers installed; native Fusion export generated local assembly and parts viewers. Animation is visualization and does not detect collisions. |
| `ChangeComparer_Python` | Fusion add-in loaded; disposable native comparison produced before/after images. |
| `CustomThreads` | All three supplied XML definitions installed with distinct thread types and exposed through native ThreadDataQuery. |
| `cycloidal-gears` | Registered CycloidalGear generated native disk, base and cam in a disposable document; resulting image examined. |
| `Fusion-360-FDM-threads` | All six supplied definitions installed and exposed through native ThreadDataQuery. |
| `fusion2urdf` | Articulated fixture exported; XML, parent/child, axis, millimeter meshes and 0.001 scale to meters checked independently. |
| `fusion2urdf-ros2` | Separate exporter entry; same articulated/units/mesh checks. ROS runtime remains outside installation acceptance. |
| `Fusion360` | ACDC4Robot articulated MJCF/meshes exported and native joint diagnostic script exercised; simulator runtime not qualified. |
| `Fusion360-Scripts` | All four scripts exercised. Spin produced three distinct frames; History changed actual native volume; Version Timelapse rendered saved cloud versions 4 and 5 without cloud writes or editable-slot changes. |
| `Fusion360CaptiveJointAddin` | Actual upstream bolt and captive-nut cuts removed 889.14 mm³ on a disposable two-panel fixture; two native solids retained. |
| `Fusion360DevTools` | Native document identity inspection and actual add-in load; destructive Close All action excluded. |
| `Fusion360PrinterMaterials` | Nine library materials listed; Printed PLA Plastic selected on a native fixture. Library properties do not establish measured printed strength. |
| `stlToSolid` | Isolated CLI/MCP environment exercised inspection, four-view preview and 6,000 mm³ known-box conversion through bounded paths. Native Fusion remains the project geometry source. |

Legacy compatibility changes are maintained in the installer/adapters: removed
`distutils` dependency in the ROS2 exporter, scoped camera API compatibility and
Spin's default extent units, safe saved-history rendering, checkout-local output
defaults and CPU execution for the research runtime. Upstream checkouts and their
dirty work are preserved.

## Exposed tools

`fusion_get_session`, `fusion_inspect_assembly`, `fusion_inspect_entity`,
`fusion_verify_assembly`, `fusion_apply_changes`, `fusion_get_job`,
`fusion_cancel_job`, `fusion_export_stl`, and `fusion_save_and_verify`.

Additional typed tools: `fusion_inspect_geometry`, `fusion_capture_views`,
`fusion_measure_geometry`, `fusion_check_interference`, `fusion_check_motion`
and the bounded `fusion_manage_toolkit`. These use native BRep and explicit
occurrence context, unit-labelled results, source fingerprints and durable jobs.
Transient section/pose edits must pass restoration verification before success.
No tool accepts arbitrary scripts or external output paths.

`fusion_export_print_package` invokes only the maintained saved/reopened native
release exporter and fixed prepared body map. `fusion_recover_diagnostic`
handles the recorded clean-source recovery case with stale-state refusal.
Large job results return a hash-checked `native_result_path`; motion operations
retain full per-pose evidence at `samples_path`. Open these retained JSON files
when evaluating the result. A small transport response does not establish a
passing mechanical inspection. `analyze_motion.py RESULT_JSON ...` checks
coverage, equivalent angular coordinates, measured relative rotations and
motion links, and summarizes all overlap pairs and minimum clearances. Its
motion check does not accept unresolved overlap pairs as safe geometry.

Motion targets may declare `datum: {"output_axis":"z","base_axis":"z"}`.
This measures the signed angle between the actual output/base component axes
about the resolved revolute axis, then converts the requested engineering angle
to Fusion's transient Drive Joints coordinate. The Armothy client uses this
explicit datum for J2: upright is 0°, and the maintained screen is ±90° from
upright. A saved 30° inspection pose can report transient joint coordinate 0°;
never treat that coordinate as a calibrated mechanical zero. Results retain
both angles, the datum, actual occurrence increments and motion-link checks.
Optional bounded `captures` select submitted sample indices and native views;
open those images. Per-pose JSONL evidence survives a later restoration failure.

For detailed views run `review_geometry.py acceptance-views`; `--names
drive-engagement pinion-retention` isolates the drive interfaces without the
bridge plate obscuring them. Hidden geometry is shown only when explicitly
requested, and its original body/folder/occurrence visibility is restored.
The current camera, including projection and extents, is read back after
restoration. Measurement selections outside the declared scope are refused.

Run `review_geometry.py guide`, then `build_guides.py EXPORT_OPERATION_ID`,
through `repo_run.py` using the managed environment. Both generated HTML viewers
live under the fixed host evidence root's `assembly-guide/EXPORT_OPERATION_ID/`
directory and include bundled local viewer libraries. Open both pages and test
part selection/isolation. The generated inspection groups show native part
placements; the maintained component instructions define actual assembly order,
insertion directions and fastening. Fly-in animation does not test collisions.

The native print release still requires saved/reopened provenance and every
current mesh/job. `tools/slice_current.py --current-profiles` preserves each
existing Orca project's exact machine/process/material settings while replacing
all geometry with the staged Fusion-generated meshes tied to STEP hashes and removing old toolpaths. Its
receipt records every STEP and mesh hash and profile source. Explicit profile arguments
remain supported. Automatic orientation is a candidate: inspect and correct
orientation, supports and sliced layers before finalizing the package.

Mutations require the canonical lineage, a fresh native state fingerprint and a
caller-selected operation ID. Typed edits support user-parameter expressions,
names, visibility and attributes. Add a reviewed typed handler for other actions.
Root inspection and attribute edits use `root_component: true` instead of
`entity_token`: this Fusion version exposes a root token that it cannot resolve.
Other entities must still be resolved through their native tokens.
There is deliberately no arbitrary-script tool in this managed interface.

Mutations return persistent jobs. Retry the exact same payload with the same ID
after transport loss. Different payloads with that ID fail. Only queued jobs can
be cancelled. A new native runtime marks an earlier running job as uncertain,
instead of replaying it. These controls cover this MCP's writes; they cannot lock
out a human or a separate Fusion client. Use one Fusion writer at a time.

The native fingerprint covers assembly structure, pose, parameters, attributes,
body metrics and feature health. It is not full BRep equivalence or mechanical
qualification. A native STL result verifies file generation, units and binary
structure; it does not prove printability or update the production print package.
Use the existing release workflow and inspect orientation/supports in Orca.
If the user owns slicing, stop automated Orca work. After the verified native
export, `tools/release_package.py install-steps` publishes the STEP files and native
archive, preserves all existing Orca files, and records `awaiting_user_slicing`.
The complete-package checker still requires synchronized sliced-job provenance;
the intermediate STEP publication does not establish print readiness.

Fusion can reorder `allComponents`, joints and motion links when reopening a
document. `assembly.py` canonicalizes collection records while preserving every
field and duplicate; coordinate arrays retain their order. This avoids treating
enumeration order as a design change. Save/reopen jobs retain both raw native
snapshots, including when verification fails, so a difference can be diagnosed.

## Repository boundary

Application temporary files, jobs, staging and environments live in
`.armothy-runtime/`. Host-owned reports, receipts, scratch and diagnostic images use
the fixed `~/.codex/artifacts/armothy/geometry-toolkit/` root. Output paths resolve
symlinks before containment checks. The macOS runner permits only the checkout,
that diagnostic root, standard output devices and (for installation only) exact
planned Fusion registration filenames. Reads of installed libraries and
applications remain possible. Nested sandbox
creation may be denied by Codex; obtain the host's normal approval to start the
runner, keeping the child sandbox intact. Never fall back to unsandboxed work.

This does not retrofit a sandbox onto already-running Fusion, Codex or macOS.
Those applications own their caches/session/cloud storage. Hooks are additional
checks and require host trust; they do not establish an OS-wide guarantee.

## Validation

```sh
python3 -B plugins/armothy/repo_run.py --shell 'PYTHONPATH=plugins/armothy .armothy-runtime/venv/bin/python -B -m unittest discover -s plugins/armothy/tests -v'
python3 -B plugins/armothy/repo_run.py -- .armothy-runtime/venv/bin/python -B plugins/armothy/check_protocol.py
```

These checks exercise the ledger, OS/path boundary and real MCP initialization/
tool discovery. They do not execute the Fusion kernel. Native operations still
require live qualification against the current document before claiming end-to-end
operation. A test failure is a repair task, not a reason to weaken requirements.

With exclusive use of the canonical open Fusion document, run the real client
using the exact server configuration from `.codex/config.toml`:

```sh
python3 -B plugins/armothy/repo_run.py -- .armothy-runtime/venv/bin/python -B plugins/armothy/live_test.py --reject-only
```

Without flags it only inspects. `--reject-only` tests native wrong-document and
stale-state refusal without a source-property edit. Use it for the bounded guard
check. `--edit` additionally tests
a unique root attribute and its removal, duplicate operation IDs and conflicting
payload refusal. `--save-reopen` saves current changes and checks the same cloud
document after reopening. Every request and reply, baseline and final signature
are retained under `~/.codex/artifacts/armothy/geometry-toolkit/live-test/<run-id>/`. A successful run writes
`result.json`; a partial run does not. On interruption, inspect the recorded jobs
and cleanup intent before continuing; never blindly start another mutation.

`call.py TOOL JSON --wait` invokes one typed tool through that same configuration
and retains its request/replies. JSON may be supplied as `@repo/path/request.json`.
Keep `--wait` for mutations: their first response is a job acknowledgement, and
the client must remain alive long enough to dispatch and observe the native job.
The terminal job status determines success; a returned acknowledgement does not.

## Autodesk components reused and reviewed

- [ai-integrations](https://github.com/Autodesk/ai-integrations/tree/main/fusion/local-mcp-server)
  documents the built-in desktop MCP. Its released MCPB is a transport bridge, not
  open source for the Fusion kernel/server. We use the built-in server directly.
- [FusionMCPSample](https://github.com/AutodeskFusion360/FusionMCPSample) demonstrates
  main-thread dispatch and script transactions. Autodesk identifies it as a sample;
  we do not install a second listener or copy its temporary-script behavior.
- [FusionAPIReference](https://github.com/AutodeskFusion360/FusionAPIReference)
  supplies documentation/stubs. Prefer the installed Fusion version's `adsk/defs`
  for exact signatures. Its reference-corpus license is distinct from MIT samples.
- [Fusion360DevTools](https://github.com/AutodeskFusion360/Fusion360DevTools) is
  installed and qualified for native identity inspection. Its destructive
  Close All action is outside qualification.
- [ExtractBOM](https://github.com/AutodeskFusion360/ExtractBOM),
  [ParameterIO_Python](https://github.com/AutodeskFusion360/ParameterIO_Python), and
  [SketchRepair](https://github.com/AutodeskFusion360/SketchRepair) provide useful
  component-instance, parameter-expression and sketch diagnostic patterns.
  These three remain reviewed candidates rather than installed toolkit entries.
- [Product Help MCP](https://github.com/Autodesk/ai-integrations/tree/main/product-help/remote-mcp-server)
  provides public documentation search; initialization and tool discovery were
  checked. It is not a geometry or robot-validation service.
- [APS MCP auth examples](https://github.com/autodesk-platform-services/aps-mcp-auth-examples)
  address cloud project/folder access. They do not control the open desktop model.

No upstream repository is represented as a qualified Armothy mechanism tool merely
because its README lists a capability.

### Six-joint STEP print-release commands

1. Run `python3 -B tools/release_package.py prepare` to validate the current
   `step_by_part` manifest and prepare its native Fusion export request.
2. Run `CAD/fusion_release.py` in the canonical Fusion document. It exports
   mapped single-body STEP files, a matching F3D archive and native STL slicing
   intermediates. Orca 2.5.2 CLI cannot import STEP directly; those intermediates
   carry both STEP and mesh hashes in the native export receipt.
3. For user-owned slicing, run `python3 -B tools/release_package.py install-steps`.
   Existing Orca jobs remain untouched and the release awaits user slicing.
4. For automated slicing, run `python3 -B tools/slice_current.py --machine
   MACHINE.json --process PROCESS.json --filament FILAMENT.json`. Use approved
   P1S 0.4 mm profiles; `--current-profiles` requires existing per-group 3MFs.
   Outputs use each group's `plate_group` plus `.3mf` unless `file` is explicit.
5. Inspect orientation, supports and sliced layers in Orca, then run
   `python3 -B tools/release_package.py finalize` and
   `python3 -B tools/check_current.py --strict-release`.

Preparation and default checks establish input integrity, not sliced readiness
or physical print fit. Native export staging is `.armothy-runtime/fusion-release`.
