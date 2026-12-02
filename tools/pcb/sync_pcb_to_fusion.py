#!/usr/bin/env python3
"""Re-export the latest Carrier PCB STEP and sync it cleanly into live Fusion 360.

Removes previous Fusion PCB bay preview PNGs before capturing fresh views so
only the latest verification media remains.

Usage:
    .armothy-runtime/venv/bin/python tools/pcb/sync_pcb_to_fusion.py
    .armothy-runtime/venv/bin/python tools/pcb/sync_pcb_to_fusion.py --save --desc "Updated PCB rev"
"""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
PYTHON = REPO_ROOT / ".armothy-runtime" / "venv" / "bin" / "python"
CALL_PY = REPO_ROOT / "plugins" / "armothy" / "call.py"
PCB_PATH = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier" / "armothy_carrier.kicad_pcb"
STEP_PATH = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier" / "fab" / "armothy_carrier.step"
VIEW_DIR = REPO_ROOT / ".armothy-runtime" / "tmp" / "phase2_views"
KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
LINEAGE = "urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw"


def _call_fusion(step: str, params: dict | None = None) -> None:
    payload: dict = {"lineage": LINEAGE, "step": step}
    if params:
        payload["params"] = params
    subprocess.run(
        [str(PYTHON), str(CALL_PY), "fusion_phase2_step", json.dumps(payload)],
        cwd=str(REPO_ROOT),
        check=True,
    )


def _clean_previous_views() -> None:
    if VIEW_DIR.exists():
        for p in VIEW_DIR.glob("pcb_bay_*.png"):
            p.unlink()


def _sync_manifest_hashes() -> None:
    mp = REPO_ROOT / "Print" / "Orca" / "manifest.json"
    m = json.loads(mp.read_text())
    for entry in m.get("step_by_part", {}).values():
        sp = (mp.parent / entry["file"]).resolve()
        if sp.is_file():
            entry["sha256"] = hashlib.sha256(sp.read_bytes()).hexdigest()
    mp.write_text(json.dumps(m, indent=2) + "\n")

    fp = REPO_ROOT / "CAD" / "fusion_print_map.json"
    f = json.loads(fp.read_text())
    for entry in f.values():
        sp = REPO_ROOT / entry["step_file"]
        if sp.is_file():
            entry["sha256"] = hashlib.sha256(sp.read_bytes()).hexdigest()
    fp.write_text(json.dumps(f, indent=2) + "\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="Re-export PCB STEP, update Fusion 360 in place, and refresh bay views.")
    ap.add_argument("--no-export", action="store_true", help="Skip KiCad STEP re-export")
    ap.add_argument("--save", action="store_true", help="Save canonical Fusion doc, re-export base STEPs/.f3d, and verify manifest")
    ap.add_argument("--desc", default="Sync latest Armothy Carrier PCB STEP into plinth", help="Fusion cloud save description")
    args = ap.parse_args()

    _clean_previous_views()

    if not args.no_export:
        print("[STEP] Re-exporting full-detail armothy_carrier.step from KiCad...")
        subprocess.run(
            [
                str(KICAD_CLI), "pcb", "export", "step",
                "--force", "--subst-models", "--no-dnp",
                "--include-silkscreen", "--include-soldermask",
                "-o", str(STEP_PATH), str(PCB_PATH),
            ],
            check=True,
        )

    print("[FUSION] Mounting latest Carrier PCB flush on standoffs...")
    _call_fusion("import_and_mount_carrier_pcb")

    print("[FUSION] Running live B-Rep interference checks and capturing fresh bay views...")
    _call_fusion("verify_carrier_pcb_fit")

    if args.save:
        print("[FUSION] Saving canonical cloud doc in place...")
        _call_fusion("save_canonical_doc", {"desc": args.desc})
        print("[FUSION] Exporting updated base STEPs and local .f3d mirror...")
        _call_fusion("export_updated_steps_and_f3d")
        print("[MANIFEST] Syncing SHA-256 hashes and running tools/check_current.py...")
        _sync_manifest_hashes()
        subprocess.run([str(PYTHON), str(REPO_ROOT / "tools" / "check_current.py")], cwd=str(REPO_ROOT), check=True)

    print("[DONE] Fresh Fusion bay views:", VIEW_DIR)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
