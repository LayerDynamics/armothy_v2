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
_VENV_PY = REPO_ROOT / ".armothy-runtime" / "venv" / "bin" / "python"
PYTHON = _VENV_PY if _VENV_PY.exists() else Path(sys.executable)
CALL_PY = REPO_ROOT / "plugins" / "armothy" / "call.py"
PCB_PATH = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier" / "armothy_carrier.kicad_pcb"
STEP_PATH = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier" / "fab" / "armothy_carrier.step"
VIEW_DIR = REPO_ROOT / ".armothy-runtime" / "tmp" / "phase2_views"
KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
LINEAGE = "urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw"


def _call_fusion(step: str, params: dict | None = None) -> dict:
    payload: dict = {"lineage": LINEAGE, "step": step}
    if params:
        payload["params"] = params
    result = subprocess.run(
        [str(PYTHON), str(CALL_PY), "fusion_phase2_step", json.dumps(payload)],
        cwd=str(REPO_ROOT), check=True, capture_output=True, text=True,
    )
    # call.py prints an evidence-location object followed by the MCP result.
    decoder = json.JSONDecoder()
    remaining = result.stdout.strip()
    envelope = None
    while remaining:
        value, end = decoder.raw_decode(remaining)
        if isinstance(value, dict) and "evidence" not in value:
            envelope = value
        remaining = remaining[end:].lstrip()
    if not isinstance(envelope, dict) or envelope.get("isError"):
        raise RuntimeError(f"Fusion {step} returned no successful MCP result")
    data = envelope.get("structuredContent")
    if not isinstance(data, dict):
        blocks = envelope.get("content", [])
        texts = [block["text"] for block in blocks if block.get("type") == "text"]
        data = json.loads(texts[0]) if len(texts) == 1 else None
    if not isinstance(data, dict) or data.get("isError") or data.get("error"):
        raise RuntimeError(f"Fusion {step} returned an invalid or failed result: {data}")
    if step == "export_updated_steps_and_f3d":
        exports = data.get("exported")
        if (not isinstance(exports, dict) or not exports
                or not any(name.endswith(".f3d") for name in exports)
                or any(not isinstance(row, dict) or row.get("ok") is not True
                       or not isinstance(row.get("bytes"), int) or row["bytes"] <= 0
                       for row in exports.values())):
            raise RuntimeError("Native STEP/archive export did not complete; manifest was not updated")
    print(json.dumps(data, indent=2))
    return data


def _saved_identity(result: dict) -> tuple[int, str]:
    version = result.get("version_number")
    version_id = result.get("version_id")
    if (result.get("saved") is not True or type(version) is not int or version < 1
            or not isinstance(version_id, str)
            or not version_id.startswith("urn:adsk.")
            or not version_id.endswith(f"?version={version}")):
        raise RuntimeError("Fusion save lacks a completed, matching cloud version_number/version_id")
    return version, version_id


def _clean_previous_views() -> None:
    if VIEW_DIR.exists():
        for p in VIEW_DIR.glob("pcb_bay_*.png"):
            p.unlink()


def _sync_manifest_hashes(save_result: dict) -> None:
    version, version_id = _saved_identity(save_result)
    mp = REPO_ROOT / "Print" / "Orca" / "manifest.json"
    m = json.loads(mp.read_text())
    for entry in m.get("step_by_part", {}).values():
        sp = (mp.parent / entry["file"]).resolve()
        if not sp.is_file():
            raise RuntimeError(f"Missing current STEP input: {sp}")
        entry["sha256"] = hashlib.sha256(sp.read_bytes()).hexdigest()
    if not m.get("source_native_export"):
        raise RuntimeError("Manifest lacks source_native_export")
    f3d_path = (mp.parent / m["source_native_export"]).resolve()
    if not f3d_path.is_file():
        raise RuntimeError(f"Missing exported Fusion archive: {f3d_path}")
    f3d_sha = hashlib.sha256(f3d_path.read_bytes()).hexdigest()
    previous = m.get("fusion_release", {})
    if previous.get("version_number", 0) > version:
        raise RuntimeError("Refusing to replace manifest provenance with an older Fusion version")
    m["fusion_export_sha256"] = f3d_sha
    m["fusion_release"] = {
        "lineage": LINEAGE, "version_number": version, "version_id": version_id,
        "fusion_export_sha256": f3d_sha, "status": "awaiting_user_slicing",
        "reopened": False, "motion_verified": False, "orca_jobs": {},
    }
    m["status"] = "awaiting_user_slicing"
    for group in m.get("groups", []):
        group["release_status"] = "ready_for_orca_step_slicing"
    fp = REPO_ROOT / "CAD" / "fusion_print_map.json"
    f = json.loads(fp.read_text())
    for entry in f.values():
        sp = REPO_ROOT / entry["step_file"]
        if not sp.is_file():
            raise RuntimeError(f"Missing current STEP input: {sp}")
        entry["sha256"] = hashlib.sha256(sp.read_bytes()).hexdigest()
    # Validate/read both documents before changing either. Restore both originals
    # if publication fails, so a map write error cannot leave a half-updated pair.
    originals = {mp: mp.read_bytes(), fp: fp.read_bytes()}
    try:
        mp.write_text(json.dumps(m, indent=2) + "\n")
        fp.write_text(json.dumps(f, indent=2) + "\n")
    except BaseException:
        for target, original in originals.items():
            if target.read_bytes() != original:
                target.write_bytes(original)
        raise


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
        save_result = _call_fusion("save_canonical_doc", {"desc": args.desc})
        _saved_identity(save_result)
        print("[FUSION] Exporting updated base STEPs and local .f3d mirror...")
        _call_fusion("export_updated_steps_and_f3d")
        print("[MANIFEST] Syncing SHA-256 hashes and running tools/check_current.py...")
        _sync_manifest_hashes(save_result)
        subprocess.run([str(PYTHON), str(REPO_ROOT / "tools" / "check_current.py")], cwd=str(REPO_ROOT), check=True)

    print("[DONE] Fresh Fusion bay views:", VIEW_DIR)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
