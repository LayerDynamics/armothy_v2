"""Check that the Armothy checkout points at one current print and CAD package."""

from __future__ import annotations

import hashlib
import json
from collections import Counter
from pathlib import Path
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[1]
ORCA = ROOT / "Print" / "Orca"
STL = ROOT / "Print" / "STL"
MANIFEST = ORCA / "manifest.json"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_fusion_release(manifest: dict, errors: list[str]) -> None:
    """Require a saved, reopened Fusion version for every released print input.

    This checks the local release chain. Only running the Fusion release script
    can establish that the claimed cloud version was actually reopened.
    """
    release = manifest.get("fusion_release")
    if not isinstance(release, dict):
        errors.append("No verified Fusion release; run the live Fusion release workflow")
        return
    if release.get('status')=='awaiting_user_slicing':
        errors.append('Current native STLs are published; complete print-package qualification awaits user-owned slicing and exact mesh-to-job provenance')
    lineage = "urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw"
    if release.get("lineage") != lineage:
        errors.append("Fusion release lineage is wrong")
    version = release.get("version_id")
    if not isinstance(version, str) or not version.startswith("urn:adsk.") or "?version=" not in version:
        errors.append("Fusion release has no saved cloud version ID")
    if not isinstance(release.get("version_number"), int) or release["version_number"] < 1:
        errors.append("Fusion release has no valid version number")
    if release.get("reopened") is not True or release.get("motion_verified") is not True:
        errors.append("Fusion version was not reopened with J1/J2 motion verified")
    for key in ("joint_signature_sha256", "motion_link_signature_sha256"):
        if not isinstance(release.get(key), str) or len(release[key]) != 64:
            errors.append(f"Fusion release lacks {key}")
    if release.get("fusion_export_sha256") != manifest.get("fusion_export_sha256"):
        errors.append("Fusion release archive differs from current assembly export")
    if release.get("mesh_units") != "mm":
        errors.append("Fusion release STL units must be millimeters")
    parts = release.get("parts")
    if not isinstance(parts, dict):
        errors.append("Fusion release lacks per-mesh body mapping")
        return
    files = {row["file"] for row in manifest["stl_by_part"].values()}
    if set(parts) != files:
        errors.append(f"Fusion body mapping mismatch: missing={sorted(files-set(parts))}, extra={sorted(set(parts)-files)}")
    identities = []
    for file, row in parts.items():
        if not isinstance(row, dict):
            errors.append(f"{file}: invalid Fusion body mapping")
            continue
        if row.get("version_id") != version:
            errors.append(f"{file}: source Fusion version differs from release")
        if not all(isinstance(row.get(k), str) and row[k] for k in ("occurrence", "body", "body_revision_id")):
            errors.append(f"{file}: missing occurrence, body or revision ID")
        identities.append((row.get("occurrence"), row.get("body")))
        expected = {part_row["sha256"] for part_row in manifest["stl_by_part"].values() if part_row["file"] == file}
        if len(expected) != 1 or row.get("mesh_sha256") not in expected:
            errors.append(f"{file}: Fusion mesh hash differs from STL pool")
    if len(set(identities)) != len(identities):
        errors.append("Multiple STL files map to the same Fusion body")
    jobs = release.get("orca_jobs")
    if not isinstance(jobs, dict) or set(jobs) != {g["file"] for g in manifest["groups"]}:
        errors.append("Fusion release does not cover every Orca job")
        return
    for group in manifest["groups"]:
        name = group["file"]
        job = jobs[name]
        if not isinstance(job, dict) or job.get("sha256") != group["sha256"] or job.get("version_id") != version or job.get("sliced") is not True:
            errors.append(f"{name}: Orca job is not tied to this Fusion version")
            continue
        inputs = {manifest["stl_by_part"][part]["file"] for part in group["parts"]}
        if job.get("input_meshes") != {file: parts[file]["mesh_sha256"] for file in inputs if file in parts}:
            errors.append(f"{name}: Orca inputs differ from released Fusion meshes")


def check() -> dict[str, int]:
    errors: list[str] = []
    for obsolete in ("PRINT_STL", "mechanical", "firmware", "design", "resources"):
        if (ROOT / obsolete).exists():
            errors.append(f"Obsolete top-level folder remains: {obsolete}")

    manifest = json.loads(MANIFEST.read_text())
    assembly = (ORCA / manifest["source_native_export"]).resolve()
    if not assembly.is_file():
        errors.append(f"Missing current Fusion assembly export: {assembly}")

    if "step_by_part" in manifest:
        # Current 6-DOF UR Coaxial STEP-based print package schema
        print_map_path = ROOT / "CAD" / "fusion_print_map.json"
        if not print_map_path.is_file():
            errors.append("Missing CAD/fusion_print_map.json")
            print_map = {}
        else:
            print_map = json.loads(print_map_path.read_text())

        step_rows = manifest["step_by_part"]
        file_quantities: Counter[str] = Counter()
        for part, row in step_rows.items():
            path = (ORCA / row["file"]).resolve()
            if not path.is_file():
                errors.append(f"Missing STEP file for {part}: {row['file']}")
            elif digest(path) != row["sha256"]:
                errors.append(f"STEP changed without manifest update: {part}")
            qty = row.get("quantity")
            if not isinstance(qty, int) or qty < 1:
                errors.append(f"{part}: print quantity must be a positive integer")
            else:
                file_quantities[path.name] += qty

        if dict(file_quantities) != manifest.get("print_file_quantities"):
            errors.append("STEP quantities disagree with print_file_quantities in manifest")
        if len(step_rows) != manifest.get("unique_part_files"):
            errors.append("unique_part_files disagrees with step_by_part count")
        if sum(file_quantities.values()) != manifest.get("total_printed_pieces"):
            errors.append("total_printed_pieces disagrees with summed quantities")

        grouped_parts = Counter(part for row in manifest.get("groups", []) for part in row.get("parts", []))
        if grouped_parts != Counter({part: 1 for part in step_rows}):
            errors.append("Plate groups must cover each printable part in step_by_part exactly once")

        if print_map:
            map_files = {Path(row["step_file"]).name: row["sha256"] for row in print_map.values()}
            man_files = {Path(row["file"]).name: row["sha256"] for row in step_rows.values()}
            if map_files != man_files:
                errors.append("CAD/fusion_print_map.json disagrees with Print/Orca/manifest.json")

        if errors:
            raise SystemExit("CURRENT PACKAGE FAILED\n" + "\n".join(errors))
        return {
            "step_files": len(step_rows),
            "print_copies": sum(file_quantities.values()),
            "plate_groups": len(manifest.get("groups", [])),
        }

    # Legacy STL/3MF release-gate schema
    if manifest.get("fusion_data_file_id") != "3ghvB-S8TNO4ylNcq4uktw":
        errors.append("Fusion lineage differs from the current assembly")
    check_fusion_release(manifest, errors)
    if errors:
        raise SystemExit("CURRENT PACKAGE FAILED\n" + "\n".join(errors))
    return {"stl_files": len(manifest.get("stl_by_part", {})), "orca_projects": len(manifest.get("groups", []))}


if __name__ == "__main__":
    print("CURRENT PACKAGE PASSED", json.dumps(check(), sort_keys=True))
