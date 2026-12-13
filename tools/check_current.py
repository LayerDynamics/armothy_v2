"""Check that the Armothy checkout points at one current print and CAD package."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
from collections import Counter
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ORCA = ROOT / "Print" / "Orca"
STL = ROOT / "Print" / "STL"
MANIFEST = ORCA / "manifest.json"
CANONICAL_LINEAGE = "urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA"
_SHA256_RE = re.compile(r"^[0-9a-f]{64}$")


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _is_sha256(value: object) -> bool:
    return isinstance(value, str) and bool(_SHA256_RE.match(value))


def _is_positive_int(value: object) -> bool:
    return type(value) is int and value >= 1


def check_fusion_release(manifest: dict, errors: list[str]) -> None:
    """Require a saved, reopened Fusion version for every released print input.

    This checks the local release chain. Only running the Fusion release script
    can establish that the claimed cloud version was actually reopened.
    """
    release = manifest.get("fusion_release")
    if not isinstance(release, dict):
        errors.append("No verified Fusion release; run the live Fusion release workflow")
        return
    if release.get("status") == "awaiting_user_slicing":
        errors.append(
            "Current native STLs are published; complete print-package qualification awaits "
            "user-owned slicing and exact mesh-to-job provenance"
        )
    if release.get("lineage") != CANONICAL_LINEAGE:
        errors.append("Fusion release lineage is wrong")
    version = release.get("version_id")
    if not isinstance(version, str) or not version.startswith("urn:adsk.") or "?version=" not in version:
        errors.append("Fusion release has no saved cloud version ID")
    if not _is_positive_int(release.get("version_number")):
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
        errors.append(
            f"Fusion body mapping mismatch: missing={sorted(files - set(parts))}, "
            f"extra={sorted(set(parts) - files)}"
        )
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
        if (
            not isinstance(job, dict)
            or job.get("sha256") != group["sha256"]
            or job.get("version_id") != version
            or job.get("sliced") is not True
        ):
            errors.append(f"{name}: Orca job is not tied to this Fusion version")
            continue
        inputs = {manifest["stl_by_part"][part]["file"] for part in group["parts"]}
        if job.get("input_meshes") != {file: parts[file]["mesh_sha256"] for file in inputs if file in parts}:
            errors.append(f"{name}: Orca inputs differ from released Fusion meshes")


def check_step_fusion_release(
    manifest: dict,
    assembly: Path,
    orca_dir: Path,
    errors: list[str],
    *,
    require_sliced: bool = False,
) -> dict[str, object]:
    """Verify Fusion provenance, .f3d SHA-256, cloud version, and slicing status for STEP packages."""
    f3d_sha_manifest = manifest.get("fusion_export_sha256")
    if not _is_sha256(f3d_sha_manifest):
        errors.append("STEP manifest lacks valid 64-hex fusion_export_sha256")
    elif assembly.is_file():
        actual_sha = digest(assembly)
        if actual_sha != f3d_sha_manifest:
            errors.append(
                f"Fusion .f3d archive changed without manifest update "
                f"(expected {f3d_sha_manifest[:12]}, got {actual_sha[:12]})"
            )

    release = manifest.get("fusion_release")
    if not isinstance(release, dict):
        errors.append("STEP manifest lacks fusion_release provenance block")
        return {"slicing_status": "missing_release", "fusion_version": None, "orca_3mf_files": 0}

    if release.get("lineage") != CANONICAL_LINEAGE:
        errors.append(f"STEP fusion_release lineage is wrong (expected {CANONICAL_LINEAGE})")

    version_number = release.get("version_number")
    if not _is_positive_int(version_number):
        errors.append("STEP fusion_release lacks valid positive integer version_number")

    if "version_id" in release and release["version_id"] is not None:
        vid = release["version_id"]
        if not isinstance(vid, str) or not vid.startswith("urn:adsk.") or "?version=" not in vid:
            errors.append("STEP fusion_release version_id is malformed")

    if release.get("fusion_export_sha256") != f3d_sha_manifest:
        errors.append("STEP fusion_release.fusion_export_sha256 differs from manifest fusion_export_sha256")

    for flag in ("reopened", "motion_verified"):
        if flag in release and not isinstance(release[flag], bool):
            errors.append(f"STEP fusion_release.{flag} must be boolean when present")

    orca_3mfs = sorted(p.name for p in orca_dir.glob("*.3mf")) if orca_dir.is_dir() else []
    release_status = release.get("status")

    if not orca_3mfs:
        if release_status != "awaiting_user_slicing":
            errors.append(
                "No .3mf plates exist in Print/Orca/; fusion_release.status must be 'awaiting_user_slicing'"
            )
        if require_sliced:
            errors.append(
                "STEP print package is awaiting_user_slicing; no qualified .3mf plates exist in Print/Orca/"
            )
        return {
            "slicing_status": "awaiting_user_slicing",
            "fusion_version": version_number,
            "orca_3mf_files": 0,
        }

    if release_status == "awaiting_user_slicing":
        if require_sliced:
            errors.append(
                "STEP print package is still marked awaiting_user_slicing; .3mf plates are not yet qualified"
            )
        return {
            "slicing_status": "awaiting_user_slicing",
            "fusion_version": version_number,
            "orca_3mf_files": len(orca_3mfs),
        }

    # Full sliced STEP -> 3MF release qualification
    if release.get("reopened") is not True or release.get("motion_verified") is not True:
        errors.append("Qualified STEP release requires fusion_release.reopened=true and motion_verified=true")

    jobs = release.get("orca_jobs")
    step_rows = manifest.get("step_by_part", {})
    groups = manifest.get("groups", [])
    expected_job_files = {g.get("file") for g in groups}
    if not all(isinstance(name, str) and name.endswith(".3mf") for name in expected_job_files):
        errors.append("Qualified STEP release requires every plate group to specify a .3mf file")
    elif not isinstance(jobs, dict) or set(jobs) != expected_job_files:
        errors.append("STEP fusion_release.orca_jobs does not cover every plate group .3mf file")
    else:
        for group in groups:
            name = group["file"]
            job = jobs[name]
            plate_path = orca_dir / name
            if not plate_path.is_file():
                errors.append(f"Missing Orca .3mf plate: {name}")
                continue
            plate_sha = digest(plate_path)
            if group.get("sha256") != plate_sha:
                errors.append(f"{name}: Orca .3mf changed without manifest update")
            if (
                not isinstance(job, dict)
                or job.get("sha256") != plate_sha
                or job.get("version_number") != version_number
                or job.get("sliced") is not True
            ):
                errors.append(f"{name}: Orca job provenance is not tied to Fusion v{version_number}")
                continue
            expected_inputs = {
                Path(step_rows[part]["file"]).name: step_rows[part]["sha256"]
                for part in group.get("parts", [])
                if part in step_rows
            }
            if job.get("input_steps") != expected_inputs:
                errors.append(f"{name}: Orca job input_steps differ from released STEP hashes")

    return {
        "slicing_status": "sliced_verified",
        "fusion_version": version_number,
        "orca_3mf_files": len(orca_3mfs),
    }


def check(*, require_sliced: bool = False) -> dict[str, object]:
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
            if not _is_positive_int(qty):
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

        release_meta = check_step_fusion_release(
            manifest, assembly, ORCA, errors, require_sliced=require_sliced
        )

        if errors:
            raise SystemExit("CURRENT PACKAGE FAILED\n" + "\n".join(errors))
        return {
            "step_files": len(step_rows),
            "print_copies": sum(file_quantities.values()),
            "plate_groups": len(manifest.get("groups", [])),
            "fusion_version": release_meta["fusion_version"],
            "slicing_status": release_meta["slicing_status"],
            "orca_3mf_files": release_meta["orca_3mf_files"],
        }

    # Legacy STL/3MF release-gate schema
    if manifest.get("fusion_data_file_id") != "tXvFzZ6FQ9S5XOHQdrGMWA":
        errors.append("Fusion lineage differs from the current assembly")
    check_fusion_release(manifest, errors)
    if errors:
        raise SystemExit("CURRENT PACKAGE FAILED\n" + "\n".join(errors))
    return {"stl_files": len(manifest.get("stl_by_part", {})), "orca_projects": len(manifest.get("groups", []))}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Verify Armothy CAD and print package integrity")
    ap.add_argument(
        "--strict-release",
        action="store_true",
        help="Fail if STEP package is still awaiting_user_slicing (no qualified .3mf plates)",
    )
    args = ap.parse_args()
    print("CURRENT PACKAGE PASSED", json.dumps(check(require_sliced=args.strict_release), sort_keys=True))
