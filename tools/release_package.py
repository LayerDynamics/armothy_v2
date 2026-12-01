"""Prepare and install a Fusion-derived Armothy print package.

Run ``prepare`` before CAD/fusion_release.py in Fusion. Re-slice every Orca
job from staged Fusion STLs, then run ``finalize``. When the user owns slicing,
``install-stls`` publishes only native inputs and marks sliced jobs as pending.
Application staging stays under .armothy-runtime/fusion-release; STL-only
publication backups follow the host evidence policy.
"""

import hashlib
import json
import shutil
import sys
import time
from pathlib import Path

sys.dont_write_bytecode = True
from check_current import check


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "plugins/armothy"))
from policy import configure_environment, within_repo, diagnostic_path
configure_environment()
WORK = within_repo(ROOT / ".armothy-runtime/fusion-release")
STAGE = WORK / "stage"
MANIFEST = ROOT / "Print/Orca/manifest.json"
MAPPING = ROOT / "CAD/fusion_print_map.json"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def expected_files(manifest):
    files = {row["file"] for row in manifest["stl_by_part"].values()}
    if any(Path(name).name != name or not name.endswith('.stl') for name in files):
        raise RuntimeError('Invalid printable filename in manifest')
    return files


def prepare():
    manifest = json.loads(MANIFEST.read_text())
    mapping = json.loads(MAPPING.read_text())
    files = expected_files(manifest)
    if set(mapping) != files:
        raise RuntimeError(f"Printable-body map mismatch: missing={sorted(files-set(mapping))}, extra={sorted(set(mapping)-files)}")
    identities = set()
    for name, row in mapping.items():
        if not isinstance(row, dict) or not all(isinstance(row.get(k), str) and row[k] for k in ("occurrence", "body")):
            raise RuntimeError("Invalid Fusion mapping: " + name)
        identity = (row["occurrence"], row["body"])
        if identity in identities:
            raise RuntimeError("Duplicate Fusion body mapping: " + name)
        identities.add(identity)
    STAGE.mkdir(parents=True, exist_ok=True)
    (WORK / "request.json").write_text(json.dumps({"mode": "export", "parts": mapping}, indent=2))
    print("Prepared Fusion export request for", len(files), "current STLs at", WORK / "request.json")


def finalize():
    manifest = json.loads(MANIFEST.read_text())
    receipt_path = STAGE / "fusion_export_receipt.json"
    receipt = json.loads(receipt_path.read_text())
    files = expected_files(manifest)
    if receipt.get("lineage") != "urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw":
        raise RuntimeError("Wrong Fusion lineage")
    if receipt.get("reopened") is not True or receipt.get("motion_verified") is not True:
        raise RuntimeError("Missing saved-reopen or J1/J2 motion proof")
    if set(receipt.get("parts", {})) != files:
        raise RuntimeError("Fusion receipt does not cover all current STLs")
    archive = STAGE / "Armothy.f3d"
    if digest(archive) != receipt["fusion_export_sha256"]:
        raise RuntimeError("Staged Fusion archive hash differs from receipt")
    version = receipt["version_id"]
    for name in files:
        row = receipt["parts"][name]
        if row["version_id"] != version or digest(STAGE / name) != row["mesh_sha256"]:
            raise RuntimeError("Fusion mesh differs from receipt: " + name)
    for row in manifest["stl_by_part"].values():
        row["sha256"] = receipt["parts"][row["file"]]["mesh_sha256"]
    slice_receipt = json.loads((STAGE / "orca_slice_receipt.json").read_text())
    if set(slice_receipt) != {group["file"] for group in manifest["groups"]}:
        raise RuntimeError("Orca slice receipt does not cover every current job")
    jobs = {}
    for group in manifest["groups"]:
        name = group["file"]
        if Path(name).name != name or not name.endswith('.3mf'):
            raise RuntimeError('Invalid Orca filename in manifest')
        path = STAGE / name
        if not path.is_file():
            raise RuntimeError("Missing re-sliced Orca job: " + name)
        group["sha256"] = digest(path)
        inputs = {manifest["stl_by_part"][part]["file"] for part in group["parts"]}
        job = slice_receipt[name]
        if (job.get("sha256") != group["sha256"] or job.get("version_id") != version
                or job.get("sliced") is not True
                or job.get("input_meshes") != {file: receipt["parts"][file]["mesh_sha256"] for file in inputs}):
            raise RuntimeError("Staged Orca job lacks exact Fusion mesh input proof: " + name)
        group["embedded_gcode_plates"] = job["embedded_gcode_plates"]
        for stale in ("slice_weight_g", "slice_support_g", "brim_sections", "release_status"):
            group.pop(stale, None)
        jobs[name] = job
    manifest["package_physical_plates"] = sum(group["embedded_gcode_plates"] for group in manifest["groups"])
    for stale in ("estimated_filament_g", "estimated_support_g", "source_overrides"):
        manifest.pop(stale, None)
    manifest["source_overrides"] = {}
    manifest["source_note"] = "Current printable meshes were exported from the recorded reopened Fusion cloud version."
    manifest["fusion_export_sha256"] = receipt["fusion_export_sha256"]
    manifest["fusion_release"] = {**receipt, "orca_jobs": jobs}
    new_manifest = STAGE / "manifest.json"
    new_manifest.write_text(json.dumps(manifest, indent=2) + "\n")
    replacements = {ROOT / "CAD/Armothy.f3d": archive,
                    MANIFEST: new_manifest}
    replacements.update({ROOT / "Print/STL" / name: STAGE / name for name in files})
    replacements.update({ROOT / "Print/Orca" / name: STAGE / name for name in jobs})
    backup = WORK / "rollback" / (str(int(time.time())) + "-" + hashlib.sha256(version.encode()).hexdigest()[:10])
    backup.mkdir(parents=True, exist_ok=True)
    for target in replacements:
        within_repo(target)
        if not target.is_file():
            raise RuntimeError("Current package file missing before replacement: " + str(target))
        relative = target.relative_to(ROOT)
        dest = backup / relative
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(target, dest)
    try:
        for target, source in replacements.items():
            shutil.copy2(source, target)
        check()
    except BaseException:
        for target in replacements:
            shutil.copy2(backup / target.relative_to(ROOT), target)
        raise
    print("Installed and checked Fusion package:", version, len(files), "STLs,", len(jobs), "Orca jobs")


def install_stls():
    """Publish native inputs when the user explicitly takes ownership of slicing.

    This is an intermediate manufacturing state, not a completed print release.
    Existing Orca files are retained and explicitly marked as awaiting slicing.
    The complete-package checker continues to require their new provenance.
    """
    manifest=json.loads(MANIFEST.read_text())
    receipt=json.loads((STAGE/'fusion_export_receipt.json').read_text())
    files=expected_files(manifest)
    if (receipt.get('lineage')!='urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw'
            or receipt.get('reopened') is not True or receipt.get('motion_verified') is not True
            or receipt.get('mesh_units')!='mm' or set(receipt.get('parts',{}))!=files):
        raise RuntimeError('Incomplete native STL export provenance')
    for name in files:
        part=receipt['parts'][name]
        if part['version_id']!=receipt['version_id'] or digest(STAGE/name)!=part['mesh_sha256']:
            raise RuntimeError('Staged native mesh changed: '+name)
    archive=STAGE/'Armothy.f3d'
    if digest(archive)!=receipt['fusion_export_sha256']:raise RuntimeError('Staged native archive changed')
    orca_hashes={group['file']:digest(ROOT/'Print/Orca'/group['file']) for group in manifest['groups']}
    for row in manifest['stl_by_part'].values():row['sha256']=receipt['parts'][row['file']]['mesh_sha256']
    for group in manifest['groups']:
        group['release_status']='awaiting user slicing from the current native STLs; retained Orca job is not qualified for this version'
        for key in ('slice_weight_g','slice_support_g','brim_sections'):group.pop(key,None)
    for key in ('estimated_filament_g','estimated_support_g'):manifest.pop(key,None)
    manifest['package_physical_plates']=sum(group['embedded_gcode_plates'] for group in manifest['groups'])
    manifest.update(source_overrides={},source_note='Native STLs are current. User requested manual slicing; retained Orca jobs await replacement and verification.',
        fusion_export_sha256=receipt['fusion_export_sha256'],
        fusion_release={**receipt,'orca_jobs':{},'status':'awaiting_user_slicing'})
    new_manifest=STAGE/'manifest-stls.json';new_manifest.write_text(json.dumps(manifest,indent=2)+'\n')
    replacements={ROOT/'CAD/Armothy.f3d':archive,MANIFEST:new_manifest,
        **{ROOT/'Print/STL'/name:STAGE/name for name in files}}
    backup=diagnostic_path('release-backups/stls-'+str(time.time_ns()));backup.mkdir(parents=True)
    for target in replacements:
        within_repo(target)
        if not target.is_file():raise RuntimeError('Missing current product file: '+str(target))
        saved=backup/target.relative_to(ROOT);saved.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(target,saved)
    try:
        for target,source in replacements.items():
            shutil.copy2(source,target)
            if digest(target)!=digest(source):raise RuntimeError('Installed product hash differs: '+str(target))
        if any(digest(ROOT/'Print/Orca'/name)!=expected for name,expected in orca_hashes.items()):
            raise RuntimeError('Existing Orca file changed during STL publication')
    except BaseException:
        for target in replacements:shutil.copy2(backup/target.relative_to(ROOT),target)
        raise
    print('Installed',len(files),'native STLs and CAD/Armothy.f3d from',receipt['version_id'],
        '\nOrca files unchanged; complete print release awaits user slicing. Backup:',backup)


if __name__ == "__main__":
    actions={'prepare':prepare,'finalize':finalize,'install-stls':install_stls}
    if len(sys.argv)!=2 or sys.argv[1] not in actions:
        raise SystemExit('Usage: python3 tools/release_package.py prepare|finalize|install-stls')
    actions[sys.argv[1]]()
