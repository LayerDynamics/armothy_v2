"""Prepare and publish the current six-joint native STEP print package.

Run prepare, then CAD/fusion_release.py in Fusion. Use install-steps for
user-owned slicing, or slice_current.py and finalize for qualified Orca jobs.
Legacy STL actions remain available only for historical manifests.
Application staging stays under .armothy-runtime/fusion-release.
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
    if receipt.get("lineage") != "urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA":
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
    if (receipt.get('lineage')!='urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'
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


# STEP is the production schema. Legacy entry points remain available for old receipts.
legacy_prepare, legacy_finalize = prepare, finalize


def prepare_steps():
    """Validate export identities, without requiring the exports being requested.

    Published hashes and geometry are checked by install_steps/check_current after
    native export. Requiring them here prevents adding a new printable part.
    """
    manifest = json.loads(MANIFEST.read_text())
    mapping = json.loads(MAPPING.read_text())
    rows = manifest.get('step_by_part')
    if not isinstance(rows, dict) or not rows or not isinstance(mapping, dict):
        raise RuntimeError('Native export requires nonempty STEP rows and a mapping')
    archive = within_repo(MANIFEST.parent / manifest['source_native_export'])
    if archive.suffix != '.f3d':
        raise RuntimeError('Invalid native assembly archive')
    parts = {}
    identities = set()
    archives = {archive.name}
    for row in rows.values():
        if (not isinstance(row, dict) or not isinstance(row.get('file'), str)
                or not row['file'] or type(row.get('quantity')) is not int
                or row['quantity'] <= 0):
            raise RuntimeError('Invalid STEP row or print quantity')
        source = within_repo(MANIFEST.parent / row['file'])
        identity = mapping.get(source.name)
        if (not isinstance(identity, dict)
                or not isinstance(identity.get('step_file'), str)
                or within_repo(ROOT / identity['step_file']) != source):
            raise RuntimeError('Missing or mismatched native mapping: ' + source.name)
        if source.suffix != '.step' or source.name in parts:
            raise RuntimeError('Invalid or duplicate STEP filename: ' + source.name)
        native = (identity.get('occurrence'), identity.get('body'))
        if any(not isinstance(value, str) or not value.strip() for value in native):
            raise RuntimeError('Missing native occurrence/body: ' + source.name)
        if native in identities:
            raise RuntimeError('Duplicate native occurrence/body: ' + source.name)
        identities.add(native)
        for key in ('quantity', 'filament_group'):
            if key in identity and identity[key] != row.get(key):
                raise RuntimeError('Mismatched native mapping ' + key + ': ' + source.name)
        if identity.get('f3d_file') is not None:
            if not isinstance(identity['f3d_file'], str) or not identity['f3d_file']:
                raise RuntimeError('Invalid native archive: ' + source.name)
            native_archive = within_repo(ROOT / identity['f3d_file'])
            if native_archive.suffix != '.f3d' or native_archive.name in archives:
                raise RuntimeError('Invalid or duplicate native archive: ' + source.name)
            archives.add(native_archive.name)
        parts[source.name] = identity
    if set(mapping) != set(parts):
        raise RuntimeError('Native mapping and requested STEP files differ')
    grouped = [part for group in manifest.get('groups', []) for part in group['parts']]
    if len(grouped) != len(rows) or set(grouped) != set(rows):
        raise RuntimeError('Plate groups must cover every STEP part exactly once')
    for key, expected in (('unique_part_files', len(rows)),
                          ('total_printed_pieces', sum(row['quantity'] for row in rows.values()))):
        if key in manifest and manifest[key] != expected:
            raise RuntimeError('Inconsistent manifest ' + key)
    STAGE.mkdir(parents=True, exist_ok=True)
    request = {'mode': 'export', 'schema': 'step', 'parts': parts,
               'archive': archive.name}
    (WORK / 'request.json').write_text(json.dumps(request, indent=2) + '\n')
    print('Prepared native STEP and slicing-mesh export:', len(parts), 'parts')


def install_steps(*, sliced=False):
    """Install a complete native export, rolling back if package validation fails."""
    manifest = json.loads(MANIFEST.read_text())
    mapping = json.loads(MAPPING.read_text())
    receipt = json.loads((STAGE / 'fusion_export_receipt.json').read_text())
    files = {Path(row['file']).name for row in manifest['step_by_part'].values()}
    if (receipt.get('schema') != 'step' or receipt.get('lineage') !=
            'urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'
            or receipt.get('reopened') is not True
            or (sliced and receipt.get('motion_verified') is not True)
            or not isinstance(receipt.get('motion_verified'), bool)
            or set(receipt.get('parts', {})) != files):
        raise RuntimeError('Incomplete native STEP export provenance')
    archive = within_repo(MANIFEST.parent / manifest['source_native_export'])
    if digest(STAGE / archive.name) != receipt['fusion_export_sha256']:
        raise RuntimeError('Staged native archive changed')
    replacements = {archive: STAGE / archive.name}
    for row in manifest['step_by_part'].values():
        target = within_repo(MANIFEST.parent / row['file'])
        part = receipt['parts'][target.name]
        if (part['version_id'] != receipt['version_id'] or
                digest(STAGE / target.name) != part['step_sha256']):
            raise RuntimeError('Staged STEP differs from native receipt: ' + target.name)
        row['sha256'] = part['step_sha256']
        mapping[target.name]['sha256'] = part['step_sha256']
        replacements[target] = STAGE / target.name
        native_archive=mapping[target.name].get('f3d_file')
        if native_archive:
            archive_target=within_repo(ROOT/native_archive)
            if (part.get('f3d_file')!=archive_target.name or
                    digest(STAGE/archive_target.name)!=part.get('f3d_sha256')):
                raise RuntimeError('Staged native part archive differs from receipt: '+target.name)
            replacements[archive_target]=STAGE/archive_target.name
            mapping[target.name]['f3d_sha256']=part['f3d_sha256']
    jobs = json.loads((STAGE / 'orca_slice_receipt.json').read_text()) if sliced else {}
    expected_jobs = set()
    for group in manifest['groups']:
        name = group.get('file', group['plate_group'] + '.3mf')
        if Path(name).name != name or not name.endswith('.3mf'):
            raise RuntimeError('Invalid Orca filename')
        if sliced:
            expected_jobs.add(name)
            job = jobs.get(name, {})
            inputs = {Path(manifest['step_by_part'][part]['file']).name:
                      manifest['step_by_part'][part]['sha256'] for part in group['parts']}
            if (job.get('input_steps') != inputs or job.get('sliced') is not True or
                    job.get('version_number') != receipt['version_number'] or
                    job.get('sha256') != digest(STAGE / name)):
                raise RuntimeError('Orca job lacks current STEP provenance: ' + name)
            group.update(file=name, sha256=job['sha256'],
                         embedded_gcode_plates=job['embedded_gcode_plates'], release_status='sliced_verified')
            replacements[within_repo(MANIFEST.parent / name)] = STAGE / name
        else:
            group['release_status'] = 'ready_for_orca_step_slicing'
    if sliced and set(jobs) != expected_jobs:
        raise RuntimeError('Orca receipt does not cover exactly the current groups')
    status = 'sliced_verified' if sliced else 'awaiting_user_slicing'
    manifest.update(status=status, fusion_export_sha256=receipt['fusion_export_sha256'],
                    fusion_release={**receipt, 'status': status, 'orca_jobs': jobs})
    for target, value in ((MANIFEST, manifest), (MAPPING, mapping)):
        source = STAGE / ('installed-' + target.name)
        source.write_text(json.dumps(value, indent=2) + '\n')
        replacements[target] = source
    backup = diagnostic_path('release-backups/steps-' + str(time.time_ns()))
    backup.mkdir(parents=True)
    existed = {}
    for target in replacements:
        within_repo(target)
        existed[target] = target.exists()
        if target.exists():
            saved = backup / target.relative_to(ROOT)
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(target, saved)
    try:
        for target, source in replacements.items():
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
        check(require_sliced=sliced)
    except BaseException:
        for target in replacements:
            if existed[target]:
                shutil.copy2(backup / target.relative_to(ROOT), target)
            else:
                target.unlink(missing_ok=True)
        raise
    print('Installed', len(files), 'STEP files;', status)


def prepare():
    if 'step_by_part' in json.loads(MANIFEST.read_text()):
        return prepare_steps()
    return legacy_prepare()


def finalize():
    if 'step_by_part' in json.loads(MANIFEST.read_text()):
        return install_steps(sliced=True)
    return legacy_finalize()


if __name__ == "__main__":
    actions={'prepare':prepare,'finalize':finalize,'install-stls':install_stls,'install-steps':install_steps}
    if len(sys.argv)!=2 or sys.argv[1] not in actions:
        raise SystemExit('Usage: python3 tools/release_package.py prepare|finalize|install-steps|install-stls')
    actions[sys.argv[1]]()
