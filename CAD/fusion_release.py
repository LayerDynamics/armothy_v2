"""Run in Fusion Scripts and Add-Ins against the existing Armothy cloud document.

Writes an inventory, or exports the mapped printable bodies and one F3D into
.armothy-runtime/fusion-release/stage. Never creates a document.
Run tools/release_package.py prepare first. STEP requests export native STEP
plus Fusion-generated STL slicing intermediates; install with install-steps.
"""

import hashlib
import itertools
import json
import time
import traceback
import sys
from pathlib import Path

import adsk
import adsk.core as core
import adsk.fusion as fusion


LINEAGE = "urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA"
ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "plugins/armothy"))
from policy import configure_native_environment, within_repo
configure_native_environment()
STAGE = within_repo(ROOT / ".armothy-runtime/fusion-release/stage")
REQUEST = STAGE.parent / "request.json"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def signature(rows):
    return hashlib.sha256(json.dumps(rows, sort_keys=True).encode()).hexdigest()


def links(root):
    components = [root]
    for occurrence in root.allOccurrences:
        component = occurrence.component
        if not any(component==old for old in components):
            components.append(component)
    return sorted((link.name, link.jointOne.name, link.jointTwo.name,
                   link.valueOne.expression, link.valueTwo.expression,
                   link.isReversed, link.isSuppressed)
                  for component in components for link in component.motionLinks)


def joints(root):
    return sorted((j.name, int(j.jointMotion.jointType),
                   j.occurrenceOne.fullPathName, j.occurrenceTwo.fullPathName)
                  for j in root.allAsBuiltJoints)


def axes(root):
    result = []
    for name in ("J1 Base Yaw (6 to 1)", "J2 Shoulder Pitch (36 to 1)"):
        hits = [j for j in root.allAsBuiltJoints if j.name == name]
        if len(hits) != 1 or not hits[0].jointMotion.objectType.endswith("RevoluteJointMotion"):
            raise RuntimeError("Missing unique revolute joint: " + name)
        result.append(hits[0])
    return result


def inventory(root):
    rows = []
    for occurrence in root.allOccurrences:
        for body in occurrence.bRepBodies:
            if body.isSolid:
                rows.append({"occurrence": occurrence.fullPathName,
                             "component": occurrence.component.name,
                             "body": body.name, "body_revision_id": body.revisionId})
    return sorted(rows, key=lambda row: (row["occurrence"], row["body"]))


def equivalent_placement(one,two,diagnostics=None):
    """Prove shared print geometry by native solid intersection after placement.

    The current duplicate keys are orthogonal parts. Search only the 24 proper
    axis rotations and bounds-center translation; refuse other/noncongruent geometry.
    """
    tolerance=1e-5  # mm³, numerical native-kernel comparison, not a fit allowance
    report=diagnostics if diagnostics is not None else {}
    report.update(one_volume_mm3=one.volume*1000,two_volume_mm3=two.volume*1000,
        volume_difference_mm3=abs(one.volume-two.volume)*1000,tolerance_mm3=tolerance)
    if abs(one.volume-two.volume)*1000>tolerance:
        report['reason']='Native source volumes differ';return None
    manager=fusion.TemporaryBRepManager.get()
    a=manager.copy(one);b=manager.copy(two)
    def center(body):
        box=body.boundingBox
        return [(lo+hi)/2 for lo,hi in zip(box.minPoint.asArray(),box.maxPoint.asArray())]
    ca=center(a);cb=center(b)
    report.update(one_bounds_center_cm=ca,two_bounds_center_cm=cb,
        temporary_physical_centers_cm=[list(a.physicalProperties.centerOfMass.asArray()),list(b.physicalProperties.centerOfMass.asArray())])
    for order in itertools.permutations(range(3)):
        for signs in itertools.product((-1,1),repeat=3):
            rows=[[float(signs[i]) if j==order[i] else 0.0 for j in range(3)] for i in range(3)]
            determinant=(rows[0][0]*(rows[1][1]*rows[2][2]-rows[1][2]*rows[2][1])
                         -rows[0][1]*(rows[1][0]*rows[2][2]-rows[1][2]*rows[2][0])
                         +rows[0][2]*(rows[1][0]*rows[2][1]-rows[1][1]*rows[2][0]))
            if determinant<.5:continue
            values=[rows[i][j] if j<3 else ca[i]-sum(rows[i][k]*cb[k] for k in range(3))
                    for i in range(3) for j in range(4)]+[0,0,0,1]
            transform=core.Matrix3D.create();transform.setWithArray(values)
            placed=manager.copy(b)
            if not manager.transform(placed,transform):raise RuntimeError('Shared-body placement transform failed')
            intersection=manager.copy(a)
            if not manager.booleanOperation(intersection,placed,fusion.BooleanTypes.IntersectionBooleanType):continue
            common=intersection.volume*1000 if intersection and intersection.isValid else 0
            error=max(abs(one.volume*1000-common),abs(two.volume*1000-common))
            if error<report.get('minimum_unmatched_volume_mm3',float('inf')):
                report.update(minimum_unmatched_volume_mm3=error,best_transform_cm=values)
            if error<=tolerance:return {'transform_cm':values,'maximum_unmatched_volume_mm3':error,
                'tolerance_mm3':tolerance,'method':'Native solid intersection after proper orthogonal rotation and bounds-center placement'}
    report['reason']='No congruent placement among the 24 proper orthogonal rotations'
    return None


def run(context,motion_evidence=None):
    STAGE.mkdir(parents=True, exist_ok=True)
    result_path = STAGE.parent / "fusion_result.json"
    try:
        app = core.Application.get()
        doc = app.activeDocument
        if not doc or not doc.dataFile or doc.dataFile.id != LINEAGE or not doc.isSaved:
            raise RuntimeError("Open the saved, unchanged Armothy cloud document")
        if doc.name != "Armothy - UR Coaxial 6-DOF All-Internal Complete-Fork":
            raise RuntimeError("Wrong Fusion document name")
        if motion_evidence is None:
            # The Scripts/Add-Ins entry uses the same bounded preview/cancel
            # workflow as MCP. Driving outside a native command does not retain
            # transient Drive Joints coordinates in this Fusion release.
            already_loaded='native' in sys.modules
            if not already_loaded:adsk.autoTerminate(False)
            import native,uuid
            design=fusion.Design.cast(app.activeProduct)
            request=json.loads(REQUEST.read_text()) if REQUEST.is_file() else {'mode':'inventory'}
            operation='release_'+uuid.uuid4().hex
            native.dispatch('fusion_export_print_package',{'lineage':LINEAGE,
                'expected_state':native.digest(native.snapshot(design)),
                'operation_id':operation,'mode':request['mode']})
            result_path.write_text(json.dumps({'state':'queued','operation_id':operation}))
            return
        data_file = doc.dataFile
        deadline = time.monotonic() + 90
        while not data_file.isComplete and time.monotonic() < deadline:
            adsk.doEvents()
            time.sleep(0.25)
        if not data_file.isComplete:
            raise RuntimeError("Fusion cloud save is incomplete")
        before = fusion.Design.cast(app.activeProduct).rootComponent
        before_joints, before_links = joints(before), links(before)
        axes(before)
        skipped_motion = bool(motion_evidence.get('skipped_suppressed_joints'))
        if not skipped_motion and (not before_links or all(row[-1] for row in before_links)):
            raise RuntimeError("Assembly motion links are missing")
        version = data_file.latestVersion
        if data_file.versionId != version.versionId:
            raise RuntimeError("Active Fusion document is older than the latest saved version")
        version_id = version.versionId
        version_number = version.versionNumber
        doc.close(False)
        reopened = app.documents.open(version, True)
        if not reopened or not reopened.dataFile or reopened.dataFile.id != LINEAGE:
            raise RuntimeError("Reopened wrong Fusion document")
        if reopened.dataFile.versionId != version_id or not reopened.isSaved:
            raise RuntimeError("Reopened version differs from saved cloud version")
        design = fusion.Design.cast(app.activeProduct)
        root = design.rootComponent
        if joints(root) != before_joints or links(root) != before_links:
            raise RuntimeError("Saved joint graph or assembly motion links changed")
        import native
        if skipped_motion:
            motion_verified = False
            motion_observations = motion_evidence
        else:
            if (motion_evidence.get('motion_failures') or motion_evidence.get('restored') is not True
                    or motion_evidence.get('sample_count')!=4
                    or motion_evidence.get('source',{}).get('version')!=version_number
                    or motion_evidence['source'].get('lineage')!=LINEAGE
                    or motion_evidence['source'].get('state')!=native.digest(native.snapshot(design))):
                raise RuntimeError('Native preview motion evidence does not match the reopened saved source')
            samples_path=Path(motion_evidence['samples_path']);raw=samples_path.read_bytes()
            if hashlib.sha256(raw).hexdigest()!=motion_evidence['samples_sha256']:raise RuntimeError('Native probe evidence changed')
            samples=json.loads(raw)['samples']
            if not all(samples[i]['moved_occurrences'] for i in (1,2)):
                raise RuntimeError('Native release probe did not move both output assemblies')
            motion_verified = True
            motion_observations=motion_evidence
        base = {"lineage": LINEAGE, "version_id": version_id,
                "version_number": version_number, "reopened": True,
                "motion_verified": motion_verified,
                "motion_observations":motion_observations,
                "joint_signature_sha256": signature(before_joints),
                "motion_link_signature_sha256": signature(before_links)}
        (STAGE.parent / "fusion_inventory.json").write_text(json.dumps(
            {**base, "bodies": inventory(root)}, indent=2))
        request = json.loads(REQUEST.read_text()) if REQUEST.is_file() else {"mode": "inventory"}
        if request.get("mode") == "inventory":
            result_path.write_text(json.dumps({"state": "inventory", **base}, indent=2))
            return
        if request.get("mode") != "export":
            raise RuntimeError("Unknown release request mode")
        mapping = request["parts"]
        if not isinstance(mapping, dict) or not mapping:
            raise RuntimeError("No approved printable-body map")
        occurrences = {occ.fullPathName: occ for occ in root.allOccurrences}
        parts = {}
        progress_path=STAGE.parent/'fusion_progress.json'
        progress_path.write_text(json.dumps({'version_id':version_id,'completed':0,'total':len(mapping)}))
        archive = STAGE / request.get("archive", "Armothy.f3d")
        if archive.parent != STAGE or archive.suffix != ".f3d":
            raise RuntimeError("Invalid archive filename")
        if not design.exportManager.execute(design.exportManager.createFusionArchiveExportOptions(str(archive))):
            raise RuntimeError("Fusion archive export failed")
        archive_sha = sha(archive)
        tmp_mgr = fusion.TemporaryBRepManager.get()
        for filename, identity in mapping.items():
            is_step = request.get("schema") == "step"
            if Path(filename).name != filename or not filename.endswith(".step" if is_step else ".stl"):
                raise RuntimeError("Invalid printable filename: " + filename)
            occurrence = occurrences.get(identity["occurrence"])
            if occurrence is None:
                raise RuntimeError("Mapped occurrence missing: " + filename)
            bodies = [body for body in occurrence.bRepBodies if body.name == identity["body"] and body.isSolid]
            if len(bodies) != 1:
                raise RuntimeError("Mapped solid body is not unique: " + filename)
            body = bodies[0]
            equivalences=[]
            for equivalent in identity.get('equivalent_instances',[]):
                other_occurrence=occurrences.get(equivalent['occurrence'])
                candidates=[] if other_occurrence is None else [b for b in other_occurrence.bRepBodies
                    if b.name==equivalent['body'] and b.isSolid]
                if len(candidates)!=1:raise RuntimeError('Shared-mesh source is not unique: '+filename)
                proof=equivalent_placement(body,candidates[0])
                if proof is None:raise RuntimeError('Shared STL sources are not geometrically congruent: '+filename+' / '+equivalent['occurrence'])
                equivalences.append(dict(equivalent,proof=proof))
            path = STAGE / filename
            tmp_occ = None
            export_comp = None
            try:
                if is_step:
                    native = body.nativeObject or body
                    component = native.parentComponent
                    if component.bRepBodies.count == 1:
                        export_comp = component
                    else:
                        # Isolate the single active solid body into a clean temporary
                        # unjointed component so hidden legacy bodies are excluded.
                        tmp_occ = root.occurrences.addNewComponent(core.Matrix3D.create())
                        export_comp = tmp_occ.component
                        export_comp.name = Path(filename).stem
                        bf = export_comp.features.baseFeatures.add()
                        bf.startEdit()
                        export_comp.bRepBodies.add(tmp_mgr.copy(native), bf)
                        bf.finishEdit()
                    step_options = design.exportManager.createSTEPExportOptions(str(path), export_comp)
                    if not design.exportManager.execute(step_options):
                        raise RuntimeError('Native STEP export failed: ' + filename)
                    path = STAGE / (Path(filename).stem + '.stl')
                options = design.exportManager.createSTLExportOptions(body, str(path))
                options.isBinaryFormat = True
                options.unitType = fusion.DistanceUnits.MillimeterDistanceUnits
                options.meshRefinement = fusion.MeshRefinementSettings.MeshRefinementHigh
                options.sendToPrintUtility = False
                if not design.exportManager.execute(options):
                    raise RuntimeError("Fusion STL export failed: " + filename)
                parts[filename] = {"version_id": version_id,
                                   "occurrence": occurrence.fullPathName,
                                   "body": body.name,
                                   "body_revision_id": body.revisionId,
                                   "equivalent_instances":equivalences,
                                   "mesh_sha256": sha(path)}
                if is_step:
                    parts[filename].update(step_sha256=sha(STAGE / filename), mesh_file=path.name)
                    if identity.get('f3d_file'):
                        part_archive=STAGE/Path(identity['f3d_file']).name
                        if part_archive.suffix!='.f3d':
                            raise RuntimeError('Invalid mapped part archive: '+filename)
                        archive_options=design.exportManager.createFusionArchiveExportOptions(str(part_archive),export_comp)
                        if not design.exportManager.execute(archive_options):
                            raise RuntimeError('Native part archive export failed: '+filename)
                        parts[filename].update(f3d_file=part_archive.name,f3d_sha256=sha(part_archive))
            finally:
                if tmp_occ is not None:
                    tmp_occ.deleteMe()
            progress_path.write_text(json.dumps({'version_id':version_id,'completed':len(parts),'total':len(mapping),'latest':filename}))
        result = {**base, "schema": request.get("schema", "stl"), "mesh_units": "mm", "fusion_export_sha256": archive_sha, "parts": parts}
        (STAGE / "fusion_export_receipt.json").write_text(json.dumps(result, indent=2))
        if reopened.isModified:
            reopened.close(False)
            app.documents.open(version, True)
        result_path.write_text(json.dumps({"state": "exported", **base, "parts": len(parts)}, indent=2))
    except Exception:
        result_path.write_text(json.dumps({"state": "failed", "error": traceback.format_exc()}, indent=2))
        raise
