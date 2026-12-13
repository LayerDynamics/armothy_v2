"""Bounded in-place import of the current H4/OH4 KiCad assemblies into Fusion."""
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def finish(design, params):
    import adsk.fusion
    def occurrence(key):
        found = design.findEntityByToken(params[key])
        if len(found) != 1 or not adsk.fusion.Occurrence.cast(found[0]):
            raise ValueError('Expected one placed occurrence: ' + key)
        return found[0]
    h4, oh4, flange = (occurrence(k) for k in ('h4_token', 'oh4_token', 'flange_token'))
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()
    root = design.rootComponent
    if any(j.name == 'H4_Wrist_PCB_to_J7' for j in root.asBuiltJoints):
        raise ValueError('H4 attachment already exists; inspect before replay')
    joint_input = root.asBuiltJoints.createInput(h4, flange, None)
    joint_input.setAsRigidJointMotion()
    joint = root.asBuiltJoints.add(joint_input)
    joint.name = 'H4_Wrist_PCB_to_J7'
    oh4.isGrounded = True
    occurrence('old_reference_token').isLightBulbOn = False
    return dict(joint=joint.name, valid=joint.isValid,
                overhead_grounded=oh4.isGrounded, old_reference_hidden=True)


def archive(design, params):
    path = ROOT / 'CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d'
    if not design.exportManager.execute(design.exportManager.createFusionArchiveExportOptions(str(path))):
        raise RuntimeError('Fusion archive export failed')
    return dict(path=str(path), bytes=path.stat().st_size,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def audit(design, params):
    import adsk.fusion
    if params.get('recompute') and not design.computeAll():
        raise RuntimeError('Native design recompute failed')
    states = adsk.fusion.FeatureHealthStates
    values = {name: int(getattr(states, name)) for name in (
        'HealthyFeatureHealthState', 'WarningFeatureHealthState', 'ErrorFeatureHealthState',
        'SuppressedFeatureHealthState', 'RolledBackFeatureHealthState', 'UnknownFeatureHealthState')}
    counts = {name: 0 for name in values}
    for item in design.timeline:
        for name, value in values.items():
            if int(item.healthState) == value:
                counts[name] += 1
    return dict(health_enum=values, health_counts=counts,
                timeline_count=design.timeline.count, timeline_marker=design.timeline.markerPosition)


def run(design, params):
    import adsk.core
    import adsk.fusion
    name = params['board']
    if name not in ('H4', 'OH4'):
        raise ValueError('Choose current H4 or OH4')
    manifest = json.loads((ROOT / 'Control/ros2/armothy_bringup/meshes/vision/current_pcbs.json').read_text())
    record = manifest[name]
    for key in ('board', 'step'):
        path = ROOT / record[key]
        if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != record[key + '_sha256']:
            raise ValueError('KiCad and MuJoCo source correspondence changed')
    group = next(o for o in design.rootComponent.occurrences if o.component.name == 'Electronics')
    label = 'Armothy ' + name + ' - current KiCad assembly'
    if any(o.component.name == label for o in group.component.occurrences):
        raise ValueError('Assembly already imported; inspect before replay')
    if name == 'H4':
        # J7 datum in CAD mm (workbench coordinates subtract the 34 mm rails).
        # Match H4_MACRO's 36 mm station and -8 degree ring tilt.
        a = math.radians(-8); c, s = math.cos(a), math.sin(a)
        rotation = [[c, s, 0], [0, 0, -1], [-s, c, 0]]
        target = [0, 15.5-36, 668]
        center = [145, -105, 0]
    else:
        a = math.radians(20); c, s = math.cos(a), math.sin(a)
        rotation = [[1, 0, 0], [0, -c, s], [0, -s, -c]]
        # MuJoCo overhead origin is its 16 mm pupil plane.
        target = [0, -560-16*s, 980-34+16*c]
        center = [136, -92.3, 0]
    translation = [(target[i]-sum(rotation[i][j]*center[j] for j in range(3)))/10 for i in range(3)]
    frame = adsk.core.Matrix3D.create()
    frame.setWithArray([v for i in range(3) for v in (*rotation[i], translation[i])] + [0, 0, 0, 1])
    inverse = group.transform2.copy(); inverse.invert(); frame.transformBy(inverse)
    holder = group.component.occurrences.addNewComponent(frame)
    holder.component.name = label
    holder.component.attributes.add('ArmothyPCB', 'source', json.dumps(record))
    manager = adsk.core.Application.get().importManager
    manager.importToTarget2(manager.createSTEPImportOptions(str(ROOT / record['step'])), holder.component)
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()
    holder = next(o for o in design.rootComponent.allOccurrences
                  if o.component == holder.component)
    bounds = holder.boundingBox
    return dict(name=holder.fullPathName, token=holder.entityToken,
                bounds_mm=[10*x for x in (*bounds.minPoint.asArray(), *bounds.maxPoint.asArray())],
                children=holder.component.occurrences.count, bodies=holder.component.bRepBodies.count,
                step_sha256=record['step_sha256'], board_sha256=record['board_sha256'],
                mounting='simulation placement; physical retention and optics remain unqualified')
