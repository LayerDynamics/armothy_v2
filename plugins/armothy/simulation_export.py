"""Read-only native tessellation in bounded occurrence batches for robot visuals.

Exports surface meshes without requiring volume/physical-property calculations
on imported reference bodies. CAD geometry and document state are never edited.
"""
import json
import hashlib
from pathlib import Path
from policy import diagnostic_path


def export_simulation(args):
    import adsk.core
    import adsk.fusion
    from native import context, items, joint_data, optional

    doc, design, lineage = context(args['lineage'])
    occurrences = {o.fullPathName: o for o in items(design.rootComponent.allOccurrences)}
    selected = args.get('names', [])
    out = Path.home() / '.codex/artifacts/armothy/sim-geometry/native' / args['operation_id']
    out.mkdir(parents=True, exist_ok=False)
    if not selected:
        rows = []
        for path, occ in occurrences.items():
            bodies = [b for b in items(occ.component.bRepBodies) if b.isVisible]
            if not occ.isVisible or not bodies:
                continue
            rows.append({'path': path, 'bodies': [b.name for b in bodies],
                         'matrix_cm': occ.transform2.asArray()})
        joints = []
        for component in items(design.allComponents):
            for collection in ('joints', 'asBuiltJoints'):
                for joint in items(getattr(component, collection)):
                    frame = optional(joint, 'transform')
                    joints.append(dict(joint_data(joint), owner=component.name,
                                       transform_cm=frame.asArray() if frame else None))
        result = {'lineage': lineage, 'version': doc.dataFile.versionNumber,
                  'modified': doc.isModified, 'source_state': args['expected_state'],
                  'units': 'mm', 'occurrences': rows, 'joints': joints}
    else:
        if len(selected) > 8 or len(selected) != len(set(selected)):
            raise ValueError('Export at most eight unique occurrence paths per batch')
        rows = []
        for path in selected:
            occ = occurrences[path]
            if not occ.isVisible:
                raise ValueError('Occurrence is no longer visible: ' + path)
            bodies = []
            for body in items(occ.component.bRepBodies):
                if not body.isVisible:
                    continue
                calculator = body.meshManager.createMeshCalculator()
                calculator.surfaceTolerance = 0.015  # 0.15 mm; native cm
                mesh = calculator.calculate()
                if mesh.triangleCount == 0:
                    raise ValueError('Native tessellation is empty: ' + path + '/' + body.name)
                color = None
                appearance = body.appearance or occ.appearance
                if appearance:
                    for prop in ('opaque_albedo', 'metal_f0', 'generic_diffuse'):
                        value = appearance.appearanceProperties.itemById(prop)
                        if value:
                            c = value.value
                            color = [c.red / 255, c.green / 255, c.blue / 255, 1]
                            break
                bodies.append({'name': body.name, 'rgba': color,
                               'positions_mm': [v * 10 for v in mesh.nodeCoordinatesAsFloat],
                               'indices': list(mesh.nodeIndices)})
            rows.append({'path': path, 'matrix_cm': occ.transform2.asArray(), 'bodies': bodies})
        result = {'source_state': args['expected_state'], 'units': 'mm', 'occurrences': rows}
    target = out / 'geometry.json'
    target.write_text(json.dumps(result, allow_nan=False))
    return {'path': str(target), 'sha256': hashlib.sha256(target.read_bytes()).hexdigest(),
            'occurrence_count': len(rows), 'inventory': not selected,
            'source_state': args['expected_state']}
