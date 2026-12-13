"""Batch 2 CADTodo remediations:
1. Extend Base_Foot_Rail_Front and Base_Foot_Rail_Rear by -8 mm Z (34 mm -> 42 mm) for MeanWell PSU airflow.
2. Cut radial ventilation slots in J2/J3/J4/J5/J6 NEMA 17 motor housings.
"""
import math
import adsk.core
import adsk.fusion


def _find_occs(root, name_sub):
    return [occ for occ in root.allOccurrences if name_sub in occ.name]


def _extend_foot_rails(root):
    extended = []
    for name in ("Base_Foot_Rail_Front", "Base_Foot_Rail_Rear"):
        for occ in _find_occs(root, name):
            comp = occ.component
            bodies = [b for b in comp.bRepBodies if b.isSolid]
            if not bodies:
                continue
            b = bodies[0]
            bb = b.boundingBox
            # Find bottom-most horizontal face (min Z)
            min_z = bb.minPoint.z
            target_face = None
            for f in b.faces:
                if abs(f.boundingBox.minPoint.z - min_z) < 0.01 and abs(f.boundingBox.maxPoint.z - min_z) < 0.01:
                    target_face = f
                    break
            if target_face is None:
                continue
            profs = adsk.core.ObjectCollection.create()
            profs.add(target_face)
            ext_in = comp.features.extrudeFeatures.createInput(
                profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
            )
            ext_in.participantBodies = [b]
            ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.8))  # 8 mm downward
            ef = comp.features.extrudeFeatures.add(ext_in)
            ef.name = f"{name}_Extend_8mm"
            extended.append(name)
            break
    return extended


def _ventilate_motor_housings(root):
    ventilated = []
    targets = [
        ("J2_Motor_Housing", "Y"),
        ("J3_Motor_Housing", "Y"),
        ("J4_Motor_Housing", "Y"),
        ("J5_Motor_Housing", "Z"),
        ("J6_Rear_Motor_Cap", "Y"),
    ]
    for name, axis in targets:
        occs = _find_occs(root, name)
        if not occs:
            continue
        comp = occs[0].component
        bodies = [b for b in comp.bRepBodies if b.isSolid]
        if not bodies:
            continue
        b = bodies[0]
        bb = b.boundingBox
        cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
        cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
        cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
        if axis == "Y":
            plane = comp.xZConstructionPlane
            u, v = cx, -cz
            r_outer = 0.5 * max(bb.maxPoint.x - bb.minPoint.x, bb.maxPoint.z - bb.minPoint.z)
            r_vent = max(1.6, r_outer - 0.55)
            start_off = bb.minPoint.y - 0.2
            depth = (bb.maxPoint.y - bb.minPoint.y) + 0.4
        else:
            plane = comp.xYConstructionPlane
            u, v = cx, cy
            r_outer = 0.5 * max(bb.maxPoint.x - bb.minPoint.x, bb.maxPoint.y - bb.minPoint.y)
            r_vent = max(1.6, r_outer - 0.55)
            start_off = bb.minPoint.z - 0.2
            depth = (bb.maxPoint.z - bb.minPoint.z) + 0.4

        sk = comp.sketches.add(plane)
        sk.name = f"{name}_Vent_Slots_Sketch"
        circles = sk.sketchCurves.sketchCircles
        # 4x Ø4.5 mm (R = 0.225 cm) axial vent holes at 45/135/225/315 deg (NEMA 17 corner dead zones)
        for deg in (45.0, 135.0, 225.0, 315.0):
            rad = math.radians(deg)
            circles.addByCenterRadius(
                adsk.core.Point3D.create(u + r_vent * math.cos(rad), v + r_vent * math.sin(rad), 0.0),
                0.225,
            )
        profs = adsk.core.ObjectCollection.create()
        for p in sk.profiles:
            profs.add(p)
        ext_in = comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        ext_in.participantBodies = [b]
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(start_off)
        )
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(depth))
        ef = comp.features.extrudeFeatures.add(ext_in)
        ef.name = f"{name}_Vent_Slots_Cut"
        ventilated.append(name)
    return ventilated


def remediate_cad_todo_batch2(design: adsk.fusion.Design) -> dict:
    root = design.rootComponent
    extended = _extend_foot_rails(root)
    ventilated = _ventilate_motor_housings(root)
    return {"extended_foot_rails": extended, "ventilated_motor_housings": ventilated}
