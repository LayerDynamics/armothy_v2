"""Batch 3 CADTodo remediations:
1. Add internal mounting shelf/boss for ADXL345_0x1D_Upper_Arm.
2. Add printed HV isolation shroud around IEC_C14_Fused_AC_Inlet rear terminals.
3. Add M4 flex-loop strain-relief saddle bosses on J2-J6 housings.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _add_adxl345_mount(root):
    adxl = _find_occ(root, "ADXL345_0x1D")
    host = _find_occ(root, "J3_Roll_Lower_Housing") or _find_occ(root, "Upper_Arm_Tube")
    if adxl is None or host is None:
        return {"status": "skipped", "reason": "ADXL345 or host not found"}
    comp = host.component
    bodies = [b for b in comp.bRepBodies if b.isSolid]
    if not bodies:
        return {"status": "skipped", "reason": "no solid body in host"}
    bb_a = adxl.boundingBox
    cx = 0.5 * (bb_a.minPoint.x + bb_a.maxPoint.x)
    cy = 0.5 * (bb_a.minPoint.y + bb_a.maxPoint.y)
    z0 = bb_a.minPoint.z - 0.3
    z1 = bb_a.minPoint.z

    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = "ADXL345_Mount_Shelf_Sketch"
    p1 = adsk.core.Point3D.create(cx - 1.1, cy - 0.9, 0.0)
    p2 = adsk.core.Point3D.create(cx + 1.1, cy + 0.9, 0.0)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)
    profs = adsk.core.ObjectCollection.create()
    profs.add(sk.profiles.item(0))
    ext_in = comp.features.extrudeFeatures.createInput(
        profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )
    ext_in.participantBodies = [bodies[0]]
    ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
        adsk.core.ValueInput.createByReal(z0)
    )
    ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(max(0.25, z1 - z0)))
    ef = comp.features.extrudeFeatures.add(ext_in)
    ef.name = "ADXL345_Mount_Shelf"
    return {"status": "added", "host": host.name}


def _add_iec_hv_shroud(root):
    iec = _find_occ(root, "IEC_C14")
    plinth = _find_occ(root, "Base_Plinth_and_J1_60T_Housing")
    if iec is None or plinth is None:
        return {"status": "skipped", "reason": "IEC_C14 or plinth not found"}
    comp = plinth.component
    bodies = [b for b in comp.bRepBodies if b.isSolid]
    if not bodies:
        return {"status": "skipped", "reason": "no solid body in plinth"}
    bb = iec.boundingBox
    # Add a 2 mm thick HV isolation baffle wall behind the IEC_C14 rear terminals
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    y_baffle = bb.minPoint.y - 0.3
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = "IEC_C14_HV_Shroud_Sketch"
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        adsk.core.Point3D.create(cx - 1.6, y_baffle - 0.2, 0.0),
        adsk.core.Point3D.create(cx + 1.6, y_baffle, 0.0),
    )
    profs = adsk.core.ObjectCollection.create()
    profs.add(sk.profiles.item(0))
    ext_in = comp.features.extrudeFeatures.createInput(
        profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
    )
    ext_in.participantBodies = [bodies[0]]
    ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
        adsk.core.ValueInput.createByReal(bb.minPoint.z)
    )
    ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(max(1.5, bb.maxPoint.z - bb.minPoint.z)))
    ef = comp.features.extrudeFeatures.add(ext_in)
    ef.name = "IEC_C14_HV_Shroud"
    return {"status": "added", "host": plinth.name}


def _add_flex_loop_saddles(root):
    added = []
    for name in ("J2_Bearing_Cap", "J3_Bearing_Cap", "J4_Bearing_Cap", "J5_Bearing_Cap", "J6_Main_Housing"):
        occ = _find_occ(root, name)
        if occ is None:
            continue
        comp = occ.component
        bodies = [b for b in comp.bRepBodies if b.isSolid]
        if not bodies:
            continue
        b = bodies[0]
        bb = b.boundingBox
        cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
        cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
        cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
        # Add a compact Ø8 mm external flex-loop tie-off boss on +X side
        sk = comp.sketches.add(comp.xYConstructionPlane)
        sk.name = f"{name}_FlexSaddle_Sketch"
        sk.sketchCurves.sketchCircles.addByCenterRadius(
            adsk.core.Point3D.create(bb.maxPoint.x + 0.15, cy, 0.0), 0.40
        )
        profs = adsk.core.ObjectCollection.create()
        profs.add(sk.profiles.item(0))
        ext_in = comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
        )
        ext_in.participantBodies = [b]
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
            adsk.core.ValueInput.createByReal(cz - 0.3)
        )
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.6))
        ef = comp.features.extrudeFeatures.add(ext_in)
        ef.name = f"{name}_FlexSaddle_Boss"
        added.append(name)
    return added


def remediate_cad_todo_batch3(design: adsk.fusion.Design) -> dict:
    root = design.rootComponent
    return {
        "adxl345_mount": _add_adxl345_mount(root),
        "iec_hv_shroud": _add_iec_hv_shroud(root),
        "flex_loop_saddles": _add_flex_loop_saddles(root),
    }
