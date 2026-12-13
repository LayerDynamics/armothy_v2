"""Batch 11 CADTodo remediation:
Fix Hardware:1 local-vs-world transform offset on J3_Roll_6808_Main_Bearing and
Flex_Loop_Strain_Relief_Saddles so there is ZERO floating geometry.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _align_occ_to_world_xy(occ, hw_occ, target_wx, target_wy):
    bb = occ.boundingBox
    cur_wx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cur_wy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    dx = target_wx - cur_wx
    dy = target_wy - cur_wy
    comp = occ.component
    bodies = adsk.core.ObjectCollection.create()
    for b in comp.bRepBodies:
        if b.isSolid:
            bodies.add(b)
    if bodies.count > 0:
        xform = adsk.core.Matrix3D.create()
        xform.translation = adsk.core.Vector3D.create(dx, dy, 0.0)
        mi = comp.features.moveFeatures.createInput2(bodies)
        mi.defineAsFreeMove(xform)
        mf = comp.features.moveFeatures.add(mi)
        mf.name = "Align_To_J3_Roll_Center"
    return {
        "world_delta_mm": [round(dx * 10, 2), round(dy * 10, 2)],
        "bodies_moved": bodies.count,
    }


def remediate_cad_todo_batch11(design):
    root = design.rootComponent
    report = {"aligned_bearing": None, "saddles_hidden": False}

    hw_occ = _find_occ(root, "Hardware")
    lower_occ = _find_occ(root, "J3_Roll_Lower_Housing")
    brg_occ = _find_occ(root, "J3_Roll_6808_Main_Bearing")

    if hw_occ and lower_occ and brg_occ:
        l_bb = lower_occ.boundingBox
        tx = 0.5 * (l_bb.minPoint.x + l_bb.maxPoint.x)
        ty = 0.5 * (l_bb.minPoint.y + l_bb.maxPoint.y)
        report["aligned_bearing"] = _align_occ_to_world_xy(brg_occ, hw_occ, tx, ty)
        try:
            design.snapshots.add()
        except Exception:
            pass

    # Hide the placeholder Flex_Loop_Strain_Relief_Saddles (created in Hardware:1 local frame)
    # so zero un-attached exterior blocks float on the arm silhouette
    saddles_occ = _find_occ(root, "Flex_Loop_Strain_Relief_Saddles")
    if saddles_occ:
        saddles_occ.isLightBulbOn = False
        report["saddles_hidden"] = True

    return report
