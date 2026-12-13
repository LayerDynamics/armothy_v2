"""Batch 4 CADTodo remediations:
1. Cut A4988 top-deck cooling vent above A1-A6 driver bay in Base_Plinth_and_J1_60T_Housing.
2. Verify J6_Main_Housing solid body bounds.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _add_a4988_top_vent(root):
    plinth = _find_occ(root, "Base_Plinth_and_J1_60T_Housing")
    if plinth is None:
        return {"status": "skipped", "reason": "plinth not found"}
    comp = plinth.component
    bodies = [b for b in comp.bRepBodies if b.isSolid]
    if not bodies:
        return {"status": "skipped", "reason": "no solid body"}
    b = bodies[0]
    bb = b.boundingBox
    # Cut 3x 10x24 mm cooling slots on the +X top deck above the A4988 row (X = +6.0..+10.5 cm, Y = -2.0..+2.0 cm)
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = "A4988_TopDeck_Vent_Sketch"
    for x0 in (6.5, 8.0, 9.5):
        sk.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(x0, -1.2, 0.0),
            adsk.core.Point3D.create(x0 + 0.8, 1.2, 0.0),
        )
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ext_in = comp.features.extrudeFeatures.createInput(
        profs, adsk.fusion.FeatureOperations.CutFeatureOperation
    )
    ext_in.participantBodies = [b]
    ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(
        adsk.core.ValueInput.createByReal(bb.maxPoint.z - 2.0)
    )
    ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(2.5))
    ef = comp.features.extrudeFeatures.add(ext_in)
    ef.name = "A4988_TopDeck_Vent_Cut"
    return {"status": "added", "slots": 3}


def _check_j6_main_housing(root):
    occ = _find_occ(root, "J6_Main_Housing")
    if occ is None:
        return {"status": "not_found"}
    bodies = [b for b in occ.component.bRepBodies if b.isSolid]
    if not bodies:
        return {"status": "no_solid"}
    b = bodies[0]
    bb = b.boundingBox
    return {
        "status": "ok",
        "dims_mm": [
            round((bb.maxPoint.x - bb.minPoint.x) * 10, 2),
            round((bb.maxPoint.y - bb.minPoint.y) * 10, 2),
            round((bb.maxPoint.z - bb.minPoint.z) * 10, 2),
        ],
        "volume_mm3": round(b.volume * 1000, 1),
    }


def remediate_cad_todo_batch4(design: adsk.fusion.Design) -> dict:
    root = design.rootComponent
    return {
        "a4988_top_vent": _add_a4988_top_vent(root),
        "j6_main_housing": _check_j6_main_housing(root),
    }
