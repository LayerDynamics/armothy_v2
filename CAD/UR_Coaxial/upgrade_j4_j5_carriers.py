"""Upgrade J4 and J5 output carriers with Ø8.2 mm steel M8 shaft bores and 3x M4 torque bolt holes."""
import math
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _cut_m8_and_m4_holes(comp, body, axis_name):
    """Cut Ø8.2 mm central M8 bore and 3x Ø4.4 mm M4 torque holes on Ø36 mm bolt circle (60/180/300 deg)."""
    bb = body.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)

    if axis_name == 'Y':
        plane = comp.xZConstructionPlane
        u, v = cx, -cz  # Fusion XZ plane: sketch X = +X, sketch Y = -Z
        depth = (bb.maxPoint.y - bb.minPoint.y) + 1.0
        start_offset = bb.minPoint.y - 0.5
    else:  # 'Z'
        plane = comp.xYConstructionPlane
        u, v = cx, cy
        depth = (bb.maxPoint.z - bb.minPoint.z) + 1.0
        start_offset = bb.minPoint.z - 0.5

    sk = comp.sketches.add(plane)
    sk.name = f"{body.name}_SteelM8_M4Torque_Sketch"
    circles = sk.sketchCurves.sketchCircles
    # Central Ø8.2 mm (R = 0.41 cm)
    circles.addByCenterRadius(adsk.core.Point3D.create(u, v, 0.0), 0.41)
    # 3x Ø4.4 mm (R = 0.22 cm) on Ø36 mm (R = 1.80 cm) at 60, 180, 300 deg
    for deg in (60.0, 180.0, 300.0):
        rad = math.radians(deg)
        circles.addByCenterRadius(
            adsk.core.Point3D.create(u + 1.80 * math.cos(rad), v + 1.80 * math.sin(rad), 0.0),
            0.22,
        )

    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)

    ext_input = comp.features.extrudeFeatures.createInput(
        profs, adsk.fusion.FeatureOperations.CutFeatureOperation
    )
    ext_input.participantBodies = [body]
    ext_input.startExtent = adsk.fusion.OffsetStartDefinition.create(
        adsk.core.ValueInput.createByReal(start_offset)
    )
    ext_input.setDistanceExtent(False, adsk.core.ValueInput.createByReal(depth))
    ef = comp.features.extrudeFeatures.add(ext_input)
    ef.name = f"{body.name}_SteelM8_M4Torque_Cut"
    return {"body": body.name, "axis": axis_name, "center_cm": [round(cx, 4), round(cy, 4), round(cz, 4)]}


def upgrade_j4_j5_output_carriers(design: adsk.fusion.Design) -> dict:
    root = design.rootComponent
    results = {}
    for name, axis in (("J4_Output_Carrier", "Y"), ("J5_Output_Carrier", "Z")):
        occ = _find_occ(root, name)
        if occ is None:
            raise RuntimeError(f"Occurrence not found: {name}")
        comp = occ.component
        bodies = [b for b in comp.bRepBodies if b.isSolid]
        if not bodies:
            raise RuntimeError(f"No solid body in {name}")
        results[name] = _cut_m8_and_m4_holes(comp, bodies[0], axis)
    return {"upgraded": results}
