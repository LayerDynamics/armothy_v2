"""Batch 6 CADTodo remediation (P0 #2 & #3):
1. Gripper B-Rep collisions:
   - Cut 24BYJ-48 motor pocket clearance in Gripper_Housing_Service.
   - Cut cylindrical rotation pocket for Gripper_12T_Pinion in Gripper_Housing_Service.
   - Cut home-switch body clearance in Gripper_Jaw_Right_Striker.
2. Base Plinth fastener collisions:
   - Cut M5_Base_Slew_Bolt_{45,135,225,315} clearance holes in Base_Plinth_Top_Deck_J1_Housing.
   - Cut M4_FootRail_Head_* counterbores in Base_Plinth_Tub.
   - Recess M4_FootRail_Head_-85_-73 and M4_MeanWell_Head_-75_-25 downward (-Z) below the Pi 5 case floor.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _find_occs(root, name_sub):
    return [occ for occ in root.allOccurrences if name_sub in occ.name]


def _find_body(comp, name):
    for b in comp.bRepBodies:
        if b.name == name and b.isSolid:
            return b
    return None


def _boolean_cut_from_occ(root, target_occ, target_body, tool_occs, feat_name):
    """Cut tool_occs' visible solid bodies out of target_body (in root or target_occ context) keeping tools."""
    target_proxy = target_body.createForAssemblyContext(target_occ)
    tools = adsk.core.ObjectCollection.create()
    for tocc in tool_occs:
        for b in tocc.bRepBodies:
            if b.isSolid and b.isLightBulbOn:
                tools.add(b)
    if tools.count == 0:
        return False, "no_tool_bodies"
    ci = root.features.combineFeatures.createInput(target_proxy, tools)
    ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
    ci.isKeepToolBodies = True
    try:
        cf = root.features.combineFeatures.add(ci)
        cf.name = feat_name
        return True, f"cut_{tools.count}_tools"
    except Exception as exc:
        return False, str(exc)


def _cut_pinion_cylinder(root, housing_occ, housing_body, pinion_occ, pinion_body):
    """Cut a cylindrical rotation pocket (R_pinion + 0.5 mm) in Gripper_Housing_Service."""
    p_proxy = pinion_body.createForAssemblyContext(pinion_occ)
    bb = p_proxy.boundingBox
    # Pinion axis is along Z in world/gripper frame; verify extents
    dx = bb.maxPoint.x - bb.minPoint.x
    dy = bb.maxPoint.y - bb.minPoint.y
    dz = bb.maxPoint.z - bb.minPoint.z
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
    # Determine rotation axis (the smallest or distinct dimension; pinion is Ø15 mm x ~10 mm)
    # Create a cylinder in root via sketch on XY/XZ/YZ depending on axis
    # Use world XY plane if dx ~= dy
    if abs(dx - dy) < 0.15:
        r = 0.5 * max(dx, dy) + 0.05  # +0.5 mm radial clearance
        sk = root.sketches.add(root.xYConstructionPlane)
        sk.name = "Gripper_Pinion_Clearance_Sketch"
        sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(cx, cy, 0.0), r)
        start_off = bb.minPoint.z - 0.05
        dist = dz + 0.10
    elif abs(dx - dz) < 0.15:
        r = 0.5 * max(dx, dz) + 0.05
        sk = root.sketches.add(root.xZConstructionPlane)
        sk.name = "Gripper_Pinion_Clearance_Sketch"
        sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(cx, -cz, 0.0), r)
        start_off = bb.minPoint.y - 0.05
        dist = dy + 0.10
    else:
        r = 0.5 * max(dy, dz) + 0.05
        sk = root.sketches.add(root.yZConstructionPlane)
        sk.name = "Gripper_Pinion_Clearance_Sketch"
        sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(cz, cy, 0.0), r)
        start_off = bb.minPoint.x - 0.05
        dist = dx + 0.10
    sk.isLightBulbOn = False
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ext_in = root.features.extrudeFeatures.createInput(
        profs, adsk.fusion.FeatureOperations.CutFeatureOperation
    )
    ext_in.participantBodies = [housing_body.createForAssemblyContext(housing_occ)]
    ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(start_off))
    ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(dist))
    try:
        ef = root.features.extrudeFeatures.add(ext_in)
        ef.name = "Gripper_Pinion_Pocket_Cut"
        return True, f"cut_cyl_r={round(r*10,2)}mm"
    except Exception as exc:
        return False, str(exc)


def remediate_cad_todo_batch6(design):
    root = design.rootComponent
    report = {"gripper": {}, "base_plinth": {}, "recessed_fasteners": []}

    # --- P0 #2: Gripper B-Rep Collisions ---
    housing_occ = _find_occ(root, "Gripper_Housing")
    motor_occ = _find_occ(root, "Gripper_24BYJ48_Kew_Motor")
    pinion_occ = _find_occ(root, "Gripper_12T_Pinion")
    jaw_r_occ = _find_occ(root, "Gripper_Grooved_Jaw_Right")
    sw_occ = _find_occ(root, "Gripper_Ender3_Home_Switch_Internal")

    if housing_occ:
        h_body = _find_body(housing_occ.component, "Gripper_Housing_Service")
        if h_body and motor_occ:
            ok, msg = _boolean_cut_from_occ(root, housing_occ, h_body, [motor_occ], "Gripper_24BYJ48_Pocket_Cut")
            report["gripper"]["motor_pocket"] = {"ok": ok, "msg": msg}
        if h_body and pinion_occ:
            p_body = _find_body(pinion_occ.component, "Gripper_Pinion_DoubleD")
            if p_body:
                ok, msg = _cut_pinion_cylinder(root, housing_occ, h_body, pinion_occ, p_body)
                report["gripper"]["pinion_pocket"] = {"ok": ok, "msg": msg}

    if jaw_r_occ and sw_occ:
        j_body = _find_body(jaw_r_occ.component, "Gripper_Jaw_Right_Striker")
        if j_body:
            ok, msg = _boolean_cut_from_occ(root, jaw_r_occ, j_body, [sw_occ], "Gripper_HomeSwitch_Striker_Relief")
            report["gripper"]["home_switch_relief"] = {"ok": ok, "msg": msg}

    # --- P0 #3: Base Plinth Fastener Collisions ---
    # 3a. Recess M4_FootRail_Head_-85_-73 and M4_MeanWell_Head_-75_-25 downward (-0.45 cm = -4.5 mm Z)
    #     so they clear existing_populated_pi:1+Case:1
    for fname in ("M4_FootRail_Head_-85_-73", "M4_MeanWell_Head_-75_-25"):
        focc = _find_occ(root, fname)
        if focc:
            m = focc.transform2.copy()
            t = m.translation
            m.translation = adsk.core.Vector3D.create(t.x, t.y, t.z - 0.45)
            focc.transform2 = m
            report["recessed_fasteners"].append(fname)
    if report["recessed_fasteners"]:
        try:
            design.snapshots.add()
        except Exception:
            pass

    plinth_occ = _find_occ(root, "Base_Plinth_and_J1_60T_Housing")
    if plinth_occ:
        top_deck = _find_body(plinth_occ.component, "Base_Plinth_Top_Deck_J1_Housing")
        tub = _find_body(plinth_occ.component, "Base_Plinth_Tub")

        slew_bolts = _find_occs(root, "M5_Base_Slew_Bolt_")
        if top_deck and slew_bolts:
            ok, msg = _boolean_cut_from_occ(root, plinth_occ, top_deck, slew_bolts, "Base_Slew_M5_Bolt_Clearance")
            report["base_plinth"]["m5_slew_holes"] = {"ok": ok, "msg": msg, "count": len(slew_bolts)}

        foot_heads = _find_occs(root, "M4_FootRail_Head_")
        if tub and foot_heads:
            ok, msg = _boolean_cut_from_occ(root, plinth_occ, tub, foot_heads, "Base_FootRail_M4_Counterbores")
            report["base_plinth"]["m4_footrail_counterbores"] = {"ok": ok, "msg": msg, "count": len(foot_heads)}

    return report
