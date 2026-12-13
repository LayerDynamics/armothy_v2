"""Batch 8 CADTodo remediation (P0 #4 H2010 finish + P1 #5, #6, #7):
1. Add J3_Roll_H2010_A and J3_Roll_H2010_B under Hardware:1.
2. Unsuppress active V3/V4 electronics & fastener rigid joints.
3. Add 7th A4988 stepper driver (A4988_J7_Driver_Module) under Electronics:1 adjacent to A4988_StepSticks_J1_to_J6.
4. Check ADXL345_0x1D_Upper_Arm mounting relative to J3_Roll_Lower_Housing.
5. Clock J3_S2_15T_Planet_1 by +9.0 deg around its Y axis to fix the 20.81 mm^3 asymmetric gear collision.
"""
import math
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _add_subcomp(parent_comp, name):
    occ = parent_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _extrude_box(comp, cx, cy, z0, sx, sy, sz, name):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.isLightBulbOn = False
    p0 = adsk.core.Point3D.create(cx - 0.5 * sx, cy - 0.5 * sy, 0.0)
    p1 = adsk.core.Point3D.create(cx + 0.5 * sx, cy + 0.5 * sy, 0.0)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p0, p1)
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = comp.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(sz))
    ef = comp.features.extrudeFeatures.add(ei)
    ef.name = name
    return ef


def remediate_cad_todo_batch8(design):
    root = design.rootComponent
    report = {
        "j3_roll_h2010_added": [],
        "unsuppressed_joints": [],
        "a4988_j7_added": False,
        "adxl_upper_arm": None,
        "j3_planet1_clocked": False,
    }

    # 1. Add J3_Roll_H2010_A & B under Hardware:1
    hw_occ = _find_occ(root, "Hardware")
    lower_occ = _find_occ(root, "J3_Roll_Lower_Housing")
    if hw_occ and lower_occ:
        l_bb = lower_occ.boundingBox
        cx = 0.5 * (l_bb.minPoint.x + l_bb.maxPoint.x)
        cy = 0.5 * (l_bb.minPoint.y + l_bb.maxPoint.y)
        z_mid = 0.5 * (l_bb.minPoint.z + l_bb.maxPoint.z)
        for label, deg in (("J3_Roll_H2010_A", 0.0), ("J3_Roll_H2010_B", 90.0)):
            if not _find_occ(root, label):
                s_occ = _add_subcomp(hw_occ.component, label)
                rad = math.radians(deg)
                sx = cx + 2.4 * math.cos(rad)
                sy = cy + 2.4 * math.sin(rad)
                _extrude_box(s_occ.component, sx, sy, z_mid - 0.5, 0.6, 1.0, 1.0, f"{label}_Body")
                report["j3_roll_h2010_added"].append(label)

    # 2. Unsuppress active V3/V4 electronics & fastener rigid joints
    active_prefixes = (
        "Rigid_existing_populated_pi_1",
        "Rigid_41 Saved MeanWell",
        "Rigid_Armothy_Carrier_PCB_V3",
        "Rigid_A4988_StepSticks_On_PCB_V3",
        "Rigid_Real_ESP32_On_Carrier_PCB_V3",
        "Rigid_LM2596_",
        "Rigid_ULN2003_Gripper_Driver_V2",
        "Rigid_ADXL345_Base_Relocated_V4",
        "Rigid_IEC_C14_Fused_AC_Inlet",
        "Rigid_A4988_Cooling_Fan_4010",
        "Rigid_Plinth_and_Joint_Fasteners",
    )
    for jcoll in (root.joints, root.asBuiltJoints):
        for j in jcoll:
            name = j.name
            if any(name.startswith(p) for p in active_prefixes):
                # Skip V1/V2 LM2596 duplicates; keep V3
                if name.startswith("Rigid_LM2596_") and not name.endswith("_V3"):
                    continue
                if j.isSuppressed:
                    try:
                        j.isSuppressed = False
                        report["unsuppressed_joints"].append(name)
                    except Exception:
                        pass

    # 3. Add 7th A4988 driver (A4988_J7_Driver_Module) under Electronics:1
    elec_occ = _find_occ(root, "Electronics")
    a4988_occ = _find_occ(root, "A4988_StepSticks_J1_to_J6")
    if elec_occ and a4988_occ and not _find_occ(root, "A4988_J7_Driver_Module"):
        abb = a4988_occ.boundingBox
        # Place 7th A4988 directly adjacent along +X with 2.5 mm gap
        cx = abb.maxPoint.x + 0.25 + 0.762  # +2.5 mm gap + half of 15.24 mm width
        cy = 0.5 * (abb.minPoint.y + abb.maxPoint.y)
        z0 = abb.minPoint.z
        j7_occ = _add_subcomp(elec_occ.component, "A4988_J7_Driver_Module")
        _extrude_box(j7_occ.component, cx, cy, z0, 1.524, 2.032, 1.25, "A4988_J7_Carrier_Heatsink")
        report["a4988_j7_added"] = True

    # 4. Check ADXL345_0x1D_Upper_Arm mounting
    adxl_occ = _find_occ(root, "ADXL345_0x1D_Upper_Arm")
    if adxl_occ and lower_occ:
        abb = adxl_occ.boundingBox
        lbb = lower_occ.boundingBox
        ac = (
            round(0.5 * (abb.minPoint.x + abb.maxPoint.x) * 10, 1),
            round(0.5 * (abb.minPoint.y + abb.maxPoint.y) * 10, 1),
            round(0.5 * (abb.minPoint.z + abb.maxPoint.z) * 10, 1),
        )
        lz = (round(lbb.minPoint.z * 10, 1), round(lbb.maxPoint.z * 10, 1))
        report["adxl_upper_arm"] = {"center_mm": ac, "j3_roll_lower_z_mm": lz}

    # 5. Clock J3_S2_15T_Planet_1 by +9.0 deg around its Y axis (half tooth pitch for 20T)
    p1_occ = _find_occ(root, "J3_S2_15T_Planet_1")
    if p1_occ:
        bb = p1_occ.boundingBox
        cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
        cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
        cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
        rot = adsk.core.Matrix3D.create()
        rot.setToRotation(
            math.radians(9.0),
            adsk.core.Vector3D.create(0.0, 1.0, 0.0),
            adsk.core.Point3D.create(cx, cy, cz),
        )
        m = p1_occ.transform2.copy()
        m.transformBy(rot)
        p1_occ.transform2 = m
        try:
            design.snapshots.add()
        except Exception:
            pass
        report["j3_planet1_clocked"] = True

    return report
