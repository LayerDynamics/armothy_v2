"""Batch 9 CADTodo remediation (P2 #8, P2 #10, P3 sketch hygiene):
1. Add Flex_Loop_Strain_Relief_Saddles under Hardware:1 across J2-J7 exterior housings.
2. Rename active revolute joints to accurate 7-DOF names & ratios (eliminating duplicate J3).
3. Hide all stray visible sketches and construction planes across all components.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def remediate_cad_todo_batch9(design):
    root = design.rootComponent
    report = {"saddles_added": [], "joints_renamed": {}, "sketches_hidden": 0, "planes_hidden": 0}

    # 1. Add external M4 flex-loop strain-relief saddles under Hardware:1
    hw_occ = _find_occ(root, "Hardware")
    if hw_occ and not _find_occ(root, "Flex_Loop_Strain_Relief_Saddles"):
        s_occ = hw_occ.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        s_occ.component.name = "Flex_Loop_Strain_Relief_Saddles"
        s_comp = s_occ.component
        targets = [
            ("J2_Saddle", "J2_Rotating_Shoulder_Drum"),
            ("J3_Roll_Saddle", "J3_Roll_Lower_Housing"),
            ("J4_Elbow_Saddle", "J3_Rotating_Elbow_Drum"),
            ("J5_Wrist1_Saddle", "J4_Motor_Housing"),
            ("J6_Wrist2_Saddle", "J5_Bearing_Cap"),
            ("J7_Wrist3_Saddle", "J6_Front_Bearing_Cap"),
        ]
        for label, occ_sub in targets:
            tocc = _find_occ(root, occ_sub)
            if not tocc:
                continue
            bb = tocc.boundingBox
            cx = bb.maxPoint.x + 0.4  # exterior +X side
            cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
            cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
            sk = s_comp.sketches.add(s_comp.xYConstructionPlane)
            sk.isLightBulbOn = False
            p0 = adsk.core.Point3D.create(cx - 0.4, cy - 0.8, 0.0)
            p1 = adsk.core.Point3D.create(cx + 0.4, cy + 0.8, 0.0)
            sk.sketchCurves.sketchLines.addTwoPointRectangle(p0, p1)
            profs = adsk.core.ObjectCollection.create()
            for p in sk.profiles:
                profs.add(p)
            ei = s_comp.features.extrudeFeatures.createInput(
                profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation
            )
            ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(cz - 0.5))
            ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(1.0))
            ef = s_comp.features.extrudeFeatures.add(ei)
            ef.name = label
            report["saddles_added"].append(label)

    # 2. Rename active revolute joints to accurate 7-DOF names & gear ratios
    rename_map = {
        "J2 Shoulder Pitch (16 to 1)": "J2 Shoulder Pitch (36 to 1)",
        "J3 Elbow Pitch (12 to 1)": "J4 Elbow Pitch (24 to 1)",
        "J4 Wrist 1 Pitch (4 to 1)": "J5 Wrist 1 Pitch (4 to 1)",
        "J5 Wrist 2 Yaw (4 to 1)": "J6 Wrist 2 Yaw (4 to 1)",
        "J6 Wrist 3 Tool Roll (Direct GT2)": "J7 Wrist 3 Tool Roll (Direct GT2)",
    }
    for jcoll in (root.joints, root.asBuiltJoints):
        for j in jcoll:
            if j.name in rename_map:
                old = j.name
                new = rename_map[old]
                j.name = new
                report["joints_renamed"][old] = new

    # 3. Hide all stray visible sketches and construction planes
    for comp in design.allComponents:
        for sk in comp.sketches:
            if sk.isLightBulbOn:
                sk.isLightBulbOn = False
                report["sketches_hidden"] += 1
        for cp in comp.constructionPlanes:
            if cp.isLightBulbOn:
                cp.isLightBulbOn = False
                report["planes_hidden"] += 1

    return report
