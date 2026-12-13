"""Batch 10 CADTodo remediation (Visual fix + P2 #10 joint renaming):
1. Align J3_Roll_6808_Main_Bearing, J3_Roll_H2010_A, J3_Roll_H2010_B,
   J3_Roll_Ender3_Home_Switch_Internal, and J3_Roll_Fasteners from Hardware:1
   local space into J3_Roll_Lower_Housing's world center (correcting the -X offset
   caught in audit-views-v18/01-front.png).
2. Rename all active revolute joints across all components (including Segment)
   to accurate 7-DOF names & gear ratios.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def remediate_cad_todo_batch10(design):
    root = design.rootComponent
    report = {"aligned": {}, "joints_renamed": {}}

    lower_occ = _find_occ(root, "J3_Roll_Lower_Housing")
    hw_occ = _find_occ(root, "Hardware")
    if lower_occ and hw_occ:
        l_bb = lower_occ.boundingBox
        target_cx = 0.5 * (l_bb.minPoint.x + l_bb.maxPoint.x)
        target_cy = 0.5 * (l_bb.minPoint.y + l_bb.maxPoint.y)

        # Measure current bearing world center to get the exact Hardware:1 offset
        brg_occ = _find_occ(root, "J3_Roll_6808_Main_Bearing")
        if brg_occ:
            b_bb = brg_occ.boundingBox
            cur_cx = 0.5 * (b_bb.minPoint.x + b_bb.maxPoint.x)
            cur_cy = 0.5 * (b_bb.minPoint.y + b_bb.maxPoint.y)
            dx = target_cx - cur_cx
            dy = target_cy - cur_cy

            for name in (
                "J3_Roll_6808_Main_Bearing",
                "J3_Roll_H2010_A",
                "J3_Roll_H2010_B",
                "J3_Roll_Ender3_Home_Switch_Internal",
                "J3_Roll_Fasteners",
            ):
                occ = _find_occ(root, name)
                if not occ:
                    continue
                m = occ.transform2.copy()
                t = m.translation
                m.translation = adsk.core.Vector3D.create(t.x + dx, t.y + dy, t.z)
                occ.transform2 = m
                report["aligned"][name] = {
                    "dx_mm": round(dx * 10, 2),
                    "dy_mm": round(dy * 10, 2),
                }
            if report["aligned"]:
                try:
                    design.snapshots.add()
                except Exception:
                    pass

    # Rename active revolute joints across ALL components (not just root)
    rename_map = {
        "J2 Shoulder Pitch (16 to 1)": "J2 Shoulder Pitch (36 to 1)",
        "J3 Elbow Pitch (12 to 1)": "J4 Elbow Pitch (24 to 1)",
        "J4 Wrist 1 Pitch (4 to 1)": "J5 Wrist 1 Pitch (4 to 1)",
        "J5 Wrist 2 Yaw (4 to 1)": "J6 Wrist 2 Yaw (4 to 1)",
        "J6 Wrist 3 Tool Roll (Direct GT2)": "J7 Wrist 3 Tool Roll (Direct GT2)",
    }
    for comp in design.allComponents:
        for jcoll in (comp.joints, comp.asBuiltJoints):
            for j in jcoll:
                if j.name in rename_map:
                    old = j.name
                    new = rename_map[old]
                    j.name = new
                    report["joints_renamed"][old] = new

    return report
