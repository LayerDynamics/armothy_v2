"""Batch 5 CADTodo remediation (P0 #1):
1. Join H2010 sensor mount bosses into J2/J3/J4/J5/J6 bearing caps and ensure main cap is named Body1.
2. Hide stray/colliding bodies (Base_Plinth_Tub (1), Body5, Body6) in Base_Plinth_and_J1_60T_Housing.
3. Clean up split/superseded bodies in J2_Rotating_Shoulder_Drum, J3_Rotating_Elbow_Drum,
   J2_96Slot_Encoder_Disk_Internal, J3_Roll_Lower_Housing, J2_Motor_Housing, J4_Motor_Housing.
4. Hide superseded duplicate bodies across all remaining printable components in CAD/fusion_print_map.json
   so every printable component has a single visible solid matching its print map entry.
"""
import json
from pathlib import Path
import adsk.core
import adsk.fusion


def _combine_join(comp, target_body, tool_bodies, feat_name):
    if not tool_bodies:
        return False, "no_tools"
    tools = adsk.core.ObjectCollection.create()
    for tb in tool_bodies:
        tools.add(tb)
    ci = comp.features.combineFeatures.createInput(target_body, tools)
    ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
    ci.isKeepToolBodies = False
    try:
        cf = comp.features.combineFeatures.add(ci)
        cf.name = feat_name
        return True, "joined"
    except Exception as exc:
        return False, str(exc)


def _find_comp_by_occ_path(root, occ_path):
    for occ in root.allOccurrences:
        if occ.fullPathName == occ_path:
            return occ.component
    return None


def remediate_cad_todo_batch5(design):
    root = design.rootComponent
    report = {
        "bearing_caps": {},
        "base_plinth_hidden": [],
        "drums_and_housings": {},
        "superseded_hidden": [],
        "warnings": [],
    }

    # 1. Bearing caps: join H2010 bosses into largest body, hide stray fragments, name main body Body1
    cap_occs = [
        ("J2_Bearing_Cap", "Segment:1+J1_Turret_and_J2_54T_Drum:1+J2_Bearing_Cap:1"),
        ("J3_Bearing_Cap", "Segment:1+J3_Stationary_60T_Drum:1+J3_Bearing_Cap:1"),
        ("J4_Bearing_Cap", "Segment:1+J4_Stationary_54T_Drum:1+J4_Bearing_Cap:1"),
        ("J5_Bearing_Cap", "Segment:1+J4_Rotating_and_J5_54T_Drum:1+J5_Bearing_Cap:1"),
        ("J6_Front_Bearing_Cap", "Segment:1+J5_Rotating_and_J6_Drum:1+J6_Front_Bearing_Cap:1"),
    ]
    for label, path in cap_occs:
        comp = _find_comp_by_occ_path(root, path)
        if not comp:
            report["warnings"].append(f"missing_comp:{path}")
            continue
        solids = [b for b in comp.bRepBodies if b.isSolid]
        if len(solids) <= 1:
            report["bearing_caps"][label] = {"status": "already_single"}
            continue
        solids.sort(key=lambda b: b.volume, reverse=True)
        main = solids[0]
        others = solids[1:]
        joined = []
        hidden = []
        for b in others:
            ok, msg = _combine_join(comp, main, [b], f"{label}_Join_{b.name}")
            if ok:
                joined.append(b.name)
            else:
                b.isLightBulbOn = False
                hidden.append({"name": b.name, "vol": round(b.volume, 4), "reason": msg})
        # Ensure main body is named Body1
        if main.name != "Body1":
            for b in comp.bRepBodies:
                if b != main and b.name == "Body1":
                    b.name = "Body1_fragment_hidden"
            main.name = "Body1"
        main.isLightBulbOn = True
        report["bearing_caps"][label] = {
            "main_vol_cm3": round(main.volume, 3),
            "joined": joined,
            "hidden": hidden,
        }

    # 2. Base_Plinth_and_J1_60T_Housing: hide stray/colliding bodies
    plinth_comp = _find_comp_by_occ_path(root, "Base:1+Base_Plinth_and_J1_60T_Housing:1")
    if plinth_comp:
        keep = {"Base_Plinth_Tub", "Base_Plinth_Top_Deck_J1_Housing"}
        for b in plinth_comp.bRepBodies:
            if b.name not in keep:
                b.isLightBulbOn = False
                report["base_plinth_hidden"].append(b.name)

    # 3. Drums & housings with split/superseded bodies
    # 3a. Components where the largest active body has a suffixed name like "X (1)" or "X (2)"
    rename_largest = [
        ("Segment:1+J2_Rotating_Shoulder_Drum:1", "J2_Rot_SteelM8_M4Torque"),
        ("Segment:1+J3_Rotating_Elbow_Drum:1", "J3_Rot_SteelM8_M4Torque"),
        ("Segment:1+J2_96Slot_Encoder_Disk_Internal:1", "J2_36Slot_Printable_Disk"),
    ]
    for path, target_name in rename_largest:
        comp = _find_comp_by_occ_path(root, path)
        if not comp:
            continue
        # Pick largest body whose name starts with target_name
        cands = [b for b in comp.bRepBodies if b.isSolid and b.name.startswith(target_name)]
        if not cands:
            continue
        cands.sort(key=lambda b: b.volume, reverse=True)
        main = cands[0]
        hidden = []
        for b in comp.bRepBodies:
            if b != main:
                b.isLightBulbOn = False
                if b.name == target_name:
                    b.name = f"{target_name}_frag_hidden"
                hidden.append(b.name)
        main.name = target_name
        main.isLightBulbOn = True
        report["drums_and_housings"][target_name] = {
            "main_vol_cm3": round(main.volume, 3),
            "hidden": hidden,
        }

    # 3b. J3_Roll_Lower_Housing, J2_Motor_Housing, J4_Motor_Housing: join Body2 into Body1 or hide
    for label, path in [
        ("J3_Roll_Lower_Housing", "Segment:1+J3_Roll_Lower_Housing:1"),
        ("J2_Motor_Housing", "Segment:1+J1_Turret_and_J2_54T_Drum:1+J2_Motor_Housing:1"),
        ("J4_Motor_Housing", "Segment:1+J4_Stationary_54T_Drum:1+J4_Motor_Housing:1"),
    ]:
        comp = _find_comp_by_occ_path(root, path)
        if not comp:
            continue
        solids = [b for b in comp.bRepBodies if b.isSolid]
        if len(solids) <= 1:
            continue
        solids.sort(key=lambda b: b.volume, reverse=True)
        main = solids[0]
        joined = []
        hidden = []
        for b in solids[1:]:
            ok, msg = _combine_join(comp, main, [b], f"{label}_Join_{b.name}")
            if ok:
                joined.append(b.name)
            else:
                b.isLightBulbOn = False
                hidden.append({"name": b.name, "vol": round(b.volume, 4), "reason": msg})
        main.isLightBulbOn = True
        report["drums_and_housings"][label] = {
            "main_vol_cm3": round(main.volume, 3),
            "joined": joined,
            "hidden": hidden,
        }

    # 4. Hide superseded bodies in all remaining printable components per CAD/fusion_print_map.json
    pmap_path = Path(__file__).resolve().parents[1] / "fusion_print_map.json"
    if pmap_path.exists():
        pmap = json.loads(pmap_path.read_text())
        occ_keep = {}
        for info in pmap.values():
            occ_keep.setdefault(info["occurrence"], set()).add(info["body"])
        for occ_path, keep_names in occ_keep.items():
            comp = _find_comp_by_occ_path(root, occ_path)
            if not comp:
                continue
            body_names = {b.name for b in comp.bRepBodies}
            if not keep_names.issubset(body_names):
                continue
            for b in comp.bRepBodies:
                if b.name not in keep_names and b.isLightBulbOn:
                    b.isLightBulbOn = False
                    report["superseded_hidden"].append(f"{comp.name}:{b.name}")

    return report
