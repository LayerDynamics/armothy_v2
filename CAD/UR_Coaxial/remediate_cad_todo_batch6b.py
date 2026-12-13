"""Batch 6b CADTodo remediation (P0 #3 Base Plinth fastener collisions):
Fasteners (M5_Base_Slew_Bolt_*, M4_FootRail_Head_*, M4_MeanWell_Head_*) are BRepBodies
inside Hardware:1+Plinth_and_Joint_Fasteners:1.
1. Translate M4_FootRail_Head_-85_-73 and M4_MeanWell_Head_-75_-25 downward (-4.5 mm Z)
   using moveFeatures so they clear existing_populated_pi:1+Case:1.
2. Boolean cut M5_Base_Slew_Bolt_* clearance holes in Base_Plinth_Top_Deck_J1_Housing.
3. Boolean cut M4_FootRail_Head_* counterbores in Base_Plinth_Tub.
"""
import adsk.core
import adsk.fusion


def _find_occ(root, name_sub):
    for occ in root.allOccurrences:
        if name_sub in occ.name:
            return occ
    return None


def _find_body(comp, name):
    for b in comp.bRepBodies:
        if b.name == name and b.isSolid:
            return b
    return None


def remediate_cad_todo_batch6b(design):
    root = design.rootComponent
    report = {"recessed": [], "m5_slew_holes": None, "m4_footrail_counterbores": None}

    fast_occ = _find_occ(root, "Plinth_and_Joint_Fasteners")
    plinth_occ = _find_occ(root, "Base_Plinth_and_J1_60T_Housing")
    if not fast_occ or not plinth_occ:
        report["error"] = f"missing_occ: fast={bool(fast_occ)}, plinth={bool(plinth_occ)}"
        return report

    fast_comp = fast_occ.component

    # 1. Recess the two M4 bolt heads crashing into the Pi 5 case by -4.5 mm (-0.45 cm) in Z
    to_move = adsk.core.ObjectCollection.create()
    for b in fast_comp.bRepBodies:
        if b.name in ("M4_FootRail_Head_-85_-73", "M4_MeanWell_Head_-75_-25") and b.isSolid:
            to_move.add(b)
            report["recessed"].append(b.name)
    if to_move.count > 0:
        xform = adsk.core.Matrix3D.create()
        xform.translation = adsk.core.Vector3D.create(0.0, 0.0, -0.45)
        mi = fast_comp.features.moveFeatures.createInput2(to_move)
        mi.defineAsFreeMove(xform)
        mf = fast_comp.features.moveFeatures.add(mi)
        mf.name = "Recess_Pi5_Clearance_M4_Heads"

    # 2. Cut M5_Base_Slew_Bolt_* clearance holes in Base_Plinth_Top_Deck_J1_Housing
    top_deck = _find_body(plinth_occ.component, "Base_Plinth_Top_Deck_J1_Housing")
    if top_deck:
        slew_tools = adsk.core.ObjectCollection.create()
        for b in fast_comp.bRepBodies:
            if b.name.startswith("M5_Base_Slew_Bolt_") and b.isSolid:
                slew_tools.add(b.createForAssemblyContext(fast_occ))
        if slew_tools.count > 0:
            ci = root.features.combineFeatures.createInput(
                top_deck.createForAssemblyContext(plinth_occ), slew_tools
            )
            ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
            ci.isKeepToolBodies = True
            try:
                cf = root.features.combineFeatures.add(ci)
                cf.name = "Base_Slew_M5_Bolt_Clearance"
                report["m5_slew_holes"] = {"ok": True, "count": slew_tools.count}
            except Exception as exc:
                report["m5_slew_holes"] = {"ok": False, "error": str(exc)}

    # 3. Cut M4_FootRail_Head_* counterbores in Base_Plinth_Tub
    tub = _find_body(plinth_occ.component, "Base_Plinth_Tub")
    if tub:
        foot_tools = adsk.core.ObjectCollection.create()
        for b in fast_comp.bRepBodies:
            if b.name.startswith("M4_FootRail_Head_") and b.isSolid:
                foot_tools.add(b.createForAssemblyContext(fast_occ))
        if foot_tools.count > 0:
            ci = root.features.combineFeatures.createInput(
                tub.createForAssemblyContext(plinth_occ), foot_tools
            )
            ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation
            ci.isKeepToolBodies = True
            try:
                cf = root.features.combineFeatures.add(ci)
                cf.name = "Base_FootRail_M4_Counterbores"
                report["m4_footrail_counterbores"] = {"ok": True, "count": foot_tools.count}
            except Exception as exc:
                report["m4_footrail_counterbores"] = {"ok": False, "error": str(exc)}

    return report
