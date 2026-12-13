"""Bounded, reviewed Fusion 360 Phase 2 CAD inspection & remediation handlers.

All Fusion API coordinates use centimeters (1.0 cm == 10.0 mm).
Strictly obeys Armothy macOS Fusion API guardrails:
  - Never calls occ.deleteMe() on jointed occurrences.
  - Always calls design.snapshots.add() after transform2 changes before asBuiltJoints.
  - Always sets participantBodies = [target_body] on CutFeatureOperation extrudes.
  - Keeps each step fast (< 8 s) and returns structured JSON evidence.
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion


REPO_ROOT = Path(__file__).resolve().parents[2]
VIEW_DIR = REPO_ROOT / ".armothy-runtime" / "tmp" / "phase2_views"
PARTS_BASE = REPO_ROOT / "CAD" / "UR_Coaxial" / "parts" / "base_j1"
CAD_DIR = REPO_ROOT / "CAD" / "UR_Coaxial"


def _bb_mm(obj) -> dict | None:
    try:
        bb = obj.boundingBox
        if not bb:
            return None
        return {
            "x": [round(bb.minPoint.x * 10.0, 2), round(bb.maxPoint.x * 10.0, 2)],
            "y": [round(bb.minPoint.y * 10.0, 2), round(bb.maxPoint.y * 10.0, 2)],
            "z": [round(bb.minPoint.z * 10.0, 2), round(bb.maxPoint.z * 10.0, 2)],
            "dx": round((bb.maxPoint.x - bb.minPoint.x) * 10.0, 2),
            "dy": round((bb.maxPoint.y - bb.minPoint.y) * 10.0, 2),
            "dz": round((bb.maxPoint.z - bb.minPoint.z) * 10.0, 2),
        }
    except Exception:
        return None


def _top_group(root: adsk.fusion.Component, prefix: str):
    for occ in root.occurrences:
        if occ.name == prefix or occ.name.startswith(prefix + ":"):
            return occ
    return None


def _find_child(group_occ, prefix: str, visible_only: bool = True):
    if not group_occ:
        return None
    for child in group_occ.childOccurrences:
        if visible_only and not child.isLightBulbOn:
            continue
        if child.name == prefix or child.name.startswith(prefix + ":"):
            return child
    return None


def _timeline_health(design: adsk.fusion.Design) -> tuple[int, int, int]:
    errs = 0
    warns = 0
    for i in range(design.timeline.count):
        hs = design.timeline.item(i).healthState
        if hs == adsk.fusion.FeatureHealthStates.ErrorFeatureHealthState:
            errs += 1
        elif hs == adsk.fusion.FeatureHealthStates.WarningFeatureHealthState:
            warns += 1
    return design.timeline.count, errs, warns


def _add_box_body(comp: adsk.fusion.Component, x0_mm: float, x1_mm: float, y0_mm: float, y1_mm: float, z0_mm: float, z1_mm: float, name: str, op=adsk.fusion.FeatureOperations.NewBodyFeatureOperation):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(
        adsk.core.Point3D.create(x0_mm / 10.0, y0_mm / 10.0, 0.0),
        adsk.core.Point3D.create(x1_mm / 10.0, y1_mm / 10.0, 0.0),
    )
    prof = sk.profiles.item(0)
    ext_in = comp.features.extrudeFeatures.createInput(prof, op)
    ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0_mm / 10.0))
    ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1_mm - z0_mm) / 10.0))
    feat = comp.features.extrudeFeatures.add(ext_in)
    if feat.bodies.count > 0:
        feat.bodies.item(0).name = name
    return feat


def _add_cyl_body(comp: adsk.fusion.Component, cx_mm: float, cy_mm: float, r_mm: float, z0_mm: float, z1_mm: float, name: str, op=adsk.fusion.FeatureOperations.NewBodyFeatureOperation):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(cx_mm / 10.0, cy_mm / 10.0, 0.0),
        r_mm / 10.0,
    )
    prof = sk.profiles.item(0)
    ext_in = comp.features.extrudeFeatures.createInput(prof, op)
    ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0_mm / 10.0))
    ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1_mm - z0_mm) / 10.0))
    feat = comp.features.extrudeFeatures.add(ext_in)
    if feat.bodies.count > 0:
        feat.bodies.item(0).name = name
    return feat


def inspect_plinth_and_gripper(design: adsk.fusion.Design) -> dict:
    root = design.rootComponent
    groups = {}
    for gname in ("Base", "Electronics", "Grip", "Segment"):
        g = _top_group(root, gname)
        if not g:
            continue
        rows = []
        for child in g.childOccurrences:
            if gname == "Segment" and not any(k in child.name for k in ("J5", "J6")):
                continue
            rows.append({
                "name": child.name,
                "visible": bool(child.isLightBulbOn),
                "bodies": child.bRepBodies.count,
                "bb_mm": _bb_mm(child) if child.isLightBulbOn else None,
            })
        groups[gname] = rows

    joints = []
    for j in root.allAsBuiltJoints:
        jm = j.jointMotion
        info = {
            "name": j.name,
            "type": jm.objectType.split("::")[-1],
            "occ1": j.occurrenceOne.name if j.occurrenceOne else None,
            "occ2": j.occurrenceTwo.name if j.occurrenceTwo else None,
        }
        if hasattr(jm, "rotationLimits") and jm.rotationLimits:
            rl = jm.rotationLimits
            info["rot_limits_deg"] = [
                round(math.degrees(rl.minimumValue), 2) if rl.isMinimumValueEnabled else None,
                round(math.degrees(rl.maximumValue), 2) if rl.isMaximumValueEnabled else None,
            ]
        if hasattr(jm, "slideLimits") and jm.slideLimits:
            sl = jm.slideLimits
            info["slide_limits_mm"] = [
                round(sl.minimumValue * 10.0, 2) if sl.isMinimumValueEnabled else None,
                round(sl.maximumValue * 10.0, 2) if sl.isMaximumValueEnabled else None,
            ]
        if any(k in j.name.lower() for k in ("grip", "j1", "j2", "j3", "j4", "j5", "j6", "fan", "lm2596", "pi", "meanwell")):
            joints.append(info)

    motion_links = []
    for comp in [root] + [o.component for o in root.occurrences]:
        for ml in comp.motionLinks:
            motion_links.append({
                "owner": comp.name,
                "name": ml.name,
                "j1": ml.jointOne.name if ml.jointOne else None,
                "j2": ml.jointTwo.name if ml.jointTwo else None,
                "v1": ml.valueOne.expression if ml.valueOne else None,
                "v2": ml.valueTwo.expression if ml.valueTwo else None,
                "reversed": bool(ml.isReversed),
            })

    cnt, errs, warns = _timeline_health(design)
    return {
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
        "groups": groups,
        "joints": joints,
        "motion_links": motion_links,
    }


def fix_fan_and_pi_cutout(design: adsk.fusion.Design) -> dict:
    """1) Replace solid Ø36 cylinder on A4988_Cooling_Fan_4010 with 40x40x10 mm frame + Ø36 bore + 4x M3 holes.
       2) Cut aligned -X plinth wall port window (Y=[-66, +14], Z=[8, 26] mm) for real Pi 5 USB-C PD & micro-HDMI."""
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    base_g = _top_group(root, "Base")
    fan_occ = _find_child(elec_g, "A4988_Cooling_Fan_4010")
    plinth_occ = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    if not fan_occ or not plinth_occ:
        raise RuntimeError("Missing A4988_Cooling_Fan_4010 or Base_Plinth_and_J1_60T_Housing")

    # 1) Rebuild fan geometry in A4988_Cooling_Fan_4010 component (40x40x10 mm square frame + Ø36 bore + 4x M3 holes)
    fan_comp = fan_occ.component
    already_fixed = any(b.name == "Fan_4010_Frame_40x40x10" for b in fan_comp.bRepBodies)
    if not already_fixed:
        bb_local = fan_comp.bRepBodies.item(0).boundingBox
        cx = 0.5 * (bb_local.minPoint.x + bb_local.maxPoint.x)
        cy = 0.5 * (bb_local.minPoint.y + bb_local.maxPoint.y)
        cz = 0.5 * (bb_local.minPoint.z + bb_local.maxPoint.z)
        for i in range(fan_comp.bRepBodies.count):
            fan_comp.bRepBodies.item(i).isLightBulbOn = False

        n = fan_comp.xZConstructionPlane.geometry.normal
        signed_y = cy * n.y

        # Step 1a: Solid 40x40x10 mm outer square
        sk1 = fan_comp.sketches.add(fan_comp.xZConstructionPlane)
        p0 = sk1.modelToSketchSpace(adsk.core.Point3D.create(cx - 2.0, cy, cz - 2.0))
        p1 = sk1.modelToSketchSpace(adsk.core.Point3D.create(cx + 2.0, cy, cz + 2.0))
        sk1.sketchCurves.sketchLines.addTwoPointRectangle(p0, p1)
        ext_in = fan_comp.features.extrudeFeatures.createInput(
            sk1.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation
        )
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(signed_y - 0.5))
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(1.0))
        feat = fan_comp.features.extrudeFeatures.add(ext_in)
        frame_body = feat.bodies.item(0)
        frame_body.name = "Fan_4010_Frame_40x40x10"

        # Step 1b: Cut Ø36 mm circular bore + 4x Ø3.2 mm M3 corner holes
        sk2 = fan_comp.sketches.add(fan_comp.xZConstructionPlane)
        pc = sk2.modelToSketchSpace(adsk.core.Point3D.create(cx, cy, cz))
        sk2.sketchCurves.sketchCircles.addByCenterRadius(pc, 1.8)
        for sx in (-1.6, 1.6):
            for sz in (-1.6, 1.6):
                hp = sk2.modelToSketchSpace(adsk.core.Point3D.create(cx + sx, cy, cz + sz))
                sk2.sketchCurves.sketchCircles.addByCenterRadius(hp, 0.16)
        profs = adsk.core.ObjectCollection.create()
        for i in range(sk2.profiles.count):
            profs.add(sk2.profiles.item(i))
        cut_in = fan_comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        cut_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(signed_y - 0.6))
        cut_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(1.2))
        cut_in.participantBodies = [frame_body]
        fan_comp.features.extrudeFeatures.add(cut_in)

    # 2) Cut aligned -X Pi 5 port cutout directly on the -X outer planar face of Base_Plinth_and_J1_60T_Housing
    plinth_comp = plinth_occ.component
    plinth_body = plinth_comp.bRepBodies.item(0)
    cut_exists = any(f.name == "Pi5_MinusX_Port_Cutout_V3" for f in plinth_comp.features.extrudeFeatures)
    if not cut_exists:
        for f in plinth_comp.features.extrudeFeatures:
            if f.name in ("Pi5_MinusX_Port_Cutout", "Pi5_MinusX_Port_Cutout_V2"):
                try:
                    f.isSuppressed = True
                except Exception:
                    pass
        # Find the -X outer planar face of plinth_body (min X, planar)
        bb_p = plinth_body.boundingBox
        target_face = None
        best_area = -1.0
        for face in plinth_body.faces:
            if face.geometry.objectType == "adsk::core::Plane":
                fb = face.boundingBox
                if abs(fb.minPoint.x - bb_p.minPoint.x) < 0.05 and abs(fb.maxPoint.x - bb_p.minPoint.x) < 0.05:
                    if face.area > best_area:
                        best_area = face.area
                        target_face = face
        if not target_face:
            raise RuntimeError("Could not find -X outer planar face on Base_Plinth_and_J1_60T_Housing")
        inv_p = plinth_occ.transform2.copy()
        inv_p.invert()
        p_a = adsk.core.Point3D.create(-12.0, -6.6, 0.8)
        p_b = adsk.core.Point3D.create(-12.0, 1.4, 2.6)
        p_a.transformBy(inv_p)
        p_b.transformBy(inv_p)
        sk = plinth_comp.sketches.add(target_face)
        sa = sk.modelToSketchSpace(p_a)
        sb = sk.modelToSketchSpace(p_b)
        sk.sketchCurves.sketchLines.addTwoPointRectangle(sa, sb)
        # Pick the smallest closed profile (our newly drawn rectangle, not the full face boundary)
        best_prof = min(
            [sk.profiles.item(i) for i in range(sk.profiles.count)],
            key=lambda pr: pr.areaProperties().area,
        )
        ext_in = plinth_comp.features.extrudeFeatures.createInput(
            best_prof, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        # Extrude -1.2 cm inward into the -X wall (symmetric guarantees cutting inward regardless of face normal)
        ext_in.setSymmetricExtent(adsk.core.ValueInput.createByReal(1.2), False)
        ext_in.participantBodies = [plinth_body]
        cfeat = plinth_comp.features.extrudeFeatures.add(ext_in)
        cfeat.name = "Pi5_MinusX_Port_Cutout_V3"

    cnt, errs, warns = _timeline_health(design)
    return {
        "fan_bb_mm": _bb_mm(fan_occ),
        "plinth_bb_mm": _bb_mm(plinth_occ),
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def add_second_lm2596_and_holes(design: adsk.fusion.Design) -> dict:
    """1) Add second 40 Saved LM2596 (24V->3.3V) in Electronics:1 at X≈[-98,-32], Y≈[26.5,62.5], Z=[4.2,21.9] mm.
       2) Add MeanWell M4 mounting holes, AC/DC wire pass-through slot, and PCB standoffs on Base_Bottom_Plate.
       3) Add M4 bolt holes on Base_Foot_Rail_Front and Base_Foot_Rail_Rear."""
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    base_g = _top_group(root, "Base")
    bottom_occ = _find_child(base_g, "Base_Bottom_Plate")
    rail_f = _find_child(base_g, "Base_Foot_Rail_Front")
    rail_r = _find_child(base_g, "Base_Foot_Rail_Rear")
    if not elec_g or not bottom_occ or not rail_f or not rail_r:
        raise RuntimeError("Missing Electronics or Base occurrences")

    # 0) Ensure A4988_Cooling_Fan_4010 has exact world 40x10x40 mm frame at X=[38,78], Y=[66,76], Z=[12,52] mm
    fan_occ = _find_child(elec_g, "A4988_Cooling_Fan_4010")
    if fan_occ:
        fc = fan_occ.component
        inv = fan_occ.transform2.copy()
        inv.invert()
        if not any(b.name == "Fan_4010_World_Exact" for b in fc.bRepBodies):
            for i in range(fc.bRepBodies.count):
                fc.bRepBodies.item(i).isLightBulbOn = False
            # Transform world box corners [38..78, 66..76, 12..52] mm into fan component local space
            p_min = adsk.core.Point3D.create(3.8, 6.6, 1.2)
            p_max = adsk.core.Point3D.create(7.8, 7.6, 5.2)
            p_min.transformBy(inv)
            p_max.transformBy(inv)
            lx0, lx1 = min(p_min.x, p_max.x), max(p_min.x, p_max.x)
            ly0, ly1 = min(p_min.y, p_max.y), max(p_min.y, p_max.y)
            lz0, lz1 = min(p_min.z, p_max.z), max(p_min.z, p_max.z)
            # Build 40x40x10 mm box on local XY plane (extruded along local Z from lz0 to lz1)
            sk_box = fc.sketches.add(fc.xYConstructionPlane)
            sk_box.sketchCurves.sketchLines.addTwoPointRectangle(
                adsk.core.Point3D.create(lx0, ly0, 0.0),
                adsk.core.Point3D.create(lx1, ly1, 0.0),
            )
            e_in = fc.features.extrudeFeatures.createInput(
                sk_box.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation
            )
            e_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(lz0))
            e_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(lz1 - lz0))
            f_box = fc.features.extrudeFeatures.add(e_in)
            fb = f_box.bodies.item(0)
            fb.name = "Fan_4010_World_Exact"
            # Cut Ø36 mm bore + 4x M3 holes along local Y through the 10 mm thickness
            lcy = 0.5 * (ly0 + ly1)
            lcx = 0.5 * (lx0 + lx1)
            lcz = 0.5 * (lz0 + lz1)
            sk_c = fc.sketches.add(fc.xZConstructionPlane)
            pc = sk_c.modelToSketchSpace(adsk.core.Point3D.create(lcx, lcy, lcz))
            sk_c.sketchCurves.sketchCircles.addByCenterRadius(pc, 1.8)
            for sx in (-1.6, 1.6):
                for sz in (-1.6, 1.6):
                    hp = sk_c.modelToSketchSpace(adsk.core.Point3D.create(lcx + sx, lcy, lcz + sz))
                    sk_c.sketchCurves.sketchCircles.addByCenterRadius(hp, 0.16)
            cprofs = adsk.core.ObjectCollection.create()
            for i in range(sk_c.profiles.count):
                cprofs.add(sk_c.profiles.item(i))
            c_in = fc.features.extrudeFeatures.createInput(cprofs, adsk.fusion.FeatureOperations.CutFeatureOperation)
            c_in.setAllExtent(adsk.fusion.ExtentDirections.SymmetricExtentDirection)
            c_in.participantBodies = [fb]
            fc.features.extrudeFeatures.add(c_in)

    # 1) Second LM2596 buck (24 V -> 3.30 V)
    lm_existing = [c for c in elec_g.childOccurrences if c.isLightBulbOn and "40 Saved LM2596" in c.name]
    lm2_occ = None
    if len(lm_existing) < 2 and len(lm_existing) >= 1:
        lm1 = lm_existing[0]
        bb1 = _bb_mm(lm1)
        # Current center of lm1 in world mm
        cx1 = 0.5 * (bb1["x"][0] + bb1["x"][1])
        cy1 = 0.5 * (bb1["y"][0] + bb1["y"][1])
        # Target center for lm2: X = -65.0 mm, Y = +44.5 mm (same Z = 4.2 mm)
        dx_cm = (-65.0 - cx1) / 10.0
        dy_cm = (44.5 - cy1) / 10.0
        t1 = lm1.transform2.copy()
        t1.translation = adsk.core.Vector3D.create(
            t1.translation.x + dx_cm,
            t1.translation.y + dy_cm,
            t1.translation.z,
        )
        lm2_occ = elec_g.component.occurrences.addExistingComponent(lm1.component, t1)
        if design.snapshots.hasPendingSnapshot:
            design.snapshots.add()
    elif len(lm_existing) >= 2:
        lm2_occ = lm_existing[1]
    if lm2_occ and not any(j.name == "Rigid_LM2596_3V3_Buck" for j in root.allAsBuiltJoints):
        j_in = root.asBuiltJoints.createInput(lm2_occ, bottom_occ, None)
        j_in.setAsRigidJointMotion()
        j = root.asBuiltJoints.add(j_in)
        j.name = "Rigid_LM2596_3V3_Buck"

    # 2) Base_Bottom_Plate: MeanWell M4 mounting holes + AC/DC wire pass-through + board standoffs
    bp_comp = bottom_occ.component
    bp_body = bp_comp.bRepBodies.item(0)
    if not any(f.name == "MeanWell_M4_and_Wire_Passthrough" for f in bp_comp.features.extrudeFeatures):
        sk = bp_comp.sketches.add(bp_comp.xYConstructionPlane)
        # 4x M4 (Ø4.5 mm) MeanWell LRS-350 mounting pattern (150 x 50 mm centered underneath)
        for mx in (-7.5, 7.5):
            for my in (-2.5, 2.5):
                sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(mx, my, 0.0), 0.225)
        # 4x M4 (Ø4.5 mm) foot-rail through holes matching rails at Y = +/-73.5 mm, X = +/-85 mm
        for rx in (-8.5, 8.5):
            for ry in (-7.35, 7.35):
                sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(rx, ry, 0.0), 0.225)
        # AC/DC wire pass-through slot (26 x 12 mm) near X=[-92, -66], Y=[50, 62] (underneath IEC C14 & clear of LM2596 #2? Wait: LM2596 #2 is Y=[26.5,62.5] -> put slot at X=[-112,-99], Y=[42,64] mm -> completely clear of LM2596 #2 at X=-98 and IEC C14 at Y=67.5!)
        sk.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(-11.2, 4.2, 0.0),
            adsk.core.Point3D.create(-9.9, 6.4, 0.0),
        )
        profs = adsk.core.ObjectCollection.create()
        for i in range(sk.profiles.count):
            profs.add(sk.profiles.item(i))
        ext_in = bp_comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(-0.1))
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.6))
        ext_in.participantBodies = [bp_body]
        cfeat = bp_comp.features.extrudeFeatures.add(ext_in)
        cfeat.name = "MeanWell_M4_and_Wire_Passthrough"

    # Printed 0.2 mm locating standoffs / bosses (Z=[4.0, 4.2] mm) so boards seat cleanly
    if not any(f.name == "Electronics_Locating_Standoffs" for f in bp_comp.features.extrudeFeatures):
        sk = bp_comp.sketches.add(bp_comp.xYConstructionPlane)
        standoff_pts = [
            # ESP32 corners
            (3.3, -5.9), (8.2, -5.9), (3.3, -3.7), (8.2, -3.7),
            # ULN2003 corners
            (-1.0, 3.2), (1.8, 3.2), (-1.0, 5.8), (1.8, 5.8),
            # LM2596 #1 & #2 mounting pads
            (2.8, 3.2), (8.6, 6.0), (-9.4, 3.2), (-3.6, 6.0),
        ]
        for sx, sy in standoff_pts:
            sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(sx, sy, 0.0), 0.25)
        profs = adsk.core.ObjectCollection.create()
        for i in range(sk.profiles.count):
            profs.add(sk.profiles.item(i))
        ext_in = bp_comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
        )
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(0.4))
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.02))
        ext_in.participantBodies = [bp_body]
        jfeat = bp_comp.features.extrudeFeatures.add(ext_in)
        jfeat.name = "Electronics_Locating_Standoffs"

    # 3) Foot-rail M4 bolt holes (Base_Foot_Rail_Front & Base_Foot_Rail_Rear)
    for rail_occ, ry_cm, tag in ((rail_f, 7.35, "FootRail_Front_M4_Holes"), (rail_r, -7.35, "FootRail_Rear_M4_Holes")):
        r_comp = rail_occ.component
        r_body = r_comp.bRepBodies.item(0)
        if not any(f.name == tag for f in r_comp.features.extrudeFeatures):
            bb_r = r_body.boundingBox
            cy_local = 0.5 * (bb_r.minPoint.y + bb_r.maxPoint.y)
            sk = r_comp.sketches.add(r_comp.xYConstructionPlane)
            for rx in (-8.5, 8.5):
                sk.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(rx, cy_local, 0.0), 0.225)
            profs = adsk.core.ObjectCollection.create()
            for i in range(sk.profiles.count):
                profs.add(sk.profiles.item(i))
            ext_in = r_comp.features.extrudeFeatures.createInput(
                profs, adsk.fusion.FeatureOperations.CutFeatureOperation
            )
            ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(bb_r.minPoint.z - 0.1))
            ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal((bb_r.maxPoint.z - bb_r.minPoint.z) + 0.2))
            ext_in.participantBodies = [r_body]
            rfeat = r_comp.features.extrudeFeatures.add(ext_in)
            rfeat.name = tag

    cnt, errs, warns = _timeline_health(design)
    return {
        "fan_bb_mm": _bb_mm(fan_occ) if fan_occ else None,
        "lm2596_3v3_bb_mm": _bb_mm(lm2_occ) if lm2_occ else None,
        "bottom_plate_bodies": bp_comp.bRepBodies.count,
        "rail_f_bodies": rail_f.component.bRepBodies.count,
        "rail_r_bodies": rail_r.component.bRepBodies.count,
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def detail_plinth_blocks_and_fasteners(design: adsk.fusion.Design) -> dict:
    """Upgrade the 5 simplified plinth envelopes with detailed sub-features and add M3/M4/M5 fasteners in Hardware:1."""
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    hw_g = _top_group(root, "Hardware")
    base_g = _top_group(root, "Base")
    bottom_occ = _find_child(base_g, "Base_Bottom_Plate")

    detailed = []
    # 1) ESP32_DevKit: add RF shield + USB shroud + 2x pin header rails
    esp = _find_child(elec_g, "ESP32_DevKit")
    if esp and not any(b.name == "ESP32_RF_Shield" for b in esp.component.bRepBodies):
        c = esp.component
        bb = c.bRepBodies.item(0).boundingBox
        x0, x1 = bb.minPoint.x * 10, bb.maxPoint.x * 10
        y0, y1 = bb.minPoint.y * 10, bb.maxPoint.y * 10
        z1 = bb.maxPoint.z * 10
        # Keep top within original envelope (reduce base block? No, add detail features cleanly on top within 2 mm)
        _add_box_body(c, x0 + 6.0, x0 + 24.0, y0 + 5.0, y1 - 5.0, z1, z1 + 3.0, "ESP32_RF_Shield")
        _add_box_body(c, x1 - 7.0, x1 + 1.0, 0.5 * (y0 + y1) - 4.5, 0.5 * (y0 + y1) + 4.5, z1 - 3.5, z1 + 0.5, "ESP32_USB_Port")
        detailed.append("ESP32_DevKit")

    # 2) ULN2003_Gripper_Driver: add DIP-16 IC + white 5-pin JST header
    uln = _find_child(elec_g, "ULN2003_Gripper_Driver")
    if uln and not any(b.name == "ULN2003_DIP16_IC" for b in uln.component.bRepBodies):
        c = uln.component
        bb = c.bRepBodies.item(0).boundingBox
        x0, x1 = bb.minPoint.x * 10, bb.maxPoint.x * 10
        y0, y1 = bb.minPoint.y * 10, bb.maxPoint.y * 10
        z1 = bb.maxPoint.z * 10
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        _add_box_body(c, cx - 9.0, cx + 9.0, cy - 3.5, cy + 3.5, z1, z1 + 3.5, "ULN2003_DIP16_IC")
        _add_box_body(c, cx - 7.0, cx + 7.0, y1 - 7.0, y1 - 1.5, z1, z1 + 6.0, "ULN2003_5Pin_JST")
        detailed.append("ULN2003_Gripper_Driver")

    # 3) Star_GND_Power_Bus_Block: add 6x brass screw terminal posts
    star = _find_child(elec_g, "Star_GND_Power_Bus_Block")
    if star and not any(b.name.startswith("Star_GND_Post") for b in star.component.bRepBodies):
        c = star.component
        bb = c.bRepBodies.item(0).boundingBox
        x0, x1 = bb.minPoint.x * 10, bb.maxPoint.x * 10
        cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y) * 10
        z1 = bb.maxPoint.z * 10
        for idx in range(6):
            px = x0 + 3.0 + idx * ((x1 - x0 - 6.0) / 5.0)
            _add_cyl_body(c, px, cy, 1.6, z1, z1 + 3.5, f"Star_GND_Post_{idx+1}")
        detailed.append("Star_GND_Power_Bus_Block")

    # 4) VMOT_100uF_Decoupling_Cap_Bank: add 3x cylindrical 100uF electrolytic cans
    cap = _find_child(elec_g, "VMOT_100uF_Decoupling_Cap_Bank")
    if cap and not any(b.name.startswith("VMOT_Cap_Can") for b in cap.component.bRepBodies):
        c = cap.component
        bb = c.bRepBodies.item(0).boundingBox
        cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x) * 10
        y0, y1 = bb.minPoint.y * 10, bb.maxPoint.y * 10
        z1 = bb.maxPoint.z * 10
        for idx in range(3):
            py = y0 + 8.0 + idx * ((y1 - y0 - 16.0) / 2.0)
            _add_cyl_body(c, cx, py, 4.0, z1, z1 + 10.0, f"VMOT_Cap_Can_{idx+1}")
        detailed.append("VMOT_100uF_Decoupling_Cap_Bank")

    # 5) IEC_C14_Fused_AC_Inlet: add red rocker switch boss + fuse drawer ridge
    iec = _find_child(elec_g, "IEC_C14_Fused_AC_Inlet")
    if iec and not any(b.name == "IEC_Rocker_Switch" for b in iec.component.bRepBodies):
        c = iec.component
        bb = c.bRepBodies.item(0).boundingBox
        x0, x1 = bb.minPoint.x * 10, bb.maxPoint.x * 10
        y0, y1 = bb.minPoint.y * 10, bb.maxPoint.y * 10
        z0, z1 = bb.minPoint.z * 10, bb.maxPoint.z * 10
        _add_box_body(c, x0 + 4.0, x0 + 18.0, y1, y1 + 2.5, z0 + 5.0, z1 - 5.0, "IEC_Rocker_Switch")
        detailed.append("IEC_C14_Fused_AC_Inlet")

    # 6) Modeled M3/M4/M5 fasteners & inserts in Hardware:1
    fastener_occ = _find_child(hw_g, "Plinth_and_Joint_Fasteners") if hw_g else None
    if hw_g and not fastener_occ:
        f_occ = hw_g.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        f_comp = f_occ.component
        f_comp.name = "Plinth_and_Joint_Fasteners"
        # 4x M4 MeanWell mounting bolts (Z = -6 to +4 mm)
        for mx in (-75.0, 75.0):
            for my in (-25.0, 25.0):
                _add_cyl_body(f_comp, mx, my, 2.0, -6.0, 4.0, f"M4_MeanWell_Bolt_{int(mx)}_{int(my)}")
                _add_cyl_body(f_comp, mx, my, 3.5, 4.0, 7.0, f"M4_MeanWell_Head_{int(mx)}_{int(my)}")
        # 4x M4 Foot-Rail bolts (Z = -34 to +4 mm)
        for rx in (-85.0, 85.0):
            for ry in (-73.5, 73.5):
                _add_cyl_body(f_comp, rx, ry, 2.0, -34.0, 4.0, f"M4_FootRail_Bolt_{int(rx)}_{int(ry)}")
                _add_cyl_body(f_comp, rx, ry, 3.5, 4.0, 7.0, f"M4_FootRail_Head_{int(rx)}_{int(ry)}")
        # 4x M3 Fan corner screws
        for fx in (42.0, 74.0):
            for fz in (16.0, 48.0):
                _add_box_body(f_comp, fx - 1.5, fx + 1.5, 65.5, 76.5, fz - 1.5, fz + 1.5, f"M3_Fan_Screw_{int(fx)}_{int(fz)}")
        # 4x M5 J1 turret slew bolts at R=46 mm
        for ang in (45, 135, 225, 315):
            rad = math.radians(ang)
            _add_cyl_body(f_comp, 46.0 * math.cos(rad), 46.0 * math.sin(rad), 2.5, 52.0, 62.0, f"M5_Base_Slew_Bolt_{ang}")
        if design.snapshots.hasPendingSnapshot:
            design.snapshots.add()
        fastener_occ = _find_child(hw_g, "Plinth_and_Joint_Fasteners")
    if fastener_occ and bottom_occ and not any(j.name == "Rigid_Plinth_and_Joint_Fasteners" for j in root.allAsBuiltJoints):
        j_in = root.asBuiltJoints.createInput(fastener_occ, bottom_occ, None)
        j_in.setAsRigidJointMotion()
        j = root.asBuiltJoints.add(j_in)
        j.name = "Rigid_Plinth_and_Joint_Fasteners"

    cnt, errs, warns = _timeline_health(design)
    return {
        "detailed_envelopes": detailed,
        "fastener_bodies": fastener_occ.component.bRepBodies.count if fastener_occ else 0,
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def align_gripper_0_to_40mm(design: adsk.fusion.Design) -> dict:
    """Align Gripper CAD slider/pinion joint limits to 0.0-40.0 mm (20.0 mm/jaw, 152.79 deg pinion)."""
    root = design.rootComponent
    updated = {}
    for j in root.allAsBuiltJoints:
        jm = j.jointMotion
        if j.name == "Gripper Left Jaw (Slider X)" and hasattr(jm, "slideLimits"):
            jm.slideLimits.isMinimumValueEnabled = True
            jm.slideLimits.isMaximumValueEnabled = True
            jm.slideLimits.minimumValue = 0.0
            jm.slideLimits.maximumValue = 2.0  # 20.0 mm
            updated[j.name] = [0.0, 20.0]
        elif j.name == "Gripper Right Jaw (Slider X)" and hasattr(jm, "slideLimits"):
            jm.slideLimits.isMinimumValueEnabled = True
            jm.slideLimits.isMaximumValueEnabled = True
            jm.slideLimits.minimumValue = -2.0  # -20.0 mm
            jm.slideLimits.maximumValue = 0.0
            updated[j.name] = [-20.0, 0.0]
        elif j.name == "Gripper Pinion (24BYJ48)" and hasattr(jm, "rotationLimits"):
            jm.rotationLimits.isMinimumValueEnabled = True
            jm.rotationLimits.isMaximumValueEnabled = True
            jm.rotationLimits.minimumValue = 0.0
            jm.rotationLimits.maximumValue = 20.0 / 7.5  # 2.666667 rad = 152.7887 deg
            updated[j.name] = [0.0, round(math.degrees(20.0 / 7.5), 2)]

    cnt, errs, warns = _timeline_health(design)
    return {"updated_joints": updated, "timeline_count": cnt, "timeline_errors": errs, "timeline_warnings": warns}


def audit_interference_and_wire_bores(design: adsk.fusion.Design) -> dict:
    """Run targeted + full-arm B-Rep interference check and measure hollow-tube wire-bore IDs."""
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    base_g = _top_group(root, "Base")

    # 1) Board-to-board XY overlap check among all visible Electronics:1 floor boards
    floor_boards = []
    for c in elec_g.childOccurrences:
        if not c.isLightBulbOn:
            continue
        bb = _bb_mm(c)
        if bb and bb["z"][0] >= 3.5 and bb["z"][0] <= 12.0:
            floor_boards.append((c.name, bb))
    board_overlaps = []
    for i in range(len(floor_boards)):
        n1, b1 = floor_boards[i]
        for j in range(i + 1, len(floor_boards)):
            n2, b2 = floor_boards[j]
            ox = min(b1["x"][1], b2["x"][1]) - max(b1["x"][0], b2["x"][0])
            oy = min(b1["y"][1], b2["y"][1]) - max(b1["y"][0], b2["y"][0])
            oz = min(b1["z"][1], b2["z"][1]) - max(b1["z"][0], b2["z"][0])
            if ox > 0.05 and oy > 0.05 and oz > 0.05:
                board_overlaps.append({"a": n1, "b": n2, "overlap_mm": [round(ox, 2), round(oy, 2), round(oz, 2)]})

    # 2) Live B-Rep interference check on Base + Electronics key pairs
    def _pair_interference(occ_a, occ_b) -> float:
        if not occ_a or not occ_b:
            return -1.0
        col = adsk.core.ObjectCollection.create()
        col.add(occ_a)
        col.add(occ_b)
        inp = design.createInterferenceInput(col)
        inp.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(inp)
        total_mm3 = 0.0
        for k in range(res.count):
            try:
                total_mm3 += res.item(k).interferenceBody.volume * 1000.0
            except Exception:
                pass
        return round(total_mm3, 3)

    plinth = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    bottom = _find_child(base_g, "Base_Bottom_Plate")
    rail_f = _find_child(base_g, "Base_Foot_Rail_Front")
    rail_r = _find_child(base_g, "Base_Foot_Rail_Rear")
    pi5 = _find_child(elec_g, "existing_populated_pi")
    mw = _find_child(elec_g, "41 Saved MeanWell")
    fan = _find_child(elec_g, "A4988_Cooling_Fan_4010")
    lm_list = [c for c in elec_g.childOccurrences if c.isLightBulbOn and "40 Saved LM2596" in c.name]

    pairs = {
        "pi5_vs_plinth_mm3": _pair_interference(pi5, plinth),
        "fan_vs_plinth_mm3": _pair_interference(fan, plinth),
        "meanwell_vs_rail_front_mm3": _pair_interference(mw, rail_f),
        "meanwell_vs_rail_rear_mm3": _pair_interference(mw, rail_r),
        "lm2596_5v_vs_plinth_mm3": _pair_interference(lm_list[0], plinth) if len(lm_list) >= 1 else -1.0,
        "lm2596_3v3_vs_plinth_mm3": _pair_interference(lm_list[1], plinth) if len(lm_list) >= 2 else -1.0,
    }

    # 3) Wire-bore / hollow tube audit across Segment printed parts
    seg_g = _top_group(root, "Segment")
    wire_bores = []
    if seg_g:
        for c in seg_g.childOccurrences:
            if not c.isLightBulbOn:
                continue
            if any(k in c.name.lower() for k in ("tube", "carrier", "drum", "turret", "flange")):
                cyl_radii_mm = []
                for b in c.bRepBodies:
                    for f in b.faces:
                        if f.geometry.objectType == "adsk::core::Cylinder":
                            r_mm = round(f.geometry.radius * 10.0, 2)
                            if 3.0 <= r_mm <= 30.0:
                                cyl_radii_mm.append(r_mm)
                if cyl_radii_mm:
                    wire_bores.append({
                        "part": c.name,
                        "min_cyl_dia_mm": round(min(cyl_radii_mm) * 2.0, 2),
                        "max_cyl_dia_mm": round(max(cyl_radii_mm) * 2.0, 2),
                    })

    cnt, errs, warns = _timeline_health(design)
    return {
        "floor_board_count": len(floor_boards),
        "board_overlaps": board_overlaps,
        "brep_pairs": pairs,
        "wire_bore_sample_count": len(wire_bores),
        "wire_bores": wire_bores[:15],
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def export_updated_steps_and_f3d(design: adsk.fusion.Design) -> dict:
    """Export updated base STEPs (canonical filenames) and local .f3d mirror."""
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    em = design.exportManager
    exported = {}

    step_targets = [
        ("Base_Plinth_and_J1_60T_Housing", PARTS_BASE / "base_plinth_and_j1_housing.step"),
        ("Base_Bottom_Plate", PARTS_BASE / "base_bottom_plate.step"),
        ("Base_Foot_Rail_Front", PARTS_BASE / "Base_Foot_Rail_Front.step"),
        ("Base_Foot_Rail_Rear", PARTS_BASE / "Base_Foot_Rail_Rear.step"),
    ]
    for prefix, out_path in step_targets:
        occ = _find_child(base_g, prefix)
        if not occ:
            raise RuntimeError(f"Missing Base occurrence for export: {prefix}")
        opts = em.createSTEPExportOptions(str(out_path), occ.component)
        ok = em.execute(opts)
        exported[out_path.name] = {"ok": bool(ok), "bytes": out_path.stat().st_size if out_path.is_file() else 0}

    f3d_path = CAD_DIR / "Armothy_UR_Coaxial_Modular_Full_6DOF.f3d"
    f3d_opts = em.createFusionArchiveExportOptions(str(f3d_path), root)
    ok_f3d = em.execute(f3d_opts)
    exported[f3d_path.name] = {"ok": bool(ok_f3d), "bytes": f3d_path.stat().st_size if f3d_path.is_file() else 0}

    return {"exported": exported}


def save_canonical_doc(design: adsk.fusion.Design, desc: str = "Phase 2 full-detail remediation") -> dict:
    """Return the completed saved cloud identity, never a pre-save version."""
    import time
    doc = design.parentDocument
    before = doc.dataFile.versionNumber if doc.dataFile else 0
    changed = doc.isModified
    if not doc.save(desc):
        raise RuntimeError("Canonical Fusion cloud save failed")
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        adsk.doEvents()
        data = doc.dataFile
        if (data and data.isComplete and not doc.isModified
                and (not changed or data.versionNumber > before)):
            version = data.versionNumber
            version_id = data.versionId
            if not version_id or not version_id.endswith(f"?version={version}"):
                raise RuntimeError("Saved Fusion cloud version number and ID disagree")
            return {"saved": True, "name": doc.name, "version": version,
                    "version_number": version, "version_id": version_id}
        time.sleep(0.05)
    raise RuntimeError("Fusion cloud save still pending; manifest provenance was not updated")


def capture_verification_views(design: adsk.fusion.Design, tag: str = "check") -> dict:
    app = adsk.core.Application.get()
    vp = app.activeViewport
    VIEW_DIR.mkdir(parents=True, exist_ok=True)
    orig_cam = vp.camera
    saved = {}
    views = {
        "iso": (adsk.core.Point3D.create(45.0, -55.0, 35.0), adsk.core.Point3D.create(0.0, 0.0, 12.0), adsk.core.Vector3D.create(0.0, 0.0, 1.0)),
        "plinth_minus_x": (adsk.core.Point3D.create(-38.0, -10.0, 6.0), adsk.core.Point3D.create(-8.0, -2.0, 2.0), adsk.core.Vector3D.create(0.0, 0.0, 1.0)),
        "plinth_top": (adsk.core.Point3D.create(0.0, -2.0, 42.0), adsk.core.Point3D.create(0.0, 0.0, 2.0), adsk.core.Vector3D.create(0.0, 1.0, 0.0)),
        "plinth_bottom": (adsk.core.Point3D.create(0.0, -10.0, -40.0), adsk.core.Point3D.create(0.0, 0.0, -1.5), adsk.core.Vector3D.create(0.0, 1.0, 0.0)),
    }
    try:
        for name, (eye, target, up) in views.items():
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.eye = eye
            cam.target = target
            cam.upVector = up
            vp.camera = cam
            vp.refresh()
            adsk.doEvents()
            out_path = VIEW_DIR / f"{tag}_{name}.png"
            vp.saveAsImageFile(str(out_path), 1024, 768)
            saved[name] = str(out_path)
    finally:
        orig_cam.isSmoothTransition = False
        vp.camera = orig_cam
        vp.refresh()
        adsk.doEvents()
    return {"saved": saved}


def inspect_plinth_cavity_for_pcb(design: adsk.fusion.Design) -> dict:
    """Measure exact interior cavity bounds of Base_Plinth_and_J1_60T_Housing and low-Z Hardware parts."""
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    hw_g = _top_group(root, "Hardware")
    plinth = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    horiz_faces = []
    vert_x_faces = []
    vert_y_faces = []
    if plinth and plinth.bRepBodies.count > 0:
        b = plinth.bRepBodies.item(0)
        for f in b.faces:
            if f.geometry.objectType != "adsk::core::Plane":
                continue
            bb = f.boundingBox
            x0, x1 = round(bb.minPoint.x * 10.0, 2), round(bb.maxPoint.x * 10.0, 2)
            y0, y1 = round(bb.minPoint.y * 10.0, 2), round(bb.maxPoint.y * 10.0, 2)
            z0, z1 = round(bb.minPoint.z * 10.0, 2), round(bb.maxPoint.z * 10.0, 2)
            area_mm2 = round(f.area * 100.0, 1)
            if abs(z1 - z0) < 0.05 and 3.0 <= z0 <= 70.0 and area_mm2 > 200.0:
                horiz_faces.append({"z": z0, "x": [x0, x1], "y": [y0, y1], "area_mm2": area_mm2})
            elif abs(x1 - x0) < 0.05 and z0 < 55.0 and area_mm2 > 200.0:
                vert_x_faces.append({"x": x0, "y": [y0, y1], "z": [z0, z1], "area_mm2": area_mm2})
            elif abs(y1 - y0) < 0.05 and z0 < 55.0 and area_mm2 > 200.0:
                vert_y_faces.append({"y": y0, "x": [x0, x1], "z": [z0, z1], "area_mm2": area_mm2})
    low_hw = []
    high_hw = []
    if hw_g:
        for c in hw_g.childOccurrences:
            if not c.isLightBulbOn:
                continue
            bb = _bb_mm(c)
            if bb and bb["z"][0] < 70.0:
                low_hw.append({"name": c.name, "bb_mm": bb})
            if bb and bb["z"][1] > 650.0:
                high_hw.append({"name": c.name, "bb_mm": bb})
    return {
        "horiz_faces": sorted(horiz_faces, key=lambda d: d["z"]),
        "vert_x_faces": sorted(vert_x_faces, key=lambda d: d["x"]),
        "vert_y_faces": sorted(vert_y_faces, key=lambda d: d["y"]),
        "low_z_hardware": low_hw,
        "high_z_hardware": high_hw,
    }


def import_and_mount_carrier_pcb(design: adsk.fusion.Design) -> dict:
    """Import Armothy Carrier PCB STEP into Electronics:1, mount on 4x M3 standoffs on
    Base_Bottom_Plate:1 at X=[-38,+106], Y=[-65,+23], Z_bottom=9.2 mm, seat ESP32 & 6x A4988
    on its sockets, relocate ADXL345_0x53_Base to open floor pocket, and hide superseded
    Star_GND_Power_Bus_Block & VMOT_100uF_Decoupling_Cap_Bank."""
    app = adsk.core.Application.get()
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    base_g = _top_group(root, "Base")
    bottom_occ = _find_child(base_g, "Base_Bottom_Plate")
    if not elec_g or not bottom_occ:
        raise RuntimeError("Missing Electronics or Base_Bottom_Plate occurrence")

    step_path = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier" / "fab" / "armothy_carrier.step"
    if not step_path.is_file():
        raise RuntimeError(f"Missing Carrier PCB STEP file: {step_path}")

    # 1) Hide old STEP import (v1) if present (NEVER deleteMe!) and import fresh full-detail STEP as Armothy_Carrier_PCB_v2
    old_pcb = _find_child(elec_g, "Armothy_Carrier_PCB_v1", visible_only=False)
    if old_pcb is not None:
        old_pcb.isLightBulbOn = False

    pcb_occ = _find_child(elec_g, "Armothy_Carrier_PCB_v2", visible_only=False)
    if pcb_occ is None:
        before_names = {c.name for c in elec_g.childOccurrences}
        im = app.importManager
        opts = im.createSTEPImportOptions(str(step_path))
        im.importToTarget2(opts, elec_g.component)
        for c in elec_g.childOccurrences:
            if c.name not in before_names:
                pcb_occ = c
                break
        if pcb_occ is None:
            raise RuntimeError("STEP import did not create a new occurrence in Electronics:1")
        try:
            pcb_occ.component.name = "Armothy_Carrier_PCB_v2"
        except Exception:
            pass
    pcb_occ.isLightBulbOn = True

    # 2) Position Carrier PCB using the ACTUAL FR-4 board body (NOT through-hole pin tips!)
    #    so the FR-4 bottom face rests DEAD FLUSH at Z = 9.20 mm on top of the 4x M3 standoffs!
    def _find_fr4_bb(occ):
        stack = [occ]
        while stack:
            cur = stack.pop()
            for i in range(cur.bRepBodies.count):
                b = cur.bRepBodies.item(i)
                bb = _bb_mm(b)
                if bb and bb["dx"] > 135.0 and bb["dy"] > 80.0 and bb["dz"] < 3.0:
                    return bb
            for ch in cur.childOccurrences:
                stack.append(ch)
        return _bb_mm(occ)

    # Permanently suppress stale V1 rigid joints (unsuppressing an old AsBuiltJoint reverts transform2!)
    stale_joint_names = {
        "Rigid_Armothy_Carrier_PCB",
        "Rigid_A4988_StepSticks_On_PCB",
        "Rigid_ESP32_On_Carrier_PCB",
        "Rigid_ADXL345_Base_Relocated",
        "Rigid_Armothy_Carrier_PCB_V2",
        "Rigid_A4988_StepSticks_On_PCB_V2",
        "Rigid_ESP32_On_Carrier_PCB_V2",
        "Rigid_ADXL345_Base_Relocated_V2",
    }
    for j in list(root.allAsBuiltJoints):
        if j.name in stale_joint_names:
            j.isSuppressed = True

    pcb_occ.isGrounded = False
    bb_pcb = _bb_mm(pcb_occ)
    if bb_pcb["dz"] > 50.0 and bb_pcb["dy"] < 40.0:
        t = pcb_occ.transform2.copy()
        rot_x = adsk.core.Matrix3D.create()
        rot_x.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
        t.transformBy(rot_x)
        pcb_occ.transform2 = t

    fr4_bb = _find_fr4_bb(pcb_occ)
    target_cx = 34.0   # X = [-38.0, +106.0]
    target_cy = -21.0  # Y = [-65.0, +23.0]
    target_fr4_z0 = 9.20  # FR-4 bottom face flush on 5.0 mm standoffs (Z=4.20..9.20 mm)
    cur_cx = 0.5 * (fr4_bb["x"][0] + fr4_bb["x"][1])
    cur_cy = 0.5 * (fr4_bb["y"][0] + fr4_bb["y"][1])
    cur_z0 = fr4_bb["z"][0]
    if abs(target_cx - cur_cx) > 0.02 or abs(target_cy - cur_cy) > 0.02 or abs(target_fr4_z0 - cur_z0) > 0.02:
        t = pcb_occ.transform2.copy()
        t.translation = adsk.core.Vector3D.create(
            t.translation.x + (target_cx - cur_cx) / 10.0,
            t.translation.y + (target_cy - cur_cy) / 10.0,
            t.translation.z + (target_fr4_z0 - cur_z0) / 10.0,
        )
        pcb_occ.transform2 = t
    fr4_bb = _find_fr4_bb(pcb_occ)

    # Measure exact top face of the 1x8 and 1x19 female header sockets AFTER seating FR-4 flush
    sock_z_top = 19.31
    stack = [pcb_occ]
    while stack:
        cur = stack.pop()
        for ch in cur.childOccurrences:
            nm = ch.name.lower()
            if "pinsocket_1x08" in nm or "pinsocket_1x19" in nm:
                sbb = _bb_mm(ch)
                if sbb:
                    sock_z_top = sbb["z"][1]
                    break
            stack.append(ch)

    # 3) Hide superseded discrete blocks now integrated onto the Carrier PCB (NEVER deleteMe!)
    for old_name in ("Star_GND_Power_Bus_Block", "VMOT_100uF_Decoupling_Cap_Bank"):
        old_occ = _find_child(elec_g, old_name, visible_only=False)
        if old_occ:
            old_occ.isLightBulbOn = False

    # 4) Relocate ADXL345_0x53_Base to open floor pocket X=[92,112], Y=[30,45], Z=4.2 mm
    adxl_occ = _find_child(elec_g, "ADXL345_0x53_Base")
    if adxl_occ:
        adxl_occ.isGrounded = False
        for j in list(root.allAsBuiltJoints) + list(root.allJoints):
            try:
                if (j.occurrenceOne and j.occurrenceOne.name == adxl_occ.name) or (j.occurrenceTwo and j.occurrenceTwo.name == adxl_occ.name):
                    j.isSuppressed = True
            except Exception:
                pass
        bb_a = _bb_mm(adxl_occ)
        cx_a = 0.5 * (bb_a["x"][0] + bb_a["x"][1])
        cy_a = 0.5 * (bb_a["y"][0] + bb_a["y"][1])
        z0_a = bb_a["z"][0]
        ta = adxl_occ.transform2.copy()
        ta.translation = adsk.core.Vector3D.create(
            ta.translation.x + (102.0 - cx_a) / 10.0,
            ta.translation.y + (37.5 - cy_a) / 10.0,
            ta.translation.z + (4.2 - z0_a) / 10.0,
        )
        adxl_occ.transform2 = ta

    # 5) Seat ESP32_DevKit:1 onto U1A/U1B sockets (center X=-7.80, Y=-4.64, Z_bottom=19.3 mm, long axis along Y)
    esp_occ = _find_child(elec_g, "ESP32_DevKit")
    if esp_occ:
        esp_occ.isGrounded = False
        for j in list(root.allAsBuiltJoints) + list(root.allJoints):
            try:
                if (j.occurrenceOne and j.occurrenceOne.name == esp_occ.name) or (j.occurrenceTwo and j.occurrenceTwo.name == esp_occ.name):
                    j.isSuppressed = True
            except Exception:
                pass
        bb_e = _bb_mm(esp_occ)
        # Rotate 90 deg around Z if currently wider in X than Y
        if bb_e["dx"] > bb_e["dy"]:
            te = esp_occ.transform2.copy()
            cx_e = 0.5 * (bb_e["x"][0] + bb_e["x"][1]) / 10.0
            cy_e = 0.5 * (bb_e["y"][0] + bb_e["y"][1]) / 10.0
            cz_e = bb_e["z"][0] / 10.0
            rot_z = adsk.core.Matrix3D.create()
            rot_z.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(cx_e, cy_e, cz_e))
            te.transformBy(rot_z)
            esp_occ.transform2 = te
            bb_e = _bb_mm(esp_occ)
        cx_e = 0.5 * (bb_e["x"][0] + bb_e["x"][1])
        cy_e = 0.5 * (bb_e["y"][0] + bb_e["y"][1])
        z0_e = bb_e["z"][0]
        te = esp_occ.transform2.copy()
        te.translation = adsk.core.Vector3D.create(
            te.translation.x + (-7.80 - cx_e) / 10.0,
            te.translation.y + (-4.64 - cy_e) / 10.0,
            te.translation.z + (sock_z_top - z0_e) / 10.0,
        )
        esp_occ.transform2 = te

    # 6) Hide superseded 26.7x24.2 mm A4988 breakout-shield carriers (our Carrier PCB replaces those shields!)
    #    and seat 6x true-scale 15.24x20.32 mm A4988 StepSticks + 9x9x5 mm heatsinks DEAD FLUSH on sock_z_top!
    for drv in elec_g.childOccurrences:
        if "42 Correct A4988" in drv.name:
            drv.isLightBulbOn = False

    a4988_bbs = []
    sticks_occ = _find_child(elec_g, "A4988_StepSticks_J1_to_J6", visible_only=False)
    if sticks_occ is None:
        new_occ = elec_g.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        new_occ.component.name = "A4988_StepSticks_J1_to_J6"
        sc = new_occ.component
        for idx in range(6):
            cx = 15.55 + idx * 16.0
            cy = -3.39
            _add_box_body(sc, cx - 7.62, cx + 7.62, cy - 10.16, cy + 10.16, sock_z_top, sock_z_top + 1.6, f"A4988_J{idx+1}_PCB")
            _add_box_body(sc, cx - 4.5, cx + 4.5, cy - 4.5, cy + 4.5, sock_z_top + 1.6, sock_z_top + 6.6, f"A4988_J{idx+1}_Heatsink")
        sticks_occ = _find_child(elec_g, "A4988_StepSticks_J1_to_J6", visible_only=False)
    else:
        sticks_occ.isGrounded = False
        bb_s = _bb_mm(sticks_occ)
        if abs(bb_s["z"][0] - sock_z_top) > 0.02:
            ts = sticks_occ.transform2.copy()
            ts.translation = adsk.core.Vector3D.create(
                ts.translation.x,
                ts.translation.y,
                ts.translation.z + (sock_z_top - bb_s["z"][0]) / 10.0,
            )
            sticks_occ.transform2 = ts
    sticks_occ.isLightBulbOn = True
    a4988_bbs.append({"name": sticks_occ.name, "bb_mm": _bb_mm(sticks_occ)})

    # 6b) Add 4x M3x8 pan-head mounting screws clamping the FR-4 board (Z=10.71 mm top) to the 4x standoffs
    hw_g = _top_group(root, "Hardware")
    fast_occ = _find_child(hw_g, "Plinth_and_Joint_Fasteners")
    if fast_occ:
        fc = fast_occ.component
        fr4_top = fr4_bb["z"][1]
        for idx, (sx_mm, sy_mm) in enumerate(((-32.0, 19.0), (102.0, 19.0), (-32.0, -61.0), (102.0, -61.0)), 1):
            sname = f"M3_Carrier_PCB_Screw_{idx}"
            if not any(b.name == sname for b in fc.bRepBodies):
                _add_cyl_body(fc, sx_mm, sy_mm, 1.45, 5.0, fr4_top, sname)
                _add_cyl_body(fc, sx_mm, sy_mm, 2.75, fr4_top, fr4_top + 2.0, f"{sname}_Head")

    # ALWAYS Capture Position before locking asBuiltJoints!
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    # Create fresh V3 rigid joints at the exact flush post-snapshot positions (keep stale joints suppressed!)
    existing_by_name = {j.name: j for j in root.allAsBuiltJoints}
    for jname, occ_a, occ_b in (
        ("Rigid_Armothy_Carrier_PCB_V3", pcb_occ, bottom_occ),
        ("Rigid_A4988_StepSticks_On_PCB_V3", sticks_occ, pcb_occ),
        ("Rigid_ESP32_On_Carrier_PCB_V3", esp_occ, pcb_occ),
        ("Rigid_ADXL345_Base_Relocated_V3", adxl_occ, bottom_occ),
    ):
        if occ_a and occ_b and jname not in existing_by_name:
            j_in = root.asBuiltJoints.createInput(occ_a, occ_b, None)
            j_in.setAsRigidJointMotion()
            j = root.asBuiltJoints.add(j_in)
            j.name = jname

    # 7) Add 4x printed M3 Carrier PCB standoffs (Z=4.2..9.2 mm, Ø6.8 mm OD, Ø2.9 mm pilot bore) on Base_Bottom_Plate
    bp_comp = bottom_occ.component
    bp_body = bp_comp.bRepBodies.item(0)
    standoff_coords_cm = [(-3.2, 1.9), (10.2, 1.9), (-3.2, -6.1), (10.2, -6.1)]
    if not any(f.name == "Carrier_PCB_M3_Standoffs" for f in bp_comp.features.extrudeFeatures):
        sk_boss = bp_comp.sketches.add(bp_comp.xYConstructionPlane)
        for sx, sy in standoff_coords_cm:
            sk_boss.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(sx, sy, 0.0), 0.34)
        profs = adsk.core.ObjectCollection.create()
        for i in range(sk_boss.profiles.count):
            profs.add(sk_boss.profiles.item(i))
        ext_in = bp_comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
        )
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(0.4))
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.52))
        ext_in.participantBodies = [bp_body]
        f_boss = bp_comp.features.extrudeFeatures.add(ext_in)
        f_boss.name = "Carrier_PCB_M3_Standoffs"

        # Cut Ø2.9 mm M3 pilot bores (Z=4.2..9.2 mm)
        sk_hole = bp_comp.sketches.add(bp_comp.xYConstructionPlane)
        for sx, sy in standoff_coords_cm:
            sk_hole.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(sx, sy, 0.0), 0.145)
        hprofs = adsk.core.ObjectCollection.create()
        for i in range(sk_hole.profiles.count):
            hprofs.add(sk_hole.profiles.item(i))
        h_in = bp_comp.features.extrudeFeatures.createInput(
            hprofs, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        h_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(0.42))
        h_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.55))
        h_in.participantBodies = [bp_body]
        f_hole = bp_comp.features.extrudeFeatures.add(h_in)
        f_hole.name = "Carrier_PCB_M3_Standoff_Bores"

    cnt, errs, warns = _timeline_health(design)
    return {
        "pcb_bb_mm": _bb_mm(pcb_occ),
        "fr4_bb_mm": fr4_bb,
        "sock_z_top_mm": sock_z_top,
        "esp32_bb_mm": _bb_mm(esp_occ) if esp_occ else None,
        "adxl_bb_mm": _bb_mm(adxl_occ) if adxl_occ else None,
        "a4988_bbs": a4988_bbs,
        "bottom_plate_bodies": bp_comp.bRepBodies.count,
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def verify_carrier_pcb_fit(design: adsk.fusion.Design) -> dict:
    """Run live B-Rep interference checks on the mounted Carrier PCB & relocated boards,
    and capture close-up open-plinth and assembled verification views."""
    app = adsk.core.Application.get()
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    elec_g = _top_group(root, "Electronics")
    plinth = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    bottom = _find_child(base_g, "Base_Bottom_Plate")
    pcb = _find_child(elec_g, "Armothy_Carrier_PCB_v2") or _find_child(elec_g, "Armothy_Carrier_PCB_v1")
    pi5 = _find_child(elec_g, "existing_populated_pi")
    uln = _find_child(elec_g, "ULN2003_Gripper_Driver")
    fan = _find_child(elec_g, "A4988_Cooling_Fan_4010")
    esp = _find_child(elec_g, "ESP32_DevKit")
    adxl = _find_child(elec_g, "ADXL345_0x53_Base")
    lm_list = [c for c in elec_g.childOccurrences if c.isLightBulbOn and "40 Saved LM2596" in c.name]

    def _pair_int(a, b) -> float:
        if not a or not b:
            return -1.0
        col = adsk.core.ObjectCollection.create()
        col.add(a)
        col.add(b)
        inp = design.createInterferenceInput(col)
        inp.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(inp)
        vol = 0.0
        for k in range(res.count):
            try:
                it = res.item(k)
                e1 = it.entityOne.assemblyContext
                e2 = it.entityTwo.assemblyContext
                # Ignore intra-component self-interference (e.g. pin inside hole in imported STEP)
                p1 = e1.fullPathName.split("+")[0:2] if e1 else []
                p2 = e2.fullPathName.split("+")[0:2] if e2 else []
                if p1 == p2:
                    continue
                vol += it.interferenceBody.volume * 1000.0
            except Exception:
                pass
        return round(vol, 3)

    pairs = {
        "pcb_vs_plinth_mm3": _pair_int(pcb, plinth),
        "pcb_vs_bottom_plate_mm3": _pair_int(pcb, bottom),
        "pcb_vs_pi5_mm3": _pair_int(pcb, pi5),
        "pcb_vs_uln2003_mm3": _pair_int(pcb, uln),
        "pcb_vs_fan_mm3": _pair_int(pcb, fan),
        "pcb_vs_lm2596_5v_mm3": _pair_int(pcb, lm_list[0]) if len(lm_list) >= 1 else -1.0,
        "pcb_vs_lm2596_3v3_mm3": _pair_int(pcb, lm_list[1]) if len(lm_list) >= 2 else -1.0,
        "esp32_vs_plinth_mm3": _pair_int(esp, plinth),
        "adxl_vs_plinth_mm3": _pair_int(adxl, plinth),
        "adxl_vs_lm2596_5v_mm3": _pair_int(adxl, lm_list[0]) if len(lm_list) >= 1 else -1.0,
    }

    # Capture clear interior bay views (temporarily hide plinth & upper arm segments, then restore!)
    vp = app.activeViewport
    VIEW_DIR.mkdir(parents=True, exist_ok=True)
    orig_cam = vp.camera
    saved = {}
    seg_g = _top_group(root, "Segment")
    grip_g = _top_group(root, "Grip")
    accent = _find_child(base_g, "Base_Yellow_Accent_Ring")
    sun = _find_child(base_g, "J1_12T_Sun_Gear")
    hide_list = [o for o in (plinth, seg_g, grip_g, accent, sun) if o is not None]
    orig_vis = [o.isLightBulbOn for o in hide_list]
    try:
        for o in hide_list:
            o.isLightBulbOn = False
        adsk.doEvents()
        open_views = {
            "pcb_bay_top": (adsk.core.Point3D.create(3.0, -1.0, 36.0), adsk.core.Point3D.create(3.0, -1.0, 1.5), adsk.core.Vector3D.create(0.0, 1.0, 0.0)),
            "pcb_bay_iso": (adsk.core.Point3D.create(18.0, -26.0, 16.0), adsk.core.Point3D.create(2.5, -1.5, 1.4), adsk.core.Vector3D.create(0.0, 0.0, 1.0)),
            "pcb_bay_side": (adsk.core.Point3D.create(3.5, -24.0, 2.2), adsk.core.Point3D.create(3.5, -2.0, 1.4), adsk.core.Vector3D.create(0.0, 0.0, 1.0)),
        }
        for name, (eye, target, up) in open_views.items():
            cam = vp.camera
            cam.isSmoothTransition = False
            cam.eye = eye
            cam.target = target
            cam.upVector = up
            vp.camera = cam
            vp.refresh()
            adsk.doEvents()
            p = VIEW_DIR / f"{name}.png"
            vp.saveAsImageFile(str(p), 1200, 900)
            saved[name] = str(p)
    finally:
        for o, v in zip(hide_list, orig_vis):
            o.isLightBulbOn = v
        orig_cam.isSmoothTransition = False
        vp.camera = orig_cam
        vp.refresh()
        adsk.doEvents()

    cnt, errs, warns = _timeline_health(design)
    return {
        "brep_pairs": pairs,
        "views": saved,
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def inspect_pcb_and_plinth_exact(design: adsk.fusion.Design) -> dict:
    """Inspect exact world bounding boxes of the FR-4 PCB body, 1x8 & 1x19 female header sockets
    inside Armothy_Carrier_PCB_v1, and every body in Plinth_and_Joint_Fasteners:1."""
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    hw_g = _top_group(root, "Hardware")
    pcb = _find_child(elec_g, "Armothy_Carrier_PCB_v2") or _find_child(elec_g, "Armothy_Carrier_PCB_v1")
    fr4_bb = None
    sock_1x8 = []
    sock_1x19 = []
    if pcb:
        # Walk all sub-occurrences & bodies inside pcb
        stack = [pcb]
        while stack:
            cur = stack.pop()
            for i in range(cur.bRepBodies.count):
                b = cur.bRepBodies.item(i)
                bb = _bb_mm(b)
                if not bb:
                    continue
                if bb["dx"] > 135.0 and bb["dy"] > 80.0 and bb["dz"] < 3.0:
                    fr4_bb = {"occ": cur.name, "body": b.name, "bb_mm": bb}
            for ch in cur.childOccurrences:
                nm = ch.name.lower()
                bb = _bb_mm(ch)
                if bb and ("pinsocket_1x08" in nm or (1.5 <= bb["dx"] <= 4.0 and 18.0 <= bb["dy"] <= 23.0 and bb["dz"] >= 7.0)):
                    sock_1x8.append({"name": ch.name, "bb_mm": bb})
                elif bb and ("pinsocket_1x19" in nm or (1.5 <= bb["dx"] <= 4.0 and 45.0 <= bb["dy"] <= 52.0 and bb["dz"] >= 7.0)):
                    sock_1x19.append({"name": ch.name, "bb_mm": bb})
                stack.append(ch)
    sock_1x8.sort(key=lambda d: d["bb_mm"]["x"][0])
    sock_1x19.sort(key=lambda d: d["bb_mm"]["x"][0])

    fasteners = []
    fast_occ = _find_child(hw_g, "Plinth_and_Joint_Fasteners")
    if fast_occ:
        for i in range(fast_occ.bRepBodies.count):
            b = fast_occ.bRepBodies.item(i)
            fasteners.append({"name": b.name, "visible": b.isLightBulbOn, "bb_mm": _bb_mm(b)})

    return {
        "pcb_full_bb": _bb_mm(pcb) if pcb else None,
        "fr4_body": fr4_bb,
        "sock_1x8_count": len(sock_1x8),
        "sock_1x8": sock_1x8,
        "sock_1x19_count": len(sock_1x19),
        "sock_1x19": sock_1x19,
        "fasteners": fasteners,
    }


def render_docs_media(design: adsk.fusion.Design, out_dir_str: str | None = None) -> dict:
    """Capture fresh canonical Armothy 6-DOF documentation renders from live Fusion 360.

    Removes previous generated armothy-*.png files in out_dir (preserving user source art
    such as 'Armothy copy.jpg') before capturing the latest views. Restores all visibility,
    section analysis, and camera state before returning.
    """
    app = adsk.core.Application.get()
    vp = app.activeViewport
    root = design.rootComponent
    out_dir = Path(out_dir_str).resolve() if out_dir_str else (REPO_ROOT / ".armothy-runtime" / "docs-media-staging")
    if REPO_ROOT.resolve() not in out_dir.parents and out_dir != REPO_ROOT.resolve():
        raise RuntimeError(f"Refusing to write outside repo: {out_dir}")
    out_dir.mkdir(parents=True, exist_ok=True)

    generated_names = [
        "armothy-6dof-hero.png",
        "armothy-6dof-hero-cutout.png",
        "armothy-6dof-reach-pose.png",
        "armothy-6dof-banner.png",
        "armothy-6dof-banner-cutout.png",
        "armothy-6dof-yz-section.png",
        "armothy-plinth-electronics-iso.png",
        "armothy-plinth-electronics-top.png",
        "armothy-wrist-gripper-closeup.png",
    ]
    for fn in generated_names:
        p = out_dir / fn
        if p.exists():
            p.unlink()

    base_g = _top_group(root, "Base")
    seg_g = _top_group(root, "Segment")
    grip_g = _top_group(root, "Grip")
    hw_g = _top_group(root, "Hardware")
    elec_g = _top_group(root, "Electronics")
    plinth = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    accent = _find_child(base_g, "Base_Yellow_Accent_Ring")
    sun = _find_child(base_g, "J1_12T_Sun_Gear")
    adxl_upper = _find_child(elec_g, "ADXL345_0x1D_Upper_Arm") if elec_g else None

    def _snap(eye, target, up, fname, w=1600, h=1200, view_extents: float | None = None):
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.eye = eye
        cam.target = target
        cam.upVector = up
        if view_extents is not None:
            cam.viewExtents = view_extents
        vp.camera = cam
        vp.refresh()
        adsk.doEvents()
        p = out_dir / fname
        vp.saveAsImageFile(str(p), w, h)
        return str(p)

    joints = _get_arm_joints(root)
    orig_pose = {k: math.degrees(j.jointMotion.rotationValue) for k, j in joints.items() if hasattr(j.jointMotion, "rotationValue")}
    orig_cam = vp.camera
    saved = {}
    toggle_list = [o for o in (plinth, seg_g, grip_g, accent, sun, adxl_upper) if o is not None]
    slew_bolts = []
    if hw_g is not None:
        for ch in hw_g.childOccurrences:
            if "Plinth_and_Joint_Fasteners" not in ch.name:
                toggle_list.append(ch)
            else:
                for bi in range(ch.component.bRepBodies.count):
                    b = ch.component.bRepBodies.item(bi)
                    if b.name.startswith("M5_Base_Slew_Bolt"):
                        slew_bolts.append((b, b.isLightBulbOn))
    orig_vis = [o.isLightBulbOn for o in toggle_list]
    saved_jvis = _set_all_joints_visibility(root, False)
    # Turn OFF any pre-existing user Section Analysis so non-section renders are 100% solid!
    for i in range(design.analyses.sectionAnalyses.count):
        try:
            design.analyses.sectionAnalyses.item(i).isLightBulbOn = False
        except Exception:
            pass
    design.analyses.isLightBulbOn = False
    sec_analysis = None
    try:
        # 1) Articulated 6-DOF hero shot (clean studio pose, full robot filling frame with margin)
        _set_joint_deg(joints, {"J1": 25.0, "J2": 28.0, "J3": -58.0, "J4": 30.0, "J5": 20.0, "J6": 0.0, "GRIP": 80.0})
        adsk.doEvents()
        saved["armothy-6dof-hero.png"] = _snap(
            adsk.core.Point3D.create(120.0, -155.0, 68.0),
            adsk.core.Point3D.create(0.0, 0.0, 33.5),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            "armothy-6dof-hero.png",
            view_extents=110.0,
        )

        # 1b) Dynamic opposite-reach articulated pose (full robot filling frame with margin)
        _set_joint_deg(joints, {"J1": -35.0, "J2": -22.0, "J3": 65.0, "J4": -40.0, "J5": -30.0, "J6": 45.0, "GRIP": 135.0})
        adsk.doEvents()
        saved["armothy-6dof-reach-pose.png"] = _snap(
            adsk.core.Point3D.create(120.0, -155.0, 68.0),
            adsk.core.Point3D.create(0.0, 0.0, 33.5),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            "armothy-6dof-reach-pose.png",
            view_extents=110.0,
        )

        # 1c) Iconic wide front-on banner pose (reaching left, elbow high, gripper pointing straight down!)
        _set_joint_deg(joints, {"J1": 0.0, "J2": -62.0, "J3": -58.0, "J4": 30.0, "J5": -90.0, "J6": 90.0, "GRIP": 0.0})
        adsk.doEvents()
        saved["armothy-6dof-banner.png"] = _snap(
            adsk.core.Point3D.create(-14.0, -140.0, 24.0),
            adsk.core.Point3D.create(-14.0, 0.0, 16.0),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            "armothy-6dof-banner.png",
            w=1920,
            h=900,
            view_extents=48.0,
        )

        # Restore upright zero pose for wrist close-up & YZ cross-section
        _set_joint_deg(joints, orig_pose)
        adsk.doEvents()

        # 2) Wrist & gripper close-up (auto-framed around Grip bounding box)
        gbb = _bb_mm(grip_g) if grip_g else None
        if gbb:
            gx = 0.5 * (gbb["x"][0] + gbb["x"][1]) / 10.0
            gy = 0.5 * (gbb["y"][0] + gbb["y"][1]) / 10.0
            gz = 0.5 * (gbb["z"][0] + gbb["z"][1]) / 10.0
        else:
            gx, gy, gz = 0.0, 0.0, 62.0
        saved["armothy-wrist-gripper-closeup.png"] = _snap(
            adsk.core.Point3D.create(gx + 18.0, gy - 22.0, gz + 8.0),
            adsk.core.Point3D.create(gx, gy, gz - 3.0),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            "armothy-wrist-gripper-closeup.png",
            view_extents=22.0,
        )

        # 3) Full-height YZ cross-section (native Fusion sectionAnalyses on yZConstructionPlane)
        try:
            design.analyses.isLightBulbOn = True
            sa_in = design.analyses.sectionAnalyses.createInput(root.yZConstructionPlane, 0.0)
            sec_analysis = design.analyses.sectionAnalyses.add(sa_in)
            sec_analysis.isLightBulbOn = True
            adsk.doEvents()
        except Exception:
            sec_analysis = None
        saved["armothy-6dof-yz-section.png"] = _snap(
            adsk.core.Point3D.create(250.0, 0.0, 36.3),
            adsk.core.Point3D.create(0.0, 0.0, 36.3),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            "armothy-6dof-yz-section.png",
            view_extents=155.0,
        )
        if sec_analysis is not None:
            try:
                sec_analysis.deleteMe()
            except Exception:
                pass
            sec_analysis = None
        design.analyses.isLightBulbOn = False

        # 4) Open-plinth electronics bay top-down & isometric cutaways (unobstructed view of Carrier PCB + all boards)
        for o in toggle_list:
            o.isLightBulbOn = False
        for b, _ in slew_bolts:
            b.isLightBulbOn = False
        adsk.doEvents()
        saved["armothy-plinth-electronics-top.png"] = _snap(
            adsk.core.Point3D.create(0.0, -0.5, 55.0),
            adsk.core.Point3D.create(0.0, -0.5, 1.0),
            adsk.core.Vector3D.create(0.0, 1.0, 0.0),
            "armothy-plinth-electronics-top.png",
            view_extents=25.0,
        )
        saved["armothy-plinth-electronics-iso.png"] = _snap(
            adsk.core.Point3D.create(24.0, -34.0, 22.0),
            adsk.core.Point3D.create(0.0, 0.0, 0.5),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            "armothy-plinth-electronics-iso.png",
            view_extents=28.0,
        )
    finally:
        if sec_analysis is not None:
            try:
                sec_analysis.deleteMe()
            except Exception:
                pass
        _set_joint_deg(joints, orig_pose)
        _restore_joints_visibility(saved_jvis)
        for o, v in zip(toggle_list, orig_vis):
            o.isLightBulbOn = v
        for b, v in slew_bolts:
            b.isLightBulbOn = v
        orig_cam.isSmoothTransition = False
        vp.camera = orig_cam
        vp.refresh()
        adsk.doEvents()

    cnt, errs, warns = _timeline_health(design)
    return {"saved": saved, "timeline_count": cnt, "timeline_errors": errs, "timeline_warnings": warns}


def import_real_esp32_from_project(design: adsk.fusion.Design, project_hint: str = "WSS-POC-1") -> dict:
    """Locate the real ESP32 component in Fusion Cloud project/folder matching project_hint
    (default 'WSS-POC-1'), insert into Electronics:1, hide placeholder ESP32_DevKit:1,
    seat squarely onto U1A/U1B on Armothy_Carrier_PCB_v2, and lock rigid joint."""
    app = adsk.core.Application.get()
    root = design.rootComponent
    elec_g = _top_group(root, "Electronics")
    pcb_occ = _find_child(elec_g, "Armothy_Carrier_PCB_v2") or _find_child(elec_g, "Armothy_Carrier_PCB_v1")
    if not elec_g or not pcb_occ:
        raise RuntimeError("Missing Electronics or Armothy_Carrier_PCB occurrence")

    # 1) Search Fusion Cloud projects & folders for project_hint and ESP32 file
    found_files = []
    def _walk_folder(folder, path_str, depth=0):
        if depth > 4:
            return
        try:
            for i in range(folder.dataFiles.count):
                df = folder.dataFiles.item(i)
                nm = df.name
                if "esp32" in nm.lower() or "esp-32" in nm.lower() or "devkit" in nm.lower():
                    found_files.append((path_str + "/" + nm, df))
            for i in range(folder.dataFolders.count):
                sub = folder.dataFolders.item(i)
                _walk_folder(sub, path_str + "/" + sub.name, depth + 1)
        except Exception:
            pass

    proj_names = []
    for i in range(app.data.dataProjects.count):
        p = app.data.dataProjects.item(i)
        proj_names.append(p.name)
        if project_hint.lower() in p.name.lower():
            _walk_folder(p.rootFolder, p.name)
    # Also check subfolders named project_hint inside active project if not found yet
    if not found_files and app.data.activeProject:
        rf = app.data.activeProject.rootFolder
        for i in range(rf.dataFolders.count):
            sub = rf.dataFolders.item(i)
            if project_hint.lower() in sub.name.lower():
                _walk_folder(sub, f"{app.data.activeProject.name}/{sub.name}")

    if not found_files:
        return {"found": False, "projects_seen": proj_names, "matches": []}

    chosen_path, chosen_df = found_files[0]

    # 2) Insert into Electronics:1 (idempotent if already inserted)
    real_esp = None
    for c in elec_g.childOccurrences:
        if chosen_df.name.lower() in c.name.lower() and c.name != "ESP32_DevKit:1":
            real_esp = c
            break
    if real_esp is None:
        real_esp = elec_g.component.occurrences.addByInsert(chosen_df, adsk.core.Matrix3D.create(), True)
        adsk.doEvents()
        for c in elec_g.childOccurrences:
            if chosen_df.name.lower() in c.name.lower() and c.name != "ESP32_DevKit:1":
                real_esp = c
                break

    # Suppress any stale rigid joint on real_esp before moving
    for j in list(root.allAsBuiltJoints):
        if j.name in ("Rigid_Real_ESP32_On_Carrier_PCB", "Rigid_Real_ESP32_On_Carrier_PCB_V2"):
            j.isSuppressed = True

    # Hide placeholder green block ESP32_DevKit:1 (NEVER deleteMe!)
    old_esp = _find_child(elec_g, "ESP32_DevKit", visible_only=False)
    if old_esp and old_esp.name != real_esp.name:
        old_esp.isLightBulbOn = False
    real_esp.isLightBulbOn = True

    # Helper to compute union bounding box across all visible bodies inside real_esp
    def _deep_bb_mm(occ):
        xs, ys, zs = [], [], []
        st = [occ]
        while st:
            cur = st.pop()
            for i in range(cur.bRepBodies.count):
                b = cur.bRepBodies.item(i)
                if b.isLightBulbOn:
                    bb_b = _bb_mm(b)
                    if bb_b and (bb_b["dx"] > 0.01 or bb_b["dy"] > 0.01 or bb_b["dz"] > 0.01):
                        xs.extend(bb_b["x"]); ys.extend(bb_b["y"]); zs.extend(bb_b["z"])
            for ch in cur.childOccurrences:
                if ch.isLightBulbOn:
                    st.append(ch)
        if not xs:
            return _bb_mm(occ)
        return {
            "x": [round(min(xs), 2), round(max(xs), 2)],
            "y": [round(min(ys), 2), round(max(ys), 2)],
            "z": [round(min(zs), 2), round(max(zs), 2)],
            "dx": round(max(xs) - min(xs), 2),
            "dy": round(max(ys) - min(ys), 2),
            "dz": round(max(zs) - min(zs), 2),
        }

    # 3) Measure exact U1A/U1B socket center & top Z on Armothy_Carrier_PCB_v2
    u_bbs = []
    stack = [pcb_occ]
    while stack:
        cur = stack.pop()
        for ch in cur.childOccurrences:
            if "pinsocket_1x19" in ch.name.lower():
                bb = _bb_mm(ch)
                if bb:
                    u_bbs.append(bb)
            stack.append(ch)
    if u_bbs:
        u_cx = 0.5 * (min(b["x"][0] for b in u_bbs) + max(b["x"][1] for b in u_bbs))
        u_cy = 0.5 * (min(b["y"][0] for b in u_bbs) + max(b["y"][1] for b in u_bbs))
        u_z_top = max(b["z"][1] for b in u_bbs)
    else:
        u_cx, u_cy, u_z_top = -7.80, -4.64, 19.30

    # Orient real ESP32 flat in XY with long axis along Y (~55 mm in Y, ~28 mm in X)
    real_esp.isGrounded = False
    bb = _deep_bb_mm(real_esp)
    # If standing upright (dz > dx and dz > dy), lay flat into XY
    if bb["dz"] > bb["dx"] and bb["dz"] > bb["dy"]:
        t = real_esp.transform2.copy()
        rot = adsk.core.Matrix3D.create()
        rot.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
        t.transformBy(rot)
        real_esp.transform2 = t
        bb = _deep_bb_mm(real_esp)
    # If wider in X than Y, rotate 90 deg around Z so long axis runs along Y
    if bb["dx"] > bb["dy"]:
        t = real_esp.transform2.copy()
        cx = 0.5 * (bb["x"][0] + bb["x"][1]) / 10.0
        cy = 0.5 * (bb["y"][0] + bb["y"][1]) / 10.0
        cz = bb["z"][0] / 10.0
        rot = adsk.core.Matrix3D.create()
        rot.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(cx, cy, cz))
        t.transformBy(rot)
        real_esp.transform2 = t
        bb = _deep_bb_mm(real_esp)

    # Seat pins/bottom cleanly onto U1A/U1B (if pins extend ~6 mm down, insert ~5.5 mm into the 8.5 mm female header)
    cx = 0.5 * (bb["x"][0] + bb["x"][1])
    cy = 0.5 * (bb["y"][0] + bb["y"][1])
    z0 = bb["z"][0]
    pin_insert_mm = 5.5 if bb["dz"] > 10.0 else 0.0
    t = real_esp.transform2.copy()
    t.translation = adsk.core.Vector3D.create(
        t.translation.x + (u_cx - cx) / 10.0,
        t.translation.y + (u_cy - cy) / 10.0,
        t.translation.z + ((u_z_top - pin_insert_mm) - z0) / 10.0,
    )
    real_esp.transform2 = t

    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    jname = "Rigid_Real_ESP32_On_Carrier_PCB_V2"
    if not any(j.name == jname for j in root.allAsBuiltJoints):
        j_in = root.asBuiltJoints.createInput(real_esp, pcb_occ, None)
        j_in.setAsRigidJointMotion()
        j = root.asBuiltJoints.add(j_in)
        j.name = jname

    cnt, errs, warns = _timeline_health(design)
    return {
        "found": True,
        "chosen_path": chosen_path,
        "all_matches": [m[0] for m in found_files],
        "real_esp_name": real_esp.name,
        "real_esp_bb_mm": _deep_bb_mm(real_esp),
        "u1_target_mm": [round(u_cx, 2), round(u_cy, 2), round(u_z_top, 2)],
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def _set_all_joints_visibility(root: adsk.fusion.Component, visible: bool) -> list[tuple]:
    """Toggle joint, sketch, origin, and construction visibility across root and all subcomponents."""
    saved = []
    seen = set()
    comps = [root] + [occ.component for occ in root.allOccurrences]
    for c in comps:
        if id(c) in seen:
            continue
        seen.add(id(c))
        try:
            saved.append((
                c,
                c.isJointsFolderLightBulbOn,
                c.isSketchFolderLightBulbOn,
                c.isOriginFolderLightBulbOn,
                c.isConstructionFolderLightBulbOn,
            ))
            c.isJointsFolderLightBulbOn = visible
            c.isSketchFolderLightBulbOn = visible
            c.isOriginFolderLightBulbOn = visible
            c.isConstructionFolderLightBulbOn = visible
        except Exception:
            pass
    return saved


def _restore_joints_visibility(saved: list[tuple]) -> None:
    for c, jvis, svis, ovis, cvis in saved:
        try:
            c.isJointsFolderLightBulbOn = jvis
            c.isSketchFolderLightBulbOn = svis
            c.isOriginFolderLightBulbOn = ovis
            c.isConstructionFolderLightBulbOn = cvis
        except Exception:
            pass


def _get_arm_joints(root: adsk.fusion.Component) -> dict[str, adsk.fusion.Joint]:
    """Return the 7 actuated arm + gripper joints (checking BOTH allAsBuiltJoints & allJoints)."""
    mapping = {
        "J1": "J1 Base Yaw",
        "J2": "J2 Shoulder Pitch",
        "J3": "J3 Elbow Pitch",
        "J4": "J4 Wrist 1 Pitch",
        "J5": "J5 Wrist 2 Yaw",
        "J6": "J6 Wrist 3 Tool Roll",
        "GRIP": "Gripper Pinion",
    }
    found = {}
    for j in list(root.allAsBuiltJoints) + list(root.allJoints):
        for k, prefix in mapping.items():
            if k not in found and j.name.startswith(prefix):
                found[k] = j
                break
    return found


def _set_joint_deg(joints: dict, pose_deg: dict[str, float]) -> None:
    for k, deg in pose_deg.items():
        j = joints.get(k)
        if j and j.jointMotion and hasattr(j.jointMotion, "rotationValue"):
            j.jointMotion.rotationValue = math.radians(deg)


def style_pcb_black_and_orient_esp32(design: adsk.fusion.Design) -> dict:
    """Apply accurate appearances:
      - 6x A4988 StepStick PCBs -> Crimson Red, Heatsinks -> Brushed Silver Aluminum
      - A4988_Cooling_Fan_4010 -> Matte Black
      - (Carrier PCB FR-4 + soldermask already styled matte-black)"""
    app = adsk.core.Application.get()
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    elec_g = _top_group(root, "Electronics")
    plinth = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    black_app = plinth.bRepBodies.item(0).appearance if plinth else None

    # Create or reuse custom Crimson Red (A4988 PCB) and Brushed Silver (Heatsink) appearances
    def _get_or_make_color(name: str, r: int, g: int, b: int):
        existing = design.appearances.itemByName(name)
        if existing:
            return existing
        lib = app.materialLibraries.itemByName("Fusion Appearance Library")
        base_mat = None
        if lib:
            for cand in ("Paint - Enamel Glossy (Red)", "Plastic - Matte (White)", "Aluminum - Satin"):
                base_mat = lib.appearances.itemByName(cand)
                if base_mat:
                    break
        if base_mat is None and black_app is not None:
            base_mat = black_app
        new_app = design.appearances.addByCopy(base_mat, name)
        for p in new_app.appearanceProperties:
            if p.objectType == "adsk::core::ColorProperty" and ("color" in p.name.lower() or "diffuse" in p.name.lower()):
                try:
                    p.value = adsk.core.Color.create(r, g, b, 255)
                except Exception:
                    pass
        return new_app

    red_app = _get_or_make_color("Armothy_A4988_Crimson_Red", 198, 36, 36)
    silver_app = _get_or_make_color("Armothy_Heatsink_Aluminum", 195, 202, 210)

    styled = []
    sticks_occ = _find_child(elec_g, "A4988_StepSticks_J1_to_J6")
    if sticks_occ:
        for i in range(sticks_occ.bRepBodies.count):
            body = sticks_occ.bRepBodies.item(i)
            if "PCB" in body.name:
                body.appearance = red_app
                styled.append(f"{body.name}->red")
            elif "Heatsink" in body.name:
                body.appearance = silver_app
                styled.append(f"{body.name}->silver")

    fan_occ = _find_child(elec_g, "A4988_Cooling_Fan_4010")
    if fan_occ and black_app:
        for i in range(fan_occ.bRepBodies.count):
            b = fan_occ.bRepBodies.item(i)
            if b.isLightBulbOn:
                b.appearance = black_app
                styled.append(f"Fan/{b.name}->black")

    cnt, errs, warns = _timeline_health(design)
    return {"styled_bodies": styled, "timeline_errors": errs, "timeline_warnings": warns}


def render_motion_frames(design: adsk.fusion.Design, out_dir_str: str | None = None, frames: int = 36) -> dict:
    """Capture clean, joint-glyph-free motion frame sequences for endless looping GIFs:
      1) wave_frames/: full 6-DOF coordinated wave & reach loop
      2) gripper_frames/: J4-J6 wrist roll + 0-40 mm symmetric gripper cycle
    Always restores original joint poses, visibility, and camera in finally."""
    app = adsk.core.Application.get()
    vp = app.activeViewport
    root = design.rootComponent
    out_dir = Path(out_dir_str).resolve() if out_dir_str else (REPO_ROOT / ".armothy-runtime" / "docs-media-staging" / "_motion_frames")
    if REPO_ROOT.resolve() not in out_dir.parents and out_dir != REPO_ROOT.resolve():
        raise RuntimeError(f"Refusing to write outside repo: {out_dir}")
    wave_dir = out_dir / "wave"
    grip_dir = out_dir / "gripper"
    wave_dir.mkdir(parents=True, exist_ok=True)
    grip_dir.mkdir(parents=True, exist_ok=True)

    joints = _get_arm_joints(root)
    orig_pose = {k: math.degrees(j.jointMotion.rotationValue) for k, j in joints.items() if hasattr(j.jointMotion, "rotationValue")}
    orig_cam = vp.camera
    saved_jvis = _set_all_joints_visibility(root, False)
    for i in range(design.analyses.sectionAnalyses.count):
        try:
            design.analyses.sectionAnalyses.item(i).isLightBulbOn = False
        except Exception:
            pass
    design.analyses.isLightBulbOn = False
    try:
        # 1) Full 6-DOF coordinated wave & reach (seamless 360-deg phase loop, bold articulated sweep filling frame!)
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.eye = adsk.core.Point3D.create(110.0, -145.0, 54.0)
        cam.target = adsk.core.Point3D.create(-6.0, 0.0, 26.0)
        cam.upVector = adsk.core.Vector3D.create(0.0, 0.0, 1.0)
        cam.viewExtents = 92.0
        vp.camera = cam
        for i in range(frames):
            th = 2.0 * math.pi * i / frames
            _set_joint_deg(joints, {
                "J1": 40.0 * math.sin(th),
                "J2": -32.0 + 26.0 * math.sin(th),
                "J3": -52.0 - 22.0 * math.cos(th),
                "J4": 28.0 * math.sin(2.0 * th),
                "J5": -35.0 + 40.0 * math.cos(th),
                "J6": 70.0 * math.sin(th),
                "GRIP": 110.0 * (0.5 - 0.5 * math.cos(2.0 * th)),
            })
            adsk.doEvents()
            vp.refresh()
            vp.saveAsImageFile(str(wave_dir / f"frame_{i:03d}.png"), 1200, 900)

        # 2) Forearm + J4/J5/J6 wrist roll + symmetric 0..40 mm gripper cycle (centered around wrist + jaws)
        _set_joint_deg(joints, {"J1": 0.0, "J2": 20.0, "J3": -45.0, "J4": 25.0, "J5": 0.0, "J6": 0.0, "GRIP": 0.0})
        adsk.doEvents()
        grip_g = _top_group(root, "Grip")
        gbb = _bb_mm(grip_g) if grip_g else None
        gx = 0.5 * (gbb["x"][0] + gbb["x"][1]) / 10.0 if gbb else 0.0
        gy = 0.5 * (gbb["y"][0] + gbb["y"][1]) / 10.0 if gbb else 0.0
        gz = 0.5 * (gbb["z"][0] + gbb["z"][1]) / 10.0 if gbb else 55.0
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.eye = adsk.core.Point3D.create(gx + 34.0, gy - 42.0, gz + 10.0)
        cam.target = adsk.core.Point3D.create(gx + 1.0, gy + 2.0, gz - 5.0)
        cam.upVector = adsk.core.Vector3D.create(0.0, 0.0, 1.0)
        cam.viewExtents = 42.0
        vp.camera = cam
        for i in range(frames):
            th = 2.0 * math.pi * i / frames
            _set_joint_deg(joints, {
                "J4": 25.0 + 15.0 * math.sin(th),
                "J5": 20.0 * math.sin(th),
                "J6": 60.0 * math.sin(th),
                "GRIP": 145.0 * (0.5 - 0.5 * math.cos(th)),
            })
            adsk.doEvents()
            vp.refresh()
            vp.saveAsImageFile(str(grip_dir / f"frame_{i:03d}.png"), 1000, 750)
    finally:
        _set_joint_deg(joints, orig_pose)
        _restore_joints_visibility(saved_jvis)
        orig_cam.isSmoothTransition = False
        vp.camera = orig_cam
        vp.refresh()
        adsk.doEvents()

    return {"wave_dir": str(wave_dir), "gripper_dir": str(grip_dir), "frames": frames}


def fix_j5_j6_saddle_neck(design: adsk.fusion.Design) -> dict:
    """Eliminate the daylight gap between the vertical J5 cylinder (Z~695 mm) and the curved
    underside of the horizontal J6 drum (center Z=728 mm, R=32 mm) on J5_Rotating_and_J6_Drum:1
    by joining a solid Ø64 mm saddle collar from Z=692..728 mm while keeping the J6 motor bay
    and central wire bore completely clear (0.0 mm³ interference)."""
    root = design.rootComponent
    seg_g = _top_group(root, "Segment")
    hw_g = _top_group(root, "Hardware")
    j5_occ = _find_child(seg_g, "J5_Rotating_and_J6_Drum")
    if not j5_occ or j5_occ.bRepBodies.count == 0:
        raise RuntimeError("Missing J5_Rotating_and_J6_Drum")
    comp = j5_occ.component
    body = comp.bRepBodies.item(0)

    # Clean up any prior saddle features if present
    for fname in (
        "J5_J6_Saddle_Motor_Pocket_Clear",
        "J5_J6_Saddle_Neck_Join",
        "J5_J6_Saddle_Motor_Pocket_Clear_V2",
        "J5_J6_Saddle_Neck_Join_V2",
    ):
        for f in list(comp.features.extrudeFeatures):
            if f.name == fname:
                f.deleteMe()

    body = comp.bRepBodies.item(0)
    wb = j5_occ.boundingBox
    lb = body.boundingBox
    dx_off = lb.minPoint.x - wb.minPoint.x
    dy_off = lb.minPoint.y - wb.minPoint.y
    dz_off = lb.minPoint.z - wb.minPoint.z

    def _to_local(x_mm, y_mm, z_mm):
        return adsk.core.Point3D.create(x_mm / 10.0 + dx_off, y_mm / 10.0 + dy_off, z_mm / 10.0 + dz_off)

    if not any(f.name == "J5_J6_Saddle_Neck_Join_V3" for f in comp.features.extrudeFeatures):
        # 1) Join Ø64 mm saddle collar centered at world (X=0, Y=45 mm) from Z=695.3..728.0 mm
        #    (starts 0.18 mm above J5 internal optical sensors Z_max=695.12 mm, fuses into J6 drum!)
        p_c = _to_local(0.0, 45.0, 695.3)
        p_t = _to_local(0.0, 45.0, 728.0)
        sk = comp.sketches.add(comp.xYConstructionPlane)
        c_sk = adsk.core.Point3D.create(p_c.x, p_c.y, 0.0)
        sk.sketchCurves.sketchCircles.addByCenterRadius(c_sk, 3.2)  # R=32 mm matching J6 drum OD
        sk.sketchCurves.sketchCircles.addByCenterRadius(c_sk, 0.8)  # Ø16 mm hollow wire bore
        ring_prof = max([sk.profiles.item(i) for i in range(sk.profiles.count)], key=lambda pr: pr.areaProperties().area)
        ext_in = comp.features.extrudeFeatures.createInput(ring_prof, adsk.fusion.FeatureOperations.JoinFeatureOperation)
        z0 = min(p_c.z, p_t.z)
        dz = abs(p_t.z - p_c.z)
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0))
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(dz))
        ext_in.participantBodies = [body]
        f_join = comp.features.extrudeFeatures.add(ext_in)
        f_join.name = "J5_J6_Saddle_Neck_Join_V3"

    if not any(f.name == "J5_J6_Saddle_Motor_Pocket_Clear_V3" for f in comp.features.extrudeFeatures):
        # 2) Re-clear full J6 motor + JST connector pocket (world X=[-30.0, 21.5], Y=[7.5, 62.5], Z=[706.5, 749.5])
        p0 = _to_local(-30.0, 7.5, 706.5)
        p1 = _to_local(21.5, 62.5, 749.5)
        sk_cut = comp.sketches.add(comp.xYConstructionPlane)
        sk_cut.sketchCurves.sketchLines.addTwoPointRectangle(
            adsk.core.Point3D.create(p0.x, p0.y, 0.0),
            adsk.core.Point3D.create(p1.x, p1.y, 0.0),
        )
        c_in = comp.features.extrudeFeatures.createInput(sk_cut.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation)
        cz0 = min(p0.z, p1.z)
        cdz = abs(p1.z - p0.z)
        c_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(cz0))
        c_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(cdz))
        c_in.participantBodies = [body]
        f_cut = comp.features.extrudeFeatures.add(c_in)
        f_cut.name = "J5_J6_Saddle_Motor_Pocket_Clear_V3"

    # Verify live B-Rep interference against J6 motor, J5 sensors, J6 flange
    def _pair_vol(occ_b):
        if not occ_b:
            return -1.0
        col = adsk.core.ObjectCollection.create()
        col.add(j5_occ)
        col.add(occ_b)
        inp = design.createInterferenceInput(col)
        inp.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(inp)
        vol = 0.0
        for k in range(res.count):
            try:
                it = res.item(k)
                e1 = it.entityOne.assemblyContext
                e2 = it.entityTwo.assemblyContext
                if e1 and e2 and e1.fullPathName.split("+")[0:2] == e2.fullPathName.split("+")[0:2]:
                    continue
                vol += it.interferenceBody.volume * 1000.0
            except Exception:
                pass
        return round(vol, 3)

    j6_motor = _find_child(hw_g, "J6_Creality_42_34_Motor")
    j5_sens_a = _find_child(hw_g, "J5_H2010_Internal_A")
    j5_sens_b = _find_child(hw_g, "J5_H2010_Internal_B")
    j5_sw = _find_child(hw_g, "J5_Ender3_Home_Switch_Internal")
    j6_flange = _find_child(seg_g, "J6_Tool_Flange_Single_Body")

    # Export updated j5_rotating_and_j6_drum.step
    em = design.exportManager
    step_out = REPO_ROOT / "CAD" / "UR_Coaxial" / "parts" / "j4_j5_j6_wrist" / "j5_rotating_and_j6_drum.step"
    ok_step = em.execute(em.createSTEPExportOptions(str(step_out), comp))

    cnt, errs, warns = _timeline_health(design)
    return {
        "j5_bodies": comp.bRepBodies.count,
        "j5_bb_mm": _bb_mm(j5_occ),
        "interference_mm3": {
            "vs_j6_motor": _pair_vol(j6_motor),
            "vs_j5_sens_a": _pair_vol(j5_sens_a),
            "vs_j5_sens_b": _pair_vol(j5_sens_b),
            "vs_j5_switch": _pair_vol(j5_sw),
            "vs_j6_flange": _pair_vol(j6_flange),
        },
        "exported_step": {"ok": bool(ok_step), "bytes": step_out.stat().st_size if step_out.is_file() else 0},
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def inspect_v19_packaging_details(design: adsk.fusion.Design) -> dict:
    """Read-only exact geometric inspection of LM2596s, Pi 5 case/GPIO, Carrier PCB J5 & screw terminals,
    ULN2003, ADXL345_0x53_Base, Base_Bottom_Plate standoffs, and full-robot Z bounds."""
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    elec_g = _top_group(root, "Electronics")
    grip_g = _top_group(root, "Grip")
    bottom = _find_child(base_g, "Base_Bottom_Plate")
    pcb = _find_child(elec_g, "Armothy_Carrier_PCB_v2") or _find_child(elec_g, "Armothy_Carrier_PCB_v1")
    pi5 = _find_child(elec_g, "existing_populated_pi")
    uln = _find_child(elec_g, "ULN2003_Gripper_Driver")
    adxl = _find_child(elec_g, "ADXL345_0x53_Base")
    lm_list = [c for c in elec_g.childOccurrences if c.isLightBulbOn and "40 Saved LM2596" in c.name]

    def _dump_children(occ, max_items=40):
        out = []
        if not occ:
            return out
        for i in range(occ.bRepBodies.count):
            b = occ.bRepBodies.item(i)
            out.append({"kind": "body", "name": b.name, "vis": b.isLightBulbOn, "bb": _bb_mm(b)})
        for ch in occ.childOccurrences:
            if len(out) >= max_items:
                break
            out.append({
                "kind": "occ",
                "name": ch.name,
                "vis": ch.isLightBulbOn,
                "bodies": ch.bRepBodies.count,
                "children": ch.childOccurrences.count,
                "bb": _bb_mm(ch),
            })
        return out

    # Inspect LM2596 sub-components (of lm_list[0])
    lm_info = []
    for lm in lm_list:
        t = lm.transform2
        origin, x_ax, y_ax, z_ax = t.getAsCoordinateSystem()
        subs = []
        stack = [lm]
        while stack:
            cur = stack.pop()
            for i in range(cur.bRepBodies.count):
                b = cur.bRepBodies.item(i)
                if b.isLightBulbOn:
                    subs.append({"occ": cur.name, "body": b.name, "bb": _bb_mm(b)})
            for ch in cur.childOccurrences:
                if ch.isLightBulbOn:
                    stack.append(ch)
        lm_info.append({
            "name": lm.name,
            "bb": _bb_mm(lm),
            "origin_mm": [round(origin.x * 10, 2), round(origin.y * 10, 2), round(origin.z * 10, 2)],
            "x_axis": [round(x_ax.x, 4), round(x_ax.y, 4), round(x_ax.z, 4)],
            "y_axis": [round(y_ax.x, 4), round(y_ax.y, 4), round(y_ax.z, 4)],
            "z_axis": [round(z_ax.x, 4), round(z_ax.y, 4), round(z_ax.z, 4)],
            "sub_bodies_count": len(subs),
            "sub_bodies_sample": sorted(subs, key=lambda d: d["bb"]["dx"] * d["bb"]["dy"] if d["bb"] else 0, reverse=True)[:12],
        })

    # Inspect Carrier PCB J5 (IDC 2x20) and green screw terminals (TerminalBlock / Phoenix / 5.08mm)
    pcb_j5 = []
    pcb_terms = []
    if pcb:
        stack = [pcb]
        while stack:
            cur = stack.pop()
            nm = cur.name.lower()
            bb = _bb_mm(cur)
            if bb and ("idc" in nm or "2x20" in nm or "pi5" in nm or (bb["dy"] > 48.0 and bb["dx"] < 15.0 and bb["x"][0] < -20.0)):
                pcb_j5.append({"name": cur.name, "bb": bb})
            if bb and ("terminal" in nm or "phoenix" in nm or "screw" in nm or (bb["y"][1] > 10.0 and bb["y"][0] > 6.0 and 8.0 <= bb["dx"] <= 14.0 and 6.0 <= bb["dy"] <= 12.0)):
                pcb_terms.append({"name": cur.name, "bb": bb})
            for ch in cur.childOccurrences:
                stack.append(ch)

    # Inspect Pi 5 case & GPIO header
    pi_subs = _dump_children(pi5, max_items=60)
    pi_deep = []
    if pi5:
        stack = [pi5]
        while stack:
            cur = stack.pop()
            nm = cur.name.lower()
            bb = _bb_mm(cur)
            if bb and ("case" in nm or "gpio" in nm or "pin" in nm or "header" in nm or "shell" in nm or "box" in nm or "enclosure" in nm or bb["dx"] > 50.0 or bb["dy"] > 80.0):
                pi_deep.append({"name": cur.name, "bodies": cur.bRepBodies.count, "bb": bb})
            for ch in cur.childOccurrences:
                if ch.isLightBulbOn:
                    stack.append(ch)

    # Inspect ULN2003 and ADXL345
    uln_bodies = _dump_children(uln, max_items=20)
    adxl_info = {
        "bb": _bb_mm(adxl),
        "body_count": adxl.bRepBodies.count if adxl else 0,
        "largest_bodies": sorted(
            [{"name": adxl.bRepBodies.item(i).name, "bb": _bb_mm(adxl.bRepBodies.item(i))} for i in range(adxl.bRepBodies.count)] if adxl else [],
            key=lambda d: (d["bb"]["dx"] * d["bb"]["dy"]) if d["bb"] else 0,
            reverse=True,
        )[:6],
    }

    # Base_Bottom_Plate extrude feature names
    bp_feats = [f.name for f in bottom.component.features.extrudeFeatures] if bottom else []

    # Full robot bounds
    robot_bb = _bb_mm(root)

    return {
        "lm2596": lm_info,
        "pcb_j5": pcb_j5,
        "pcb_terms": pcb_terms,
        "pi5_children": pi_subs[:20],
        "pi5_deep": pi_deep[:25],
        "uln2003": {"bb": _bb_mm(uln), "children": uln_bodies},
        "adxl345": adxl_info,
        "bottom_plate_features": bp_feats,
        "robot_bb_mm": robot_bb,
        "grip_bb_mm": _bb_mm(grip_g) if grip_g else None,
    }


def _find_z_hole_centers_mm(body: adsk.fusion.BRepBody, occ_transform: adsk.core.Matrix3D | None, r_min_mm: float = 1.0, r_max_mm: float = 2.5) -> list[tuple[float, float]]:
    """Return deduplicated world (x_mm, y_mm) centers of Z-aligned cylindrical holes in a BRepBody."""
    pts: list[tuple[float, float]] = []
    for i in range(body.faces.count):
        f = body.faces.item(i)
        geom = f.geometry
        if isinstance(geom, adsk.core.Cylinder):
            r_mm = geom.radius * 10.0
            if not (r_min_mm <= r_mm <= r_max_mm):
                continue
            ax = geom.axis.copy()
            ori = geom.origin.copy()
            if occ_transform is not None:
                ax.transformBy(occ_transform)
                ori.transformBy(occ_transform)
            if abs(ax.z) > 0.9:
                x_mm, y_mm = round(ori.x * 10.0, 2), round(ori.y * 10.0, 2)
                if not any(abs(x_mm - px) < 0.8 and abs(y_mm - py) < 0.8 for px, py in pts):
                    pts.append((x_mm, y_mm))
    return pts


def remediate_v19_plinth_packaging(design: adsk.fusion.Design) -> dict:
    """Batch v19 CAD packaging & serviceability fixes in Electronics:1, Base_Bottom_Plate, and Hardware:1:
      1) Flip both LM2596 buck converters right-side-up (+Z components) on 5 mm M3 standoffs + M3 screws.
      2) Shift ULN2003 +10 mm in +Y (17.3 mm wire-entry clearance from Carrier PCB terminals) on 4x 5 mm M3 standoffs + M3 screws.
      3) Lift ADXL345_0x53_Base onto 2x 5 mm M3 standoffs + M3 screws at exact PCB mounting holes.
      4) Cut 56x10 mm 40-pin IDC ribbon-cable exit notch in Pi 5 Case:1 +X sidewall aligned with J5.
      5) Capture Position and lock fresh rigid joints.
    """
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    elec_g = _top_group(root, "Electronics")
    hw_g = _top_group(root, "Hardware")
    bottom_occ = _find_child(base_g, "Base_Bottom_Plate")
    plinth_occ = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    pcb_occ = _find_child(elec_g, "Armothy_Carrier_PCB_v2") or _find_child(elec_g, "Armothy_Carrier_PCB_v1")
    pi5_occ = _find_child(elec_g, "existing_populated_pi")
    uln_occ = _find_child(elec_g, "ULN2003_Gripper_Driver")
    adxl_occ = _find_child(elec_g, "ADXL345_0x53_Base")
    fast_occ = _find_child(hw_g, "Plinth_and_Joint_Fasteners") if hw_g else None
    lm_list = [c for c in elec_g.childOccurrences if c.isLightBulbOn and "40 Saved LM2596" in c.name]
    if not bottom_occ or len(lm_list) < 2 or not uln_occ or not adxl_occ:
        raise RuntimeError("Missing required Base/Electronics occurrences for v19 packaging remediation")

    # Sort LM2596s deterministically: [0]=5V right (X>0), [1]=3.3V left (X<0)
    lm_list.sort(key=lambda o: (_bb_mm(o)["x"][0] if _bb_mm(o) else 0.0), reverse=True)
    lm_5v, lm_3v3 = lm_list[0], lm_list[1]

    # 0) Permanently suppress stale rigid joints before modifying transform2
    stale_joints = {
        "Rigid_40 Saved LM2596 - open carrier_1",
        "Rigid_LM2596_3V3_Buck",
        "Rigid_ULN2003_Gripper_Driver",
        "Rigid_ADXL345_Base_Relocated_V3",
    }
    for j in root.allAsBuiltJoints:
        if j.name in stale_joints and not j.isSuppressed:
            j.isSuppressed = True

    standoff_z_top_mm = 9.0  # 5.0 mm above Base_Bottom_Plate floor (Z=4.0 mm)

    # 1) Flip both LM2596 modules right-side-up (y_axis -> +Z) and seat BASE PCB at Z=[9.0, 10.6] mm
    lm_targets = [
        (lm_5v, 57.0, 47.5, "LM2596_5V"),    # X=[24,90], Y=[29.5,65.5] (clear of fan at Y=66, +7.8mm/+14mm wire room from PCB terms)
        (lm_3v3, -65.0, 48.0, "LM2596_3V3"), # X=[-98,-32], Y=[30.0,66.0] (clear of IEC at Y=67.5, +8.1mm clear of Pi 5)
    ]
    lm_hole_pts: dict[str, list[tuple[float, float]]] = {}
    for lm_occ, tx_mm, ty_mm, tag in lm_targets:
        t = lm_occ.transform2.copy()
        ori, _, _, _ = t.getAsCoordinateSystem()
        # Rotate 180 deg around world Y: x=(-1,0,0), y=(0,0,+1) [component side UP], z=(0,1,0)
        new_t = adsk.core.Matrix3D.create()
        new_t.setWithCoordinateSystem(
            ori,
            adsk.core.Vector3D.create(-1.0, 0.0, 0.0),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            adsk.core.Vector3D.create(0.0, 1.0, 0.0),
        )
        lm_occ.transform2 = new_t
        adsk.doEvents()

        # Find BASE PCB sub-occurrence to align exact XY center and Z bottom to standoff_z_top_mm
        base_sub = None
        for ch in lm_occ.childOccurrences:
            if "BASE," in ch.name or "BASE " in ch.name:
                base_sub = ch
                break
        bbb = _bb_mm(base_sub) if base_sub else _bb_mm(lm_occ)
        cx_cur = 0.5 * (bbb["x"][0] + bbb["x"][1])
        cy_cur = 0.5 * (bbb["y"][0] + bbb["y"][1])
        z0_cur = bbb["z"][0]
        t2 = lm_occ.transform2.copy()
        t2.translation = adsk.core.Vector3D.create(
            t2.translation.x + (tx_mm - cx_cur) / 10.0,
            t2.translation.y + (ty_mm - cy_cur) / 10.0,
            t2.translation.z + (standoff_z_top_mm - z0_cur) / 10.0,
        )
        lm_occ.transform2 = t2
        adsk.doEvents()

        # Detect exact mounting hole centers from BASE PCB cylindrical faces
        holes = []
        if base_sub and base_sub.bRepBodies.count > 0:
            holes = _find_z_hole_centers_mm(base_sub.bRepBodies.item(0), base_sub.transform2, r_min_mm=1.2, r_max_mm=2.2)
        if not holes:
            # Fallback to outer corners inset 3.5 mm
            bbb2 = _bb_mm(base_sub) if base_sub else _bb_mm(lm_occ)
            holes = [
                (round(bbb2["x"][0] + 3.5, 2), round(bbb2["y"][0] + 3.5, 2)),
                (round(bbb2["x"][1] - 3.5, 2), round(bbb2["y"][1] - 3.5, 2)),
            ]
        lm_hole_pts[tag] = holes

    # 2) Shift ULN2003 +10 mm in +Y (to Y=[39, 71]) and lift onto Z=9.0 mm standoffs
    uln_bb0 = _bb_mm(uln_occ)
    uln_target_cy = 55.0  # Y=[39.0, 71.0] (17.3 mm clear of Carrier PCB terminals, 3.0 mm clear of +Y plinth wall)
    uln_cur_cy = 0.5 * (uln_bb0["y"][0] + uln_bb0["y"][1])
    tu = uln_occ.transform2.copy()
    tu.translation = adsk.core.Vector3D.create(
        tu.translation.x,
        tu.translation.y + (uln_target_cy - uln_cur_cy) / 10.0,
        tu.translation.z + (standoff_z_top_mm - uln_bb0["z"][0]) / 10.0,
    )
    uln_occ.transform2 = tu
    adsk.doEvents()
    uln_bb1 = _bb_mm(uln_occ)
    uln_holes = [
        (round(uln_bb1["x"][0] + 3.0, 2), round(uln_bb1["y"][0] + 3.0, 2)),
        (round(uln_bb1["x"][1] - 3.0, 2), round(uln_bb1["y"][0] + 3.0, 2)),
        (round(uln_bb1["x"][0] + 3.0, 2), round(uln_bb1["y"][1] - 3.0, 2)),
        (round(uln_bb1["x"][1] - 3.0, 2), round(uln_bb1["y"][1] - 3.0, 2)),
    ]

    # 3) Lift ADXL345_0x53_Base onto Z=9.0 mm standoffs and shift slightly +Y (to Y=[32, 47])
    adxl_bb0 = _bb_mm(adxl_occ)
    adxl_target_cy = 39.5  # Y=[32.0, 47.0] (9.0 mm clear of Carrier PCB, 2.0 mm clear of LM2596 #1 & plinth wall)
    adxl_cur_cy = 0.5 * (adxl_bb0["y"][0] + adxl_bb0["y"][1])
    ta = adxl_occ.transform2.copy()
    ta.translation = adsk.core.Vector3D.create(
        ta.translation.x,
        ta.translation.y + (adxl_target_cy - adxl_cur_cy) / 10.0,
        ta.translation.z + (standoff_z_top_mm - adxl_bb0["z"][0]) / 10.0,
    )
    adxl_occ.transform2 = ta
    adsk.doEvents()
    adxl_holes = []
    # Find largest PCB body inside ADXL345_0x53_Base
    pcb_body_adxl = None
    best_area = 0.0
    for i in range(adxl_occ.bRepBodies.count):
        b = adxl_occ.bRepBodies.item(i)
        bb_b = _bb_mm(b)
        if bb_b and bb_b["dx"] * bb_b["dy"] > best_area:
            best_area = bb_b["dx"] * bb_b["dy"]
            pcb_body_adxl = b
    if pcb_body_adxl is not None:
        adxl_holes = _find_z_hole_centers_mm(pcb_body_adxl, None, r_min_mm=1.1, r_max_mm=2.2)
    if not adxl_holes:
        adxl_bb1 = _bb_mm(adxl_occ)
        adxl_holes = [
            (round(adxl_bb1["x"][0] + 2.5, 2), round(adxl_bb1["y"][0] + 2.5, 2)),
            (round(adxl_bb1["x"][1] - 2.5, 2), round(adxl_bb1["y"][0] + 2.5, 2)),
        ]

    # 4) ALWAYS Capture Position before locking new rigid joints!
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    existing_by_name = {j.name: j for j in root.allAsBuiltJoints}
    for jname, occ_a, occ_b in (
        ("Rigid_LM2596_5V_Upright_V2", lm_5v, bottom_occ),
        ("Rigid_LM2596_3V3_Upright_V2", lm_3v3, bottom_occ),
        ("Rigid_ULN2003_Gripper_Driver_V2", uln_occ, bottom_occ),
        ("Rigid_ADXL345_Base_Relocated_V4", adxl_occ, bottom_occ),
    ):
        if occ_a and occ_b and jname not in existing_by_name:
            j_in = root.asBuiltJoints.createInput(occ_a, occ_b, None)
            j_in.setAsRigidJointMotion()
            j = root.asBuiltJoints.add(j_in)
            j.name = jname

    # 5) Add printed 5.0 mm M3 standoffs (Z=4.0..9.0 mm) on Base_Bottom_Plate for LM2596 #1/#2, ULN2003, and ADXL345
    bp_comp = bottom_occ.component
    bp_body = bp_comp.bRepBodies.item(0)
    all_standoffs = (
        [(x, y, 3.0, 1.45) for (x, y) in lm_hole_pts["LM2596_5V"]]
        + [(x, y, 3.0, 1.45) for (x, y) in lm_hole_pts["LM2596_3V3"]]
        + [(x, y, 2.9, 1.45) for (x, y) in uln_holes]
        + [(x, y, 2.6, 1.40) for (x, y) in adxl_holes]
    )
    if not any(f.name == "Plinth_Modules_M3_Standoffs" for f in bp_comp.features.extrudeFeatures):
        sk_b = bp_comp.sketches.add(bp_comp.xYConstructionPlane)
        for sx_mm, sy_mm, r_od_mm, _ in all_standoffs:
            sk_b.sketchCurves.sketchCircles.addByCenterRadius(
                adsk.core.Point3D.create(sx_mm / 10.0, sy_mm / 10.0, 0.0), r_od_mm / 10.0
            )
        profs = adsk.core.ObjectCollection.create()
        for i in range(sk_b.profiles.count):
            profs.add(sk_b.profiles.item(i))
        ext_in = bp_comp.features.extrudeFeatures.createInput(
            profs, adsk.fusion.FeatureOperations.JoinFeatureOperation
        )
        ext_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(0.4))
        ext_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.5))
        ext_in.participantBodies = [bp_body]
        fb = bp_comp.features.extrudeFeatures.add(ext_in)
        fb.name = "Plinth_Modules_M3_Standoffs"

        sk_h = bp_comp.sketches.add(bp_comp.xYConstructionPlane)
        for sx_mm, sy_mm, _, r_id_mm in all_standoffs:
            sk_h.sketchCurves.sketchCircles.addByCenterRadius(
                adsk.core.Point3D.create(sx_mm / 10.0, sy_mm / 10.0, 0.0), r_id_mm / 10.0
            )
        hprofs = adsk.core.ObjectCollection.create()
        for i in range(sk_h.profiles.count):
            hprofs.add(sk_h.profiles.item(i))
        h_in = bp_comp.features.extrudeFeatures.createInput(
            hprofs, adsk.fusion.FeatureOperations.CutFeatureOperation
        )
        h_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(0.42))
        h_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.52))
        h_in.participantBodies = [bp_body]
        fh = bp_comp.features.extrudeFeatures.add(h_in)
        fh.name = "Plinth_Modules_M3_Standoff_Bores"

    # 6) Add modeled M3 fasteners in Hardware:1 / Plinth_and_Joint_Fasteners:1
    if fast_occ:
        fc = fast_occ.component
        fastener_groups = [
            ("M3_LM2596_5V_Screw", lm_hole_pts["LM2596_5V"], 10.6),
            ("M3_LM2596_3V3_Screw", lm_hole_pts["LM2596_3V3"], 10.6),
            ("M3_ULN2003_Screw", uln_holes, 10.6),
            ("M3_ADXL345_Base_Screw", adxl_holes, 10.3),
        ]
        for prefix, pts, z_top_mm in fastener_groups:
            for idx, (sx_mm, sy_mm) in enumerate(pts, 1):
                sname = f"{prefix}_{idx}"
                if not any(b.name == sname for b in fc.bRepBodies):
                    _add_cyl_body(fc, sx_mm, sy_mm, 1.4, 5.0, z_top_mm, sname)
                    _add_cyl_body(fc, sx_mm, sy_mm, 2.5, z_top_mm, z_top_mm + 1.8, f"{sname}_Head")

    # 7) Pi 5 Case:1 40-pin IDC ribbon-cable exit notch on +X sidewall (aligned with J5 Y=[-46, +10], Z=[32.5, 43.5])
    pi5_notch_status = "skipped"
    if pi5_occ:
        case_occ = None
        for ch in pi5_occ.childOccurrences:
            if ch.name.startswith("Case") and ch.bRepBodies.count >= 1:
                case_occ = ch
                break
        if case_occ is not None:
            if case_occ.isReferencedComponent:
                pi5_notch_status = "referenced_component_readonly_over_rim_routing"
            else:
                cc = case_occ.component
                cbody = cc.bRepBodies.item(0)
                if not any(f.name == "Pi5_Case_IDC_Ribbon_Exit_Notch" for f in cc.features.extrudeFeatures):
                    inv = case_occ.transform2.copy()
                    inv.invert()
                    p0 = adsk.core.Point3D.create(-4.55, -4.60, 3.25)
                    p1 = adsk.core.Point3D.create(-4.15, 1.00, 4.35)
                    p0.transformBy(inv)
                    p1.transformBy(inv)
                    lx0, lx1 = min(p0.x, p1.x), max(p0.x, p1.x)
                    ly0, ly1 = min(p0.y, p1.y), max(p0.y, p1.y)
                    lz0, lz1 = min(p0.z, p1.z), max(p0.z, p1.z)
                    sk_n = cc.sketches.add(cc.xYConstructionPlane)
                    sk_n.sketchCurves.sketchLines.addTwoPointRectangle(
                        adsk.core.Point3D.create(lx0, ly0, 0.0),
                        adsk.core.Point3D.create(lx1, ly1, 0.0),
                    )
                    n_in = cc.features.extrudeFeatures.createInput(
                        sk_n.profiles.item(0), adsk.fusion.FeatureOperations.CutFeatureOperation
                    )
                    n_in.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(lz0))
                    n_in.setDistanceExtent(False, adsk.core.ValueInput.createByReal(lz1 - lz0))
                    n_in.participantBodies = [cbody]
                    fn = cc.features.extrudeFeatures.add(n_in)
                    fn.name = "Pi5_Case_IDC_Ribbon_Exit_Notch"
                    pi5_notch_status = "cut_56x10mm_notch_in_case_plusX_wall"
                else:
                    pi5_notch_status = "already_present"

    cnt, errs, warns = _timeline_health(design)
    return {
        "lm2596_5v_bb_mm": _bb_mm(lm_5v),
        "lm2596_3v3_bb_mm": _bb_mm(lm_3v3),
        "lm_hole_pts_mm": lm_hole_pts,
        "uln2003_bb_mm": _bb_mm(uln_occ),
        "uln2003_holes_mm": uln_holes,
        "adxl345_bb_mm": _bb_mm(adxl_occ),
        "adxl345_holes_mm": adxl_holes,
        "pi5_notch_status": pi5_notch_status,
        "bottom_plate_bodies": bp_comp.bRepBodies.count,
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def seat_lm2596_flush_and_audit(design: adsk.fusion.Design) -> dict:
    """Seat both upright LM2596 BASE PCBs flush on Z=9.0 mm standoffs (solder pins at Z=4.5 mm, 0.5 mm clear of floor)
    and run comprehensive plinth B-Rep interference + exact wiring clearance audit."""
    root = design.rootComponent
    base_g = _top_group(root, "Base")
    elec_g = _top_group(root, "Electronics")
    bottom_occ = _find_child(base_g, "Base_Bottom_Plate")
    plinth_occ = _find_child(base_g, "Base_Plinth_and_J1_60T_Housing")
    pcb_occ = _find_child(elec_g, "Armothy_Carrier_PCB_v2") or _find_child(elec_g, "Armothy_Carrier_PCB_v1")
    pi5_occ = _find_child(elec_g, "existing_populated_pi")
    uln_occ = _find_child(elec_g, "ULN2003_Gripper_Driver")
    adxl_occ = _find_child(elec_g, "ADXL345_0x53_Base")
    fan_occ = _find_child(elec_g, "A4988_Cooling_Fan_4010")
    iec_occ = _find_child(elec_g, "IEC_C14_Fused_AC_Inlet")
    lm_list = [c for c in elec_g.childOccurrences if c.isLightBulbOn and "40 Saved LM2596" in c.name]
    lm_list.sort(key=lambda o: (_bb_mm(o)["x"][0] if _bb_mm(o) else 0.0), reverse=True)
    lm_5v, lm_3v3 = lm_list[0], lm_list[1]

    for j in root.allAsBuiltJoints:
        if j.name in ("Rigid_LM2596_5V_Upright_V2", "Rigid_LM2596_3V3_Upright_V2") and not j.isSuppressed:
            j.isSuppressed = True

    def _find_base_bb(occ):
        stack = [occ]
        while stack:
            cur = stack.pop()
            if "BASE," in cur.name or "BASE " in cur.name:
                return _bb_mm(cur)
            for ch in cur.childOccurrences:
                stack.append(ch)
        return None

    base_bbs = {}
    for lm_occ, tag in ((lm_5v, "lm_5v"), (lm_3v3, "lm_3v3")):
        bbb = _find_base_bb(lm_occ)
        if bbb is not None:
            dz_mm = 9.0 - bbb["z"][0]
            if abs(dz_mm) > 0.05:
                t = lm_occ.transform2.copy()
                t.translation = adsk.core.Vector3D.create(
                    t.translation.x,
                    t.translation.y,
                    t.translation.z + dz_mm / 10.0,
                )
                lm_occ.transform2 = t
                adsk.doEvents()
        base_bbs[tag] = _find_base_bb(lm_occ)

    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    existing_by_name = {j.name: j for j in root.allAsBuiltJoints}
    for jname, occ_a in (("Rigid_LM2596_5V_Upright_V3", lm_5v), ("Rigid_LM2596_3V3_Upright_V3", lm_3v3)):
        if jname not in existing_by_name:
            j_in = root.asBuiltJoints.createInput(occ_a, bottom_occ, None)
            j_in.setAsRigidJointMotion()
            j = root.asBuiltJoints.add(j_in)
            j.name = jname

    def _pair_int(a, b) -> float:
        if not a or not b:
            return -1.0
        col = adsk.core.ObjectCollection.create()
        col.add(a)
        col.add(b)
        inp = design.createInterferenceInput(col)
        inp.areCoincidentFacesIncluded = False
        res = design.analyzeInterference(inp)
        vol = 0.0
        for k in range(res.count):
            try:
                it = res.item(k)
                e1 = it.entityOne.assemblyContext
                e2 = it.entityTwo.assemblyContext
                p1 = e1.fullPathName.split("+")[0:2] if e1 else []
                p2 = e2.fullPathName.split("+")[0:2] if e2 else []
                if p1 == p2:
                    continue
                vol += it.interferenceBody.volume * 1000.0
            except Exception:
                pass
        return round(vol, 3)

    brep_pairs = {
        "lm5v_vs_bottom_mm3": _pair_int(lm_5v, bottom_occ),
        "lm5v_vs_plinth_mm3": _pair_int(lm_5v, plinth_occ),
        "lm5v_vs_fan_mm3": _pair_int(lm_5v, fan_occ),
        "lm5v_vs_pcb_mm3": _pair_int(lm_5v, pcb_occ),
        "lm5v_vs_adxl_mm3": _pair_int(lm_5v, adxl_occ),
        "lm5v_vs_uln_mm3": _pair_int(lm_5v, uln_occ),
        "lm3v3_vs_bottom_mm3": _pair_int(lm_3v3, bottom_occ),
        "lm3v3_vs_plinth_mm3": _pair_int(lm_3v3, plinth_occ),
        "lm3v3_vs_iec_mm3": _pair_int(lm_3v3, iec_occ),
        "lm3v3_vs_pi5_mm3": _pair_int(lm_3v3, pi5_occ),
        "uln_vs_bottom_mm3": _pair_int(uln_occ, bottom_occ),
        "uln_vs_plinth_mm3": _pair_int(uln_occ, plinth_occ),
        "uln_vs_pcb_mm3": _pair_int(uln_occ, pcb_occ),
        "adxl_vs_bottom_mm3": _pair_int(adxl_occ, bottom_occ),
        "adxl_vs_plinth_mm3": _pair_int(adxl_occ, plinth_occ),
        "pi5_vs_pcb_mm3": _pair_int(pi5_occ, pcb_occ),
        "pi5_vs_plinth_mm3": _pair_int(pi5_occ, plinth_occ),
    }

    bb_lm5 = _bb_mm(lm_5v)
    bb_lm3 = _bb_mm(lm_3v3)
    bb_uln = _bb_mm(uln_occ)
    bb_adxl = _bb_mm(adxl_occ)
    bb_fan = _bb_mm(fan_occ)
    bb_iec = _bb_mm(iec_occ)
    bb_pi5 = _bb_mm(pi5_occ)
    # Carrier PCB screw terminal face is at Y = 21.71 mm, plinth ceiling at Z = 54.0 mm
    clearances_mm = {
        "pcb_terminals_to_uln2003_y": round(bb_uln["y"][0] - 21.71, 2),
        "pcb_terminals_to_lm5v_pcb_y": round(bb_lm5["y"][0] - 21.71, 2),
        "lm5v_to_fan_y": round(bb_fan["y"][0] - bb_lm5["y"][1], 2),
        "lm3v3_to_iec_y": round(bb_iec["y"][0] - bb_lm3["y"][1], 2),
        "lm3v3_to_pi5_y": round(bb_lm3["y"][0] - bb_pi5["y"][1], 2),
        "lm5v_solder_pins_to_floor_z": round(bb_lm5["z"][0] - 4.0, 2),
        "lm5v_top_to_ceiling_z": round(54.0 - bb_lm5["z"][1], 2),
        "uln2003_to_plusY_wall": round(74.0 - bb_uln["y"][1], 2),
        "pi5_notch_floor_to_ceiling_z": round(54.0 - 32.5, 2),
        "pi5_case_to_j5_x": round(-32.66 - bb_pi5["x"][1], 2),
    }

    cnt, errs, warns = _timeline_health(design)
    return {
        "lm5v_bb_mm": bb_lm5,
        "lm5v_base_bb_mm": base_bbs["lm_5v"],
        "lm3v3_bb_mm": bb_lm3,
        "lm3v3_base_bb_mm": base_bbs["lm_3v3"],
        "brep_pairs": brep_pairs,
        "clearances_mm": clearances_mm,
        "timeline_count": cnt,
        "timeline_errors": errs,
        "timeline_warnings": warns,
    }


def import_h22_fit_reference(design):
    """One exploded fit reference beside the gripper, never a mounted part."""
    import hashlib
    folder = REPO_ROOT / "Hardware/Electronics/PCB/cam_in_hand/hand_H2_2"
    path = folder / "Armothy_Hand_H22_fit.step"
    for file, sha in [(folder / 'Armothy_Hand.kicad_pcb','ea0c2428961fee3b453c2c662c5377fc622b0cfbd4aec956b78015bb86029ea5'),
                      (path,'a7e6792e95c89f16a9271b7620ece89540d848192ee67d9a1b23e830ccfe3688')]:
        if file.is_symlink() or hashlib.sha256(file.read_bytes()).hexdigest()!=sha:
            raise ValueError('Recheck KiCad export and assembly datum')
    group = _top_group(design.rootComponent,'Electronics')
    name = 'Armothy H2.2 - EXPLODED FIT REFERENCE'
    if not group or _find_child(group,name,visible_only=False):
        raise ValueError('Missing Electronics or existing fit reference')
    # KiCad +Z faces Fusion -Y. Lens datum (128,-103) mm. Shift 82 mm
    # sideways for comparison, without intersecting the working mechanism.
    frame = adsk.core.Matrix3D.create()
    frame.setWithArray([1,0,0,-4.6, 0,0,-1,-4.72, 0,1,0,77.1, 0,0,0,1])
    inv = group.transform2.copy()
    inv.invert()
    frame.transformBy(inv)
    holder = group.component.occurrences.addNewComponent(frame)
    holder.component.name = name
    manager = adsk.core.Application.get().importManager
    manager.importToTarget2(manager.createSTEPImportOptions(str(path)),holder.component)
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()
    ref = _find_child(group,name,visible_only=False)
    return dict(name=ref.fullPathName, bounds=_bb_mm(ref), token=ref.entityToken,
                children=ref.component.occurrences.count,bodies=ref.component.bRepBodies.count,
                study_only=True)


def run_step(design: adsk.fusion.Design, step: str, params: dict | None = None) -> dict:
    params = params or {}
    if step in ('import_current_pcbs', 'attach_current_pcbs', 'archive_current_pcbs', 'audit_current_pcbs'):
        import importlib.util
        spec = importlib.util.spec_from_file_location('armothy_current_pcbs', REPO_ROOT / 'CAD/UR_Coaxial/import_current_pcbs.py')
        module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
        action = {'import_current_pcbs': module.run, 'attach_current_pcbs': module.finish,
                  'archive_current_pcbs': module.archive, 'audit_current_pcbs': module.audit}[step]
        return action(design, params)
    if step == 'import_h22_fit_reference':
        return import_h22_fit_reference(design)
    if step == "seat_lm2596_flush_and_audit":
        return seat_lm2596_flush_and_audit(design)
    if step == "remediate_v19_plinth_packaging":
        return remediate_v19_plinth_packaging(design)
    if step == "inspect_v19_packaging_details":
        return inspect_v19_packaging_details(design)
    if step == "inspect_plinth_and_gripper":
        return inspect_plinth_and_gripper(design)
    if step == "inspect_plinth_cavity_for_pcb":
        return inspect_plinth_cavity_for_pcb(design)
    if step == "inspect_pcb_and_plinth_exact":
        return inspect_pcb_and_plinth_exact(design)
    if step == "import_and_mount_carrier_pcb":
        return import_and_mount_carrier_pcb(design)
    if step == "import_real_esp32_from_project":
        return import_real_esp32_from_project(design, project_hint=str(params.get("project_hint", "WSS-POC-1")))
    if step == "style_pcb_black_and_orient_esp32":
        return style_pcb_black_and_orient_esp32(design)
    if step == "fix_j5_j6_saddle_neck":
        return fix_j5_j6_saddle_neck(design)
    if step == "render_motion_frames":
        return render_motion_frames(design, out_dir_str=params.get("out_dir"), frames=int(params.get("frames", 36)))
    if step == "verify_carrier_pcb_fit":
        return verify_carrier_pcb_fit(design)
    if step == "render_docs_media":
        return render_docs_media(design, out_dir_str=params.get("out_dir"))
    if step == "fix_fan_and_pi_cutout":
        return fix_fan_and_pi_cutout(design)
    if step == "add_second_lm2596_and_holes":
        return add_second_lm2596_and_holes(design)
    if step == "detail_plinth_blocks_and_fasteners":
        return detail_plinth_blocks_and_fasteners(design)
    if step == "align_gripper_0_to_40mm":
        return align_gripper_0_to_40mm(design)
    if step == "audit_interference_and_wire_bores":
        return audit_interference_and_wire_bores(design)
    if step == "export_updated_steps_and_f3d":
        return export_updated_steps_and_f3d(design)
    if step == "save_canonical_doc":
        return save_canonical_doc(design, desc=str(params.get("desc", "Phase 2 full-detail remediation")))
    if step == "capture_verification_views":
        return capture_verification_views(design, tag=str(params.get("tag", "check")))
    raise ValueError(f"Unknown phase2_remediation step: {step}")
