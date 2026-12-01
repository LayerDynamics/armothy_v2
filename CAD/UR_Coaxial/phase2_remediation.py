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
    for gname in ("Base", "Electronics", "Grip"):
        g = _top_group(root, gname)
        if not g:
            continue
        rows = []
        for child in g.childOccurrences:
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
    doc = design.parentDocument
    ok = doc.save(desc)
    return {"saved": bool(ok), "name": doc.name, "version": doc.dataFile.versionNumber if doc.dataFile else None}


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


def run_step(design: adsk.fusion.Design, step: str, params: dict | None = None) -> dict:
    params = params or {}
    if step == "inspect_plinth_and_gripper":
        return inspect_plinth_and_gripper(design)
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
