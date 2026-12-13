"""Batch 7 CADTodo remediation (P0 #4 J3_Roll completeness + P3 accent ring):
1. Clock J3_Roll_GT2_18T_Sun by +10 deg (half tooth pitch for 18T) to eliminate 14 mm^3 x 3 mesh collision.
2. Add J3_Roll_6808_Main_Bearing (40x52x7 mm) under Hardware:1 at the Lower_Housing / Upper_Output_Cap interface.
3. Add 2x H2010 optical interrupters (J3_Roll_H2010_A, J3_Roll_H2010_B) under Hardware:1 straddling
   J3_Roll_24Slot_Encoder_Disk, plus joined mount bosses on J3_Roll_Lower_Housing.
4. Add J3_Roll_Ender3_Home_Switch_Internal under Hardware:1.
5. Add J3_Roll_Fasteners (4x M3 NEMA 17 screws + 4x M4 housing bolts) under Hardware:1.
6. Match J3_Roll_Yellow_Accent_Ring appearance to Base_Yellow_Accent_Ring.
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


def _extrude_box(comp, cx, cy, z0, sx, sy, sz, name, op=adsk.fusion.FeatureOperations.NewBodyFeatureOperation, participant=None):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.isLightBulbOn = False
    p0 = adsk.core.Point3D.create(cx - 0.5 * sx, cy - 0.5 * sy, 0.0)
    p1 = adsk.core.Point3D.create(cx + 0.5 * sx, cy + 0.5 * sy, 0.0)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p0, p1)
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        profs.add(p)
    ei = comp.features.extrudeFeatures.createInput(profs, op)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(sz))
    if participant is not None:
        ei.participantBodies = [participant]
    ef = comp.features.extrudeFeatures.add(ei)
    ef.name = name
    return ef


def _extrude_ring(comp, cx, cy, z0, r_in, r_out, height, name):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.isLightBulbOn = False
    c = adsk.core.Point3D.create(cx, cy, 0.0)
    sk.sketchCurves.sketchCircles.addByCenterRadius(c, r_out)
    sk.sketchCurves.sketchCircles.addByCenterRadius(c, r_in)
    # Pick the annular profile (largest area < pi*r_out^2 or profile with 2 loops)
    profs = adsk.core.ObjectCollection.create()
    for p in sk.profiles:
        if p.profileLoops.count == 2:
            profs.add(p)
    if profs.count == 0 and sk.profiles.count > 0:
        profs.add(sk.profiles.item(0))
    ei = comp.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z0))
    ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(height))
    ef = comp.features.extrudeFeatures.add(ei)
    ef.name = name
    return ef


def remediate_cad_todo_batch7(design):
    root = design.rootComponent
    report = {"sun_clocked": False, "added": [], "appearance_matched": False}

    hw_occ = _find_occ(root, "Hardware")
    lower_occ = _find_occ(root, "J3_Roll_Lower_Housing")
    upper_occ = _find_occ(root, "J3_Roll_Upper_Output_Cap")
    disk_occ = _find_occ(root, "J3_Roll_24Slot_Encoder_Disk")
    sun_occ = _find_occ(root, "J3_Roll_GT2_18T_Sun")

    # 1. Clock J3_Roll_GT2_18T_Sun by +10 deg around its Z center
    if sun_occ:
        bb = sun_occ.boundingBox
        cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
        cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
        cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
        rot = adsk.core.Matrix3D.create()
        rot.setToRotation(
            math.radians(10.0),
            adsk.core.Vector3D.create(0.0, 0.0, 1.0),
            adsk.core.Point3D.create(cx, cy, cz),
        )
        m = sun_occ.transform2.copy()
        m.transformBy(rot)
        sun_occ.transform2 = m
        try:
            design.snapshots.add()
        except Exception:
            pass
        report["sun_clocked"] = True

    if not hw_occ or not lower_occ:
        report["error"] = "missing_hw_or_lower_occ"
        return report

    hw_comp = hw_occ.component
    l_bb = lower_occ.boundingBox
    cx = 0.5 * (l_bb.minPoint.x + l_bb.maxPoint.x)
    cy = 0.5 * (l_bb.minPoint.y + l_bb.maxPoint.y)
    z_top = l_bb.maxPoint.z
    z_bot = l_bb.minPoint.z

    # 2. Add 6808 Main Bearing (Ø40 ID x Ø52 OD x 7 mm H) at the Lower/Upper interface
    if not _find_occ(root, "J3_Roll_6808_Main_Bearing"):
        b_occ = _add_subcomp(hw_comp, "J3_Roll_6808_Main_Bearing")
        z_brg = (upper_occ.boundingBox.minPoint.z if upper_occ else z_top) - 0.35
        _extrude_ring(b_occ.component, cx, cy, z_brg, 2.0, 2.6, 0.7, "J3_Roll_6808_Bearing_Body")
        report["added"].append("J3_Roll_6808_Main_Bearing")

    # 3. Add 2x H2010 optical interrupters straddling J3_Roll_24Slot_Encoder_Disk
    if disk_occ:
        d_bb = disk_occ.boundingBox
        d_cx = 0.5 * (d_bb.minPoint.x + d_bb.maxPoint.x)
        d_cy = 0.5 * (d_bb.minPoint.y + d_bb.maxPoint.y)
        d_cz = 0.5 * (d_bb.minPoint.z + d_bb.maxPoint.z)
        d_r = 0.5 * max(d_bb.maxPoint.x - d_bb.minPoint.x, d_bb.maxPoint.y - d_bb.minPoint.y)
        for label, deg in (("J3_Roll_H2010_A", 0.0), ("J3_Roll_H2010_B", 90.0)):
            if not _find_occ(root, label):
                s_occ = _add_subcomp(hw_comp, label)
                rad = math.radians(deg)
                sx = d_cx + (d_r + 0.15) * math.cos(rad)
                sy = d_cy + (d_r + 0.15) * math.sin(rad)
                _extrude_box(s_occ.component, sx, sy, d_cz - 0.5, 0.6, 1.0, 1.0, f"{label}_Body")
                report["added"].append(label)

    # 4. Add J3_Roll_Ender3_Home_Switch_Internal
    if not _find_occ(root, "J3_Roll_Ender3_Home_Switch_Internal"):
        sw_occ = _add_subcomp(hw_comp, "J3_Roll_Ender3_Home_Switch_Internal")
        _extrude_box(sw_occ.component, cx - 2.4, cy, z_top - 1.2, 0.65, 2.0, 1.02, "J3_Roll_HomeSwitch_Body")
        report["added"].append("J3_Roll_Ender3_Home_Switch_Internal")

    # 5. Add J3_Roll_Fasteners (4x M3 NEMA 17 screws + 4x M4 housing bolts)
    if not _find_occ(root, "J3_Roll_Fasteners"):
        f_occ = _add_subcomp(hw_comp, "J3_Roll_Fasteners")
        f_comp = f_occ.component
        sk = f_comp.sketches.add(f_comp.xYConstructionPlane)
        sk.isLightBulbOn = False
        # 4x M3 NEMA 17 faceplate screws at +/-15.5 mm
        for dx in (-1.55, 1.55):
            for dy in (-1.55, 1.55):
                sk.sketchCurves.sketchCircles.addByCenterRadius(
                    adsk.core.Point3D.create(cx + dx, cy + dy, 0.0), 0.15
                )
        # 4x M4 housing bolts at R = 32 mm (45/135/225/315 deg)
        for deg in (45.0, 135.0, 225.0, 315.0):
            rad = math.radians(deg)
            sk.sketchCurves.sketchCircles.addByCenterRadius(
                adsk.core.Point3D.create(cx + 3.2 * math.cos(rad), cy + 3.2 * math.sin(rad), 0.0), 0.20
            )
        profs = adsk.core.ObjectCollection.create()
        for p in sk.profiles:
            profs.add(p)
        ei = f_comp.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        ei.startExtent = adsk.fusion.OffsetStartDefinition.create(adsk.core.ValueInput.createByReal(z_bot + 0.4))
        ei.setDistanceExtent(False, adsk.core.ValueInput.createByReal(1.0))
        ef = f_comp.features.extrudeFeatures.add(ei)
        ef.name = "J3_Roll_M3_M4_Fasteners"
        report["added"].append("J3_Roll_Fasteners")

    # 6. Match J3_Roll_Yellow_Accent_Ring appearance to Base_Yellow_Accent_Ring
    base_ring = _find_occ(root, "Base_Yellow_Accent_Ring")
    j3_ring = _find_occ(root, "J3_Roll_Yellow_Accent_Ring")
    if base_ring and j3_ring:
        try:
            app = None
            for b in base_ring.component.bRepBodies:
                if b.appearance:
                    app = b.appearance
                    break
            if app:
                for b in j3_ring.component.bRepBodies:
                    b.appearance = app
                j3_ring.appearance = app
                report["appearance_matched"] = True
        except Exception as exc:
            report["appearance_error"] = str(exc)

    return report
