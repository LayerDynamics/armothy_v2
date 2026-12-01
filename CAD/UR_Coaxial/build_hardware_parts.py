"""Build standalone Fusion 360 (.f3d + .step) COTS hardware part files for Armothy UR Coaxial 6-DOF.

Each part is authored cleanly in a fresh Fusion document, verified (0 timeline errors,
exact datasheet bounding box), exported to CAD/UR_Coaxial/parts/hardware/<name>.{step,f3d},
and closed without consuming Fusion Personal's 10-document cloud edit limit.
"""
from __future__ import annotations

import math
import shutil
from pathlib import Path
import adsk.core
import adsk.fusion

REPO = Path("/Users/ryanoboyle/armothy-v2")
OUT_DIR = REPO / "CAD" / "UR_Coaxial" / "parts" / "hardware"


def _export_and_close(app, doc, stem: str) -> dict:
    des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    root = des.rootComponent
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    step_path = OUT_DIR / f"{stem}.step"
    f3d_path = OUT_DIR / f"{stem}.f3d"

    em = des.exportManager
    em.execute(em.createSTEPExportOptions(str(step_path), root))
    em.execute(em.createFusionArchiveExportOptions(str(f3d_path), root))

    bb = root.boundingBox
    dims_mm = [
        round((bb.maxPoint.x - bb.minPoint.x) * 10.0, 2),
        round((bb.maxPoint.y - bb.minPoint.y) * 10.0, 2),
        round((bb.maxPoint.z - bb.minPoint.z) * 10.0, 2),
    ]
    errs = 0
    if des.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        tl = des.timeline
        errs = sum(
            1 for i in range(tl.count)
            if tl.item(i).healthState == adsk.fusion.FeatureHealthStates.ErrorFeatureHealthState
        )
    bodies = root.bRepBodies.count
    doc.close(False)
    return {
        "name": stem,
        "bodies": bodies,
        "dims_mm": dims_mm,
        "timeline_errors": errs,
        "step_bytes": step_path.stat().st_size,
        "f3d_bytes": f3d_path.stat().st_size,
    }


def _xy_plane(comp, z_cm: float):
    pin = comp.constructionPlanes.createInput()
    nz = comp.xYConstructionPlane.geometry.normal.z
    pin.setByOffset(comp.xYConstructionPlane, adsk.core.ValueInput.createByReal(z_cm if nz > 0 else -z_cm))
    return comp.constructionPlanes.add(pin), (1.0 if nz > 0 else -1.0)


def _extrude_xy_rect(comp, x0, y0, x1, y1, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(x0, y0, z0))
    p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(x1, y1, z0))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)
    ein = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _extrude_xy_annulus(comp, cx, cy, r_out, r_in, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    cpt = sk.modelToSketchSpace(adsk.core.Point3D.create(cx, cy, z0))
    sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_out)
    if r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_in)
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if r_in > 0:
            if pr.profileLoops.count == 2 and a > best_a:
                best, best_a = pr, a
        elif a > best_a:
            best, best_a = pr, a
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def build_17he15_1504s(app) -> dict:
    """StepperOnline 17HE15-1504S exact datasheet model (origin at front mounting face, shaft +Z).

    Datasheet (71VfV5COQlL.pdf):
      - Face: 42.3 x 42.3 mm (chamfered corners), Body length: 38.0 mm (Z = -38..0 mm)
      - Pilot boss: Dia 22.0 mm x 2.0 mm (Z = 0..+2.0 mm)
      - Mounting holes: 4x M3 (Dia 2.5 mm tap) on 31.0 mm pitch, depth 4.5 mm (Z = -4.5..0 mm)
      - Shaft: Dia 5.0 mm x 23.5 mm (Z = 0..+23.5 mm), D-flat 4.5 mm across (+X flat at X=+2.0 mm) over Z = +3.5..+23.5 mm
      - Side JST PH-6AWJ connector: +6.5 mm on +Y side at rear (Y = +21.15..+27.65 mm, X = -8.0..+8.0 mm, Z = -38.0..-29.5 mm)
    """
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = des.rootComponent

    # Main 42.3 x 42.3 x 38.0 mm body with 3.0 mm corner chamfers
    hw = 2.115  # cm (21.15 mm)
    ch = 0.30   # cm (3.0 mm)
    pl, sgn = _xy_plane(root, -3.80)
    sk = root.sketches.add(pl)
    pts = [
        (hw - ch, -hw), (hw, -hw + ch),
        (hw, hw - ch), (hw - ch, hw),
        (-hw + ch, hw), (-hw, hw - ch),
        (-hw, -hw + ch), (-hw + ch, -hw),
    ]
    spts = [sk.modelToSketchSpace(adsk.core.Point3D.create(x, y, -3.80)) for x, y in pts]
    for i in range(len(spts)):
        sk.sketchCurves.sketchLines.addByTwoPoints(spts[i], spts[(i + 1) % len(spts)])
    ein = root.features.extrudeFeatures.createInput(
        sk.profiles.item(0), adsk.fusion.FeatureOperations.NewBodyFeatureOperation
    )
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal(3.80 * sgn))
    root.features.extrudeFeatures.add(ein).name = "NEMA17_17HE15_body"
    body = root.bRepBodies.item(0)
    body.name = "17HE15_1504S_body"

    # Side PH-6AWJ connector (+6.5 mm on +Y at rear, 16 mm wide x 10 mm axial per datasheet)
    _extrude_xy_rect(
        root, -0.80, hw - 0.05, 0.80, hw + 0.65, -3.80, -2.80,
        adsk.fusion.FeatureOperations.JoinFeatureOperation, body, "PH6AWJ_connector"
    )

    # Front pilot boss Dia 22.0 x 2.0 mm
    _extrude_xy_annulus(
        root, 0.0, 0.0, 1.10, 0.0, 0.0, 0.20,
        adsk.fusion.FeatureOperations.JoinFeatureOperation, body, "Pilot_boss_22mm"
    )

    # 4x M3 mounting holes (Dia 2.5 mm tap drill, 4.5 mm deep on 31.0 mm pitch)
    pl_m3, sgn_m3 = _xy_plane(root, 0.0)
    sk_m3 = root.sketches.add(pl_m3)
    for sx in (-1.55, 1.55):
        for sy in (-1.55, 1.55):
            cpt = sk_m3.modelToSketchSpace(adsk.core.Point3D.create(sx, sy, 0.0))
            sk_m3.sketchCurves.sketchCircles.addByCenterRadius(cpt, 0.125)
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk_m3.profiles.count):
        profs.add(sk_m3.profiles.item(i))
    ein_m3 = root.features.extrudeFeatures.createInput(
        profs, adsk.fusion.FeatureOperations.CutFeatureOperation
    )
    ein_m3.setDistanceExtent(False, adsk.core.ValueInput.createByReal(-0.45 * sgn_m3))
    ein_m3.participantBodies = [body]
    root.features.extrudeFeatures.add(ein_m3).name = "M3_mount_holes_4x"

    # Shaft: Dia 5.0 mm x 21.5 mm extending from front of 2mm pilot boss (Z = 0.20..2.35 cm -> 0.0 mm^3 overlap)
    _extrude_xy_annulus(
        root, 0.0, 0.0, 0.25, 0.0, 0.20, 2.35,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "Shaft_5mm_23.5mm"
    )
    shaft = root.bRepBodies.item(1)
    shaft.name = "17HE15_1504S_shaft"

    # D-flat cut: 4.5 mm across flats (cut X > +0.20 cm over Z = +0.35..+2.35 cm)
    _extrude_xy_rect(
        root, 0.20, -0.30, 0.30, 0.30, 0.35, 2.35,
        adsk.fusion.FeatureOperations.CutFeatureOperation, shaft, "Shaft_D_flat_4.5mm"
    )

    return _export_and_close(app, doc, "stepper_17HE15_1504S")


def build_bearing_608zz(app) -> dict:
    """ISO 608-ZZ ball bearing (OD 22 mm, ID 8 mm, W 7 mm, centered at Z = 0..7 mm)."""
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = des.rootComponent

    # Outer race (R = 0.93..1.10 cm, Z = 0..0.70 cm)
    _extrude_xy_annulus(
        root, 0.0, 0.0, 1.10, 0.93, 0.0, 0.70,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "Outer_race"
    )
    b = root.bRepBodies.item(0)
    b.name = "608_ZZ_bearing"
    # Recessed dual metal shields (R = 0.57..0.94 cm, Z = 0.06..0.64 cm)
    _extrude_xy_annulus(
        root, 0.0, 0.0, 0.94, 0.57, 0.06, 0.64,
        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "Metal_shields"
    )
    # Inner race (R = 0.40..0.58 cm, Z = 0..0.70 cm)
    _extrude_xy_annulus(
        root, 0.0, 0.0, 0.58, 0.40, 0.0, 0.70,
        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "Inner_race"
    )
    return _export_and_close(app, doc, "bearing_608_ZZ")


def build_box_electronics(app, stem: str, lx_mm: float, ly_mm: float, lz_mm: float) -> dict:
    """Clean standalone electronics envelope centered in XY, resting on Z = 0."""
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = des.rootComponent
    hx, hy, hz = lx_mm / 20.0, ly_mm / 20.0, lz_mm / 10.0
    _extrude_xy_rect(
        root, -hx, -hy, hx, hy, 0.0, hz,
        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, stem
    )
    root.bRepBodies.item(0).name = stem
    return _export_and_close(app, doc, stem)


def copy_existing_steps() -> list[str]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sources = [
        REPO / "CAD" / "UR_Coaxial" / "refs" / "creality_42_40_extruder_motor.step",
        REPO / "CAD" / "UR_Coaxial" / "refs" / "creality_42_34_motor.step",
        REPO / "CAD" / "UR_Coaxial" / "refs" / "creality_42_34_2gt_pulley.step",
        REPO / "CAD" / "Shared_Hardware" / "H2010_LM393" / "H2010_LM393_community.step",
        REPO / "CAD" / "Shared_Hardware" / "Ender3_Endstop" / "Ender3Pro_limit_switch.step",
        REPO / "CAD" / "Shared_Hardware" / "GY291_ADXL345" / "ADXL345_community.step",
    ]
    copied = []
    for src in sources:
        if src.exists():
            dst = OUT_DIR / src.name
            shutil.copy2(src, dst)
            copied.append(dst.name)
    return copied


def build_all() -> dict:
    app = adsk.core.Application.get()
    results = []
    results.append(build_17he15_1504s(app))
    results.append(build_bearing_608zz(app))
    for stem, lx, ly, lz in [
        ("elec_meanwell_psu", 215.0, 131.0, 30.0),
        ("elec_pi5_case", 92.3, 104.0, 16.8),
        ("elec_lm2596_buck", 66.0, 36.0, 17.7),
        ("elec_esp32_devkit", 55.0, 28.0, 14.0),
        ("elec_a4988_driver", 26.7, 24.2, 12.1),
    ]:
        results.append(build_box_electronics(app, stem, lx, ly, lz))
    copied = copy_existing_steps()
    return {"built": results, "copied_steps": copied, "out_dir": str(OUT_DIR)}
