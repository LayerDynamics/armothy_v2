"""Build standalone Fusion 360 (.f3d + .step) printable Base + J1 mechanical part files.

100% INTERNAL optical encoders & home switches — ZERO external protruding disks or brackets!
Sleek UR5 coaxial Dia 104 mm J1 turret enclosing:
  Z = 0.00..0.40 : Base removable bottom plate (6x M4 perimeter + 4x M5 corner bench mount)
  Z = 0.40..5.80 : Base electronics plinth (cavity Z=0.4..5.4, top deck Z=5.4..5.8)
  Z = 5.40..9.40 : Creality 42-40 motor body (bore R=32.5 mm clears +8.7 mm side JST)
  Z = 9.40..9.80 : J1 NEMA 17 bulkhead (Dia 22.4 mm pilot + 4x M3 on 31 mm pitch)
  Z = 9.90..10.90: J1 6:1 M1.0 involute planetary (12T sun + 3x 24T planets + 60T internal ring)
  Z = 10.92..11.62: 3x 608-ZZ slew-ring support bearings at R=41.0 mm (120/240/315 deg) inside Dia 104 mm turret
  Z = 11.40..13.20: INTERNAL Dia 96 mm encoder chamber inside the sleek Dia 104 mm rotating turret skirt!
                    - Internal replaceable 96-slot optical encoder disk (OD=74 mm, slots R=29..36 mm, Z=12.20..12.38 cm)
                    - Dual H2010 optical interrupters (0 & 45.9375 deg) & Ender 3 home switch (180 deg)
                      mounted on stationary internal posts completely INSIDE the Dia 104 mm drum!
  Z = 13.60..18.20: J2 shoulder neck with continuous Dia 20 mm internal cable passage into J2 cavity
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

REPO = Path("/Users/ryanoboyle/armothy-v2")
OUT_DIR = REPO / "CAD" / "UR_Coaxial" / "parts" / "base_j1"

Z_BOT_PLATE = 0.40
Z_PLINTH_TOP = 5.80
R_J1 = 5.20            # Sleek Dia 104 mm J1 turret (ZERO external protrusions!)
Z_J1_STAT_TOP = 11.20  # Stationary turret top
Z_J1_ROT_BOT = 11.40   # Rotating turret skirt bottom (2 mm clean seam gap above Z=11.20!)
Z_J1_ROT_TOP = 13.60   # 1.0 mm clear below J2 Dia 90 mm drum bottom (182 - 45 = 137 mm)
Z_J2 = 18.20
R_J2 = 4.50
Y_J2_STAT_0 = -4.40
Y_J2_STAT_1 = 2.80

SLEW_ANGLES_DEG = (120.0, 240.0, 315.0)
R_SLEW = 3.65          # 41.0 + 11.0 = 52.0 -> keep inside Dia 104 mm turret!

M5_CORNERS = [(-10.6, -6.6, 0.275), (-10.6, 6.6, 0.275), (10.6, -6.6, 0.275), (10.6, 6.6, 0.275)]
M4_PLATE_CLR = [(-7.2, -7.3, 0.22), (7.2, -7.3, 0.22), (-7.2, 7.3, 0.22), (7.2, 7.3, 0.22),
                (-11.3, 0.0, 0.22), (11.3, 0.0, 0.22)]
M4_PLATE_TAP = [(x, y, 0.17) for x, y, _ in M4_PLATE_CLR]


def _new_doc(app):
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    return doc, des, des.rootComponent


def _export_and_close(doc, des, stem: str) -> dict:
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
        "p1s_ok": max(dims_mm) <= 256.0,
        "timeline_errors": errs,
        "step_bytes": step_path.stat().st_size,
        "f3d_bytes": f3d_path.stat().st_size,
    }


def _xy_plane(comp, z_cm: float):
    pin = comp.constructionPlanes.createInput()
    nz = comp.xYConstructionPlane.geometry.normal.z
    pin.setByOffset(comp.xYConstructionPlane, adsk.core.ValueInput.createByReal(z_cm if nz > 0 else -z_cm))
    return comp.constructionPlanes.add(pin), (1.0 if nz > 0 else -1.0)


def _xz_plane(comp, y_cm: float):
    pin = comp.constructionPlanes.createInput()
    ny = comp.xZConstructionPlane.geometry.normal.y
    pin.setByOffset(comp.xZConstructionPlane, adsk.core.ValueInput.createByReal(y_cm if ny > 0 else -y_cm))
    return comp.constructionPlanes.add(pin), (1.0 if ny > 0 else -1.0)


def _yz_plane(comp, x_cm: float):
    pin = comp.constructionPlanes.createInput()
    nx = comp.yZConstructionPlane.geometry.normal.x
    pin.setByOffset(comp.yZConstructionPlane, adsk.core.ValueInput.createByReal(x_cm if nx > 0 else -x_cm))
    return comp.constructionPlanes.add(pin), (1.0 if nx > 0 else -1.0)


def _extrude_xy_rounded_rect(comp, hw, hh, r_corner, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    lines = sk.sketchCurves.sketchLines
    arcs = sk.sketchCurves.sketchArcs
    cx, cy = hw - r_corner, hh - r_corner
    pts = [
        (cx, -hh), (hw, -cy), (hw, cy), (cx, hh),
        (-cx, hh), (-hw, cy), (-hw, -cy), (-cx, -hh),
    ]
    spts = [sk.modelToSketchSpace(adsk.core.Point3D.create(x, y, z0)) for x, y in pts]
    lines.addByTwoPoints(spts[7], spts[0])
    lines.addByTwoPoints(spts[1], spts[2])
    lines.addByTwoPoints(spts[3], spts[4])
    lines.addByTwoPoints(spts[5], spts[6])
    for idx, (ccx, ccy) in enumerate([(cx, -cy), (cx, cy), (-cx, cy), (-cx, -cy)]):
        c_pt = sk.modelToSketchSpace(adsk.core.Point3D.create(ccx, ccy, z0))
        arcs.addByCenterStartSweep(c_pt, spts[idx * 2], math.pi / 2.0)
    best = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    ein = comp.features.extrudeFeatures.createInput(best, op)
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
    cands = [sk.profiles.item(i) for i in range(sk.profiles.count)]
    if r_in > 0:
        cands = [p for p in cands if p.profileLoops.count == 2]
    best = max(cands, key=lambda p: p.areaProperties().area)
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _extrude_xy_circles(comp, centers_r, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    for cx, cy, r in centers_r:
        cpt = sk.modelToSketchSpace(adsk.core.Point3D.create(cx, cy, z0))
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r)
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        profs.add(sk.profiles.item(i))
    ein = comp.features.extrudeFeatures.createInput(profs, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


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


def _extrude_yz_rect(comp, y0, z0, y1, z1, x0, x1, op, body=None, name=None):
    pl, sgn = _yz_plane(comp, x0)
    sk = comp.sketches.add(pl)
    p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(x0, y0, z0))
    p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(x0, y1, z1))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)
    ein = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((x1 - x0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _extrude_xz_rect(comp, x0, z0, x1, z1, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(x0, y0, z0))
    p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(x1, y0, z1))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)
    ein = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _extrude_xz_annulus(comp, cx, cz, r_out, r_in, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    cpt = sk.modelToSketchSpace(adsk.core.Point3D.create(cx, y0, cz))
    sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_out)
    if r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_in)
    cands = [sk.profiles.item(i) for i in range(sk.profiles.count)]
    if r_in > 0:
        cands = [p for p in cands if p.profileLoops.count == 2]
    best = max(cands, key=lambda p: p.areaProperties().area)
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _extrude_xz_circles(comp, centers_r, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    for cx, cz, r in centers_r:
        cpt = sk.modelToSketchSpace(adsk.core.Point3D.create(cx, y0, cz))
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r)
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        profs.add(sk.profiles.item(i))
    ein = comp.features.extrudeFeatures.createInput(profs, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _involute_gear_points_2d(
    num_teeth: int,
    module_cm: float,
    pressure_deg: float = 20.0,
    backlash_cm: float = 0.018,
    internal: bool = False,
    n_flank: int = 4,
) -> list[tuple[float, float]]:
    alpha = math.radians(pressure_deg)
    rp = 0.5 * num_teeth * module_cm
    rb = rp * math.cos(alpha)
    if not internal:
        ra = rp + 0.95 * module_cm
        rf = max(rp - 1.25 * module_cm, 0.10)
        half_tooth = (math.pi / (2.0 * num_teeth)) - (backlash_cm / (2.0 * rp))
    else:
        ra = rp + 1.25 * module_cm
        rf = rp - 0.85 * module_cm
        half_tooth = (math.pi / (2.0 * num_teeth)) + (backlash_cm / (2.0 * rp))
    inv_alpha = math.tan(alpha) - alpha

    def _inv_angle_at_r(r: float) -> float:
        if r <= rb:
            return 0.0
        phi = math.acos(min(1.0, rb / r))
        return math.tan(phi) - phi

    base_half = half_tooth + inv_alpha
    pts: list[tuple[float, float]] = []
    pitch_step = 2.0 * math.pi / num_teeth
    r_start = max(rf, rb)
    r_vals = [r_start + (ra - r_start) * (j / float(n_flank)) for j in range(n_flank + 1)]
    for k in range(num_teeth):
        center = k * pitch_step
        if rf < rb:
            ang_rf = center - base_half
            pts.append((rf * math.cos(ang_rf), rf * math.sin(ang_rf)))
        for r in r_vals:
            ang = center - (base_half - _inv_angle_at_r(r))
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        for r in reversed(r_vals):
            ang = center + (base_half - _inv_angle_at_r(r))
            pts.append((r * math.cos(ang), r * math.sin(ang)))
        if rf < rb:
            ang_rf2 = center + base_half
            pts.append((rf * math.cos(ang_rf2), rf * math.sin(ang_rf2)))
    return pts


def _extrude_xy_polygon(comp, pts_2d, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    spts = [sk.modelToSketchSpace(adsk.core.Point3D.create(x, y, z0)) for x, y in pts_2d]
    n = len(spts)
    for i in range(n):
        lines.addByTwoPoints(spts[i], spts[(i + 1) % n])
    sk.isComputeDeferred = False
    best = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def _extrude_xz_polygon(comp, pts_2d, cx, cz, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    spts = [sk.modelToSketchSpace(adsk.core.Point3D.create(cx + px, y0, cz + pz)) for px, pz in pts_2d]
    n = len(spts)
    for i in range(n):
        lines.addByTwoPoints(spts[i], spts[(i + 1) % n])
    sk.isComputeDeferred = False
    best = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None:
        ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name:
        f.name = name
    return f


def build_base_plinth_and_j1_housing(app) -> dict:
    """Sleek Dia 104 mm stationary J1 turret housing 60T ring + 3x 608-ZZ slew seats + internal sensor deck."""
    doc, des, root = _new_doc(app)
    _extrude_xy_rounded_rect(root, 12.0, 8.0, 2.8, Z_BOT_PLATE, Z_PLINTH_TOP,
                             adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "Plinth_shell")
    b = root.bRepBodies.item(0)
    b.name = "base_plinth_and_j1_housing"

    _extrude_xy_rounded_rect(root, 11.4, 7.4, 2.2, Z_BOT_PLATE, Z_PLINTH_TOP - 0.40,
                             adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Electronics_cavity")
    _extrude_xy_circles(root, M4_PLATE_TAP, Z_BOT_PLATE, Z_BOT_PLATE + 1.0,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Plinth_rim_6xM4_pilots")
    _extrude_xy_circles(root, M5_CORNERS, Z_BOT_PLATE, Z_PLINTH_TOP,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Plinth_4xM5_bench")
    _extrude_yz_rect(root, -3.5, 3.6, 3.5, 5.1, -12.0, -11.3,
                     adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Pi5_IO_cutout")
    _extrude_yz_rect(root, -4.5, 1.0, 4.5, 3.0, 11.3, 12.0,
                     adsk.fusion.FeatureOperations.CutFeatureOperation, b, "PSU_AC_vent_cutout")
    _extrude_xz_rect(root, 4.5, 3.8, 7.0, 4.7, -8.0, -7.3,
                     adsk.fusion.FeatureOperations.CutFeatureOperation, b, "ESP32_USBC_slot")

    # Sleek Dia 104 mm stationary J1 turret (NO protruding collar!)
    _extrude_xy_annulus(root, 0.0, 0.0, R_J1, 0.0, Z_PLINTH_TOP, Z_J1_STAT_TOP,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J1_stationary_turret")
    # Creality 42-40 motor cavity (Dia 65 mm)
    _extrude_xy_circles(root, [(0.0, 0.0, 3.25)], Z_PLINTH_TOP - 0.40, 9.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_42_40_motor_bore")
    # NEMA 17 bulkhead (Z = 9.4..9.8 cm)
    _extrude_xy_circles(root, [(0.0, 0.0, 1.12)], 9.40, 9.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_NEMA17_pilot")
    m3_j1 = [(sx * 1.55, sy * 1.55, 0.17) for sx in (-1, 1) for sy in (-1, 1)]
    _extrude_xy_circles(root, m3_j1, 9.40, 9.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_NEMA17_4xM3")
    _extrude_xy_circles(root, [(0.0, 0.0, 3.15)], 9.80, 9.90,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_gear_floor_relief")
    # Real 60T M1.0 involute internal ring gear (Z = 9.9..10.9 cm)
    ring_pts = _involute_gear_points_2d(60, 0.10, pressure_deg=20.0, backlash_cm=0.020, internal=True, n_flank=3)
    _extrude_xy_polygon(root, ring_pts, 9.90, 10.90,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_60T_M1_ring_gear")
    # Internal recess above ring gear (Z = 10.9..11.2 cm, Dia 64 mm)
    _extrude_xy_circles(root, [(0.0, 0.0, 3.20)], 10.90, Z_J1_STAT_TOP,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_carrier_recess")
    # 3x internal 608-ZZ slew-bearing pockets at R=41.0 mm (120/240/315 deg, Z=10.92..11.20 cm)
    slew_pockets = [(R_SLEW * math.cos(math.radians(a)), R_SLEW * math.sin(math.radians(a)), 1.115) for a in SLEW_ANGLES_DEG]
    _extrude_xy_circles(root, slew_pockets, 10.92, Z_J1_STAT_TOP,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_3x_608ZZ_slew_pockets")
    # Internal sensor mounting taps at R=4.1 cm (0/45/180 deg) — completely inside Dia 104 mm turret!
    rim_m3 = [(4.10 * math.cos(math.radians(a)), 4.10 * math.sin(math.radians(a)), 0.14) for a in (0, 45, 180)]
    _extrude_xy_circles(root, rim_m3, Z_J1_STAT_TOP - 0.60, Z_J1_STAT_TOP,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_internal_sensor_taps")
    return _export_and_close(doc, des, "base_plinth_and_j1_housing")


def build_j1_encoder_disk_96slot(app) -> dict:
    """100% INTERNAL replaceable 96-slot optical encoder disk (OD=70 mm, slots R=28..34 mm, Z=12.00..12.16 cm).

    Completely enclosed inside the Dia 104 mm J1 rotating turret internal chamber (ID=96 mm)!
    """
    doc, des, root = _new_doc(app)
    _extrude_xy_annulus(root, 0.0, 0.0, 3.40, 2.27, 12.16, 12.32,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J1_internal_encoder_disk")
    b = root.bRepBodies.item(0)
    b.name = "j1_encoder_disk_96slot"

    pl, sgn = _xy_plane(root, 12.16)
    sk = root.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    r_in_s, r_out_s = 2.70, 3.32
    n_slots = 96
    step = 2.0 * math.pi / n_slots
    half_slot = step * 0.24
    for k in range(n_slots):
        a0 = k * step - half_slot
        a1 = k * step + half_slot
        p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a0), r_in_s * math.sin(a0), 12.16))
        p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a0), r_out_s * math.sin(a0), 12.16))
        p3 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a1), r_out_s * math.sin(a1), 12.16))
        p4 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a1), r_in_s * math.sin(a1), 12.16))
        lines.addByTwoPoints(p1, p2)
        lines.addByTwoPoints(p2, p3)
        lines.addByTwoPoints(p3, p4)
        lines.addByTwoPoints(p4, p1)
    sk.isComputeDeferred = False
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        profs.add(sk.profiles.item(i))
    ein = root.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal(0.16 * sgn))
    ein.participantBodies = [b]
    root.features.extrudeFeatures.add(ein).name = "Cut_96_optical_slots"
    return _export_and_close(doc, des, "j1_encoder_disk_96slot")


def build_j1_rotating_turret_and_j2_drum(app) -> dict:
    """Sleek Dia 104 mm J1 rotating turret with INTERNAL Dia 96 mm encoder chamber + J2 Dia 90 mm drum."""
    doc, des, root = _new_doc(app)
    # Outer Dia 104 mm turret drum (Z = 11.40..13.60 cm)
    _extrude_xy_annulus(root, 0.0, 0.0, R_J1, 0.0, Z_J1_ROT_BOT, Z_J1_ROT_TOP,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J1_rotating_turret")
    b = root.bRepBodies.item(0)
    b.name = "j1_rotating_turret_and_j2_drum"

    # INTERNAL hollow encoder & sensor chamber (Dia 96 mm, R=4.80 cm, Z=11.40..13.10 cm)
    # Leaves 4.0 mm sleek outer wall + encloses 96-slot disk (OD 70 mm) + dual H2010 + home switch completely inside!
    _extrude_xy_annulus(root, 0.0, 0.0, 4.80, 2.25, Z_J1_ROT_BOT, 13.30,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_internal_encoder_chamber")
    # Planet carrier hub descending from center (R = 2.25 cm, Z = 10.95..11.40 cm)
    _extrude_xy_annulus(root, 0.0, 0.0, 2.25, 0.35, 10.95, Z_J1_ROT_BOT,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J1_planet_carrier_hub")
    # Clean Creality 42-40 24 mm shaft clearance bore (Dia 7.0 mm up to Z = 12.1 cm)
    _extrude_xy_circles(root, [(0.0, 0.0, 0.35)], 10.95, 12.10,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_42_40_shaft_clearance_bore")
    # 3x M5 planet carrier pin taps (R = 1.80 cm, 0/120/240 deg)
    pins_m5 = [(1.80 * math.cos(math.radians(a)), 1.80 * math.sin(math.radians(a)), 0.21) for a in (0, 120, 240)]
    _extrude_xy_circles(root, pins_m5, 10.95, 12.10,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J1_3xM5_planet_pin_taps")

    # Shoulder pedestal neck rising into J2 stationary drum
    _extrude_xy_annulus(root, 0.0, -0.80, 3.60, 1.00, Z_J1_ROT_TOP, Z_J2,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J2_shoulder_neck")
    # J2 Stationary Coaxial Drum (Dia 90 mm, Y = -4.4..+2.8 cm)
    _extrude_xz_annulus(root, 0.0, Z_J2, R_J2, 0.0, Y_J2_STAT_0, Y_J2_STAT_1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J2_stationary_drum")
    # J2 17HE15-1504S motor bore (Dia 62 mm)
    _extrude_xz_circles(root, [(0.0, Z_J2, 3.10)], Y_J2_STAT_0, -0.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_17HE15_motor_bore")
    # Continuous Dia 20 mm internal cable passage from J1 hollow bore up into J2 motor cavity!
    _extrude_xy_circles(root, [(0.0, -0.80, 1.00)], 12.10, Z_J2 - 2.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Continuous_J1_to_J2_cable_passage")
    # J2 NEMA 17 bulkhead (Y = -0.4..+0.16 cm)
    _extrude_xz_circles(root, [(0.0, Z_J2, 1.12)], -0.40, 0.16,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_NEMA17_pilot")
    m3_j2 = [(sx * 1.55, Z_J2 + sz * 1.55, 0.17) for sx in (-1, 1) for sz in (-1, 1)]
    _extrude_xz_circles(root, m3_j2, -0.40, 0.16,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_NEMA17_4xM3")
    # Real J2 54T M1.25 involute internal ring gear
    ring54_pts = _involute_gear_points_2d(54, 0.125, pressure_deg=20.0, backlash_cm=0.022, internal=True, n_flank=3)
    _extrude_xz_polygon(root, ring54_pts, 0.0, Z_J2, 0.15, 2.02,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_54T_M1.25_ring_gear")
    # J2 inner 608-ZZ bearing seat
    _extrude_xz_circles(root, [(0.0, Z_J2, 1.1075)], 2.06, Y_J2_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_inner_608ZZ_seat")
    _extrude_xz_circles(root, [(0.0, Z_J2, 0.85)], 2.02, 2.06,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_608ZZ_retaining_lip")
    # 4x M4 taps on left end-cap face
    cap_m4 = [(3.80 * math.cos(math.radians(a)), Z_J2 + 3.80 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J2_STAT_0, Y_J2_STAT_0 + 0.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_cap_L_4xM4_taps")
    return _export_and_close(doc, des, "j1_rotating_turret_and_j2_drum")


def build_internal_j1_updates() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_base_plinth_and_j1_housing(app),
        build_j1_encoder_disk_96slot(app),
        build_j1_rotating_turret_and_j2_drum(app),
    ]
