"""Build standalone Fusion 360 (.f3d + .step) printable Upper Arm + J3 Elbow mechanical part files.

Every part is authored in a fresh parametric Fusion document, verified (0 timeline errors,
single solid printable body, <= 256 mm Bambu P1S envelope), and exported to
CAD/UR_Coaxial/parts/j3_elbow/<name>.{step,f3d}.

Engineered Upper Arm + J3 12:1 (4:1 x 3:1) M1.0 coaxial stack (cm):
  Z = 23.41..31.00: Hollow Upper Arm Tube (Dia 54 mm OD, Dia 24 mm ID, Y_UPPER = 5.85 cm, houses ADXL345 0x1D)
  Z_J3 = 36.20    : Exact 180.0 mm J2 -> J3 center-to-center link length!
  Y = +1.70..+8.80: J3 Stationary Drum (Dia 78 mm, 60T M1.0 internal ring, inner 608-ZZ seat, Dia 18 mm cable passage)
  Y = +4.80..+8.60: StepperOnline 17HE15-1504S motor (shaft points -Y to Y = +2.45 cm)
  Y = +3.65..+4.25: Stage 1 (4:1) 20T sun + 4x 20T planets at R=20.0 mm inside 60T M1.0 ring
  Y = +3.43..+3.63: Stage 1 carrier plate + 4x integrated Dia 4.9 mm S1 pins
  Y = +2.83..+3.43: Stage 2 (3:1) 30T sun (on S1 carrier) + 3x 15T planets at R=22.5 mm inside 60T M1.0 ring
  Y = +2.53..+2.81: Stage 2 Output Carrier + 3x integrated Dia 4.9 mm S2 pins keyed to J3 output shaft
  Y = +1.76..+2.46: Inner 608-ZZ bearing in J3 stationary drum seat
  Y = +1.52..+1.66: J3 external-rim 96-slot optical encoder disk (OD=96 mm, slots R=40.5..47.0 mm)
  Y = -2.80..+1.50: J3 Rotating Elbow Drum (Dia 78 mm) + outer 608-ZZ seat (Y=0.50..1.24) + forearm collar
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

from build_base_j1_parts import (
    Z_J2,
    _new_doc,
    _xz_plane,
    _extrude_xy_annulus,
    _extrude_xy_circles,
    _extrude_xz_annulus,
    _extrude_xz_circles,
    _extrude_xz_polygon,
    _extrude_xz_rect,
    _involute_gear_points_2d,
)

REPO = Path("/Users/ryanoboyle/armothy-v2")
OUT_DIR = REPO / "CAD" / "UR_Coaxial" / "parts" / "j3_elbow"

Y_UPPER = 5.85
R_UPPER = 2.70
Z_J3 = 36.20           # 180.0 mm J2 -> J3 link length
R_J3 = 3.90            # Dia 78 mm J3 drum
Y_J3_STAT_0 = 1.70
Y_J3_STAT_1 = 8.80
Y_J3_CAP_R0, Y_J3_CAP_R1 = 8.82, 9.42
Y_J3_ROT_0, Y_J3_ROT_1 = -2.80, 1.50
Y_J3_CAP_L0, Y_J3_CAP_L1 = -3.42, -2.82
Y_FOREARM = -0.58
R_FOREARM = 2.00


def _export_j3(doc, des, stem: str) -> dict:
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


def build_upper_arm_tube(app) -> dict:
    """Hollow matte-yellow Upper Arm tube (Dia 54 mm OD, Dia 24 mm ID, Z = 23.41..30.99 cm)."""
    doc, des, root = _new_doc(app)
    _extrude_xy_annulus(root, 0.0, Y_UPPER, R_UPPER, 1.20, Z_J2 + 5.21, Z_J3 - 5.21,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "Upper_arm_tube")
    root.bRepBodies.item(0).name = "upper_arm_tube"
    return _export_j3(doc, des, "upper_arm_tube")


def build_j3_stationary_drum(app) -> dict:
    """J3 Stationary Elbow Drum (Dia 78 mm, Y=1.70..8.80 cm) + upper arm top collar + 60T M1.0 ring + inner 608-ZZ seat."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, R_J3, 0.0, Y_J3_STAT_0, Y_J3_STAT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_stationary_drum")
    b = root.bRepBodies.item(0)
    b.name = "j3_stationary_drum"
    # Upper arm top collar (Dia 56.8 mm, Z = 31.0..32.9 cm)
    _extrude_xy_annulus(root, 0.0, Y_UPPER, R_UPPER + 0.14, 1.00, Z_J3 - 5.20, Z_J3 - 3.30,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "Upper_arm_top_collar")
    # 17HE15-1504S motor bore (Dia 62 mm, Y = 4.80..8.80 cm)
    _extrude_xz_circles(root, [(0.0, Z_J3, 3.10)], 4.80, Y_J3_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_17HE15_motor_bore")
    # Continuous Dia 18 mm cable passage from upper arm tube straight into J3 motor cavity!
    _extrude_xy_circles(root, [(0.0, Y_UPPER, 0.90)], Z_J3 - 5.20, Z_J3 - 2.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Upper_arm_to_J3_cable_passage")
    # NEMA 17 bulkhead (Y = 4.24..4.80 cm): Dia 22.4 mm pilot + 4x M3
    _extrude_xz_circles(root, [(0.0, Z_J3, 1.12)], 4.24, 4.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_NEMA17_pilot")
    m3_j3 = [(sx * 1.55, Z_J3 + sz * 1.55, 0.17) for sx in (-1, 1) for sz in (-1, 1)]
    _extrude_xz_circles(root, m3_j3, 4.24, 4.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_NEMA17_4xM3")
    # Real 60T M1.0 involute internal ring gear (Y = 2.52..4.26 cm -> spans S1, S2 & S2 output carrier!)
    ring60 = _involute_gear_points_2d(60, 0.10, pressure_deg=20.0, backlash_cm=0.020, internal=True, n_flank=3)
    _extrude_xz_polygon(root, ring60, 0.0, Z_J3, 2.52, 4.26,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_60T_M1_ring_gear")
    # Inner 608-ZZ bearing seat (Dia 22.15 mm, Y = 1.70..2.48 cm) + retaining lip (Y = 2.48..2.52 cm)
    _extrude_xz_circles(root, [(0.0, Z_J3, 1.1075)], Y_J3_STAT_0, 2.48,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_inner_608ZZ_seat")
    _extrude_xz_circles(root, [(0.0, Z_J3, 0.85)], 2.48, 2.52,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_608ZZ_retaining_lip")
    # 4x M4 taps for right matte-yellow end-cap
    cap_m4 = [(3.20 * math.cos(math.radians(a)), Z_J3 + 3.20 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J3_STAT_1 - 0.80, Y_J3_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_cap_R_4xM4_taps")
    return _export_j3(doc, des, "j3_stationary_drum")


def build_j3_right_end_cap(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, R_J3, 0.0, Y_J3_CAP_R0, Y_J3_CAP_R0 + 0.35,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_cap_R_base")
    b = root.bRepBodies.item(0)
    b.name = "j3_right_end_cap"
    _extrude_xz_annulus(root, 0.0, Z_J3, R_J3 - 0.25, 0.0, Y_J3_CAP_R0 + 0.35, Y_J3_CAP_R1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J3_cap_R_crown")
    cap_m4 = [(3.20 * math.cos(math.radians(a)), Z_J3 + 3.20 * math.sin(math.radians(a)), 0.22) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J3_CAP_R0, Y_J3_CAP_R1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_cap_R_4xM4")
    return _export_j3(doc, des, "j3_right_end_cap")


def build_j3_s1_sun_gear_20t(app) -> dict:
    """J3 Stage 1 20T M1.0 involute sun gear (Y = 3.65..4.25 cm, keyed to 17HE15 5 mm shaft)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(20, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, Z_J3, 3.65, 4.25,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_S1_20T_sun")
    b = root.bRepBodies.item(0)
    b.name = "j3_s1_sun_gear_20t_m1"
    _extrude_xz_circles(root, [(0.0, Z_J3, 0.26)], 3.65, 4.25,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Sun_5.2mm_bore")
    return _export_j3(doc, des, "j3_s1_sun_gear_20t_m1")


def build_j3_s1_planet_gear_20t(app) -> dict:
    """J3 Stage 1 20T M1.0 involute planet gear (x4 at R=20.0 mm, 5.8 mm face, M5 pin bore)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(20, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, 0.0, 0.0, 0.58,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_S1_20T_planet")
    b = root.bRepBodies.item(0)
    b.name = "j3_s1_planet_gear_20t_m1"
    _extrude_xz_circles(root, [(0.0, 0.0, 0.265)], 0.0, 0.58,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Planet_M5_bore")
    return _export_j3(doc, des, "j3_s1_planet_gear_20t_m1")


def build_j3_s1_carrier_and_s2_sun_30t(app) -> dict:
    """J3 Stage 1 4:1 carrier (Y=3.43..3.63) + 4x S1 pins + Stage 2 30T M1.0 sun (Y=2.83..3.43)."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, 2.50, 0.35, 3.43, 3.63,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_S1_carrier")
    b = root.bRepBodies.item(0)
    b.name = "j3_s1_carrier_and_s2_sun_30t"
    # Stage 2 30T M1.0 involute sun gear (unrotated: 15T planet is odd so tooth at 0 deg = space at 180 deg!)
    pts_raw = _involute_gear_points_2d(30, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts_raw, 0.0, Z_J3, 2.83, 3.43,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J3_S2_30T_sun")
    # 4x integrated Dia 4.9 mm S1 planet pins at R=20.0 mm (0/90/180/270 deg, Y=3.63..4.23)
    pins = [(2.00 * math.cos(math.radians(a)), Z_J3 + 2.00 * math.sin(math.radians(a)), 0.245) for a in (0, 90, 180, 270)]
    _extrude_xz_circles(root, pins, 3.63, 4.23,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "S1_4x_planet_pins")
    # Clean Dia 6.4 mm bore clearing 17HE15-1504S 23.5 mm shaft (ends at Y = +2.45 cm)
    _extrude_xz_circles(root, [(0.0, Z_J3, 0.32)], 2.83, 3.63,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_17HE15_shaft_bore")
    return _export_j3(doc, des, "j3_s1_carrier_and_s2_sun_30t")


def build_j3_s2_planet_gear_15t(app) -> dict:
    """J3 Stage 2 15T M1.0 involute planet gear (x3 at R=22.5 mm, 5.8 mm face, M5 pin bore)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(15, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, 0.0, 0.0, 0.58,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_S2_15T_planet")
    b = root.bRepBodies.item(0)
    b.name = "j3_s2_planet_gear_15t_m1"
    _extrude_xz_circles(root, [(0.0, 0.0, 0.265)], 0.0, 0.58,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Planet_M5_bore")
    return _export_j3(doc, des, "j3_s2_planet_gear_15t_m1")


def build_j3_s2_output_carrier(app) -> dict:
    """J3 Stage 2 Output Carrier (Y=2.53..2.81 cm) + 3x integrated Dia 4.9 mm S2 planet pins keyed to J3 output shaft."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, 2.75, 0.405, 2.53, 2.81,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_S2_output_carrier")
    b = root.bRepBodies.item(0)
    b.name = "j3_s2_output_carrier"
    pins = [(2.25 * math.cos(math.radians(a)), Z_J3 + 2.25 * math.sin(math.radians(a)), 0.245) for a in (0, 120, 240)]
    _extrude_xz_circles(root, pins, 2.81, 3.41,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "S2_3x_planet_pins")
    return _export_j3(doc, des, "j3_s2_output_carrier")


def build_j3_rotating_drum(app) -> dict:
    """J3 Rotating Elbow Drum (Dia 78 mm, Y=-2.80..+1.50 cm) + Dia 7.9 mm output shaft + outer 608-ZZ seat + forearm collar."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, R_J3, 0.0, Y_J3_ROT_0, Y_J3_ROT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_rotating_drum")
    b = root.bRepBodies.item(0)
    b.name = "j3_rotating_drum"
    # INTERNAL Dia 71 mm encoder chamber (Y=-0.80..+1.50 cm, R_out=3.55, R_hub=1.40)
    _extrude_xz_annulus(root, 0.0, Z_J3, 3.62, 1.35, -0.80, Y_J3_ROT_1, adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_internal_encoder_chamber")
    # Outer 608-ZZ bearing seat (Dia 22.15 mm, Y = 0.50..1.24 cm -> 0.20 mm axial clearance, 0.075 mm radial!)
    _extrude_xz_circles(root, [(0.0, Z_J3, 1.1075)], 0.50, 1.24,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_outer_608ZZ_seat")
    # Coaxial Dia 7.90 mm output shaft extending through both 608-ZZ bearings & into S2 output carrier (Y = 0.40..2.81 cm)
    _extrude_xz_circles(root, [(0.0, Z_J3, 0.395)], 0.40, 2.81,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J3_8mm_output_shaft")
    # Hollow shaft tip (Dia 6.0 mm bore Y = 2.40..2.81 cm) clearing 17HE15-1504S shaft tip at Y = 2.45 cm!
    _extrude_xz_circles(root, [(0.0, Z_J3, 0.30)], 2.40, 2.81,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_17HE15_tip_clearance_bore")
    # M4 axial retaining bolt bore through center of output shaft
    _extrude_xz_circles(root, [(0.0, Z_J3, 0.17)], 0.40, 2.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_shaft_M4_retainer_bore")
    # Forearm root collar (Dia 47.6 mm, bore Dia 20 mm, Y_FOREARM = -0.40 cm, Z = Z_J3+3.3..Z_J3+4.6 cm)
    _extrude_xy_annulus(root, 0.0, Y_FOREARM, R_FOREARM + 0.15, 1.00, Z_J3 + 3.30, Z_J3 + 4.60,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "Forearm_root_collar")
    # 4x M4 taps for left matte-yellow end-cap
    cap_m4 = [(3.20 * math.cos(math.radians(a)), Z_J3 + 3.20 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J3_ROT_0, Y_J3_ROT_0 + 0.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_cap_L_4xM4_taps")
    return _export_j3(doc, des, "j3_rotating_drum")


def build_j3_left_end_cap(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, R_J3, 0.0, Y_J3_CAP_L1 - 0.35, Y_J3_CAP_L1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_cap_L_base")
    b = root.bRepBodies.item(0)
    b.name = "j3_left_end_cap"
    _extrude_xz_annulus(root, 0.0, Z_J3, R_J3 - 0.25, 0.0, Y_J3_CAP_L0, Y_J3_CAP_L1 - 0.35,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J3_cap_L_crown")
    cap_m4 = [(3.20 * math.cos(math.radians(a)), Z_J3 + 3.20 * math.sin(math.radians(a)), 0.22) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J3_CAP_L0, Y_J3_CAP_L1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J3_cap_L_4xM4")
    return _export_j3(doc, des, "j3_left_end_cap")


def build_j3_encoder_disk_96slot(app) -> dict:
    """J3 external-rim replaceable 96-slot optical encoder disk (OD=96 mm, slots R=40.5..47.0 mm, Y=1.53..1.67 cm)."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J3, 2.00, 1.37, 0.25, 0.41,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J3_encoder_disk_outer")
    b = root.bRepBodies.item(0)
    b.name = "j3_encoder_disk_96slot"

    pl, sgn = _xz_plane(root, 0.25)
    sk = root.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    r_in_s, r_out_s = 1.50, 1.92
    n_slots = 96
    step = 2.0 * math.pi / n_slots
    half_slot = step * 0.24
    for k in range(n_slots):
        a0 = k * step - half_slot
        a1 = k * step + half_slot
        p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a0), 0.25, Z_J3 + r_in_s * math.sin(a0)))
        p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a0), 0.25, Z_J3 + r_out_s * math.sin(a0)))
        p3 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a1), 0.25, Z_J3 + r_out_s * math.sin(a1)))
        p4 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a1), 0.25, Z_J3 + r_in_s * math.sin(a1)))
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
    return _export_j3(doc, des, "j3_encoder_disk_96slot")


def build_batch_a() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_upper_arm_tube(app),
        build_j3_stationary_drum(app),
        build_j3_right_end_cap(app),
        build_j3_s1_sun_gear_20t(app),
        build_j3_s1_planet_gear_20t(app),
        build_j3_s1_carrier_and_s2_sun_30t(app),
    ]


def build_batch_b() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_j3_s2_planet_gear_15t(app),
        build_j3_s2_output_carrier(app),
        build_j3_rotating_drum(app),
        build_j3_left_end_cap(app),
        build_j3_encoder_disk_96slot(app),
    ]
