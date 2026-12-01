"""Build standalone Fusion 360 (.f3d + .step) printable J2 Shoulder mechanical part files.

Engineered J2 16:1 (4:1 x 4:1) M1.25 coaxial stack (cm):
  Y = -4.20..-0.40: StepperOnline 17HE15-1504S body (shaft Y=-0.40..+1.95 cm)
  Y = +0.16..+0.81: Stage 1 18T sun + 3x 18T planets inside 54T M1.25 ring (6.5 mm face)
  Y = +0.83..+1.03: Stage 1 4:1 carrier plate (2.0 mm thick)
  Y = +1.03..+1.68: Stage 2 18T sun + 3x 18T planets inside 54T M1.25 ring (6.5 mm face)
  Y = +1.70..+2.00: Stage 2 Output Carrier (3.0 mm thick) + 3x integrated 5 mm planet drive pins
                    keyed directly onto the J2 rotating Dia 7.9 mm output shaft!
  Y = +2.06..+2.76: Inner 608-ZZ bearing in stationary drum seat (0.075 mm radial clearance)
  Y = +3.00..+8.70: J2 rotating shoulder drum + outer 608-ZZ seat (Y=3.63..4.37, 0.20 mm axial clearance)
  Y = +2.82..+2.98: J2 external-rim 96-slot optical encoder disk (OD=106 mm) read by dual H2010 sensors
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

from build_base_j1_parts import (
    Z_J2,
    R_J2,
    _new_doc,
    _xz_plane,
    _extrude_xz_annulus,
    _extrude_xz_circles,
    _extrude_xz_polygon,
    _extrude_xy_annulus,
    _involute_gear_points_2d,
)

REPO = Path("/Users/ryanoboyle/armothy-v2")
OUT_DIR = REPO / "CAD" / "UR_Coaxial" / "parts" / "j2_shoulder"

Y_J2_CAP_L0, Y_J2_CAP_L1 = -5.02, -4.42
Y_J2_ROT_0, Y_J2_ROT_1 = 3.00, 8.70
Y_J2_CAP_R0, Y_J2_CAP_R1 = 8.72, 9.32
Y_UPPER = 5.85
R_UPPER = 2.70


def _export_j2(doc, des, stem: str) -> dict:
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


def build_j2_s1_sun_gear_18t(app) -> dict:
    """J2 Stage 1 18T M1.25 involute sun gear (Y = +0.16..+0.81 cm)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(18, 0.125, pressure_deg=20.0, backlash_cm=0.020, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, Z_J2, 0.16, 0.81,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J2_S1_18T_sun")
    b = root.bRepBodies.item(0)
    b.name = "j2_s1_sun_gear_18t_m125"
    _extrude_xz_circles(root, [(0.0, Z_J2, 0.26)], 0.16, 0.81,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Sun_5.2mm_shaft_bore")
    return _export_j2(doc, des, "j2_s1_sun_gear_18t_m125")


def build_j2_planet_gear_18t(app) -> dict:
    """J2 18T M1.25 involute planet gear (6.3 mm face width, M5 pin bore Dia 5.30 mm)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(18, 0.125, pressure_deg=20.0, backlash_cm=0.020, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, 0.0, 0.0, 0.63,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J2_18T_M1.25_planet")
    b = root.bRepBodies.item(0)
    b.name = "j2_planet_gear_18t_m125"
    _extrude_xz_circles(root, [(0.0, 0.0, 0.265)], 0.0, 0.63,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Planet_M5_bore")
    return _export_j2(doc, des, "j2_planet_gear_18t_m125")


def build_j2_s1_carrier_and_s2_sun(app) -> dict:
    """J2 Stage 1 4:1 carrier plate (Y=0.83..1.03) + 3x S1 planet pins + coaxial Stage 2 18T sun (Y=1.03..1.68)."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J2, 2.80, 0.35, 0.83, 1.03,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J2_S1_carrier_plate")
    b = root.bRepBodies.item(0)
    b.name = "j2_s1_carrier_and_s2_sun_18t"
    # Stage 2 18T M1.25 involute sun gear
    pts = _involute_gear_points_2d(18, 0.125, pressure_deg=20.0, backlash_cm=0.020, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, Z_J2, 1.03, 1.68,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J2_S2_18T_sun")
    # 3x integrated Dia 5.0 mm planet drive pins extending into Stage 1 18T planets (Y = 0.18..0.83 cm)
    pins = [(2.25 * math.cos(math.radians(a + 10.0)), Z_J2 + 2.25 * math.sin(math.radians(a + 10.0)), 0.245) for a in (0, 120, 240)]
    _extrude_xz_circles(root, pins, 0.18, 0.83,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "S1_3x_planet_pins")
    # Clean Dia 6.4 mm bore clearing 17HE15-1504S 23.5 mm shaft
    _extrude_xz_circles(root, [(0.0, Z_J2, 0.32)], 0.83, 1.68,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_17HE15_shaft_clearance_bore")
    return _export_j2(doc, des, "j2_s1_carrier_and_s2_sun_18t")


def build_j2_s2_output_carrier(app) -> dict:
    """J2 Stage 2 Output Carrier (Y=1.70..2.00 cm) + 3x integrated Dia 4.9 mm pins into Stage 2 planets.

    Couples Stage 2 18T planets directly to the J2 rotating Dia 7.9 mm output shaft (closes J2 torque path!).
    """
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J2, 2.80, 0.405, 1.70, 2.00,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J2_S2_output_carrier_plate")
    b = root.bRepBodies.item(0)
    b.name = "j2_s2_output_carrier"
    # 3x integrated planet drive pins extending into Stage 2 18T planets (Y = 1.06..1.70 cm)
    pins = [(2.25 * math.cos(math.radians(a)), Z_J2 + 2.25 * math.sin(math.radians(a)), 0.245) for a in (0, 120, 240)]
    _extrude_xz_circles(root, pins, 1.06, 1.70,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "S2_3x_planet_pins")
    return _export_j2(doc, des, "j2_s2_output_carrier")


def build_j2_rotating_drum(app) -> dict:
    """Sleek Dia 90 mm J2 rotating drum with INTERNAL Dia 83 mm encoder chamber (Y=3.00..5.20 cm) + dual 608-ZZ shaft."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J2, R_J2, 0.0, Y_J2_ROT_0, Y_J2_ROT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J2_rotating_drum")
    b = root.bRepBodies.item(0)
    b.name = "j2_rotating_drum"
    # INTERNAL Dia 83 mm encoder & H2010 sensor chamber (Y = 3.00..5.20 cm, R_out=4.15 cm, R_hub=1.55 cm)
    _extrude_xz_annulus(root, 0.0, Z_J2, 4.22, 1.55, Y_J2_ROT_0, 5.20,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_internal_encoder_chamber")
    # Outer 608-ZZ bearing seat inside central hub (Dia 22.15 mm, Y = 3.63..4.37 cm)
    _extrude_xz_circles(root, [(0.0, Z_J2, 1.1075)], 3.63, 4.37,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_outer_608ZZ_seat")
    # Coaxial Dia 7.90 mm output shaft extending through both 608-ZZ bearings & into S2 output carrier (Y = 1.70..4.50 cm)
    _extrude_xz_circles(root, [(0.0, Z_J2, 0.395)], 1.70, 4.50,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J2_8mm_output_shaft")
    _extrude_xz_circles(root, [(0.0, Z_J2, 0.30)], 1.70, 2.05,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_17HE15_tip_clearance_bore")
    _extrude_xz_circles(root, [(0.0, Z_J2, 0.17)], 2.05, 4.50,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_shaft_M4_retainer_bore")
    # Upper arm base collar (Dia 56.8 mm, bore Dia 24 mm)
    _extrude_xy_annulus(root, 0.0, Y_UPPER, R_UPPER + 0.14, 1.20, Z_J2 + 3.80, Z_J2 + 5.20,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "Upper_arm_base_collar")
    cap_m4 = [(3.80 * math.cos(math.radians(a)), Z_J2 + 3.80 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J2_ROT_1 - 0.80, Y_J2_ROT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J2_cap_R_4xM4_taps")
    return _export_j2(doc, des, "j2_rotating_drum")


def build_all_updated() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_j2_s1_sun_gear_18t(app),
        build_j2_planet_gear_18t(app),
        build_j2_s1_carrier_and_s2_sun(app),
        build_j2_s2_output_carrier(app),
        build_j2_rotating_drum(app),
    ]
