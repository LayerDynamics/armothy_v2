"""Build standalone Fusion 360 (.f3d + .step) printable Forearm + J4 + J5 + J6 Wrist part files.

Every part is authored in a fresh parametric Fusion document, verified (0 timeline errors,
single solid printable body, <= 256 mm Bambu P1S envelope), and exported to
CAD/UR_Coaxial/parts/j4_j5_j6_wrist/<name>.{step,f3d}.

Coordinate Frame (cm):
  Z_J3 = 36.20, Y_FOREARM = -0.58
  Z_J4 = 54.20 (exact 180.0 mm J3->J4 forearm link length), R_J4 = 3.40 (Dia 68 mm)
  J4 Axis: Y-axis through (X=0, Z=54.20)
    - J4 Stationary Drum: Y = -3.80..+2.00 (17HE15-1504S Y=-3.80..0.00, 4:1 M1.0 18T/18T/54T Y=0.42..1.12,
      S1 output carrier Y=1.14..1.42, inner 608-ZZ Y=1.48..2.18)
    - J4 Rotating + J5 Stationary Drum: Y = +2.20..+6.80 (outer 608-ZZ Y=2.40..3.10) + hollow neck Y=+4.50
      rising to J5 Stationary Drum (Z = 59.50..66.20, Dia 66 mm, Creality 42-34 w/ intact 2GT pulley + 4:1 M1.0)
  J5 Axis: Z-axis through (X=0, Y=+4.50)
    - J5 Rotating + J6 Stationary Drum: Z = 66.22..73.20, J6 drum centered at (X=0, Z_J6=70.00), Y=+1.00..+6.80 (Dia 64 mm)
      housing Creality 42-34 w/ intact 2GT pulley (faceplate Y=+2.40, shaft/pulley pointing -Y to Y=+0.40) + dual 608-ZZ
  J6 Axis: Y-axis through (X=0, Z_J6=70.00)
    - J6 Tool Flange (SINGLE solid body): slip-on GT2-socket hub (Dia 15.3 mm bore) + Dia 7.9 mm journal + Dia 64 mm flange (Y=-1.20..-0.50)
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

from build_base_j1_parts import (
    _new_doc,
    _extrude_xy_annulus,
    _extrude_xy_circles,
    _extrude_xy_polygon,
    _extrude_xz_annulus,
    _extrude_xz_circles,
    _extrude_xz_polygon,
    _involute_gear_points_2d,
)

REPO = Path("/Users/ryanoboyle/armothy-v2")
OUT_DIR = REPO / "CAD" / "UR_Coaxial" / "parts" / "j4_j5_j6_wrist"

Z_J3 = 36.20
Y_FOREARM = -0.58
R_FOREARM = 2.00

Z_J4 = 54.20
R_J4 = 3.40            # Dia 68 mm
Y_J4_CAP_L0, Y_J4_CAP_L1 = -4.42, -3.82
Y_J4_STAT_0, Y_J4_STAT_1 = -3.80, 2.00
Y_J4_ROT_0, Y_J4_ROT_1 = 2.20, 6.80
Y_J4_CAP_R0, Y_J4_CAP_R1 = 6.82, 7.42

Y_J5 = 4.50
R_J5 = 3.30            # Dia 66 mm
Z_J5_STAT_0, Z_J5_STAT_1 = 59.50, 66.30
Z_J5_ROT_0 = 66.32

Z_J6 = 72.80
R_J6 = 3.20            # Dia 64 mm
Y_J6_STAT_0, Y_J6_STAT_1 = -0.30, 8.60
Y_J6_CAP_R0, Y_J6_CAP_R1 = 8.62, 9.22
Y_J6_FLANGE_0, Y_J6_FLANGE_1 = -1.20, -0.50


def _export_w(doc, des, stem: str) -> dict:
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


def build_forearm_tube(app) -> dict:
    """Hollow matte-yellow Forearm tube (Dia 40 mm OD, Dia 20 mm ID, Z = 40.81..49.79 cm)."""
    doc, des, root = _new_doc(app)
    _extrude_xy_annulus(root, 0.0, Y_FOREARM, R_FOREARM, 1.00, Z_J3 + 4.61, Z_J4 - 4.41,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "Forearm_tube")
    root.bRepBodies.item(0).name = "forearm_tube"
    return _export_w(doc, des, "forearm_tube")


def build_j4_stationary_drum(app) -> dict:
    """J4 Stationary Wrist-1 Drum (Dia 68 mm, Y=-3.80..+2.00 cm) + forearm collar + 54T M1.0 ring + inner 608-ZZ seat."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J4, R_J4, 0.0, Y_J4_STAT_0, Y_J4_STAT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_stationary_drum")
    b = root.bRepBodies.item(0)
    b.name = "j4_stationary_drum"
    # Forearm top collar (Dia 43 mm, Z = 49.80..51.10)
    _extrude_xy_annulus(root, 0.0, Y_FOREARM, R_FOREARM + 0.15, 0.80, Z_J4 - 4.40, Z_J4 - 3.10,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "Forearm_top_collar")
    # 17HE15-1504S motor bore (Dia 58 mm, Y=-3.80..0.00 cm -> clears 42.3 mm body + 6.5 mm PH-6AWJ connector!)
    _extrude_xz_circles(root, [(0.0, Z_J4, 2.90)], Y_J4_STAT_0, 0.00,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_17HE15_motor_bore")
    # Continuous Dia 16 mm cable passage from forearm tube straight into J4 motor cavity
    _extrude_xy_circles(root, [(0.0, Y_FOREARM, 0.80)], Z_J4 - 4.40, Z_J4 - 2.20,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Forearm_to_J4_cable_passage")
    # NEMA 17 bulkhead (Y = 0.00..0.40 cm)
    _extrude_xz_circles(root, [(0.0, Z_J4, 1.12)], 0.00, 0.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_NEMA17_pilot")
    m3_j4 = [(sx * 1.55, Z_J4 + sz * 1.55, 0.17) for sx in (-1, 1) for sz in (-1, 1)]
    _extrude_xz_circles(root, m3_j4, 0.00, 0.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_NEMA17_4xM3")
    # Real 54T M1.0 involute internal ring gear (Y = 0.40..1.44 cm -> spans 4:1 planetary + carrier!)
    ring54 = _involute_gear_points_2d(54, 0.10, pressure_deg=20.0, backlash_cm=0.020, internal=True, n_flank=3)
    _extrude_xz_polygon(root, ring54, 0.0, Z_J4, 0.40, 1.44,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_54T_M1_ring_gear")
    # Inner 608-ZZ bearing seat (Dia 22.15 mm, Y = 1.48..2.00 cm) + retaining lip (Y = 1.44..1.48)
    _extrude_xz_circles(root, [(0.0, Z_J4, 1.1075)], 1.48, Y_J4_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_inner_608ZZ_seat")
    _extrude_xz_circles(root, [(0.0, Z_J4, 0.85)], 1.44, 1.48,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_608ZZ_retaining_lip")
    # 4x M4 taps for left end-cap
    cap_m4 = [(2.75 * math.cos(math.radians(a)), Z_J4 + 2.75 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J4_STAT_0, Y_J4_STAT_0 + 0.70,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_cap_L_4xM4_taps")
    return _export_w(doc, des, "j4_stationary_drum")


def build_j4_left_end_cap(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J4, R_J4, 0.0, Y_J4_CAP_L1 - 0.35, Y_J4_CAP_L1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_cap_L_base")
    b = root.bRepBodies.item(0)
    b.name = "j4_left_end_cap"
    _extrude_xz_annulus(root, 0.0, Z_J4, R_J4 - 0.25, 0.0, Y_J4_CAP_L0, Y_J4_CAP_L1 - 0.35,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J4_cap_L_crown")
    cap_m4 = [(2.75 * math.cos(math.radians(a)), Z_J4 + 2.75 * math.sin(math.radians(a)), 0.22) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J4_CAP_L0, Y_J4_CAP_L1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_cap_L_4xM4")
    return _export_w(doc, des, "j4_left_end_cap")


def build_j4_sun_gear_18t(app) -> dict:
    """J4 18T M1.0 involute sun gear (Y = 0.42..1.12 cm, keyed to 17HE15 5 mm shaft)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(18, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, Z_J4, 0.42, 1.12,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_18T_sun")
    b = root.bRepBodies.item(0)
    b.name = "j4_sun_gear_18t_m1"
    _extrude_xz_circles(root, [(0.0, Z_J4, 0.26)], 0.42, 1.12,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Sun_5.2mm_bore")
    return _export_w(doc, des, "j4_sun_gear_18t_m1")


def build_j4_planet_gear_18t(app) -> dict:
    """18T M1.0 involute planet gear (shared by J4 4:1 and J5 4:1, 6.8 mm face, M5 pin bore)."""
    doc, des, root = _new_doc(app)
    pts = _involute_gear_points_2d(18, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)
    _extrude_xz_polygon(root, pts, 0.0, 0.0, 0.0, 0.68,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_J5_18T_planet")
    b = root.bRepBodies.item(0)
    b.name = "j4_planet_gear_18t_m1"
    _extrude_xz_circles(root, [(0.0, 0.0, 0.265)], 0.0, 0.68,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "Planet_M5_bore")
    return _export_w(doc, des, "j4_planet_gear_18t_m1")


def build_j4_output_carrier(app) -> dict:
    """J4 4:1 Output Carrier (Y = 1.14..1.42 cm) + 3x integrated Dia 4.9 mm pins keyed to J4 output shaft."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J4, 2.30, 0.405, 1.14, 1.42,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_output_carrier")
    b = root.bRepBodies.item(0)
    b.name = "j4_output_carrier"
    pins = [(1.80 * math.cos(math.radians(a)), Z_J4 + 1.80 * math.sin(math.radians(a)), 0.245) for a in (0, 120, 240)]
    _extrude_xz_circles(root, pins, 0.44, 1.14,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J4_3x_planet_pins")
    return _export_w(doc, des, "j4_output_carrier")


def build_j4_rotating_and_j5_drum(app) -> dict:
    """J4 Rotating Drum (Dia 68 mm, Y=2.20..6.80) + coaxial J5 Stationary Drum (Dia 66 mm, Z=59.50..66.20, 54T M1.0 ring)."""
    doc, des, root = _new_doc(app)
    # J4 rotating drum
    _extrude_xz_annulus(root, 0.0, Z_J4, R_J4, 0.0, Y_J4_ROT_0, Y_J4_ROT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_rotating_drum")
    b = root.bRepBodies.item(0)
    b.name = "j4_rotating_and_j5_drum"
    # Outer 608-ZZ bearing seat (Dia 22.15 mm, Y = 2.40..3.14 cm)
    _extrude_xz_circles(root, [(0.0, Z_J4, 1.1075)], 2.40, 3.14,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_outer_608ZZ_seat")
    # INTERNAL J4 Dia 63.2 mm encoder chamber (Y=3.30..5.60 cm, R_out=3.16, R_hub=0.55)
    _extrude_xz_annulus(root, 0.0, Z_J4, 3.16, 0.55, 3.30, 5.60, adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_internal_encoder_chamber")
    # Coaxial Dia 7.90 mm output shaft (Y = 1.14..3.20 cm) + tip bore clearing 17HE15 shaft at Y=2.35 + M4 retainer
    _extrude_xz_circles(root, [(0.0, Z_J4, 0.395)], 1.14, 3.20,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J4_8mm_output_shaft")
    _extrude_xz_circles(root, [(0.0, Z_J4, 0.30)], 1.14, 2.42,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_17HE15_tip_clearance")
    _extrude_xz_circles(root, [(0.0, Z_J4, 0.17)], 2.42, 3.20,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_M4_retainer_bore")
    # J4 right end-cap 4xM4 taps
    cap_m4 = [(2.75 * math.cos(math.radians(a)), Z_J4 + 2.75 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J4_ROT_1 - 0.70, Y_J4_ROT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_cap_R_4xM4_taps")

    # Hollow vertical neck rising into J5 Stationary Drum (Y_J5 = 4.50 cm, Z = 57.20..59.50)
    _extrude_xy_annulus(root, 0.0, Y_J5, 2.25, 0.80, Z_J4 + 3.00, Z_J5_STAT_0,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J4_to_J5_neck")
    # J5 Stationary Drum (Dia 66 mm, Z = 59.50..66.20 cm)
    _extrude_xy_annulus(root, 0.0, Y_J5, R_J5, 0.0, Z_J5_STAT_0, Z_J5_STAT_1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J5_stationary_drum")
    # Creality 42-34 vertical motor cavity (Dia 60 mm, Z = 59.80..63.20 cm -> clears 50.7 mm JST diagonal!)
    _extrude_xy_circles(root, [(0.0, Y_J5, 3.12)], 59.80, 63.20,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_42_34_motor_bore")
    # Continuous Dia 16 mm cable passage from J4 drum up into J5 motor cavity
    _extrude_xy_circles(root, [(0.0, Y_J5, 0.80)], Z_J4 + 2.00, 60.00,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_to_J5_cable_passage")
    # J5 NEMA 17 bulkhead (Z = 63.20..63.60 cm)
    _extrude_xy_circles(root, [(0.0, Y_J5, 1.12)], 63.20, 63.60,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_NEMA17_pilot")
    m3_j5 = [(sx * 1.55, Y_J5 + sy * 1.55, 0.17) for sx in (-1, 1) for sy in (-1, 1)]
    _extrude_xy_circles(root, m3_j5, 63.20, 63.60,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_NEMA17_4xM3")
    # Clearance pocket for lower GT2 pulley collar (Z = 63.60..64.35, Dia 24 mm)
    _extrude_xy_circles(root, [(0.0, Y_J5, 1.20)], 63.60, 64.35,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_gt2_collar_clearance")
    # Real J5 54T M1.0 involute internal ring gear (Z = 64.35..65.44 cm)
    ring54_xy = [(px, Y_J5 + py) for px, py in _involute_gear_points_2d(54, 0.10, pressure_deg=20.0, backlash_cm=0.020, internal=True, n_flank=3)]
    _extrude_xy_polygon(root, ring54_xy, 64.35, 65.54,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_54T_M1_ring_gear")
    # J5 inner 608-ZZ bearing seat (Z = 65.48..66.20 cm) + retaining lip (Z = 65.44..65.48)
    _extrude_xy_circles(root, [(0.0, Y_J5, 1.1075)], 65.58, Z_J5_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_inner_608ZZ_seat")
    _extrude_xy_circles(root, [(0.0, Y_J5, 0.85)], 65.54, 65.58,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_608ZZ_retaining_lip")
    return _export_w(doc, des, "j4_rotating_and_j5_drum")


def build_j4_right_end_cap(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J4, R_J4, 0.0, Y_J4_CAP_R0, Y_J4_CAP_R0 + 0.35,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_cap_R_base")
    b = root.bRepBodies.item(0)
    b.name = "j4_right_end_cap"
    _extrude_xz_annulus(root, 0.0, Z_J4, R_J4 - 0.25, 0.0, Y_J4_CAP_R0 + 0.35, Y_J4_CAP_R1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J4_cap_R_crown")
    cap_m4 = [(2.75 * math.cos(math.radians(a)), Z_J4 + 2.75 * math.sin(math.radians(a)), 0.22) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J4_CAP_R0, Y_J4_CAP_R1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J4_cap_R_4xM4")
    return _export_w(doc, des, "j4_right_end_cap")


def build_j5_gt2_sun_gear_18t(app) -> dict:
    """Slip-on GT2-socket hub (Dia 15.3 mm bore over intact 2GT pulley) + 18T M1.0 involute sun gear (Z=64.38..65.10)."""
    doc, des, root = _new_doc(app)
    # 18T M1.0 involute sun gear (Z = 64.38..65.10 cm)
    pts_xy = [(px, Y_J5 + py) for px, py in _involute_gear_points_2d(18, 0.10, pressure_deg=20.0, backlash_cm=0.018, internal=False, n_flank=4)]
    _extrude_xy_polygon(root, pts_xy, 64.38, 65.10,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J5_18T_sun")
    b = root.bRepBodies.item(0)
    b.name = "j5_gt2_sun_gear_18t_m1"
    # Slip-on GT2 pulley socket sleeve (OD 19.6 mm, ID 15.3 mm -> 0.15 mm radial slip-fit over Dia 15.0 mm 2GT pulley!)
    _extrude_xy_annulus(root, 0.0, Y_J5, 0.98, 0.765, 63.68, 64.38,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J5_GT2_slip_socket")
    _extrude_xy_circles(root, [(0.0, Y_J5, 0.765)], 64.38, 65.10,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_GT2_socket_bore")
    return _export_w(doc, des, "j5_gt2_sun_gear_18t_m1")


def build_j5_output_carrier(app) -> dict:
    """J5 4:1 Output Carrier (Z = 65.14..65.42 cm) + 3x integrated Dia 4.9 mm pins keyed to J5 output shaft."""
    doc, des, root = _new_doc(app)
    _extrude_xy_annulus(root, 0.0, Y_J5, 2.30, 0.405, 65.24, 65.52,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J5_output_carrier")
    b = root.bRepBodies.item(0)
    b.name = "j5_output_carrier"
    pins = [(1.80 * math.cos(math.radians(a)), Y_J5 + 1.80 * math.sin(math.radians(a)), 0.245) for a in (0, 120, 240)]
    _extrude_xy_circles(root, pins, 64.40, 65.24,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J5_3x_planet_pins")
    return _export_w(doc, des, "j5_output_carrier")


def build_j5_rotating_and_j6_drum(app) -> dict:
    """J5 Rotating Turret (Z=66.22..67.60) + J6 Stationary Tool-Roll Drum (Dia 64 mm, Z_J6=70.00, Y=+0.60..+6.80)."""
    doc, des, root = _new_doc(app)
    # J5 rotating base disc (Dia 56 mm -> Y_max=73.0 < 74.2 mm J6 cap!, Z = 66.32..67.90)
    _extrude_xy_annulus(root, 0.0, Y_J5, 3.30, 0.0, Z_J5_ROT_0, 69.90,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J5_rotating_turret")
    b = root.bRepBodies.item(0)
    b.name = "j5_rotating_and_j6_drum"
    # J6 Stationary Tool-Roll Drum (Dia 64 mm, centered at Z_J6=70.60, Y = -0.30..+7.40 cm)
    _extrude_xz_annulus(root, 0.0, Z_J6, R_J6, 0.0, Y_J6_STAT_0, Y_J6_STAT_1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J6_stationary_drum")
    # J5 outer 608-ZZ bearing seat (cut AFTER J6 join! Z = 66.48..67.22 cm)
    _extrude_xy_circles(root, [(0.0, Y_J5, 1.1075)], 66.48, 67.22,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_outer_608ZZ_seat")
    # J5 coaxial Dia 7.90 mm output shaft (Z = 65.24..67.26 cm) + M4 axial retainer bore
    _extrude_xy_circles(root, [(0.0, Y_J5, 0.395)], 65.24, 67.26,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J5_8mm_output_shaft")
    _extrude_xy_circles(root, [(0.0, Y_J5, 0.17)], 65.24, 67.26,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_M4_retainer_bore")
    # INTERNAL J5 Dia 62.0 mm encoder chamber (Z=67.35..69.65 cm, R_out=3.10, R_hub=0.55)
    _extrude_xy_annulus(root, 0.0, Y_J5, 3.10, 0.55, 67.35, 69.65, adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J5_internal_encoder_chamber")
    # Creality 42-34 motor cavity (Dia 60.8 mm, Y = 2.80..7.40 cm -> clears 42x50.7 mm body + JST!)
    _extrude_xz_circles(root, [(0.0, Z_J6, 3.10)], 2.80, 6.22,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_42_34_motor_bore")
    # INTERNAL J6 Dia 61.2 mm encoder chamber (Y=6.25..8.55 cm, R_out=3.06, R_hub=0.50)
    _extrude_xz_annulus(root, 0.0, Z_J6, 3.06, 0.50, 6.25, 8.55, adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_internal_encoder_chamber")
    # J6 NEMA 17 bulkhead (Y = 2.40..2.80 cm)
    _extrude_xz_circles(root, [(0.0, Z_J6, 1.12)], 2.40, 2.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_NEMA17_pilot")
    m3_j6 = [(sx * 1.55, Z_J6 + sz * 1.55, 0.17) for sx in (-1, 1) for sz in (-1, 1)]
    _extrude_xz_circles(root, m3_j6, 2.40, 2.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_NEMA17_4xM3")
    # Clearance chamber for J6 intact 2GT pulley (Y=0.80..2.40) + slip-on GT2 hub (Y = 0.50..2.40 cm, Dia 24 mm)
    _extrude_xz_circles(root, [(0.0, Z_J6, 1.20)], 0.50, 2.40,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_gt2_hub_chamber")
    # J6 front 608-ZZ bearing seat (Dia 22.15 mm, Y = -0.30..0.50 cm)
    _extrude_xz_circles(root, [(0.0, Z_J6, 1.1075)], Y_J6_STAT_0, 0.50,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_front_608ZZ_seat")
    # Rear matte-yellow cap 4xM4 taps
    cap_m4 = [(2.55 * math.cos(math.radians(a)), Z_J6 + 2.55 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J6_STAT_1 - 0.70, Y_J6_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_cap_R_4xM4_taps")
    return _export_w(doc, des, "j5_rotating_and_j6_drum")


def build_j6_rear_end_cap(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J6, R_J6, 0.0, Y_J6_CAP_R0, Y_J6_CAP_R0 + 0.35,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J6_cap_R_base")
    b = root.bRepBodies.item(0)
    b.name = "j6_rear_end_cap"
    _extrude_xz_annulus(root, 0.0, Z_J6, R_J6 - 0.25, 0.0, Y_J6_CAP_R0 + 0.35, Y_J6_CAP_R1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J6_cap_R_crown")
    cap_m4 = [(2.55 * math.cos(math.radians(a)), Z_J6 + 2.55 * math.sin(math.radians(a)), 0.22) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, cap_m4, Y_J6_CAP_R0, Y_J6_CAP_R1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_cap_R_4xM4")
    return _export_w(doc, des, "j6_rear_end_cap")


def build_j6_tool_flange(app) -> dict:
    """SINGLE-BODY J6 Tool Flange (Dia 64 mm, Y=-1.20..-0.50) + Dia 7.9 mm 608-ZZ journal + slip-on GT2-socket hub."""
    doc, des, root = _new_doc(app)
    # Matte-yellow tool flange (Y = -1.20..-0.50 cm, Dia 64 mm)
    _extrude_xz_annulus(root, 0.0, Z_J6, R_J6, 0.0, Y_J6_FLANGE_0, Y_J6_FLANGE_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J6_flange_plate")
    b = root.bRepBodies.item(0)
    b.name = "j6_tool_flange"
    # Continuous Dia 7.90 mm bearing journal extending through J6 608-ZZ bearing (Y = -0.50..+0.62 cm)
    _extrude_xz_circles(root, [(0.0, Z_J6, 0.395)], Y_J6_FLANGE_1, 0.62,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J6_608ZZ_journal")
    # Solid web disc connecting Dia 7.9 mm journal to Dia 19.6 mm GT2 coupling bell (Y = +0.58..+0.76, clear of pulley at 0.80!)
    _extrude_xz_annulus(root, 0.0, Z_J6, 0.98, 0.0, 0.58, 0.76,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J6_GT2_bell_web")
    # Slip-on GT2-socket coupling bell (OD 19.6 mm, ID 15.3 mm, Y = +0.76..+2.34 cm) mating directly over intact 2GT pulley!
    _extrude_xz_annulus(root, 0.0, Z_J6, 0.98, 0.765, 0.76, 2.34,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b, "J6_GT2_slip_socket")
    # 4x M4 gripper mounting taps (R = 2.20 cm)
    grip_m4 = [(2.20 * math.cos(math.radians(a)), Z_J6 + 2.20 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(root, grip_m4, Y_J6_FLANGE_0, Y_J6_FLANGE_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b, "J6_gripper_4xM4_taps")
    return _export_w(doc, des, "j6_tool_flange")


def build_wrist_batch_a() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_forearm_tube(app),
        build_j4_stationary_drum(app),
        build_j4_left_end_cap(app),
        build_j4_sun_gear_18t(app),
        build_j4_planet_gear_18t(app),
        build_j4_output_carrier(app),
    ]


def build_wrist_batch_b() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_j4_rotating_and_j5_drum(app),
        build_j4_right_end_cap(app),
        build_j5_gt2_sun_gear_18t(app),
        build_j5_output_carrier(app),
        build_j5_rotating_and_j6_drum(app),
        build_j6_rear_end_cap(app),
        build_j6_tool_flange(app),
    ]
