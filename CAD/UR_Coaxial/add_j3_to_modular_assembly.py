"""Append Upper Arm + J3 Elbow (12:1, 17HE15-1504S, dual 608-ZZ, 96-slot disk, H2010s, home switch)
onto the currently open Armothy modular Base+J1+J2 Fusion assembly.

Imports all standalone parts from CAD/UR_Coaxial/parts/{hardware,j3_elbow}/ into the existing
Segment, Electronics, and Hardware browser groups, adds live J3 Elbow Pitch (12 to 1) Revolute joint,
and exports CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Base_to_J3.{f3d,step}.
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

from assemble_modular_base_j1_j2 import (
    _import_step,
    _mat_rot_trans,
    _mat_trans,
    _place_by_bb_center,
)

REPO = Path("/Users/ryanoboyle/armothy-v2")
PARTS = REPO / "CAD" / "UR_Coaxial" / "parts"
HW = PARTS / "hardware"
J3D = PARTS / "j3_elbow"
OUT_ASM = REPO / "CAD" / "UR_Coaxial" / "Armothy_UR_Coaxial_Modular_Base_to_J3"

Z_J3 = 36.20
Y_UPPER = 5.85


def _place_h2010_j3_internal(des, proxy, ang_rad: float, r_ctr_cm: float, y_disk_mid_cm: float):
    """Orient H2010 INSIDE Dia 71 mm J3 chamber (Y=-0.80..+1.50 cm), fork straddling internal OD 44 mm disk."""
    theta = math.atan2(-math.cos(ang_rad), -math.sin(ang_rad))
    m = adsk.core.Matrix3D.create()
    m.setToRotation(theta, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    proxy.transform2 = m
    bb = proxy.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
    m2 = proxy.transform2.copy()
    m2.setCell(0, 3, m2.getCell(0, 3) + (r_ctr_cm * math.cos(ang_rad) - cx))
    m2.setCell(1, 3, m2.getCell(1, 3) + (y_disk_mid_cm - cy))
    m2.setCell(2, 3, m2.getCell(2, 3) + ((Z_J3 + r_ctr_cm * math.sin(ang_rad)) - cz))
    proxy.transform2 = m2
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()


def append_upper_arm_and_j3() -> dict:
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent

    def _find_grp(name: str):
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            if o.component.name == name:
                return o
        raise RuntimeError(f"Missing browser group: {name}")

    g_seg = _find_grp("Segment")
    g_elec = _find_grp("Electronics")
    g_hw = _find_grp("Hardware")

    # Locate existing J2_Rotating_Shoulder_Drum in Segment
    j2_rot = None
    for ci in range(g_seg.childOccurrences.count):
        ch = g_seg.childOccurrences.item(ci)
        if ch.component.name == "J2_Rotating_Shoulder_Drum":
            j2_rot = ch
            break
    if j2_rot is None:
        raise RuntimeError("J2_Rotating_Shoulder_Drum not found in active assembly")

    # 1. Upper Arm hollow tube + Upper Arm ADXL345 (0x1D) IMU nested inside Dia 24 mm bore
    uarm_tube = _import_step(app, des, g_seg, J3D / "upper_arm_tube.step", "Upper_Arm_Hollow_Tube")
    adxl_upper = _import_step(app, des, g_elec, HW / "ADXL345_community.step", "ADXL345_0x1D_Upper_Arm")
    _place_by_bb_center(des, adxl_upper, 0.0, Y_UPPER, 26.50,
                        _mat_rot_trans(adsk.core.Vector3D.create(0, 1, 0), math.pi / 2.0, 0, 0, 0))

    # 2. J3 Stationary Drum (60T M1.0 ring + inner 608-ZZ seat + cable passage) & Right Cap
    j3_stat = _import_step(app, des, g_seg, J3D / "j3_stationary_drum.step", "J3_Stationary_60T_Drum")
    j3_cap_r = _import_step(app, des, g_seg, J3D / "j3_right_end_cap.step", "J3_Right_Yellow_Cap")

    # 3. J3 Real StepperOnline 17HE15-1504S motor (front face at Y=+4.80, shaft pointing -Y to Y=+2.45, Z=Z_J3)
    # Rx(+90 deg): local +Z (shaft) -> -Y, local +Y (PH-6AWJ connector) -> +Z (clear inside Dia 62 mm bore!)
    rx_pos90 = _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), math.pi / 2.0, 0.0, 4.80, Z_J3)
    j3_motor = _import_step(app, des, g_hw, HW / "stepper_17HE15_1504S.step", "J3_17HE15_1504S_Motor", rx_pos90)

    # 4. J3 Dual 608-ZZ bearings (inner Y=1.76..2.46, outer Y=0.52..1.22)
    j3_brg_in = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J3_608ZZ_Inner",
                             _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 1.76, Z_J3))
    j3_brg_out = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J3_608ZZ_Outer",
                              _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 0.52, Z_J3))

    # 5. J3 12:1 (4:1 x 3:1) M1.0 Involute Planetary Gearbox
    # S1 20T sun rotated pi/20 about Y through (0,0,Z_J3) so sun space aligns with 4x 20T planets at 0/90/180/270 deg
    m_s1 = adsk.core.Matrix3D.create()
    m_s1.setToRotation(math.pi / 20.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, Z_J3))
    j3_s1_sun = _import_step(app, des, g_seg, J3D / "j3_s1_sun_gear_20t_m1.step", "J3_S1_20T_Sun", m_s1)
    j3_s1_car = _import_step(app, des, g_seg, J3D / "j3_s1_carrier_and_s2_sun_30t.step", "J3_S1_Carrier_and_S2_30T_Sun")

    j3_s1_planets = []
    for k in range(4):
        ang = math.radians(k * 90.0)
        px, pz = 2.00 * math.cos(ang), Z_J3 + 2.00 * math.sin(ang)
        p = _import_step(app, des, g_seg, J3D / "j3_s1_planet_gear_20t_m1.step", f"J3_S1_20T_Planet_{k+1}",
                         _mat_rot_trans(adsk.core.Vector3D.create(0, 1, 0), -ang, px, 3.66, pz))
        j3_s1_planets.append(p)

    j3_s2_planets = []
    for k in range(3):
        ang = math.radians(k * 120.0)
        px, pz = 2.25 * math.cos(ang), Z_J3 + 2.25 * math.sin(ang)
        # 15T planet (odd tooth count!): rotate by -ang + pi/15 so outer tooth sits in 60T ring space & inner tooth in 30T sun space!
        p = _import_step(app, des, g_seg, J3D / "j3_s2_planet_gear_15t_m1.step", f"J3_S2_15T_Planet_{k+1}",
                         _mat_rot_trans(adsk.core.Vector3D.create(0, 1, 0), -ang, px, 2.84, pz))
        j3_s2_planets.append(p)

    j3_s2_car = _import_step(app, des, g_seg, J3D / "j3_s2_output_carrier.step", "J3_S2_Output_Carrier")

    # 6. J3 Rotating Elbow Drum + INTERNAL 96-slot optical encoder disk + Left Cap
    j3_rot = _import_step(app, des, g_seg, J3D / "j3_rotating_drum.step", "J3_Rotating_Elbow_Drum")
    j3_enc = _import_step(app, des, g_seg, J3D / "j3_encoder_disk_96slot.step", "J3_96Slot_Encoder_Disk_Internal")
    j3_cap_l = _import_step(app, des, g_seg, J3D / "j3_left_end_cap.step", "J3_Left_Yellow_Cap")

    # 7. J3 INTERNAL Dual H2010 optical interrupters (45 & 90.9375 deg, R_ctr=2.52 cm -> R=16.0..34.4 mm < 35.5 mm!)
    j3_h2010s = []
    for idx, ang_deg in enumerate((45.0, 90.9375)):
        h3 = _import_step(app, des, g_hw, HW / "H2010_LM393_community.step", f"J3_H2010_Internal_{'A' if idx == 0 else 'B'}")
        _place_h2010_j3_internal(des, h3, math.radians(ang_deg), 2.32, 0.33)
        j3_h2010s.append(h3)

    # J3 INTERNAL Ender 3 Pro Home Switch (-X side, R=2.35 cm, 11 mm radial -> max corner R=31.8 mm < 35.5 mm!)
    j3_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "J3_Ender3_Home_Switch_Internal")
    m_sw3 = adsk.core.Matrix3D.create()
    m_sw3.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    _place_by_bb_center(des, j3_sw, -2.80, 0.33, Z_J3 - 1.30, m_sw3)

    # 8. RigidGroups & live J3 Revolute joint
    def _rg(items, name):
        col = adsk.core.ObjectCollection.create()
        for it in items:
            col.add(it)
        rg = root.rigidGroups.add(col, True)
        rg.name = name
        return rg

    _rg([j2_rot, uarm_tube, adxl_upper, j3_stat, j3_cap_r, j3_motor, j3_brg_in, j3_brg_out,
         j3_s1_sun, j3_s1_car, j3_sw] + j3_s1_planets + j3_h2010s,
        "Upper_Arm_and_J3_Stationary_Group")
    _rg([j3_rot, j3_s2_car, j3_enc, j3_cap_l] + j3_s2_planets, "J3_Rotating_Elbow_Group")

    # Live J3 Revolute joint about Y through (0, 0, Z_J3)
    cyl, best = None, 1e9
    for bi in range(j3_rot.bRepBodies.count):
        b = j3_rot.bRepBodies.item(bi)
        for fi in range(b.faces.count):
            f = b.faces.item(fi)
            if f.geometry.objectType == "adsk::core::Cylinder" and abs(f.geometry.axis.y) > 0.99:
                d = math.hypot(f.geometry.origin.x, f.geometry.origin.z - Z_J3)
                if d < best:
                    best, cyl = d, f
    geom = adsk.fusion.JointGeometry.createByNonPlanarFace(cyl, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
    jin = root.asBuiltJoints.createInput(j3_rot, j3_stat, geom)
    jin.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    j3_jt = root.asBuiltJoints.add(jin)
    j3_jt.name = "J3 Elbow Pitch (12 to 1)"

    app.activeViewport.fit()
    em = des.exportManager
    em.execute(em.createFusionArchiveExportOptions(str(OUT_ASM.with_suffix(".f3d")), root))
    em.execute(em.createSTEPExportOptions(str(OUT_ASM.with_suffix(".step")), root))
    return {
        "joint": j3_jt.name,
        "f3d": str(OUT_ASM.with_suffix(".f3d")),
        "step": str(OUT_ASM.with_suffix(".step")),
    }
