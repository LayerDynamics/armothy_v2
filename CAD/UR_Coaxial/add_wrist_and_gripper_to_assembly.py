"""Append Forearm + J4 + J5 + J6 Wrist + Grooved Rack-and-Pinion Gripper onto the clean Base-to-J3 assembly.

Imports all standalone modular parts from:
  - CAD/UR_Coaxial/parts/hardware/ (17HE15-1504S, 2x Creality 42-34 + 2x 2GT pulleys, stepper_24BYJ_48_kew, 608-ZZ bearings)
  - CAD/UR_Coaxial/parts/j4_j5_j6_wrist/
  - CAD/UR_Coaxial/parts/gripper/

Adds live joints:
  - J4 Wrist 1 Pitch (4 to 1) [Revolute]
  - J5 Wrist 2 Yaw (4 to 1) [Revolute]
  - J6 Wrist 3 Tool Roll (Direct GT2) [Revolute]
  - Gripper Pinion (24BYJ48) [Revolute]
  - Gripper Left Jaw [Slider, X]
  - Gripper Right Jaw [Slider, X]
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
    _move_leaf_bodies,
    _new_group,
)

REPO = Path("/Users/ryanoboyle/armothy-v2")
PARTS = REPO / "CAD" / "UR_Coaxial" / "parts"
HW = PARTS / "hardware"
W_DIR = PARTS / "j4_j5_j6_wrist"
G_DIR = PARTS / "gripper"
OUT_ASM = REPO / "CAD" / "UR_Coaxial" / "Armothy_UR_Coaxial_Modular_Full_6DOF"

Z_J4 = 54.20
Y_J5 = 4.50
Z_J6 = 72.80


def _place_2gt_pulley(des, proxy, axis_char: str, cx: float, cy: float, cz: float):
    """Orient creality_42_34_2gt_pulley.step (local bore axis X, 16 mm long) onto Z or Y axis centered at (cx,cy,cz)."""
    m = adsk.core.Matrix3D.create()
    if axis_char == "Z":
        m.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    elif axis_char == "Y":
        m.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    proxy.transform2 = m
    bb = proxy.boundingBox
    bx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    by = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    bz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
    m2 = proxy.transform2.copy()
    m2.setCell(0, 3, m2.getCell(0, 3) + (cx - bx))
    m2.setCell(1, 3, m2.getCell(1, 3) + (cy - by))
    m2.setCell(2, 3, m2.getCell(2, 3) + (cz - bz))
    proxy.transform2 = m2
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()



from assemble_modular_base_j1_j2 import _place_by_bb_center


def _place_h2010_xz_internal(des, proxy, ang_rad: float, r_ctr_cm: float, y_mid_cm: float, z_ctr_cm: float):
    """Orient H2010 inside an XZ-plane drum (J4 or J6) straddling internal encoder disk."""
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
    m2.setCell(1, 3, m2.getCell(1, 3) + (y_mid_cm - cy))
    m2.setCell(2, 3, m2.getCell(2, 3) + ((z_ctr_cm + r_ctr_cm * math.sin(ang_rad)) - cz))
    proxy.transform2 = m2
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()


def _place_h2010_xy_internal(des, proxy, ang_rad: float, r_ctr_cm: float, y_ctr_cm: float, z_mid_cm: float):
    """Orient H2010 vertically inside XY-plane J5 drum straddling internal encoder disk."""
    m = adsk.core.Matrix3D.create()
    m.setToRotation(-math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
    m_rz = adsk.core.Matrix3D.create()
    m_rz.setToRotation(ang_rad + math.pi / 2.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    m.transformBy(m_rz)
    proxy.transform2 = m
    bb = proxy.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    cz = 0.5 * (bb.minPoint.z + bb.maxPoint.z)
    m2 = proxy.transform2.copy()
    m2.setCell(0, 3, m2.getCell(0, 3) + (r_ctr_cm * math.cos(ang_rad) - cx))
    m2.setCell(1, 3, m2.getCell(1, 3) + ((y_ctr_cm + r_ctr_cm * math.sin(ang_rad)) - cy))
    m2.setCell(2, 3, m2.getCell(2, 3) + (z_mid_cm - cz))
    proxy.transform2 = m2
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()


def append_wrist_and_gripper() -> dict:
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent

    def _find_grp(name: str):
        for i in range(root.occurrences.count):
            o = root.occurrences.item(i)
            if o.component.name == name:
                return o
        return _new_group(root, name)

    g_seg = _find_grp("Segment")
    g_hw = _find_grp("Hardware")
    g_grip = _find_grp("Grip")

    # Find J3_Rotating_Elbow_Drum in Segment
    j3_rot = None
    for ci in range(g_seg.childOccurrences.count):
        ch = g_seg.childOccurrences.item(ci)
        if ch.component.name == "J3_Rotating_Elbow_Drum":
            j3_rot = ch
            break
    if j3_rot is None:
        raise RuntimeError("J3_Rotating_Elbow_Drum not found in active assembly")

    # 1. FOREARM + J4 (17HE15-1504S, 4:1 M1.0 planetary, dual 608-ZZ)
    forearm = _import_step(app, des, g_seg, W_DIR / "forearm_tube.step", "Forearm_Hollow_Tube")
    j4_stat = _import_step(app, des, g_seg, W_DIR / "j4_stationary_drum.step", "J4_Stationary_54T_Drum")
    j4_cap_l = _import_step(app, des, g_seg, W_DIR / "j4_left_end_cap.step", "J4_Left_Yellow_Cap")

    # J4 Real 17HE15-1504S motor (faceplate Y=0.00, body Y=-3.80..0.00, shaft Y=0.00..+2.35)
    j4_motor = _import_step(app, des, g_hw, HW / "stepper_17HE15_1504S.step", "J4_17HE15_1504S_Motor",
                            _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 0.0, Z_J4))
    j4_brg_in = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J4_608ZZ_Inner",
                             _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 1.48, Z_J4))
    j4_brg_out = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J4_608ZZ_Outer",
                              _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 2.42, Z_J4))

    m_j4_sun = adsk.core.Matrix3D.create()
    m_j4_sun.setToRotation(math.pi / 18.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, Z_J4))
    j4_sun = _import_step(app, des, g_seg, W_DIR / "j4_sun_gear_18t_m1.step", "J4_18T_Sun", m_j4_sun)
    j4_planets = []
    for k in range(3):
        ang = math.radians(k * 120.0)
        px, pz = 1.80 * math.cos(ang), Z_J4 + 1.80 * math.sin(ang)
        p = _import_step(app, des, g_seg, W_DIR / "j4_planet_gear_18t_m1.step", f"J4_18T_Planet_{k+1}",
                         _mat_rot_trans(adsk.core.Vector3D.create(0, 1, 0), -ang, px, 0.43, pz))
        j4_planets.append(p)
    j4_car = _import_step(app, des, g_seg, W_DIR / "j4_output_carrier.step", "J4_Output_Carrier")

    # 2. J4 ROTATING + J5 STATIONARY DRUM (Creality 42-34 w/ intact 2GT pulley + slip-on GT2 sun + 4:1 M1.0)
    j4_rot_j5 = _import_step(app, des, g_seg, W_DIR / "j4_rotating_and_j5_drum.step", "J4_Rotating_and_J5_54T_Drum")
    j4_cap_r = _import_step(app, des, g_seg, W_DIR / "j4_right_end_cap.step", "J4_Right_Yellow_Cap")

    # J5 Real Creality 42-34 STEP motor (local Z=-33.76..0 body, Z=0..20 shaft -> place faceplate at Z=63.20, Y=Y_J5!)
    j5_motor = _import_step(app, des, g_hw, HW / "creality_42_34_motor.step", "J5_Creality_42_34_Motor",
                            _mat_trans(0.0, Y_J5, 63.20))
    j5_pulley = _import_step(app, des, g_hw, HW / "creality_42_34_2gt_pulley.step", "J5_2GT_Pulley_Intact")
    _place_2gt_pulley(des, j5_pulley, "Z", 0.0, Y_J5, 64.30)
    j5_brg_in = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J5_608ZZ_Inner",
                             _mat_trans(0.0, Y_J5, 65.60))
    j5_brg_out = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J5_608ZZ_Outer",
                              _mat_trans(0.0, Y_J5, 66.50))

    m_j5_sun = adsk.core.Matrix3D.create()
    m_j5_sun.setToRotation(math.pi / 18.0, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, Y_J5, 64.5))
    j5_sun = _import_step(app, des, g_seg, W_DIR / "j5_gt2_sun_gear_18t_m1.step", "J5_GT2_Slip_18T_Sun", m_j5_sun)
    j5_planets = []
    for k in range(3):
        ang = math.radians(k * 120.0)
        px, py = 1.80 * math.cos(ang), Y_J5 + 1.80 * math.sin(ang)
        # Rotate planet from XZ (Y extrusion) to XY (Z extrusion): Rx(+90 deg) maps +Y -> +Z!
        m_p = adsk.core.Matrix3D.create()
        m_p.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
        m_rz = adsk.core.Matrix3D.create()
        m_rz.setToRotation(ang, adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
        m_p.transformBy(m_rz)
        m_p.setCell(0, 3, px)
        m_p.setCell(1, 3, py)
        m_p.setCell(2, 3, 64.40)
        p = _import_step(app, des, g_seg, W_DIR / "j4_planet_gear_18t_m1.step", f"J5_18T_Planet_{k+1}", m_p)
        j5_planets.append(p)
    j5_car = _import_step(app, des, g_seg, W_DIR / "j5_output_carrier.step", "J5_Output_Carrier")

    # 3. J5 ROTATING + J6 STATIONARY DRUM (Creality 42-34 w/ intact 2GT pulley + single-body J6 Tool Flange!)
    j5_rot_j6 = _import_step(app, des, g_seg, W_DIR / "j5_rotating_and_j6_drum.step", "J5_Rotating_and_J6_Drum")
    j6_cap_r = _import_step(app, des, g_seg, W_DIR / "j6_rear_end_cap.step", "J6_Rear_Yellow_Cap")

    # J6 Real Creality 42-34 STEP motor (Rx(+90 deg) maps local +Z shaft -> -Y! Faceplate at Y=+2.40, Z=Z_J6)
    j6_motor = _import_step(app, des, g_hw, HW / "creality_42_34_motor.step", "J6_Creality_42_34_Motor",
                            _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), math.pi / 2.0, 0.0, 2.80, Z_J6))
    j6_pulley = _import_step(app, des, g_hw, HW / "creality_42_34_2gt_pulley.step", "J6_2GT_Pulley_Intact")
    _place_2gt_pulley(des, j6_pulley, "Y", 0.0, 1.60, Z_J6)
    j6_brg = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J6_608ZZ_Front",
                          _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, -0.22, Z_J6))
    j6_flange = _import_step(app, des, g_seg, W_DIR / "j6_tool_flange.step", "J6_Tool_Flange_Single_Body")

    # 4. GROOVED RACK-AND-PINION PARALLEL JAW GRIPPER (Fusion Cloud stepper 24BYJ-48 kew!)
    grip_body = _import_step(app, des, g_grip, G_DIR / "gripper_housing.step", "Gripper_Housing")
    grip_face = _import_step(app, des, g_grip, G_DIR / "gripper_front_faceplate.step", "Gripper_Front_Retaining_Faceplate")
    grip_pinion = _import_step(app, des, g_grip, G_DIR / "gripper_pinion_12t_m125.step", "Gripper_12T_Pinion")
    grip_jaw_l = _import_step(app, des, g_grip, G_DIR / "gripper_rack_and_jaw_left.step", "Gripper_Grooved_Jaw_Left")
    grip_jaw_r = _import_step(app, des, g_grip, G_DIR / "gripper_rack_and_jaw_right.step", "Gripper_Grooved_Jaw_Right")

    # Place exact Fusion Cloud stepper_24BYJ_48_kew:
    # Local can centered (0,0..19,0), shaft (0,20.5..30.5,-6.5).
    # Rotate 180 deg around Z -> shaft points -Y at (0, -20.5..-30.5, -6.5), can at (0, 0..-19, 0), connector +Z (+20.5).
    # Translate (0, -1.22, Z_J6 + 0.65) -> can Y=-3.12..-1.22, shaft centered on (0, Z_J6) spanning Y=-4.27..-3.27!
    m_24 = _mat_rot_trans(adsk.core.Vector3D.create(0, 0, 1), math.pi, 0.0, -1.22, Z_J6 + 0.65)
    grip_motor = _import_step(app, des, g_hw, HW / "stepper_24BYJ_48_kew.step", "Gripper_24BYJ48_Kew_Motor", m_24)


    # 4B. 100% INTERNAL Optical Encoders & Home Switches for J4, J5, J6 + Gripper Home Switch
    j4_enc = _import_step(app, des, g_seg, W_DIR / "j4_encoder_disk_96slot.step", "J4_96Slot_Encoder_Disk_Internal")
    j5_enc = _import_step(app, des, g_seg, W_DIR / "j5_encoder_disk_96slot.step", "J5_96Slot_Encoder_Disk_Internal")
    j6_enc = _import_step(app, des, g_seg, W_DIR / "j6_encoder_disk_96slot.step", "J6_96Slot_Encoder_Disk_Internal")

    j4_h2010s = []
    for idx, ang_deg in enumerate((15.0, 120.9375)):
        h = _import_step(app, des, g_hw, HW / "H2010_LM393_community.step", f"J4_H2010_Internal_{'A' if idx == 0 else 'B'}")
        _place_h2010_xz_internal(des, h, math.radians(ang_deg), 1.90, 4.45, Z_J4)
        j4_h2010s.append(h)
    m_sw_xz = adsk.core.Matrix3D.create()
    m_sw_xz.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    j4_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "J4_Ender3_Home_Switch_Internal")
    _place_by_bb_center(des, j4_sw, -2.10, 4.45, Z_J4 - 1.30, m_sw_xz)

    j5_h2010s = []
    for idx, ang_deg in enumerate((-15.0, 90.9375)):
        h = _import_step(app, des, g_hw, HW / "H2010_LM393_community.step", f"J5_H2010_Internal_{'A' if idx == 0 else 'B'}")
        _place_h2010_xy_internal(des, h, math.radians(ang_deg), 1.90, Y_J5, 68.50)
        j5_h2010s.append(h)
    m_sw_xy = adsk.core.Matrix3D.create()
    m_sw_xy.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    m_sw_xy_x = adsk.core.Matrix3D.create()
    m_sw_xy_x.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
    m_sw_xy.transformBy(m_sw_xy_x)
    j5_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "J5_Ender3_Home_Switch_Internal")
    _place_by_bb_center(des, j5_sw, -2.10, Y_J5, 67.50, m_sw_xy)

    j6_h2010s = []
    for idx, ang_deg in enumerate((15.0, 120.9375)):
        h = _import_step(app, des, g_hw, HW / "H2010_LM393_community.step", f"J6_H2010_Internal_{'A' if idx == 0 else 'B'}")
        _place_h2010_xz_internal(des, h, math.radians(ang_deg), 1.80, 7.40, Z_J6)
        j6_h2010s.append(h)
    j6_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "J6_Ender3_Home_Switch_Internal")
    _place_by_bb_center(des, j6_sw, -2.05, 7.40, Z_J6 - 1.30, m_sw_xz)

    # Gripper INTERNAL home switch in bottom -Z pocket (11mm along Y, 20mm along Z, 26mm along X)
    m_sw_g = adsk.core.Matrix3D.create()
    m_sw_g.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
    grip_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "Gripper_Ender3_Home_Switch_Internal")
    _place_by_bb_center(des, grip_sw, 0.0, -2.20, Z_J6 - 2.75, m_sw_g)

    # 5. RigidGroups & Live Joints (J4, J5, J6, Pinion, Left Jaw, Right Jaw)
    def _rg(items, name):
        col = adsk.core.ObjectCollection.create()
        for it in items:
            col.add(it)
        rg = root.rigidGroups.add(col, True)
        rg.name = name
        return rg

    _rg([j3_rot, forearm, j4_stat, j4_cap_l, j4_motor, j4_sun, j4_brg_in, j4_brg_out, j4_sw] + j4_h2010s, "Forearm_and_J4_Stationary_Group")
    _rg([j4_rot_j5, j4_car, j4_enc, j4_cap_r, j5_motor, j5_pulley, j5_sun, j5_brg_in, j5_brg_out, j5_sw] + j4_planets + j5_h2010s, "J4_Rotating_and_J5_Stationary_Group")
    _rg([j5_rot_j6, j5_car, j5_enc, j6_cap_r, j6_motor, j6_pulley, j6_brg, j6_sw] + j5_planets + j6_h2010s, "J5_Rotating_and_J6_Stationary_Group")
    _rg([j6_flange, j6_enc, grip_body, grip_face, grip_motor, grip_sw], "J6_Flange_and_Gripper_Body_Group")

    def _rev_joint(occ1, occ2, axis_char: str, center_cm, name: str):
        cyl, best = None, 1e9
        for bi in range(occ1.bRepBodies.count):
            b = occ1.bRepBodies.item(bi)
            for fi in range(b.faces.count):
                f = b.faces.item(fi)
                if f.geometry.objectType == "adsk::core::Cylinder":
                    ax, orig = f.geometry.axis, f.geometry.origin
                    if axis_char == "Z" and abs(ax.z) > 0.99:
                        d = math.hypot(orig.x - center_cm[0], orig.y - center_cm[1])
                    elif axis_char == "Y" and abs(ax.y) > 0.99:
                        d = math.hypot(orig.x - center_cm[0], orig.z - center_cm[2])
                    else:
                        continue
                    if d < best:
                        best, cyl = d, f
        if cyl is None:
            raise RuntimeError(f"No {axis_char} cylinder found on {occ1.name}")
        geom = adsk.fusion.JointGeometry.createByNonPlanarFace(cyl, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        jin = root.asBuiltJoints.createInput(occ1, occ2, geom)
        jin.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        jt = root.asBuiltJoints.add(jin)
        jt.name = name
        return jt

    def _slider_x(occ1, occ2, name: str):
        # Find a planar face perpendicular to Y (front/back face of rack) and slide along X!
        face = None
        for bi in range(occ1.bRepBodies.count):
            b = occ1.bRepBodies.item(bi)
            for fi in range(b.faces.count):
                f = b.faces.item(fi)
                if f.geometry.objectType == "adsk::core::Plane" and abs(f.geometry.normal.y) > 0.99:
                    face = f
                    break
            if face:
                break
        geom = adsk.fusion.JointGeometry.createByPlanarFace(face, None, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
        jin = root.asBuiltJoints.createInput(occ1, occ2, geom)
        jin.setAsSliderJointMotion(adsk.fusion.JointDirections.XAxisJointDirection)
        jt = root.asBuiltJoints.add(jin)
        jt.name = name
        return jt

    j4_jt = _rev_joint(j4_rot_j5, j4_stat, "Y", (0.0, 3.0, Z_J4), "J4 Wrist 1 Pitch (4 to 1)")
    j5_jt = _rev_joint(j5_rot_j6, j4_rot_j5, "Z", (0.0, Y_J5, 66.5), "J5 Wrist 2 Yaw (4 to 1)")
    j6_jt = _rev_joint(j6_flange, j5_rot_j6, "Y", (0.0, -0.5, Z_J6), "J6 Wrist 3 Tool Roll (Direct GT2)")
    pin_jt = _rev_joint(grip_pinion, grip_body, "Y", (0.0, -3.8, Z_J6), "Gripper Pinion (24BYJ48)")
    jl_jt = _slider_x(grip_jaw_l, grip_body, "Gripper Left Jaw (Slider X)")
    jr_jt = _slider_x(grip_jaw_r, grip_body, "Gripper Right Jaw (Slider X)")

    app.activeViewport.fit()
    em = des.exportManager
    em.execute(em.createFusionArchiveExportOptions(str(OUT_ASM.with_suffix(".f3d")), root))
    # STEP exported separately to keep append fast
    return {
        "joints": [j4_jt.name, j5_jt.name, j6_jt.name, pin_jt.name, jl_jt.name, jr_jt.name],
        "f3d": str(OUT_ASM.with_suffix(".f3d")),
        "step": str(OUT_ASM.with_suffix(".step")),
    }
