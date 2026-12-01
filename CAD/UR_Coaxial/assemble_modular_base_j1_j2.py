"""Assemble the modular Armothy UR Coaxial 6-DOF (Base + J1 + J2) with 100% INTERNAL encoders & sensors.

Zero external protruding disks or brackets:
  - Base plinth + removable bottom plate + 11 plinth electronics
  - Real Creality 42-40 STEP (J1) + 3x 608-ZZ internal slew bearings (R=36.5 mm, inside Dia 104 mm turret)
  - Real J1 6:1 M1.0 involute planetary + INTERNAL OD 68 mm 96-slot optical disk (Z=120..121.6 mm)
    + INTERNAL dual H2010 quadrature sensors & Ender 3 home switch completely inside Dia 104 mm turret
  - Continuous Dia 20 mm internal cable passage (J1 -> J2)
  - Real StepperOnline 17HE15-1504S exact datasheet model (J2) + dual 608-ZZ bearings
  - Real J2 16:1 (4:1 x 4:1) M1.25 involute planetary + S1/S2 planet drive pins + S2 output carrier
  - INTERNAL OD 54 mm 96-slot optical disk (Y=40.2..41.8 mm) + INTERNAL dual H2010 & Ender 3 home switch
    completely inside the Dia 90 mm J2 rotating drum (ID=83 mm chamber)
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

REPO = Path("/Users/ryanoboyle/armothy-v2")
PARTS = REPO / "CAD" / "UR_Coaxial" / "parts"
HW = PARTS / "hardware"
BJ1 = PARTS / "base_j1"
J2D = PARTS / "j2_shoulder"
OUT_ASM = REPO / "CAD" / "UR_Coaxial" / "Armothy_UR_Coaxial_Modular_Base_J1_J2"

Z_J2 = 18.20
SLEW_ANGLES_DEG = (120.0, 240.0, 315.0)
R_SLEW = 3.65


def _new_group(root, name: str):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _mat_trans(tx: float, ty: float, tz: float):
    m = adsk.core.Matrix3D.create()
    m.setCell(0, 3, tx)
    m.setCell(1, 3, ty)
    m.setCell(2, 3, tz)
    return m


def _mat_rot_trans(axis_vec, angle_rad: float, tx: float, ty: float, tz: float):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(angle_rad, axis_vec, adsk.core.Point3D.create(0, 0, 0))
    m.setCell(0, 3, tx)
    m.setCell(1, 3, ty)
    m.setCell(2, 3, tz)
    return m


def _import_step(app, des, parent_grp, step_path: Path, name: str, transform=None):
    im = app.importManager
    opts = im.createSTEPImportOptions(str(step_path))
    target_comp = parent_grp.component
    before = target_comp.occurrences.count
    im.importToTarget2(opts, target_comp)
    after = target_comp.occurrences.count
    if after <= before:
        raise RuntimeError(f"Failed to import {step_path}")
    raw_occ = target_comp.occurrences.item(after - 1)
    raw_occ.component.name = name
    proxy = raw_occ.createForAssemblyContext(parent_grp)
    if transform is not None:
        proxy.transform2 = transform
        if des.snapshots.hasPendingSnapshot:
            des.snapshots.add()
    return proxy


def _move_leaf_bodies(occ, mat: adsk.core.Matrix3D):
    comp = occ.component
    if comp.bRepBodies.count == 0 and comp.occurrences.count > 0:
        comp = comp.occurrences.item(0).component
    bcol = adsk.core.ObjectCollection.create()
    for bi in range(comp.bRepBodies.count):
        bcol.add(comp.bRepBodies.item(bi))
    if bcol.count > 0:
        inp = comp.features.moveFeatures.createInput2(bcol)
        inp.defineAsFreeMove(mat)
        comp.features.moveFeatures.add(inp)


def _place_by_bb_center(des, proxy, target_cx: float, target_cy: float, target_z_min: float, rot_mat=None):
    if rot_mat is not None:
        proxy.transform2 = rot_mat
    bb = proxy.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    zmin = bb.minPoint.z
    m = proxy.transform2.copy()
    m.setCell(0, 3, m.getCell(0, 3) + (target_cx - cx))
    m.setCell(1, 3, m.getCell(1, 3) + (target_cy - cy))
    m.setCell(2, 3, m.getCell(2, 3) + (target_z_min - zmin))
    proxy.transform2 = m
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()


def _place_h2010_j1_internal(des, proxy, ang_rad: float, r_ctr_cm: float, z_disk_mid_cm: float):
    """Orient H2010 vertically INSIDE the Dia 96 mm J1 chamber, fork opening inward onto OD 68 mm disk."""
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
    m2.setCell(1, 3, m2.getCell(1, 3) + (r_ctr_cm * math.sin(ang_rad) - cy))
    m2.setCell(2, 3, m2.getCell(2, 3) + (z_disk_mid_cm - cz))
    proxy.transform2 = m2
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()


def _place_h2010_j2_internal(des, proxy, ang_rad: float, r_ctr_cm: float, y_disk_mid_cm: float):
    """Orient H2010 INSIDE the Dia 83 mm J2 chamber (Y=3.00..5.20 cm), fork straddling OD 54 mm disk."""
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
    m2.setCell(2, 3, m2.getCell(2, 3) + ((Z_J2 + r_ctr_cm * math.sin(ang_rad)) - cz))
    proxy.transform2 = m2
    if des.snapshots.hasPendingSnapshot:
        des.snapshots.add()


def build_assembly() -> dict:
    app = adsk.core.Application.get()
    for i in range(app.documents.count - 1, -1, -1):
        d = app.documents.item(i)
        if d.name.startswith("Untitled") and not d.isSaved:
            d.close(False)

    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    des.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = des.rootComponent

    g_base = _new_group(root, "Base")
    g_seg = _new_group(root, "Segment")
    g_elec = _new_group(root, "Electronics")
    g_hw = _new_group(root, "Hardware")

    # 1. BASE stationary printed parts (sleek Dia 104 mm turret, ZERO external brackets!)
    base_plate = _import_step(app, des, g_base, BJ1 / "base_bottom_plate.step", "Base_Bottom_Plate")
    base_plinth = _import_step(app, des, g_base, BJ1 / "base_plinth_and_j1_housing.step", "Base_Plinth_and_J1_60T_Housing")
    base_ring = _import_step(app, des, g_base, BJ1 / "base_turret_accent_ring.step", "Base_Yellow_Accent_Ring")
    j1_sun = _import_step(app, des, g_base, BJ1 / "j1_sun_gear_12t_m1.step", "J1_12T_Sun_Gear",
                          _mat_rot_trans(adsk.core.Vector3D.create(0, 0, 1), math.pi / 12.0, 0.0, 0.0, 0.0))

    # 2. ELECTRONICS inside Base plinth
    psu_occ = _import_step(app, des, g_elec, HW / "elec_meanwell_psu.step", "MeanWell_PSU")
    _move_leaf_bodies(psu_occ, _mat_trans(0.0, 0.0, 0.42))
    _import_step(app, des, g_elec, HW / "elec_pi5_case.step", "Raspberry_Pi_5", _mat_trans(-6.185, 0.0, 3.60))
    _import_step(app, des, g_elec, HW / "elec_lm2596_buck.step", "LM2596_Buck", _mat_trans(5.70, 4.60, 3.60))
    _import_step(app, des, g_elec, HW / "elec_esp32_devkit.step", "ESP32_DevKit", _mat_trans(5.75, -4.80, 3.60))
    for r in range(2):
        for col in range(3):
            cx = 1.6 + col * 2.85 + 1.335
            cy = -2.5 + r * 2.60 + 1.21
            _import_step(app, des, g_elec, HW / "elec_a4988_driver.step", f"A4988_CH{r*3+col+1}", _mat_trans(cx, cy, 3.60))
    adxl_base = _import_step(app, des, g_elec, HW / "ADXL345_community.step", "ADXL345_0x53_Base")
    _place_by_bb_center(des, adxl_base, 0.0, -5.40, 3.60)

    # 3. REAL HARDWARE
    # 3A. J1 Real Creality 42-40 STEP motor
    j1_motor = _import_step(app, des, g_hw, HW / "creality_42_40_extruder_motor.step", "J1_Creality_42_40_Motor")
    rot_x90 = adsk.core.Matrix3D.create()
    rot_x90.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
    _move_leaf_bodies(j1_motor, rot_x90)
    leaf42 = j1_motor.component if j1_motor.component.bRepBodies.count > 0 else j1_motor.component.occurrences.item(0).component
    b42 = leaf42.bRepBodies.item(0)
    bb42 = b42.boundingBox
    sx, sy = 0.5 * (bb42.minPoint.x + bb42.maxPoint.x), 0.5 * (bb42.minPoint.y + bb42.maxPoint.y)
    for fi in range(b42.faces.count):
        f = b42.faces.item(fi)
        if f.geometry.objectType == "adsk::core::Cylinder" and abs(f.geometry.axis.z) > 0.99 and 0.22 <= f.geometry.radius <= 0.27:
            sx, sy = f.geometry.origin.x, f.geometry.origin.y
            break
    _move_leaf_bodies(j1_motor, _mat_trans(-sx, -sy, 5.40 - bb42.minPoint.z))

    # 3B. J1 3x 608-ZZ internal slew-ring support bearings (R=36.5 mm -> R=25.5..47.5 mm, inside Dia 96 mm ID!)
    j1_slew_brgs = []
    for idx, a_deg in enumerate(SLEW_ANGLES_DEG):
        a = math.radians(a_deg)
        brg = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", f"J1_608ZZ_Slew_{idx+1}",
                           _mat_trans(R_SLEW * math.cos(a), R_SLEW * math.sin(a), 10.92))
        j1_slew_brgs.append(brg)

    # 3C. J1 INTERNAL Dual H2010 optical interrupters (0 & 45.9375 deg, R_ctr=3.70 cm -> R=27.8..46.2 mm < 48.0 mm!)
    j1_h2010s = []
    for idx, ang_deg in enumerate((0.0, 45.9375)):
        h_occ = _import_step(app, des, g_hw, HW / "H2010_LM393_community.step", f"J1_H2010_Internal_{'A' if idx == 0 else 'B'}")
        _place_h2010_j1_internal(des, h_occ, math.radians(ang_deg), 3.65, 12.24)
        j1_h2010s.append(h_occ)

    # 3D. J1 INTERNAL Ender 3 Pro Home Switch (180 deg, R=3.55 cm, Z=11.45..12.55 cm — completely inside Dia 96 mm chamber!)
    j1_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "J1_Ender3_Home_Switch_Internal")
    m_sw1 = adsk.core.Matrix3D.create()
    m_sw1.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    m_sw1_x = adsk.core.Matrix3D.create()
    m_sw1_x.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Point3D.create(0, 0, 0))
    m_sw1.transformBy(m_sw1_x)
    _place_by_bb_center(des, j1_sw, -4.00, 0.0, 11.25, m_sw1)

    # 3E. J2 Real StepperOnline 17HE15-1504S exact datasheet model
    rx_neg90 = _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, -0.40, Z_J2)
    j2_motor = _import_step(app, des, g_hw, HW / "stepper_17HE15_1504S.step", "J2_17HE15_1504S_Motor", rx_neg90)

    # 3F. J2 Dual 608-ZZ bearings
    j2_brg_in = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J2_608ZZ_Inner",
                             _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 2.06, Z_J2))
    j2_brg_out = _import_step(app, des, g_hw, HW / "bearing_608_ZZ.step", "J2_608ZZ_Outer",
                              _mat_rot_trans(adsk.core.Vector3D.create(1, 0, 0), -math.pi / 2.0, 0.0, 3.65, Z_J2))

    # 3G. J2 INTERNAL Dual H2010 optical interrupters (45 & 90.9375 deg, R_ctr=3.05 cm -> R=21.3..39.7 mm < 41.5 mm, Y=30.9..51.1 mm!)
    j2_h2010s = []
    for idx, ang_deg in enumerate((45.0, 90.9375)):
        h2 = _import_step(app, des, g_hw, HW / "H2010_LM393_community.step", f"J2_H2010_Internal_{'A' if idx == 0 else 'B'}")
        _place_h2010_j2_internal(des, h2, math.radians(ang_deg), 2.85, 4.10)
        j2_h2010s.append(h2)

    # 3H. J2 INTERNAL Ender 3 Pro Home Switch (-X side, R=3.00 cm, Y=3.55..4.65 cm — completely inside Dia 83 mm J2 chamber!)
    j2_sw = _import_step(app, des, g_hw, HW / "Ender3Pro_limit_switch.step", "J2_Ender3_Home_Switch_Internal")
    m_sw2 = adsk.core.Matrix3D.create()
    m_sw2.setToRotation(math.pi / 2.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, 0))
    _place_by_bb_center(des, j2_sw, -3.25, 4.10, Z_J2 - 1.30, m_sw2)

    # 4. SEGMENT moving parts (sleek Dia 104 mm J1 + Dia 90 mm J2, ZERO external brackets!)
    j1_turret = _import_step(app, des, g_seg, BJ1 / "j1_rotating_turret_and_j2_drum.step", "J1_Turret_and_J2_54T_Drum")
    j1_enc = _import_step(app, des, g_seg, BJ1 / "j1_encoder_disk_96slot.step", "J1_96Slot_Encoder_Disk_Internal")

    j1_planets = []
    for k in range(3):
        ang = math.radians(k * 120.0)
        px, py = 1.80 * math.cos(ang), 1.80 * math.sin(ang)
        p_occ = _import_step(app, des, g_seg, BJ1 / "j1_planet_gear_24t_m1.step", f"J1_24T_Planet_{k+1}",
                             _mat_rot_trans(adsk.core.Vector3D.create(0, 0, 1), ang, px, py, 0.0))
        j1_planets.append(p_occ)

    j2_cap_l = _import_step(app, des, g_seg, J2D / "j2_left_end_cap.step", "J2_Left_Yellow_Cap")
    m_s1 = adsk.core.Matrix3D.create()
    m_s1.setToRotation(math.pi / 18.0, adsk.core.Vector3D.create(0, 1, 0), adsk.core.Point3D.create(0, 0, Z_J2))
    j2_s1_sun = _import_step(app, des, g_seg, J2D / "j2_s1_sun_gear_18t_m125.step", "J2_S1_18T_Sun", m_s1)
    j2_s1_car = _import_step(app, des, g_seg, J2D / "j2_s1_carrier_and_s2_sun_18t.step", "J2_S1_Carrier_and_S2_Sun", m_s1)

    j2_planets = []
    for stage, y_pos in ((1, 0.17), (2, 1.05)):
        for k in range(3):
            ang = math.radians(k * 120.0)
            px, pz = 2.25 * math.cos(ang), Z_J2 + 2.25 * math.sin(ang)
            p_occ = _import_step(app, des, g_seg, J2D / "j2_planet_gear_18t_m125.step", f"J2_S{stage}_18T_Planet_{k+1}",
                                 _mat_rot_trans(adsk.core.Vector3D.create(0, 1, 0), -ang, px, y_pos, pz))
            j2_planets.append(p_occ)

    j2_s2_car = _import_step(app, des, g_seg, J2D / "j2_s2_output_carrier.step", "J2_S2_Output_Carrier")
    j2_rot = _import_step(app, des, g_seg, J2D / "j2_rotating_drum.step", "J2_Rotating_Shoulder_Drum")
    j2_enc = _import_step(app, des, g_seg, J2D / "j2_encoder_disk_96slot.step", "J2_96Slot_Encoder_Disk_Internal")
    j2_cap_r = _import_step(app, des, g_seg, J2D / "j2_right_end_cap.step", "J2_Right_Yellow_Cap")

    # 5. Ground Base & create RigidGroups + live Revolute joints (J1 & J2)
    g_base.isGrounded = True
    g_elec.isGrounded = True

    def _rg(items, name):
        col = adsk.core.ObjectCollection.create()
        for it in items:
            col.add(it)
        rg = root.rigidGroups.add(col, True)
        rg.name = name
        return rg

    _rg([base_plate, base_plinth, base_ring, j1_sun, j1_motor, j1_sw] + j1_h2010s + j1_slew_brgs, "Base_Stationary_Group")
    _rg([j1_turret, j1_enc, j2_cap_l, j2_motor, j2_s1_sun, j2_s1_car, j2_brg_in, j2_brg_out, j2_sw]
        + j1_planets + j2_planets[:3] + j2_h2010s, "J1_Turret_and_J2_Stationary_Group")
    _rg([j2_rot, j2_s2_car, j2_enc, j2_cap_r] + j2_planets[3:], "J2_Rotating_Shoulder_Group")

    def _rev_joint(occ1, occ2, axis_char: str, center_cm, name: str):
        cyl, best = None, 1e9
        for bi in range(occ1.bRepBodies.count):
            b = occ1.bRepBodies.item(bi)
            for fi in range(b.faces.count):
                f = b.faces.item(fi)
                if f.geometry.objectType == "adsk::core::Cylinder":
                    ax = f.geometry.axis
                    orig = f.geometry.origin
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

    j1_jt = _rev_joint(j1_turret, base_plinth, "Z", (0.0, 0.0, 12.0), "J1 Base Yaw (6 to 1)")
    j2_jt = _rev_joint(j2_rot, j1_turret, "Y", (0.0, 5.0, Z_J2), "J2 Shoulder Pitch (16 to 1)")

    app.activeViewport.fit()
    em = des.exportManager
    em.execute(em.createFusionArchiveExportOptions(str(OUT_ASM.with_suffix(".f3d")), root))
    em.execute(em.createSTEPExportOptions(str(OUT_ASM.with_suffix(".step")), root))

    return {
        "document": doc.name,
        "joints": [j1_jt.name, j2_jt.name],
        "f3d": str(OUT_ASM.with_suffix(".f3d")),
        "step": str(OUT_ASM.with_suffix(".step")),
    }
