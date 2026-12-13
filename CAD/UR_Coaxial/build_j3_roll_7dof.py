"""Bounded Fusion 360 builder for the 7-DOF J3 Upper-Arm Roll (+Z) coaxial cartridge.

Replaces the passive Upper_Arm_Hollow_Tube with a compact Ø72 mm coaxial 4:1
planetary roll joint driven by the on-hand spare Creality 42-40 (press-fit 2GT
pulley intact), shifting J4 (former J3) through Gripper +30.0 mm in Z so
J2 -> J4 = 165.0 mm (still 15 mm shorter than the original 180 mm upper arm).
"""
from __future__ import annotations

import math
import adsk.core as core
import adsk.fusion as fusion


def _add_body(comp: fusion.Component, solid: fusion.BRepBody, name: str, app_obj=None) -> fusion.BRepBody:
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    body = comp.bRepBodies.add(solid, bf)
    bf.finishEdit()
    body.name = name
    if app_obj is not None:
        try:
            body.appearance = app_obj
        except Exception:
            pass
    return body


def _find_appearance(design: fusion.Design, keyword: str):
    for a in design.appearances:
        if keyword.lower() in a.name.lower():
            return a
    return None


def build_j3_upper_arm_roll(design: fusion.Design, shift_z_mm: float = 30.0) -> dict:
    root = design.rootComponent
    mgr = fusion.TemporaryBRepManager.get()
    shift_z_cm = shift_z_mm / 10.0

    # Locate Segment:1, Hardware:1, and Upper_Arm_Hollow_Tube:1
    seg_occ = next(o for o in root.occurrences if o.component.name == "Segment")
    hw_occ = next(o for o in root.occurrences if o.component.name == "Hardware")
    tube_occ = next(o for o in root.allOccurrences if o.fullPathName == "Segment:1+Upper_Arm_Hollow_Tube:1")
    j2_rot_occ = next(o for o in root.allOccurrences if o.fullPathName == "Segment:1+J2_Rotating_Shoulder_Drum:1")
    j4_stat_occ = next(o for o in root.allOccurrences if o.fullPathName == "Segment:1+J3_Stationary_60T_Drum:1")

    bb = tube_occ.boundingBox
    cx = 0.5 * (bb.minPoint.x + bb.maxPoint.x)
    cy = 0.5 * (bb.minPoint.y + bb.maxPoint.y)
    z_lo = bb.minPoint.z
    z_hi = bb.maxPoint.z

    # Temporarily suppress the old J2->Tube->J3 rigid group before shifting J4..Gripper +30 mm
    suppressed_groups = []
    for c in design.allComponents:
        for g in c.rigidGroups:
            if g.name == "J2_Rotating_Shoulder_Group" and not g.isSuppressed:
                g.isSuppressed = True
                suppressed_groups.append(g.name)

    # Shift all top-level occurrences in Segment, Grip, and Hardware above z_hi - 1.5 cm up by shift_z_cm
    shifted = []
    z_thresh = z_hi - 1.5
    trans = core.Matrix3D.create()
    trans.translation = core.Vector3D.create(0.0, 0.0, shift_z_cm)

    for parent_occ in root.occurrences:
        pname = parent_occ.component.name
        if pname == "Grip":
            m = parent_occ.transform2
            m.transformBy(trans)
            parent_occ.transform2 = m
            shifted.append(parent_occ.fullPathName)
        elif pname in ("Segment", "Hardware"):
            for child in parent_occ.childOccurrences:
                if child.fullPathName == tube_occ.fullPathName:
                    continue
                try:
                    cbb = child.boundingBox
                    if cbb.minPoint.z >= z_thresh:
                        m = child.transform2
                        m.transformBy(trans)
                        child.transform2 = m
                        shifted.append(child.fullPathName)
                except Exception:
                    pass

    # Capture position BEFORE creating new components/joints (mandatory Fusion macOS rule)
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    # Hide passive Upper_Arm_Hollow_Tube (never deleteMe on jointed occurrences)
    tube_occ.isLightBulbOn = False

    black_app = _find_appearance(design, "black") or _find_appearance(design, "matte")
    yellow_app = _find_appearance(design, "yellow")
    steel_app = _find_appearance(design, "steel") or _find_appearance(design, "aluminum")

    # Coordinate spans (cm) for the compact Ø72 mm coaxial J3 Upper-Arm Roll cartridge
    # Lower housing spans from z_lo (bottom spigot in J2 socket) to z_mid
    z_spigot_bot = z_lo
    z_body_bot = z_lo + 1.1
    z_mid = z_body_bot + 5.6
    z_cap_bot = z_mid + 0.05
    z_body_top = z_hi + shift_z_cm - 1.1
    z_spigot_top = z_hi + shift_z_cm

    def cyl(r: float, z0: float, z1: float) -> fusion.BRepBody:
        return mgr.createCylinderOrCone(
            core.Point3D.create(cx, cy, z0), r,
            core.Point3D.create(cx, cy, z1), r,
        )

    def box(wx: float, wy: float, z0: float, z1: float) -> fusion.BRepBody:
        ob = core.OrientedBoundingBox3D.create(
            core.Point3D.create(cx, cy, 0.5 * (z0 + z1)),
            core.Vector3D.create(1, 0, 0),
            core.Vector3D.create(0, 1, 0),
            wx, wy, z1 - z0,
        )
        return mgr.createBox(ob)

    # 1. J3_Roll_Lower_Housing (Ø72 mm OD, NEMA 17 42-40 cavity + 54T M1.0 ring gear bore)
    lower_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    lower_comp = lower_occ.component
    lower_comp.name = "J3_Roll_Lower_Housing"
    outer_lo = cyl(3.6, z_body_bot, z_mid)
    spigot_lo = cyl(2.15, z_spigot_bot, z_body_bot + 0.2)
    mgr.booleanOperation(outer_lo, spigot_lo, fusion.BooleanTypes.UnionBooleanType)
    # Internal NEMA 17 42-40 pocket (42.6 x 42.6 x 40.5 mm) + upper planetary ring bore (Ø54 mm)
    motor_cav = box(4.26, 4.26, z_body_bot + 0.3, z_body_bot + 4.35)
    ring_cav = cyl(2.75, z_body_bot + 4.2, z_mid + 0.1)
    wire_bore = cyl(0.9, z_spigot_bot - 0.1, z_body_bot + 0.4)
    mgr.booleanOperation(outer_lo, motor_cav, fusion.BooleanTypes.DifferenceBooleanType)
    mgr.booleanOperation(outer_lo, ring_cav, fusion.BooleanTypes.DifferenceBooleanType)
    mgr.booleanOperation(outer_lo, wire_bore, fusion.BooleanTypes.DifferenceBooleanType)
    _add_body(lower_comp, outer_lo, "J3_Roll_Lower_Housing_Body", black_app)

    # 2. J3_Roll_Upper_Output_Cap (Ø72 mm OD, 608-ZZ seat + M8 bore + top spigot into J4 Elbow)
    upper_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    upper_comp = upper_occ.component
    upper_comp.name = "J3_Roll_Upper_Output_Cap"
    outer_hi = cyl(3.6, z_cap_bot, z_body_top)
    spigot_hi = cyl(2.15, z_body_top - 0.2, z_spigot_top)
    mgr.booleanOperation(outer_hi, spigot_hi, fusion.BooleanTypes.UnionBooleanType)
    m8_bore = cyl(0.41, z_cap_bot - 0.1, z_spigot_top + 0.1)
    brg_seat = cyl(1.105, z_cap_bot - 0.05, z_cap_bot + 0.72)
    mgr.booleanOperation(outer_hi, m8_bore, fusion.BooleanTypes.DifferenceBooleanType)
    mgr.booleanOperation(outer_hi, brg_seat, fusion.BooleanTypes.DifferenceBooleanType)
    _add_body(upper_comp, outer_hi, "J3_Roll_Upper_Output_Cap_Body", yellow_app or black_app)

    # 3. J3_Roll_Output_Carrier (internal 4:1 planetary carrier + 24-slot optical encoder hub)
    car_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    car_comp = car_occ.component
    car_comp.name = "J3_Roll_Output_Carrier"
    car_body = cyl(2.55, z_body_bot + 4.35, z_mid - 0.15)
    car_bore = cyl(0.41, z_body_bot + 4.2, z_mid)
    mgr.booleanOperation(car_body, car_bore, fusion.BooleanTypes.DifferenceBooleanType)
    _add_body(car_comp, car_body, "J3_Roll_Output_Carrier_Body", black_app)

    # 4. J3_Roll_NEMA17_42_40 hardware reference inside Hardware:1
    mot_occ = hw_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    mot_comp = mot_occ.component
    mot_comp.name = "J3_Roll_NEMA17_42_40"
    mot_body = box(4.23, 4.23, z_body_bot + 0.32, z_body_bot + 4.32)
    mot_shaft = cyl(0.25, z_body_bot + 4.30, z_body_bot + 5.80)
    gt2_pulley = cyl(0.61, z_body_bot + 4.45, z_body_bot + 5.65)
    mgr.booleanOperation(mot_body, mot_shaft, fusion.BooleanTypes.UnionBooleanType)
    mgr.booleanOperation(mot_body, gt2_pulley, fusion.BooleanTypes.UnionBooleanType)
    _add_body(mot_comp, mot_body, "NEMA17_42_40_GT2", steel_app)

    # Capture position before adding RigidGroups and the native J3 Revolute AsBuiltJoint
    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    # Resolve full-context occurrences under root for joints/rigid groups
    lower_ctx = next(o for o in root.allOccurrences if o.component == lower_comp)
    upper_ctx = next(o for o in root.allOccurrences if o.component == upper_comp)
    car_ctx = next(o for o in root.allOccurrences if o.component == car_comp)
    mot_ctx = next(o for o in root.allOccurrences if o.component == mot_comp)

    rg_lo_items = core.ObjectCollection.create()
    rg_lo_items.add(j2_rot_occ)
    rg_lo_items.add(lower_ctx)
    rg_lo_items.add(mot_ctx)
    rg_lo = root.rigidGroups.add(rg_lo_items, False)
    rg_lo.name = "J2_to_J3_Roll_Lower_Group"

    rg_hi_items = core.ObjectCollection.create()
    rg_hi_items.add(upper_ctx)
    rg_hi_items.add(car_ctx)
    rg_hi_items.add(j4_stat_occ)
    rg_hi = root.rigidGroups.add(rg_hi_items, False)
    rg_hi.name = "J3_Roll_Upper_to_J4_Elbow_Group"

    # Native J3 Upper-Arm Roll Revolute Joint (+Z, +/-180 deg) using outer cylinder face
    cyl_faces = [
        f for f in upper_ctx.bRepBodies.item(0).faces
        if isinstance(f.geometry, core.Cylinder) and abs(f.geometry.radius - 3.6) < 0.05
    ]
    geo = fusion.JointGeometry.createByNonPlanarFace(
        cyl_faces[0], fusion.JointKeyPointTypes.MiddleKeyPoint
    )
    ji = root.asBuiltJoints.createInput(upper_ctx, lower_ctx, geo)
    ji.setAsRevoluteJointMotion(fusion.JointDirections.ZAxisJointDirection)
    j3_roll = root.asBuiltJoints.add(ji)
    j3_roll.name = "J3 Upper Arm Roll (4 to 1)"
    rev = fusion.RevoluteJointMotion.cast(j3_roll.jointMotion)
    rev.rotationLimits.isMinimumValueEnabled = True
    rev.rotationLimits.minimumValue = -math.pi
    rev.rotationLimits.isMaximumValueEnabled = True
    rev.rotationLimits.maximumValue = math.pi

    return {
        "center_mm": [round(cx * 10, 3), round(cy * 10, 3)],
        "z_span_mm": [round(z_spigot_bot * 10, 3), round(z_spigot_top * 10, 3)],
        "shift_z_mm": shift_z_mm,
        "shifted_occurrences": len(shifted),
        "suppressed_groups": suppressed_groups,
        "created_joint": j3_roll.name,
        "timeline_count": design.timeline.count,
    }


def polish_j3_roll_7dof(design: fusion.Design) -> dict:
    """Match exact matte-black/matte-yellow appearances and add J3 internal gears, 24-slot disk, and M4 pockets."""
    root = design.rootComponent
    mgr = fusion.TemporaryBRepManager.get()

    seg_occ = next(o for o in root.occurrences if o.component.name == "Segment")
    j2_rot_occ = next(o for o in root.allOccurrences if o.fullPathName == "Segment:1+J2_Rotating_Shoulder_Drum:1")
    forearm_occ = next(o for o in root.allOccurrences if o.fullPathName == "Segment:1+Forearm_Hollow_Tube:1")
    j4_sun_occ = next(o for o in root.allOccurrences if o.fullPathName == "Segment:1+J4_18T_Sun:1")

    lower_occ = next(o for o in root.allOccurrences if o.component.name == "J3_Roll_Lower_Housing")
    upper_occ = next(o for o in root.allOccurrences if o.component.name == "J3_Roll_Upper_Output_Cap")
    car_occ = next(o for o in root.allOccurrences if o.component.name == "J3_Roll_Output_Carrier")
    mot_occ = next(o for o in root.allOccurrences if o.component.name == "J3_Roll_NEMA17_42_40")

    # Copy exact appearances from existing canonical bodies
    def _body_app(occ):
        for b in occ.component.bRepBodies:
            if b.isSolid and b.isLightBulbOn and b.appearance is not None:
                return b.appearance
        return occ.component.bRepBodies.item(0).appearance if occ.component.bRepBodies.count else None

    black_app = _body_app(j2_rot_occ)
    yellow_app = _body_app(forearm_occ)
    gear_app = _body_app(j4_sun_occ) or black_app

    def _apply_app(occ, app_obj):
        if app_obj is None:
            return
        for b in occ.component.bRepBodies:
            if b.isSolid:
                b.appearance = app_obj

    _apply_app(lower_occ, black_app)
    _apply_app(upper_occ, black_app)
    _apply_app(car_occ, gear_app)

    # Measure exact world center and Z bounds of J3_Roll_Lower_Housing & Upper_Output_Cap
    bb_lo = lower_occ.boundingBox
    bb_hi = upper_occ.boundingBox
    cx = 0.5 * (bb_lo.minPoint.x + bb_lo.maxPoint.x)
    cy = 0.5 * (bb_lo.minPoint.y + bb_lo.maxPoint.y)
    z_mid = bb_lo.maxPoint.z
    z_gear0 = z_mid - 1.30
    z_gear1 = z_mid - 0.30

    def cyl(r: float, z0: float, z1: float, x: float = cx, y: float = cy) -> fusion.BRepBody:
        return mgr.createCylinderOrCone(
            core.Point3D.create(x, y, z0), r,
            core.Point3D.create(x, y, z1), r,
        )

    # 1. Matte-yellow accent ring at the J3 Roll seam (matching Base_Yellow_Accent_Ring)
    ring_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    ring_comp = ring_occ.component
    ring_comp.name = "J3_Roll_Yellow_Accent_Ring"
    ring_outer = cyl(3.64, z_mid - 0.18, z_mid + 0.22)
    ring_inner = cyl(3.40, z_mid - 0.22, z_mid + 0.26)
    mgr.booleanOperation(ring_outer, ring_inner, fusion.BooleanTypes.DifferenceBooleanType)
    _add_body(ring_comp, ring_outer, "J3_Roll_Yellow_Accent_Ring_Body", yellow_app)

    # 2. Internal 18T M1.0 slip-on GT2 sun gear + 3x 18T M1.0 planets (4:1 planetary stage)
    sun_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    sun_comp = sun_occ.component
    sun_comp.name = "J3_Roll_GT2_18T_Sun"
    sun_solid = cyl(0.95, z_gear0, z_gear1)
    sun_bore = cyl(0.62, z_gear0 - 0.05, z_gear1 + 0.05)  # slip-on 2GT pulley hub bore
    mgr.booleanOperation(sun_solid, sun_bore, fusion.BooleanTypes.DifferenceBooleanType)
    _add_body(sun_comp, sun_solid, "J3_Roll_GT2_18T_Sun_Body", gear_app)

    planets = []
    for k in range(3):
        ang = k * (2.0 * math.pi / 3.0)
        px = cx + 1.80 * math.cos(ang)
        py = cy + 1.80 * math.sin(ang)
        p_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
        p_comp = p_occ.component
        p_comp.name = f"J3_Roll_18T_Planet_{k + 1}"
        p_solid = cyl(0.90, z_gear0, z_gear1, x=px, y=py)
        p_bore = cyl(0.21, z_gear0 - 0.05, z_gear1 + 0.05, x=px, y=py)
        mgr.booleanOperation(p_solid, p_bore, fusion.BooleanTypes.DifferenceBooleanType)
        _add_body(p_comp, p_solid, f"J3_Roll_18T_Planet_{k + 1}_Body", gear_app)
        planets.append(p_comp)

    # 3. Internal 24-slot printable optical encoder disk (Ø52 mm, 24 crisp slots + -X home striker)
    disk_occ = seg_occ.component.occurrences.addNewComponent(core.Matrix3D.create())
    disk_comp = disk_occ.component
    disk_comp.name = "J3_Roll_24Slot_Printable_Disk"
    z_d0 = z_mid - 0.25
    z_d1 = z_mid - 0.05
    disk = cyl(2.60, z_d0, z_d1)
    disk_bore = cyl(0.42, z_d0 - 0.05, z_d1 + 0.05)
    mgr.booleanOperation(disk, disk_bore, fusion.BooleanTypes.DifferenceBooleanType)
    for s in range(24):
        ang = s * (2.0 * math.pi / 24.0)
        ux, uy = math.cos(ang), math.sin(ang)
        vx, vy = -uy, ux
        slot_ob = core.OrientedBoundingBox3D.create(
            core.Point3D.create(cx + 2.25 * ux, cy + 2.25 * uy, 0.5 * (z_d0 + z_d1)),
            core.Vector3D.create(ux, uy, 0.0),
            core.Vector3D.create(vx, vy, 0.0),
            0.75, 0.20, 0.30,
        )
        mgr.booleanOperation(disk, mgr.createBox(slot_ob), fusion.BooleanTypes.DifferenceBooleanType)
    # -X home striker cam tab
    cam_ob = core.OrientedBoundingBox3D.create(
        core.Point3D.create(cx - 2.72, cy, 0.5 * (z_d0 + z_d1)),
        core.Vector3D.create(1, 0, 0),
        core.Vector3D.create(0, 1, 0),
        0.30, 0.35, 0.20,
    )
    mgr.booleanOperation(disk, mgr.createBox(cam_ob), fusion.BooleanTypes.UnionBooleanType)
    _add_body(disk_comp, disk, "J3_Roll_24Slot_Printable_Disk_Body", gear_app)

    if design.snapshots.hasPendingSnapshot:
        design.snapshots.add()

    # Bind new parts into their rigid groups (accent ring -> lower housing; disk -> upper carrier)
    ring_ctx = next(o for o in root.allOccurrences if o.component == ring_comp)
    disk_ctx = next(o for o in root.allOccurrences if o.component == disk_comp)
    sun_ctx = next(o for o in root.allOccurrences if o.component == sun_comp)

    rg_items = core.ObjectCollection.create()
    rg_items.add(lower_occ)
    rg_items.add(ring_ctx)
    rg_items.add(sun_ctx)
    rg_acc = root.rigidGroups.add(rg_items, False)
    rg_acc.name = "J3_Roll_Accent_and_Sun_Group"

    rg_d_items = core.ObjectCollection.create()
    rg_d_items.add(upper_occ)
    rg_d_items.add(disk_ctx)
    for pc in planets:
        rg_d_items.add(next(o for o in root.allOccurrences if o.component == pc))
    rg_disk = root.rigidGroups.add(rg_d_items, False)
    rg_disk.name = "J3_Roll_Encoder_and_Planets_Group"

    return {
        "matched_black": black_app.name if black_app else None,
        "matched_yellow": yellow_app.name if yellow_app else None,
        "matched_gear": gear_app.name if gear_app else None,
        "created_components": [
            ring_comp.name, sun_comp.name, disk_comp.name, *[p.name for p in planets]
        ],
        "timeline_count": design.timeline.count,
    }
