"""Native Fusion 360 builder for Armothy UR-Style True 6-DOF Wrist (J4+J5+J6)
+ Robotiq-Style 4-Bar Parallelogram Linkage + Grooved Adaptive Fin-Ray Gripper (24BYJ48).

Zero deleteMe() calls, batched 1-sketch Fin-Ray + 10-groove finger cuts (<2 s total).
Uses 100% on-hand zero-dollar hardware with exact datasheet & Ender 3 Pro STEP clearances:
  - J4 (Wrist 1 Pitch, Y-axis, 4:1 coaxial): 17HE15-1504S (42.3x42.3x38 mm, 23.5 mm shaft,
                                             PH-6AWJ +6.5 mm side connector relief) in Dia 68 mm drum
  - J5 (Wrist 2 Yaw, Z-axis, 4:1 coaxial):   Creality 42-34 (42x42x34 mm, +8.7 mm JST relief,
                                             Dia 16x16 mm pressed 2GT pulley intact) in Dia 66 mm drum
  - J6 (Wrist 3 Tool Roll, Y-axis):          Creality 42-34 (42x42x34 mm, +8.7 mm JST relief,
                                             Dia 16x16 mm pressed 2GT pulley intact) in Dia 64 mm drum
  - End-Effector (7th actuator):             24BYJ48 DC 5V (Dia 24.0x16.28 mm, 4.85x2.74 mm shaft)
                                             enclosed inside Dia 58 mm matte-black cobot head
                                             driving mirrored 4-bar linkages (M4 pivots) +
                                             grooved matte-yellow Fin-Ray adaptive fingers (M4).
"""
import math
import adsk.core
import adsk.fusion


# Reference coordinates from Armothy UR Coaxial in 0-deg home pose (cm)
Y_FOREARM = -0.40
Z_J4_FLANGE = 49.70

# J4 Wrist 1 Pitch (Y-axis, Dia 68 mm, R=3.40 cm)
Z_J4 = 53.60
R_J4 = 3.40
Y_J4_CAP_L0, Y_J4_CAP_L1 = -4.00, -3.40
Y_J4_STAT_0, Y_J4_STAT_1 = -3.40, 2.40
Y_J4_ROT_0, Y_J4_ROT_1 = 2.60, 5.80
Y_J4_CAP_R0, Y_J4_CAP_R1 = 5.80, 6.40

# J5 Wrist 2 Yaw (Z-axis, Dia 66 mm, R=3.30 cm, centered at Y=+4.20 cm)
Y_J5 = 4.20
R_J5 = 3.30
Z_J5_STAT_0, Z_J5_STAT_1 = 57.20, 62.60
Z_J5_ROT_0, Z_J5_ROT_1 = 62.80, 69.60
Z_J5_CAP_0, Z_J5_CAP_1 = 69.60, 70.20

# J6 Wrist 3 Tool Roll (Y-axis, Dia 64 mm, R=3.20 cm, centered at Z=66.20 cm, pointing -Y)
Z_J6 = 66.20
R_J6 = 3.20
Y_J6_STAT_0, Y_J6_STAT_1 = -4.20, 0.90
Y_J6_FLG_0, Y_J6_FLG_1 = -5.40, -4.40

# 24BYJ48 Enclosed Cobot Gripper Head (Dia 58 mm, Y=-8.00..-5.405 cm)
R_GRIP = 2.90
Y_GRIP_0, Y_GRIP_1 = -8.00, -5.405


def _get_styles(d):
    defs = {
        'black': ('Armothy matte black printed', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (34, 36, 40), 0.76),
        'yellow': ('Armothy matte yellow printed', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (242, 190, 38), 0.80),
        'steel': ('Armothy polished stainless', adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface, (228, 233, 238), 0.08),
        'pcb_blue': ('Armothy PCB blue', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (24, 78, 148), 0.62),
        'elec_black': ('Armothy electronics black', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (25, 27, 30), 0.54),
    }
    out = {}
    for key, (name, surf, rgb, rough) in defs.items():
        found = [d.appearances.item(i) for i in range(d.appearances.count) if d.appearances.item(i).name == name]
        a = found[0] if found else d.appearances.add(name, surf)
        a.color = adsk.core.Color.create(*rgb, 255)
        a.roughness = rough
        out[key] = a
    return out


def _new_comp(root, name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _find_occ(root, name):
    for i in range(root.occurrences.count):
        o = root.occurrences.item(i)
        if o.component.name == name:
            return o
    return None


def _xy_plane(comp, z_cm):
    pin = comp.constructionPlanes.createInput()
    nz = comp.xYConstructionPlane.geometry.normal.z
    pin.setByOffset(comp.xYConstructionPlane, adsk.core.ValueInput.createByReal(z_cm if nz > 0 else -z_cm))
    return comp.constructionPlanes.add(pin), (1.0 if nz > 0 else -1.0)


def _xz_plane(comp, y_cm):
    pin = comp.constructionPlanes.createInput()
    ny = comp.xZConstructionPlane.geometry.normal.y
    pin.setByOffset(comp.xZConstructionPlane, adsk.core.ValueInput.createByReal(y_cm if ny > 0 else -y_cm))
    return comp.constructionPlanes.add(pin), (1.0 if ny > 0 else -1.0)


def _ext_xy_ann(comp, cx, cy, r_out, r_in, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    cpt = sk.modelToSketchSpace(adsk.core.Point3D.create(cx, cy, z0))
    sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_out)
    if r_in and r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_in)
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if r_in and r_in > 0:
            if pr.profileLoops.count == 2 and a > best_a: best, best_a = pr, a
        elif a > best_a: best, best_a = pr, a
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def _ext_xy_circs(comp, centers_r, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    for cx, cy, r in centers_r:
        sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(adsk.core.Point3D.create(cx, cy, z0)), r)
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count): profs.add(sk.profiles.item(i))
    ein = comp.features.extrudeFeatures.createInput(profs, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def _ext_xy_box(comp, x0, y0, x1, y1, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(x0, y0, z0))
    p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(x1, y1, z0))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)
    ein = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def _ext_xy_poly(comp, pts_xy, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    lines = sk.sketchCurves.sketchLines
    spts = [sk.modelToSketchSpace(adsk.core.Point3D.create(x, y, z0)) for x, y in pts_xy]
    for i in range(len(spts)):
        lines.addByTwoPoints(spts[i], spts[(i + 1) % len(spts)])
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if a > best_a: best, best_a = pr, a
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((z1 - z0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def _ext_xz_ann(comp, cx, cz, r_out, r_in, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    cpt = sk.modelToSketchSpace(adsk.core.Point3D.create(cx, y0, cz))
    sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_out)
    if r_in and r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_in)
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if r_in and r_in > 0:
            if pr.profileLoops.count == 2 and a > best_a: best, best_a = pr, a
        elif a > best_a: best, best_a = pr, a
    ein = comp.features.extrudeFeatures.createInput(best, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def _ext_xz_circs(comp, centers_r, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    for cx, cz, r in centers_r:
        sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(adsk.core.Point3D.create(cx, y0, cz)), r)
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count): profs.add(sk.profiles.item(i))
    ein = comp.features.extrudeFeatures.createInput(profs, op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def _ext_xz_rect(comp, x0, z0, x1, z1, y0, y1, op, body=None, name=None):
    pl, sgn = _xz_plane(comp, y0)
    sk = comp.sketches.add(pl)
    p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(x0, y0, z0))
    p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(x1, y0, z1))
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p1, p2)
    ein = comp.features.extrudeFeatures.createInput(sk.profiles.item(0), op)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal((y1 - y0) * sgn))
    if body is not None: ein.participantBodies = [body]
    f = comp.features.extrudeFeatures.add(ein)
    if name: f.name = name
    return f


def build_wrist_and_gripper(d):
    """Build J4 + J5 + J6 + Grooved Fin-Ray 4-Bar Gripper onto a clean J1-J3 document (ZERO deletes!)."""
    root = d.rootComponent
    st = _get_styles(d)
    black, yellow, steel = st['black'], st['yellow'], st['steel']
    pcb_blue, elec_black = st['pcb_blue'], st['elec_black']

    # Reset J1/J2/J3 to 0 deg briefly so home coordinates align cleanly
    saved_pose = {}
    for i in range(root.asBuiltJoints.count):
        jt = root.asBuiltJoints.item(i)
        if any(jt.name.startswith(p) for p in ('J1 ', 'J2 ', 'J3 ')):
            rm = adsk.fusion.RevoluteJointMotion.cast(jt.jointMotion)
            if rm:
                saved_pose[jt.name] = rm.rotationValue
                rm.rotationValue = 0.0
    adsk.doEvents()

    # 1. J4 Wrist 1 Pitch (Dia 68 mm coaxial drum, 17HE15-1504S 38mm w/ PH-6AWJ +6.5mm connector relief)
    j4_stat = _new_comp(root, 'J4 Wrist 1 Stationary Drum (Dia 68mm)')
    c4s = j4_stat.component
    _ext_xy_ann(c4s, 0.0, Y_FOREARM, 2.55, 1.0, Z_J4_FLANGE + 0.005, Z_J4 - 1.4,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J4 flange collar')
    b4s = c4s.bRepBodies.item(0)
    _ext_xz_ann(c4s, 0.0, Z_J4, R_J4, 0.0, Y_J4_STAT_0, Y_J4_STAT_1,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b4s, 'J4 Dia 68mm stationary drum')
    _ext_xz_circs(c4s, [(0.0, Z_J4, 3.05)], Y_J4_STAT_0, 0.60,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4s, 'J4 17HE15 bore')
    # PH-6AWJ +6.5mm side connector & wire relief aimed straight down into forearm hollow bore!
    _ext_xz_rect(c4s, -1.00, Z_J4 - 3.30, 1.00, Z_J4 - 2.00, Y_J4_STAT_0, -1.80,
                 adsk.fusion.FeatureOperations.CutFeatureOperation, b4s, 'J4 PH-6AWJ connector relief')
    _ext_xz_circs(c4s, [(0.0, Z_J4, 1.125)], 0.60, 1.00,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4s, 'J4 NEMA17 pilot')
    _ext_xz_circs(c4s, [(0.0, Z_J4, 2.75)], 1.00, 1.70,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4s, 'J4 54T planetary bore')
    _ext_xz_circs(c4s, [(0.0, Z_J4, 1.108)], 1.70, Y_J4_STAT_1,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4s, 'J4 inner 608-ZZ seat')
    b4s.name = 'J4 stationary drum'; b4s.appearance = black

    j4_cap_l = _new_comp(root, 'J4 Left Matte Yellow End Cap (4xM4)')
    c4l = j4_cap_l.component
    _ext_xz_ann(c4l, 0.0, Z_J4, R_J4, 0.0, Y_J4_CAP_L1 - 0.35, Y_J4_CAP_L1,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J4 cap L base')
    b4l = c4l.bRepBodies.item(0)
    _ext_xz_ann(c4l, 0.0, Z_J4, R_J4 - 0.22, 0.0, Y_J4_CAP_L0, Y_J4_CAP_L1 - 0.35,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b4l, 'J4 cap L crown')
    m4_j4 = [(2.8 * math.cos(math.radians(a)), Z_J4 + 2.8 * math.sin(math.radians(a)), 0.225) for a in (45, 135, 225, 315)]
    _ext_xz_circs(c4l, m4_j4, Y_J4_CAP_L0, Y_J4_CAP_L1, adsk.fusion.FeatureOperations.CutFeatureOperation, b4l, 'J4 cap L 4xM4')
    b4l.name = 'J4 left matte yellow end cap'; b4l.appearance = yellow

    j4_mot = _new_comp(root, 'J4 17HE15-1504S Motor (38mm)')
    _ext_xz_rect(j4_mot.component, -2.1, Z_J4 - 2.1, 2.1, Z_J4 + 2.1, -3.20, 0.58,
                 adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J4 17HE15 body')
    j4_mot.component.bRepBodies.item(0).appearance = elec_black

    # 2. J4 Rotating Drum + J5 Wrist 2 Stationary Drum (Dia 66 mm, Creality 42-34 w/ +8.7mm JST relief)
    j4_rot = _new_comp(root, 'J4 Rotating Drum and J5 Wrist 2 Stationary Drum')
    c4r = j4_rot.component
    _ext_xz_ann(c4r, 0.0, Z_J4, R_J4, 0.0, Y_J4_ROT_0, Y_J4_ROT_1,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J4 Dia 68mm rotating drum')
    b4r = c4r.bRepBodies.item(0)
    _ext_xz_circs(c4r, [(0.0, Z_J4, 0.395)], 1.72, 3.60,
                  adsk.fusion.FeatureOperations.JoinFeatureOperation, b4r, 'J4 8mm output shaft')
    _ext_xy_ann(c4r, 0.0, Y_J5, 1.55, 0.6, Z_J4 + 2.5, Z_J5_STAT_0 + 0.1,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b4r, 'J4 to J5 neck')
    _ext_xy_ann(c4r, 0.0, Y_J5, R_J5, 0.0, Z_J5_STAT_0, Z_J5_STAT_1,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b4r, 'J5 Dia 66mm stationary drum')
    _ext_xy_circs(c4r, [(0.0, Y_J5, 3.00)], Z_J5_STAT_0 + 0.25, 60.90,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4r, 'J5 Creality 42-34 bore')
    _ext_xy_circs(c4r, [(0.0, Y_J5, 1.125)], 60.90, 61.30,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4r, 'J5 pilot and 2GT pulley pass-through')
    _ext_xy_circs(c4r, [(0.0, Y_J5, 2.75)], 61.30, 61.90,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4r, 'J5 54T planetary bore')
    _ext_xy_circs(c4r, [(0.0, Y_J5, 1.108)], 61.90, Z_J5_STAT_1,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b4r, 'J5 inner 608-ZZ seat')
    b4r.name = 'J4 rotating drum and J5 stationary drum'; b4r.appearance = black

    j4_cap_r = _new_comp(root, 'J4 Right Matte Yellow End Cap (4xM4)')
    c4cr = j4_cap_r.component
    _ext_xz_ann(c4cr, 0.0, Z_J4, R_J4, 0.0, Y_J4_CAP_R0, Y_J4_CAP_R0 + 0.35,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J4 cap R base')
    b4cr = c4cr.bRepBodies.item(0)
    _ext_xz_ann(c4cr, 0.0, Z_J4, R_J4 - 0.22, 0.0, Y_J4_CAP_R0 + 0.35, Y_J4_CAP_R1,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b4cr, 'J4 cap R crown')
    _ext_xz_circs(c4cr, m4_j4, Y_J4_CAP_R0, Y_J4_CAP_R1, adsk.fusion.FeatureOperations.CutFeatureOperation, b4cr, 'J4 cap R 4xM4')
    b4cr.name = 'J4 right matte yellow end cap'; b4cr.appearance = yellow

    j5_mot = _new_comp(root, 'J5 Creality 42-34 Motor (34mm + 2GT Pulley)')
    _ext_xy_box(j5_mot.component, -2.1, Y_J5 - 2.1, 2.1, Y_J5 + 2.1, 57.48, 60.88,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J5 Creality 42-34 body')
    j5_mot.component.bRepBodies.item(0).appearance = elec_black

    # 3. J5 Rotating Drum (Z=62.80..69.60 cm) + J6 Wrist 3 Stationary Drum (Z_J6=66.20 cm)
    j5_rot = _new_comp(root, 'J5 Rotating Drum and J6 Wrist 3 Stationary Drum')
    c5r = j5_rot.component
    _ext_xy_ann(c5r, 0.0, Y_J5, R_J5, 0.0, Z_J5_ROT_0, Z_J5_ROT_1,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J5 Dia 66mm rotating drum')
    b5r = c5r.bRepBodies.item(0)
    _ext_xy_circs(c5r, [(0.0, Y_J5, 0.395)], 61.92, 63.60,
                  adsk.fusion.FeatureOperations.JoinFeatureOperation, b5r, 'J5 8mm output shaft')
    _ext_xz_ann(c5r, 0.0, Z_J6, R_J6, 0.0, Y_J6_STAT_0, Y_J6_STAT_1 + 1.2,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b5r, 'J6 Dia 64mm stationary drum')
    _ext_xz_circs(c5r, [(0.0, Z_J6, 3.00)], -2.80, 0.70,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b5r, 'J6 Creality 42-34 bore')
    _ext_xz_circs(c5r, [(0.0, Z_J6, 1.125)], -3.40, -2.80,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b5r, 'J6 pilot and 2GT pulley pass-through')
    _ext_xz_circs(c5r, [(0.0, Z_J6, 1.108)], Y_J6_STAT_0, -3.40,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, b5r, 'J6 608-ZZ seat')
    b5r.name = 'J5 rotating drum and J6 stationary drum'; b5r.appearance = black

    j5_cap = _new_comp(root, 'J5 Top Matte Yellow End Cap (4xM4)')
    c5c = j5_cap.component
    _ext_xy_ann(c5c, 0.0, Y_J5, R_J5, 0.0, Z_J5_CAP_0, Z_J5_CAP_0 + 0.35,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J5 cap base')
    b5c = c5c.bRepBodies.item(0)
    _ext_xy_ann(c5c, 0.0, Y_J5, R_J5 - 0.22, 0.0, Z_J5_CAP_0 + 0.35, Z_J5_CAP_1,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, b5c, 'J5 cap crown')
    m4_j5 = [(2.7 * math.cos(math.radians(a)), Y_J5 + 2.7 * math.sin(math.radians(a)), 0.225) for a in (45, 135, 225, 315)]
    _ext_xy_circs(c5c, m4_j5, Z_J5_CAP_0, Z_J5_CAP_1, adsk.fusion.FeatureOperations.CutFeatureOperation, b5c, 'J5 cap 4xM4')
    b5c.name = 'J5 top matte yellow end cap'; b5c.appearance = yellow

    j6_mot = _new_comp(root, 'J6 Creality 42-34 Motor (34mm + 2GT Pulley)')
    _ext_xz_rect(j6_mot.component, -2.1, Z_J6 - 2.1, 2.1, Z_J6 + 2.1, -2.75, 0.65,
                 adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J6 Creality 42-34 body')
    j6_mot.component.bRepBodies.item(0).appearance = elec_black

    # 4. J6 Rotating Tool Flange + Enclosed 24BYJ48 Cobot Head + 4-Bar Linkage + Grooved Fin-Ray Fingers
    j6_flg = _new_comp(root, 'J6 Rotating Tool Flange (Matte Yellow 4xM4)')
    c6f = j6_flg.component
    _ext_xz_ann(c6f, 0.0, Z_J6, R_J6, 0.6, Y_J6_FLG_0, Y_J6_FLG_1,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J6 tool flange')
    b6f = c6f.bRepBodies.item(0)
    _ext_xz_circs(c6f, [(0.0, Z_J6, 0.395)], Y_J6_FLG_1, -3.45,
                  adsk.fusion.FeatureOperations.JoinFeatureOperation, b6f, 'J6 output shaft')
    m4_j6 = [(2.2 * math.cos(math.radians(a)), Z_J6 + 2.2 * math.sin(math.radians(a)), 0.225) for a in (45, 135, 225, 315)]
    _ext_xz_circs(c6f, m4_j6, Y_J6_FLG_0, Y_J6_FLG_1, adsk.fusion.FeatureOperations.CutFeatureOperation, b6f, 'J6 flange 4xM4')
    b6f.name = 'J6 matte yellow tool flange'; b6f.appearance = yellow

    grip = _new_comp(root, 'Gripper - Enclosed 24BYJ48 4-Bar Cobot Head')
    cg = grip.component
    _ext_xz_ann(cg, 0.0, Z_J6, R_GRIP, 0.0, Y_GRIP_0, Y_GRIP_1,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Gripper Dia 58mm housing')
    bg = cg.bRepBodies.item(0)
    _ext_xy_box(cg, -1.80, -8.80, 1.80, Y_GRIP_0, Z_J6 - 0.55, Z_J6 + 0.55,
                adsk.fusion.FeatureOperations.JoinFeatureOperation, bg, '4-bar base clevis')
    _ext_xz_circs(cg, [(0.0, Z_J6, 1.24)], -7.30, Y_GRIP_1,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, bg, '24BYJ48 can pocket')
    _ext_xz_rect(cg, -0.75, Z_J6 - 1.90, 0.75, Z_J6 - 1.15, -7.30, Y_GRIP_1,
                 adsk.fusion.FeatureOperations.CutFeatureOperation, bg, '24BYJ48 blue tab slot')
    _ext_xz_circs(cg, [(0.0, Z_J6, 0.26)], Y_GRIP_0, -7.30,
                  adsk.fusion.FeatureOperations.CutFeatureOperation, bg, '24BYJ48 Dia 5.2mm shaft bore')
    _ext_xy_circs(cg, [(-1.35, -8.40, 0.21), (1.35, -8.40, 0.21), (-0.65, -8.40, 0.21), (0.65, -8.40, 0.21)],
                  Z_J6 - 0.55, Z_J6 + 0.55, adsk.fusion.FeatureOperations.CutFeatureOperation, bg, '4-bar base M4 pivots')
    bg.name = 'Gripper Dia 58mm matte black head'; bg.appearance = black

    m24 = _new_comp(root, 'Gripper 24BYJ48 DC 5V Motor (24x16.28mm)')
    cm = m24.component
    _ext_xz_ann(cm, 0.0, Z_J6, 1.20, 0.0, -7.15, -5.52,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='24BYJ48 metal can')
    cm.bRepBodies.item(0).name = '24BYJ48 can (Dia 24.00x16.28 mm)'; cm.bRepBodies.item(0).appearance = steel
    _ext_xz_rect(cm, -0.70, Z_J6 - 1.82, 0.70, Z_J6 - 1.22, -7.15, -5.52,
                 adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='24BYJ48 blue tab')
    cm.bRepBodies.item(1).name = '24BYJ48 blue connector (14.07 mm)'; cm.bRepBodies.item(1).appearance = pcb_blue
    _ext_xz_ann(cm, 0.0, Z_J6, 0.242, 0.0, -7.95, -7.15,
                adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='24BYJ48 4.85mm shaft')
    cm.bRepBodies.item(2).name = '24BYJ48 double-flat shaft (4.85x2.74 mm)'; cm.bRepBodies.item(2).appearance = steel

    links = _new_comp(root, 'Gripper - 4-Bar Linkage Arms and M4 Pivots')
    cl = links.component
    for sx in (-1.0, 1.0):
        for z_off in (-0.93, 0.58):
            p_out = [(sx * 1.15, -8.25), (sx * 1.55, -8.55), (sx * 2.80, -10.35), (sx * 2.40, -10.65)]
            _ext_xy_poly(cl, p_out, Z_J6 + z_off, Z_J6 + z_off + 0.35,
                         adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='4-bar outer link')
            cl.bRepBodies.item(cl.bRepBodies.count - 1).appearance = black
            p_in = [(sx * 0.45, -8.25), (sx * 0.85, -8.55), (sx * 2.10, -10.35), (sx * 1.70, -10.65)]
            _ext_xy_poly(cl, p_in, Z_J6 + z_off, Z_J6 + z_off + 0.35,
                         adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='4-bar inner link')
            cl.bRepBodies.item(cl.bRepBodies.count - 1).appearance = black
        for px, py in [(sx * 1.35, -8.40), (sx * 0.65, -8.40), (sx * 2.60, -10.50), (sx * 1.90, -10.50)]:
            _ext_xy_ann(cl, px, py, 0.195, 0.0, Z_J6 - 1.02, Z_J6 + 1.02,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='M4 pivot pin')
            cl.bRepBodies.item(cl.bRepBodies.count - 1).appearance = steel

    # Grooved Matte-Yellow Adaptive Fin-Ray Fingers (ONE batched fast sketch+cut per finger!)
    fin = _new_comp(root, 'Gripper - Grooved Matte Yellow Fin-Ray Fingers (M4)')
    cf = fin.component
    for idx, sx in enumerate((-1.0, 1.0)):
        outer_poly = [
            (sx * 1.75, -10.20),
            (sx * 2.85, -10.20),
            (sx * 1.98, -15.60),
            (sx * 1.75, -15.60),
        ]
        _ext_xy_poly(cf, outer_poly, Z_J6 - 0.55, Z_J6 + 0.55,
                     adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name=f'Fin-Ray finger {idx+1}')
        fbody = cf.bRepBodies.item(cf.bRepBodies.count - 1)

        pl_f, sgn_f = _xy_plane(cf, Z_J6 - 0.56)
        sk_f = cf.sketches.add(pl_f)
        flines = sk_f.sketchCurves.sketchLines
        cut_zones = [
            (-10.85, -11.75, 1.93, 2.55, 2.40),
            (-12.00, -12.90, 1.93, 2.36, 2.21),
            (-13.15, -14.00, 1.93, 2.18, 2.06),
            (-14.25, -14.95, 1.93, 2.04, 1.96),
        ]
        for y_b, y_t, x_in, x_ob, x_ot in cut_zones:
            pts_p = [
                sk_f.modelToSketchSpace(adsk.core.Point3D.create(sx * x_in, y_b, Z_J6 - 0.56)),
                sk_f.modelToSketchSpace(adsk.core.Point3D.create(sx * x_ob, y_b, Z_J6 - 0.56)),
                sk_f.modelToSketchSpace(adsk.core.Point3D.create(sx * x_ot, y_t, Z_J6 - 0.56)),
                sk_f.modelToSketchSpace(adsk.core.Point3D.create(sx * x_in, y_t, Z_J6 - 0.56)),
            ]
            for k in range(4):
                flines.addByTwoPoints(pts_p[k], pts_p[(k + 1) % 4])
        for gi in range(10):
            gy0 = -10.65 - gi * 0.46
            gy1 = gy0 - 0.22
            gx0, gx1 = min(sx * 1.74, sx * 1.85), max(sx * 1.74, sx * 1.85)
            p1 = sk_f.modelToSketchSpace(adsk.core.Point3D.create(gx0, gy1, Z_J6 - 0.56))
            p2 = sk_f.modelToSketchSpace(adsk.core.Point3D.create(gx1, gy0, Z_J6 - 0.56))
            flines.addTwoPointRectangle(p1, p2)
        for mx, my in [(sx * 2.60, -10.50), (sx * 1.90, -10.50)]:
            sk_f.sketchCurves.sketchCircles.addByCenterRadius(
                sk_f.modelToSketchSpace(adsk.core.Point3D.create(mx, my, Z_J6 - 0.56)), 0.21)
        profs_f = adsk.core.ObjectCollection.create()
        for pi in range(sk_f.profiles.count):
            profs_f.add(sk_f.profiles.item(pi))
        ein_f = cf.features.extrudeFeatures.createInput(profs_f, adsk.fusion.FeatureOperations.CutFeatureOperation)
        ein_f.setDistanceExtent(False, adsk.core.ValueInput.createByReal(1.12 * sgn_f))
        ein_f.participantBodies = [fbody]
        cf.features.extrudeFeatures.add(ein_f).name = f'Fin-Ray ribs grooves and M4 {idx+1}'
        fbody.name = f'Grooved Fin-Ray adaptive finger {idx+1}'
        fbody.appearance = yellow

    # 5. RigidGroups + Live J4, J5, J6 Revolute Joints (True 6-DOF!)
    fore_occ = _find_occ(root, 'Forearm - Matte Yellow Tube Right-Balanced and J4 Flange')

    def _rg(items, name):
        col = adsk.core.ObjectCollection.create()
        for o in items:
            if o: col.add(o)
        root.rigidGroups.add(col, True).name = name

    jin = root.asBuiltJoints.createInput(j4_stat, fore_occ, None)
    jin.setAsRigidJointMotion()
    root.asBuiltJoints.add(jin).name = 'J4 bolted to forearm flange (4xM4)'

    _rg([j4_stat, j4_cap_l, j4_mot], 'J4 Stationary Rigid Group')
    _rg([j4_rot, j4_cap_r, j5_mot], 'J4 Moving and J5 Stationary Rigid Group')
    _rg([j5_rot, j5_cap, j6_mot], 'J5 Moving and J6 Stationary Rigid Group')
    _rg([j6_flg, grip, m24, links, fin], 'J6 Tool Roll and Grooved Fin-Ray Gripper Group')

    def _rev(occ1, occ2, axis_char, center_cm, name):
        cyl, best = None, 1e9
        for fi in range(occ1.bRepBodies.item(0).faces.count):
            f = occ1.bRepBodies.item(0).faces.item(fi)
            if f.geometry.objectType == 'adsk::core::Cylinder':
                nf = f.nativeObject or f
                ax, orig = nf.geometry.axis, nf.geometry.origin
                if axis_char == 'Z' and abs(ax.z) > 0.99:
                    dist = math.hypot(orig.x - center_cm[0], orig.y - center_cm[1])
                elif axis_char == 'Y' and abs(ax.y) > 0.99:
                    dist = math.hypot(orig.x - center_cm[0], orig.z - center_cm[2])
                else:
                    continue
                if dist < best: best, cyl = dist, f
        geom = adsk.fusion.JointGeometry.createByNonPlanarFace(cyl, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        jin2 = root.asBuiltJoints.createInput(occ1, occ2, geom)
        jin2.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        jt = root.asBuiltJoints.add(jin2); jt.name = name
        return jt

    j4_jt = _rev(j4_rot, j4_stat, 'Y', (0.0, 0.0, Z_J4), 'J4 Wrist 1 Pitch (4 to 1)')
    j5_jt = _rev(j5_rot, j4_rot, 'Z', (0.0, Y_J5, 62.8), 'J5 Wrist 2 Yaw (4 to 1)')
    j6_jt = _rev(j6_flg, j5_rot, 'Y', (0.0, 0.0, Z_J6), 'J6 Wrist 3 Tool Roll')

    for jname, rad in saved_pose.items():
        jt = next(root.asBuiltJoints.item(i) for i in range(root.asBuiltJoints.count) if root.asBuiltJoints.item(i).name == jname)
        adsk.fusion.RevoluteJointMotion.cast(jt.jointMotion).rotationValue = rad
    adsk.fusion.RevoluteJointMotion.cast(j4_jt.jointMotion).rotationValue = math.radians(-40.0)
    adsk.fusion.RevoluteJointMotion.cast(j5_jt.jointMotion).rotationValue = math.radians(25.0)
    adsk.fusion.RevoluteJointMotion.cast(j6_jt.jointMotion).rotationValue = math.radians(30.0)
    adsk.doEvents()

    return {'joints_added': [j4_jt.name, j5_jt.name, j6_jt.name], 'total_occurrences': root.occurrences.count}
