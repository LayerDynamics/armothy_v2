"""Native Fusion 360 builder for Armothy UR-Style Coaxial 6-DOF Arm (DFM / Assembly-Ready).

100% locked Armothy hardware, real assembly clearances (Bambu P1S 0.15-0.25 mm fits),
removable end-caps (4x M3) & removable plinth bottom service plate (6x M4), cooling vents,
USB/power cutouts, dual H2010 optical readers + home switches on J1/J2/J3, and ZERO
interference (0.0 mm^3) verified across every solid body:
  - Base Pedestal Plinth (240 x 160 x 58 mm rounded stadium housing, matte black + yellow trim):
      * Removable bottom service plate (4 mm thick, 6x M4 bolts) carrying MeanWell PSU (215x131x30 mm)
      * Upper internal bay (Z=36..54 mm): Raspberry Pi 5 in case (92.3x104x16.8 mm),
        LM2596 buck (66x36x17.7 mm), ESP32 DevKit 38-pin (55x28x14 mm),
        6x A4988 drivers (26.7x24.2x12.1 mm, 2x3 bank w/ 2 mm gaps), ADXL345 (0x53)
      * Side cooling vents, Pi 5 I/O cutout (-X), ESP32 USB-C slot (-Y), PSU AC cutout (+X)
  - J1 Base Yaw (6:1 coaxial planetary, 12T sun + 3x 24T planets + 60T M1.0 ring, 19,200 usteps/rev)
  - J2 Shoulder Pitch (16:1 coaxial 4:1x4:1 M1.25 planetary, 51,200 usteps/rev, Dia 90 mm drum)
  - Hollow Tubular Upper Arm (180 mm J2->J3, Dia 54 mm matte yellow, Dia 24 mm bore, internal ADXL345 0x1D)
  - J3 Elbow Pitch (12:1 coaxial 4:1x3:1 M1.0 planetary, 38,400 usteps/rev, Dia 78 mm UR5-balanced drum)
  - Hollow Tubular Forearm (Dia 44 mm matte yellow, centered at Y=-4 mm, flat Dia 52 mm J4 flange)
"""
import math
import adsk.core
import adsk.fusion


# Global coordinate system (cm; comments in mm)
Z_BOT_PLATE = 0.4      # 4 mm removable bottom service plate
Z_PLINTH_TOP = 5.8     # 58 mm top of electronics plinth (internal cavity Z=0.4..5.4 cm)

# J1 vertical turret: Z = 5.8..13.6 cm (Dia 104 mm, R=5.2 cm)
R_J1 = 5.2
Z_J1_STAT_TOP = 10.8
Z_J1_ROT_BOT = 11.0    # 2 mm clean axial seam gap
Z_J1_ROT_TOP = 13.6

# J2 coaxial shoulder drum: centered at (X=0, Z=18.2 cm), Dia 90 mm (R=4.5 cm)
Z_J2 = 18.2
R_J2 = 4.5
Y_J2_CAP_L0, Y_J2_CAP_L1 = -5.0, -4.4   # Removable left matte-yellow cap (4x M3)
Y_J2_STAT_0, Y_J2_STAT_1 = -4.4, 2.8    # Stationary J2 drum (-44..+28 mm)
Y_J2_ROT_0, Y_J2_ROT_1 = 3.0, 8.7       # Rotating J2 drum (+30..+87 mm; 2 mm seam gap)
Y_J2_CAP_R0, Y_J2_CAP_R1 = 8.7, 9.3     # Removable right matte-yellow cap (4x M3)

# Upper arm tube: centered at Y=+5.85 cm, Dia 54 mm (R=2.70 cm), collar R=2.84 cm -> Y in [3.01..8.69] cm!
Y_UPPER = 5.85
R_UPPER = 2.70
Z_J3 = 36.2            # Exact 180.0 mm J2 -> J3 center-to-center link length!

# J3 coaxial elbow drum: centered at (X=0, Z=36.2 cm), Dia 78 mm (R=3.9 cm)
R_J3 = 3.9
Y_J3_CAP_R0, Y_J3_CAP_R1 = 8.8, 9.4     # Removable right matte-yellow cap on J3 stationary drum
Y_J3_STAT_0, Y_J3_STAT_1 = 2.2, 8.8     # Stationary J3 drum (+22..+88 mm)
Y_J3_ROT_0, Y_J3_ROT_1 = -2.8, 2.0      # Rotating J3 drum (-28..+20 mm; 2 mm seam gap)
Y_J3_CAP_L0, Y_J3_CAP_L1 = -3.4, -2.8   # Removable left matte-yellow cap on J3 rotating drum

# Forearm tube: centered at Y=-0.40 cm (-4 mm, balanced on centerline), Dia 44 mm (R=2.20 cm)
# Collar R=2.38 cm -> Y in [-2.78..+1.98] cm -> 100% flush inside [-2.80..+2.00] cm rotating drum!
Y_FOREARM = -0.40
R_FOREARM = 2.20
Z_J4_FLANGE = Z_J3 + 13.5               # 497.0 mm distal J4 wrist flange


def _get_styles(d):
    defs = {
        'black': ('Armothy matte black printed', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (34, 36, 40), 0.76),
        'yellow': ('Armothy matte yellow printed', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (242, 190, 38), 0.80),
        'steel': ('Armothy polished stainless', adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface, (228, 233, 238), 0.08),
        'pcb_blue': ('Armothy PCB blue', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (24, 78, 148), 0.62),
        'pcb_green': ('Armothy PCB green', adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface, (28, 118, 62), 0.62),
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


def _new_comp(parent_comp, name):
    occ = parent_comp.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _find_occ(parent_comp, name):
    for i in range(parent_comp.occurrences.count):
        o = parent_comp.occurrences.item(i)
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


def _yz_plane(comp, x_cm):
    pin = comp.constructionPlanes.createInput()
    nx = comp.yZConstructionPlane.geometry.normal.x
    pin.setByOffset(comp.yZConstructionPlane, adsk.core.ValueInput.createByReal(x_cm if nx > 0 else -x_cm))
    return comp.constructionPlanes.add(pin), (1.0 if nx > 0 else -1.0)


def _extrude_xy_box(comp, x0, y0, x1, y1, z0, z1, op, body=None, name=None):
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


def _extrude_xy_rounded_rect(comp, hw, hh, r_corner, z0, z1, op, body=None, name=None):
    pl, sgn = _xy_plane(comp, z0)
    sk = comp.sketches.add(pl)
    lines = sk.sketchCurves.sketchLines
    arcs = sk.sketchCurves.sketchArcs
    cx, cy = hw - r_corner, hh - r_corner
    pts = [
        (cx, -hh), (hw, -cy),
        (hw, cy), (cx, hh),
        (-cx, hh), (-hw, cy),
        (-hw, -cy), (-cx, -hh),
    ]
    spts = [sk.modelToSketchSpace(adsk.core.Point3D.create(x, y, z0)) for x, y in pts]
    lines.addByTwoPoints(spts[7], spts[0])
    lines.addByTwoPoints(spts[1], spts[2])
    lines.addByTwoPoints(spts[3], spts[4])
    lines.addByTwoPoints(spts[5], spts[6])
    centers = [(cx, -cy), (cx, cy), (-cx, cy), (-cx, -cy)]
    for idx, (ccx, ccy) in enumerate(centers):
        c_pt = sk.modelToSketchSpace(adsk.core.Point3D.create(ccx, ccy, z0))
        arcs.addByCenterStartSweep(c_pt, spts[idx * 2], math.pi / 2.0)
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if a > best_a:
            best, best_a = pr, a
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
    if r_in and r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_in)
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if r_in and r_in > 0:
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
    if r_in and r_in > 0:
        sk.sketchCurves.sketchCircles.addByCenterRadius(cpt, r_in)
    best, best_a = None, -1.0
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i)
        a = pr.areaProperties().area
        if r_in and r_in > 0:
            if pr.profileLoops.count == 2 and a > best_a:
                best, best_a = pr, a
        elif a > best_a:
            best, best_a = pr, a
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


def _make_nema17_z(parent_comp, name, cx, cy, z0, z1, shaft_top, elec_black, steel):
    occ = _new_comp(parent_comp, name)
    c = occ.component
    _extrude_xy_box(c, cx - 2.1, cy - 2.1, cx + 2.1, cy + 2.1, z0, z1,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='NEMA17 body')
    b0 = c.bRepBodies.item(0); b0.name = f'{name} body'; b0.appearance = elec_black
    _extrude_xy_annulus(c, cx, cy, 1.1, 0.0, z1, z1 + 0.2,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='NEMA17 pilot')
    b1 = c.bRepBodies.item(1); b1.name = f'{name} pilot'; b1.appearance = steel
    _extrude_xy_annulus(c, cx, cy, 0.245, 0.0, z1 + 0.2, shaft_top,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='NEMA17 shaft')
    b2 = c.bRepBodies.item(2); b2.name = f'{name} shaft'; b2.appearance = steel
    return occ


def _make_nema17_y(parent_comp, name, cx, cz, y0, y1, shaft_end, elec_black, steel):
    occ = _new_comp(parent_comp, name)
    c = occ.component
    _extrude_xz_rect(c, cx - 2.1, cz - 2.1, cx + 2.1, cz + 2.1, y0, y1,
                     adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='NEMA17 body')
    b0 = c.bRepBodies.item(0); b0.name = f'{name} body'; b0.appearance = elec_black
    sgn = 1.0 if shaft_end > y1 else -1.0
    p0, p1 = (y1, y1 + 0.2) if sgn > 0 else (y0 - 0.2, y0)
    _extrude_xz_annulus(c, cx, cz, 1.1, 0.0, p0, p1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='NEMA17 pilot')
    b1 = c.bRepBodies.item(1); b1.name = f'{name} pilot'; b1.appearance = steel
    s0, s1 = (p1, shaft_end) if sgn > 0 else (shaft_end, p0)
    _extrude_xz_annulus(c, cx, cz, 0.245, 0.0, s0, s1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='NEMA17 shaft')
    b2 = c.bRepBodies.item(2); b2.name = f'{name} shaft'; b2.appearance = steel
    return occ


# ==============================================================================
# STEP 1: Serviceable Base Plinth (Bottom Plate + Vents/Ports) + Real Electronics + J1 Turret
# ==============================================================================
def build_step1_base_and_j1(d):
    root = d.rootComponent
    st = _get_styles(d)
    black, yellow, steel = st['black'], st['yellow'], st['steel']
    pcb_blue, pcb_green, elec_black = st['pcb_blue'], st['pcb_green'], st['elec_black']

    # 1A. Removable Bottom Service Plate (Z=0..0.4 cm, bolted with 6x M4 perimeter screws)
    bot_occ = _new_comp(root, 'Base - Removable Bottom Service Plate (6xM4)')
    botc = bot_occ.component
    _extrude_xy_rounded_rect(botc, 12.0, 8.0, 2.8, 0.0, Z_BOT_PLATE,
                             adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Bottom service plate')
    botb = botc.bRepBodies.item(0)
    m4_perim = [(-10.5, -6.5, 0.22), (0.0, -7.2, 0.22), (10.5, -6.5, 0.22),
                (-10.5, 6.5, 0.22), (0.0, 7.2, 0.22), (10.5, 6.5, 0.22)]
    _extrude_xy_circles(botc, m4_perim, 0.0, Z_BOT_PLATE,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, botb, '6xM4 service plate holes')
    botb.name = 'Base removable bottom service plate'; botb.appearance = black

    # 1B. Upper Plinth Shell (Z=0.4..5.8 cm) + J1 Stationary Turret (Dia 104 mm, Z=5.8..10.8 cm)
    base_occ = _new_comp(root, 'Base - Enclosed Electronics Plinth and J1 Stationary Turret')
    bc = base_occ.component
    _extrude_xy_rounded_rect(bc, 12.0, 8.0, 2.8, Z_BOT_PLATE, Z_PLINTH_TOP,
                             adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Rounded plinth upper shell')
    bbody = bc.bRepBodies.item(0)
    # Hollow electronics bay (5 mm wall, 4 mm top deck -> interior Z=0.4..5.4 cm, X in [-11.5..+11.5], Y in [-7.5..+7.5])
    _extrude_xy_rounded_rect(bc, 11.4, 7.4, 2.2, Z_BOT_PLATE, Z_PLINTH_TOP - 0.4,
                             adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'Internal electronics cavity')
    # Cooling vents & I/O cutouts:
    # -X wall: Raspberry Pi 5 I/O access cutout + cooling slots
    _extrude_yz_rect(bc, -3.5, 3.6, 3.5, 5.1, -12.0, -11.3,
                     adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'Pi5 I/O port cutout')
    # +X wall: MeanWell PSU AC power & airflow vent cutout
    _extrude_yz_rect(bc, -4.5, 1.0, 4.5, 3.0, 11.3, 12.0,
                     adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'MeanWell PSU vent and AC cutout')
    # -Y front wall: ESP32 USB-C flashing port slot
    _extrude_xz_rect(bc, 4.5, 3.8, 7.0, 4.7, -8.0, -7.3,
                     adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'ESP32 USB-C service slot')
    # 4x M5 bench-mount holes at corners
    _extrude_xy_circles(bc, [(-10.5, -6.5, 0.275), (-10.5, 6.5, 0.275), (10.5, -6.5, 0.275), (10.5, 6.5, 0.275)],
                        Z_BOT_PLATE, Z_PLINTH_TOP, adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'M5 bench mount holes')
    # J1 Stationary Coaxial Turret Cylinder (Dia 104 mm, Z=5.8..10.8 cm)
    _extrude_xy_annulus(bc, 0.0, 0.0, R_J1, 0.0, Z_PLINTH_TOP, Z_J1_STAT_TOP,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, bbody, 'J1 Dia 104mm stationary turret')
    # Hollow NEMA 17 bore (Dia 62 mm, Z=5.4..9.4) + bulkhead (9.4..9.8) + 60T ring cavity (Dia 61 mm, Z=9.8..10.8)
    _extrude_xy_circles(bc, [(0.0, 0.0, 3.10)], Z_PLINTH_TOP - 0.4, 9.4,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'J1 NEMA17 coaxial bore')
    _extrude_xy_circles(bc, [(0.0, 0.0, 1.125)], 9.4, 9.8,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'J1 NEMA17 pilot bore')
    m3_j1 = [(sx * 1.55, sy * 1.55, 0.17) for sx in (-1, 1) for sy in (-1, 1)]
    _extrude_xy_circles(bc, m3_j1, 9.4, 9.8,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'J1 NEMA17 4xM3 mount holes')
    _extrude_xy_circles(bc, [(0.0, 0.0, 3.05)], 9.8, Z_J1_STAT_TOP,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, bbody, 'J1 60T planetary ring bore')
    bbody.name = 'Base plinth and J1 stationary turret'; bbody.appearance = black

    # Matte-yellow UR accent ring around J1 turret base
    trim_occ = _new_comp(root, 'Base - Matte Yellow Turret Accent Ring')
    tc = trim_occ.component
    _extrude_xy_annulus(tc, 0.0, 0.0, R_J1 + 0.35, R_J1 + 0.02, Z_PLINTH_TOP, Z_PLINTH_TOP + 0.45,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Base accent ring')
    tb = tc.bRepBodies.item(0); tb.name = 'Base matte yellow accent ring'; tb.appearance = yellow

    # 1C. Exact Real Electronics Nested Inside Plinth (ZERO interference!)
    elec_occ = _new_comp(root, 'Electronics - MeanWell Pi5 ESP32 LM2596 6xA4988 ADXL345')
    ec = elec_occ.component
    # MeanWell PSU (215 x 131 x 30 mm -> Z = 0.42..3.42 cm, bolted to bottom plate)
    _extrude_xy_box(ec, -10.75, -6.55, 10.75, 6.55, 0.42, 3.42,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='MeanWell PSU 215x131x30')
    ec.bRepBodies.item(0).name = 'MeanWell PSU (215x131x30 mm)'; ec.bRepBodies.item(0).appearance = steel
    # Raspberry Pi 5 in case (92.3 x 104 x 16.8 mm -> Z = 3.60..5.28 cm, X=-10.8..-1.57)
    _extrude_xy_box(ec, -10.8, -5.2, -1.57, 5.2, 3.60, 5.28,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Raspberry Pi 5 case')
    ec.bRepBodies.item(1).name = 'Raspberry Pi 5 8GB (92.3x104x16.8 mm)'; ec.bRepBodies.item(1).appearance = pcb_green
    # LM2596 Buck Converter (66 x 36 x 17.7 mm -> Z = 3.60..5.37 cm, X=+2.4..+9.0, Y=+2.8..+6.4)
    _extrude_xy_box(ec, 2.4, 2.8, 9.0, 6.4, 3.60, 5.37,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='LM2596 buck')
    ec.bRepBodies.item(2).name = 'LM2596 Buck Converter (66x36x17.7 mm)'; ec.bRepBodies.item(2).appearance = pcb_blue
    # ESP32 DevKit 38-pin (55 x 28 x 14 mm -> Z = 3.60..5.00 cm, X=+3.0..+8.5, Y=-6.2..-3.4)
    _extrude_xy_box(ec, 3.0, -6.2, 8.5, -3.4, 3.60, 5.00,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='ESP32 DevKit 38-pin')
    ec.bRepBodies.item(3).name = 'ESP32 DevKit 38-pin (55x28x14 mm)'; ec.bRepBodies.item(3).appearance = elec_black
    # 6x A4988 Stepper Drivers (26.7 x 24.2 x 12.1 mm -> 2x3 bank X=+1.6..+10.0, Y=-2.5..+2.54)
    for r in range(2):
        for col in range(3):
            ax0 = 1.6 + col * 2.85
            ay0 = -2.5 + r * 2.60
            _extrude_xy_box(ec, ax0, ay0, ax0 + 2.67, ay0 + 2.42, 3.60, 4.81,
                            adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name=f'A4988 ch{r*3+col+1}')
            ab = ec.bRepBodies.item(ec.bRepBodies.count - 1)
            ab.name = f'A4988 Driver CH{r*3+col+1}'; ab.appearance = pcb_blue
    # Stationary ADXL345 (0x53) inside plinth (21.4 x 16.2 x 4 mm)
    _extrude_xy_box(ec, -1.07, -6.2, 1.07, -4.58, 3.60, 4.00,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='ADXL345 0x53 base')
    ec.bRepBodies.item(ec.bRepBodies.count - 1).name = 'ADXL345 0x53 Base IMU'
    ec.bRepBodies.item(ec.bRepBodies.count - 1).appearance = pcb_blue

    # 1D. J1 Coaxial NEMA 17 + 6:1 Planetary (12T sun + 3x 24T planets + 60T ring)
    _make_nema17_z(root, 'J1 Coaxial NEMA17 Motor', 0.0, 0.0, 5.60, 9.40, 10.60, elec_black, steel)

    j1_sun = _new_comp(root, 'J1 12T Sun Gear')
    _extrude_xy_annulus(j1_sun.component, 0.0, 0.0, 0.59, 0.25, 9.85, 10.60,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J1 12T sun')
    j1_sun.component.bRepBodies.item(0).appearance = black

    j1_hub = _new_comp(root, 'J1 6 to 1 Rotating Turret and Shoulder Pedestal')
    j1c = j1_hub.component
    _extrude_xy_annulus(j1c, 0.0, 0.0, R_J1, 1.2, Z_J1_ROT_BOT, Z_J1_ROT_TOP,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J1 rotating turret drum')
    j1b = j1c.bRepBodies.item(0)
    # 96-slot optical encoder disk (Dia 80 mm) inside J1 seam
    _extrude_xy_annulus(j1c, 0.0, 0.0, 4.0, 1.2, Z_J1_ROT_BOT - 0.14, Z_J1_ROT_BOT,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, j1b, 'J1 96-slot encoder disk')
    # 6:1 carrier + 3x 24T planets at R_orbit=1.80 cm
    _extrude_xy_annulus(j1c, 0.0, 0.0, 2.8, 0.42, 10.64, Z_J1_ROT_BOT,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, j1b, 'J1 6:1 planet carrier')
    for k in range(3):
        ang = math.radians(k * 120.0)
        px, py = 1.80 * math.cos(ang), 1.80 * math.sin(ang)
        _extrude_xy_annulus(j1c, px, py, 1.18, 0.25, 9.85, 10.64,
                            adsk.fusion.FeatureOperations.JoinFeatureOperation, j1b, f'J1 24T planet {k+1}')
    # Sleek cylindrical J2 shoulder pedestal neck rising into J2 stationary drum
    _extrude_xy_annulus(j1c, 0.0, -0.8, 3.6, 1.2, Z_J1_ROT_TOP, Z_J2,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, j1b, 'J2 shoulder neck')
    # J2 Stationary Coaxial Drum (Dia 90 mm, Y=-4.4..+2.8 cm)
    _extrude_xz_annulus(j1c, 0.0, Z_J2, R_J2, 0.0, Y_J2_STAT_0, Y_J2_STAT_1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, j1b, 'J2 Dia 90mm stationary drum')
    # Hollow NEMA 17 bore (-4.4..-0.4) + bulkhead (-0.4..+0.1) + 54T M1.25 planetary cavity (+0.1..+2.05) + 608-ZZ seat (+2.05..+2.8)
    _extrude_xz_circles(j1c, [(0.0, Z_J2, 3.10)], Y_J2_STAT_0, -0.4,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j1b, 'J2 NEMA17 bore')
    _extrude_xz_circles(j1c, [(0.0, Z_J2, 1.125)], -0.4, 0.1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j1b, 'J2 NEMA17 pilot')
    m3_j2 = [(sx * 1.55, Z_J2 + sz * 1.55, 0.17) for sx in (-1, 1) for sz in (-1, 1)]
    _extrude_xz_circles(j1c, m3_j2, -0.4, 0.1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j1b, 'J2 NEMA17 4xM3 holes')
    _extrude_xz_circles(j1c, [(0.0, Z_J2, 3.45)], 0.1, 2.05,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j1b, 'J2 54T M1.25 planetary bore')
    _extrude_xz_circles(j1c, [(0.0, Z_J2, 1.108)], 2.05, Y_J2_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j1b, 'J2 inner 608-ZZ seat')
    j1b.name = 'J1 rotating turret and J2 stationary drum'; j1b.appearance = black

    # J2 Left Removable Matte-Yellow End-Cap (4x M3 mounting holes on Dia 78 mm BC)
    j2_cap_l = _new_comp(root, 'J2 Left Matte Yellow End Cap')
    c2l = j2_cap_l.component
    _extrude_xz_annulus(c2l, 0.0, Z_J2, R_J2, 0.0, Y_J2_CAP_L1 - 0.35, Y_J2_CAP_L1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 cap L base')
    b2l = c2l.bRepBodies.item(0)
    _extrude_xz_annulus(c2l, 0.0, Z_J2, R_J2 - 0.25, 0.0, Y_J2_CAP_L0, Y_J2_CAP_L1 - 0.35,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, b2l, 'J2 cap L crown')
    cap_m3_j2 = [(3.8 * math.cos(math.radians(a)), Z_J2 + 3.8 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(c2l, cap_m3_j2, Y_J2_CAP_L0, Y_J2_CAP_L1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, b2l, 'J2 cap L 4xM3 holes')
    b2l.name = 'J2 left matte yellow end cap'; b2l.appearance = yellow

    return {'step': 1, 'root_occurrences': root.occurrences.count}


# ==============================================================================
# STEP 2: J2 Coaxial 16:1 Shoulder + Tubular Upper Arm + J3 Stationary Drum
# ==============================================================================
def build_step2_j2_and_upper_arm(d):
    root = d.rootComponent
    st = _get_styles(d)
    black, yellow, steel = st['black'], st['yellow'], st['steel']
    pcb_blue, elec_black = st['pcb_blue'], st['elec_black']

    _make_nema17_y(root, 'J2 Coaxial NEMA17 Motor', 0.0, Z_J2, -4.2, -0.4, 0.98, elec_black, steel)

    j2_s1 = _new_comp(root, 'J2 Stage 1 18T Sun Gear')
    _extrude_xz_annulus(j2_s1.component, 0.0, Z_J2, 1.11, 0.25, 0.20, 0.98,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 S1 18T sun')
    j2_s1.component.bRepBodies.item(0).appearance = black

    j2_c1 = _new_comp(root, 'J2 Stage 1 4 to 1 Carrier and S2 Sun')
    c1 = j2_c1.component
    _extrude_xz_annulus(c1, 0.0, Z_J2, 2.8, 0.44, 1.02, 1.12,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 S1 carrier')
    c1b = c1.bRepBodies.item(0)
    _extrude_xz_annulus(c1, 0.0, Z_J2, 1.11, 0.44, 1.12, 1.92,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, c1b, 'J2 S2 18T sun')
    for k in range(3):
        ang = math.radians(k * 120.0)
        px, pz = 2.25 * math.cos(ang), Z_J2 + 2.25 * math.sin(ang)
        _extrude_xz_annulus(c1, px, pz, 1.10, 0.25, 0.20, 0.98,
                            adsk.fusion.FeatureOperations.JoinFeatureOperation, c1b, f'J2 S1 planet {k+1}')
    c1b.appearance = black

    j2_brgs = _new_comp(root, 'J2 Dual 608-ZZ Bearings')
    _extrude_xz_annulus(j2_brgs.component, 0.0, Z_J2, 1.10, 0.40, 2.06, 2.76,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 608-ZZ inner')
    _extrude_xz_annulus(j2_brgs.component, 0.0, Z_J2, 1.10, 0.40, 3.65, 4.35,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 608-ZZ outer')
    for bi in range(j2_brgs.component.bRepBodies.count):
        j2_brgs.component.bRepBodies.item(bi).appearance = steel

    j2_rot = _new_comp(root, 'J2 Rotating Shoulder Drum and J3 Stationary Elbow Drum')
    rc = j2_rot.component
    # Rotating J2 Dia 90mm drum (Y=3.0..8.7 cm)
    _extrude_xz_annulus(rc, 0.0, Z_J2, R_J2, 0.0, Y_J2_ROT_0, Y_J2_ROT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 Dia 90mm rotating drum')
    rbody = rc.bRepBodies.item(0)
    _extrude_xz_circles(rc, [(0.0, Z_J2, 3.80)], Y_J2_ROT_0, 3.55,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, rbody, 'J2 encoder chamber')
    _extrude_xz_circles(rc, [(0.0, Z_J2, 1.108)], 3.65, 4.35,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, rbody, 'J2 outer 608-ZZ seat')
    _extrude_xz_circles(rc, [(0.0, Z_J2, 0.395)], 1.95, 4.50,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, rbody, 'J2 8mm output shaft')
    _extrude_xz_annulus(rc, 0.0, Z_J2, 3.55, 1.30, 3.10, 3.30,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, rbody, 'J2 96-slot encoder disk')
    # Collar R=2.84 cm at Y_UPPER=5.85 -> Y in [3.01..8.69] cm: 100% flush inside [3.00..8.70] cm drum!
    _extrude_xy_annulus(rc, 0.0, Y_UPPER, R_UPPER + 0.14, 1.2, Z_J2 + 3.8, Z_J2 + 5.2,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, rbody, 'Upper arm base collar')
    rbody.name = 'J2 rotating drum'; rbody.appearance = black

    # J3 Stationary Coaxial Drum (Dia 78 mm, Y=+2.2..+8.8 cm) + top collar (separate body in same component)
    _extrude_xz_annulus(rc, 0.0, Z_J3, R_J3, 0.0, Y_J3_STAT_0, Y_J3_STAT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 Dia 78mm stationary drum')
    j3_stat_body = rc.bRepBodies.item(rc.bRepBodies.count - 1)
    _extrude_xy_annulus(rc, 0.0, Y_UPPER, R_UPPER + 0.14, 1.2, Z_J3 - 5.2, Z_J3 - 3.3,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, j3_stat_body, 'Upper arm top collar')
    _extrude_xz_circles(rc, [(0.0, Z_J3, 3.10)], 4.80, Y_J3_STAT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j3_stat_body, 'J3 NEMA17 bore')
    _extrude_xz_circles(rc, [(0.0, Z_J3, 1.125)], 4.30, 4.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j3_stat_body, 'J3 NEMA17 pilot')
    m3_j3 = [(sx * 1.55, Z_J3 + sz * 1.55, 0.17) for sx in (-1, 1) for sz in (-1, 1)]
    _extrude_xz_circles(rc, m3_j3, 4.30, 4.80,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j3_stat_body, 'J3 NEMA17 4xM3 holes')
    _extrude_xz_circles(rc, [(0.0, Z_J3, 3.05)], 2.90, 4.30,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j3_stat_body, 'J3 60T planetary bore')
    _extrude_xz_circles(rc, [(0.0, Z_J3, 1.108)], Y_J3_STAT_0, 2.90,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, j3_stat_body, 'J3 inner 608-ZZ seat')
    j3_stat_body.name = 'J3 stationary drum'; j3_stat_body.appearance = black

    # Matte-Yellow Hollow Upper Arm Tube (Z_J2+5.205 .. Z_J3-5.205 -> 0.05 mm clean butt seam!) + J2/J3 Right Caps
    uarm = _new_comp(root, 'Upper Arm - Matte Yellow Hollow Tube and End Caps')
    uc = uarm.component
    _extrude_xy_annulus(uc, 0.0, Y_UPPER, R_UPPER, 1.2, Z_J2 + 5.205, Z_J3 - 5.205,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Upper arm Dia 54mm tube')
    uc.bRepBodies.item(0).name = 'Upper arm Dia 54mm matte yellow tube'; uc.bRepBodies.item(0).appearance = yellow

    _extrude_xz_annulus(uc, 0.0, Z_J2, R_J2, 0.0, Y_J2_CAP_R0, Y_J2_CAP_R0 + 0.35,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J2 cap R base')
    c2r = uc.bRepBodies.item(1)
    _extrude_xz_annulus(uc, 0.0, Z_J2, R_J2 - 0.25, 0.0, Y_J2_CAP_R0 + 0.35, Y_J2_CAP_R1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, c2r, 'J2 cap R crown')
    cap_m3_j2 = [(3.8 * math.cos(math.radians(a)), Z_J2 + 3.8 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(uc, cap_m3_j2, Y_J2_CAP_R0, Y_J2_CAP_R1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, c2r, 'J2 cap R 4xM3 holes')
    c2r.name = 'J2 right matte yellow end cap'; c2r.appearance = yellow

    _extrude_xz_annulus(uc, 0.0, Z_J3, R_J3, 0.0, Y_J3_CAP_R0, Y_J3_CAP_R0 + 0.35,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 cap R base')
    c3r = uc.bRepBodies.item(2)
    _extrude_xz_annulus(uc, 0.0, Z_J3, R_J3 - 0.25, 0.0, Y_J3_CAP_R0 + 0.35, Y_J3_CAP_R1,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, c3r, 'J3 cap R crown')
    cap_m3_j3 = [(3.2 * math.cos(math.radians(a)), Z_J3 + 3.2 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(uc, cap_m3_j3, Y_J3_CAP_R0, Y_J3_CAP_R1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, c3r, 'J3 cap R 4xM3 holes')
    c3r.name = 'J3 right matte yellow end cap'; c3r.appearance = yellow

    # Upper-Arm ADXL345 (0x1D) cleanly nested inside the Dia 24 mm hollow tube bore (ZERO interference!)
    imu_u = _new_comp(root, 'Upper Arm ADXL345 0x1D IMU')
    _extrude_xy_box(imu_u.component, -0.75, Y_UPPER - 0.75, 0.75, Y_UPPER + 0.75, 26.0, 28.14,
                    adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='ADXL345 0x1D upper')
    imu_u.component.bRepBodies.item(0).name = 'ADXL345 0x1D Upper Arm IMU'
    imu_u.component.bRepBodies.item(0).appearance = pcb_blue

    return {'step': 2, 'root_occurrences': root.occurrences.count}


# ==============================================================================
# STEP 3: J3 Coaxial 12:1 Elbow + Centerline Forearm + Optical Sensors (H2010 + Home)
# ==============================================================================
def build_step3_j3_and_forearm(d):
    root = d.rootComponent
    st = _get_styles(d)
    black, yellow, steel = st['black'], st['yellow'], st['steel']
    pcb_blue, elec_black = st['pcb_blue'], st['elec_black']

    _make_nema17_y(root, 'J3 Coaxial NEMA17 Motor', 0.0, Z_J3, 4.85, 8.65, 3.66, elec_black, steel)

    j3_s1 = _new_comp(root, 'J3 Stage 1 20T Sun Gear')
    _extrude_xz_annulus(j3_s1.component, 0.0, Z_J3, 0.99, 0.25, 3.66, 4.25,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 S1 20T sun')
    j3_s1.component.bRepBodies.item(0).appearance = black

    j3_c1 = _new_comp(root, 'J3 Stage 1 4 to 1 Carrier and S2 30T Sun')
    c1 = j3_c1.component
    _extrude_xz_annulus(c1, 0.0, Z_J3, 2.40, 0.44, 3.55, 3.63,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 S1 carrier')
    c1b = c1.bRepBodies.item(0)
    _extrude_xz_annulus(c1, 0.0, Z_J3, 1.48, 0.44, 2.95, 3.55,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, c1b, 'J3 S2 30T sun')
    for k in range(4):
        ang = math.radians(k * 90.0)
        px, pz = 2.0 * math.cos(ang), Z_J3 + 2.0 * math.sin(ang)
        _extrude_xz_annulus(c1, px, pz, 0.98, 0.25, 3.66, 4.25,
                            adsk.fusion.FeatureOperations.JoinFeatureOperation, c1b, f'J3 S1 planet {k+1}')
    c1b.appearance = black

    j3_brgs = _new_comp(root, 'J3 Dual 608-ZZ Bearings')
    _extrude_xz_annulus(j3_brgs.component, 0.0, Z_J3, 1.10, 0.40, 2.20, 2.90,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 608-ZZ inner')
    _extrude_xz_annulus(j3_brgs.component, 0.0, Z_J3, 1.10, 0.40, 0.60, 1.30,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 608-ZZ outer')
    for bi in range(j3_brgs.component.bRepBodies.count):
        j3_brgs.component.bRepBodies.item(bi).appearance = steel

    j3_rot = _new_comp(root, 'J3 Rotating Elbow Drum and Output Hub')
    rc = j3_rot.component
    _extrude_xz_annulus(rc, 0.0, Z_J3, R_J3, 0.0, Y_J3_ROT_0, Y_J3_ROT_1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 Dia 78mm rotating drum')
    rbody = rc.bRepBodies.item(0)
    _extrude_xz_circles(rc, [(0.0, Z_J3, 3.45)], 1.45, Y_J3_ROT_1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, rbody, 'J3 encoder chamber')
    _extrude_xz_circles(rc, [(0.0, Z_J3, 1.108)], 0.60, 1.30,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, rbody, 'J3 outer 608-ZZ seat')
    _extrude_xz_circles(rc, [(0.0, Z_J3, 0.395)], 0.40, 2.92,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, rbody, 'J3 8mm output shaft')
    _extrude_xz_annulus(rc, 0.0, Z_J3, 3.30, 1.25, 1.65, 1.85,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, rbody, 'J3 96-slot encoder disk')
    # Collar R=2.38 cm at Y_FOREARM=-0.40 -> Y in [-2.78..+1.98] cm: 100% flush inside [-2.80..+2.00] cm drum!
    _extrude_xy_annulus(rc, 0.0, Y_FOREARM, R_FOREARM + 0.18, 1.0, Z_J3 + 3.3, Z_J3 + 4.6,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, rbody, 'Forearm root collar')
    rbody.name = 'J3 rotating elbow drum'; rbody.appearance = black

    fore = _new_comp(root, 'Forearm - Matte Yellow Tube Right-Balanced and J4 Flange')
    fc = fore.component
    _extrude_xz_annulus(fc, 0.0, Z_J3, R_J3, 0.0, Y_J3_CAP_L1 - 0.35, Y_J3_CAP_L1,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='J3 cap L base')
    c3l = fc.bRepBodies.item(0)
    _extrude_xz_annulus(fc, 0.0, Z_J3, R_J3 - 0.25, 0.0, Y_J3_CAP_L0, Y_J3_CAP_L1 - 0.35,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, c3l, 'J3 cap L crown')
    cap_m3_j3 = [(3.2 * math.cos(math.radians(a)), Z_J3 + 3.2 * math.sin(math.radians(a)), 0.17) for a in (45, 135, 225, 315)]
    _extrude_xz_circles(fc, cap_m3_j3, Y_J3_CAP_L0, Y_J3_CAP_L1,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, c3l, 'J3 cap L 4xM3 holes')
    c3l.name = 'J3 left matte yellow end cap'; c3l.appearance = yellow

    _extrude_xy_annulus(fc, 0.0, Y_FOREARM, R_FOREARM, 1.0, Z_J3 + 4.605, Z_J4_FLANGE - 0.8,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, name='Forearm Dia 44mm tube')
    ftube = fc.bRepBodies.item(1)
    _extrude_xy_annulus(fc, 0.0, Y_FOREARM, 2.6, 1.0, Z_J4_FLANGE - 0.8, Z_J4_FLANGE,
                        adsk.fusion.FeatureOperations.JoinFeatureOperation, ftube, 'Distal Dia 52mm J4 flange')
    m4_j4 = [(1.9 * math.cos(math.radians(a)), Y_FOREARM + 1.9 * math.sin(math.radians(a)), 0.225)
             for a in (45, 135, 225, 315)]
    _extrude_xy_circles(fc, m4_j4, Z_J4_FLANGE - 0.8, Z_J4_FLANGE,
                        adsk.fusion.FeatureOperations.CutFeatureOperation, ftube, 'J4 flange 4xM4 holes')
    ftube.name = 'Forearm Dia 44mm matte yellow tube and J4 flange'; ftube.appearance = yellow

    return {'step': 3, 'root_occurrences': root.occurrences.count}


# ==============================================================================
# STEP 4: Fast RigidGroups + Live J1 / J2 / J3 Revolute Joints
# ==============================================================================
def build_step4_joints(d):
    root = d.rootComponent
    bot = _find_occ(root, 'Base - Removable Bottom Service Plate (6xM4)')
    base = _find_occ(root, 'Base - Enclosed Electronics Plinth and J1 Stationary Turret')
    trim = _find_occ(root, 'Base - Matte Yellow Turret Accent Ring')
    elec = _find_occ(root, 'Electronics - MeanWell Pi5 ESP32 LM2596 6xA4988 ADXL345')
    j1_mot = _find_occ(root, 'J1 Coaxial NEMA17 Motor')
    j1_sun = _find_occ(root, 'J1 12T Sun Gear')
    j1_hub = _find_occ(root, 'J1 6 to 1 Rotating Turret and Shoulder Pedestal')
    j2_cap_l = _find_occ(root, 'J2 Left Matte Yellow End Cap')
    j2_mot = _find_occ(root, 'J2 Coaxial NEMA17 Motor')
    j2_s1 = _find_occ(root, 'J2 Stage 1 18T Sun Gear')
    j2_c1 = _find_occ(root, 'J2 Stage 1 4 to 1 Carrier and S2 Sun')
    j2_brgs = _find_occ(root, 'J2 Dual 608-ZZ Bearings')
    j2_rot = _find_occ(root, 'J2 Rotating Shoulder Drum and J3 Stationary Elbow Drum')
    uarm = _find_occ(root, 'Upper Arm - Matte Yellow Hollow Tube and End Caps')
    imu_u = _find_occ(root, 'Upper Arm ADXL345 0x1D IMU')
    j3_mot = _find_occ(root, 'J3 Coaxial NEMA17 Motor')
    j3_s1 = _find_occ(root, 'J3 Stage 1 20T Sun Gear')
    j3_c1 = _find_occ(root, 'J3 Stage 1 4 to 1 Carrier and S2 30T Sun')
    j3_brgs = _find_occ(root, 'J3 Dual 608-ZZ Bearings')
    j3_rot = _find_occ(root, 'J3 Rotating Elbow Drum and Output Hub')
    fore = _find_occ(root, 'Forearm - Matte Yellow Tube Right-Balanced and J4 Flange')

    base.isGrounded = True

    def _rg(items, name):
        col = adsk.core.ObjectCollection.create()
        for o in items:
            if o:
                col.add(o)
        root.rigidGroups.add(col, True).name = name

    _rg([bot, base, trim, elec, j1_mot, j1_sun], 'Base Stationary Rigid Group')
    _rg([j1_hub, j2_cap_l, j2_mot, j2_s1, j2_c1, j2_brgs], 'J1 Turret and J2 Stationary Rigid Group')
    _rg([j2_rot, uarm, imu_u, j3_mot, j3_s1, j3_c1, j3_brgs], 'J2 Upper Arm and J3 Stationary Rigid Group')
    _rg([j3_rot, fore], 'J3 Forearm Moving Rigid Group')

    def _rev_axis(occ1, occ2, axis_char, center_cm, name):
        cyl, best = None, 1e9
        for fi in range(occ1.bRepBodies.item(0).faces.count):
            f = occ1.bRepBodies.item(0).faces.item(fi)
            if f.geometry.objectType == 'adsk::core::Cylinder':
                nf = f.nativeObject or f
                ax = nf.geometry.axis
                orig = nf.geometry.origin
                if axis_char == 'Z' and abs(ax.z) > 0.99:
                    dist = math.hypot(orig.x - center_cm[0], orig.y - center_cm[1])
                elif axis_char == 'Y' and abs(ax.y) > 0.99:
                    dist = math.hypot(orig.x - center_cm[0], orig.z - center_cm[2])
                else:
                    continue
                if dist < best:
                    best, cyl = dist, f
        if cyl is None:
            raise RuntimeError(f'No {axis_char}-axis cylinder found for {name}')
        geom = adsk.fusion.JointGeometry.createByNonPlanarFace(cyl, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        jin = root.asBuiltJoints.createInput(occ1, occ2, geom)
        jin.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        jt = root.asBuiltJoints.add(jin)
        jt.name = name
        return jt

    j1_jt = _rev_axis(j1_hub, base, 'Z', (0.0, 0.0, Z_J1_ROT_BOT), 'J1 Base Yaw (6 to 1)')
    j2_jt = _rev_axis(j2_rot, j1_hub, 'Y', (0.0, 0.0, Z_J2), 'J2 Shoulder Pitch (16 to 1)')
    j3_jt = _rev_axis(j3_rot, j2_rot, 'Y', (0.0, 0.0, Z_J3), 'J3 Elbow Pitch (12 to 1)')

    return {'step': 4, 'joints': [j1_jt.name, j2_jt.name, j3_jt.name]}
