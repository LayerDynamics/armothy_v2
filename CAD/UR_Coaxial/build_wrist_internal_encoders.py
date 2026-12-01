"""Build standalone 100% INTERNAL 96-slot optical encoder disks for J4, J5, and J6 wrist drums.

Zero external protrusions:
  - J4 (Dia 68 mm, R_in=31.6 mm): internal OD 30 mm 96-slot disk (Y = 4.37..4.53 cm, Z = Z_J4)
  - J5 (Dia 66 mm, R_in=31.0 mm): internal OD 30 mm 96-slot disk (Z = 68.42..68.58 cm, Y = Y_J5)
  - J6 (Dia 64 mm, R_in=30.6 mm): internal OD 28 mm 96-slot disk (Y = 7.32..7.48 cm, Z = Z_J6)
"""
from __future__ import annotations

import math
from pathlib import Path
import adsk.core
import adsk.fusion

from build_base_j1_parts import (
    _new_doc,
    _xy_plane,
    _xz_plane,
    _extrude_xy_annulus,
    _extrude_xz_annulus,
)
from build_j4_j5_j6_parts import Z_J4, Y_J5, _export_w

Z_J6_INT = 72.80


def _cut_xz_96_slots(root, b, cz: float, y0: float, thick: float, r_in_s: float, r_out_s: float):
    pl, sgn = _xz_plane(root, y0)
    sk = root.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    n_slots = 96
    step = 2.0 * math.pi / n_slots
    half_slot = step * 0.24
    for k in range(n_slots):
        a0 = k * step - half_slot
        a1 = k * step + half_slot
        p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a0), y0, cz + r_in_s * math.sin(a0)))
        p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a0), y0, cz + r_out_s * math.sin(a0)))
        p3 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a1), y0, cz + r_out_s * math.sin(a1)))
        p4 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a1), y0, cz + r_in_s * math.sin(a1)))
        lines.addByTwoPoints(p1, p2)
        lines.addByTwoPoints(p2, p3)
        lines.addByTwoPoints(p3, p4)
        lines.addByTwoPoints(p4, p1)
    sk.isComputeDeferred = False
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        profs.add(sk.profiles.item(i))
    ein = root.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal(thick * sgn))
    ein.participantBodies = [b]
    root.features.extrudeFeatures.add(ein).name = "Cut_96_optical_slots"


def _cut_xy_96_slots(root, b, cy: float, z0: float, thick: float, r_in_s: float, r_out_s: float):
    pl, sgn = _xy_plane(root, z0)
    sk = root.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    n_slots = 96
    step = 2.0 * math.pi / n_slots
    half_slot = step * 0.24
    for k in range(n_slots):
        a0 = k * step - half_slot
        a1 = k * step + half_slot
        p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a0), cy + r_in_s * math.sin(a0), z0))
        p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a0), cy + r_out_s * math.sin(a0), z0))
        p3 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a1), cy + r_out_s * math.sin(a1), z0))
        p4 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a1), cy + r_in_s * math.sin(a1), z0))
        lines.addByTwoPoints(p1, p2)
        lines.addByTwoPoints(p2, p3)
        lines.addByTwoPoints(p3, p4)
        lines.addByTwoPoints(p4, p1)
    sk.isComputeDeferred = False
    profs = adsk.core.ObjectCollection.create()
    for i in range(sk.profiles.count):
        profs.add(sk.profiles.item(i))
    ein = root.features.extrudeFeatures.createInput(profs, adsk.fusion.FeatureOperations.CutFeatureOperation)
    ein.setDistanceExtent(False, adsk.core.ValueInput.createByReal(thick * sgn))
    ein.participantBodies = [b]
    root.features.extrudeFeatures.add(ein).name = "Cut_96_optical_slots"


def build_j4_encoder_disk_96slot(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J4, 1.50, 0.57, 4.37, 4.53,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J4_internal_encoder_disk")
    b = root.bRepBodies.item(0)
    b.name = "j4_encoder_disk_96slot"
    _cut_xz_96_slots(root, b, Z_J4, 4.37, 0.16, 1.00, 1.44)
    return _export_w(doc, des, "j4_encoder_disk_96slot")


def build_j5_encoder_disk_96slot(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xy_annulus(root, 0.0, Y_J5, 1.50, 0.57, 68.42, 68.58,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J5_internal_encoder_disk")
    b = root.bRepBodies.item(0)
    b.name = "j5_encoder_disk_96slot"
    _cut_xy_96_slots(root, b, Y_J5, 68.42, 0.16, 1.00, 1.44)
    return _export_w(doc, des, "j5_encoder_disk_96slot")


def build_j6_encoder_disk_96slot(app) -> dict:
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J6_INT, 1.40, 0.52, 7.32, 7.48,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J6_internal_encoder_disk")
    b = root.bRepBodies.item(0)
    b.name = "j6_encoder_disk_96slot"
    _cut_xz_96_slots(root, b, Z_J6_INT, 7.32, 0.16, 0.95, 1.34)
    return _export_w(doc, des, "j6_encoder_disk_96slot")


def build_all_wrist_encoders() -> list[dict]:
    app = adsk.core.Application.get()
    return [
        build_j4_encoder_disk_96slot(app),
        build_j5_encoder_disk_96slot(app),
        build_j6_encoder_disk_96slot(app),
    ]
