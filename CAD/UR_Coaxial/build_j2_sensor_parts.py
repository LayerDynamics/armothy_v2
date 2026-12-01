"""Build standalone Fusion 360 (.f3d + .step) 100% INTERNAL J2 Shoulder 96-slot optical encoder disk.

Zero external protrusions:
  - J2 rotating drum outer diameter: 90 mm (R = 45.0 mm)
  - J2 internal encoder chamber: ID = 83 mm (R = 41.5 mm), central hub OD = 31 mm (R = 15.5 mm), Y = 30.0..52.0 mm
  - J2 internal 96-slot encoder disk: OD = 54 mm (R = 27.0 mm), ID = 31.4 mm (R = 15.7 mm),
    slots R = 20.5..26.2 mm, Y = 40.2..41.8 mm (1.6 mm thick)
  - Dual H2010 optical interrupters (45 & 90.9375 deg = 12.25 pitches) & Ender 3 Pro home switch (180 deg)
    sit completely INSIDE the Dia 83 mm internal chamber (R < 40.5 mm, Y = 30.9..51.1 mm).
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
    _extrude_xz_annulus,
)

REPO = Path("/Users/ryanoboyle/armothy-v2")
OUT_DIR = REPO / "CAD" / "UR_Coaxial" / "parts" / "j2_shoulder"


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


def build_j2_encoder_disk_96slot(app) -> dict:
    """100% INTERNAL J2 replaceable 96-slot optical encoder disk (OD=54 mm, slots R=20.5..26.2 mm, Y=4.02..4.18 cm)."""
    doc, des, root = _new_doc(app)
    _extrude_xz_annulus(root, 0.0, Z_J2, 2.50, 1.57, 4.02, 4.18,
                        adsk.fusion.FeatureOperations.NewBodyFeatureOperation, None, "J2_internal_encoder_disk")
    b = root.bRepBodies.item(0)
    b.name = "j2_encoder_disk_96slot"

    pl, sgn = _xz_plane(root, 4.02)
    sk = root.sketches.add(pl)
    sk.isComputeDeferred = True
    lines = sk.sketchCurves.sketchLines
    r_in_s, r_out_s = 1.85, 2.42
    n_slots = 96
    step = 2.0 * math.pi / n_slots
    half_slot = step * 0.24
    for k in range(n_slots):
        a0 = k * step - half_slot
        a1 = k * step + half_slot
        p1 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a0), 4.02, Z_J2 + r_in_s * math.sin(a0)))
        p2 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a0), 4.02, Z_J2 + r_out_s * math.sin(a0)))
        p3 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_out_s * math.cos(a1), 4.02, Z_J2 + r_out_s * math.sin(a1)))
        p4 = sk.modelToSketchSpace(adsk.core.Point3D.create(r_in_s * math.cos(a1), 4.02, Z_J2 + r_in_s * math.sin(a1)))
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
    return _export_j2(doc, des, "j2_encoder_disk_96slot")


def build_j2_sensors_and_disk() -> list[dict]:
    app = adsk.core.Application.get()
    return [build_j2_encoder_disk_96slot(app)]
