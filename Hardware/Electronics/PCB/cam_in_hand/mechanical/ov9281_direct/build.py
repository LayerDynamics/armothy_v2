"""FreeCAD CLI generator. Local origin between optical axes, +Y toward H1/H2.
Run with FreeCAD's Python and its lib directory on PYTHONPATH.
STEP contains the common carrier only. Thread callouts are in README.md.
"""

import FreeCAD as App
import Part
from pathlib import Path as FilePath
import math
import sys

V = App.Vector
AXES = (-21.0, 21.0)
HOLES = (-31.7, 31.7)
TARGET = FilePath(__file__).resolve().parent / "OV9281_stereo_carrier.step"


def cyl(x, y, radius, low, high):
    return Part.makeCylinder(radius, high - low, V(x, y, low))


def bridge(x, y, u, v, width, z, h):
    sh = Part.makeBox(math.hypot(u - x, v - y), width, h, V(0, -width / 2, 0))
    sh.rotate(V(), V(0, 0, 1), math.degrees(math.atan2(v - y, u - x)))
    sh.translate(V(x, y, z))
    return sh


def carrier():
    # All lower web edges start 3.4 mm above board.
    parts = [bridge(-21, 2, 21, 2, 7, 3.4, 3.2)]
    for x, u in zip(AXES, HOLES):
        parts += [
            cyl(x, 0, 8, 3.4, 9.6),
            cyl(x, 0, 5, 0.35, 4.0),
            bridge(u, 7.3, x, 0, 6.6, 3.4, 3.2),
            cyl(u, 7.3, 3.5, 0, 6.6),
        ]
    sh = parts[0]
    for piece in parts[1:]:
        sh = sh.fuse(piece).removeSplitter()
    for x in AXES:
        # Through light well, rear relief, minor diameter and entry chamfer.
        sh = sh.cut(cyl(x, 0, 4.05, -1, 12))
        sh = sh.cut(cyl(x, 0, 6.1, 3.8, 4.6))
        sh = sh.cut(cyl(x, 0, 5.75, 4.2, 12))
        sh = sh.cut(Part.makeCone(5.75, 6.25, 0.5, V(x, 0, 9.1)))
    sh = sh.cut(cyl(HOLES[0], 7.3, 2.12, -1, 8))
    x = HOLES[1]
    a, b, c, d = [
        V(x + dx, 7.3 + dy, -1)
        for dx, dy in [(-0.30, -2.12), (0.30, -2.12), (0.30, 2.12), (-0.30, 2.12)]
    ]
    wire = Part.Wire(
        [
            Part.makeLine(a, b),
            Part.Arc(b, V(x + 2.42, 7.3, -1), c).toShape(),
            Part.makeLine(c, d),
            Part.Arc(d, V(x - 2.42, 7.3, -1), a).toShape(),
        ]
    )
    slot = Part.Face(wire).extrude(V(0, 0, 9))
    sh = sh.cut(slot).removeSplitter()
    assert sh.isValid() and len(sh.Solids) == 1
    return sh.Solids[0]


def check(sh):
    assert sh.isValid() and len(sh.Solids) == 1
    bb = sh.BoundBox
    assert bb.XMin >= -36 and bb.XMax <= 36 and bb.YMax < 12.3 and bb.YMin > -23.7
    assert abs(bb.ZMin) < 1e-5
    print("carrier", bb, sh.Volume, "mm^3")
    land = [
        f.Surface
        for f in sh.Faces
        if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 5.75) < 1e-6
    ]
    centers = sorted({(round(s.Center.x, 6), round(s.Center.y, 6)) for s in land})
    assert centers == [(x, 0) for x in AXES] and all(
        abs(s.Axis.z) > 0.9999999 for s in land
    )
    print("parallel thread axes", centers, "pitch", math.dist(*centers), "mm")
    for x, u in zip(AXES, HOLES):
        # Check stepped bore, package at max body dimensions, shoulder and tool access.
        csp = Part.makeBox(
            5.267, 4.493, 0.800, V(x - 0.2475 - 5.267 / 2, 0.036 - 4.493 / 2, 0)
        )
        assert sh.distToShape(csp)[0] > 0.30
        for tool in (
            cyl(x, 0, 4.049, 0, 10),
            cyl(x, 0, 5.749, 3.801, 10),
            cyl(u, 7.3, 2.10, -1, 7),
            cyl(u, 7.3, 4, 6.601, 12),
        ):
            assert sh.common(tool).Volume < 1e-6
        print("axis", x, "CSP gap mm", sh.distToShape(csp)[0])


if __name__ == "__main__":
    out = FilePath(sys.argv[1])
    print("FreeCAD", App.Version()[:3])
    model = carrier()
    check(model)
    model.exportStep(str(out / TARGET.name))
    reopened = Part.read(str(out / TARGET.name))
    check(reopened)
    assert abs(model.Volume - reopened.Volume) < 1e-4
    TARGET.write_bytes((out / TARGET.name).read_bytes())
