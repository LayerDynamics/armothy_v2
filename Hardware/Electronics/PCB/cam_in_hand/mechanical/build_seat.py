"""A5 mechanical study on the frozen A4 assembly. Coordinates in mm."""
from hashlib import sha256
from math import tan, radians
from pathlib import Path as FilePath
import FreeCAD as app
import Part

ROOT = FilePath(__file__).resolve().parent
BOARD = ROOT.parent / "A4" / "Armothy_A4_assembly.step"
FINGERPRINT = "7dc5e6a1092bb49767f054d83fe0803b649a5e15c0ed90978269cf6dc71f55be"
V = app.Vector
EYES = (15., 57.)
MOUNTS = (4.3, 67.7)
PCB_FACE = 1.5534
BASE, FLOOR, TOP = 3.6534, 5.2934, 7.2934
POCKET, NECK = 8.5, 6.5
AXIS = 12.3


def block(left, right, front, back, low, high):
    """XY positive to the right and down on the PCB. STEP uses inverted Y."""
    return Part.makeBox(right-left, back-front, high-low, V(left, -back, low))


def seat():
    # Drop the bridge behind the top edge to leave both active apertures clear.
    bridge = block(22, 50, -3.5, 0, BASE, FLOOR)
    for x, mount in zip(EYES, MOUNTS):
        web = 22 if x < 36 else 50
        boss = Part.makeCylinder(3.8, TOP-PCB_FACE, V(mount, -5, PCB_FACE))
        arm = block(min(mount,x), max(x,mount), 1.6, 8.4, BASE, TOP)
        tab = block(web-2.2, web+2.2, -3.5, 6.5, BASE, FLOOR)
        rim = block(x-6, x+6, 1.6, 17.9, BASE, TOP)
        body = boss.fuse(arm).fuse(rim).fuse(tab)
        s = POCKET/2
        body = body.cut(block(x-s,x+s,AXIS-s,19,FLOOR,TOP+1))
        body = body.cut(Part.makeCylinder(2.15,10,V(mount,-5,0)))
        # Bond wells leave a stiffener datum on all four sides.
        body = body.cut(block(x-2.5,x+2.5,AXIS-2.5,AXIS+2.5,FLOOR-.2,FLOOR+.05))
        bridge = bridge.fuse(body)
    return bridge.removeSplitter().Solids[0] if len(bridge.Solids)==1 else None


def check_contact(fixture, solids):
    hits = []
    for index, part in enumerate(solids):
        if fixture.BoundBox.intersect(part.BoundBox):
            v = fixture.common(part).Volume
            if v > 1e-5:
                hits.append((index, v, str(part.BoundBox)))
    print("Seat intersections >1e-5 mm³", hits)
    assert not hits


def study():
    assert sha256(BOARD.read_bytes()).hexdigest() == FINGERPRINT
    solids = Part.read(str(BOARD)).Solids
    print("FreeCAD", app.Version()[:3], "input", FINGERPRINT, len(solids))
    assert len(solids)==384
    fixture = seat()
    assert fixture and fixture.isValid()
    check_contact(fixture, solids)
    name = ROOT / "A5_seat.step"
    fixture.exportStep(str(name))
    opened = Part.read(str(name))
    assert len(opened.Solids)==1 and opened.isValid()
    assert abs(opened.Volume-fixture.Volume)<1e-4
    check_contact(opened, solids)
    print("Seat reopened", opened.Volume, "mm³", opened.BoundBox)
    for x in MOUNTS:
        bore = Part.makeCylinder(2.149, 12, V(x,-5,-2))
        assert opened.common(bore).Volume < 1e-5
        assert all(part.common(bore).Volume < 1e-5 for part in solids
                   if part.BoundBox.intersect(bore.BoundBox))
    # Check nominal square stiffener support and XYZ datums before trimming tails.
    for x, first in zip(EYES,(6,256)):
        plate = solids[first]
        assert abs(plate.BoundBox.Center.x-x)<1e-5
        assert abs(plate.BoundBox.Center.y+AXIS)<1e-5
        assert abs(plate.BoundBox.ZMin-FLOOR)<1e-5
        assert abs(plate.common(opened).Volume)<1e-5
        assert plate.distToShape(opened)[0]<1e-5
        for i in range(first+1,first+4):
            old = solids[i]
            assert abs(old.BoundBox.XLength-8)<1e-5
            cut = old.common(block(x-NECK/2, x+NECK/2, 0, 36, 0, 20))
            assert len(cut.Solids)==1 and abs(cut.BoundBox.XLength-NECK)<1e-5
            solids[i] = cut.Solids[0]
    # ST DS13754 Rev 13 Fig 24. PCB Y is the long package dimension.
    # The sensitivity case deliberately expands BOTH pyramids beyond the drawing.
    for y, offset in ((2.6,.630),(6.6,.450)):
        for case in ("drawing","expanded"):
            def section(z):
                if case == "drawing":
                    h = z-3.0534+offset
                    rx, ry = h*tan(radians(61/2)), h*tan(radians(55.5/2))
                else:
                    rx = ry = .5+(z-3.0534)*tan(radians(35))
                return Part.makePolygon([V(36+i*rx,-y+j*ry,z) for i,j in
                                         ((1,1),(1,-1),(-1,-1),(-1,1),(1,1))])
            keepout = Part.makeLoft([section(3.0534),section(18)],True,True)
            assert keepout.isValid()
            print(case,y,"seat separation mm",keepout.distToShape(opened)[0])
            assert keepout.common(opened).Volume < 1e-5
            # U40 has a marking ending at z=3.0614. Exclude its own solids.
            near=[(p.distToShape(keepout)[0],i) for i,p in enumerate(solids)
                  if p.BoundBox.ZMax>3.07]
            hits=[i for d,i in near if d<1e-6 and solids[i].common(keepout).Volume>1e-5]
            print("Neighbor intersections", hits,"nearest (mm, index)",min(near))
            if case=="drawing":
                assert not hits
    assert opened.BoundBox.ZMax < 12.84  # Below thermal and both lens faces.
    target = ROOT / "A5_seat_on_A4_study.step"
    Part.makeCompound(solids+[opened]).exportStep(str(target))
    saved = Part.read(str(target))
    assert saved.isValid() and len(saved.Solids)==385
    check_contact(saved.Solids[-1],saved.Solids[:-1])
    for x, first in zip(EYES,(6,256)):
        assert abs(saved.Solids[first].BoundBox.Center.x-x)<1e-5
        assert all(abs(p.BoundBox.XLength-NECK)<1e-5
                   for p in saved.Solids[first+1:first+4])
    print("Study reopened",len(saved.Solids),"solids, baseline mm",EYES[1]-EYES[0],
          "flex width mm", NECK)


if __name__ == "__main__":
    study()
