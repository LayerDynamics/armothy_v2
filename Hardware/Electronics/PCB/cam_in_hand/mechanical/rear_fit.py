"""72 x 48 placement trial only. Coordinates retain A4 optical and bolt datum."""
from build_seat import ROOT,Part,V,block,PCB_FACE,BASE,FLOOR,MOUNTS,FilePath
from itertools import combinations
import os

models=FilePath(os.getenv('KICAD10_3DMODEL_DIR','/Applications/KiCad/KiCad.app/Contents/SharedSupport/3dmodels'))/'Connector_JST.3dshapes'
old=Part.read(str(ROOT/'A5_seat_on_A4_study.step')).Solids
assert len(old)==385 and abs(old[383].BoundBox.XLength-72)<.01
board=block(0,72,-6,42,0,PCB_FACE)
board=board.makeFillet(2,[e for e in board.Edges if abs(e.Length-PCB_FACE)<.001])
for x in MOUNTS:
    for y in [5,31]:
        board=board.cut(Part.makeCylinder(2.15,4,V(x,-y,-1)))
# Carry the registration bridge above the package. Preserve old seat landings.
seat=old[384].cut(block(25,47,-4,0.1,BASE-1,FLOOR+1))
seat=seat.fuse(block(20,52,-6,-4.8,BASE,FLOOR))
for x in (22,50):
    seat=seat.fuse(block(x-2,x+2,-5.5,-3,BASE,FLOOR))
seat=seat.removeSplitter()
assert len(seat.Solids)==1

def rear(name,x,y):
    p=Part.read(str(models/(name+'.step')))
    p.rotate(V(),V(0,1,0),180)
    p.translate(V(x,-y,-.05))
    return p

usb=rear('JST_SH_SM05B-SRSS-TB_1x05-1MP_P1.00mm_Horizontal',48,39.4)
power=rear('JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal',14,39.5)
cy=6.6-4.216
tof=block(32.95,39.05,cy-6.415,cy+6.415,PCB_FACE,PCB_FACE+4.64)
# Surface recesses show optical centers only, not window dimensions.
for y in (6.6,6.6-7.166):
    tof=tof.cut(Part.makeCylinder(.5,.3,V(36,-y,PCB_FACE+4.54)))
parts=dict(board=board,seat=seat,usb=usb,power=power,tof=tof)
for name,p in parts.items():
    print(name,p.BoundBox)
    assert p.isValid()
    for i,q in enumerate(old[:383]):
        if 215<=i<=236 or i in (252,253) or name=='board' or not p.BoundBox.intersect(q.BoundBox):continue
        if p.common(q).Volume>1e-5:print('old interference',name,i,q.BoundBox)
for (n,p),(m,q) in combinations(parts.items(),2):
    if p.BoundBox.intersect(q.BoundBox):
        print(n,m,p.common(q).Volume)
        assert p.common(q).Volume<1e-5
features=list(parts.values())+[old[i] for i in [*range(4,12),*range(60,66),*range(254,262),*range(310,316),*range(330,343)]]
target=str(ROOT/'Rear_entry_72x48_fit_only.step')
Part.makeCompound(features).exportStep(target)
saved=Part.read(target)
assert saved.isValid() and len(saved.Solids)==sum(len(p.Solids) for p in features)
print('Reopened',len(saved.Solids),'solids')
