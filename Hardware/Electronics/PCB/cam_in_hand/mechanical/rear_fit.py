"""72 x 48 placement trial only. Coordinates retain A4 optical and bolt datum."""
from build_seat import ROOT,Part,V,block,PCB_FACE,BASE,FLOOR,MOUNTS,FilePath
from itertools import combinations
import os
from hashlib import sha256

models=FilePath(os.getenv('KICAD10_3DMODEL_DIR','/Applications/KiCad/KiCad.app/Contents/SharedSupport/3dmodels'))/'Connector_JST.3dshapes'
source=ROOT/'A5_seat_on_A4_study.step'
if sha256(source.read_bytes()).hexdigest()!='24eb6ca9fc6c10ba61e66a8a26f745ea0c5897b7c068770a455fe3163117c07c':
    raise RuntimeError('Re-identify the inherited solids before rebuilding')
old=Part.read(str(source)).Solids
assert len(old)==385 and abs(old[383].BoundBox.XLength-72)<.01
board=block(0,72,-6,42,0,PCB_FACE)
board=board.makeFillet(2,[e for e in board.Edges if abs(e.Length-PCB_FACE)<.001])
for x in MOUNTS:
    for y in [5,31]:
        board=board.cut(Part.makeCylinder(2.15,4,V(x,-y,-1)))
# U30 MLX90640 BAB, actual A5 KiCad plated holes 277–280.
for x in (34.8826,37.1174):
    for y in (15.3023,20.6977):
        board=board.cut(Part.makeCylinder(.45,4,V(x,-y,-1)))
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
# Index ownership applies only to the exact input hash above.
# Replace old ToF package (22 solids) and two old harness receptacles.
inherited={i:q for i,q in enumerate(old[:383]) if i not in {*range(215,237),252,253}}
assert len(inherited)==359
# Mechanical reservations, NOT a new netlist or a declaration of L9 support BOM.
moves={1:('R22',1.6,0),2:('R43',1.6,0),214:('R42',1.6,0),
       241:('R23',1.6,0),242:('C42',-.95,0),324:('R41',1.6,0),
       212:('R44',-.6,0),343:('C41',0,.7)}
for i,(ref,dx,dy) in moves.items():
    q=inherited[i]
    q.translate(V(dx,-dy,0))
    print(ref,q.BoundBox.Center)
    assert q.distToShape(tof)[0]>.50

def clear(left,right,name):
    if left.BoundBox.intersect(right.BoundBox):
        volume=left.common(right).Volume
        if volume>1e-5:
            raise RuntimeError(f'{name} intersects by {volume} mm³')

for name,p in parts.items():
    assert p.isValid()
    for i,q in inherited.items():
        clear(p,q,(name,i))
for (n,p),(m,q) in combinations(parts.items(),2):
    clear(p,q,(n,m))
for i in moves:
    for j,q in inherited.items():
        if i!=j:
            clear(inherited[i],q,(i,j))
features=list(parts.values())+list(inherited.values())
target=str(ROOT/'Rear_entry_72x48_fit_only.step')
Part.makeCompound(features).exportStep(target)
saved=Part.read(target)
assert saved.isValid() and len(saved.Solids)==sum(len(p.Solids) for p in features)
for i in range(326,330):
    lead=saved.Solids[len(parts)+list(inherited).index(i)]
    assert lead.BoundBox.ZMin < -4 and lead.BoundBox.ZMax > PCB_FACE
    clear(saved.Solids[0],lead,('reimport lead',i))
    assert abs(lead.distToShape(saved.Solids[0])[0]-.225)<.001
print('Reopened',len(saved.Solids),'solids including four U30 leads')
