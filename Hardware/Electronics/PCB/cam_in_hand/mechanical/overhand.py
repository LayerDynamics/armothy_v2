"""Rigid post-J7 carrier fit trial. No attachment to moving jaws. FreeCAD mm."""
from build_seat import ROOT,Part,V
from math import radians,cos,sin,hypot
PITCH=90
D=200
A=radians(PITCH)
BACK=V(0,cos(A),sin(A))
UP=V(0,-sin(A),cos(A))
MID=V(0,-88,0)+BACK*D
def mounted(s):
    p=s.copy()
    p.rotate(V(),V(1,0,0),90+PITCH)
    p.translate(MID)
    return p
def box(x,y,z,w,d,h):
    return Part.makeBox(w,d,h,V(x,y,z))
def web(x,a,b,w=6):
    v=b-a
    u=V(0,-v.z,v.y)
    u.normalize()
    u.multiply(w/2)
    vertices=[V(x,r.y,r.z) for r in (a-u,b-u,b+u,a+u,a-u)]
    return Part.Face(Part.makePolygon(vertices)).extrude(V(4,0,0))
def make():
    # tool origin at gripper center in X and Z, tool flange Y=0
    path=ROOT.parents[4]/'CAD/UR_Coaxial/parts/gripper'
    parts={s.stem:Part.read(str(s)) for s in sorted(path.glob('gripper_*.step'))}
    assert len(parts)==6
    for s in parts.values():s.translate(V(0,0,-728))
    panel=parts['gripper_front_faceplate']
    holes=[f.Surface.Center for f in panel.Faces if isinstance(f.Surface,Part.Cylinder)
           and abs(f.Surface.Radius-2.2)<1e-5 and f.Surface.Center.z>0]
    assert len(holes)==2 and all(abs(c.y+47.2)<.001 for c in holes)
    trial=Part.read(str(ROOT/'Rear_entry_72x48_fit_only.step'))
    trial.translate(V(-36,12.3,-17.7934))
    unit=mounted(trial)
    foot=box(-43,-54.2,17.6,86,7,10.9)
    for c in holes:
        foot=foot.cut(Part.makeCylinder(2.2,10,c+V(0,1,0),V(0,-1,0)))
    pieces=[foot]
    for sign in (-1,1):
        x=31.7*sign
        rail=box(-43 if sign<0 else 28,-23,-31.7934,15,35,4)
        anchors=[]
        for y in (7.3,-18.7):
            origin=V(x,y,-17.7934)
            boss=Part.makeCylinder(4.25,11,origin,V(0,0,-1))
            pilot=Part.makeCylinder(2.775,8.5,origin+V(0,0,.1),V(0,0,-1))
            rail=rail.fuse(boss.cut(pilot))
            anchors.append(MID+UP*y+BACK*29.8)
        pieces.append(mounted(rail))
        x=-43 if sign<0 else 39
        a=V(0,-51,22)
        b=V(0,-75,49)
        c=V(0,-50,49)
        left,right=anchors
        lmid=(left+b)*.5
        rmid=(right+c)*.5
        for p,q in [(a,b),(a,c),(b,c),(b,left),(c,right),(b,rmid),(rmid,lmid),(lmid,right)]:
            pieces.append(web(x,p,q,5))
    # Rear cross tie leaves connector mouths and the central board underside accessible.
    pieces.append(mounted(box(-41,5,-31.7934,82,6,4)))
    bracket=pieces[0].fuse(pieces[1:]).removeSplitter()
    assert bracket.isValid() and len(bracket.Solids)==1, len(bracket.Solids)
    bracket=bracket.Solids[0]
    print('support',bracket.BoundBox,'cm3',bracket.Volume/1000,'center',bracket.CenterOfMass,flush=True)
    for name,part in parts.items():
        if 'jaw' in name:
            direction=1 if 'left' in name else -1
            # Continuous sweep enclosed by bounding box of both endpoints.
            bb=part.BoundBox
            swept=box(bb.XMin+min(0,20*direction),bb.YMin,bb.ZMin,
                      bb.XLength+20,bb.YLength,bb.ZLength)
            gap=bracket.distToShape(swept)[0]
            print(name,'conservative gap',gap)
            assert gap>0
        else:
            assert bracket.common(part).Volume<1e-5,name
    for i,s in enumerate(unit.Solids):
        if s.BoundBox.intersect(bracket.BoundBox):
            v=bracket.common(s).Volume
            assert v<1e-5,(i,v,s.BoundBox)
    complete=Part.makeCompound([*parts.values(),bracket,unit])
    for name,obj in [('Overhand_support_trial',bracket),('Overhand_200mm_trial',complete)]:
        file=str(ROOT/(name+'.step'))
        obj.exportStep(file)
        saved=Part.read(file)
        assert saved.isValid() and len(saved.Solids)==len(obj.Solids)
        print(name,len(saved.Solids),saved.BoundBox)
if __name__=='__main__':
    make()
