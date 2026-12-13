"""Check the re-exported populated board with KiCad's absolute STEP origin."""
from camera_support import Part, V, disc, check, FP, sys, save, box, join
def check_model(path,idx):
    hand=idx==0
    z=1.595 if hand else 1.5534
    centers=[(128,103)] if hand else [(115,92.3),(157,92.3)]
    pcb=Part.read(str(path/f"{idx}-registered.step"))
    parts=pcb.Solids
    print("population",len(parts),pcb.BoundBox)
    assert len(parts)==(308 if hand else 342)
    seats=[s for s in parts if abs(s.BoundBox.ZMax-z-8.14)<1e-4 and s.Volume>200]
    assert len(seats)==len(centers),len(seats)
    for frame in seats:
        check([frame],[s for s in parts if s is not frame])
    substrate=max(parts,key=lambda s:s.Volume)
    holes=[f.Surface.Center for f in substrate.Faces if type(f.Surface)==Part.Cylinder and abs(f.Surface.Radius-2.15)<1e-5]
    assert len(holes)==4
    for h in sorted(holes,key=lambda p:-p.y)[:2]:
        check([disc(h.x,-h.y,-.1,2.14,14)],parts)
        assert min(s.distToShape(Part.Vertex(V(h.x,h.y,z+4)))[0] for s in seats)<2.151
    for x,y in centers:
        def find(dx,dy,dz):
            a=[s for s in parts if s.isInside(V(x+dx,-y-dy,z+dz),1e-6,False)]
            assert len(a)==1,(x,dx,dy,dz,len(a))
            return a[0]
        back=find(0,0,6.8)
        lens=find(0,0,18.4)
        frame=find(0,0,6)
        assert frame in seats
        for obj in (back,lens):
            assert abs(obj.BoundBox.Center.x-x)<1e-5 and abs(obj.BoundBox.Center.y+y)<1e-5
        assert abs(frame.distToShape(back)[0])<1e-6
        for obj in [find(0,0,6.6),find(0,8,2),find(0,8,7.06),find(0,16.49,4.06),back]:
            check([obj],[s for s in parts if obj is not s])
        print("seated",x,y,z+6.74,"lens front",lens.BoundBox.ZMax)
    if hand:
        can=find(0,22,5)
        fold=find(0,16.49,4.06)
        gap=can.distToShape(fold)[0]
        assert gap>.79,gap
        print("thermal gap",gap)
        check([box(128,88.3,z+4.64,6.1,12.83,24),disc(128,125,z+11.5,4.65,20)],seats)
    return parts

def assembled(path,idx):
    parts=check_model(path,idx)
    if idx==1:
        # The shared tie spans both unbolted inner ears. Pilot ends stop above PCB.
        z=1.5534+6.74
        xs=(125.7,146.3)
        tie=join([box(136,85,z,20.6,6.8,3.2)]+[disc(x,85,z,3.4,3.2) for x in xs]+[disc(x,85,z-5.5,2.05,6) for x in xs])
        bonds=[disc(x,85,z-5.5,2.15,5.5).cut(disc(x,85,z-6,2.05,7)) for x in xs]
        for s in [tie,*bonds]:
            check([s],parts)
            parts.append(s)
        save([tie],path/"overhead-tie.step")
        print("tie volume",tie.Volume)
    full=save(parts,path/("Overhead-registered.step" if idx else "Hand-H22-registered.step"))
    print("reopened",len(full.Solids))

if __name__=="__main__":
    assembled(FP(sys.argv[1]),int(sys.argv[2]))
