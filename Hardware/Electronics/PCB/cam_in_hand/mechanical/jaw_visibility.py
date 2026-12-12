"""Conditional target visibility against the six local gripper STEP parts only.

Run with FreeCAD Python. Local mm, parallel nominal lens axes. Point test only.
Writes CSV to stdout. Never moves a native document or the robot.
"""
import sys
from math import radians, sin, cos
from build_seat import ROOT, Part, V

def run(distance=200):
    import csv
    folder=ROOT.parents[4]/'CAD/UR_Coaxial/parts/gripper'
    solids={p.stem:Part.read(str(p)) for p in sorted(folder.glob('gripper_*.step'))}
    jaws=[solids.pop('gripper_rack_and_jaw_'+s) for s in ('left','right')]
    assert len(solids)==4 and all(p.isValid() for p in [*solids.values(),*jaws])
    face=solids['gripper_front_faceplate'].BoundBox
    assert abs(face.YMin+47.2)<.001 and abs(face.Center.z-728)<.001
    assert all(abs(j.BoundBox.YMin+96)<.001 for j in jaws)
    # Local datum follows center of pinion. The MuJoCo TCP lies 88 mm forward.
    center=V(0,0,face.Center.z)
    tcp=center+V(0,-88,0)
    offsets={'left':(-21,0,0),'right':(21,0,0),'tx':(0,12.866,16.24-4.64),
             'rx':(0,5.7,16.24-4.64),'heat':(0,-5.7,16.24-11.4966)}
    w=csv.writer(sys.stdout)
    w.writerow(['pitch_deg','opening_mm','channel','x','y','z','static_block','jaw_block'])
    def blocks(p,line):
        return p.BoundBox.intersect(line.BoundBox) and p.common(line).Length>1e-5
    for degrees in range(0,81,5) if distance==200 else (35,40,45,50,55,60):
        a=radians(degrees)
        back=V(0,cos(a),sin(a))
        up=V(0,-sin(a),cos(a))
        for channel,(x,h,d) in offsets.items():
            eye=tcp+back*(distance+d)+V(x,0,0)+up*h
            line=Part.makeLine(eye,tcp)
            fixed=' '.join(k for k,p in solids.items() if blocks(p,line))
            for width in range(41):
                blocked=[]
                for sign,jaw,name in zip((1,-1),jaws,('left','right')):
                    ray=line.copy()
                    ray.translate(V(-sign*(40-width)/2,0,0))
                    if blocks(jaw,ray):
                        blocked.append(name)
                w.writerow([degrees,width,channel,round(eye.x,3),round(eye.y,3),
                            round(eye.z,3),fixed,' '.join(blocked)])

if __name__=='__main__':
    run(float(sys.argv[1]) if len(sys.argv)>1 else 200)
