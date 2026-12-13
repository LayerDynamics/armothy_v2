"""FreeCAD 26.3. Make registration candidates in an external directory.
Inputs 0.step / 1.step are bare populated Konnect exports with original camera models.
This program writes STEP only. Preserve the exported PCB origin.
"""
from pathlib import Path as FP
import sys
import FreeCAD as App
import Part
import math

V=App.Vector
ROOT=FP(__file__).resolve().parents[1]
def box(x,y,z,w,d,h):
    return Part.makeBox(w,d,h,V(x-w/2,-y-d/2,z))
def disc(x,y,z,r,h):
    return Part.makeCylinder(r,h,V(x,-y,z))
def move(obj,x,y,z):
    a=obj.copy()
    a.translate(V(x,-y,z))
    return a
def join(items):
    s=items[0].multiFuse(items[1:]).removeSplitter()
    assert s.isValid() and len(s.Solids)==1,(len(s.Solids),s.BoundBox)
    return s.Solids[0]

def camera(original):
    # Reuse the actual project-local connector and rigid head envelopes.
    # Replace only the two straight neck sections and cylindrical half-turn.
    sh=[]
    r=3.
    yb=(28.4-math.pi*r-8)/2
    for s in original.Solids:
        b=s.BoundBox
        if b.YMax < -2.59 or (b.YMax<4.01 and b.ZMin>3.9):
            continue
        sh.append(move(s,0,0,3) if b.YMin>=3-1e-6 and b.ZMin>3.7 else s)
    assert len(sh)==len(original.Solids)-3,len(sh)
    def tube(radius):
        return Part.makeCylinder(radius,8,V(-4,-yb,4.06),V(1,0,0))
    sh += [box(0,(yb-4)/2,7,8,yb+4,.12),
           box(0,(yb+2.6)/2,1,8,yb-2.6,.12),
           tube(r+.06).cut(tube(r-.06)).common(box(0,yb+2,0,10,4,8))]
    return sh

def beam(x,y,u,v,z,width,height):
    l=math.hypot(u-x,v-y)
    s=box(l/2,0,z,l,width,height)
    s.rotate(V(),V(0,0,1),math.degrees(math.atan2(y-v,u-x)))
    return move(s,x,y,0)

def fixture(hand):
    # Local frame uses DF30 center and positive y toward the fold.
    dx,dy=(23.5,-26.5) if hand else (10.7,-15.3)
    foot=3.5
    floor=6.74
    low=4.54
    pieces=[box(0,-8.5,low,13,11,2.2)]
    for side in (-1,1):
        x=side*dx
        pieces += [disc(x,dy,0,foot,floor),
                   beam(x,dy,side*5,-10,low,5,2.2),
                   box(side*5.65,-2.25,low,1.7,7.5,2.2)]
    # Tail support. Cushion lands only on the connector stiffener.
    pieces += [box(0,0,2.32,11,3,3)]
    # Two X abutments and one Y abutment. Other edges clear the maximum case.
    pieces += [box(-4.75,y,6.5,1.5,1.6,1.64) for y in (-10.45,-5.55)]
    pieces += [box(0,-12.8,6.5,3,1.6,1.64)]
    frame=join(pieces)
    for x in (-dx,dx):
        frame=frame.cut(disc(x,dy,-1,2.15,10))
    # Rigid datum plane, recessed adhesive island and cushion in installed state.
    frame=frame.cut(box(0,-8,6.54,5,5,.6)).removeSplitter()
    return [frame,box(0,-8,6.54,5,5,.2),box(0,0,1.32,6,2.5,1.)]

def check(left,right):
    for a in left:
        for b in right:
            if a.BoundBox.intersect(b.BoundBox):
                volume=a.common(b).Volume
                if volume>1e-5:raise ValueError((a.BoundBox,b.BoundBox,volume))

def save(items,path):
    m=Part.makeCompound(items)
    assert m.isValid()
    m.exportStep(str(path))
    s=Part.read(str(path))
    assert s.isValid() and len(s.Solids)==len(m.Solids)
    return s

def build(folder,index):
    hand=index==0
    stem='hand_H2_2' if hand else 'overhead'
    original=Part.read(str(folder/(stem+'-original.step')))
    cam=camera(original)
    frame=fixture(hand)
    pieces=cam+frame
    for i,a in enumerate(pieces):
        check([a],pieces[i+1:])
    save(frame[:1],folder/(stem+'-seat.step'))
    save(pieces,folder/(stem+'-model.step'))
    print('validated local model',stem,len(pieces),frame[0].Volume,flush=True)

if __name__=='__main__':
    build(FP(sys.argv[1]),int(sys.argv[2]))
