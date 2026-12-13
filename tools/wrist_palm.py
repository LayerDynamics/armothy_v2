"""FreeCAD solid study, millimetres in the canonical v22 J7 frame.
Usage with FreeCAD Python: wrist_palm.py populated_KiCad.step output_directory
"""
import FreeCAD as App
from pathlib import Path
import json
import math
import sys
import Part

V = App.Vector
dest = Path(sys.argv[2])
dest.mkdir(parents=True,exist_ok=True)
source = Path(__file__).resolve().parents[1]/'Control/ros2/armothy_bringup/meshes/fusion_fork_v22/manifest.json'
native = json.loads(source.read_text())['meshes']


def brick(x,y,z,w,d,h):
    return Part.makeBox(w,d,h,V(x-w/2,y-d/2,z-h/2))


def bore(x,y,z,r,d):
    return Part.makeCylinder(r,d,V(x,y,z),V(0,1,0))


def union(parts):
    return parts[0].multiFuse(parts[1:]).removeSplitter()


def carriage():
    # Upper rack runs to the right as the left finger closes. The lower rack
    # and finger are the 180-degree counterpart. Nominal 20-degree rack form.
    pitch = math.pi*1.25
    points = [(-27,14),(-27,9.1)]
    for i in range(-6,1):
        centre = (i+.5)*pitch
        for height,side in ((9.1,-1),(6.35,-1),(6.35,1),(9.1,1)):
            half = pitch/4+(height-7.5)*math.tan(math.radians(20))-.08
            points.append((centre+side*half,height))
    points.extend([(4,9.1),(4,14)])
    wire = Part.makePolygon([V(x,-57.7,z) for x,z in points+[points[0]]])
    rack = Part.Face(wire).extrude(V(0,8,0))
    finger = brick(-23.5,-129,0,7,54,16)
    for i in range(9):
        finger = finger.cut(brick(-20,-119-i*4,0,2.4,1.6,17))
    return union([rack,brick(-23.5,-53.7,25,7,8,26),
                  brick(-23.5,-80,35,7,60,6),brick(-23.5,-106,17,7,8,42),finger])


def frame(offset):
    # Open core for the existing motor, internal home switch and power leads.
    parts = [bore(0,-30.5,0,32,3).cut(brick(0,-29,0,26,6,48)),
             brick(0,-60.7,0,68,4,60)]
    for side in (-1,1):
        parts.append(brick(31.5*side,-46,0,5,34,58))
        for z in (-21.5,21.5):
            x = side*23.5
            parts.append(bore(x,-offset,z,3.75,offset-62))
    body = union(parts)
    for x in (-23.5,23.5):
        for z in (-21.5,21.5):
            body = body.cut(bore(x,-offset-1,z,2.15,offset-57))
    # Cable slots out the sides of the drive bay.
    for side in (-1,1):
        body = body.cut(brick(side*32,-41,0,10,10,16))
    return body


def placed_board(offset):
    b = Part.read(sys.argv[1])
    b.translate(V(-128,106,0))
    b.rotate(V(),V(1,0,0),90)
    b.translate(V(0,-offset,0))
    return b


def generate(offset):
    pcb = placed_board(offset)
    housing = frame(offset)
    left = carriage()
    right = left.copy()
    right.rotate(V(),V(0,1,0),180)
    components = dict(palm=housing,left=left,right=right)
    report = dict(board_solids=len(pcb.Solids),offset_mm=offset,
                  pcb_bounds=str(pcb.BoundBox),axial_clearance_mm={})
    for r in native:
        for part in ('Gripper_24BYJ48','Gripper_12T_Pinion','Gripper_Ender3'):
            if part in r['occurrence']:
                gaps = report['axial_clearance_mm']
                gaps[part] = min(gaps.get(part,1000),r['bounds_mm'][0][1]-15.5-pcb.BoundBox.YMax)
    report['board_frame_intersection_mm3'] = housing.common(pcb).Volume
    for name,part in components.items():
        if not part.isValid() or len(part.Solids)!=1:
            raise ValueError((name,part.isValid(),len(part.Solids)))
        part.exportStl(str(dest/f'{offset}_{name}.stl'))
    # Separate swept boxes for each rigid feature. Bounds enclose all intermediate translations.
    report['sweep'] = {}
    for zone,box in dict(racks=brick(0,-53.7,0,54,8,28),
                         rear_legs=brick(0,-53.7,0,54,8,76),
                         upper=brick(0,-80,35,54,60,6),lower=brick(0,-80,-35,54,60,6),
                         front=brick(0,-106,0,54,8,76),pads=brick(0,-129,0,54,54,16)).items():
        report['sweep'][zone] = box.distToShape(pcb)[0]
    assembly = Part.makeCompound([pcb,*components.values()])
    assembly.exportStep(str(dest/f'wrist_{offset}.step'))
    check = Part.read(str(dest/f'wrist_{offset}.step'))
    report['reopened_solids'] = len(check.Solids)
    report['volume_mm3'] = {k:v.Volume for k,v in components.items()}
    print(report,flush=True)
    return report


results = [generate(i) for i in (76,84)]
(dest/'fit.json').write_text(json.dumps(results,indent=2))

