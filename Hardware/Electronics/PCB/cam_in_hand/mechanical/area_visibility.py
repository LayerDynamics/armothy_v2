"""Geometric visibility of a 20 mm square in tool XY, sampled every 2 mm.
FreeCAD Python with VTK. No optical FOV, aperture or depth confidence model.
"""
from build_seat import ROOT, Part
from math import sin,cos,radians
import xml.etree.ElementTree as ET
import csv,sys
import numpy as np
from vtkmodules.vtkCommonCore import vtkPoints,reference
from vtkmodules.vtkCommonDataModel import vtkPolyData,vtkCellArray,vtkStaticCellLocator,vtkGenericCell
from vtkmodules.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray

def locator(tri):
    a=np.concatenate(tri)
    pts=vtkPoints()
    pts.SetData(numpy_to_vtk(a.reshape(-1,3).astype(float),deep=True))
    cells=vtkCellArray()
    cells.SetData(3,numpy_to_vtkIdTypeArray(np.arange(3*len(a),dtype=np.int64),deep=True))
    m=vtkPolyData()
    m.SetPoints(pts)
    m.SetPolys(cells)
    tree=vtkStaticCellLocator()
    tree.SetDataSet(m)
    tree.BuildLocator()
    args=(1e-7,reference(0.),[0.]*3,[0.]*3,reference(0),reference(0),vtkGenericCell())
    def hit(o,t):
        return bool(tree.IntersectWithLine(o,t,*args))
    return hit

def models():
    root=ROOT.parents[4]
    groups=[[],[],[]]
    for p in (root/'CAD/UR_Coaxial/parts/gripper').glob('gripper_*.step'):
        pts,faces=Part.read(str(p)).tessellate(.025)
        idx=1 if 'jaw_left' in p.name else 2 if 'jaw_right' in p.name else 0
        groups[idx].append(np.array([list(v) for v in pts])[faces]-[0,0,728])
    assert list(map(len,groups))==[4,1,1]
    yield 'STEP',list(map(locator,groups))
    support=Part.read(str(ROOT/'Overhand_support_trial.step'))
    pts,faces=support.tessellate(.025)
    groups[0].append(np.array([list(v) for v in pts])[faces])
    yield 'STEP_support',list(map(locator,groups))
    path=root/'Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml'
    xml=ET.parse(path)
    tool=xml.find('.//body[@name="j7_tool"]')
    assert tool.find('site[@name="tcp_site"]').get('pos')=='0 -0.088 0'
    assert xml.find('.//joint[@joint1="grip_left"]').get('polycoef')=='0 1 0 0 0'
    groups=[[],[],[]]
    for idx,b in enumerate([tool,tool.find('body[@name="gripper_jaw_left"]'),tool.find('body[@name="gripper_jaw_right"]')]):
        if idx:
            assert b.get('pos')=='0 0 0' and b.find('joint').get('range')=='0 0.020'
            assert b.find('joint').get('axis')==('1 0 0' if idx==1 else '-1 0 0')
        for g in b.findall('geom[@group="1"]'):
            assert not set(g.attrib)&{'pos','quat','euler','axisangle'}
            mesh=xml.find('.//mesh[@name="%s"]'%g.get('mesh'))
            assert mesh.get('scale')=='0.001 0.001 0.001'
            file=path.parent/mesh.get('file')
            tri=np.fromfile(file,dtype='<3f4,(3,3)<f4,<u2',offset=84)['f1']
            assert 84+len(tri)*50==file.stat().st_size
            groups[idx].append(tri)
    assert list(map(len,groups))==[20,1,1]
    yield 'MJCF_visual',list(map(locator,groups))

def run():
    w=csv.writer(sys.stdout,lineterminator='\n')
    w.writerow(['model','distance','pitch','opening','stereo','all5','center5','sample_count'])
    targets=[(x,-88+y,0) for x in range(-10,11,2) for y in range(-10,11,2)]
    for name,(fixed,left,right) in models():
        for d,a in [(200,35),(200,40),(200,45),(200,55),(200,60),(200,65),(200,70),(200,90),(110,55),(110,65),(110,70)]:
            if name=="STEP_support" and (d,a)!=(200,90):continue
            s,c=sin(radians(a)),cos(radians(a))
            eyes=[(x,-88+(d+z)*c-h*s,(d+z)*s+h*c) for x,h,z in
                  [(-21,0,0),(21,0,0),(0,12.866,11.6),(0,5.7,11.6),(0,-5.7,4.7434)]]
            rays=[[(o,t) for o in eyes if not fixed(o,t)] for t in targets]
            for width in range(41):
                shift=(40-width)/2
                def free(o,t):
                    x,y,z=o
                    u,v,h=t
                    return not (left((x-shift,y,z),(u-shift,v,h)) or right((x+shift,y,z),(u+shift,v,h)))
                clear=[[o for o,t in rr if free(o,t)] for rr in rays]
                w.writerow([name,d,a,width,sum(k[:2]==eyes[:2] for k in clear),
                            sum(len(k)==5 for k in clear),int(len(clear[60])==5),len(targets)])
if __name__=='__main__':
    run()
