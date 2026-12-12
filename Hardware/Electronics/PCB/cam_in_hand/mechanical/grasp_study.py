"""Position the rear-entry trial relative to the open gripper. FreeCAD, mm."""
from build_seat import ROOT, V, Part, app
from math import sin,cos,radians

def place(degrees, distance, export=False):
    a=radians(degrees)
    back=V(0,cos(a),sin(a))
    up=V(0,-sin(a),cos(a))
    target=V(0,-88,728)
    midpoint=target+back*distance
    parts=sorted((ROOT.parents[4]/'CAD/UR_Coaxial/parts/gripper').glob('gripper_*.step'))
    assert len(parts)==6
    grip=Part.makeCompound([Part.read(str(p)) for p in parts])
    trial=Part.read(str(ROOT/'Rear_entry_72x48_fit_only.step'))
    # +Z of STEP points out of the lens. Its Y axis is up.
    trial.translate(V(-36,12.3,-17.7934))
    trial.rotate(V(),V(1,0,0),90+degrees)
    trial.translate(midpoint)
    assert len(trial.Solids)==364
    for side in (-21,21):
        center=midpoint+V(side,0,0)
        assert any((s.BoundBox.Center-(center+back*.5)).Length<.002
                   for s in trial.Solids if abs(s.BoundBox.XLength-9)<.002)
    # Compare conservative whole-module bounds with the local gripper bounds.
    b=trial.BoundBox
    print(degrees,distance,'lens midpoint',midpoint,'board center',midpoint+back*17.0167-up*5.7,
          'module bounds',b,'open gripper Z gap',b.ZMin-grip.BoundBox.ZMax)
    assert b.ZMin>grip.BoundBox.ZMax
    if export:
        path=str(ROOT/'Grasp_200mm_45deg_study.step')
        combined=Part.makeCompound([grip,trial])
        combined.exportStep(path)
        check=Part.read(path)
        assert check.isValid() and len(check.Solids)==len(combined.Solids)
        print('reopened solids',len(check.Solids))
if __name__=='__main__':
    place(45,200,True)
    place(55,110)
