"""Compare D1 lateral boundaries with the same excitation and native geometry."""
import argparse
from pathlib import Path
import hashlib
import xml.etree.ElementTree as ET
import numpy as np
from channel import port_solution, diagnostics, F
from transition_summary import load


def verify(control, trial, side):
    base = ET.parse(control/'pair.xml')
    actual = ET.parse(trial/'pair.xml')
    for root,wall in ((base,'PML_4'),(actual,side)):
        expected = dict(xmin=wall,xmax=wall,ymin=wall,ymax=wall,zmin='PML_4',zmax='PML_4')
        if root.find('FDTD/BoundaryCond').attrib != expected:
            raise ValueError('wrong lateral or vertical termination')
    if ET.tostring(base.find('ContinuousStructure'))!=ET.tostring(actual.find('ContinuousStructure')):
        raise ValueError('model geometry changed')
    if actual.find('FDTD/Excitation').get('Type')!='10':
        raise ValueError('missing custom pulse')
    for field in ('endCriteria','NumberOfTimesteps','TimeStepFactor'):
        if base.find('FDTD').get(field)!=actual.find('FDTD').get(field):
            raise ValueError('solver settings changed')
    t,x = np.loadtxt(trial/'et').T
    if (not np.isfinite(t).all() or t[0]!=0 or (np.diff(t)<=0).any()
            or t[-1]<4.2e-10 or len(t)!=int(actual.find('FDTD').get('NumberOfTimesteps'))):
        raise ValueError('invalid excitation times')
    np.testing.assert_allclose(t,np.arange(len(t))*t[1],rtol=2e-5,atol=0)
    expected = np.exp(-.5*((t-1.6e-10)/2e-11)**2)-np.exp(-.5*((t-2.6e-10)/2e-11)**2)
    np.testing.assert_allclose(x,expected,atol=3e-5,rtol=0)
    if abs(x.sum())>1e-6*abs(x).sum():
        raise ValueError('pulse imbalance')


def compare(base,pml,mur,grid):
    sha = hashlib.sha256(Path(__file__).with_name('Armothy_Overhead.kicad_pcb').read_bytes()).hexdigest()
    cases = {}
    rejected = False
    for root,side,balanced in ((base,'PML_4',False),(pml,'PML_4',True),(mur,'MUR',True)):
        drives = []
        for port in (1,2):
            folder = root/f'CSI_D1_1_{grid}_0_{port}'
            try:
                v = load(folder,sha,'CSI_D1_1',side=side,balanced=balanced)
                if balanced:
                    verify(base/folder.name,folder,side)
                drives.append((folder,v))
            except (ValueError,OSError,AssertionError,ET.ParseError) as e:
                print('REJECT',folder,e)
                rejected = True
        if len(drives)!=2:
            continue
        s = port_solution(drives)
        cases[side,balanced] = s
        gain = np.linalg.svd(s,compute_uv=False)[:,0]**2
        print(grid,side,'balanced',balanced,diagnostics(s),'peak_MHz',float(F[gain.argmax()]/1e6),
              'gain_4GHz',float(gain[-1]),'gain_1GHz',float(gain[99]),
              'above_unity',int((gain>1).sum()))
        rejected |= bool(np.max(gain)>1)
    for label,k1,k2 in (('pulse',('PML_4',False),('PML_4',True)),
                        ('wall',('PML_4',True),('MUR',True))):
        if k1 in cases and k2 in cases:
            delta = abs(cases[k1]-cases[k2]).max(axis=(1,2))
            print(grid,label,'max_complex_delta',float(delta.max()),'at_MHz',float(F[delta.argmax()]/1e6),
                  'delta_4GHz',float(delta[-1]))
    return rejected


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    for name in ('base','pml','mur'):
        parser.add_argument(name,type=Path)
    args = parser.parse_args()
    if any([compare(args.base,args.pml,args.mur,g) for g in (50,40)]):
        raise SystemExit('REJECT incomplete or nonpassive D1 controls')
