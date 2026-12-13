"""OH3 D1 port sampling and lateral boundary controls. No channel signoff."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
import numpy as np
from channel import F, OMEGA, ZREF, incident_solution, port_solution, diagnostics
from transition_summary import load


def traces(path):
    with path.open() as file:
        next(file)
        corners = [tuple(map(int,re.search(r'\[(\d+),(\d+),(\d+)\]',next(file)).groups()))
                   for _ in range(2)]
    t,x = np.loadtxt(path,comments='%').T
    dt = t[1]-t[0]
    if dt<=0 or not np.isfinite(x).all() or not np.allclose(np.diff(t),dt,rtol=1e-3,atol=0):
        raise ValueError(f'invalid sampling {path}')
    return corners,t,x


def spectrum(t,x):
    return np.exp(-1j*np.outer(OMEGA,t))@x*(t[1]-t[0])


def edge_current(folder,port):
    (start,end),tu,u = traces(folder/f'port_ut{port}')
    corners,ti,current = traces(folder/f'port_it{port}')
    a,y,z = start
    b = end[0]
    if end[1:]!=(y,z) or a>=b:
        raise ValueError('expected horizontal voltage path')
    samples = []
    for j in range(a,b):
        bounds,t,x = traces(folder/f'tap_{port}_{j-a+1:03}')
        if bounds!=[(j,y-1,z-1),(j,y,z)]:
            raise ValueError('misplaced current contour')
        np.testing.assert_array_equal(ti,t)
        if corners==bounds:
            np.testing.assert_array_equal(current,x)
        samples.append(x)
    j = corners[0][0]
    if not a<=j<b or corners!=[(j,y-1,z-1),(j,y,z)]:
        raise ValueError('standard probe outside port')
    root = ET.parse(folder/'pair.xml')
    xx = np.fromstring(root.findtext('.//XLines'),sep=',')[a:b+1]
    weights = np.diff(xx)
    if len(weights)!=len(samples) or not np.isfinite(weights).all() or np.any(weights<=0):
        raise ValueError('bad port mesh')
    averaged = np.average(samples,axis=0,weights=weights)
    return spectrum(tu,u),spectrum(ti,current),spectrum(ti,averaged)


def check_geometry(base,trial,extra):
    a,b = [ET.parse(folder/'pair.xml') for folder in (base,trial)]
    if ET.tostring(a.find('FDTD'))!=ET.tostring(b.find('FDTD')):
        raise ValueError('changed solver or pulse')
    if b.find('FDTD/BoundaryCond').attrib!={
            axis+side:'PML_4' for axis in 'xyz' for side in ('min','max')}:
        raise ValueError('wrong wall')
    pulse = [np.loadtxt(folder/'et') for folder in (base,trial)]
    np.testing.assert_array_equal(*pulse)
    axes = {}
    for axis in 'XYZ':
        orig,wide = [np.fromstring(root.findtext('.//'+axis+'Lines'),sep=',') for root in (a,b)]
        padding = extra if axis!='Z' else 0
        step = orig[-1]-orig[-2]
        reach = orig[-1]+step*np.arange(1,padding+1)
        np.testing.assert_allclose(wide,np.r_[-reach[::-1],orig,reach],atol=1e-12,rtol=0)
        axes[axis] = orig
    def clipped(root):
        # Compare each metal row and dielectric box inside the original domain.
        props = root.find('.//Properties')
        for item in list(props):
            if item.get('Name','').startswith('tap_'):
                props.remove(item)
                continue
            for box in item.findall('Primitives/Box'):
                for point in box:
                    for axis in 'XY':
                        bound = axes[axis][-1]
                        value = float(point.get(axis))
                        point.set(axis,str(min(bound,max(-bound,value))))
                if any(box[0].get(k)==box[1].get(k) for k in 'XY') and item.tag=='Metal':
                    item.find('Primitives').remove(box)
        return ET.canonicalize(ET.tostring(props),strip_text=True)
    if clipped(a)!=clipped(b):
        raise ValueError('altered interior materials, conductors or ports')


def solve(root,reference,grid,extra):
    sha = hashlib.sha256(Path(__file__).with_name('Armothy_Overhead.kicad_pcb').read_bytes()).hexdigest()
    drives,values = [],[]
    for port in (1,2):
        name = f'CSI_D1_1_{grid}_0_{port}'
        path = root/f'e{extra}'/name
        ref = reference/name
        load(ref,sha,'CSI_D1_1',balanced=True)
        drives.append((path,load(path,sha,'CSI_D1_1',balanced=True,tap_extension=extra)))
        check_geometry(ref,path,extra)
        if not extra:
            for stem in ('port_ut1','port_ut2','port_it1','port_it2'):
                _,t,x = traces(path/stem)
                _,t0,x0 = traces(ref/stem)
                n = min(len(t),len(t0))
                np.testing.assert_array_equal(t[:n],t0[:n])
                np.testing.assert_allclose(x[:n],x0[:n],atol=1e-12,rtol=1e-6)
        values.append([edge_current(path,j) for j in (1,2)])
    u,center,distributed = np.asarray(values).transpose(2,3,1,0)
    solutions = {}
    for name,current in [('center',center),('distributed',distributed)]:
        s = incident_solution(u+ZREF*current,u-ZREF*current)
        if name=='center':
            np.testing.assert_allclose(s,port_solution(drives),rtol=1e-9,atol=1e-12)
        solutions[name] = s
    return solutions


def summarize(s):
    gains = np.linalg.svd(s,compute_uv=False)[:,0]**2
    if not np.isfinite(gains).all():
        raise ValueError('nonfinite response')
    return dict(**diagnostics(s),peak_mhz=float(F[gains.argmax()]/1e6),
                above_unity=int((gains>1).sum()),at_4ghz=float(gains[-1]))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('reference',type=Path)
    parser.add_argument('--grids',type=int,nargs='+',choices=(40,50),default=[50,40])
    args = parser.parse_args()
    reject = False
    for grid in args.grids:
        original = None
        for extra in (0,6):
            data = solve(args.root,args.reference,grid,extra)
            for mode,s in data.items():
                report = summarize(s)
                report.update(grid_um=grid,extra=extra,probe=mode,
                              tap_delta=float(abs(s-data['center']).max()))
                if original is not None:
                    report['wall_delta'] = float(abs(s-original[mode]).max())
                print(json.dumps(report,allow_nan=False),flush=True)
                reject |= report['above_unity']>0
            original = data
    if reject:
        raise SystemExit('REJECT nonpassive port controls')
