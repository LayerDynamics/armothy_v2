"""OH3 differential two-port screening only. Use a fresh external output folder."""
from pathlib import Path
import hashlib
import json
import sys
from functools import lru_cache
import numpy as np
from channel_sections import route
from transition_summary import load

F = np.arange(1,401)*1e7
OMEGA = 2*np.pi*F
ZREF = 100.


def matrix(a,b,c,d):
    return np.stack(np.broadcast_arrays(a,b,c,d),axis=-1).reshape(-1,2,2)


def chain(s):
    # ABCD with B normalized by Zref and C multiplied by Zref.
    a,b,c,d = s[:,0,0],s[:,0,1],s[:,1,0],s[:,1,1]
    if np.min(abs(c))<1e-8:
        raise ValueError('Near-zero forward transmission')
    return matrix((1+a)*(1-d)+b*c,(1+a)*(1+d)-b*c,
                  (1-a)*(1-d)-b*c,(1-a)*(1+d)+b*c)/(2*c[:,None,None])


def waves(m):
    a,b,c,d = m[:,0,0],m[:,0,1],m[:,1,0],m[:,1,1]
    s = matrix(a+b-c-d,2*(a*d-b*c),2,-a+b-c+d)/(a+b+c+d)[:,None,None]
    if not np.isfinite(s).all():
        raise ValueError('Invalid two-port')
    return s


def line(z,t):
    m = np.eye(2)
    for impedance,ps in zip(z,t,strict=True):
        phase = OMEGA*ps*1e-12
        a,b = np.cos(phase),1j*np.sin(phase)
        r = impedance/ZREF
        m = m@matrix(a,r*b,b/r,a)
    return m


def shunt(pf):
    return matrix(1,0,1j*OMEGA*pf*1e-12*ZREF,1)


def incident_solution(a,b):
    # Columns correspond to the two independent excitations. A small
    # incoming wave at the secondary port is measurable in the raw data.
    if not np.isfinite(a).all() or not np.isfinite(b).all() or np.max(np.linalg.cond(a))>1e6:
        raise ValueError('Invalid or ill-conditioned excitation')
    return b@np.linalg.inv(a)


def port_solution(drives):
    """Use both raw drives and check against the independently exported spectra."""
    columns = []
    for drive,(path,reference) in enumerate(drives):
        def dft(stem):
            t,x = np.loadtxt(path/stem,comments='%').T
            dt = t[1]-t[0]
            if dt<=0 or not np.allclose(np.diff(t),dt,rtol=1e-3,atol=0):
                raise ValueError('Nonuniform sampling')
            return np.exp(-1j*np.outer(OMEGA,t))@x*dt
        u,i = [np.column_stack([dft(f'port_{kind}t{n}') for n in (1,2)])
               for kind in ('u','i')]
        a,b = u+ZREF*i,u-ZREF*i
        np.testing.assert_allclose((b/a[:,drive,None])[:,::1-2*drive].T,reference,
                                   atol=1e-7,rtol=1e-6)
        columns.append((a,b))
    return incident_solution(*(np.stack(x,axis=2) for x in zip(*columns)))


@lru_cache(None)
def via(root,sha,lane,end,grid,trial):
    site = f'CSI_{lane}_{end}'
    base = f'{site}_{grid}_{trial if end else 0}'
    drives = []
    for drive in (0,1):
        path = root/f'{base}_{drive+1}'
        reference = load(path,sha,site)
        drives.append((path,reference))
    s = port_solution(drives)
    # Camera goes F to In3. Processor goes In3 to F.
    return chain(s if end else s[:,::-1,::-1])


def diagnostics(s):
    return dict(reciprocity=float(np.max(abs(s[:,1,0]-s[:,0,1]))),
                max_power_gain=float(np.max(np.linalg.svd(s,compute_uv=False))**2))


def db(s):
    return 20*np.log10(np.maximum(abs(s),1e-15))


def calculate(root,out):
    board = Path(__file__).with_name('Armothy_Overhead.kicad_pcb')
    sha = hashlib.sha256(board.read_bytes()).hexdigest()
    data = json.loads((root/'routes.json').read_text())
    if sha!=data['sha'] or sha!='a185e4dbf86205be7a4f3a384e80c68065fd39eb34621167183bd6d59b51aa36':
        raise ValueError('Stale path or stack')
    for trial,name in enumerate(('oh3','stitched')):
        study = json.loads((root/(name+'.json')).read_text())
        if study['sha']!=sha or study['stitch']!=trial:
            raise ValueError('Incorrect geometry')
        for lane in ('D0','CK','D1'):
            for end in ([1] if trial else [0,1]):
                for sign in 'PN':
                    xyz = data['routes'][lane+'_'+sign]
                    point = xyz[0][-1][1] if end else xyz[2][0][0]
                    if not any(v[1]=='/CSI_'+lane+'_'+sign and v[4]==point for v in study['geom']):
                        raise ValueError('Launch position mismatch')
    out.mkdir(exist_ok=False)
    results = dict(sha=sha,runs=[],transitions=[])
    for lane in ('CK','D0','D1'):
        inputs = [[data['routes'][lane+'_'+s][i] for s in 'PN'] for i in range(3)]
        for g in ([40,45,50] if lane=='D1' else [40,50]):
            for end in ([1] if g==45 else [0,1]):
                for trial in range(end+1):
                    m = via(root,sha,lane,end,g,trial)
                    results['transitions'].append(dict(lane=lane,end=end,grid=g,trial=trial,**diagnostics(waves(m))))
        for h,pitch,cover in ((4,.025,0),(4,.0125,0),(2,.0125,0),(2,.0125,10),(2,.0125,20)):
            pieces = [route(r,i==1,pitch,h,0 if i==1 else cover) for i,r in enumerate(inputs)]
            lines = [line(z,t) for z,t,_ in pieces]
            for g in (40,50):
                for trial in (0,1):
                    a,b = [via(root,sha,lane,end,g,trial) for end in (1,0)]
                    pcb = lines[0]@a@lines[1]@b@lines[2]
                    for pf in (0.,.5,1.):
                        # Identical differential shunts at each end, ideal matched ports.
                        s = waves(shunt(pf)@pcb@shunt(pf))
                        key = f'{lane}_{h}_{pitch}_{cover}_{g}_{trial}_{pf}'
                        np.save(out/(key+'.npy'),s,allow_pickle=False)
                        results['runs'].append(dict(key=key,lane=lane,h=h,pitch=pitch,cover=cover,grid=g,
                            trial=trial,pf=pf,trace_skew_ps=sum(p[2] for p in pieces),
                            trace_mean_ps=sum(float(t.sum()) for _,t,_ in pieces),
                            z_ranges=[[float(z.min()),float(z.max())] for z,_,_ in pieces],
                            s11_db=db(s[:,0,0])[[49,99,199,399]].tolist(),
                            s21_db=db(s[:,1,0])[[49,99,199,399]].tolist(),
                            worst_s11_db=float(max(db(s[:,0,0]))),**diagnostics(s)))
        print(lane,'complete',flush=True)
    failed = sum(r['max_power_gain']>1+1e-10 for k in ('transitions','runs') for r in results[k])
    results.update(passivity_failures=failed,qualification='HOLD')
    (out/'report.json').write_text(json.dumps(results,indent=2,allow_nan=False))
    if failed:
        raise SystemExit(f'REJECT nonpassive results in {failed} networks. Diagnostic output only.')
    print('Engineering hold. Actual source, receiver and package loads remain unqualified.')


if __name__=='__main__':
    calculate(Path(sys.argv[1]),Path(sys.argv[2]))
