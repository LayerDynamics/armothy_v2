"""Summarize complex openEMS spectra, including numerical error indicators."""
from pathlib import Path
import hashlib
import sys
import json
import re
import numpy as np

def required_runs():
    return {f"{site}_{grid}_{stitch}_{port}"
            for port in (1,2)
            for site in ("CSI_CK_0","CSI_CK_1","CSI_D0_0","CSI_D0_1","CSI_D1_0","CSI_D1_1")
            for grid in ([40,45,50] if site == "CSI_D1_1" else [40,50])
            for stitch in ([0,1] if site in ("CSI_D1_1","CSI_CK_1","CSI_D0_1") else [0])}


def load(path, sha, site, *, side='PML_4', balanced=False, tap_extension=None):
    log = (path/'solver.log').read_text().lower()
    output = (path/'out.log').read_text()
    if 'PORT TEST' in output:
        raise ValueError('diagnostic port geometry is incompatible with channel extraction')
    if side not in ('PML_4','MUR') or ('DIAGNOSTIC balanced pulse' in output.splitlines()) != balanced:
        raise ValueError('unexpected boundary or excitation')
    if not output.startswith(f'{sha} {site} pitch '):
        raise ValueError('board hash or via site mismatch')
    _,grid,stitch,port = path.name.rsplit('_',3)
    controls = [s for s in output.splitlines() if s.startswith(
        ('DIAGNOSTIC lateral extension', 'DIAGNOSTIC distributed taps'))]
    if tap_extension is None:
        if controls:
            raise ValueError('instrumented run cannot enter channel extraction')
    elif not balanced or tap_extension not in (0,6) or controls != [
            f'DIAGNOSTIC lateral extension {tap_extension} cells per wall',
            f'DIAGNOSTIC distributed taps {1600//int(grid)}']:
        raise ValueError('incorrect lateral extension or tap count')
    expected = f'cell-centered side={side} mesh_um={grid} stitch={stitch} port={port} dk=4.5'
    label = f'OH3 ground lands 0.400 mm all six layers, native fill, variant={stitch}'
    if label not in output.splitlines():
        raise ValueError('incorrect ground geometry model or trial variant')
    if expected not in output.splitlines():
        raise ValueError('unexpected model, mesh, port, ground trial or material')
    if 'time for ' not in log or 'iterations with' not in log:
        raise ValueError('missing solver completion')
    energies = [line for line in log.splitlines() if 'energy:' in line]
    end = re.search(r'[(](-[0-9.]+)db[)]',energies[-1]) if energies else None
    if not end or float(end[1]) > -50:
        raise ValueError('energy did not decay to -50 dB')
    for line in (log+'\n'+output).splitlines():
        if any(word in line.lower() for word in ('warning','error:', 'unstable')):
            raise ValueError(line)
    if 'GHz S11_dB S21_dB sum_power' not in output:
        raise ValueError('missing spectra summary')
    f,a,b,c,d = np.loadtxt(path/'waves.txt').T
    np.testing.assert_allclose(f, np.arange(1,401)*1.e7)
    s = np.array([a+1j*b,c+1j*d])
    if not np.isfinite(s).all() or np.max(np.sum(abs(s)**2,axis=0))>=1.01:
        raise ValueError(f'invalid wave data {path}')
    return s

if __name__ == '__main__':
    root = Path(sys.argv[1])
    base = json.loads((root/'oh3.json').read_text())
    trial = json.loads((root/'stitched.json').read_text())
    sha = base['sha']
    if (base['stitch'],trial['stitch'],trial['sha']) != (0,1,sha):
        sys.exit('REJECT inconsistent control and trial identities')
    q = [156.5,96.014]
    added = ['via','/GND',.2,'*',q,q,.2,'']
    if added in base['geom'] or sorted(base['geom']+[added])!=sorted(trial['geom']):
        sys.exit('REJECT trial must add only the specified ground via')
    for key in ('/CSI_CK_1','/CSI_D0_1','/CSI_D1_1'):
        a,b = base['patches'][key],trial['patches'][key]
        if any(a[k]!=b[k] for k in ('center','radius','pitch')):
            sys.exit('REJECT mismatched geometry sampling')
        for layer in ('In1','In2','In4'):
            for patch in (a,b):
                rows = patch[layer]
                if len(rows)!=601 or any(len(row)!=601 or set(row)-set('01') for row in rows):
                    sys.exit('REJECT invalid ground mask')
            count = sum(x!=y for r,t in zip(a[layer],b[layer]) for x,y in zip(r,t))
            print(key,layer,'changed ground samples',count)
    print('Input board',sha)
    board = Path(__file__).resolve().with_name('Armothy_Overhead.kicad_pcb')
    if hashlib.sha256(board.read_bytes()).hexdigest() != sha:
        sys.exit('REJECT stale geometry for active OH3. Re-extract and rerun.')
    data = {}
    missing = required_runs() - {p.name for p in root.glob('CSI_*') if p.is_dir()}
    failed = len(missing)
    for name in sorted(missing):
        print('MISSING',name)
    print('site grid_um stitch port S11_dB_500MHz 1GHz 2GHz 4GHz max_power')
    for path in sorted(Path(sys.argv[1]).glob('CSI_*')):
        site,grid,stitch,port = path.name.rsplit('_',3)
        try:
            s = data[site,grid,stitch,port] = load(path,sha,site)
        except (ValueError, OSError, AssertionError) as exc:
            print('REJECT',path.name,str(exc))
            failed += 1
            continue
        print(site,grid,stitch,port,*np.round(20*np.log10(abs(s[0,[49,99,199,399]])),2),
              round(np.max(np.sum(abs(s)**2,axis=0)),6))
    print('Max complex delta, 10 MHz to 4 GHz, reflection and transmission')
    for (site,grid,stitch,port),s in data.items():
        for label,index in [('40um',(site,'40',stitch,port)),('45um',(site,'45',stitch,port)),('stitch',(site,grid,'1',port)),
                            ('reverse',(site,grid,stitch,'2'))]:
            if label.endswith('um') and grid != '50':
                continue
            if index in data and data[index] is not s:
                print(site,grid,stitch,port,label,*np.round(np.max(abs(s-data[index]),axis=1),6))
    for stitch in ('0','1'):
        keys = [('CSI_D1_1',grid,stitch,'1') for grid in ('50','45','40')]
        if all(key in data for key in keys):
            coarse,mid,fine = [data[key] for key in keys]
            print('D1 camera stitch',stitch,'S11 and S21 changes 50->45 and 45->40',
                  np.round(np.max(abs(coarse-mid),axis=1),6),
                  np.round(np.max(abs(mid-fine),axis=1),6))
    # Compare the effect of the edit on each matched grid. Common mesh errors
    # can cancel in this difference even when absolute S11 is not converged.
    for site in ('CSI_CK_1','CSI_D0_1','CSI_D1_1'):
        previous = None
        for grid in ('50','45','40'):
            a,b = (data.get((site,grid,stitch,'1')) for stitch in ('0','1'))
            if a is None or b is None:
                continue
            delta = b-a
            ratio = 20*np.log10(abs(b[0])/abs(a[0]))
            print('Paired',site,grid,'S11 dB trial minus original at 0.5,1,2,4 GHz',
                  np.round(ratio[[49,99,199,399]],5))
            if previous is not None:
                print('Change in paired complex effect',site,previous[0],grid,
                      np.round(np.max(abs(delta-previous[1]),axis=1),7))
            previous = grid,delta
    if data:
        powers = [np.max(np.sum(abs(s)**2,axis=0)) for s in data.values()]
        print('Numerical power excess above unity in',sum(p>1 for p in powers),
              'cases, peak normalized power',round(float(max(powers)),7))
    print('Directional solver checks passed',len(data),'rejected',failed)
    print('Engineering hold. Run channel.py for mandatory bidirectional passivity checks.')
    sys.exit(int(bool(failed) or not data))
