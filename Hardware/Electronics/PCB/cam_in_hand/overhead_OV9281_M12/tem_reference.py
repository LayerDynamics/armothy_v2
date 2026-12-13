"""Compare the OH3 port extraction to a lossless parallel-plate TEM solution."""
from pathlib import Path
import sys
import re
import numpy as np
from scipy.constants import c, mu_0
from channel import OMEGA, F, ZREF, matrix, waves, line, port_solution, diagnostics

PER_MM = .001*np.sqrt(4.5)/c
Z = .6*mu_0*c/np.sqrt(4.5)


def reference(holdout=False,h=0.):
    """Continuum when h=0. Nonzero h in mm tests a staggered-grid hypothesis."""
    width,length,extension = (.8,4.,.5) if holdout else (1.,6.,.3)
    # One half-cell inside each magnetic wall and a full cell of
    # displacement current excluded by each port current contour.
    z = Z/(width-h)
    phase = OMEGA*PER_MM
    b = 1j*ZREF/z*(np.tan(phase*(extension-h/2))-phase*h)
    stub = matrix(1,0,b,1)
    return waves(stub@line([z],[length*PER_MM*1e12])@stub)


def measure(root,grid,holdout=False):
    label = 'TEM-holdout' if holdout else 'TEM'
    drives = []
    for num in (1,2):
        path = root/f'{grid}_{num}'
        log = (path/'solver.log').read_text().lower()
        output = (path/'out.log').read_text()
        energy = re.findall(r'\((-[0-9.]+)db\)',log)
        if ('iterations with' not in log or not energy or float(energy[-1])>-90
                or any(w in log+output.lower() for w in ('warning','error:','unstable'))
                or output.strip()!=f'{label} {grid} {num} complete'):
            raise ValueError(f'Invalid solve {path}')
        f,a,b,x,y = np.loadtxt(path/'waves.txt').T
        np.testing.assert_array_equal(f,F)
        drives.append((path,np.array([a+1j*b,x+1j*y])))
    s = port_solution(drives)
    return dict(grid=grid,peak_complex_error=float(np.max(abs(s-reference(holdout)))),
                grid_hypothesis_error=float(np.max(abs(s-reference(holdout,grid/1000)))),
                **diagnostics(s))


if __name__=='__main__':
    failures = []
    for holdout in (False,True):
        root = Path(sys.argv[1])
        if holdout:
            root /= 'holdout'
        print('Analytic ohms and delay ps',Z/(.8 if holdout else 1),PER_MM*(4 if holdout else 6)*1e12)
        results = []
        for grid in (50,25,12.5):
            results.append(measure(root,grid,holdout))
            print(results[-1],flush=True)
        if any(r['max_power_gain']>1+1e-10 for r in results):
            failures.append(f'{root} apparent gain in lossless reference')
        if not all(a['peak_complex_error']>b['peak_complex_error'] for a,b in zip(results,results[1:])):
            failures.append(f'{root} nondecreasing reference error')
    if failures:
        sys.exit('REJECT '+' / '.join(failures))
    print('Reference trend only. Does not qualify via launches.')
