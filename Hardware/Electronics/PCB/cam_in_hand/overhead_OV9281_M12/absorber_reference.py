"""Check uniform TEM reflection at a boundary using independent voltage taps."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET
import numpy as np

F = np.arange(1,401)*1e7
BETA = 2*np.pi*F*np.sqrt(4.5)*.001/299792458  # radians per mm


def separate(v):
    v = np.asarray(v)
    if v.shape!=(3,len(F)) or not np.isfinite(v).all():
        raise ValueError('expected three finite spectra')
    # Relative to z=6 mm. With exp(+jwt), the forward phase increases
    # toward the source. Neither tap is used as a lumped current probe.
    a,b = np.exp(5j*BETA),np.exp(1j*BETA)
    det = a*b.conj()-a.conj()*b
    forward = (v[0]*b.conj()-v[2]*a.conj())/det
    reverse = (a*v[2]-b*v[0])/det
    if not np.isfinite(forward).all() or np.min(abs(forward))<1e-5*np.max(abs(v)) or not np.any(forward):
        raise ValueError('unresolved forward wave')
    check = forward*np.exp(3j*BETA)+reverse*np.exp(-3j*BETA)
    return reverse/forward,abs((check-v[1])/forward)


def validate_boundary(root,bc):
    expected = dict(xmin='PEC',xmax='PEC',ymin='PMC',ymax='PMC',zmin='PMC',zmax=bc)
    actual = dict(root.find('FDTD/BoundaryCond').attrib)
    if bc=='CUBIC_8':
        expected.update(zmax='PML_8',PML_Grading='-2*log(1e-4)*pow(D/W,3)/(Z*W)')
    if bc=='MUR':
        speed = float(actual.pop('MUR_PhaseVelocity','nan'))
        if not np.isclose(speed,299792458/np.sqrt(4.5),rtol=1e-10):
            raise ValueError('incorrect dielectric velocity')
    if actual!=expected or float(root.find('.//Material/Property').get('Epsilon'))!=4.5:
        raise ValueError('boundary or material mismatch')


def measure(folder,label='TEM'):
    step,bc = folder.name.split('_',1)
    validate_boundary(ET.parse(folder/'control.xml'),bc)
    log = (folder/'solver.log').read_text().lower()
    out = (folder/'out.log').read_text().strip()
    decay = re.findall(r'\((-[0-9.]+)db\)',log)
    if (not decay or float(decay[-1])>-120 or 'iterations with' not in log
            or out!=f'{label} boundary {bc} {step} complete'
            or any(s in log for s in ('warning','unstable','error:'))):
        raise ValueError('inspect solver decay, warnings and completion')
    waves = []
    times = None
    for z in (1,3,5):
        path = folder/f'voltage{z}'
        t,v = np.loadtxt(path,comments='%').T
        if (len(t)<2 or not np.isfinite(v).all() or not np.isfinite(t).all()
                or t[0]!=0 or not np.all(np.diff(t)>0)):
            raise ValueError('invalid voltage file')
        if times is not None and not np.array_equal(times,t):
            raise ValueError('inconsistent tap timestamps')
        times = t
        dt = np.mean(np.diff(t))
        np.testing.assert_allclose(np.diff(t),dt,rtol=.001,atol=0)
        waves.append(np.concatenate([np.sum(np.exp(-2j*np.pi*np.outer(f,t))*v,axis=1)
                                     for f in np.array_split(F,25)])*dt)
    reflection,error = separate(waves)
    if not np.isfinite(reflection).all() or not np.isfinite(error).all():
        raise ValueError('nonfinite measurement')
    # Ideal electric and magnetic walls have opposite voltage polarities.
    target = {'PEC':-1,'PMC':1,'PML_4':0,'PML_8':0,'MUR':0,'CUBIC_8':0}[bc]
    delta = abs(reflection-target)
    i = np.argmax(delta)
    print(folder.name,'decay_dB',decay[-1],'peak_error',float(delta[i]),
          'at_MHz',F[i]/1e6,'at_4GHz',float(delta[-1]),'check',float(max(error)))
    return delta,error


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('root',type=Path)
    parser.add_argument('--narrow',action='store_true')
    parser.add_argument('--alternates',action='store_true')
    args = parser.parse_args()
    root = args.root
    failed = []
    for step in (50,25):
        for bc in (('MUR','CUBIC_8') if args.alternates else ('PEC','PMC','PML_4','PML_8')):
            name = f'{step}_{bc}'
            try:
                measure(root/name,'TEM-narrow' if args.narrow else 'TEM')
            except (ValueError,OSError,AssertionError) as exc:
                failed.append((name,str(exc)))
    if failed:
        raise SystemExit(str(failed))
