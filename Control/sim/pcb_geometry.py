"""Load populated H4/OH4 geometry only while its KiCad/STEP provenance matches."""
import hashlib
import json
from pathlib import Path
from pcb_provenance import verify_export

ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / 'Control/ros2/armothy_bringup/meshes/vision'


def verify_current(name):
    record = json.loads((ASSETS / 'current_pcbs.json').read_text())[name]
    verify_export(ROOT / record['board'], ROOT / record['step'])
    files = [(ROOT / record[k], record[k + '_sha256']) for k in ('board', 'step')]
    files.append((ROOT / record['export_receipt'], record['export_receipt_sha256']))
    files += [(ASSETS / path, value['sha256']) for path, value in record['assets'].items()]
    for path, expected in files:
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f'Stale {name} geometry: regenerate KiCad STEP and meshes ({path.name})')
    return record


def install_h4(spec):
    import mujoco as mj
    import math
    verify_current('H4')
    ring = spec.body('h3_ring_trial')
    ring.pos[1] = -.036
    ring.quat[:] = [math.cos(math.radians(-4)), 0, math.sin(math.radians(-4)), 0]
    # Keep camera/site names for the calibrated observation interfaces. Replace
    # every old solid, including the removed thermal device, rather than hiding it.
    for name in ('ring', 'parts', 'lens', 'thermal', 'tof'):
        spec.delete(spec.geom('h3_' + name))
    for group, color in (('pcb', [0.035, .26, .21, 1]),
                         ('assembly', [.48, .52, .55, 1])):
        name = 'H4_' + group
        spec.add_mesh(name=name, file=str(ASSETS / (name + '.stl')),
                      scale=[.001, .001, .001], inertia=mj.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        ring.add_geom(name=name, type=mj.mjtGeom.mjGEOM_MESH, meshname=name, mass=0, group=2,
                      contype=0, conaffinity=0, rgba=color)
