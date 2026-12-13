"""Two ordered mixed-shape deliveries in one offline OH4/H4 physics scene."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from shape_tasks import ShapeLift, Workbench, H4_MACRO
from shape_transfer import tray_fit
from oh4_rgb import classify
from teleop_record import compute_workbench_pick_place_waypoints


def return_to_hover(p):
    m, d = p.model, p.data
    start = d.qpos[p._qpos_adr].copy()
    goal = np.radians(compute_workbench_pick_place_waypoints()[1][0])
    poses = []
    for i in range(1750):
        u = min(1., (i+1)/1500)
        d.ctrl[:] = np.r_[start+(goal-start)*u*u*(3-2*u), 0.]
        d.ctrl[:7] += d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7, 0]
        mj.mj_step(m, d)
        if i % 25 == 24:
            poses.append(d.qpos.copy())
    return np.array(poses)


def pickup_positions(seed):
    """Uniform polar sampling within the two accessible pickup sectors, in mm."""
    if seed is None:
        return np.array([[-162., -242.], [-98., -270.]])
    rng = np.random.default_rng(seed)
    radius = rng.uniform(282., 296., 2)
    theta = np.radians(rng.uniform([-126., -113.], [-121., -107.]))
    return radius[:, None]*np.column_stack((np.cos(theta), np.sin(theta)))


def push_fixture(body, acceleration):
    """Apply a 50 ms pulse near the foot of a free body on the first slew."""
    if not np.isfinite(acceleration) or abs(acceleration) > 30:
        raise ValueError('Unsupported simulation pulse')

    def force(m, d, i):
        index = m.body(body).id
        load = m.body_mass[index]*acceleration if 125 <= i < 150 else 0.
        d.xfrc_applied[index, [0, 4]] = [load, -.022*load]
    return force


def sequence(first, second, *, seed=None, push=0., second_push=0., order=None):
    """Arguments specify left and right fixtures. Images determine pickup order."""
    task = ShapeLift(first)
    if order is not None:
        order = tuple(order)
        if (len(order) != 2 or len(set(order)) != 2 or order[0] not in ('box', 'hexagon')
                or order[1] not in ('box', 'hexagon', 'cylinder')):
            raise ValueError('Require two distinct shapes and a flat far-slot part')
    task.order = order
    task.neighbor_shape = second
    task.station = 'flat-first'
    p = task.fixture()
    bench = Workbench(p, wrist_profile=H4_MACRO)
    a, b = [int(p.model.joint('vial_'+s+'_free').qposadr[0]) for s in ('red', 'green')]
    positions = pickup_positions(seed)
    low, high = positions
    p.model.qpos0[b:b+2] = high/1000
    far, near = np.array([[244, -240, 8], [164, -253, 8]], float)
    # Body names and nominal coordinates below serve contact/accuracy scoring only.
    p.model.qpos0[a:a+2] = low/1000
    # Fixture lookup only maps scoring and applied forces to simulated bodies.
    # The controller must locate the requested shapes in the actual survey.
    reverse = first == 'cylinder' if order is None else second == order[0]
    if reverse:
        a, b = b, a
        low, high = high, low
        task.shape, task.neighbor_shape = second, first
    bodies = ('vial_green', 'vial_red') if reverse else ('vial_red', 'vial_green')
    r, f = task.run_pick(bench, (0,0), low, b, high, place=True, body=bodies[0], destination=far,
                         disturbance=push_fixture(bodies[0], push) if push else None)
    report = dict(success=False, layout=[first, second], first=r,
                  seed=seed, pickup_mm=positions.tolist(), push_m_s2=push, second_push_m_s2=second_push)
    frames = {'first_'+k:v for k,v in f.items()}
    report.update(order=order, slots_mm=[far.tolist(), near.tolist()])
    if not r['success']:
        return report, frames
    placed = p.data.qpos[a:a+3].copy()*1000
    frames['return_qpos'] = return_to_hover(p)
    other, = set(r['fits'])-{r['shape']}
    next_task = ShapeLift(task.neighbor_shape)
    next_task.order = order
    next_task.station = 'flat-first'
    next_task.previous_tray = f['tray_rgb']
    next_task.remaining = other, r['fits'][other]['xy']
    report['second_start_s'] = float(p.data.time)
    s, g = next_task.run_pick(bench, (0,0), high, a, placed[:2], place=True,
                              body=bodies[1], destination=near,
                              disturbance=push_fixture(bodies[1], second_push) if second_push else None)
    report['second'] = s
    frames.update({'second_'+k:v for k,v in g.items()})
    if s['success']:
        poses = np.concatenate([frames['return_qpos'], g['approach_qpos'],
                                *([g['scan_qpos']] if 'scan_qpos' in g else []), g['qpos']])
        drift = np.linalg.norm(poses[:,a:a+3]*1000-placed, axis=1).max()
        blue = int(p.model.joint('vial_blue_free').qposadr[0])
        trace = np.concatenate([f['approach_qpos'], f.get('scan_qpos', f['qpos'][:0]), f['qpos'], poses])
        distractor = trace[:,blue:blue+2]*1000
        blue_shift = np.linalg.norm(distractor-distractor[0], axis=1).max()
        left, lm = bench.cast('overhead_cam')
        right, rm = bench.cast('overhead_right_cam')
        xy = tray_fit(left, right, (lm,rm), bench.cal, r['shape'], destination=far)
        rgb, blocked = bench.cast('oh4_rgb')
        color = len(xy) == 1 and classify(rgb, blocked, bench.cal['rgb'], [*xy[0], 33]) == 'red'
        report.update(first_final_xy=xy.tolist(), first_drift_mm=float(drift), first_color_ok=color,
                      blue_shift_mm=float(blue_shift),
                      success=bool((order is None or (r['shape'], s['shape']) == order)
                                   and blue_shift <= 1 and drift <= 1 and color
                                   and np.linalg.norm(xy[0]-placed[:2])<=1))
    return report, frames


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('first','second'):
        parser.add_argument(arg, choices=('box','hexagon','cylinder'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--order', nargs=2, metavar=('FAR', 'NEAR'),
                        help='Required shapes by tray slot. The far slot needs a box or hexagon.')
    parser.add_argument('--seed', type=int, help='Randomize both initial pickup positions')
    parser.add_argument('--push', type=float, default=0., help='First pickup horizontal pulse in m/s²')
    parser.add_argument('--second-push', type=float, default=0., help='Second pickup pulse in m/s²')
    args = parser.parse_args()
    report, frames = sequence(args.first, args.second, seed=args.seed, push=args.push,
                              second_push=args.second_push, order=args.order)
    print(json.dumps(report, allow_nan=False))
    with args.output.open('xb') as stream:
        np.savez_compressed(stream, **frames, report=json.dumps(report, allow_nan=False))
    raise SystemExit(0 if report['success'] else 1)
