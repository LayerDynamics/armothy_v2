"""Offline H4 vial transfer. No device interface or hardware commands.

One known upright 28 x 50 mm vial near the pick station. The tray pose is a
fixed workspace calibration. Physics truth and jaw contacts only score the
result. Actuation uses the workbench's ideal joint and bias feedback.
"""
from pathlib import Path
import argparse
import json
import mujoco as mj
import numpy as np

from h3_grasp import trial, compute_workbench_pick_place_waypoints, check_vial_jaw_contacts, contact_step
from workbench_vision import Workbench, vision_plant, H4_MACRO
from vial_stereo import vial_stereo
from h4_watch import Watch, UncertainGrip

TRAY = np.array([220., -240., 8.])


def solve(p, seed, goal_mm, *, j5_reserve_deg=0.):
    """Keep the seeded wrist orientation and avoid switching IK branches."""
    m = p.model
    d = mj.MjData(m)
    q = seed.copy()
    lo, hi = m.jnt_range[:7].T.copy()
    if not 0 <= j5_reserve_deg <= 5:
        raise ValueError('Invalid J5 control reserve')
    lo[4] += np.radians(j5_reserve_deg)
    # Capture orientation before moving the seed into the reserved range.
    d.qpos[p._qpos_adr] = seed
    mj.mj_forward(m, d)
    orientation = d.body('j7_tool').xmat.reshape(3, 3).copy()
    q = np.clip(q, lo, hi)
    jac = np.zeros((6, m.nv))
    for i in range(24):
        d.qpos[p._qpos_adr] = q
        mj.mj_forward(m, d)
        r = d.body('j7_tool').xmat.reshape(3, 3)
        err = goal_mm / 1000 - d.site('tcp_site').xpos
        turn = np.cross(r.T, orientation.T).sum(0) * .5
        if np.linalg.norm(err) < 1e-5 and np.linalg.norm(turn) < 1e-4:
            if np.max(abs(q - seed)) < np.deg2rad(20):
                return q
            break
        mj.mj_jacSite(m, d, jac[:3], jac[3:], m.site('tcp_site').id)
        free = np.ones(7, bool)
        while free.any():
            dq = np.zeros(7)
            dq[free] = np.linalg.lstsq(jac[:, p._dof_adr][:, free], np.r_[err, turn], rcond=None)[0]
            block = ((q <= lo+1e-6) & (dq < 0)) | ((q >= hi-1e-6) & (dq > 0))
            if not block.any():
                q = np.clip(q + dq, lo, hi)
                break
            free[block] = False
    raise ValueError('No continuous tray solution')


def transfer(p, watch=None, disturbance=None, authorize_release=None, destination=TRAY, pick_yaw=0.,
             *, lifted=None, closure=.012, height=50., landing_offset_mm=.5, grasp_raise_mm=0.,
             contact_substeps=1, before_descent=None):
    wp = compute_workbench_pick_place_waypoints()
    high = np.radians(wp[4][0])
    low = np.radians(wp[2][0])
    yaw = np.arctan2(destination[1], destination[0]) - np.arctan2(-240, -160)
    shift = np.zeros(7)
    shift[0] = yaw
    above = solve(p, high + shift, destination + [0, 0, 112])
    if not 0 <= landing_offset_mm <= .5:
        raise ValueError('Unsupported landing offset')
    if not 0 <= grasp_raise_mm <= 6:
        raise ValueError('Unsupported grasp height')
    place = solve(p, .865*low + .135*high + shift,
                  destination + [0, 0, height-10+grasp_raise_mm+landing_offset_mm])
    m, d = p.model, p.data
    if not np.isfinite(closure) or not 0 < closure <= .020:
        raise ValueError('Invalid gripper closure')
    start = np.r_[high if lifted is None else lifted, closure]
    if lifted is None:
        start[0] += pick_yaw
    clear = above.copy()
    clear[0] -= np.radians(15)
    if not m.jnt_range[0,0] <= clear[0] <= m.jnt_range[0,1]:
        raise ValueError('Inspection pose exceeds base limits')
    for phase, pose, grip, steps in (
            (7, above, closure, 1500), (8, place, closure, 650), (8, place, closure, 150),
            (9, place, 0, 350), (10, above, 0, 600), (10, clear, 0, 500),
            (11, clear, 0, 250)):
        if phase == 9 and authorize_release is not None and not authorize_release():
            raise UncertainGrip('Unconfirmed RGB and wrist release')
        end = np.r_[pose, grip]
        for i in range(steps):
            u = (i+1)/steps
            d.ctrl[:] = start + (end-start)*u*u*(3-2*u)
            d.ctrl[:7] += d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7, 0]
            if disturbance is not None:
                disturbance(d)
            contact_step(m, d, contact_substeps)
            if watch is not None and phase <= 8:
                step = m.opt.timestep
                if round(d.time / step) == round(round(d.time * 15) / (15 * step)):
                    mj.mj_forward(m, d)
                    watch(d.time, "lift", True)
            if i % 25 == 24:
                mj.mj_forward(m, d)
                yield phase
        if phase == 7 and before_descent is not None:
            before_descent()
        start = end


def sample(p, phase, body='vial_red'):
    geom = body+'_geom'
    d, m = p.data, p.model
    vial = d.geom(geom)
    gap = 40 - 1000 * sum(d.joint('grip_'+side).qpos[0] for side in ('left','right'))
    contacts = {name for pair in check_vial_jaw_contacts(m, d, geom)
                for name in pair if name.startswith('jaw_')}
    on_tray = any({m.geom(i).name for i in pair} == {'target_tray',geom}
                  for pair in d.contact.geom)
    collision = any(geom in names and
                    any(n and n.startswith('vial_') and n != geom for n in names)
                    for names in ([m.geom(i).name for i in pair] for pair in d.contact.geom))
    plate_hit = any('Gripper_Front_Retaining_Faceplate_col' in names and
                    any(n and n.startswith('vial_') for n in names)
                    for names in ([m.geom(i).name for i in pair] for pair in d.contact.geom))
    return dict(vial_collision=collision, plate_hit=plate_hit, qpos=d.qpos.copy(), time=d.time, phase=phase, gap=gap, contacts=len(contacts),
                vial_mm=vial.xpos.copy()*1000, upright=float(d.body(body).xmat[8]), on_tray=on_tray,
                tcp_mm=d.site('tcp_site').xpos.copy()*1000)


def inspect_tray(bench, destination=TRAY):
    """Test only the known tray station in a fresh simultaneous pair."""
    left, mask = bench.cast('overhead_cam')
    right, _ = bench.cast('overhead_right_cam')
    pose = np.array(bench.cal['base_from_left'], dtype=float)
    pose[2,3] -= destination[2]
    fit = vial_stereo(left, right, mask, dict(bench.cal, base_from_left=pose))
    xy = fit['scene_vial_centers_base_mm'][:, :2]
    near = xy[np.linalg.norm(xy - destination[:2], axis=1) <= 5]
    return dict(tray_left=left, tray_right=right, tray_mask=mask, tray_xy=near)


def assess(a, destination=TRAY):
    held = (a['phase'] == 6) | (a['phase'] == 7)
    settled = a['phase'] == 11
    if (not np.array_equal(a['phase'], np.repeat(np.arange(12),
                           [4,20,6,14,6,20,10,60,32,14,44,10]))
            or not np.allclose(np.diff(a['time']), .05)):
        raise ValueError('Incomplete task')
    final = a['vial_mm'][settled]
    error = np.linalg.norm(final[:, :2] - destination[:2], axis=1)
    lift = a['vial_mm'][held,2].min() - a['vial_mm'][0,2]
    gripping = (a['phase'] >= 4) & (a['phase'] <= 8)
    landing = np.flatnonzero(a['phase'] == 8)[-1]
    checks = dict(clear=not a['vial_collision'].any(), lift=lift >= 70, bilateral=np.all(a['contacts'][gripping] == 2),
                  supported=a['on_tray'][landing:].all(), centered=error.max() <= 5,
                  stereo=a['tray_xy'].shape == (1,2) and
                  np.linalg.norm(a['tray_xy'][0]-final[-1,:2]) <= 1,
                  stable=np.max(np.linalg.norm(final-final[-1], axis=1)) < .5,
                  upright=a['upright'][settled].min() >= np.cos(np.deg2rad(5)),
                  released=np.all(a['contacts'][settled] == 0) and a['gap'][settled].min() > 39,
                  retreat=np.min(a['tcp_mm'][settled,2]-final[:,2]) >= 70)
    return dict(success=all(checks.values()), checks={k:bool(v) for k,v in checks.items()},
                min_carried_lift_mm=float(lift), placement_error_mm=float(error[-1]),
                final_mm=final[-1].tolist())


def run(dx, dy, *, multiview=True, load_n=0., onset=5.1, record=None, rgb=False,
        destination=TRAY, challenge=None):
    """Apply an optional simulated 200 ms downward disturbance during transfer."""
    if not np.isfinite(load_n) or not 0 <= load_n <= 1 or not 4.1 <= onset <= 6.7:
        raise ValueError("Invalid disturbance")
    destination = np.asarray(destination,float)
    if (destination.shape!=(3,) or not np.isfinite(destination).all() or
            np.any(np.abs(destination-TRAY)>[60,40,0])):
        raise ValueError('Requested slot outside tray')
    bench = Workbench(vision_plant(H4_MACRO, rgb_oh4=rgb), wrist_profile=H4_MACRO)
    p = bench.plant
    d, m = p.data, p.model
    watch = Watch(bench, record)
    body = m.geom("vial_red_geom").bodyid[0]

    def disturb(data):
        data.xfrc_applied[body, 2] = -load_n if onset-1e-9 <= data.time < onset+.2-1e-9 else 0.

    from oh4_rgb import ColorTrack, inspect_station, release_ready
    tracker = ColorTrack(bench) if rgb else None
    if challenge is not None:
        if not rgb:
            raise ValueError('Challenge requires OH4')
        challenge.prepare(bench,tracker)
    trace, frames = [], []
    color, initial, stamp, interruption = None, None, None, None

    prediction = np.array([-160., -240., 25.])

    def capture(phase, estimate=None):
        nonlocal prediction
        frames.append(sample(p, phase))
        if tracker is None:
            return
        if phase <= 3:
            prediction = np.r_[estimate if estimate is not None else getattr(bench,'pick_xy',(-160,-240)), 25.]
        elif phase <= 8:
            # Ideal forward kinematics and nominal 40 mm grasp height.
            prediction = d.site('tcp_site').xpos * 1000 - [0., 0., 15.]
        elif phase != 12:  # Freeze the last prediction during the interrupted hold.
            prediction = destination + [0., 0., 25.]
        state = tracker.capture(phase, prediction)
        if phase <= 8 and state != 'matched':
            raise UncertainGrip('RGB ' + state)

    try:
        for row in trial(bench, dx, dy, multiview=multiview, track=multiview,
                         trace=trace, monitor=watch, survey=getattr(challenge,'survey',None)):
            capture(row[0], row[-1])
            if rgb and row[0] == 0 and len(frames) == 4:
                color, initial, stamp, candidate = inspect_station(bench)
                if color is None or color != tracker.color:
                    raise UncertainGrip("No matching stereo candidate at the pick station")
                if challenge is not None:
                    challenge.confirm(bench,candidate)
                    destination = np.asarray(challenge.destination(color),float)
        gate = (lambda: release_ready(d.time, tracker.events, watch.events)) if rgb else None
        for phase in transfer(p, watch, disturb, gate, destination, getattr(bench,'pick_yaw',0.)):
            capture(phase)
    except UncertainGrip as exc:
        interruption = str(exc)
        watch.interrupted = True
        # A wrist interrupt can preempt the 20 Hz sample on the same tick.
        if tracker is not None and round(d.time / m.opt.timestep) % 25 == 0 and (
                not tracker.events or d.time - tracker.events[-1]['time_s'] > .049):
            capture(12)
        # Stop advancing the path. Keep the simulated gripper command and
        # observe for another 0.8 s without issuing the release trajectory.
        hold = d.qpos[p._qpos_adr].copy()
        for _ in range(400):
            d.ctrl[:7] = hold + d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7,0]
            disturb(d)
            mj.mj_step(m, d)
            tick = round(d.time/m.opt.timestep)
            if tick == round(round(d.time*15)/(15*m.opt.timestep)):
                mj.mj_forward(m, d)
                watch(d.time, "lift", True)
            if tick % 25 == 0:
                mj.mj_forward(m, d)
                capture(12)
    finally:
        d.xfrc_applied[body, 2] = 0.
    a = {k:np.array([f[k] for f in frames]) for k in frames[0]}
    if watch.interrupted:
        result = dict(success=False, interrupted=True, interruption=interruption)
    else:
        a.update(inspect_tray(bench,destination))
        result = assess(a,destination)
        result['tray_stereo_xy_mm'] = a['tray_xy'].tolist()
    if rgb:
        if initial is not None:
            a.update(pick_rgb=initial, pick_rgb_s=stamp)
        a.update(rgb_crops=np.stack(tracker.images), rgb_events=json.dumps(tracker.events, allow_nan=False))
        result.update(rgb_samples=len(tracker.events),
                      rgb_matches=sum(c['state']=='matched' for c in tracker.events))
        result.update(pick_color=color, overhead='OH4')
        if not watch.interrupted:
            final, image, t, _ = inspect_station(bench, tray=True, target=destination[:2])
            a.update(tray_rgb=image, tray_rgb_s=t)
            result['tray_color'] = final
            result['checks']['color'] = final == color
            result['success'] = all(result['checks'].values())
    a['retention'] = json.dumps(watch.events, allow_nan=False)
    result.update(vial_collision=bool(a['vial_collision'].any()), load_n=load_n, onset_s=onset, observations=len(watch.events),
                  first_inconsistent_s=next((e['time_s'] for e in watch.events
                      if e['time_s'] > a['time'][0]+2.45 and e['state'] != 'consistent'), None),
                  lost_s=next((e['time_s'] for e in watch.events if e['state']=='lost'), None))
    result.update(offset_mm=[dx,dy], approach='multiview' if multiview else 'tof_only',
                  stable_updates=sum(int(r[3]) for r in trace), estimate_mm=None if row[-1] is None else row[-1].tolist())
    if challenge is not None:
        challenge.score(result,a)
    return result, a


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offset', nargs=2, type=float, default=(3,-4))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--tof-only', action='store_true')
    parser.add_argument('--load-n', type=float, default=0.)
    parser.add_argument('--onset', type=float, default=5.1)
    parser.add_argument('--oh4-rgb', action='store_true')
    args = parser.parse_args()
    result, frames = run(*args.offset, multiview=not args.tof_only, load_n=args.load_n, onset=args.onset, rgb=args.oh4_rgb)
    if args.output:
        with args.output.open('xb') as stream:
            np.savez_compressed(stream, **frames, report=json.dumps(result))
    print(json.dumps(result, allow_nan=False))
    raise SystemExit(0 if result['success'] else 1)
