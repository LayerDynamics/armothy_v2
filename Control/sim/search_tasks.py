"""Offline OH4 search and H4 transfer of known cylinders to a static two-slot tray."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from oh4_rgb import classify
# Load the workbench host path before importing the Pi stereo module.
from vision_tasks import Challenge
from vial_stereo import vial_stereo

SLOTS = ((196, -240, 8), (244, -240, 8))


class Rejected(Exception):
    """Survey cannot uniquely authorize the approach."""


def tray_paint(samples):
    """Test the whole simulated footprint, including achromatic glare."""
    from oh4_rgb import hue_match, reflected_paint
    paint = np.array([46., 89., 140.])
    if hue_match(samples, paint).all():
        return True
    # Fit observed RGB = illumination * paint + neutral reflection.
    # Require coherent illumination across the footprint and retain a
    # per-pixel residual test so a small obstruction cannot be averaged away.
    valid, gain, glare = reflected_paint(samples, paint)
    return bool(valid.all() and (abs(gain - np.median(gain)) <= .15).all()
                and (abs(glare - np.median(glare)) <= 12).all())


def clear_patch(rgb, blocked, cal, slot):
    # Require visible calibrated tray paint across the landing footprint.
    pose = cal['base_from_rgb']
    x, y = np.mgrid[-18:19:2, -18:19:2]
    xy = np.column_stack((x.ravel(), y.ravel()))
    xy = xy[np.linalg.norm(xy, axis=1) <= 18]
    pts = np.column_stack((xy, np.zeros(len(xy)))) + slot
    uv = (pts - pose[:3, 3]) @ pose[:3, :3] @ np.asarray(cal['K']).T
    if not np.isfinite(uv).all() or (uv[:, 2] <= 0).any():
        return False
    u, v = np.rint(uv[:, :2]/uv[:, 2:]).astype(int).T
    if min(u.min(), v.min()) < 0 or u.max() >= rgb.shape[1] or v.max() >= rgb.shape[0]:
        return False
    return not blocked[v, u].any() and tray_paint(rgb[v, u])


def decide(left, right, mask, rgb, blocked, cal, request):
    def centers(height):
        pose = cal['base_from_left'].copy()
        pose[2, 3] -= height
        fit = vial_stereo(left, right, mask, dict(cal, base_from_left=pose))
        return fit['scene_vial_centers_base_mm'] + [0, 0, height]

    picks = [p for p in centers(0) if -180 < p[0] < -80 and -290 < p[1] < -220]
    labels = [classify(rgb, blocked, cal['rgb'], p) for p in picks]
    if len(labels) != 2 or None in labels or labels.count(request) != 1:
        raise Rejected('No unique requested vial')
    tray = centers(8)
    occupied, free = [], []
    for slot in SLOTS:
        distances = np.linalg.norm(tray[:, :2]-slot[:2], axis=1)
        if (distances <= 5).sum() == 1:
            occupied.append(slot)
        elif np.all(distances > 34) and clear_patch(rgb, blocked, cal['rgb'], slot):
            free.append(slot)
    if len(occupied) != 1 or len(free) != 1:
        raise Rejected('Uncertain tray occupancy')
    return picks[labels.index(request)][:2], free[0]


def clearance(p, destination, obstacle):
    """Simulated approach and jaw sweep around a stereo-observed cylinder."""
    from h4_place import compute_workbench_pick_place_waypoints, solve
    wp = compute_workbench_pick_place_waypoints()
    high, low = (np.radians(wp[k][0]) for k in (4, 2))
    shift = np.zeros(7)
    shift[0] = np.arctan2(destination[1], destination[0])-np.arctan2(-240, -160)
    above = solve(p, high+shift, np.array(destination)+[0, 0, 112])
    place = solve(p, .865*low+.135*high+shift, np.array(destination)+[0, 0, 40.5])
    m = p.model
    d = mj.MjData(m)
    # Reuse a cylinder collision shape in scratch data. Its pose comes from stereo.
    d.joint('vial_blue_free').qpos[:3] = np.asarray(obstacle)/1000
    cylinder = m.geom('vial_blue_geom').id
    ids = [i for i in range(m.ngeom) if m.geom_bodyid[i] and
           (m.geom_contype[i] or m.geom_conaffinity[i]) and
           not (m.geom(i).name or '').startswith('vial_')]
    margin = .1
    for u in np.linspace(0, 1, 61):
        d.qpos[p._qpos_adr] = above+(place-above)*u
        for jaw in (0., .006, .012):
            for side in ('left', 'right'):
                d.joint('grip_'+side).qpos[0] = jaw
            mj.mj_forward(m, d)
            for i in ids:
                margin = min(margin, mj.mj_geomDistance(m, d, cylinder, i, .1, None))
    return 1000*margin


def landing(bench, slot, left, right, mask, rgb, blocked):
    pose = bench.cal['base_from_left'].copy()
    pose[2, 3] -= 8
    fit = vial_stereo(left, right, mask, dict(bench.cal, base_from_left=pose))
    objects = fit['scene_vial_centers_base_mm'] + [0, 0, 8]
    inside = objects[np.all(abs(objects[:, :2]-[220, -240]) <= [80, 60], axis=1)]
    if len(inside) != 1:
        raise Rejected('Ambiguous tray obstacle')
    options = [slot]
    if slot == SLOTS[1]:
        # Clearance alone is insufficient. The more lateral approach at
        # (268,-213) hides the payload from OH4 as the wrist rotates.
        options.append((246, -198, 8))
    margins = []
    for goal in options:
        if not clear_patch(rgb, blocked, bench.cal['rgb'], goal):
            continue
        margin = clearance(bench.plant, goal, inside[0])
        margins.append((goal, margin))
        if margin >= 5:
            return goal, margins
    raise Rejected('No clear gripper approach')


class Search(Challenge):
    def __init__(self, seed, request):
        super().__init__('left_slot')
        self.name = 'search'
        self.request = request
        self.seed = seed
        rng = np.random.default_rng(seed)
        red_index, occupied = rng.integers(2, size=2)
        # The seed fixes the visible scene. Only the scoring body's identity
        # follows the request, so the same sensor inputs can test both orders.
        if request not in ('red', 'green'):
            raise ValueError('Expected red or green')
        index = red_index if request == 'red' else 1-red_index
        sites = np.array([[-160, -240], [-97, -272]]) + rng.integers(-3, 4, (2, 2))
        self.offset = (sites[index] + [160, 240]).tolist()
        self.green = sites[1-index]
        self.blue = SLOTS[occupied]
        self.slot = SLOTS[1-occupied]

    def prepare(self, bench, tracker):
        super().prepare(bench, tracker)
        m = bench.plant.model
        self.blue_addr = int(m.joint('vial_blue_free').qposadr[0])
        m.qpos0[self.blue_addr:self.blue_addr+3] = (np.array(self.blue)+[0, 0, 25])/1000
        if self.request == 'green':
            ids = [m.geom(f'vial_{c}_geom').id for c in ('red', 'green')]
            for array in (m.geom_matid, bench.gray, bench.rgb):
                array[ids] = array[ids[::-1]]
        tracker.color = self.request

    def survey(self, bench, wp):
        left, mask = bench.cast('overhead_cam')
        right, _ = bench.cast('overhead_right_cam')
        rgb, blocked = bench.cast('oh4_rgb')
        self.images = dict(search_left=left, search_right=right, search_rgb=rgb,
                           search_mask=mask, search_blocked=blocked)
        xy, self.zone = decide(left, right, mask, rgb, blocked, bench.cal, self.request)
        self.chosen, self.margins = landing(bench, self.zone, left, right, mask, rgb, blocked)
        self.slew(bench, wp, xy)

    def slew(self, bench, wp, xy, *, center_radius=False, from_hover=None, disturbance=None):
        yaw = np.arctan2(*xy[::-1])-np.arctan2(-240, -160)
        if abs(yaw) > np.radians(18) or abs(np.linalg.norm(xy)-np.hypot(160, 240)) > 10:
            raise Rejected('Outside tested approach arc')
        bench.pick_xy, bench.pick_yaw = xy, yaw
        p = bench.plant
        m, d = p.model, p.data
        start = np.r_[np.radians(wp[1][0] if from_hover is None else from_hover), 0.]
        for k in range(1, 5):
            q, gap = wp[k]
            wp[k] = ([q[0]+np.degrees(yaw), *q[1:]], gap)
        if center_radius:
            from h4_place import solve
            probe = mj.MjData(m)
            # Translate the survey and lift together to preserve both
            # the range field and the vertical carry axis.
            radial = xy*(1-np.hypot(160, 240)/np.linalg.norm(xy))
            for k in (1, 4):
                q, gap = wp[k]
                seed = np.radians(q)
                probe.qpos[p._qpos_adr] = seed
                mj.mj_forward(m, probe)
                goal = probe.site('tcp_site').xpos*1000 + np.r_[radial, 0.]
                try:
                    wp[k] = (np.degrees(solve(p, seed, goal)), gap)
                except ValueError as exc:
                    raise Rejected('Cannot center wrist on pickup radius') from exc
        end = np.r_[np.radians(wp[1][0]), 0.]
        self.approach = [d.qpos.copy()]
        # Hold the hover command for 400 ms after the slew. A moving
        # viewpoint invalidates the co-visible zone average in hover_fit.
        for i in range(600):
            u = min(1., (i+1)/400)
            if disturbance is not None:
                disturbance(m, d, i)
            d.ctrl[:] = start+(end-start)*u*u*(3-2*u)
            d.ctrl[:7] += d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7, 0]
            mj.mj_step(m, d)
            if i % 25 == 24:
                self.approach.append(d.qpos.copy())
        mj.mj_forward(m, d)

    def destination(self, color):
        if color != self.request:
            raise Rejected('Changed target')
        return self.chosen

    def score(self, result, a):
        a.update(**self.images, approach_qpos=np.array(self.approach))
        q = np.vstack((a['approach_qpos'], a['qpos']))
        def drift(addr, origin):
            return float(np.linalg.norm(q[:, addr:addr+2]*1000-origin[:2], axis=1).max())
        neighbor = drift(self.addr, self.green)
        occupant = drift(self.blue_addr, self.blue)
        result.update(case=self.name, request=self.request, seed=self.seed, chosen=self.chosen,
                      slot_mm=self.chosen, nominal_zone=self.zone, approach_margins_mm=self.margins,
                      **self.evidence,
                      neighbor_drift_mm=neighbor, occupant_drift_mm=occupant)
        if 'checks' in result:
            final = a['vial_mm'][-1, :2]
            inside = np.all(abs(final-[220, -240]) <= [66, 46])
            correct = final[0] < 206 if self.slot == SLOTS[0] else final[0] > 234
            result['checks'].update(neighbor_undisturbed=neighbor <= 1, occupant_undisturbed=occupant <= 1,
                                    correct_half=bool(inside and correct),
                                    selection=self.slot == self.zone and result['pick_color'] == self.request)
            result['success'] = all(result['checks'].values())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('seed', type=int)
    parser.add_argument('request', choices=('red', 'green'))
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    trial = Search(args.seed, args.request)
    try:
        report, data = trial.execute()
    except Rejected as exc:
        report, data = dict(success=False, reason=str(exc)), trial.images
    with args.output.open('xb') as stream:
        np.savez_compressed(stream, **data, report=json.dumps(report, allow_nan=False))
    print(json.dumps(report, allow_nan=False))
    raise SystemExit(0 if report['success'] else 1)
