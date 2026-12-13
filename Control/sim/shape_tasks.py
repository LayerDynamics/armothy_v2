"""Same-color shape choice and monitored lift, offline OH4/H4 MuJoCo only."""
import argparse
import json
from pathlib import Path

import numpy as np

from h3_grasp import trial, observe, local_target
from h4_place import Workbench, vision_plant, H4_MACRO, Watch, UncertainGrip, sample, solve
from oh4_rgb import classify
from search_tasks import Search, Rejected
from vial_stereo import _plane, _regions, _view


from vial_retention import HEX_NORMALS


def plate_clearance(p, q, neighbor, center):
    """Lower bound in mm using separating planes between CAD and a surveyed upright part."""
    import mujoco as mj
    m = p.model
    probe = mj.MjData(m)
    probe.qpos[p._qpos_adr] = q
    mj.mj_forward(m, probe)
    plate = m.geom('Gripper_Front_Retaining_Faceplate_col')
    mesh = plate.dataid[0]
    start = m.mesh_vertadr[mesh]
    vertices = m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
    pose = probe.geom(plate.id)
    points = 1000*(vertices @ pose.xmat.reshape(3, 3).T + pose.xpos)
    points -= np.r_[center, 50.]
    # Sample upward-facing normals. Missing an axis only underestimates clearance.
    az, el = np.meshgrid(np.arange(0, 360, 5), np.arange(0, 91, 5))
    az, el = np.radians(az.ravel()), np.radians(el.ravel())
    normals = np.array([np.cos(az)*np.cos(el), np.sin(az)*np.cos(el), np.sin(el)])
    if neighbor == 'box':
        extent = 13*abs(normals[0])+16*abs(normals[1])
    else:
        radius = {'cylinder': 12., 'hexagon': 14/np.cos(np.pi/6)}[neighbor]
        extent = radius*np.cos(el)
    projection = np.einsum('ij,jk->ik', points, normals)
    if not np.isfinite(projection).all():
        raise Rejected('Invalid faceplate projection')
    return float((projection.min(axis=0)-extent).max())


def residual(xy, shape):
    if shape == 'hexagon':
        return np.abs(xy @ HEX_NORMALS.T).max(axis=-1)-14.
    if shape == 'cylinder':
        return np.linalg.norm(xy, axis=-1)-12
    if shape != 'box':
        raise ValueError('Unknown shape')
    q = np.abs(xy)-[13, 16]
    return np.linalg.norm(np.maximum(q, 0), axis=-1)+np.minimum(q.max(axis=-1), 0)


def overlap(view, centers, shape, blocked, half=(13, 16)):
    bottom, step, observed, indices = view
    dx, dy = (bottom[None]-centers[:, None, None]).transpose(3, 0, 1, 2)
    sx, sy = step[..., 0], step[..., 1]
    if shape == 'hexagon':
        low, high = 0., 50.
        for x, y in HEX_NORMALS:
            speed = sx*x+sy*y
            mid = -(dx*x+dy*y)/np.where(speed == 0, 1e-12, speed)
            span = 14/np.maximum(abs(speed), 1e-12)
            low, high = np.maximum(low, mid-span), np.minimum(high, mid+span)
        hit = low <= high
    elif shape == 'box':
        # Ray intersection with both slabs, including the 0..50 mm height.
        def interval(d, s, half):
            mid = -d/np.where(s == 0, 1e-12, s)
            halfspan = half/np.maximum(abs(s), 1e-12)
            return mid-halfspan, mid+halfspan
        x0, x1 = interval(dx, sx, half[0])
        y0, y1 = interval(dy, sy, half[1])
        hit = np.maximum(np.maximum(x0, y0), 0) <= np.minimum(np.minimum(x1, y1), 50)
    else:
        z = np.clip(-(sx*dx+sy*dy)/np.maximum(sx*sx+sy*sy, 1e-12), 0, 50)
        hit = (dx+z*sx)**2+(dy+z*sy)**2 <= 12**2
    valid = ~blocked.ravel()[indices]
    return (hit & observed & valid).sum((1, 2))/np.maximum(1, ((hit | observed) & valid).sum((1, 2)))


def object_view(image, tone, center, k, pose):
    """Keep the selected connected silhouette within the 39 px search window."""
    import cv2
    base, ray, visible, ids = _view(image, tone, center, k, pose)
    _, labels = cv2.connectedComponents(visible.astype(np.uint8))
    label = labels[19, 19]
    return base, ray, visible & (labels == label), ids


class UnclearSurvey(Rejected):
    """An alternate overhead view may separate the targets."""


class MissingStereo(UnclearSurvey):
    """An expected pair of silhouettes was unavailable."""


def stable_backup(previous, current, elapsed):
    if not 0 < elapsed <= .11 or not current or set(previous) != set(current):
        return False
    for key, fit in current.items():
        if not np.linalg.norm(np.subtract(fit['xy'],previous[key]['xy'])) <= 1:
            return False
        if key == 'hexagon':
            change = (fit['yaw_deg']-previous[key]['yaw_deg']+30) % 60 - 30
            if not abs(change) <= 5:
                return False
    return True


def color_view(rgb, blocked, camera, center):
    """Independent color silhouette in the transmitted OH4 center crop."""
    import cv2
    from oh4_rgb import dominance
    pose = np.asarray(camera['base_from_rgb'])
    k = np.asarray(camera['K'])
    if np.any(camera['D']):
        raise UnclearSurvey('Expected undistorted simulation camera')
    p = k @ pose[:3,:3].T @ (np.r_[center, 25.] - pose[:3,3])
    if not np.isfinite(p).all() or p[2] <= 0:
        raise UnclearSurvey('Invalid color projection')
    u,v = np.rint(p[:2]/p[2]).astype(int)
    if not (179 <= u < 461 and 139 <= v < 341):
        raise UnclearSurvey('Color projection outside transmitted crop')
    y,x = np.mgrid[v-19:v+20,u-19:u+20]
    red,green,blue = rgb[y,x].transpose(2,0,1)
    pixels = dominance(red,np.maximum(green,blue)) >= .35
    _, labels, stats, centers = cv2.connectedComponentsWithStats(pixels.astype('u1'))
    candidates = np.flatnonzero((stats[:,4] >= 55) & (stats[:,4] <= 500)
                                & (np.linalg.norm(centers-19,axis=1) < 4))
    if len(candidates) != 1 or not candidates[0] or labels[19,19] != candidates[0]:
        raise UnclearSurvey('No unique color silhouette')
    visible = labels == candidates[0]
    if (blocked[y,x][visible].any() or visible[[0,-1]].any() or visible[:,[0,-1]].any()):
        raise UnclearSurvey('Clipped color silhouette')
    base = _plane(np.stack((x,y),-1),k,pose)
    return base, (pose[:2,3]-base)/pose[2,3], visible, y*rgb.shape[1]+x


def identify(left, right, masks, cal, rgb, blocked, *, estimate_box=False, measured_top=None,
             hexagon=False, all_shapes=False, remaining=None, radius_mm=2., color_backup=False):
    k = np.asarray(cal['K_left'])
    pose = cal['base_from_left']
    other = pose @ np.linalg.inv(cal['right_from_left'])
    regions = [] if color_backup else list(_regions(right))
    if color_backup:
        # A local obstruction is recoverable. A blank frame provides no
        # evidence that the right camera can inspect the separate drop site.
        if not np.ptp(np.percentile(right, [5, 95])) > 8:
            raise UnclearSurvey('No usable right camera contrast')
        separation = np.asarray(cal['rgb']['base_from_rgb'])[:3,3]-pose[:3,3]
        if not np.linalg.norm(separation @ pose[:3,:2]) >= 20:
            raise UnclearSurvey('Insufficient independent camera separation')
        masks = (masks[0], blocked)
    found = {}
    for tone, l in _regions(left):
        bottom = _plane(l, k, pose)
        center = bottom+(pose[:2, 3]-bottom)*25/pose[2, 3]
        if not (-180 < center[0] < -80 and -290 < center[1] < -220):
            continue
        # Associate the wrist patch only with its surveyed target. The
        # other red object has an independent geometry hypothesis.
        height = 50.
        if measured_top is not None:
            if np.linalg.norm(center-measured_top[0]) >= 10:
                continue
            height = measured_top[1]
        # Occlusion shifts a component centroid. Use it only to propose
        # candidates, then score the projected shape in each visible mask.
        matches = [(g,r) for g, r in regions if abs(g-tone) <= 6 and abs(l[1]-r[1]) < 4 and l[0] > r[0]]
        if color_backup:
            # A missing eye can be replaced only for this model-based fit.
            # Do not discard conflicting structure in a visible right image.
            p = k @ other[:3,:3].T @ (np.r_[center,25.] - other[:3,3])
            u,v = np.rint(p[:2]/p[2]).astype(int)
            if not (20 <= u < 620 and 20 <= v < 460 and 20 <= l[0] < 620 and 20 <= l[1] < 460):
                continue
            patch = right[v-12:v+13,u-12:u+13]
            if np.ptp(np.percentile(patch,[5,95])) > 8:
                raise UnclearSurvey('Right eye still contains structure')
            views = [object_view(left,tone,l,k,pose),color_view(rgb,blocked,cal['rgb'],center)]
        elif len(matches) != 1:
            continue
        else:
            right_tone, r = matches[0]
            if any(np.any((p < 20) | (p >= [620, 460])) for p in (l, r)):
                continue
            views = [object_view(left, tone, l, k, pose), object_view(right, right_tone, r, k, other)]
        fits = []
        box = {}
        steps = np.mgrid[-2:3, -2:3].reshape(2, -1).T
        for shape in ('box', 'cylinder'):
            if estimate_box and shape == 'box':
                from box_geometry import estimate
                xy, eyes, box = estimate(views, masks, center, height)
                fits.append((float(eyes.mean()), shape, xy, eyes))
                continue
            xy = center
            for scale in (3, 1, .35, .12):
                choices = xy+scale*steps
                scores = np.stack([overlap(v, choices, shape, mask) for v, mask in zip(views, masks)])
                best = scores.mean(axis=0).argmax()
                xy = choices[best]
            fits.append((float(scores[:, best].mean()), shape, xy, scores[:, best]))
        if hexagon or all_shapes:
            from box_geometry import rotation
            xy = center
            yaw = 0.
            # Re-evaluate yaw after centering. A coarse translation can
            # otherwise trap the fit on a different face of the prism.
            for scale, step in ((2, 10), (.6, 3), (.18, 1), (.12, 5), (.06, 1)):
                choices = xy+scale*steps
                best_score = -1
                for angle in yaw+step*np.arange(-3, 3+1):
                    rot = rotation(np.radians(angle))
                    scores = np.stack([overlap((base@rot, ray@rot, visible, ids), choices@rot,
                                               'hexagon', mask)
                                       for (base, ray, visible, ids), mask in zip(views, masks)])
                    j = scores.mean(axis=0).argmax()
                    if scores[:, j].mean() > best_score:
                        best_score, xy, yaw, eyes = scores[:, j].mean(), choices[j], angle, scores[:, j]
            fits.append((float(best_score), 'hexagon', xy, eyes))
        fits.sort(key=lambda f: f[0], reverse=True)
        quality, shape, xy, eyes = fits[0]
        alternative = fits[1][0]
        contour_errors = None
        if (estimate_box and measured_top is None and shape == 'cylinder'
                and quality-alternative < .08 and box['size_mm'][0] < 22 and box['size_mm'][1] < 25):
            # An undersized square can approximate a cylinder at low resolution.
            # Keep the original fit for diagnostics. Only the distractor may use
            # the constrained comparison, never the box selected for grasp.
            from box_geometry import cylinder_edges
            contour_errors = cylinder_edges(views, masks, xy, fits[1][2], box)
            _, valid_eyes, _ = estimate(views, masks, center, height, supported_only=True)
            alternative = float(valid_eyes.mean())
        if (min(eyes) < .88 or quality-alternative < .08 or shape in found or
                classify(rgb, blocked, cal['rgb'], [*xy, 25]) != 'red'):
            raise UnclearSurvey('Ambiguous shape or color')
        found[shape] = dict(xy=xy.tolist(), overlap=eyes.tolist(), alternative=alternative)
        if color_backup:
            found[shape]['views'] = ['left', 'rgb']
        if contour_errors is not None:
            found[shape]['cylinder_box_edge_errors_mm'] = contour_errors
            found[shape]['unconstrained_alternative'] = fits[1][0]
        if shape == 'box':
            found[shape].update(box)
        if shape == 'hexagon':
            found[shape]['yaw_deg'] = float((yaw+30)%60-30)
    if all_shapes:
        if remaining is not None:
            name, original = remaining
            if set(found) != {name} or not np.linalg.norm(np.subtract(found[name]['xy'], original)) <= radius_mm:
                raise Rejected('Remaining object disagrees with first survey')
        elif len(found) != 2:
            raise UnclearSurvey('Expected two distinct stereo targets')
    elif set(found) != ({'box'} if measured_top is not None else
                      {'hexagon' if hexagon else 'box', 'cylinder'}):
        raise MissingStereo('Incomplete stereo shape evidence')
    return found


def select_station(left, right, masks, cal, rgb, blocked, station, remaining=None, *, radius_mm=2., order=None):
    """Select by measured base X. No fixture type or body ID is an input."""
    if station not in ('low-x', 'high-x', 'flat-first'):
        raise ValueError('Unknown pickup station')
    found = identify(left, right, masks, cal, rgb, blocked, all_shapes=True, remaining=remaining,
                     radius_mm=radius_mm)
    if order is not None:
        expected = order if remaining is None else order[1:]
        if set(found) != set(expected):
            raise Rejected('Observed shapes disagree with sorting order')
    if remaining is not None:
        return next(iter(found)), found
    first, second = sorted(found, key=lambda name: found[name]['xy'][0])
    if found[second]['xy'][0]-found[first]['xy'][0] < 40:
        raise Rejected('Uncertain station separation')
    if station == 'flat-first':
        if order is not None:
            return order[0], found
        # The jaws occlude the small cylinder in the far-slot RGB view.
        return (second if first == 'cylinder' else first), found
    return (first if station == 'low-x' else second), found


def confirm_radial(side_mm, center):
    """Check a vertical circular arc with the registered wrist observations."""
    pts = np.asarray(side_mm)
    if len(pts) < 20 or not np.isfinite(pts).all() or np.ptp(pts[:, 2]) < 15:
        raise Rejected('Insufficient radial support')
    delta = pts[:, :2]-center
    bearings = np.arctan2(delta[:, 1], delta[:, 0])
    direction = np.angle(np.exp(1j*bearings).mean())
    span = np.rad2deg(np.ptp(np.angle(np.exp(1j*(bearings-direction)))))
    radius = np.linalg.norm(delta, axis=1)
    if span < 50 or np.percentile(abs(radius-12), 95) > 1:
        raise Rejected('Unconfirmed radial profile')
    return dict(span_deg=float(span), radius_mm=float(np.median(radius)))


class ShapeLift(Search):
    conditions = None
    texture = True
    estimate_box = False
    measure_height = False
    flat_grasp = False
    station = None
    neighbor_shape = None
    remaining = None
    order = None
    grasp_raise = 0.
    def __init__(self, shape, swap=False, *, prism_deg=0.):
        if not np.isfinite(prism_deg) or (prism_deg and shape != 'hexagon'):
            raise ValueError('Rotation fixture requires a hexagonal prism')
        self.prism_deg = prism_deg
        self.shape = shape
        self.swap = swap
        self.frames = {}

    def recheck(self, bench, prefix):
        """Reassociate by appearance and proximity before jaw entry."""
        left, lm = bench.cast('overhead_cam')
        right, rm = bench.cast('overhead_right_cam')
        rgb, mask = bench.cast('oh4_rgb')
        for key, value in dict(left=left, right=right, rgb=rgb, masks=np.stack((lm,rm)),
                               blocked=mask, t=bench.plant.data.time).items():
            self.frames[prefix+'_'+key] = value
        prior = self.found[self.shape]['xy']
        remaining = None if self.remaining is None else (self.shape, prior)
        selected, fresh = select_station(left, right, (lm, rm), bench.cal, rgb, mask,
                                         self.station, remaining, radius_mm=10., order=self.order)
        if selected != self.shape or set(fresh) != set(self.found):
            raise Rejected('Pickup identities changed during approach')
        for name in fresh:
            delta = np.subtract(fresh[name]['xy'], self.found[name]['xy'])
            if name != self.shape and np.linalg.norm(delta) > 1:
                raise Rejected('Neighbor moved during approach')
        return fresh

    def inspect_hover(self, bench, wp, prefix):
        """One extra open-jaw inspection only for an ambiguous overhead image."""
        try:
            return self.recheck(bench, prefix)
        except UnclearSurvey:
            pass
        import mujoco as mj
        p = bench.plant
        m, d = p.model, p.data
        start = np.radians(wp[1][0])
        angle = np.radians(-6.)
        if start[0]+angle < m.jnt_range[0, 0]:
            raise Rejected('Inspection exceeds base limit')
        trace = []
        for outbound in (True, False):
            for i in range(400):
                u = min(1., (i+1)/300)
                blend = u*u*(3-2*u)
                d.ctrl[:] = np.r_[start, 0.]
                d.ctrl[0] += angle*(blend if outbound else 1-blend)
                d.ctrl[:7] += d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7, 0]
                mj.mj_step(m, d)
                if i%25 == 24:
                    trace.append(d.qpos.copy())
            mj.mj_forward(m, d)
            self.frames['approach_qpos'] = np.vstack((self.frames['approach_qpos'], trace))
            trace.clear()
            if outbound:
                fresh = self.recheck(bench, prefix+'_offset')
        return fresh

    def initial_observation(self, bench):
        left, lm = bench.cast('overhead_cam')
        right, rm = bench.cast('overhead_right_cam')
        rgb, mask = bench.cast('oh4_rgb')
        self.frames.update(search_left=left, search_right=right, search_rgb=rgb,
                           search_masks=np.stack((lm,rm)), search_blocked=mask)
        if self.station is not None:
            self.shape, self.found = select_station(left, right, (lm, rm), bench.cal, rgb, mask,
                                                    self.station, self.remaining, order=self.order)
            self.flat_grasp = self.shape != 'cylinder'
        else:
            self.found = identify(left, right, (lm, rm), bench.cal, rgb, mask, estimate_box=self.estimate_box,
                                  hexagon=self.shape == 'hexagon')

    def survey(self, bench, wp, disturbance=None):
        import mujoco as mj
        p = bench.plant
        m, d = p.model, p.data
        previous = None
        for attempt in range(3):
            self.frames['survey_attempts'] = attempt+1
            try:
                self.initial_observation(bench)
                break
            except UnclearSurvey as failure:
                if (attempt and self.station is None and not self.estimate_box
                        and self.remaining is None and isinstance(failure, MissingStereo)):
                    # Same frozen physics state for both exposures. Never
                    # pair an earlier color image with a new left image.
                    f = self.frames
                    try:
                        candidate = identify(f['search_left'], f['search_right'], f['search_masks'],
                                             bench.cal, f['search_rgb'], f['search_blocked'],
                                             hexagon=self.shape == 'hexagon', color_backup=True)
                    except UnclearSurvey:
                        candidate = None
                    if candidate is not None and attempt == 1:
                        previous = candidate
                        f.update(backup_first_t=d.time, backup_first_fit=json.dumps(candidate),
                                 backup_first_left=f['search_left'], backup_first_rgb=f['search_rgb'])
                    if previous is not None and attempt == 2 and candidate is not None:
                        if not stable_backup(previous, candidate, d.time-f['backup_first_t']):
                            raise Rejected('Unstable alternative survey')
                        self.found = candidate
                        break
                if attempt == 2 or self.remaining is not None:
                    raise
                self.frames[f'rejected_right_{attempt}'] = self.frames['search_right']
                # Reacquire while holding the open-jaw survey pose. No
                # approach commands or stale fits between observations.
                for _ in range(round(.1 / m.opt.timestep)):
                    d.ctrl[:] = np.r_[np.radians(wp[1][0]), 0.]
                    d.ctrl[:7] += d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7,0]
                    mj.mj_step(m,d)
                mj.mj_forward(m,d)
        xy = np.array(self.found[self.shape]['xy'])
        parallel = np.radians(wp[2][0])
        original = wp.copy()
        self.frames['search_t'] = bench.plant.data.time
        self.slew(bench, wp, xy, center_radius=self.station == 'flat-first' or self.measure_height,
                  disturbance=disturbance)
        self.frames['approach_qpos'] = np.array(self.approach)
        if self.station == 'flat-first':
            fresh = self.inspect_hover(bench, wp, 'check')
            revised = np.asarray(fresh[self.shape]['xy'])
            delta = np.linalg.norm(revised-xy)
            self.frames['survey_xy'] = np.stack((xy, revised))
            if not delta <= 10:
                raise Rejected('Target left local correction region')
            if delta > 1:
                start = wp[1][0]
                wp[:] = original
                self.slew(bench, wp, revised, center_radius=True, from_hover=start)
                self.frames['approach_qpos'] = np.vstack((self.frames['approach_qpos'], self.approach[1:]))
                self.found = fresh
                confirmed = self.inspect_hover(bench, wp, 'confirm')
                if not np.linalg.norm(np.subtract(confirmed[self.shape]['xy'], revised)) <= 1:
                    raise Rejected('Unstable target after correction')
                xy = revised
        self.height = 50.
        grid = None
        if self.measure_height:
            from h3_grasp import wrist_points
            from box_geometry import top_plane
            grid = wrist_points(bench)
            self.height, count = top_plane(grid, xy)
            self.frames['hover_cloud_mm'] = grid
            left, lm = bench.cast('overhead_cam')
            right, rm = bench.cast('overhead_right_cam')
            rgb, mask = bench.cast('oh4_rgb')
            self.frames.update(survey_fits=json.dumps(self.found), hover_left=left, hover_right=right,
                               hover_rgb=rgb, hover_masks=np.stack((lm, rm)), hover_blocked=mask)
            self.found = identify(left, right, (lm, rm), bench.cal, rgb, mask,
                                  estimate_box=True, measured_top=(xy, self.height))
            revised = np.array(self.found['box']['xy'])
            if np.linalg.norm(revised-xy) > 5:
                raise Rejected('Unstable target between survey and hover')
            xy = revised
            self.found['box'].update(height_mm=self.height, top_returns=count)
        points = observe(bench, height=self.height, grid=grid).reshape(-1, 3)
        if self.station is not None or self.found[self.shape].get('views'):
            self.frames['selected_side_mm'] = points
        side = points[np.isfinite(points).all(axis=1), :2]
        self.count = len(side)
        if len(side) < 20:
            raise Rejected('Insufficient wrist returns')
        if self.station is not None and self.shape == 'cylinder':
            self.found[self.shape]['arc'] = confirm_radial(points[np.isfinite(points).all(axis=1)], xy)
        if self.estimate_box:
            from box_geometry import rotation, refine_face, SparseFace
            fit = self.found['box']
            width, depth = fit['size_mm']
            if not 22 <= width <= 30 or depth-width < 3 or depth > 36:
                raise Rejected('Unsupported or ambiguous jaw width')
            yaw = np.radians(fit['yaw_deg'])
            distances = abs((side-xy)@rotation(yaw)) - np.array([width, depth])/2
            error = np.linalg.norm(np.maximum(distances, 0), axis=1)+np.minimum(distances.max(axis=1), 0)
        else:
            if self.shape == 'hexagon':
                from box_geometry import rotation
                fit = self.found[self.shape]
                angles = fit['yaw_deg'] + np.linspace(-6, 6, 121)
                errors = np.array([residual((side-xy)@rotation(np.radians(a)), self.shape)
                                   for a in angles])
                best = np.median(abs(errors), axis=1).argmin()
                if best in (0, len(angles)-1):
                    raise Rejected('Wrist orientation disagrees')
                fit['refined_deg'] = float(angles[best])
                parallel[0] += np.radians(angles[best])
                error = errors[best]
            else:
                error = residual(side-xy, self.shape)
        self.error = float(np.percentile(abs(error), 95))
        if self.error > 1:
            raise Rejected('Wrist geometry disagrees')
        if self.found[self.shape].get('views'):
            self.frames['backup_confirmed_t'] = bench.plant.data.time
        if self.estimate_box:
            try:
                yaw, n = refine_face(side, xy, fit['size_mm'], yaw)
            except SparseFace:
                if not self.measure_height or self.flat_grasp:
                    raise
                from flat_grasp import inspect_patch
                grids = inspect_patch(bench, wp[1][0], xy, self.frames, scan_only=True)
                if abs(top_plane(grids, xy)[0]-self.height) > .8:
                    raise Rejected('Height changed during inspection')
                cloud = observe(bench, height=self.height, grid=grids).reshape(-1, 3)
                side = cloud[np.isfinite(cloud).all(axis=1), :2]
                yaw, n = refine_face(side, xy, fit['size_mm'], yaw)
                fit['second_view'] = True
            fit.update(refined_deg=float(np.degrees(yaw)), face_returns=n)
            parallel[0] += yaw
        if self.flat_grasp:
            from flat_grasp import inspect_patch
            patch = inspect_patch(bench, wp[1][0], xy, self.frames)
            self.found[self.shape]['patch'] = patch
            if abs(patch['height_mm']-self.height) > 1:
                raise Rejected('Unexpected workpiece height')
            parallel = np.radians(wp[2][0])
            parallel[0] -= bench.pick_yaw
            parallel[0] += np.radians(patch['yaw_deg'])
        if self.shape in ('box', 'hexagon') or self.flat_grasp:
            # Keep the jaws parallel to the selected faces.
            # Base rotation alone pinches opposite corners at the second site.
            # Keep room for simulated gravity compensation near J5's
            # lower limit without changing joint or actuator limits.
            try:
                try:
                    low = solve(bench.plant, parallel, np.r_[xy, self.height-10], j5_reserve_deg=1.2)
                except ValueError:
                    if not (self.estimate_box or self.shape == 'hexagon' or self.flat_grasp):
                        raise
                    # Continue IK in two local solves from the nominal pick.
                    # Only the final pose is commanded from the surveyed hover.
                    mid = (xy+[-160., -240.])/2
                    seed = solve(bench.plant, parallel, np.r_[mid, self.height-10], j5_reserve_deg=1.2)
                    low = solve(bench.plant, seed, np.r_[xy, self.height-10], j5_reserve_deg=1.2)
                if self.order and self.remaining is None:
                    neighbor = self.order[1]
                    center = self.found[neighbor]['xy']
                    for extra in range(7):
                        if extra:
                            low = solve(bench.plant, low, np.r_[xy, self.height-10+extra],
                                        j5_reserve_deg=1.2)
                        clearance = plate_clearance(bench.plant, low, neighbor, center)
                        if clearance >= 1:
                            self.grasp_raise = float(extra)
                            self.frames['plate_clearance_mm'] = clearance
                            break
                    else:
                        raise Rejected('Insufficient faceplate clearance')
                goal = np.r_[xy, self.height+70+self.grasp_raise]
                high = solve(bench.plant, low, goal)
                if self.measure_height or self.shape == 'hexagon':
                    import mujoco as mj
                    p = bench.plant
                    m = p.model
                    probe = mj.MjData(m)
                    j = p._dof_adr[2]
                    def margin(q):
                        probe.qpos[p._qpos_adr] = q
                        mj.mj_forward(m, probe)
                        return m.actuator_forcerange[2, 1]-abs(probe.qfrc_bias[j])-m.dof_frictionloss[j]
                    self.frames['vertical_margin_nm'] = margin(high)
                    if margin(high) <= 0:
                        # In this two-station fixture the aisle toward -Y is clear.
                        # Search locally before using the outer part of this aisle.
                        candidates = []
                        halfway = solve(p, low, goal-[0, 0, 40], j5_reserve_deg=1.2)
                        for offsets in ((-10, 0, 10, -20, 20), (-30, -40)):
                            for dx in offsets:
                                for dy in ((-10, -20, -30) if dx <= -30 else (-10, -20)):
                                    try:
                                        candidates.append(solve(p, halfway, goal+[dx, dy, 0], j5_reserve_deg=1.2))
                                    except ValueError:
                                        continue
                            # A barely positive static margin leaves little
                            # torque for acceleration. Seek 5% headroom
                            # before ending the search early.
                            if candidates and max(map(margin, candidates)) >= .05*m.actuator_forcerange[2, 1]:
                                break
                        if not candidates or max(map(margin, candidates)) <= 0:
                            raise Rejected('No lift with J3 torque reserve')
                        high = max(candidates, key=margin)
                    self.frames['planned_margin_nm'] = margin(high)
            except ValueError as exc:
                raise Rejected('No continuous approach at measured angle') from exc
            q = np.degrees(low)
            wp[4] = (np.degrees(high), wp[4][1])
        else:
            q = local_target(bench.plant, wp[2][0], xy)
        if q is None:
            raise Rejected('No local grasp')
        # A position command in the compliant simulation, not measured gap.
        # Carry the same preload through lift to avoid a step at phase 5.
        grip = {'box': 12, 'hexagon': 14, 'cylinder': 16}[self.shape]
        if self.estimate_box:
            grip = width-14
        if self.flat_grasp:
            grip = patch['width_mm']-14
        elif self.station == 'flat-first' and self.shape == 'cylinder':
            # Match the compliant workbench preload used for flat faces.
            # The fitted diameter supplies the contact gap, not a motor limit.
            grip = 2*self.found[self.shape]['arc']['radius_mm']-14
        wp[2], wp[3], wp[4] = (q, 40), (q, grip), (wp[4][0], grip)
        self.lifted = np.radians(wp[4][0])
        self.closure = .0005*(40-grip)

    def fixture(self):
        p = vision_plant(H4_MACRO, rgb_oh4=True, shape_target=self.shape, neighbor_shape=self.neighbor_shape)
        if self.shape == 'hexagon':
            addr = int(p.model.joint('vial_red_free').qposadr[0])
            half = np.radians(self.prism_deg)/2
            p.model.qpos0[addr+3:addr+7] = [np.cos(half), 0, 0, np.sin(half)]
        return p

    def execute(self, *, place=False, sites=None):
        p = self.fixture()
        bench = Workbench(p, wrist_profile=H4_MACRO, conditions=self.conditions, texture=self.texture)
        if sites is None:
            sites = [(-162, -242), (-98, -270)]
        index = int((self.shape == 'cylinder') != self.swap)
        addr = int(p.model.joint('vial_green_free').qposadr[0])
        p.model.qpos0[addr:addr+2] = np.array(sites[1-index])/1000
        offset = np.array(sites[index])+[160, 240]
        return self.run_pick(bench, offset, sites[index], addr, sites[1-index], place=place)

    def run_pick(self, bench, offset, site, addr, neighbor_xy, *, place, body='vial_red',
                 destination=None, disturbance=None):
        p = bench.plant
        images = []
        ranges, sensors, tools = [], [], []
        from h3_grasp import registered_grid
        from surface_history import SurfaceHistory
        history = SurfaceHistory()
        clouds, history_counts, near_masks = [], [], []
        latest = {}

        def record(event, image, zones):
            from workbench_vision import feedback_frames_mm
            wrist, tcp = feedback_frames_mm(p.read_sensors())
            images.append(image.copy())
            ranges.append(zones.copy())
            sensors.append(wrist @ bench.cal['range']['wrist_from_sensor'])
            tools.append(tcp.copy())
            cloud = registered_grid(zones, bench.rays['hand_tof'], sensors[-1])
            clouds.append(cloud)
            points = cloud.reshape(-1, 3)
            stamp = round(event['time_s']*1e6)
            latest.update(history.update(stamp, points, tcp[:3, 3], np.ones(len(points), np.uint8)))
            near = np.zeros(zones.size, bool)
            near[latest['tool_region_indices']] = True
            near_masks.append(near.reshape(zones.shape))
            ages = latest['surface_age_us']
            history_counts.append((len(ages), np.count_nonzero(ages)))
        # The projected 24 mm cylinder is about 55 pixels wide in the H4
        # crop. Require a solid interior at 1/5 width to reject narrow
        # bridges to similarly shaded table pixels during the carry.
        watch = Watch(bench, record,
                      interior_px=11 if self.station is None and (self.shape == 'cylinder' or self.estimate_box) else 3)
        rows = []
        report = dict(shape=self.shape, swap=self.swap, success=False)
        if self.station is not None:
            report.update(station=self.station, fixture_shape=self.shape, neighbor=self.neighbor_shape, shape=None)
            self.shape = None
        try:
            # survey supplies the grasp waypoints instead of the fixed vial fitter.
            def survey(view, waypoints):
                if disturbance is None:
                    self.survey(view, waypoints)
                else:
                    self.survey(view, waypoints, disturbance)
                if self.station is not None:
                    report.update(shape=self.shape, strategy='flat' if self.flat_grasp else 'radial',
                                  grasp_raise_mm=self.grasp_raise)
                    if self.shape == 'cylinder' or self.station == 'flat-first':
                        from vial_retention import Retention
                        # Use the same near-field interior and depth checks
                        # for all shapes carried over same-tone neighbors.
                        watch.monitor = Retention(30, interior_px=11)
                if self.measure_height:
                    fit = self.found['box']
                    watch.monitor.set_box(fit['size_mm'], self.height, np.radians(fit['refined_deg']))
                elif self.shape == 'hexagon':
                    watch.monitor.set_hexagon(np.radians(self.found[self.shape]['refined_deg']))

            # Integrate contact at 1 ms for single and ordered transfers.
            # Keep controller and camera cadence unchanged.
            self.contact_substeps = 2
            report['contact_substeps'] = self.contact_substeps
            for row in trial(bench, *offset, guided=False, survey=survey, monitor=watch,
                             contact_substeps=self.contact_substeps,
                             resume=self.remaining is not None, target_geom=body+'_geom'):
                rows.append(sample(p, row[0], body))
            if place:
                from shape_transfer import deliver, GOAL
                deliver(self, bench, watch, rows, report, GOAL if destination is None else destination,
                        body, history=history, latest=latest, clouds=clouds, tools=tools)
        except (Rejected, UncertainGrip) as exc:
            report['reason'] = str(exc)
        if rows:
            self.frames.update({k: np.array([r[k] for r in rows]) for k in rows[0]})
            a = self.frames
            drift = np.linalg.norm(a['qpos'][:, addr:addr+2]*1000-neighbor_xy, axis=1).max()
            lift = a['vial_mm'][min(79, len(rows)-1), 2]-a['vial_mm'][0, 2]
            report.update(lift_mm=float(lift), neighbor_drift_mm=float(drift),
                          position_error_mm=float(np.linalg.norm(np.array(self.found[self.shape]['xy'])-a['vial_mm'][0,:2])),
                          target_shift_mm=float(np.linalg.norm(a['vial_mm'][0,:2]-site)),
                          corrected='confirm_t' in self.frames)
            report['success'] = bool(len(rows) == (240 if place else 80) and lift >= 70 and drift <= 1
                and (not place or report.get('delivered', False))
                and (a['contacts'][(a['phase'] >= 4) & (a['phase'] <= 8)] == 2).all() and not a['vial_collision'].any()
                and watch.events and watch.events[-1]['state'] == 'consistent' and not watch.interrupted)
        report.update(backup_confirmed='backup_confirmed_t' in self.frames,
                      survey_attempts=self.frames.get('survey_attempts', 0),
                      fits=getattr(self, 'found', {}), rays=getattr(self, 'count', 0),
                      residual_mm=getattr(self, 'error', None), wrist_samples=len(images))
        if self.shape == 'hexagon':
            report['fixture_deg'] = self.prism_deg
            fit = report['fits'].get(self.shape, {})
            if 'refined_deg' in fit:
                report['face_error_deg'] = abs((fit['refined_deg']-self.prism_deg+30)%60-30)
        self.frames.update(wrist=np.array(images), retention=json.dumps(watch.events))
        if ranges:
            rays = bench.rays['hand_tof']
            self.frames.update(wrist_t=np.array([e['time_s'] for e in watch.events]),
                               wrist_zones=np.stack(ranges), base_from_tof_mm=np.stack(sensors),
                               base_from_tcp_mm=np.stack(tools), tof_rays=rays,
                               wrist_cloud_mm=np.stack(clouds), wrist_tool_region=np.stack(near_masks),
                               surface_total_and_prior=np.asarray(history_counts),
                               **{'last_'+key:value for key,value in latest.items()})
        if self.station is not None:
            self.shape = report['fixture_shape']
            report['success'] &= report['shape'] == self.shape
        return report, self.frames


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('shape', choices=('box', 'cylinder', 'hexagon', 'triangle'))
    parser.add_argument('--neighbor', choices=('box', 'cylinder', 'hexagon'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--swap', action='store_true')
    parser.add_argument('--place', action='store_true')
    parser.add_argument('--prism-deg', type=float, default=0.)
    parser.add_argument('--flat-grasp', action='store_true', help='Require measured jaw patch and use its angle and width')
    parser.add_argument('--auto-station', choices=('low-x', 'high-x'),
                        help='Choose grip from images. Positional shape sets the fixture for scoring only.')
    args = parser.parse_args()
    if (args.neighbor or args.shape == 'triangle') and not args.auto_station:
        parser.error('Mixed fixtures and unsupported triangles require --auto-station')
    if args.auto_station:
        if args.flat_grasp or args.swap:
            parser.error('Station selection replaces --swap and --flat-grasp')
        args.swap = (args.shape == 'cylinder') != (args.auto_station == 'high-x')
    task = ShapeLift(args.shape, args.swap, prism_deg=args.prism_deg)
    task.station = args.auto_station
    task.neighbor_shape = args.neighbor
    task.flat_grasp = args.flat_grasp
    report, frames = task.execute(place=args.place)
    print(json.dumps(report, allow_nan=False))
    with args.output.open('xb') as stream:
        np.savez_compressed(stream, **frames, report=json.dumps(report, allow_nan=False))
    raise SystemExit(0 if report['success'] else 1)
