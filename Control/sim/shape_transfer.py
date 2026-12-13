"""Offline delivery of a selected shape to a calibrated, empty workbench tray."""
import numpy as np

from h4_place import assess, sample, transfer, UncertainGrip
from oh4_rgb import ColorTrack, classify, release_ready
from search_tasks import clear_patch, Rejected
from shape_tasks import overlap, object_view
from vial_stereo import _plane, _regions

GOAL = np.array([196., -240., 8.])


def exclude_stationary(image, reference):
    """Remove only unchanged red pixels from the previous verified tray view."""
    r, g, b = reference.astype(np.int16).transpose(2, 0, 1)
    background = (r >= 80) & (r - np.maximum(g, b) >= 50)
    image[background & (image == reference).all(axis=2)] = 0


def tray_fit(left, right, masks, cal, shape, half=(13, 16), height=50., destination=GOAL):
    """Estimate XY and in-plane rotation using both projected silhouettes."""
    k = np.asarray(cal['K_left'])
    pose = cal['base_from_left'].copy()
    pose[2, 3] -= destination[2]
    second = pose @ np.linalg.inv(cal['right_from_left'])
    results = []
    offsets = np.mgrid[-2:3, -2:3].reshape(2, -1).T
    for tone, l in _regions(left):
        bottom = _plane(l, k, pose)
        xy = bottom+(pose[:2, 3]-bottom)*height/2/pose[2, 3]
        if np.linalg.norm(xy-destination[:2]) > 25:
            continue
        # A same-color distractor can share the epipolar row. Bound
        # disparity by the calibrated tray depth before testing uniqueness.
        uv = k @ second[:3, :3].T @ (np.r_[xy, height/2] - second[:3, 3])
        candidates = [(g,r) for g, r in _regions(right) if abs(tone-g) <= 6 and
                      abs(l[1]-r[1]) < 4 and l[0] > r[0]
                      and np.linalg.norm(r-uv[:2]/uv[2]) <= 5]
        if len(candidates) != 1:
            continue
        right_tone, r = candidates[0]
        if any(np.any((p < 20) | (p >= [620, 460])) for p in (l, r)):
            continue
        views = [object_view(left, tone, l, k, pose), object_view(right, right_tone, r, k, second)]
        yaw = 0
        for scale, step in ((3, 15), (1, 5), (.35, 2), (.12, 1)):
            angles = [0] if shape == 'cylinder' else (
                range(0, 180, 15) if step == 15 else yaw+step*np.arange(-2, 3))
            best = -1
            choices = xy+offsets*scale
            for angle in angles:
                c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
                rot = np.array([[c, -s], [s, c]])
                scores = np.stack([overlap((base@rot, (ray@rot)*(height/50), visible, ids),
                                           choices@rot, shape, mask, half)
                                   for (base, ray, visible, ids), mask in zip(views, masks)])
                j = scores.mean(axis=0).argmax()
                quality = scores[:, j].mean()
                if quality > best:
                    best, xy, yaw, eyes = quality, choices[j], angle, scores[:, j]
        if min(eyes) >= .88:
            results.append(xy)
    return np.array(results).reshape(-1, 2)


def landing_guard(destination, radius, now_us, exposure_us, latest, cloud, tcp):
    """Simulated tray veto only. Repeated support plus a live obstacle check.

    Provisional limits for 15 Hz H4, 4 mm cells and a calibrated flat tray.
    An unobserved patch cannot authorize descent. This does not test the
    rest of the approach path or replace the RGB and retention checks.
    """
    if exposure_us is None or not 0 <= now_us-exposure_us <= 75000:
        return dict(reason='Stale landing observation')
    relative = latest['surface_history_mm'] - destination
    ages = latest['surface_age_us'] + (now_us-exposure_us)
    recent = relative[(ages <= 500000) & (ages >= 0) &
                      ((latest['surface_source_mask'] & 6) != 0)]
    current = cloud.reshape(-1, 3)
    current = current[np.isfinite(current).all(axis=1) &
                      (np.linalg.norm(current-tcp, axis=1) > 60)] - destination
    def crop(x):
        return x[np.linalg.norm(x[:, :2], axis=1) <= radius]
    live, repeated = crop(current), crop(recent)
    elevated = int(np.sum(repeated[:, 2] > 4))
    immediate = int(np.sum(live[:, 2] > 4))
    result = dict(radius_mm=float(radius), exposure_us=exposure_us, decision_us=now_us,
                  raised_cells=elevated, raised_live_rays=immediate, cells=len(repeated))
    if elevated or immediate:
        return dict(result, reason='Raised landing obstruction')
    support = repeated[abs(repeated[:, 2]) <= 2, :2]
    if not len(support) or not np.any(abs(live[:, 2]) <= 2):
        return dict(result, reason='Missing landing support')
    grid = np.arange(-int(radius//4), int(radius//4)+1)*4
    probes = crop(np.array(np.meshgrid(grid, grid)).reshape(2, -1).T)
    gap = np.linalg.norm(probes[:, None]-support, axis=2).min(axis=1).max()
    return dict(result, gap_mm=float(gap), reason='Unobserved landing patch' if gap > 6 else None)


def deliver(task, bench, watch, rows, report, destination=GOAL, body='vial_red', *,
            history, latest, clouds, tools):
    p = bench.plant
    cal = bench.cal
    if not clear_patch(*bench.cast('oh4_rgb'), cal['rgb'], destination):
        raise Rejected('Landing area obstructed')
    track = ColorTrack(bench)
    half = np.asarray(task.found[task.shape].get('size_mm', [26, 32]))/2
    if task.shape == 'box':
        track.half_extent_mm = np.array([np.linalg.norm(half)]*2+[task.height/2])
    elif task.shape == 'hexagon':
        track.half_extent_mm = np.array([14/np.cos(np.pi/6)]*2+[task.height/2])
    # Only the tray half of the calibrated crop can confirm delivery.
    # The other pickup object has exactly the same color.
    def tray_only(image):
        if task.remaining is not None:
            exclude_stationary(image, task.previous_tray[120:360, 160:480])
        image[:, :160] = 0
    gate = lambda: release_ready(p.data.time, track.events, watch.events)
    # The higher radial preload reduces vertical slip during transport.
    # Seat these parts at the same commanded height as the prism.
    radial = task.station == 'flat-first' and task.shape == 'cylinder'
    landing_offset = .35 if radial or task.shape == 'hexagon' else .5
    def check_landing():
        radius = max(18., np.linalg.norm(half)) if task.shape == 'box' else 18.
        decision = landing_guard(destination, radius, round(p.data.time*1e6), history.last,
                                 latest, clouds[-1] if clouds else None,
                                 tools[-1][:3, 3] if tools else None)
        report['landing_guard'] = decision
        if decision['reason']:
            raise UncertainGrip(decision['reason'])

    try:
        for phase in transfer(p, watch, authorize_release=gate, destination=destination,
                              before_descent=check_landing,
                              lifted=task.lifted, closure=task.closure, height=task.height,
                              landing_offset_mm=landing_offset, grasp_raise_mm=task.grasp_raise,
                              contact_substeps=task.contact_substeps):
            rows.append(sample(p, phase, body))
            if phase == 8:
                predicted = p.data.site('tcp_site').xpos*1000 - [0, 0, task.height/2-10+task.grasp_raise]
                if track.capture(phase, predicted, filter_detection=tray_only) != 'matched':
                    raise UncertainGrip('Unconfirmed shape bearing')
    finally:
        report['landing_observations'] = track.events
        task.frames['landing_rgb'] = np.array(track.images)
    left, lm = bench.cast('overhead_cam')
    right, rm = bench.cast('overhead_right_cam')
    rgb, blocked = bench.cast('oh4_rgb')
    xy = tray_fit(left, right, (lm, rm), cal, task.shape, half, task.height, destination)
    task.frames.update(tray_left=left, tray_right=right, tray_rgb=rgb, tray_xy=xy)
    data = {k: np.array([r[k] for r in rows]) for k in rows[0]}
    score = assess(dict(data, tray_xy=xy), destination)
    score['checks']['faceplate_clear'] = not data['plate_hit'].any()
    score['success'] = score['success'] and score['checks']['faceplate_clear']
    color = len(xy) == 1 and classify(rgb, blocked, cal['rgb'], [*xy[0], destination[2]+task.height/2]) == 'red'
    report.update(delivered=bool(score['success'] and color), checks=dict(score['checks'], color=color),
                  placement_error_mm=score['placement_error_mm'], tray_xy_mm=xy.tolist())
