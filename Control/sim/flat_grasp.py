"""Offline proposals for stationary upright convex parts, with one measured face.
Stereo constrains the opposite extent. It cannot prove hidden face contact.
"""
import numpy as np
from box_geometry import rotation, top_plane, edges
from search_tasks import Rejected
from vial_stereo import _regions, _plane
from shape_tasks import object_view


class NeedView(Rejected):
    """A single view lacks a well sampled vertical face."""


def face(points):
    """Fit a vertical side in the tested approach sector without a shape label."""
    if len(points) < 20 or not np.isfinite(points).all():
        raise Rejected('Insufficient side cloud')
    proposals = []
    for angle in range(-15, 16):
        u, v = (points[:, :2] @ rotation(np.deg2rad(angle))).T
        for sign in (-1, 1):
            edge = np.percentile(sign*u, 98)
            if not 10 <= edge <= 16:
                continue
            keep = (abs(sign*u-edge) <= .45) & (abs(v) <= 15)
            if keep.sum() < 10 or np.ptp(v[keep]) < 11:
                continue
            slope, offset = np.polyfit(v[keep], u[keep], 1)
            yaw = np.deg2rad(angle)-np.arctan(slope)
            if abs(np.rad2deg(yaw)) > 15:
                continue
            a, b = (points[:, :2] @ rotation(yaw)).T
            plane = offset/np.hypot(1, slope)
            # Include outliers across the central jaw patch to reject arcs.
            central = (abs(b) <= 6) & (sign*a > 8)
            if central.sum() < 8 or np.ptp(points[central, 2]) < 8:
                continue
            if not all(np.any(central & (b >= start) & (b < start+3))
                       for start in (-6, -3, 0, 3)):
                continue
            err = np.percentile(abs(a[central]-plane), 95)
            if err <= .35 and (sign*(a-plane)).max() <= .7:
                proposals.append((keep.sum(), -err, yaw, plane))
    if not proposals:
        raise NeedView('No supported flat jaw face')
    count, negative_error, yaw, plane = max(proposals)
    return yaw, plane, int(count), float(-negative_error)


def contour(image, mask, k, pose, center, height):
    candidates = []
    for tone, uv in _regions(image):
        base = _plane(uv, k, pose)
        mid = base+(pose[:2, 3]-base)*height/(2*pose[2, 3])
        if np.linalg.norm(mid-center) <= 6:
            if np.any((uv < 20) | (uv >= np.array(image.shape[::-1])-20)):
                raise Rejected('Clipped contour')
            candidates.append(edges(object_view(image, tone, uv, k, pose), mask))
    if len(candidates) != 1 or len(candidates[0]) < 24:
        raise Rejected('Missing or ambiguous stereo contour')
    return candidates[0]


def edge_extent(samples, plane, pixel_mm, face_residual=0.):
    extent = float(np.median(samples))
    if np.percentile(abs(samples-extent), 90) <= 1.5:
        return extent
    # A rasterized flat edge can alternate between adjacent pixel columns.
    # All pixel intervals must share one edge consistent with the measured
    # ToF plane within its observed residual. Never widen the pixel intervals.
    half = min(1.5, pixel_mm/2)
    lo, hi = samples.max()-half, samples.min()+half
    if not (0 <= face_residual <= .35 and lo <= hi and
            lo-face_residual <= abs(plane) <= hi+face_residual):
        raise Rejected('Irregular opposing contour')
    return float((samples.min()+samples.max())/2)


def propose(grid, center, stereo, masks, cal):
    """Only registered range, selected XY, stereo images and calibration enter."""
    center = np.asarray(center, float)
    height, top_count = top_plane(grid, center)
    points = grid.reshape(-1, 3)-np.r_[center, 0.]
    side = points[(points[:, 2] > 3) & (points[:, 2] < height-3)
                  & (np.linalg.norm(points[:, :2], axis=1) < 26)]
    yaw, plane, count, error = face(side)
    rot = rotation(yaw)
    left = cal['base_from_left']
    far = []
    for i, pose in enumerate((left, left @ np.linalg.inv(cal['right_from_left']))):
        samples = contour(stereo[i], masks[i], np.asarray(cal['K_left']), pose, center, height)
        ray = samples[:, 2:] @ rot
        bottom = (samples[:, :2]-center) @ rot - 25*ray
        top = bottom + height*ray
        # Bound horizontal extent by intersecting edge rays with the
        # measured height interval of the upright object.
        sign = np.sign(plane)
        near = np.minimum(sign*bottom[:, 0], sign*top[:, 0]).max()
        other = np.minimum(-sign*bottom[:, 0], -sign*top[:, 0])
        if abs(near-abs(plane)) > 1.5:
            raise Rejected('Wrist face disagrees with stereo')
        # Use the edge across the jaw patch, rather than the most extreme
        # pixel. The active endpoint depends on the direction of the ray.
        along = np.where(-sign*ray[:, 0] > 0, bottom[:, 1], top[:, 1])
        patch = (abs(along) <= 7) & (other > 8)
        if patch.sum() < 5 or np.ptp(along[patch]) < 8:
            raise Rejected('Too little opposing edge')
        # Back-project a column at this face, including the camera tilt.
        # Use the smaller footprint at the top of the upright part.
        top_pose = pose.copy()
        top_pose[2, 3] -= height
        k = np.asarray(cal['K_left'])
        goal = np.r_[center-plane*rot[:, 0], 0.]
        pixel = k @ top_pose[:3, :3].T @ (goal-top_pose[:3, 3])
        uv = pixel[:2]/pixel[2] + np.array([[-.5,0],[.5,0]])
        span = _plane(uv, k, top_pose) @ rot[:, 0]
        pixel_mm = abs(span[1]-span[0])
        extent = edge_extent(other[patch], plane, pixel_mm, error)
        far.append(extent)
    if abs(far[0]-far[1]) > 1 or abs(np.mean(far)-abs(plane)) > 1:
        raise Rejected('Uncertain opposing support')
    width = float(abs(plane)+np.mean(far))
    if not 22 <= width <= 30:
        raise Rejected('Unsupported closing width')
    return dict(yaw_deg=float(np.rad2deg(yaw)), width_mm=width, height_mm=height,
                plane_mm=float(plane), far_mm=far, face_returns=count,
                error_mm=error, top_returns=top_count)


def inspect_patch(bench, hover, center, frames, *, scan_only=False):
    """Static workbench only. Return to hover after a short second look."""
    import mujoco as mj
    from h3_grasp import wrist_points
    p = bench.plant
    m, d = p.model, p.data

    def capture(prefix):
        left, lm = bench.cast('overhead_cam')
        right, rm = bench.cast('overhead_right_cam')
        grid = wrist_points(bench)
        frames[prefix+'_t'] = d.time
        frames[prefix+'_grid'] = grid
        frames[prefix+'_eyes'] = np.stack((left, right))
        frames[prefix+'_masks'] = np.stack((lm, rm))
        return grid, (left, right), (lm, rm)

    first, eyes, masks = capture('flat')
    if not scan_only:
        try:
            fit = propose(first, center, eyes, masks, bench.cal)
            return dict(fit, views=1)
        except NeedView:
            pass
    q = np.radians(hover)
    delta = np.deg2rad(2.5)
    if q[0]+delta > m.jnt_range[0, 1]:
        raise Rejected('Inspection exceeds approach arc')
    trace = []
    for outbound in (True, False):
        for i in range(300):
            u = min((i+1)/200, 1.)
            blend = u*u*(3-2*u)
            d.ctrl[:] = np.r_[q, 0.]
            d.ctrl[0] += delta*(blend if outbound else 1-blend)
            d.ctrl[:7] += d.qfrc_bias[p._dof_adr]/m.actuator_gainprm[:7, 0]
            mj.mj_step(m, d)
            if i % 25 == 24:
                trace.append(d.qpos.copy())
        mj.mj_forward(m, d)
        if outbound:
            extra = wrist_points(bench)
            frames.update(scan_grid=extra, scan_t=d.time)
    frames['scan_qpos'] = np.array(trace)
    last, fresh, blocked = capture('return')
    # Check stereo target contours again at the original pose. Do not
    # combine moving objects across this deliberately slow static scan.
    left = bench.cal['base_from_left']
    height, _ = top_plane(last, center)
    for i, pose in enumerate((left, left @ np.linalg.inv(bench.cal['right_from_left']))):
        args = (np.asarray(bench.cal['K_left']), pose, center, height)
        old = contour(eyes[i], masks[i], *args)
        new = contour(fresh[i], blocked[i], *args)
        if np.linalg.norm(old[:, :2].mean(0)-new[:, :2].mean(0)) > .5:
            raise Rejected('Target contour changed during inspection')
    if scan_only:
        return np.vstack((last, extra))
    fit = propose(np.vstack((last, extra)), center, fresh, blocked, bench.cal)
    return dict(fit, views=2)
