"""Stereo fitting of upright workpieces using normalized height coordinates."""
import numpy as np

from search_tasks import Rejected


class SparseFace(Rejected):
    """Neither long face has enough spatial support to estimate its angle."""


def top_plane(grid, xy):
    """Require a flat, spatially supported patch around the observed center."""
    points = grid.reshape(-1, 3)
    # Stay inside the 22 mm minimum accepted width while covering
    # enough of the top in the foreshortened wrist view.
    patch = points[np.isfinite(points).all(axis=1) &
                   (np.linalg.norm(points[:, :2]-xy, axis=1) <= 11)]
    if len(patch) < 10 or np.linalg.eigvalsh(np.cov(patch[:, :2].T)).min() < 4:
        raise Rejected('Insufficient top surface')
    z = float(np.median(patch[:, 2]))
    if not 39 <= z <= 61 or np.percentile(abs(patch[:, 2]-z), 95) > .8:
        raise Rejected('Unsupported or mixed top surface')
    return z, len(patch)


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def refine_face(points, center, size, yaw):
    """Estimate the long face normal from registered H4 side returns."""
    local = (points-center) @ rotation(yaw)
    half = np.asarray(size)/2
    # Exclude corners and never regress across two opposing faces.
    estimates = []
    supported = False
    for sign in (-1, 1):
        face = local[(abs(local[:, 0]-sign*half[0]) <= 1) &
                     (abs(local[:, 1]) < half[1]-1)]
        if len(face) < 10 or np.ptp(face[:, 1]) < .6*size[1]:
            continue
        supported = True
        slope, offset = np.polyfit(face[:, 1], face[:, 0], 1)
        residual = face[:, 0]-slope*face[:, 1]-offset
        correction = -np.arctan(slope)
        if np.percentile(abs(residual), 95) <= .5 and abs(correction) <= np.radians(3):
            estimates.append((yaw+correction, len(face)))
    if not supported:
        raise SparseFace('Insufficient long-face coverage')
    if len(estimates) != 1:
        raise Rejected('Insufficient or conflicting long-face evidence')
    return estimates[0]


def edges(view, mask):
    base, ray, inside, indices = view
    valid = ~mask.ravel()[indices]
    features = np.concatenate((base+25*ray, ray), axis=-1)
    samples = []
    for axis in (0, 1):
        a, b = (slice(None, -1), slice(None)), (slice(1, None), slice(None))
        if axis:
            a, b = a[::-1], b[::-1]
        use = valid[a] & valid[b] & (inside[a] != inside[b])
        samples.append(.5*(features[a][use]+features[b][use]))
    return np.vstack(samples)


def cylinder_edges(views, masks, center, box_center, box):
    """Check tangent rays against a known 24 × 50 mm cylinder and the free box fit."""
    params = np.r_[box_center, np.array(box['size_mm'])/2, np.radians(box['yaw_deg'])]
    errors = []
    for view, mask in zip(views, masks):
        samples = edges(view, mask)
        if len(samples) < 20:
            raise Rejected('Insufficient visible cylinder contour')
        offset, direction = samples[:, :2]-center, samples[:, 2:]
        along = -(offset*direction).sum(axis=1)/np.maximum((direction**2).sum(axis=1), 1e-9)
        closest = offset + direction*np.clip(along, -25, 25)[:, None]
        radial = abs(np.linalg.norm(closest, axis=1)-12)
        rectangular = abs(distance(params, samples))
        if not (np.percentile(radial, 95) <= 1.5 and radial.mean() < .75*rectangular.mean()):
            raise Rejected('Cylinder contour inconsistent across stereo views')
        errors.append([float(radial.mean()), float(rectangular.mean())])
    return errors


def distance(params, samples):
    # In the object's frame each ray sweeps a line segment across the
    # footprint. Test separation along both box axes and the segment normal.
    x, y, w, h, yaw = params
    r = rotation(yaw)
    u, v = ((samples[:, :2]-[x, y])@r).T
    a, b = (samples[:, 2:]@r).T
    normal = (abs(u*b-v*a)-w*abs(b)-h*abs(a))/np.maximum(np.hypot(a, b), 1e-9)
    return np.maximum(np.maximum(abs(u)-w-25*abs(a), abs(v)-h-25*abs(b)), normal)


def estimate(views, masks, center, height=50., *, supported_only=False):
    from shape_tasks import overlap
    # Normalize z to [0, 50] for the contour and ray intersection routines.
    views = [(base, ray*(height/50), visible, ids) for base, ray, visible, ids in views]
    outlines = [edges(view, mask) for view, mask in zip(views, masks)]
    if min(map(len, outlines)) < 20:
        raise Rejected('Insufficient visible contour')
    points = np.vstack(outlines)
    lo = np.r_[center-8, 9, 9, -np.pi/2]
    hi = np.r_[center+8, 19, 19, np.pi/2]
    proposals = []
    for initial in np.deg2rad([-60, -30, 0, 30, 60]):
        p = np.r_[center, 14., 14., initial]
        for _ in range(15):
            err = distance(p, points)
            jac = np.stack([(distance(p+d, points)-err)/step for d, step in
                            zip(np.diag([.01]*4+[.001]), [.01]*4+[.001])], axis=1)
            scale = 1/np.sqrt(1+(err/1.2)**2)
            delta, _, rank, _ = np.linalg.lstsq(jac*scale[:, None], -err*scale, rcond=None)
            if rank != 5:
                break
            updated = np.clip(p+delta, lo, hi)
            if supported_only:
                # Compare the cylinder with a graspable rectangular alternative.
                # The two planar half-sizes may exchange axes as the yaw changes.
                short, long = np.argsort(updated[2:4])+2
                updated[short] = np.clip(updated[short], 11., 15.)
                updated[long] = np.clip(updated[long], updated[short]+1.5, 18.)
            change = np.linalg.norm(updated-p)
            p = updated
            if change < 1e-4:
                break
        if rank != 5:
            continue
        r = rotation(p[4])
        eyes = np.array([overlap((base@r, ray@r, visible, ids), p[None, :2]@r,
                                 'box', mask, p[2:4])[0]
                         for (base, ray, visible, ids), mask in zip(views, masks)])
        proposals.append((np.mean(np.log1p(distance(p, points)**2)), p, eyes))
    if not proposals:
        raise Rejected('Underconstrained box')
    _, p, scores = min(proposals, key=lambda item: item[0])
    if p[2] > p[3]:
        p[2:4] = p[2:4][::-1]
        p[4] += np.pi/2
    return p[:2], scores, dict(size_mm=(2*p[2:4]).tolist(), yaw_deg=float((np.degrees(p[4])+90)%180-90))
