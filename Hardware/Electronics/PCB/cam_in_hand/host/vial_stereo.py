"""Offline H4 diagnostic. Fit an upright 28 x 50 mm vial on base Z=0.

This is model-assisted stereo, not a disparity measurement. The flat-region
detector targets simulated monochrome imagery. No color identities or scene
positions enter the fit. Never use these hypotheses as control observations.
"""
import cv2
import numpy as np


def _regions(image):
    # Open flat interiors before grouping, to suppress textured tabletop pixels.
    kernel = np.ones((3, 3), np.uint8)
    span = cv2.morphologyEx(image, cv2.MORPH_GRADIENT, kernel)
    # Permit a small noise floor but stop at coherent edges and texture.
    slope = cv2.Sobel(image, cv2.CV_16S, 1, 0)
    vertical = cv2.Sobel(image, cv2.CV_16S, 0, 1)
    flat = (span <= 6) & (np.abs(slope)+np.abs(vertical) <= 32)
    _, labels, stats, centers = cv2.connectedComponentsWithStats(flat.astype(np.uint8))
    for i, (x, y, w, h, n) in enumerate(stats[1:], 1):
        if 55 <= n <= 400 and min(w, h) >= 7 and max(w, h) <= 28:
            crop = np.s_[y:y+h, x:x+w]
            samples = image[crop][labels[crop] == i]
            tone = float(np.median(samples))
            if np.mean(abs(samples-tone) <= 5) >= .90:
                yield tone, centers[i]


def _plane(uv, K, pose):
    rays = (uv - K[:2, 2]) / K.diagonal()[:2] @ pose[:3, :2].T + pose[:3, 2]
    return pose[:2, 3] + rays[..., :2] * (-pose[2, 3] / rays[..., 2:])


def _view(image, gray, center, K, pose):
    u, v = center.round().astype(int)
    y, x = np.mgrid[v-19:v+20, u-19:u+20]
    uv = np.stack((x, y), -1)
    bottom = _plane(uv, K, pose)
    step = (pose[:2, 3] - bottom) / pose[2, 3]
    patch = image[y, x].astype(np.float32)
    distance = np.abs(patch - gray)
    kernel = np.ones((3, 3), np.uint8)
    core = cv2.morphologyEx((distance <= 5).astype(np.uint8), cv2.MORPH_OPEN, kernel)
    # Estimate noise inside the seed, away from its silhouette. Permit a
    # single boundary pixel of blur, without growing across a flat background.
    seed = patch[16:23, 16:23]
    sigma = 1.4826 * np.median(np.abs(seed - np.median(seed)))
    radius2 = (x-u)**2 + (y-v)**2
    contrast = np.median(distance[(radius2 >= 14**2) & (radius2 < 19**2)])
    # Low-contrast support surfaces can merge with the seed after dilation.
    limit = min(12., 5. + 4.*sigma) if contrast > 3*5 else 5.
    weak = cv2.morphologyEx((distance <= limit).astype(np.uint8), cv2.MORPH_OPEN, kernel)
    observed = (weak & cv2.dilate(core, kernel)).astype(bool)
    return bottom, step, observed, y*image.shape[1]+x


def _score(view, candidates, mask=None):
    bottom, step, observed, _ = view
    # Distance from candidate axis to each ray segment between Z=0 and 50.
    dx = candidates[:, 0, None, None] - bottom[..., 0]
    dy = candidates[:, 1, None, None] - bottom[..., 1]
    sx, sy = step[..., 0], step[..., 1]
    z = np.clip((dx*sx + dy*sy) / np.maximum(sx*sx + sy*sy, 1e-12), 0, 50)
    inside = (dx-z*sx)**2 + (dy-z*sy)**2 <= 14**2
    if mask is not None:
        inside &= ~mask.ravel()[view[3]]
    hits = (inside & observed).sum((1, 2))
    return hits / (inside | observed).sum((1, 2)), hits / max(1, observed.sum())


def _surface(view, xy, mask):
    bottom, step, observed, pixel = view
    delta = xy - bottom
    a = np.maximum((step*step).sum(-1), 1e-12)
    b = (delta*step).sum(-1)
    disc = b*b - a*((delta*delta).sum(-1) - 14**2)
    z = np.minimum(50, (b + np.sqrt(np.maximum(0, disc))) / a)
    points = bottom + z[..., None]*step
    keep = observed & ~mask.ravel()[pixel] & (disc >= 0) & (z >= 0)
    keep &= ((points-xy)**2).sum(-1) <= 14**2 + 1e-8
    return np.column_stack((points[keep], z[keep])), pixel[keep]


def _fits(left, right, mask, cal):
    K = np.asarray(cal['K_left'])
    pose = np.asarray(cal['base_from_left'])
    relative = np.asarray(cal['right_from_left'])
    # Mask is rectified. Only support the parallel, undistorted VGA rig here.
    if (left.shape != (480, 640) or right.shape != left.shape or mask.shape != left.shape
            or np.any(cal['D_left']) or np.any(cal['D_right'])
            or not np.allclose(K, cal['K_right']) or not np.allclose(relative[:3,:3], np.eye(3))
            or not np.allclose(relative[1:3,3], 0) or relative[0,3] >= 0
            or pose[2,3] <= 50 or pose[2,2] > -.8):
        return
    second = pose @ np.linalg.inv(relative)
    regions = list(_regions(right))
    offsets = np.mgrid[-2:3, -2:3].reshape(2, -1).T
    for gray, l in _regions(left):
        matches = [(g,r) for g, r in regions if abs(g-gray) <= 6 and abs(l[1]-r[1]) < 2 and l[0] > r[0]]
        if len(matches) != 1:
            continue
        right_gray, r = matches[0]
        if any(np.any((p < 20) | (p >= [620,460])) for p in (l, r)):
            continue
        views = [_view(left, gray, l, K, pose), _view(right, right_gray, r, K, second)]
        if mask.ravel()[views[0][3][views[0][2]]].any():
            continue
        bottom = _plane(l, K, pose)
        xy = bottom + (pose[:2,3] - bottom)*25/pose[2,3]
        for scale in (3., 1., .35, .12):
            candidates = xy + offsets*scale
            # Only the left arm mask is calibrated. Require the right image
            # to support the fit even when the arm hides part of the vial.
            l_iou, l_cover = _score(views[0], candidates, mask)
            r_iou, r_cover = _score(views[1], candidates)
            scores = np.column_stack((l_iou, r_iou))
            best = (l_iou + r_iou + l_cover + r_cover).argmax()
            xy = candidates[best]
        if (l_iou[best] >= .94 and r_iou[best] >= .55
                and min(l_cover[best], r_cover[best]) >= .96):
            yield (*xy, 25.), gray, scores[best], *_surface(views[0], xy, mask)


def vial_stereo(left, right, mask, cal):
    rows = list(_fits(left, right, mask, cal))
    return dict(
        scene_vial_centers_base_mm=np.array([r[0] for r in rows], float).reshape(-1, 3),
        scene_vial_gray=np.array([r[1] for r in rows], np.uint8),
        scene_vial_fit_iou=np.array([r[2] for r in rows], float).reshape(-1, 2),
        scene_vial_surface_base_mm=np.concatenate([r[3] for r in rows] + [np.empty((0, 3))]),
        scene_vial_surface_index=np.repeat(np.arange(len(rows), dtype=np.int32),
                                           [len(r[4]) for r in rows]),
        scene_vial_pixel=np.concatenate([r[4] for r in rows] + [np.empty(0, np.int32)]))


def check_vial_ranges(centers, origin, observed):
    """Offline silhouette hypothesis vs independent ToF. No dense depth writes.

    Predict the first ray contact with each closed upright 28 x 50 mm cylinder.
    Reject grazing/ambiguous assignments under four 1 mm lateral perturbations.
    Preserve signed errors even when a nearer unmodelled occluder intervenes.
    """
    shape = observed.shape[:2]
    owner = np.full(shape,-1,np.int32)
    expected = np.full(shape,np.nan)
    measured = np.linalg.norm(observed-origin,axis=-1)
    rays = np.zeros_like(observed,dtype=float)
    valid = np.isfinite(measured) & (measured>0)
    np.divide(observed-origin,measured[...,None],out=rays,where=valid[...,None])
    a = (rays[...,:2]**2).sum(axis=-1)
    dz = rays[...,2]

    def first(center):
        hit = np.full(shape,np.inf)
        delta = origin-center
        b = np.einsum('...i,i->...',rays[...,:2],delta[:2])
        disc = b*b-a*(np.dot(delta[:2],delta[:2])-14**2)
        for sign in (-1,1):
            d = (-b+sign*np.sqrt(np.maximum(0,disc)))/np.maximum(a,1e-12)
            side = (a>1e-12)&(disc>=0)&(d>0)&(abs(delta[2]+dz*d)<=25)
            hit[side] = np.minimum(hit[side],d[side])
            cap = np.zeros(shape)
            np.divide(sign*25-delta[2],dz,out=cap,where=abs(dz)>1e-9)
            radius2 = ((delta[:2]+rays[...,:2]*cap[...,None])**2).sum(axis=-1)
            end = (cap>0)&(radius2<=14**2)
            hit[end] = np.minimum(hit[end],cap[end])
        return hit

    if len(centers):
        distances = np.stack([first(c) for c in centers])
        best = distances.argmin(axis=0)
        nominal = distances.min(axis=0)
        stable = valid & np.isfinite(nominal) & ((distances<=nominal+3).sum(axis=0)==1)
        for i,c in enumerate(centers):
            for offset in ([1,0,0],[-1,0,0],[0,1,0],[0,-1,0]):
                alternate = first(c+offset)
                stable &= np.where(best==i,(alternate<=nominal+3)&(alternate>=nominal-3),
                                   alternate>nominal+3)
        owner[stable] = best[stable]
        expected[stable] = nominal[stable]
    return dict(scene_vial_range_index=owner,scene_vial_expected_mm=expected,
                scene_vial_range_error_mm=measured-expected)
