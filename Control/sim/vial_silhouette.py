"""Offline image evidence for a known upright 28 x 50 mm vial on z=0."""

import cv2
import numpy as np


def silhouette(image, mask, k, base_from_camera, reference=(-160., -240.)):
    """Infer XY from the projected shape. Never reads scene IDs or range."""
    pose = np.asarray(base_from_camera)
    k = np.asarray(k)
    if image.dtype != np.uint8 or mask.dtype != bool or mask.shape != image.shape:
        raise ValueError("Expected mono8 and matching invalid-pixel mask")
    home = np.asarray(reference, float)
    phase = np.arange(96) * np.pi / 48
    rim = 14 * np.column_stack((np.cos(phase), np.sin(phase)))
    cylinder = np.column_stack((np.tile(rim, (2, 1)), np.repeat([0.0, 50.0], 96)))

    def project(points):
        uv = (points - pose[:3, 3]) @ pose[:3, :3] @ k.T
        if np.any(uv[:, 2] <= 0):
            raise ValueError("Vial search behind camera")
        return uv[:, :2] / uv[:, 2:]

    def outline(center):
        return cv2.convexHull(project(cylinder + [*center, 0]).astype("f"))

    def centroid(center):
        m = cv2.moments(outline(center))
        return np.array([m["m10"], m["m01"]]) / m["m00"]

    x, y = np.rint(centroid(home)).astype(int)
    radius = int(np.ceil(np.max(abs(outline(home) - [x, y])) * 2.5))
    if min(x, y, image.shape[1] - x - 1, image.shape[0] - y - 1) < radius:
        return
    roi = np.s_[y - radius : y + radius + 1, x - radius : x + radius + 1]
    im = image[roi]
    valid = ~mask[roi]
    n = max(1, radius // 24)
    seed = np.s_[radius - n : radius + n + 1, radius - n : radius + n + 1]
    if not valid[seed].all():
        return
    tone = np.median(im[seed])
    region = ((abs(im.astype(float) - tone) <= 6) & valid).astype("uint8")
    clean = cv2.morphologyEx(region, cv2.MORPH_OPEN, np.ones((3, 3), "uint8"))
    _, labels, _, centers = cv2.connectedComponentsWithStats(clean)
    label = labels[radius, radius]
    if not label:
        return
    origin = np.array([x - radius, y - radius])
    observed = centers[label] + origin
    center = home.copy()
    for _ in range(4):
        uv = centroid(center)
        jac = np.column_stack([centroid(center + axis) - uv for axis in np.eye(2)])
        if np.linalg.cond(jac) > 5:
            return
        center += np.linalg.solve(jac, observed - uv)
    # A jaw can hide part of the outline and bias its centroid. For each
    # sampled pixel, intersect its ray with the horizontal planes bounding
    # the vial. It hits the cylinder iff that segment passes within 14 mm.
    stride = max(1, radius // 30)
    v, u = np.mgrid[: im.shape[0] : stride, : im.shape[1] : stride]
    rays = np.column_stack(
        (u.ravel() + origin[0], v.ravel() + origin[1], np.ones(u.size))
    )
    rays = np.einsum("ij,nj->ni", pose[:3, :3] @ np.linalg.inv(k), rays)
    if pose[2, 3] <= 50 or np.any(rays[:, 2] >= 0):
        return
    slope = rays[:, :2] / rays[:, 2, None]
    bottom = pose[:2, 3] - pose[2, 3] * slope
    delta = 50 * slope
    sq = np.maximum(np.sum(delta**2, axis=1), 1e-12)
    use = valid[v, u].ravel()
    seen = (labels[v, u] == label).ravel()

    def score(xy):
        dx, dy = (xy - bottom).T
        t = np.clip((dx * delta[:, 0] + dy * delta[:, 1]) / sq, 0, 1)
        hit = (dx - t * delta[:, 0]) ** 2 + (dy - t * delta[:, 1]) ** 2 <= 14**2
        if not hit.any() or np.count_nonzero(hit & use) < 0.55 * hit.sum():
            return 0.0
        return np.count_nonzero(hit & seen) / np.count_nonzero((hit & use) | seen)

    steps = np.array([(i, j) for i in (0, -1, 1) for j in (0, -1, 1)])
    for scale in (2.0, 1.0, 0.5, 0.25, 0.125):
        candidates = center + steps * scale
        center = candidates[np.argmax([score(c) for c in candidates])]
    overlap = score(center)
    if np.linalg.norm(center - home) <= 12 and overlap >= 0.85:
        return center, overlap


def consensus(views, tof):
    """Three images at the final grid time. One vote per optical station and range."""
    if len(views) != 3 or any(view is None for view in views) or tof is None:
        return
    centers = np.asarray([view[0] for view in views] + [tof])
    if centers.shape != (4, 2) or not np.isfinite(centers).all():
        return
    if np.max(np.linalg.norm(centers[:, None] - centers[None, :], axis=2)) > 1.0:
        return
    return (centers[:2].mean(axis=0) + centers[2] + centers[3]) / 3
