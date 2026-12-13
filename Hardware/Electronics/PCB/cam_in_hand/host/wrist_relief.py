"""Local tabletop relief from a single time-gated wrist range observation.

Only for level workspaces in base coordinates (+Z up). These diagnostics
retain uncorroborated returns. They never authorize motion or change fusion.
"""
import numpy as np


def relief(points, support):
    """Estimate a dominant near-horizontal plane and connected raised patches.

    Thresholds are simulation hypotheses in mm. Use only a measured majority,
    spanning both horizontal axes. Never close gaps or grow across depth edges.
    """
    xyz = np.asarray(points, float)
    if xyz.shape != (42, 54, 3) or support.shape != xyz.shape[:2]:
        return {}
    valid = np.isfinite(xyz).all(axis=2)
    cloud = xyz[valid]
    if len(cloud) < 100:
        return {}
    xy, z = cloud[:, :2], cloud[:, 2]
    center = np.median(xy, axis=0)
    design = np.column_stack((xy - center, np.ones(len(cloud))))
    keep = abs(z - np.median(z)) <= 6
    for tolerance in (4, 2, 2):
        if keep.sum() < max(100, .65 * len(cloud)):
            return {}
        coef = np.linalg.lstsq(design[keep], z[keep], rcond=None)[0]
        keep = abs(z - np.einsum('ij,j->i', design, coef)) <= tolerance
    if (keep.sum() < max(100, .65 * len(cloud)) or np.linalg.norm(coef[:2]) > .05
            or np.linalg.eigvalsh(np.cov(xy[keep].T))[0] < 20**2):
        return {}
    height = np.full(valid.shape, np.nan)
    height[valid] = z - np.einsum('ij,j->i', design, coef)
    # Four-neighbour links require both angular adjacency and physical proximity.
    pending = height > 6
    labels = np.zeros(valid.shape, np.int16)
    patches = []
    for i, j in zip(*np.nonzero(pending)):
        if not pending[i, j]:
            continue
        pending[i, j] = False
        cells = [(i, j)]
        for y, x in cells:
            for a, b in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                if 0 <= a < 42 and 0 <= b < 54 and pending[a,b]:
                    delta = xyz[y,x] - xyz[a,b]
                    if delta.dot(delta) <= 15**2:
                        cells.append((a,b))
                        pending[a,b] = False
        if len(cells) < 6:
            continue
        idx = tuple(np.array(cells).T)
        labels[idx] = len(patches) + 1
        patches.append([*np.median(xyz[idx], axis=0), np.percentile(height[idx],95),
                        len(cells), np.sum(support[idx] == 1), np.sum(support[idx] == -1)])
    return dict(relief_plane=np.r_[center, coef], relief_inliers=np.asarray(keep.sum()),
                relief_height_mm=height, relief_label=labels,
                relief_patches=np.array(patches, float).reshape(-1,7))



def tool_surfaces(record, base_from_tcp_mm, pose_us):
    """Report fresh ToF patches in tool coordinates, with no motion authority.

    Each row is [frame-local label, median x/y/z mm, closest sampled distance
    to TCP mm, zone count, wrist projections, stereo agreements]. Never infer
    an object center or free space. Re-segment after removing conflicts so a
    rejected return cannot join disjoint patches.
    """
    empty = np.empty((0, 8), float)
    if (record.get('scene_hand_veto', True) or not record.get('scene_range_new')
            or not record.get('scene_range_within_budget')
            or record.get('range_observed_us') != pose_us
            or record.get('reference_us') != pose_us):
        return empty
    pose = np.asarray(base_from_tcp_mm, float)
    if (pose.shape != (4, 4) or not np.isfinite(pose).all()
            or not np.array_equal(pose[3], [0, 0, 0, 1])
            or not np.allclose(pose[:3,:3].T @ pose[:3,:3], np.eye(3), atol=1e-6, rtol=0)
            or np.linalg.det(pose[:3,:3]) <= 0):
        raise ValueError('invalid TCP transform')
    points = record['scene_range_base_mm']
    support = record['scene_range_stereo_support']
    eligible = ((support >= 0) & ~record['range_disagreement']
                & (record['range_target_count'] == 1) & (record['range_status'] == 5))
    safe = np.where(eligible[..., None], points, np.nan)
    labels = relief(safe, support).get('relief_label')
    if labels is None:
        return empty
    linked = np.zeros(labels.size, bool)
    if (record.get('hand_feedback_available') and record.get('hand_us') == pose_us
            and record.get('scene_hand_camera_new') and record.get('scene_hand_camera_within_budget')):
        ids = record['hand_range_index'][~record['hand_jaw_mask']]
        linked[ids[(ids >= 0) & (ids < labels.size)]] = True
    rows = []
    for label in range(1, int(labels.max())+1):
        mask = labels == label
        local = (safe[mask] - pose[:3, 3]) @ pose[:3, :3]
        rows.append([label, *np.median(local, axis=0), np.linalg.norm(local, axis=1).min(),
                     len(local), linked[mask.ravel()].sum(), (support[mask] == 1).sum()])
    return np.asarray(rows, float).reshape(-1, 8)
