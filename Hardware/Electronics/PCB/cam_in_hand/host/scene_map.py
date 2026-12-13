"""Ordered fixed-overhead scene in robot-base mm. Diagnostic, never a motion input."""
import numpy as np
import fusion
from wrist_relief import relief


class SceneMap:
    def __init__(self, keep_us):
        if type(keep_us) is not int or keep_us <= 0:
            raise ValueError('scene_history_us must be positive')
        self.keep = keep_us
        self.reset()

    def reset(self):
        self.identity = self.last = None
        self.layers = {}

    def update(self, r, identity, channels, timing, veto=False):
        t = r['reference_us']
        xyz = r['base_mm']
        if (identity != self.identity or self.last is None or t <= self.last
                or t-self.last > self.keep or xyz.shape != self.xyz.shape):
            self.reset()
            self.identity = identity
            self.xyz = np.full_like(xyz, np.nan)
            self.depth = np.full(xyz.shape[:2],np.nan,np.float32)
            self.stamp = np.full(xyz.shape[:2], -np.inf)
        self.last = t
        # The same pixel is the same viewing ray only for a fixed camera.
        z = r['left_mm'][...,2]
        update = getattr(fusion._native,'scene',None)
        left = r['left_mm']
        if (update is not None and xyz.ndim == 3 and xyz.shape[-1] == 3
                and left.shape == xyz.shape and z.size <= 1280*800
                and left.dtype == self.depth.dtype == np.float32
                and xyz.dtype == self.xyz.dtype == np.float64
                and all(a.flags.c_contiguous and a.flags.aligned
                        for a in (left,xyz,self.xyz,self.depth,self.stamp))):
            live = np.empty(z.shape,bool)
            prior = np.empty(z.shape)
            age = np.empty(z.shape)
            delta = np.empty(z.shape,np.float32)
            update(z.size,t,self.keep,xyz,left,self.xyz,self.depth,self.stamp,live,prior,age,delta)
        else:
            live = np.isfinite(z) & (z > 0)
            prior = t-self.stamp
            recent = prior <= self.keep
            # Compare rectified optical Z, never base Z on a tilted mount.
            delta = np.full_like(z,np.nan)
            np.subtract(z,self.depth,out=delta,where=live & recent)
            self.depth = np.where(live,z,self.depth)
            self.xyz = np.where(live[...,None],xyz,self.xyz)
            self.stamp[live] = t
            self.xyz[~(live | recent)] = np.nan
            age = np.where(live,0,np.where(recent,prior,np.nan))
            prior = np.where(recent,prior,np.nan)
        out = dict(scene_base_mm=self.xyz.copy(), scene_age_us=age, scene_live=live,
                   scene_delta_z_mm=delta, scene_prior_age_us=prior,
                   scene_hand_veto=veto)
        if veto:
            self.layers.clear()
            return out
        for name,key in [('hand_camera','hand_us'), ('range','range_observed_us'),
                         ('thermal_0','thermal_0_C_us'), ('thermal_1','thermal_1_C_us')]:
            if name not in channels:
                self.layers.pop(name, None)
                continue
            c = channels[name]
            if key in r and c['usable']:
                stamp = r[key]
                old = self.layers.get(name)
                if old is None or stamp > old[0]:
                    layer = self.sample(name, r)
                    self.layers[name] = (stamp, t, c['duration_us']/2+c['uncertainty_us'],
                                         c['sequence'], layer)
            if name not in self.layers:
                continue
            stamp, anchor, window, seq, layer = self.layers[name]
            elapsed = t-stamp
            if max(abs(elapsed), t-anchor) > self.keep:
                del self.layers[name]
                continue
            bound = (abs(elapsed)+window)*timing['residual_mm_s']/1e6
            prefix = 'scene_'+name+'_'
            out.update({prefix+k:v.copy() for k,v in layer.items()})
            out.update({prefix+'age_us':elapsed, prefix+'sequence':seq,
                        prefix+'anchor_us':anchor, prefix+'motion_bound_mm':bound,
                        prefix+'within_budget':bound <= timing['budget_mm'],
                        prefix+'new':anchor == t})
        return out

    @staticmethod
    def sample(name, r):
        if name == 'hand_camera':
            ids = r['hand_stereo_index'].ravel()
            pixels = np.flatnonzero(ids >= 0)
            return dict(base_mm=r['base_mm'].reshape(-1,3)[ids[pixels]],
                        pixel=pixels, mono8=r['hand_mono8'].ravel()[pixels],
                        jaw_mask=r['hand_jaw_mask'].copy())
        if name == 'range':
            points = r['range_observed_base_mm']
            support = np.zeros(points.shape[:2], np.int8)
            if 'range_usable' in r:
                support[r['range_usable']] = 1
                support[r['range_disagreement']] = -1
            return dict(base_mm=np.where((support >= 0)[...,None],points,np.nan),
                        stereo_support=support, **relief(points, support))
        return dict(base_mm=r[name+'_support_base_mm'].copy(), C=r[name+'_C'].copy())


def _pack_stereo(r, extra):
    stereo = r['base_mm'].reshape(-1, 3)
    live, jaw, scores = (r[key].ravel() for key in ('scene_live', 'scene_jaw_mask', 'confidence'))
    pack = getattr(fusion._native, 'pack_cloud', None)
    if (pack is not None and len(stereo) == live.size == jaw.size == scores.size <= 1280*800
            and stereo.dtype == np.float64 and scores.dtype == np.float32
            and live.dtype == jaw.dtype == np.bool_
            and all(a.flags.c_contiguous and a.flags.aligned for a in (stereo,live,jaw,scores))):
        capacity = np.count_nonzero(live)
        xyz = np.empty((capacity+extra, 3), np.float32)
        index = np.empty(capacity+extra, np.int32)
        confidence = np.empty(capacity+extra, np.float32)
        n = pack(len(stereo), capacity, stereo, live, jaw, scores, xyz, index, confidence)
        if not 0 <= n <= capacity:
            raise ValueError('Invalid stereo cloud size')
        return n, xyz[:n+extra], index[:n+extra], confidence[:n+extra]
    keep = live & ~jaw
    keep &= np.isfinite(stereo[:,0]) & np.isfinite(stereo[:,1]) & np.isfinite(stereo[:,2])
    si = np.flatnonzero(keep)
    n = len(si)
    xyz = np.empty((n+extra, 3), np.float32)
    index = np.empty(n+extra, np.int32)
    confidence = np.empty(n+extra, np.float32)
    xyz[:n], index[:n], confidence[:n] = stereo[si], si, scores[si]
    return n, xyz, index, confidence


def measured_cloud(r):
    """Pack current measurements only. Source 0 stereo, 1 independent ToF, 2 corroborated ToF.

    Source indices address the original rectified left image or the ToF grid.
    A shared wrist pixel never proves that two observations are the same surface.
    """
    stereo = r['base_mm'].reshape(-1, 3)
    fresh = (not r['scene_hand_veto'] and r.get('scene_range_new', False)
             and r.get('scene_range_within_budget', False)
             and r.get('range_observed_us', np.inf) <= r['reference_us']
             and 'range_sigma_mm' in r and 'range_disagreement' in r)
    ri = np.empty(0, dtype=np.intp)
    if fresh:
        points = r['scene_range_base_mm'].reshape(-1, 3)
        support = r['scene_range_stereo_support'].ravel()
        valid = ((support >= 0) & ~r['range_disagreement'].ravel()
                 & (r['range_status'].ravel() == 5) & (r['range_target_count'].ravel() == 1)
                 & np.isfinite(points).all(axis=1))
        ri = np.flatnonzero(valid)

    n, xyz, index, confidence = _pack_stereo(r, len(ri))
    si = index[:n]
    index[n:] = ri
    confidence[n:] = np.nan
    count = n + len(ri)
    source = np.zeros(count, np.uint8)
    sigma = np.full(count, np.nan, np.float32)
    wrist = np.full(count, -1, np.int32)
    if len(ri):
        xyz[n:] = points[ri]
        source[n:] = 1 + support[ri]
        sigma[n:] = r['range_sigma_mm'].ravel()[ri]

    if (not r['scene_hand_veto'] and r.get('scene_hand_camera_new', False)
            and r.get('scene_hand_camera_within_budget', False)
            and r.get('hand_us', np.inf) <= r['reference_us']):
        for ids, start, length, name in ((si, 0, len(stereo), 'hand_stereo_index'),
                                         (ri, n, r.get('range_status', np.empty(0)).size, 'hand_range_index')):
            if not len(ids) or name not in r:
                continue
            projections = r[name].ravel()
            pixels = np.flatnonzero((projections >= 0) & ~r['hand_jaw_mask'].ravel())
            reverse = np.full(length, -1, np.int32)
            reverse[projections[pixels]] = pixels
            wrist[start:start+len(ids)] = reverse[ids]
    return dict(scene_cloud_base_mm=xyz, scene_cloud_source=source,
                scene_cloud_source_index=index, scene_cloud_wrist_pixel=wrist,
                scene_cloud_stereo_confidence=confidence, scene_cloud_range_sigma_mm=sigma)


def range_faces(record):
    """Diagnostic surface triangles indexed into the current measured cloud.

    Only entire adjacent 2x2 H4 zone cells with one coherent planar patch.
    Edge and noise gates are simulation targets. Never promote the interiors
    to measured samples, infer free space, or update the stereo depth map.
    """
    empty = np.empty((0, 3), np.int32)
    if (record.get('scene_hand_veto', True) or not record.get('scene_range_new')
            or not record.get('scene_range_within_budget')
            or record.get('range_observed_us') != record['reference_us']):
        return empty
    source = record['scene_cloud_source']
    sigma = record['scene_cloud_range_sigma_mm']
    rows = np.flatnonzero(((source == 1) | (source == 2)) & (sigma >= 0) & (sigma <= 2))
    if len(rows) < 4 or record['range_status'].shape != (42, 54):
        return empty
    labels = record.get("scene_range_relief_label")
    if labels is None or labels.shape != (42, 54):
        return empty
    grid = np.full((42, 54), -1, np.int32)
    grid.ravel()[record['scene_cloud_source_index'][rows]] = rows
    cells = np.stack((grid[:-1,:-1], grid[:-1,1:], grid[1:,1:], grid[1:,:-1]), axis=-1)
    cells = cells[(cells >= 0).all(-1)]
    patch = labels.ravel()[record["scene_cloud_source_index"][cells]]
    cells = cells[(patch[:, 0] > 0) & (patch == patch[:, :1]).all(1)]
    xyz = record['scene_cloud_base_mm'][cells]
    edges = np.roll(xyz, -1, axis=1) - xyz
    normals = np.cross(edges, np.roll(edges, -1, axis=1))
    area = np.linalg.norm(normals, axis=2)
    normals /= np.maximum(area[...,None], 1e-8)
    keep = ((np.linalg.norm(edges, axis=2).max(1) <= 12)
            & (area.min(1) >= 1)
            & ((normals * normals[:, :1]).sum(2).min(1) >= np.cos(np.deg2rad(30))))
    return cells[keep][:, [0,1,2,0,2,3]].reshape(-1,3)
