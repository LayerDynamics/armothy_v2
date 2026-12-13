"""Time-bounded measured surface history in base millimeters, for diagnostics.

One instance per calibrated acquisition session. A repeat observation is not
proof of stationarity, and an absent voxel is never evidence of free space.
"""
import numpy as np


class SurfaceHistory:
    # Workbench settings. A 60 mm tool region covers a 58 mm tall box
    # grasped 10 mm below its top, plus footprint radius and fit allowance.
    cell_mm = 4
    tool_radius_mm = 60
    horizon_us = 2_000_000
    capacity = 65536

    def __init__(self):
        self.reset()

    def reset(self):
        self.last = None
        self.keys = np.empty(0, np.int64)
        self.points = np.empty((0, 3), np.float32)
        self.times = np.empty((0, 3), np.int64)
        self.sources = np.empty(0, np.uint8)
        self.masks = np.empty(0, np.uint8)

    def from_snapshot(self, record, tcp_mm, pose_us):
        """Accumulate the workbench's filtered cloud, never its previous scene layers."""
        if pose_us != record['reference_us']:
            raise ValueError('TCP time differs from stereo reference')
        source = record['scene_cloud_source']
        allowed = ((source == 0) & np.isfinite(record['scene_cloud_stereo_confidence'])
                   & (record['scene_cloud_stereo_confidence'] > 0))
        if (not record['scene_hand_veto'] and record.get('scene_range_new')
                and record.get('scene_range_within_budget') and record.get('range_observed_us') == pose_us):
            sigma = record['scene_cloud_range_sigma_mm']
            allowed |= (source > 0) & (sigma >= 0) & (sigma <= 2)
        indices = np.flatnonzero(allowed)
        result = self.update(pose_us, record['scene_cloud_base_mm'][indices], tcp_mm, source[indices])
        result['tool_region_indices'] = indices[result['tool_region_indices']]
        return result

    def update(self, stamp_us, points, tcp_mm, sources):
        """Use one exposure, with an already registered TCP and validated points.

        Source values match measured_cloud. Only the newest measured point
        represents a cell. Multiple rays from one frame count as one sighting.
        The mask retains every source in that newest exposure (bit 1 << source).
        """
        if (type(stamp_us) is not int or stamp_us < 0 or
                (self.last is not None and stamp_us <= self.last)):
            raise ValueError('Unordered surface exposure')
        tcp = np.asarray(tcp_mm, float)
        xyz = np.asarray(points, float)
        tags = np.asarray(sources)
        if (tcp.shape != (3,) or not np.isfinite(tcp).all() or xyz.ndim != 2
                or xyz.shape[1] != 3 or tags.shape != (len(xyz),)
                or not np.isin(tags, [0, 1, 2]).all()):
            raise ValueError('Invalid registered observation')
        valid = np.isfinite(xyz).all(axis=1) & (abs(xyz) < 4096).all(axis=1)
        near = valid & (np.linalg.norm(xyz-tcp, axis=1) <= self.tool_radius_mm)
        ids = np.flatnonzero(valid & ~near)
        cells = np.floor(xyz[ids]/self.cell_mm).astype(np.int64)+1024
        keys, first, inverse = np.unique((cells[:, 0]*2048+cells[:, 1])*2048+cells[:, 2],
                                         return_index=True, return_inverse=True)
        mask = np.zeros(len(keys), np.uint8)
        np.bitwise_or.at(mask, inverse, 1 << tags[ids].astype(np.uint8))
        ids = ids[first]
        cutoff = stamp_us-self.horizon_us
        # Evict old evidence near the current tool, including occluded cells.
        keep = ((self.times[:, 0] >= cutoff) &
                (np.linalg.norm(self.points-tcp, axis=1) > self.tool_radius_mm))
        old = self.keys[keep]
        merged = np.union1d(old, keys)
        past, current = np.searchsorted(merged, old), np.searchsorted(merged, keys)
        times = np.full((len(merged), 3), -self.horizon_us-1, np.int64)
        points = np.empty((len(merged), 3), np.float32)
        sources = np.empty(len(merged), np.uint8)
        masks = np.empty(len(merged), np.uint8)
        masks[past] = self.masks[keep]
        masks[current] = mask
        times[past], points[past], sources[past] = self.times[keep], self.points[keep], self.sources[keep]
        times[current, 1:] = times[current, :2]
        times[current, 0] = stamp_us
        points[current], sources[current] = xyz[ids], tags[ids]
        if len(merged) > self.capacity:
            newest = np.sort(np.argsort(times[:, 0], kind='stable')[-self.capacity:])
            merged, times, points, sources = (v[newest] for v in (merged, times, points, sources))
            masks = masks[newest]
        self.masks = masks
        self.last = stamp_us
        self.keys, self.times, self.points, self.sources = merged, times, points, sources
        repeated = times[:, 2] >= cutoff
        return dict(surface_history_mm=points[repeated], surface_age_us=stamp_us-times[repeated, 0],
                    surface_source=sources[repeated], surface_source_mask=masks[repeated],
                    tool_region_indices=np.flatnonzero(near))
