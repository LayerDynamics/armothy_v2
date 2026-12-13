"""OH4 VGA center crop. Candidate correspondences only, never inferred depth."""
import cv2
import numpy as np
import fusion
from fusion import rigid
from stream import OH4_RGB


def cloud_appearance(r, cal, channels):
    """Sparse OH4/H4 associations. Row indices address the measured base cloud.

    Keep both raw rays. Require same-time, mutually visible candidate surfaces
    for range. No interpolation across a gap or summation of unrelated depths.
    """
    if 'rgb_nearest_stereo_index' not in r:
        return {}
    source = r['scene_cloud_source']
    indices = r['scene_cloud_source_index']
    xyz = r['scene_cloud_base_mm']
    pixel = np.full(len(source), -1, np.int32)
    lookup = r['rgb_nearest_stereo_index'].ravel()
    inverse = np.full(r['base_mm'].shape[:2], -1, np.int32).ravel()
    valid = np.flatnonzero(lookup >= 0)
    inverse[lookup[valid]] = valid
    stereo = (source == 0) & (r['scene_cloud_stereo_confidence'] > 0)
    pixel[stereo] = inverse[indices[stereo]]
    timing = cal['timing']
    rgb_us = int(r['rgb_source'][3])
    def simultaneous(key, stamp):
        channel = channels.get(key)
        if not channel or not channel.get('usable') or stamp is None:
            return False
        window = (abs(rgb_us-stamp) + float(r['rgb_source'][4])/2
                  + timing['uncertainty_us']['rgb'] + channel['duration_us']/2
                  + channel['uncertainty_us'])
        return (window <= cal['rgb_max_window_us']
                and window*timing['residual_mm_s'] <= timing['budget_mm']*1e6)

    wrist = np.full(len(source), -1, np.int32)
    if not r['scene_hand_veto'] and simultaneous('hand_camera', r.get('hand_us')):
        wrist[:] = r['scene_cloud_wrist_pixel']
    if not r['scene_hand_veto'] and simultaneous('range', r.get('range_observed_us')):
        sigma = r['scene_cloud_range_sigma_mm']
        rows = np.flatnonzero((source == 2) & (sigma >= 0) & (sigma <= 2) & (wrist >= 0))
        if len(rows):
            cam = cal['rgb']
            pose = rigid(cam['base_from_rgb'])
            local = (xyz[rows]-pose[:3,3]) @ pose[:3,:3]
            front = local[:,2] > 0
            rows = rows[front]
            if len(rows):
                uv = cv2.projectPoints(local[front], np.zeros(3), np.zeros(3),
                        np.asarray(cam['K'],float),np.asarray(cam['D'],float))[0].reshape(-1,2)
                uv = np.rint(uv)-[160,120]
                inside = ((uv>=0)&(uv<[320,240])).all(axis=1)
                rows = rows[inside]
                u,v = uv[inside].astype(int).T
                ids = lookup[v*320+u]
                # Require the nearest stereo return at this RGB pixel to
                # agree in 3D, even if the wrist projection is unambiguous.
                good = (ids>=0) & (r['confidence'].ravel()[ids]>0)
                good &= np.linalg.norm(xyz[rows]-r['base_mm'].reshape(-1,3)[ids],axis=1)<=4
                pixel[rows[good]] = (v*320+u)[good]
    rows = np.flatnonzero(pixel>=0)
    return dict(scene_color_rows=rows.astype(np.int32),scene_color_pixel=pixel[rows],
                scene_color_rgb8=r['overhead_rgb8'].reshape(-1,3)[pixel[rows]],
                scene_color_wrist_pixel=wrist[rows])


def register_color(rgb, pair, cal, base, mask):
    left, right = pair
    source = (cal['device'], left.epoch, cal['revision'])
    if (rgb.kind != OH4_RGB or rgb.flags != 3 or rgb.pair or len(rgb.payload) != 320*240*3
            or any((r.device,r.epoch,r.calibration) != source or r.us <= 0 or r.exposure <= 0
                   for r in (rgb,left,right))):
        return {}
    timing = cal['timing']
    errors = timing['uncertainty_us']
    limits = [errors.get(k) for k in ('rgb','left','right')]
    speed, budget = timing['residual_mm_s'], timing['budget_mm']
    maximum = cal.get('rgb_max_window_us')
    if (any(type(v) not in (int,float) or not np.isfinite(v) or v < 0
            for v in [*limits,speed,budget,maximum]) or not budget or not maximum):
        return {}
    window = max(abs(rgb.us-eye.us) + (rgb.exposure+eye.exposure)/2 + limits[0]+err
                 for eye,err in zip(pair,limits[1:]))
    if window > maximum or window*speed > budget*1e6:
        return {}
    camera = cal['rgb']
    k = np.asarray(camera['K'],float)
    d = np.asarray(camera['D'],float)
    if (tuple(camera['size']) != (640,480) or k.shape != (3,3) or d.shape != (5,)
            or not np.isfinite(k).all() or not np.isfinite(d).all()
            or min(k[0,0],k[1,1]) <= 0 or not np.array_equal(k[2],[0,0,1])
            or k[0,1] or k[1,0]):
        raise ValueError('expected calibrated OH4 VGA pinhole with five distortion coefficients')
    pose = rigid(camera['base_from_rgb'])
    index = _color_index(base,mask,pose,k,d)
    return dict(overhead_rgb8=np.frombuffer(rgb.payload,np.uint8).reshape(240,320,3),
                rgb_nearest_stereo_index=index.reshape(240,320),rgb_window_us=window,
                rgb_source=np.array([rgb.device,rgb.epoch,rgb.seq,rgb.us,rgb.exposure,
                                     rgb.calibration],np.uint64))


def _color_index(base,mask,pose,k,d):
    if base.ndim != 3 or base.shape[-1] != 3 or mask.shape != base.shape[:2] or mask.dtype != np.bool_:
        raise ValueError('expected stereo XYZ grid and matching boolean exclusion mask')
    index = np.full(320*240,-1,np.int32)
    project = getattr(fusion._native,'rgb',None)
    if (project is not None and not np.any(d) and base.dtype == np.float64
            and mask.size <= 1280*800 and pose.shape == (4,4) and k.shape == (3,3)
            and all(a.flags.c_contiguous and a.flags.aligned for a in (base,mask,pose,k))):
        project(base,mask,mask.size,pose,k,index,np.full(index.size,np.inf))
        return index
    ids = np.flatnonzero(np.isfinite(base).all(axis=-1) & ~mask)
    points = np.einsum('ij,ik->jk', pose[:3,:3], (base.reshape(-1,3)[ids]-pose[:3,3]).T).T
    front = points[:,2] > 0
    points, ids = points[front], ids[front]
    if len(ids):
        uv = cv2.projectPoints(points,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
        uv = np.rint(uv)-[160,120]
        inside = ((uv >= 0) & (uv < [320,240])).all(axis=1)
        x,y = uv[inside].astype(int).T
        pixel = y*320+x
        # Nearest measured point per pixel. Unmeasured occluders remain possible.
        z = points[inside,2]
        near = np.full(index.size,np.inf)
        np.minimum.at(near,pixel,z)
        keep = z == near[pixel]
        index[pixel[keep]] = ids[inside][keep]
    return index
