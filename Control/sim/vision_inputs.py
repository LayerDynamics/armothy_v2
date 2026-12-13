"""Local overhead and wrist observations for policy evaluation. No robot commands."""
import json
import time
from pathlib import Path

import numpy as np


CAMERAS = {'overhead_cam':'overhead_mono8', 'overhead_right_cam':'overhead_right_mono8',
           'wrist_cam':'hand_mono8'}


def preview_images(plant, renderer, keys):
    """Render only OH3/H3 views. Preserve the policy's 3-channel mono convention."""
    import cv2
    import mujoco as mj
    options = mj.MjvOption()
    options.sitegroup[:] = 0
    options.geomgroup[:] = (1,1,1,0,0,0)
    out = {}
    for key in keys:
        name = key.removeprefix('observation.images.')
        if name not in CAMERAS:
            raise ValueError(f'No registered physical camera for {key}')
        renderer.update_scene(plant.data, camera=name, scene_option=options)
        mono = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2GRAY)
        out[key] = np.repeat(mono[..., None], 3, axis=-1)
    return out


def images(record, keys):
    output = {}
    for key in keys:
        name = key.removeprefix('observation.images.')
        if name == 'oh4_rgb':
            color = record.get('overhead_rgb8')
            if not isinstance(color,np.ndarray) or color.dtype != np.uint8 or color.shape != (240,320,3):
                raise ValueError('Missing or invalid OH4 RGB crop')
            output[key] = color
            continue
        if name not in CAMERAS:
            raise ValueError(f'No registered physical camera for {key}')
        mono = record[CAMERAS[name]]
        if mono.dtype != np.uint8 or mono.shape not in ((480,640),(800,1280)):
            raise ValueError(f'Invalid camera frame for {key}')
        output[key] = np.repeat(mono[...,None],3,axis=2)
    return output


def optical_only(record):
    return json.loads(str(record.get('snapshot_json', '{}'))).get('sensor_profile') == 'H4-optical-v1'


def features(record):
    """Channel-first metric features with explicit masks. No interpolation."""
    def stack(*arrays):
        a = np.stack(arrays).astype(np.float32)
        if np.isinf(a).any():
            raise ValueError('Infinite sensor input')
        return np.where(np.isnan(a),0,a)

    xyz = record['scene_base_mm']
    tof = record['range_observed_base_mm']
    support_code = np.where(record['range_disagreement'],-1,record['range_usable'].astype(np.int8))
    thermal = []
    halves = () if optical_only(record) else ('thermal_0','thermal_1')
    for half in halves:
        values = record[half+'_C']
        support = record[half+'_support_base_mm']
        valid = np.isfinite(values) & np.isfinite(support).all(axis=2)
        raw = record[half+'_raw_C']
        local = record.get(half+'_tof_base_mm',np.full_like(support,np.nan))
        thermal.extend([values,valid,*support.transpose(2,0,1),raw,np.isfinite(raw),
                        *local.transpose(2,0,1),np.isfinite(local).all(axis=2)])
    return {
        **({'observation.vision.surface':stack(record['range_plane_used'],record['range_reciprocal'],
                 record['range_residual_mm'],np.isfinite(record['range_residual_mm']),
                 *record['range_support_base_mm'].transpose(2,0,1))}
           if 'range_plane_used' in record else {}),
        'observation.vision.scene':stack(*xyz.transpose(2,0,1),np.isfinite(xyz).all(axis=2),
                                         record['scene_live'],record['scene_jaw_mask'],
                                         record['scene_age_us'],record['confidence'],
                                         record['scene_delta_z_mm'],np.isfinite(record['scene_delta_z_mm'])),
        'observation.vision.range':stack(*tof.transpose(2,0,1),np.isfinite(tof).all(axis=2),
                                         record['range_sigma_mm'],record['range_status'],
                                         record['range_target_count'],support_code),
        **({'observation.vision.thermal':stack(*thermal)} if halves else {}),
        'observation.vision.hand':stack(record['hand_jaw_mask'],record['hand_stereo_index']>=0,
                                        record['hand_stereo_index'],record['hand_range_index'],
                                        record['hand_range_z_mm'],record['hand_range_index']>=0),
        'observation.vision.timing':stack(*[record['scene_'+name+'_age_us']
                                           for name in ('hand_camera','range',*halves)],
                                          record['policy_local_only']),
    }


class VisionInput:
    """Read one atomic complete bundle on the reconstruction host."""
    def __init__(self, path: Path, clock: Path, max_age_us: int):
        self.path = path
        self.clock = json.loads(clock.read_text())
        self.limit = max_age_us
        if not 0 < max_age_us <= 100000:
            raise ValueError('Specify a positive freshness bound up to 100000 us')
        self.last = None

    def read(self):
        with np.load(self.path, allow_pickle=False) as bundle:
            data = dict(bundle)
        if (not (data['snapshot_complete'].item() or data['policy_local_only'].item())
                or data['scene_hand_veto'].item() or not data['hand_feedback_available'].item()):
            raise ValueError('Incomplete or rejected scene')
        device, epoch, pair = map(int,data['overhead_identity'])
        clock = self.clock
        if [device,epoch,int(data['calibration'])] != clock['identity']:
            raise ValueError('Vision device, epoch or calibration changed')
        ref = float(data['reference_us'])
        lo,hi = clock['valid_us']
        slope = clock['scale']
        error = clock['uncertainty_us']
        if not (0 < lo <= ref <= hi and 0.99 <= slope <= 1.01 and 0 <= error <= 1000):
            raise ValueError('Invalid host clock interval')
        if self.last is not None and (pair <= self.last[0] or ref <= self.last[1]):
            raise ValueError('Repeated or out-of-order scene')
        now = time.monotonic_ns()/1000
        anchor = clock['host_start_us']+(ref-lo)*slope
        report = json.loads(str(data['timing_json']))
        channels = report['channels']
        speed = float(data['scene_residual_mm_s'])
        budget = float(data['scene_budget_mm'])
        keep = int(data['scene_history_us'])
        if not (report['timing_complete'] and report['reference_us']==ref and
                np.isfinite(speed) and speed>=0 and np.isfinite(budget) and budget>0 and keep>0):
            raise ValueError('Invalid scene timing')
        required = ('left','right','hand_camera','range')
        if optical_only(data):
            if self.clock.get('sensor_profile') != 'H4-optical-v1' or set(channels) != set(required):
                raise ValueError('H4 clock and sensor profile mismatch')
        else:
            if self.clock.get('sensor_profile') == 'H4-optical-v1':
                raise ValueError('H4 clock and sensor profile mismatch')
            required += ('thermal_0','thermal_1')
        for key in required:
            c = channels[key]
            radius = error + slope*(c['uncertainty_us']+c['duration_us']/2)
            age = now-anchor-c['offset_us']*slope
            stereo = key in ('left','right')
            if not stereo:
                prefix = 'scene_'+key+'_'
                if (data[prefix+'sequence'] != c['sequence'] or
                        data[prefix+'age_us'] != -c['offset_us'] or not data[prefix+'within_budget']):
                    raise ValueError(f'Inconsistent {key} registration')
            if not (c['usable'] and 0 <= radius <= age and age+radius <= (self.limit if stereo else keep)
                    and (age+radius)*speed <= budget*1e6
                    and lo <= ref+c['offset_us'] <= hi):
                raise ValueError(f'Stale or unbounded {key} exposure')
        if data.get('rgb_required',False) or 'overhead_rgb8' in data:
            if 'rgb_source' not in data or 'rgb_window_us' not in data:
                raise ValueError('Missing OH4 exposure')
            source, epoch_rgb, _, stamp, exposure, revision = map(int,data['rgb_source'])
            window = float(data['rgb_window_us'])
            age = now-anchor
            if (source != device or epoch_rgb != epoch or revision != int(data['calibration'])
                    or not lo <= stamp <= hi or exposure <= 0
                    or not abs(stamp-ref)+exposure/2 <= window <= self.limit
                    or not error+slope*window <= age <= self.limit-error-slope*window
                    or (age+error+slope*window)*speed > budget*1e6):
                raise ValueError('Stale or inconsistent OH4 exposure')
            images(data,['observation.images.oh4_rgb'])
        self.last = pair,ref
        return data
