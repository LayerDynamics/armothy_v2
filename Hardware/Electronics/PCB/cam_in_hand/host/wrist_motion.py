"""Offline wrist motion diagnostics for one continuous MuJoCo episode."""
from pathlib import Path
import argparse
import json
import cv2
import numpy as np


def rotation(x):
    x = np.asarray(x, dtype=float)
    if (x.shape != (3, 3) or not np.isfinite(x).all()
            or not np.allclose(x.T @ x, np.eye(3), atol=1e-6, rtol=0)
            or np.linalg.det(x) < 0):
        raise ValueError('invalid rotation')
    return x


def compare(samples, start, end, wrist_from_imu, before, after):
    """Body-rate propagation with a causal zero-order hold at 416 Hz.

    Samples contain microseconds, specific force in m/s² and gyro in rad/s.
    Inputs must share one timebase, epoch and calibration.
    """
    x = np.asarray(samples, dtype=float)
    if (x.ndim != 2 or x.shape[1] != 7 or not len(x)
            or not np.isfinite(x).all() or not 0 <= start < end
            or not np.isfinite(end) or np.any(x[:, 0] < 0)
            or np.any(x[:, 0] != np.floor(x[:, 0]))
            or np.any(np.diff(x[:, 0]) <= 0)):
        raise ValueError('invalid inertial samples or time interval')
    t = x[:, 0]
    lo = np.searchsorted(t, start, side='right') - 1
    hi = np.searchsorted(t, end, side='left')
    if lo < 0 or np.max(np.diff(np.r_[t[lo:hi], end])) > 2404:
        raise ValueError('missing wrist sample')
    axes = rotation(wrist_from_imu)
    delta = np.eye(3)
    intervals = np.diff(np.r_[start, t[lo + 1:hi], end])
    for w, dt in zip(x[lo:hi, 4:], intervals, strict=True):
        delta = delta @ cv2.Rodrigues((axes @ w) * (dt / 1e6))[0]
    controller = rotation(before).T @ rotation(after)
    def degrees(matrix):
        return float(np.degrees(np.linalg.norm(cv2.Rodrigues(matrix)[0])))
    return dict(start_us=int(start), end_us=int(end), gyro_deg=degrees(delta),
                pose_deg=degrees(controller), disagreement_deg=degrees(delta.T @ controller),
                peak_rate_deg_s=float(np.degrees(np.linalg.norm(x[lo:hi, 4:], axis=1).max())))


def replay(folder, axes):
    previous = None
    for file in sorted(Path(folder).glob('[0-9]*.npz'), key=lambda f: int(f.stem)):
        with np.load(file, allow_pickle=False) as a:
            device, epoch, pair = map(int, a['sensor.overhead_identity'])
            sources = json.loads(str(a['sensor.aux_sources_json']))
            hand = {(v[0], v[1], v[5]) for v in sources.values()}
            if len(hand) != 1:
                raise ValueError('missing or ambiguous wrist identity')
            ident = device, epoch, int(a['sensor.calibration']), hand.pop()
            stamp = int(a['time_us'])
            pose = a['observation.controller_wrist_m'][:3, :3]
            rows = a['observation.trial_wrist_samples_us_accel_gyro']
            if previous is not None:
                key, t, r, last, old_pair = previous
                if ident != key or pair != old_pair + 1:
                    raise ValueError('episode identity changed')
                yield compare(np.vstack((last, rows)), t, stamp, axes, r, pose)
            previous = ident, stamp, pose, rows[-1], pair


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode')
    parser.add_argument('--wrist-from-imu', nargs=9, type=float, required=True)
    args = parser.parse_args()
    print(json.dumps(list(replay(args.episode, np.reshape(args.wrist_from_imu, (3, 3)))), indent=2))
