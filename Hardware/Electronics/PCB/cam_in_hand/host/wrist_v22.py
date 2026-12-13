"""Observation-only kinematics for the saved Fusion fork v22, in mm.

Pivots from tXvFzZ6FQ9S5XOHQdrGMWA, export f702a8c3dfcc6955.
The base includes the 34 mm foot rails. Joint angles are in radians,
with positive J7 about -Y. Never use compact-arm calibration here.
"""
import numpy as np

PIVOTS_MM = np.array([[0, 0, 125], [0, 40, 182], [0, 58.5, 292.75],
                      [0, 8.7, 347], [0, 27.7, 482], [0, 45, 625],
                      [0, 15.5, 668]], dtype=float)
AXES = ((0, 0, 1), (0, 1, 0), (0, 0, 1), (0, 1, 0),
        (0, 1, 0), (0, 0, 1), (0, -1, 0))


def frames_mm(q_rad):
    """Return base-from-link homogeneous transforms for J1..J7 and the TCP."""
    q = np.asarray(q_rad, dtype=float)
    if q.shape != (7,) or not np.isfinite(q).all():
        raise ValueError("Expected seven finite joint angles")
    frames = np.empty((8, 4, 4))
    t = np.eye(4)
    t[2, 3] = 34.
    previous = np.zeros(3)
    for i, (point, (x, y, z), angle) in enumerate(zip(PIVOTS_MM, AXES, q)):
        t[:3, 3] += t[:3, :3] @ (point-previous)
        k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        t[:3, :3] = t[:3, :3] @ (np.eye(3) + np.sin(angle)*k + (1-np.cos(angle))*(k@k))
        frames[i] = t
        previous = point
    t[:3, 3] -= 88*t[:3, 1]
    frames[7] = t
    return frames
