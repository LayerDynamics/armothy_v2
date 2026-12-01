"""Forward and analytical inverse kinematics for Armothy (J1 yaw + J2 pitch).

Matches the redesigned CAD geometry (lengths in meters):
  - J1 revolute axis: +Z at world origin (0, 0, 0)
  - J2 revolute axis: local +Y at Z = 0.120 m above J1 datum
  - Upper arm length: 0.180 m from J2 axis to distal J3 mounting face

Conventions:
  - q1 = 0 rad, q2 = 0 rad -> upper arm points straight upright (+Z)
  - Positive q2 pitches the upper arm toward +X (right-hand rule about +Y)
"""
from dataclasses import dataclass
import math

from joints import ARMOTHY_J1, ARMOTHY_J2


SHOULDER_HEIGHT_M = 0.120
UPPER_ARM_LEN_M = 0.180


@dataclass(frozen=True)
class Pose3D:
    x: float
    y: float
    z: float
    # 3x3 rotation matrix rows (world frame)
    rot: tuple[tuple[float, float, float], ...]


def fk_j1_j2(
    q1_rad: float,
    q2_rad: float,
    shoulder_z: float = SHOULDER_HEIGHT_M,
    arm_len: float = UPPER_ARM_LEN_M,
) -> Pose3D:
    """Compute world pose of the distal J3 mounting face for (q1, q2)."""
    if not (math.isfinite(q1_rad) and math.isfinite(q2_rad)):
        raise ValueError("joint angles must be finite")
    c1, s1 = math.cos(q1_rad), math.sin(q1_rad)
    c2, s2 = math.cos(q2_rad), math.sin(q2_rad)

    # R = Rz(q1) * Ry(q2); local tip is (0, 0, arm_len)
    x = arm_len * c1 * s2
    y = arm_len * s1 * s2
    z = shoulder_z + arm_len * c2
    rot = (
        (c1 * c2, -s1, c1 * s2),
        (s1 * c2,  c1, s1 * s2),
        (-s2,      0.0, c2),
    )
    return Pose3D(x=x, y=y, z=z, rot=rot)


def ik_j1_j2(
    x: float,
    y: float,
    z: float,
    shoulder_z: float = SHOULDER_HEIGHT_M,
    arm_len: float = UPPER_ARM_LEN_M,
    tol_m: float = 1e-3,
) -> list[tuple[float, float]]:
    """Return all limit-valid (q1, q2) solutions reaching distal point (x, y, z).

    Because J1/J2 has 2 DOF, reachable points lie on the upper hemisphere of
    radius `arm_len` centered at (0, 0, shoulder_z). Returns both the primary
    and flipped (q1 +/- pi, -q2) branches that satisfy J1/J2 soft limits.
    """
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError("target coordinates must be finite")
    dz = z - shoulder_z
    r_horiz = math.hypot(x, y)
    dist = math.hypot(r_horiz, dz)
    if abs(dist - arm_len) > tol_m:
        raise ValueError(
            f"target distance {dist:.4f} m does not lie on J2 sphere radius {arm_len:.4f} m"
        )

    cos_q2 = max(-1.0, min(1.0, dz / dist))
    q2_mag = math.acos(cos_q2)
    if r_horiz < 1e-9:
        # Gimbal singularity along +/-Z: q1 is arbitrary; q2_mag is 0 (up) or pi (down)
        candidates = [(0.0, q2_mag)]
    else:
        q1_primary = math.atan2(y, x)
        q1_flipped = math.atan2(-y, -x)
        candidates = [
            (q1_primary, q2_mag),
            (q1_flipped, -q2_mag),
        ]

    valid: list[tuple[float, float]] = []
    for q1, q2 in candidates:
        if ARMOTHY_J1.within_limits(q1) and ARMOTHY_J2.within_limits(q2):
            valid.append((q1, q2))
    if not valid:
        raise ValueError("no IK branch satisfies J1/J2 joint limits")
    return valid
