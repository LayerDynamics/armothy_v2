"""Forward and inverse kinematics for Armothy UR-Style Coaxial 6-DOF.

Matches the canonical Fusion CAD, URDF, and MuJoCo MJCF kinematic chain (meters):
  - Foot rails + base plinth lift J2 axis to Z = 0.216 m above workbench (0.182 + 0.034 m)
  - J1 Base Yaw:       +Z at (0, 0, 0.148)
  - J2 Shoulder Pitch: +Y at (0, 0, 0.216)  [+0.068 m above J1 turret]
  - J3 Elbow Pitch:    +Y at +0.180 m along upper arm (+Z at zero pose)
  - J4 Wrist 1 Pitch:  +Y at +0.180 m along forearm (+Z at zero pose)
  - J5 Wrist 2 Yaw:    +Z at (0, +0.045, +0.121) from J4
  - J6 Wrist 3 Roll:   -Y at (0, -0.050, +0.065) from J5
  - Gripper TCP site:  (0, -0.088, 0) from J6

Retains backward-compatible `fk_j1_j2` / `ik_j1_j2` alongside full 6-DOF `fk_6dof` / `ik_6dof`.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from joints import ARMOTHY_J1, ARMOTHY_J2, ARMOTHY_UR_6DOF_JOINTS


FOOT_RAIL_HEIGHT_M = 0.034
SHOULDER_HEIGHT_M = 0.216  # 0.182 m plinth+turret + 0.034 m foot rails
UPPER_ARM_LEN_M = 0.180
FOREARM_LEN_M = 0.180
J4_TO_J5_OFFSET_M = (0.0, 0.045, 0.121)
J5_TO_J6_OFFSET_M = (0.0, -0.050, 0.065)
J6_TO_TCP_OFFSET_M = (0.0, -0.088, 0.0)


@dataclass(frozen=True)
class Pose3D:
    x: float
    y: float
    z: float
    # 3x3 rotation matrix rows (world frame)
    rot: tuple[tuple[float, float, float], ...]


def _mat4_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            out[i][j] = (
                a[i][0] * b[0][j]
                + a[i][1] * b[1][j]
                + a[i][2] * b[2][j]
                + a[i][3] * b[3][j]
            )
    return out


def _trans(x: float, y: float, z: float) -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_y(q: float) -> list[list[float]]:
    c, s = math.cos(q), math.sin(q)
    return [
        [c, 0.0, s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_z(q: float) -> list[list[float]]:
    c, s = math.cos(q), math.sin(q)
    return [
        [c, -s, 0.0, 0.0],
        [s, c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def fk_6dof(q_rad: Sequence[float]) -> Pose3D:
    """Compute world pose of the gripper TCP site for 6 joint angles (J1..J6 in radians)."""
    if len(q_rad) != 6 or not all(math.isfinite(q) for q in q_rad):
        raise ValueError("q_rad must contain 6 finite joint angles")
    q1, q2, q3, q4, q5, q6 = [float(q) for q in q_rad]

    t = _trans(0.0, 0.0, SHOULDER_HEIGHT_M)
    t = _mat4_mul(t, _rot_z(q1))
    t = _mat4_mul(t, _rot_y(q2))
    t = _mat4_mul(t, _trans(0.0, 0.0, UPPER_ARM_LEN_M))
    t = _mat4_mul(t, _rot_y(q3))
    t = _mat4_mul(t, _trans(0.0, 0.0, FOREARM_LEN_M))
    t = _mat4_mul(t, _rot_y(q4))
    t = _mat4_mul(t, _trans(*J4_TO_J5_OFFSET_M))
    t = _mat4_mul(t, _rot_z(q5))
    t = _mat4_mul(t, _trans(*J5_TO_J6_OFFSET_M))
    # J6 rolls about local -Y
    t = _mat4_mul(t, _rot_y(-q6))
    t = _mat4_mul(t, _trans(*J6_TO_TCP_OFFSET_M))

    rot = (
        (t[0][0], t[0][1], t[0][2]),
        (t[1][0], t[1][1], t[1][2]),
        (t[2][0], t[2][1], t[2][2]),
    )
    return Pose3D(x=t[0][3], y=t[1][3], z=t[2][3], rot=rot)


def _solve_3x3(m: list[list[float]], b: list[float]) -> list[float]:
    """Solve 3x3 linear system via Gaussian elimination with partial pivoting."""
    a = [row[:] + [b[i]] for i, row in enumerate(m)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(a[r][col]))
        a[col], a[piv] = a[piv], a[col]
        diag = a[col][col]
        if abs(diag) < 1e-12:
            return [0.0, 0.0, 0.0]
        for r in range(col + 1, 3):
            fac = a[r][col] / diag
            for c in range(col, 4):
                a[r][c] -= fac * a[col][c]
    x = [0.0, 0.0, 0.0]
    for r in (2, 1, 0):
        s = a[r][3] - sum(a[r][c] * x[c] for c in range(r + 1, 3))
        x[r] = s / a[r][r]
    return x


def ik_6dof(
    x: float,
    y: float,
    z: float,
    seed_rad: Sequence[float] | None = None,
    max_iters: int = 120,
    tol_m: float = 1e-3,
    damping: float = 0.05,
) -> list[float]:
    """Numerical damped-least-squares 6-DOF position IK to the gripper TCP within J1..J6 limits."""
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError("target coordinates must be finite")

    cfgs = [ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"] for k in range(6)]
    if seed_rad is not None:
        if len(seed_rad) != 6:
            raise ValueError("seed_rad must contain 6 joint angles")
        q = [float(v) for v in seed_rad]
    else:
        # Analytical yaw seed toward target + slight elbow bend to stay away from singularity
        q = [math.atan2(y, x) if math.hypot(x, y) > 1e-6 else 0.0, 0.35, 0.65, 0.3, 0.0, 0.0]

    eps = 1e-4
    lam2 = damping * damping
    for _ in range(max_iters):
        p = fk_6dof(q)
        err = [x - p.x, y - p.y, z - p.z]
        if math.sqrt(err[0] ** 2 + err[1] ** 2 + err[2] ** 2) <= tol_m:
            return q

        # Numerical 3x6 position Jacobian
        jac = [[0.0] * 6 for _ in range(3)]
        for j in range(6):
            q_pert = q[:]
            q_pert[j] += eps
            p2 = fk_6dof(q_pert)
            jac[0][j] = (p2.x - p.x) / eps
            jac[1][j] = (p2.y - p.y) / eps
            jac[2][j] = (p2.z - p.z) / eps

        # Solve (J J^T + lam^2 I) u = err, then dq = J^T u
        jjt = [[0.0] * 3 for _ in range(3)]
        for r in range(3):
            for c in range(3):
                jjt[r][c] = sum(jac[r][k] * jac[c][k] for k in range(6)) + (lam2 if r == c else 0.0)
        u = _solve_3x3(jjt, err)
        for j in range(6):
            dq = sum(jac[r][j] * u[r] for r in range(3))
            q[j] = max(cfgs[j].min_angle_rad, min(cfgs[j].max_angle_rad, q[j] + max(-0.25, min(0.25, dq))))

    p_final = fk_6dof(q)
    dist = math.sqrt((x - p_final.x) ** 2 + (y - p_final.y) ** 2 + (z - p_final.z) ** 2)
    if dist > max(tol_m * 2.0, 5e-3):
        raise ValueError(f"ik_6dof did not converge to ({x:.3f}, {y:.3f}, {z:.3f}); residual {dist:.4f} m")
    return q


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

    x = arm_len * c1 * s2
    y = arm_len * s1 * s2
    z = shoulder_z + arm_len * c2
    rot = (
        (c1 * c2, -s1, c1 * s2),
        (s1 * c2, c1, s1 * s2),
        (-s2, 0.0, c2),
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
    """Return all limit-valid (q1, q2) solutions reaching distal point (x, y, z)."""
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
