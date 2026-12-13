"""Forward and inverse kinematics for Armothy UR-Style Coaxial 7-DOF Redundant Arm.

The default controller, URDF and ur6dof MJCF use the compact chain below.
The Fusion fork v22 simulation uses workbench_frames_m with explicit identity.
All translations here are in meters.
  - Foot rails + base plinth lift J2 axis to Z = 0.216 m above workbench (0.182 + 0.034 m)
  - J1 Base Yaw:       +Z at (0, 0, 0.148)
  - J2 Shoulder Pitch: +Y at (0, 0.040, 0.216)
  - J3 Upper-Arm Roll: +Z at (0, -0.0313, +0.0825) from J2 (Z = 0.2985 m)
  - J4 Elbow Pitch:    +Y at (0, 0.0, +0.0825) from J3 (Z = 0.381 m; J2->J4 = 0.165 m)
  - J5 Wrist 1 Pitch:  +Y at (0, -0.0364, +0.135) from J4 (Z = 0.516 m)
  - J6 Wrist 2 Yaw:    +Z at (0, +0.0173, +0.143) from J5 (Z = 0.659 m)
  - J7 Wrist 3 Roll:   -Y at (0, -0.0295, +0.043) from J6 (Z = 0.702 m)
  - Gripper TCP site:  (0, -0.088, 0) from J7

Provides full 7-DOF redundant damped-least-squares pose IK (position + orientation),
workbench/plinth collision checking, Cartesian path planning, and `fk_j1_j2` / `ik_j1_j2`.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from joints import ARMOTHY_J1, ARMOTHY_J2, ARMOTHY_UR_7DOF_JOINTS


FOOT_RAIL_HEIGHT_M = 0.034
J1_AXIS_HEIGHT_ABOVE_RAILS_M = 0.114
SHOULDER_HEIGHT_M = 0.216  # 0.182 m plinth+turret + 0.034 m foot rails
UPPER_ARM_LEN_M = 0.165    # J2 -> J4 total (split by coaxial J3 Upper-Arm Roll)
UPPER_ARM_LOWER_M = 0.0825 # J2 -> J3 Roll seam
UPPER_ARM_UPPER_M = 0.0825 # J3 Roll seam -> J4 Elbow Pitch
FOREARM_LEN_M = 0.135      # J4 -> J5
J2_LATERAL_M = 0.040
J2_TO_J3_LATERAL_M = -0.0313
J4_TO_J5_LATERAL_M = -0.0364
J5_TO_J6_OFFSET_M = (0.0, 0.0173, 0.143)
J6_TO_J7_OFFSET_M = (0.0, -0.0295, 0.043)
J7_TO_TCP_OFFSET_M = (0.0, -0.088, 0.0)
# Legacy aliases for tests/tools referencing prior 6-DOF constant names
J3_TO_J4_LATERAL_M = J4_TO_J5_LATERAL_M
J4_TO_J5_OFFSET_M = J5_TO_J6_OFFSET_M
J6_TO_TCP_OFFSET_M = J7_TO_TCP_OFFSET_M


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


def _rot_x(q: float) -> list[list[float]]:
    c, s = math.cos(q), math.sin(q)
    return [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, c, -s, 0.0],
        [0.0, s, c, 0.0],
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


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
    """Convert ZYX Euler angles (roll, pitch, yaw in radians) to a 3x3 rotation matrix."""
    m = _mat4_mul(_mat4_mul(_rot_z(yaw), _rot_y(pitch)), _rot_x(roll))
    return (
        (m[0][0], m[0][1], m[0][2]),
        (m[1][0], m[1][1], m[1][2]),
        (m[2][0], m[2][1], m[2][2]),
    )


def _orientation_error(
    r_cur: tuple[tuple[float, float, float], ...],
    r_des: tuple[tuple[float, float, float], ...],
) -> list[float]:
    """Axis-angle orientation error vector (3,) driving R_cur -> R_des."""
    # World-frame relative rotation R_des * R_cur^T.
    rot = [[sum(a * b for a, b in zip(row_des, row_cur)) for row_cur in r_cur]
           for row_des in r_des]
    skew = [rot[2][1] - rot[1][2], rot[0][2] - rot[2][0], rot[1][0] - rot[0][1]]
    sin_angle = 0.5 * math.hypot(*skew)
    cos_angle = (sum(rot[i][i] for i in range(3)) - 1.0) / 2.0
    angle = math.atan2(sin_angle, cos_angle)
    if sin_angle > 1e-7:
        return [v * angle / (2.0 * sin_angle) for v in skew]
    if cos_angle >= 0.0:
        return [0.5 * v for v in skew]
    # At a half-turn, R + I = 2 uu^T. Its largest column gives a stable axis.
    col = max(range(3), key=lambda i: rot[i][i])
    axis = [rot[i][col] + float(i == col) for i in range(3)]
    if sum(a * b for a, b in zip(axis, skew)) < 0:
        angle = -angle
    norm = math.hypot(*axis)
    return [angle * a / norm for a in axis]


WORKBENCH_SOURCE = "f702a8c3dfcc69558bd84231f48633f9ea8db1244943d43065d8ad806db693bf"


def workbench_frames_m(q_rad: Sequence[float], *, source_state: str) -> list[list[list[float]]]:
    """Simulation feedback only. Base-from-J1..J7 and TCP for the v22 fork.

    These are parent-relative offsets from the saved Fusion pivot export.
    J1 includes the rails. J7 rolls about local -Y. The workbench has no
    fixed half-turn at J5. Do not use the compact IK or collision model
    to command this chain.
    """
    if source_state != WORKBENCH_SOURCE:
        raise ValueError("Unrecognized workbench geometry")
    if len(q_rad) != 7 or not all(math.isfinite(q) for q in q_rad):
        raise ValueError("Expected seven finite workbench joint angles")
    a,b,c,d,e,f,g = q_rad
    chain = (
        ((0., 0., FOOT_RAIL_HEIGHT_M + .125), _rot_z(a)),
        ((0., .040, .057), _rot_y(b)),
        ((0., .0185, .11075), _rot_z(c)),
        ((0., -.0498, .05425), _rot_y(d)),
        ((0., .019, .135), _rot_y(e)),
        ((0., .0173, .143), _rot_z(f)),
        ((0., -.0295, .043), _rot_y(-g)),
    )
    pose = _trans(0., 0., 0.)
    frames = []
    for offset, rotation in chain:
        pose = _mat4_mul(_mat4_mul(pose, _trans(*offset)), rotation)
        frames.append(pose)
    frames.append(_mat4_mul(pose, _trans(0., -.088, 0.)))
    return frames


def fk_7dof_frames(q_rad: Sequence[float]) -> list[tuple[float, float, float]]:
    """Return world XYZ positions of [J2, J3, J4, J5, J6, J7, TCP] for collision & visualization checks."""
    if len(q_rad) != 7 or not all(math.isfinite(q) for q in q_rad):
        raise ValueError("q_rad must contain 7 finite joint angles")
    q1, q2, q3, q4, q5, q6, q7 = [float(q) for q in q_rad]
    pts: list[tuple[float, float, float]] = []
    t = _mat4_mul(_rot_z(q1), _trans(0.0, J2_LATERAL_M, SHOULDER_HEIGHT_M))
    t = _mat4_mul(t, _rot_y(q2))
    pts.append((t[0][3], t[1][3], t[2][3]))  # J2
    t = _mat4_mul(t, _trans(0.0, J2_TO_J3_LATERAL_M, UPPER_ARM_LOWER_M))
    t = _mat4_mul(t, _rot_z(q3))
    pts.append((t[0][3], t[1][3], t[2][3]))  # J3 (Upper-Arm Roll +Z)
    t = _mat4_mul(t, _trans(0.0, 0.0, UPPER_ARM_UPPER_M))
    t = _mat4_mul(t, _rot_y(q4))
    pts.append((t[0][3], t[1][3], t[2][3]))  # J4 (Elbow Pitch +Y)
    t = _mat4_mul(t, _trans(0.0, J4_TO_J5_LATERAL_M, FOREARM_LEN_M))
    t = _mat4_mul(t, _rot_z(math.pi))  # Compact wrist fixed mounting frame
    t = _mat4_mul(t, _rot_y(q5))
    pts.append((t[0][3], t[1][3], t[2][3]))  # J5 (Wrist 1 Pitch +Y)
    t = _mat4_mul(t, _trans(*J5_TO_J6_OFFSET_M))
    t = _mat4_mul(t, _rot_z(q6))
    pts.append((t[0][3], t[1][3], t[2][3]))  # J6 (Wrist 2 Yaw +Z)
    t = _mat4_mul(t, _trans(*J6_TO_J7_OFFSET_M))
    t = _mat4_mul(t, _rot_y(-q7))
    pts.append((t[0][3], t[1][3], t[2][3]))  # J7 (Wrist 3 Tool Roll -Y)
    t = _mat4_mul(t, _trans(*J7_TO_TCP_OFFSET_M))
    pts.append((t[0][3], t[1][3], t[2][3]))  # TCP
    return pts


def check_collision(
    q_rad: Sequence[float],
    min_workbench_z_m: float = 0.015,
    plinth_radius_m: float = 0.085,
    plinth_height_m: float = 0.175,
) -> list[str]:
    """Check workbench floor and base-plinth cylinder clearances for J3..TCP."""
    labels = ("J2", "J3", "J4", "J5", "J6", "J7", "TCP")
    pts = fk_7dof_frames(q_rad)
    violations: list[str] = []
    for label, (px, py, pz) in zip(labels[1:], pts[1:]):
        if pz < min_workbench_z_m:
            violations.append(f"{label} below workbench clearance (z={pz:.3f} m < {min_workbench_z_m:.3f} m)")
        if pz < plinth_height_m and math.hypot(px, py) < plinth_radius_m:
            violations.append(
                f"{label} intersects base plinth envelope (r={math.hypot(px, py):.3f} m, z={pz:.3f} m)"
            )
    return violations


def fk_7dof(q_rad: Sequence[float]) -> Pose3D:
    """Compute world pose of the gripper TCP site for 7 joint angles (J1..J7 in radians)."""
    if len(q_rad) != 7 or not all(math.isfinite(q) for q in q_rad):
        raise ValueError("q_rad must contain 7 finite joint angles")
    q1, q2, q3, q4, q5, q6, q7 = [float(q) for q in q_rad]

    t = _mat4_mul(_rot_z(q1), _trans(0.0, J2_LATERAL_M, SHOULDER_HEIGHT_M))
    t = _mat4_mul(t, _rot_y(q2))
    t = _mat4_mul(t, _trans(0.0, J2_TO_J3_LATERAL_M, UPPER_ARM_LOWER_M))
    t = _mat4_mul(t, _rot_z(q3))
    t = _mat4_mul(t, _trans(0.0, 0.0, UPPER_ARM_UPPER_M))
    t = _mat4_mul(t, _rot_y(q4))
    t = _mat4_mul(t, _trans(0.0, J4_TO_J5_LATERAL_M, FOREARM_LEN_M))
    t = _mat4_mul(t, _rot_z(math.pi))  # Compact wrist fixed mounting frame
    t = _mat4_mul(t, _rot_y(q5))
    t = _mat4_mul(t, _trans(*J5_TO_J6_OFFSET_M))
    t = _mat4_mul(t, _rot_z(q6))
    t = _mat4_mul(t, _trans(*J6_TO_J7_OFFSET_M))
    # J7 rolls about local -Y
    t = _mat4_mul(t, _rot_y(-q7))
    t = _mat4_mul(t, _trans(*J7_TO_TCP_OFFSET_M))

    rot = (
        (t[0][0], t[0][1], t[0][2]),
        (t[1][0], t[1][1], t[1][2]),
        (t[2][0], t[2][1], t[2][2]),
    )
    return Pose3D(x=t[0][3], y=t[1][3], z=t[2][3], rot=rot)


def _solve_nxn(m: list[list[float]], b: list[float]) -> list[float]:
    """Solve an N x N linear system via Gaussian elimination with partial pivoting."""
    n = len(b)
    a = [row[:] + [b[i]] for i, row in enumerate(m)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(a[r][col]))
        a[col], a[piv] = a[piv], a[col]
        diag = a[col][col]
        if abs(diag) < 1e-12:
            return [0.0] * n
        for r in range(col + 1, n):
            fac = a[r][col] / diag
            for c in range(col, n + 1):
                a[r][c] -= fac * a[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = a[r][n] - sum(a[r][c] * x[c] for c in range(r + 1, n))
        x[r] = s / a[r][r]
    return x


def ik_7dof(
    x: float,
    y: float,
    z: float,
    seed_rad: Sequence[float] | None = None,
    max_iters: int | None = None,
    tol_m: float = 1e-3,
    damping: float = 0.05,
    rpy_rad: Sequence[float] | None = None,
    target_rot: tuple[tuple[float, float, float], ...] | None = None,
    rot_tol_rad: float = 2e-2,
) -> list[float]:
    """Numerical damped-least-squares 7-DOF redundant IK (3-DOF position or full 6-DOF pose when rpy_rad/target_rot is given)."""
    if not all(math.isfinite(v) for v in (x, y, z)):
        raise ValueError("target coordinates must be finite")

    desired_rot = target_rot
    if rpy_rad is not None:
        if len(rpy_rad) != 3 or not all(math.isfinite(v) for v in rpy_rad):
            raise ValueError("rpy_rad must contain 3 finite Euler angles (roll, pitch, yaw)")
        desired_rot = rpy_to_rot(float(rpy_rad[0]), float(rpy_rad[1]), float(rpy_rad[2]))

    if not all(math.isfinite(t) and t >= 0 for t in (tol_m, rot_tol_rad)):
        raise ValueError("pose tolerances must be finite and nonnegative")
    if target_rot is not None and rpy_rad is None:
        if len(target_rot) != 3 or any(len(row) != 3 or not all(map(math.isfinite, row)) for row in target_rot):
            raise ValueError("target_rot must be a finite 3x3 rotation")
        a, b, c = target_rot
        cross = (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])
        if (abs(math.hypot(*a) - 1) > 1e-6 or abs(math.hypot(*b) - 1) > 1e-6
                or abs(sum(x*y for x, y in zip(a, b))) > 1e-6 or math.dist(cross, c) > 1e-6):
            raise ValueError("target_rot must be a right-handed orthonormal rotation")

    cfgs = [ARMOTHY_UR_7DOF_JOINTS[f"J{k+1}"] for k in range(7)]
    if seed_rad is not None:
        if len(seed_rad) != 7:
            raise ValueError("seed_rad must contain 7 joint angles")
        q = [float(v) for v in seed_rad]
    else:
        q = [math.atan2(y, x) if math.hypot(x, y) > 1e-6 else 0.0, 0.35, 0.0, 0.65, 0.3, 0.0, 0.0]

    eps = 1e-4
    lam2 = damping * damping
    dim = 6 if desired_rot is not None else 3
    iters = (120 if desired_rot is None else 200) if max_iters is None else max_iters
    if not isinstance(iters, int) or iters < 0:
        raise ValueError("max_iters must be a nonnegative integer")

    for iteration in range(iters + 1):
        p = fk_7dof(q)
        pos_err = [x - p.x, y - p.y, z - p.z]
        pos_norm = math.sqrt(pos_err[0] ** 2 + pos_err[1] ** 2 + pos_err[2] ** 2)
        if desired_rot is not None:
            rot_err = _orientation_error(p.rot, desired_rot)
            rot_norm = math.sqrt(rot_err[0] ** 2 + rot_err[1] ** 2 + rot_err[2] ** 2)
            if pos_norm <= tol_m and rot_norm <= rot_tol_rad:
                return q
            err = pos_err + [0.35 * v for v in rot_err]
        else:
            if pos_norm <= tol_m:
                return q
            err = pos_err

        if iteration == iters:
            break

        jac = [[0.0] * 7 for _ in range(dim)]
        for j in range(7):
            q_pert = q[:]
            q_pert[j] += eps
            p2 = fk_7dof(q_pert)
            jac[0][j] = (p2.x - p.x) / eps
            jac[1][j] = (p2.y - p.y) / eps
            jac[2][j] = (p2.z - p.z) / eps
            if desired_rot is not None:
                d_rot = _orientation_error(p.rot, p2.rot)
                jac[3][j] = 0.35 * d_rot[0] / eps
                jac[4][j] = 0.35 * d_rot[1] / eps
                jac[5][j] = 0.35 * d_rot[2] / eps

        jjt = [[0.0] * dim for _ in range(dim)]
        for r in range(dim):
            for c in range(dim):
                jjt[r][c] = sum(jac[r][k] * jac[c][k] for k in range(7)) + (lam2 if r == c else 0.0)
        u = _solve_nxn(jjt, err)
        for j in range(7):
            dq = sum(jac[r][j] * u[r] for r in range(dim))
            q[j] = max(cfgs[j].min_angle_rad, min(cfgs[j].max_angle_rad, q[j] + max(-0.25, min(0.25, dq))))

    detail = f"position residual {pos_norm:.6g} m (limit {tol_m:g} m)"
    if desired_rot is not None:
        detail += f", orientation residual {rot_norm:.6g} rad (limit {rot_tol_rad:g} rad)"
    raise ValueError(f"ik_7dof did not converge: {detail}")


# Legacy aliases pointing to the active 7-DOF solvers
fk_6dof_frames = fk_7dof_frames
fk_6dof = fk_7dof
ik_6dof = ik_7dof


def plan_cartesian_path(
    q_start_rad: Sequence[float],
    target_xyz: tuple[float, float, float],
    steps: int = 8,
    rpy_rad: Sequence[float] | None = None,
) -> list[list[float]]:
    """Generate a collision-checked linear Cartesian path from current pose to target_xyz."""
    start_pose = fk_7dof(q_start_rad)
    n = max(1, int(steps))
    q_prev = [float(v) for v in q_start_rad]
    waypoints: list[list[float]] = []
    for i in range(1, n + 1):
        alpha = i / n
        wx = start_pose.x + alpha * (target_xyz[0] - start_pose.x)
        wy = start_pose.y + alpha * (target_xyz[1] - start_pose.y)
        wz = start_pose.z + alpha * (target_xyz[2] - start_pose.z)
        q_next = ik_7dof(wx, wy, wz, seed_rad=q_prev, rpy_rad=rpy_rad)
        violations = check_collision(q_next)
        if violations:
            raise ValueError(f"Cartesian waypoint {i}/{n} collision: {'; '.join(violations)}")
        waypoints.append(q_next)
        q_prev = q_next
    return waypoints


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
