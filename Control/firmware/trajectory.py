"""Time-synchronized multi-axis trapezoidal trajectory planner.

Computes a shared move duration across all participating joints so every axis
starts, accelerates, cruises, and finishes together while respecting each
joint's individual speed, acceleration, and soft-limit bounds.
"""
from dataclasses import dataclass
import math

from joints import JointConfig, plan_trapezoidal_move


@dataclass(frozen=True)
class AxisSegment:
    joint: str
    start_rad: float
    target_rad: float
    peak_speed_rad_s: float
    accel_rad_s2: float
    accel_time_s: float
    cruise_time_s: float
    total_time_s: float

    def sample(self, t_s: float) -> tuple[float, float, float]:
        """Return (position_rad, velocity_rad_s, accel_rad_s2) at time t_s."""
        if t_s <= 0.0 or self.total_time_s == 0.0:
            return (self.start_rad, 0.0, 0.0)
        if t_s >= self.total_time_s:
            return (self.target_rad, 0.0, 0.0)

        sign = 1.0 if self.target_rad >= self.start_rad else -1.0
        ta = self.accel_time_s
        tc = self.cruise_time_s
        v = self.peak_speed_rad_s
        a = self.accel_rad_s2

        if t_s < ta:
            p = 0.5 * a * t_s * t_s
            return (self.start_rad + sign * p, sign * a * t_s, sign * a)
        if t_s < ta + tc:
            p = 0.5 * a * ta * ta + v * (t_s - ta)
            return (self.start_rad + sign * p, sign * v, 0.0)
        td = self.total_time_s - t_s
        dist = abs(self.target_rad - self.start_rad)
        p = dist - 0.5 * a * td * td
        return (self.start_rad + sign * p, sign * a * td, -sign * a)


@dataclass(frozen=True)
class MultiAxisTrajectory:
    duration_s: float
    segments: dict[str, AxisSegment]

    def sample(self, t_s: float) -> dict[str, tuple[float, float, float]]:
        return {name: seg.sample(t_s) for name, seg in self.segments.items()}

    def discretize(self, dt_s: float) -> list[tuple[float, dict[str, tuple[float, float, float]]]]:
        if dt_s <= 0.0 or not math.isfinite(dt_s):
            raise ValueError("dt_s must be positive and finite")
        if self.duration_s == 0.0:
            return [(0.0, self.sample(0.0))]
        steps = max(1, math.ceil(self.duration_s / dt_s))
        out = []
        for idx in range(steps + 1):
            t = min(self.duration_s, idx * dt_s)
            out.append((t, self.sample(t)))
        return out


def plan_synchronized_move(
    configs: dict[str, JointConfig],
    starts_rad: dict[str, float],
    targets_rad: dict[str, float],
    speed_scale: float = 1.0,
) -> MultiAxisTrajectory:
    """Plan a time-synchronized move across all joints in `targets_rad`."""
    if not targets_rad:
        raise ValueError("targets_rad must not be empty")
    unconstrained = {}
    for name, target in targets_rad.items():
        if name not in configs or name not in starts_rad:
            raise ValueError(f"missing config or start angle for joint {name}")
        unconstrained[name] = plan_trapezoidal_move(
            configs[name], starts_rad[name], target, speed_scale=speed_scale
        )

    # Governing duration is the slowest axis; preserve its accel/cruise timing ratio
    governor_name = max(unconstrained, key=lambda n: unconstrained[n].total_time_s)
    gov = unconstrained[governor_name]
    T = gov.total_time_s
    if T == 0.0:
        segs = {
            name: AxisSegment(name, starts_rad[name], targets_rad[name], 0.0, 0.0, 0.0, 0.0, 0.0)
            for name in targets_rad
        }
        return MultiAxisTrajectory(duration_s=0.0, segments=segs)

    ta = gov.accel_time_s
    tc = gov.cruise_time_s
    # Stretch every phase by the same factor: speed falls by that factor
    # and acceleration by its square, while each axis covers the same distance.
    stretch = 1.0
    for name, profile in unconstrained.items():
        cfg = configs[name]
        speed = profile.distance_rad / (ta + tc)
        speed_ratio = speed / (cfg.max_speed_rad_s * speed_scale)
        accel_ratio = (speed / ta) / (cfg.max_accel_rad_s2 * speed_scale)
        stretch = max(stretch, speed_ratio, math.sqrt(accel_ratio))
    ta *= stretch
    tc *= stretch
    T = 2 * ta + tc
    segs: dict[str, AxisSegment] = {}
    for name, target in targets_rad.items():
        dist = abs(target - starts_rad[name])
        if dist == 0.0:
            segs[name] = AxisSegment(name, starts_rad[name], target, 0.0, 0.0, 0.0, 0.0, T)
            continue
        # For fixed ta and tc: dist = v * (ta + tc) => v = dist / (ta + tc), a = v / ta
        v = dist / (ta + tc)
        a = v / ta
        segs[name] = AxisSegment(name, starts_rad[name], target, v, a, ta, tc, T)
    return MultiAxisTrajectory(duration_s=T, segments=segs)
