"""Joint mechanical configuration, step scaling, and move-profile helpers.

Hardware-independent definitions for Armothy's stepper-driven joints.
Provides exact conversions between joint angles (radians/degrees) and
microstepped motor commands, plus soft-limit checks and symmetric
trapezoidal/triangular rest-to-rest move estimates.

These are geometric and kinematic conversions only; physical speed,
torque margin, backlash, and travel limits must be verified on hardware.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class JointConfig:
    """Kinematic and safety configuration for one revolute stepper joint."""
    name: str
    gear_ratio: float
    motor_full_steps: int = 200
    microstepping: int = 16
    min_angle_rad: float = -math.pi
    max_angle_rad: float = math.pi
    max_speed_rad_s: float = math.radians(60.0)
    max_accel_rad_s2: float = math.radians(120.0)
    encoder_slots: int = 36
    gravity_loaded: bool = False
    following_error_limit_rad: float = math.radians(6.0)
    home_angle_rad: float = 0.0
    invert_motor_dir: bool = False

    def __post_init__(self):
        if not self.name or not isinstance(self.name, str):
            raise ValueError("name must be a non-empty string")
        if not math.isfinite(self.gear_ratio) or self.gear_ratio <= 0:
            raise ValueError("gear_ratio must be positive and finite")
        if type(self.motor_full_steps) is not int or self.motor_full_steps < 1:
            raise ValueError("motor_full_steps must be a positive integer")
        if type(self.microstepping) is not int or self.microstepping not in (1, 2, 4, 8, 16, 32):
            raise ValueError("microstepping must be a standard power-of-two divider (1..32)")
        if not (math.isfinite(self.min_angle_rad) and math.isfinite(self.max_angle_rad)):
            raise ValueError("angle limits must be finite")
        if self.min_angle_rad >= self.max_angle_rad:
            raise ValueError("min_angle_rad must be strictly less than max_angle_rad")
        if not (self.min_angle_rad <= self.home_angle_rad <= self.max_angle_rad):
            raise ValueError("home_angle_rad must lie within [min_angle_rad, max_angle_rad]")
        if not math.isfinite(self.max_speed_rad_s) or self.max_speed_rad_s <= 0:
            raise ValueError("max_speed_rad_s must be positive and finite")
        if not math.isfinite(self.max_accel_rad_s2) or self.max_accel_rad_s2 <= 0:
            raise ValueError("max_accel_rad_s2 must be positive and finite")
        if type(self.encoder_slots) is not int or self.encoder_slots < 1:
            raise ValueError("encoder_slots must be a positive integer")
        if not math.isfinite(self.following_error_limit_rad) or self.following_error_limit_rad <= 0:
            raise ValueError("following_error_limit_rad must be positive and finite")

    @property
    def steps_per_output_rev(self) -> float:
        """Microsteps required for one full 360-degree output revolution."""
        return self.motor_full_steps * self.microstepping * self.gear_ratio

    @property
    def radians_per_step(self) -> float:
        return math.tau / self.steps_per_output_rev

    @property
    def degrees_per_step(self) -> float:
        return 360.0 / self.steps_per_output_rev

    @property
    def encoder_counts_per_rev(self) -> int:
        return 4 * self.encoder_slots

    @property
    def max_step_rate_hz(self) -> float:
        return self.step_rate_hz(self.max_speed_rad_s)

    def angle_to_steps(self, angle_rad: float) -> int:
        """Convert an output angle (relative to home=0) to nearest signed microstep."""
        if isinstance(angle_rad, bool) or not math.isfinite(angle_rad):
            raise ValueError("angle_rad must be finite")
        sign = -1 if self.invert_motor_dir else 1
        return sign * round(angle_rad / self.radians_per_step)

    def steps_to_angle(self, steps: int) -> float:
        """Convert signed microsteps back to output angle in radians."""
        if type(steps) is not int:
            raise ValueError("steps must be an integer")
        sign = -1 if self.invert_motor_dir else 1
        return sign * steps * self.radians_per_step

    def step_rate_hz(self, speed_rad_s: float) -> float:
        """Convert output angular speed (rad/s) to A4988 STEP pulse frequency (Hz)."""
        if isinstance(speed_rad_s, bool) or not math.isfinite(speed_rad_s):
            raise ValueError("speed_rad_s must be finite")
        return abs(speed_rad_s) / self.radians_per_step

    def within_limits(self, angle_rad: float) -> bool:
        if isinstance(angle_rad, bool) or not math.isfinite(angle_rad):
            return False
        return self.min_angle_rad <= angle_rad <= self.max_angle_rad

    def check_target(self, target_rad: float) -> float:
        if not self.within_limits(target_rad):
            raise ValueError(
                f"{self.name}: target {math.degrees(target_rad):.2f} deg outside "
                f"[{math.degrees(self.min_angle_rad):.1f}, {math.degrees(self.max_angle_rad):.1f}] deg"
            )
        return target_rad


@dataclass(frozen=True)
class MoveProfile:
    """Symmetric rest-to-rest trapezoidal (or triangular) move summary."""
    distance_rad: float
    peak_speed_rad_s: float
    peak_step_rate_hz: float
    accel_time_s: float
    cruise_time_s: float
    total_time_s: float
    triangular: bool


def plan_trapezoidal_move(
    config: JointConfig,
    start_rad: float,
    target_rad: float,
    speed_scale: float = 1.0,
) -> MoveProfile:
    """Plan a bounded rest-to-rest trapezoidal/triangular move within joint limits."""
    config.check_target(start_rad)
    config.check_target(target_rad)
    if isinstance(speed_scale, bool) or not math.isfinite(speed_scale) or not (0.0 < speed_scale <= 1.0):
        raise ValueError("speed_scale must be in (0.0, 1.0]")

    dist = abs(target_rad - start_rad)
    if dist == 0.0:
        return MoveProfile(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, True)

    v_max = config.max_speed_rad_s * speed_scale
    a_max = config.max_accel_rad_s2 * speed_scale
    d_accel_full = (v_max * v_max) / a_max

    if dist <= d_accel_full:
        v_peak = math.sqrt(dist * a_max)
        t_acc = v_peak / a_max
        return MoveProfile(
            distance_rad=dist,
            peak_speed_rad_s=v_peak,
            peak_step_rate_hz=config.step_rate_hz(v_peak),
            accel_time_s=t_acc,
            cruise_time_s=0.0,
            total_time_s=2.0 * t_acc,
            triangular=True,
        )

    t_acc = v_max / a_max
    d_cruise = dist - d_accel_full
    t_cruise = d_cruise / v_max
    return MoveProfile(
        distance_rad=dist,
        peak_speed_rad_s=v_max,
        peak_step_rate_hz=config.step_rate_hz(v_max),
        accel_time_s=t_acc,
        cruise_time_s=t_cruise,
        total_time_s=2.0 * t_acc + t_cruise,
        triangular=False,
    )


# Current Armothy UR-style coaxial 7-DOF redundant baseline (A4988 at 1/16 microstepping):
# - J1:  6:1 coaxial planetary (12T/24T/60T), 19,200 microsteps/rev, 36-slot optical disk (Base Yaw +Z)
# - J2: 36:1 two-stage coaxial planetary (12T/24T/60T m=1.1 x 2), 115,200 microsteps/rev, 36-slot optical disk (Shoulder Pitch +Y)
# - J3:  4:1 coaxial planetary (18T/18T/54T m=1.0, slip-on GT2), 12,800 microsteps/rev, 24-slot optical disk (Upper-Arm Roll +Z)
# - J4: 24:1 two-stage coaxial planetary (S1 12T/24T/60T, S2 20T/20T/60T m=1.0), 76,800 microsteps/rev, 24-slot optical disk (Elbow Pitch +Y)
# - J5:  4:1 coaxial planetary (18T/18T/54T m=1.0), 12,800 microsteps/rev, 24-slot optical disk (Wrist 1 Pitch +Y)
# - J6:  4:1 coaxial planetary (18T/18T/54T m=1.0, slip-on GT2), 12,800 microsteps/rev, 24-slot optical disk (Wrist 2 Yaw +Z)
# - J7:  1:1 direct slip-on GT2 flange, 3,200 microsteps/rev, 24-slot front optical disk (Wrist 3 Tool Roll -Y)
ARMOTHY_J1 = JointConfig(
    name="J1",
    gear_ratio=6.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.pi,
    max_angle_rad=math.pi,
    max_speed_rad_s=math.radians(60.0),
    max_accel_rad_s2=math.radians(120.0),
    encoder_slots=36,
    gravity_loaded=False,
    following_error_limit_rad=math.radians(6.0),
    home_angle_rad=0.0,
)

ARMOTHY_J2 = JointConfig(
    name="J2",
    gear_ratio=36.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.pi / 2.0,
    max_angle_rad=math.pi / 2.0,
    max_speed_rad_s=math.radians(30.0),
    max_accel_rad_s2=math.radians(60.0),
    encoder_slots=36,
    gravity_loaded=True,
    following_error_limit_rad=math.radians(6.0),
    home_angle_rad=0.0,
)

ARMOTHY_JOINTS: dict[str, JointConfig] = {
    "J1": ARMOTHY_J1,
    "J2": ARMOTHY_J2,
}


ARMOTHY_J3 = JointConfig(
    name="J3",
    gear_ratio=4.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.pi,
    max_angle_rad=math.pi,
    max_speed_rad_s=math.radians(90.0),
    max_accel_rad_s2=math.radians(180.0),
    encoder_slots=24,
    gravity_loaded=False,
    following_error_limit_rad=math.radians(8.0),
    home_angle_rad=0.0,
)

ARMOTHY_J4 = JointConfig(
    name="J4",
    gear_ratio=24.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.radians(135.0),
    max_angle_rad=math.radians(135.0),
    max_speed_rad_s=math.radians(45.0),
    max_accel_rad_s2=math.radians(90.0),
    encoder_slots=24,
    gravity_loaded=True,
    following_error_limit_rad=math.radians(7.5),
    home_angle_rad=0.0,
)

ARMOTHY_J5 = JointConfig(
    name="J5",
    gear_ratio=4.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.radians(110.0),
    max_angle_rad=math.radians(110.0),
    max_speed_rad_s=math.radians(90.0),
    max_accel_rad_s2=math.radians(180.0),
    encoder_slots=24,
    gravity_loaded=True,
    following_error_limit_rad=math.radians(8.0),
    home_angle_rad=0.0,
)

ARMOTHY_J6 = JointConfig(
    name="J6",
    gear_ratio=4.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.pi,
    max_angle_rad=math.pi,
    max_speed_rad_s=math.radians(90.0),
    max_accel_rad_s2=math.radians(180.0),
    encoder_slots=24,
    gravity_loaded=False,
    following_error_limit_rad=math.radians(8.0),
    home_angle_rad=0.0,
)

ARMOTHY_J7 = JointConfig(
    name="J7",
    gear_ratio=1.0,
    motor_full_steps=200,
    microstepping=16,
    min_angle_rad=-math.pi,
    max_angle_rad=math.pi,
    max_speed_rad_s=math.radians(180.0),
    max_accel_rad_s2=math.radians(360.0),
    encoder_slots=24,
    gravity_loaded=False,
    following_error_limit_rad=math.radians(8.0),
    home_angle_rad=0.0,
)


@dataclass(frozen=True)
class GripperConfig:
    """24BYJ-48 (ULN2003 8-step half-step, 4075.7728 half-steps/rev) + 12T M1.25 rack-and-pinion gripper."""
    half_steps_per_rev: float = 4075.7728
    pinion_pitch_dia_mm: float = 15.0
    max_opening_mm: float = 40.0
    max_step_rate_hz: float = 500.0

    @property
    def half_steps_per_mm_opening(self) -> float:
        return self.half_steps_per_rev / (2.0 * math.pi * self.pinion_pitch_dia_mm)

    def opening_mm_to_steps(self, opening_mm: float) -> int:
        if isinstance(opening_mm, bool) or not math.isfinite(opening_mm) or not (0.0 <= opening_mm <= self.max_opening_mm):
            raise ValueError(f"opening_mm must be in [0.0, {self.max_opening_mm}]")
        return round(opening_mm * self.half_steps_per_mm_opening)


ARMOTHY_GRIPPER = GripperConfig()

ARMOTHY_UR_7DOF_JOINTS: dict[str, JointConfig] = {
    "J1": ARMOTHY_J1,
    "J2": ARMOTHY_J2,
    "J3": ARMOTHY_J3,
    "J4": ARMOTHY_J4,
    "J5": ARMOTHY_J5,
    "J6": ARMOTHY_J6,
    "J7": ARMOTHY_J7,
}
# Legacy alias retained during transition; points to active 7-DOF joint table.
ARMOTHY_UR_6DOF_JOINTS: dict[str, JointConfig] = ARMOTHY_UR_7DOF_JOINTS
