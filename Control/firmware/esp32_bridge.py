"""Host-side serial bridge between Raspberry Pi 5 supervisors and the ESP32 MCU.

Supports the hardened armothy-esp32-v4 protocol:
  - Per-axis trapezoidal MOVE <axis> <target_steps> <max_speed_hz> <accel_hz_s>
  - Synchronized J1/J2 MOVE_SYNC <t0> <v0> <a0> <t1> <v1> <a1>
  - Onboard debounced HOME + HOME_LIMIT travel caps, LIMIT, FERR, ZERO, ENABLE,
    ESTOP, ESTOP_DROP, CLEAR_FAULT
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import Protocol

from joints import ARMOTHY_JOINTS, JointConfig
from supervisor import JointSupervisor, SupervisorStatus
from trajectory import MultiAxisTrajectory, plan_synchronized_move

DEFAULT_BAUDRATE = 460800


class LineTransport(Protocol):
    def write_line(self, line: str) -> None: ...
    def read_line(self) -> str | None: ...


class SerialLineTransport:
    """Thin pyserial wrapper for Pi 5 <-> ESP32 USB-Serial communication."""

    def __init__(self, port: str, baudrate: int = DEFAULT_BAUDRATE, timeout_s: float = 0.05):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("pyserial is required for SerialLineTransport") from exc
        try:
            self._ser = serial.Serial(port=port, baudrate=baudrate, timeout=timeout_s)
        except OSError as exc:
            # macOS software PTYs (/dev/ttys*) reject non-POSIX baudrates (e.g. 460800)
            # via IOSSIOSPEED with ENOTTY (errno 25); PTYs ignore baudrate anyway.
            is_pty = port.startswith("/dev/ttys") or port.startswith("/dev/pts/")
            if is_pty and baudrate != 115200 and getattr(exc, "errno", None) == 25:
                self._ser = serial.Serial(port=port, baudrate=115200, timeout=timeout_s)
            else:
                raise

    def write_line(self, line: str) -> None:
        self._ser.write((line.rstrip("\r\n") + "\n").encode("ascii"))
        self._ser.flush()

    def read_line(self) -> str | None:
        raw = self._ser.readline()
        if not raw:
            return None
        return raw.decode("ascii", errors="replace").strip()

    def close(self) -> None:
        self._ser.close()


@dataclass(frozen=True)
class Esp32Telemetry:
    ms: int
    fault_hold: bool
    fault: str
    en_grav: bool
    en_other: bool
    homed: tuple[bool, bool]
    mode: tuple[int, int]
    steps: tuple[int, ...]
    speed_hz: tuple[float, float]
    enc: tuple[int, int]
    enc_ab: tuple[int, int]
    enc_fault: tuple[bool, bool]
    home: tuple[bool, bool]
    grip_steps: int = 0
    grip_mm: float = 40.0


def parse_telemetry_line(line: str) -> Esp32Telemetry | None:
    """Parse one JSON telemetry line from the ESP32.

    Returns None for non-telemetry, truncated, or malformed lines instead of
    raising KeyError/IndexError/ValueError inside the polling loop.
    """
    try:
        payload = json.loads(line)
        if not isinstance(payload, dict) or payload.get("type") != "telem":
            return None
        steps_raw = payload["steps"]
        enc_raw = payload["enc"]
        enc_ab_raw = payload["enc_ab"]
        enc_fault_raw = payload["enc_fault"]
        home_raw = payload["home"]
        homed_raw = payload.get("homed", [False, False])
        mode_raw = payload.get("mode", [0, 0])
        speed_raw = payload.get("speed_hz", [0.0, 0.0])
        if (
            len(steps_raw) < 2
            or len(enc_raw) < 2
            or len(enc_ab_raw) < 2
            or len(enc_fault_raw) < 2
            or len(home_raw) < 2
            or len(homed_raw) < 2
            or len(mode_raw) < 2
            or len(speed_raw) < 2
        ):
            return None
        return Esp32Telemetry(
            ms=int(payload["ms"]),
            fault_hold=bool(payload["fault_hold"]),
            fault=str(payload.get("fault", "")),
            en_grav=bool(payload["en_grav"]),
            en_other=bool(payload["en_other"]),
            homed=(bool(homed_raw[0]), bool(homed_raw[1])),
            mode=(int(mode_raw[0]), int(mode_raw[1])),
            steps=tuple(int(v) for v in steps_raw),
            speed_hz=(float(speed_raw[0]), float(speed_raw[1])),
            enc=(int(enc_raw[0]), int(enc_raw[1])),
            enc_ab=(int(enc_ab_raw[0]), int(enc_ab_raw[1])),
            enc_fault=(bool(enc_fault_raw[0]), bool(enc_fault_raw[1])),
            home=(bool(home_raw[0]), bool(home_raw[1])),
            grip_steps=int(payload.get('grip_steps', 0)),
            grip_mm=float(payload.get('grip_mm', 40.0)),
        )
    except (json.JSONDecodeError, KeyError, IndexError, TypeError, ValueError):
        return None


class ArmothyEsp32Bridge:
    """Coordinates J1/J2 JointSupervisors and synchronized moves with the ESP32."""

    AXIS_INDEX = {"J1": 0, "J2": 1}

    def __init__(
        self,
        transport: LineTransport,
        configs: dict[str, JointConfig] | None = None,
    ):
        self.transport = transport
        self.configs = configs or dict(ARMOTHY_JOINTS)
        self.supervisors = {
            name: JointSupervisor(cfg) for name, cfg in self.configs.items()
        }

    def ping(self) -> None:
        self.transport.write_line("PING")

    def configure_safety_limits(self) -> None:
        """Push soft limits, following-error thresholds, and homing travel caps to the ESP32."""
        for name, idx in self.AXIS_INDEX.items():
            cfg = self.configs[name]
            lo = min(cfg.angle_to_steps(cfg.min_angle_rad), cfg.angle_to_steps(cfg.max_angle_rad))
            hi = max(cfg.angle_to_steps(cfg.min_angle_rad), cfg.angle_to_steps(cfg.max_angle_rad))
            ferr = abs(cfg.angle_to_steps(cfg.following_error_limit_rad))
            span = max(1, hi - lo)
            max_approach = int(math.ceil(span * 1.1))
            max_backoff = max(100, abs(cfg.angle_to_steps(math.radians(15.0))))
            self.transport.write_line(f"LIMIT {idx} {lo} {hi}")
            self.transport.write_line(f"FERR {idx} {ferr}")
            self.transport.write_line(f"HOME_LIMIT {idx} {max_approach} {max_backoff}")

    def set_following_error_enabled(self, enabled: bool) -> None:
        """Enable or disable ESP32 local following-error trips (for bare-board bench testing)."""
        for name, idx in self.AXIS_INDEX.items():
            cfg = self.configs[name]
            ferr = abs(cfg.angle_to_steps(cfg.following_error_limit_rad)) if enabled else 0
            self.transport.write_line(f"FERR {idx} {ferr}")

    def set_enables(self, gravity_enabled: bool, other_enabled: bool) -> None:
        self.transport.write_line(
            f"ENABLE {1 if gravity_enabled else 0} {1 if other_enabled else 0}"
        )

    def start_homing(
        self,
        joint: str,
        direction: int = -1,
        approach_rad_s: float = math.radians(10.0),
        backoff_rad_s: float = math.radians(3.0),
    ) -> SupervisorStatus:
        sup = self.supervisors[joint]
        cfg = self.configs[joint]
        st = sup.start_homing()
        app_hz = cfg.step_rate_hz(approach_rad_s)
        back_hz = cfg.step_rate_hz(backoff_rad_s)
        self.transport.write_line(
            f"HOME {self.AXIS_INDEX[joint]} {1 if direction >= 0 else -1} {app_hz:.1f} {back_hz:.1f}"
        )
        return st

    def estop(self, drop_torque: bool = False) -> dict[str, SupervisorStatus]:
        self.transport.write_line("ESTOP_DROP" if drop_torque else "ESTOP")
        return {
            name: sup.e_stop(drop_torque=drop_torque)
            for name, sup in self.supervisors.items()
        }

    def clear_fault_and_rehome(self) -> dict[str, SupervisorStatus]:
        self.transport.write_line("CLEAR_FAULT")
        return {
            name: sup.clear_fault_and_rehome()
            for name, sup in self.supervisors.items()
        }

    def zero_axis(self, joint: str) -> None:
        self.transport.write_line(f"ZERO {self.AXIS_INDEX[joint]}")

    def move_joint(
        self,
        joint: str,
        target_rad: float,
        speed_rad_s: float | None = None,
        accel_rad_s2: float | None = None,
    ) -> int:
        """Validate target via JointSupervisor and transmit ramped MOVE to ESP32."""
        sup = self.supervisors[joint]
        cfg = self.configs[joint]
        target_steps = sup.command_target(target_rad)
        speed = cfg.max_speed_rad_s if speed_rad_s is None else speed_rad_s
        accel = cfg.max_accel_rad_s2 if accel_rad_s2 is None else accel_rad_s2
        if not math.isfinite(speed) or speed <= 0 or speed > cfg.max_speed_rad_s:
            raise ValueError(f"{joint}: speed must be in (0, max_speed_rad_s]")
        if not math.isfinite(accel) or accel <= 0 or accel > cfg.max_accel_rad_s2:
            raise ValueError(f"{joint}: accel must be in (0, max_accel_rad_s2]")
        vmax_hz = cfg.step_rate_hz(speed)
        accel_hz_s = cfg.step_rate_hz(accel)
        self.transport.write_line(
            f"MOVE {self.AXIS_INDEX[joint]} {target_steps} {vmax_hz:.1f} {accel_hz_s:.1f}"
        )
        return target_steps

    def move_all(self, targets_steps: list[int], duration_ms: int = 1500) -> None:
        """Send synchronized 6-DOF MOVE_ALL command (armothy-esp32-v4)."""
        if len(targets_steps) != 6:
            raise ValueError("targets_steps must have 6 integers")
        t = [int(v) for v in targets_steps]
        self.transport.write_line(f"MOVE_ALL {t[0]} {t[1]} {t[2]} {t[3]} {t[4]} {t[5]} {max(50, int(duration_ms))}")

    def grip(self, opening_mm: float) -> None:
        """Command 24BYJ-48 gripper opening in mm [0.0..40.0] (armothy-esp32-v4)."""
        if not (0.0 <= opening_mm <= 40.0):
            raise ValueError("opening_mm must be in [0.0, 40.0]")
        self.transport.write_line(f"GRIP {opening_mm:.2f}")

    def grip_zero(self) -> None:
        """Zero 24BYJ-48 gripper at closed stop (0 mm)."""
        self.transport.write_line("GRIP_ZERO")

    def move_synchronized(
        self,
        starts_rad: dict[str, float],
        targets_rad: dict[str, float],
        speed_scale: float = 1.0,
    ) -> MultiAxisTrajectory:
        """Plan a time-synchronized J1/J2 move and send MOVE_SYNC to ESP32."""
        traj = plan_synchronized_move(self.configs, starts_rad, targets_rad, speed_scale=speed_scale)
        # Validate both supervisors before emitting serial traffic
        t0 = self.supervisors["J1"].command_target(targets_rad["J1"])
        t1 = self.supervisors["J2"].command_target(targets_rad["J2"])
        s0, s1 = traj.segments["J1"], traj.segments["J2"]
        v0 = max(20.0, self.configs["J1"].step_rate_hz(s0.peak_speed_rad_s))
        a0 = max(50.0, self.configs["J1"].step_rate_hz(s0.accel_rad_s2))
        v1 = max(20.0, self.configs["J2"].step_rate_hz(s1.peak_speed_rad_s))
        a1 = max(50.0, self.configs["J2"].step_rate_hz(s1.accel_rad_s2))
        self.transport.write_line(f"MOVE_SYNC {t0} {v0:.1f} {a0:.1f} {t1} {v1:.1f} {a1:.1f}")
        return traj

    def poll_telemetry(self) -> Esp32Telemetry | None:
        telem: Esp32Telemetry | None = None
        for _ in range(16):
            line = self.transport.read_line()
            if not line:
                break
            parsed = parse_telemetry_line(line)
            if parsed is not None:
                telem = parsed
                break
        if telem is None:
            return None
        for name, idx in self.AXIS_INDEX.items():
            if name not in self.supervisors:
                continue
            sup = self.supervisors[name]
            if telem.enc_fault[idx] or telem.fault_hold:
                reason = telem.fault or f"ESP32 encoder fault on {name}"
                sup.e_stop(reason=reason, drop_torque=False)
                if telem.enc_fault[idx] and not telem.fault_hold:
                    self.transport.write_line("ESTOP")
        return telem
