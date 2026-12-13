"""Host-side serial bridge between Raspberry Pi 5 supervisors and the ESP32 MCU.

Supports the hardened armothy-esp32-v5 protocol (7-DOF):
  - Per-axis trapezoidal MOVE <axis> <target_steps> <max_speed_hz> <accel_hz_s>
  - Synchronized J1/J2 MOVE_SYNC <t0> <v0> <a0> <t1> <v1> <a1>
  - Onboard debounced HOME + HOME_LIMIT travel caps, LIMIT, FERR, ZERO, ENABLE,
    ESTOP, ESTOP_DROP, CLEAR_FAULT
"""
from __future__ import annotations

from binascii import crc_hqx
from collections import deque
from dataclasses import dataclass
import json
import math
import threading
import time
from typing import Protocol

from joints import ARMOTHY_UR_7DOF_JOINTS, JointConfig
from supervisor import JointSupervisor, SupervisorStatus
from trajectory import MultiAxisTrajectory, plan_synchronized_move

DEFAULT_BAUDRATE = 460800


def encode_command(line: str) -> bytes:
    payload = line.removesuffix("\n").removesuffix("\r").encode("ascii")
    if not payload or len(payload) > 185 or any(b < 32 or b > 126 for b in payload):
        raise ValueError("Expected one printable ASCII command of 1..185 bytes")
    return f"@{crc_hqx(payload, 0xffff):04X} ".encode("ascii") + payload + b"\n"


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
        self._ser = serial.Serial(port=None, baudrate=baudrate, timeout=timeout_s)
        self._ser.dtr = False
        self._ser.rts = False
        self._ser.port = port
        try:
            self._ser.open()
        except OSError as exc:
            # macOS software PTYs (/dev/ttys*) reject non-POSIX baudrates (e.g. 460800)
            # via IOSSIOSPEED with ENOTTY (errno 25); PTYs ignore baudrate anyway.
            is_pty = port.startswith("/dev/ttys") or port.startswith("/dev/pts/")
            if is_pty and baudrate != 115200 and getattr(exc, "errno", None) == 25:
                self._ser.baudrate = 115200
                self._ser.open()
            else:
                raise

        self._rx_lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._lines: deque[str] = deque()
        self._partial = b""
        self._discarding = False

    def write_line(self, line: str) -> None:
        with self._tx_lock:
            self._ser.write(encode_command(line))
            self._ser.flush()

    def _receive(self) -> None:
        # Snapshot the pending bytes so a continuous producer cannot monopolize a poll.
        raw = self._ser.read(self._ser.in_waiting or 1)
        pending = self._ser.in_waiting
        if pending:
            raw += self._ser.read(pending)
        frames = (self._partial + raw).split(b"\n")
        self._partial = frames.pop()
        for frame in frames:
            if not self._discarding and len(frame) <= 4096:
                self._lines.append(frame.decode("ascii", errors="replace").strip())
            self._discarding = False
        if self._discarding or len(self._partial) > 4096:
            self._partial = b""
            self._discarding = True

    def read_line(self) -> str | None:
        with self._rx_lock:
            if not self._lines:
                self._receive()
            return self._lines.popleft() if self._lines else None

    def read_pending_lines(self) -> list[str]:
        with self._rx_lock:
            if not self._lines or self._ser.in_waiting:
                self._receive()
            lines = list(self._lines)
            self._lines.clear()
            return lines

    def has_pending_input(self) -> bool:
        with self._rx_lock:
            return bool(self._lines or self._ser.in_waiting)

    def close(self) -> None:
        with self._rx_lock, self._tx_lock:
            self._ser.close()


@dataclass(frozen=True)
class Esp32Telemetry:
    ms: int
    fault_hold: bool
    fault: str
    en_grav: bool
    en_other: bool
    homed: tuple[bool, ...]
    mode: tuple[int, ...]
    steps: tuple[int, ...]
    speed_hz: tuple[float, ...]
    enc: tuple[int, int]
    enc_ab: tuple[int, int]
    enc_fault: tuple[bool, bool]
    home: tuple[bool, bool]
    grip_steps: int | None = 0
    grip_mm: float | None = 40.0
    grip_owned_by_pi5: bool = False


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
            homed=tuple(bool(v) for v in homed_raw),
            mode=tuple(int(v) for v in mode_raw),
            steps=tuple(int(v) for v in steps_raw),
            speed_hz=tuple(float(v) for v in speed_raw),
            enc=(int(enc_raw[0]), int(enc_raw[1])),
            enc_ab=(int(enc_ab_raw[0]), int(enc_ab_raw[1])),
            enc_fault=(bool(enc_fault_raw[0]), bool(enc_fault_raw[1])),
            home=(bool(home_raw[0]), bool(home_raw[1])),
            grip_steps=None if payload.get('grip_owned_by_pi5') else int(payload.get('grip_steps', 0)),
            grip_mm=None if payload.get('grip_owned_by_pi5') else float(payload.get('grip_mm', 40.0)),
            grip_owned_by_pi5=bool(payload.get('grip_owned_by_pi5', False)),
        )
    except (json.JSONDecodeError, KeyError, IndexError, TypeError, ValueError):
        return None


class ArmothyEsp32Bridge:
    """Coordinates J1-J7 JointSupervisors and synchronized moves with the ESP32."""

    AXIS_INDEX = {"J1": 0, "J2": 1, "J3": 2, "J4": 3, "J5": 4, "J6": 5, "J7": 6}
    ESP32_ENCODER_AXES = frozenset({"J1", "J2"})

    def __init__(
        self,
        transport: LineTransport,
        configs: dict[str, JointConfig] | None = None,
    ):
        self.transport = transport
        self.configs = dict(ARMOTHY_UR_7DOF_JOINTS) if configs is None else configs
        self._telemetry: Esp32Telemetry | None = None
        self._received_at = 0.0
        self._replies: deque[dict] = deque(maxlen=128)
        self.supervisors = {
            name: JointSupervisor(cfg) for name, cfg in self.configs.items()
        }

    def ping(self) -> None:
        self.transport.write_line("PING")

    def configure_safety_limits(self) -> None:
        """Push soft limits, following-error thresholds (J1/J2), and homing travel caps to the ESP32."""
        for name, cfg in self.configs.items():
            idx = self.AXIS_INDEX[name]
            lo = min(cfg.angle_to_steps(cfg.min_angle_rad), cfg.angle_to_steps(cfg.max_angle_rad))
            hi = max(cfg.angle_to_steps(cfg.min_angle_rad), cfg.angle_to_steps(cfg.max_angle_rad))
            span = max(1, hi - lo)
            max_approach = int(math.ceil(span * 1.1))
            max_backoff = max(100, abs(cfg.angle_to_steps(math.radians(15.0))))
            self.transport.write_line(f"LIMIT {idx} {lo} {hi}")
            if name in self.ESP32_ENCODER_AXES:
                ferr = abs(cfg.angle_to_steps(cfg.following_error_limit_rad))
                self.transport.write_line(f"FERR {idx} {ferr}")
            self.transport.write_line(f"HOME_LIMIT {idx} {max_approach} {max_backoff}")

    def set_following_error_enabled(self, enabled: bool) -> None:
        """Enable or disable ESP32 local following-error trips (J1/J2, for bare-board bench testing)."""
        for name, cfg in self.configs.items():
            if name not in self.ESP32_ENCODER_AXES:
                continue
            idx = self.AXIS_INDEX[name]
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

    def home_jog(
        self,
        joint: str,
        direction: int,
        speed_hz: float,
        max_steps: int,
        stage: int = 0,
    ) -> None:
        """Use the approach direction for both stages on Pi 5-sensed axes."""
        d = 1 if direction >= 0 else -1
        self.transport.write_line(
            f"HOME_JOG {self.AXIS_INDEX[joint]} {d} {speed_hz:.1f} {max(1, int(max_steps))} {2 if stage else 0}"
        )

    def stop_axis(self, joint: str) -> None:
        """Stop a single axis cleanly to MODE_IDLE without faulting other axes."""
        self.transport.write_line(f"STOP {self.AXIS_INDEX[joint]}")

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
        """Validate the seven-axis rest-to-rest profile before sending any motion."""
        if len(targets_steps) != 7 or any(type(t) is not int for t in targets_steps):
            raise ValueError("targets_steps must have 7 integers")
        if type(duration_ms) is not int or not 50 <= duration_ms <= 4294966:
            raise ValueError("duration_ms must be an integer between 50 and 4294966")
        telem = self._telemetry
        if telem is None or time.monotonic() - self._received_at > 2.0:
            raise RuntimeError("MOVE_ALL requires fresh seven-axis telemetry")
        if min(len(telem.steps), len(telem.homed), len(telem.mode)) < 7 or telem.fault_hold:
            raise RuntimeError("MOVE_ALL requires seven-axis telemetry free of fault hold")
        duration_s = duration_ms / 1000
        angles = {}
        for name, idx in self.AXIS_INDEX.items():
            sup = self.supervisors.get(name)
            if sup is None or not sup.homed or not telem.homed[idx] or telem.mode[idx] != 0:
                raise RuntimeError(f"{name}: MOVE_ALL requires a homed, idle joint free of faults")
            cfg = sup.config
            target = targets_steps[idx]
            angle = cfg.steps_to_angle(target)
            cfg.check_target(angle)
            distance = abs(target - telem.steps[idx])
            enabled = telem.en_grav if cfg.gravity_loaded else telem.en_other
            if distance and not enabled:
                raise RuntimeError(f"{name}: driver disabled")
            speed = distance / (0.8 * duration_s)
            accel = speed / (0.2 * duration_s)
            if speed > cfg.max_step_rate_hz or accel > cfg.step_rate_hz(cfg.max_accel_rad_s2):
                raise ValueError(f"{name}: MOVE_ALL duration exceeds speed or acceleration limit")
            angles[name] = angle

        self.transport.write_line("MOVE_ALL " + " ".join(map(str, [*targets_steps, duration_ms])))
        self._telemetry = None
        for name, angle in angles.items():
            self.supervisors[name].command_target(angle)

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

    def drain_replies(self) -> list[dict]:
        """Return buffered boot, acknowledgment and error frames in wire order."""
        replies = list(self._replies)
        self._replies.clear()
        return replies

    def _poll_lines(self):
        read_batch = getattr(self.transport, "read_pending_lines", None)
        if read_batch is not None:
            yield from read_batch()
            return
        has_pending = getattr(self.transport, "has_pending_input", None)
        # A simple line-only transport cannot tell us whether another read would block.
        reads = 0
        while has_pending is not None or reads < 16:
            reads += 1
            line = self.transport.read_line()
            if not line:
                return
            yield line
            if has_pending is not None and not has_pending():
                return

    def poll_telemetry(self) -> Esp32Telemetry | None:
        latest = None
        can_drain = hasattr(self.transport, "read_pending_lines") or hasattr(self.transport, "has_pending_input")
        for line in self._poll_lines():
            parsed = parse_telemetry_line(line)
            if parsed is not None:
                self._apply_motion_feedback(parsed)
                self._telemetry = parsed
                self._received_at = time.monotonic()
                latest = parsed
                if not can_drain:
                    break
                continue
            try:
                reply = json.loads(line)
            except ValueError:
                continue
            if isinstance(reply, dict) and reply.get("type") in ("boot", "ack", "err"):
                if reply["type"] == "boot":
                    self._telemetry = None
                    latest = None
                self._replies.append(reply)
        return latest

    def _apply_motion_feedback(self, telem: Esp32Telemetry) -> None:
        for name, idx in self.AXIS_INDEX.items():
            if name not in self.supervisors:
                continue
            sup = self.supervisors[name]
            enc_fault = telem.enc_fault[idx] if idx < len(telem.enc_fault) else False
            if enc_fault or telem.fault_hold:
                reason = telem.fault or f"ESP32 encoder fault on {name}"
                sup.e_stop(reason=reason, drop_torque=False)
                if enc_fault and not telem.fault_hold:
                    self.transport.write_line("ESTOP")
            elif idx < min(len(telem.homed), len(telem.mode), len(telem.steps)) and telem.homed[idx]:
                count = telem.enc[idx] if name in self.ESP32_ENCODER_AXES else None
                sup.observe_controller_motion(telem.steps[idx], telem.mode[idx] == 0, count)
