"""Hardware-independent homing, following-error, and gravity-safe fault supervisor.

Coordinates a single joint's QuadratureEncoder, debounced home switch,
commanded microstep position, and A4988 driver-enable policy.

Key safety rule: for gravity-loaded axes (e.g. J2 shoulder), a sensor or
following-error fault transitions to FAULT_HOLD — commanding zero velocity
while KEEPING driver_enabled=True so holding torque prevents the arm from
dropping under gravity. Only an explicit e_stop(drop_torque=True) or a
non-gravity-loaded axis disables driver power on fault.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

from joints import JointConfig
from quadrature import EncoderFault, QuadratureEncoder


class JointState(str, Enum):
    UNHOMED = "unhomed"
    HOMING_APPROACH = "homing_approach"
    HOMING_BACKOFF = "homing_backoff"
    READY = "ready"
    MOVING = "moving"
    FAULT_HOLD = "fault_hold"
    FAULT_DISABLED = "fault_disabled"


class SupervisorFault(RuntimeError):
    """Raised when a motion or state request violates safety preconditions."""


@dataclass(frozen=True)
class SupervisorStatus:
    joint: str
    state: JointState
    driver_enabled: bool
    commanded_angle_rad: float | None
    measured_angle_rad: float | None
    following_error_rad: float | None
    fault_reason: str | None


class SwitchDebouncer:
    """Time-based digital switch debouncer requiring stable dwell duration."""

    def __init__(self, debounce_ns: int = 10_000_000):
        if type(debounce_ns) is not int or debounce_ns < 0:
            raise ValueError("debounce_ns must be a nonnegative integer")
        self.debounce_ns = debounce_ns
        self._stable: bool | None = None
        self._candidate: bool | None = None
        self._candidate_since_ns: int | None = None
        self._last_ns: int | None = None

    @property
    def state(self) -> bool | None:
        return self._stable

    def update(self, asserted: bool, timestamp_ns: int) -> bool | None:
        if type(asserted) is not bool:
            raise ValueError("asserted must be a bool")
        if type(timestamp_ns) is not int or timestamp_ns < 0:
            raise ValueError("timestamp_ns must be a nonnegative integer")
        if self._last_ns is not None and timestamp_ns < self._last_ns:
            raise ValueError("switch timestamps must be monotonic")
        self._last_ns = timestamp_ns

        if self._stable is None:
            if self._candidate != asserted:
                self._candidate = asserted
                self._candidate_since_ns = timestamp_ns
            if timestamp_ns - self._candidate_since_ns >= self.debounce_ns:
                self._stable = asserted
            return self._stable

        if asserted == self._stable:
            self._candidate = None
            self._candidate_since_ns = None
            return self._stable

        if self._candidate != asserted:
            self._candidate = asserted
            self._candidate_since_ns = timestamp_ns
        elif timestamp_ns - self._candidate_since_ns >= self.debounce_ns:
            self._stable = asserted
            self._candidate = None
            self._candidate_since_ns = None
        return self._stable

    def reset(self):
        self._stable = None
        self._candidate = None
        self._candidate_since_ns = None
        self._last_ns = None


class JointSupervisor:
    """Supervises homing, soft limits, following error, and gravity-safe faults."""

    def __init__(
        self,
        config: JointConfig,
        encoder: QuadratureEncoder | None = None,
        switch_debounce_ns: int = 10_000_000,
    ):
        self.config = config
        self.encoder = encoder or QuadratureEncoder(slots=config.encoder_slots)
        if self.encoder.slots != config.encoder_slots:
            raise ValueError("encoder slot count must match JointConfig.encoder_slots")
        self.debouncer = SwitchDebouncer(debounce_ns=switch_debounce_ns)
        self.state = JointState.UNHOMED
        self.driver_enabled = False
        self._commanded_steps: int | None = None
        self._fault_reason: str | None = None
        self._target_steps: int | None = None
        self._external_angle_rad: float | None = None

    def _latch_fault(self, reason: str, force_disable: bool = False):
        self._fault_reason = reason
        if force_disable or not self.config.gravity_loaded:
            self.state = JointState.FAULT_DISABLED
            self.driver_enabled = False
        else:
            # Gravity-loaded axis (e.g. J2): stop motion but retain holding torque.
            self.state = JointState.FAULT_HOLD
            self.driver_enabled = True

    def start_homing(self) -> SupervisorStatus:
        """Enter slow homing approach toward the mechanical reference switch."""
        if self.state in (JointState.FAULT_HOLD, JointState.FAULT_DISABLED):
            raise SupervisorFault("Explicit clear_fault_and_rehome() required after a fault")
        self.debouncer.reset()
        self.driver_enabled = True
        self._commanded_steps = None
        self._target_steps = None
        self._external_angle_rad = None
        self.state = JointState.HOMING_APPROACH
        return self.status()

    def update_homing(
        self,
        switch_asserted: bool,
        a: int,
        b: int,
        timestamp_ns: int,
        motor_stopped: bool = False,
    ) -> SupervisorStatus:
        """Advance the two-stage homing sequence (approach -> backoff -> reference)."""
        if self.state not in (JointState.HOMING_APPROACH, JointState.HOMING_BACKOFF):
            raise SupervisorFault(f"Joint {self.config.name} is not in a homing state")
        try:
            stable = self.debouncer.update(switch_asserted, timestamp_ns)
        except ValueError as exc:
            self._latch_fault(f"home switch error: {exc}")
            return self.status()

        if self.state == JointState.HOMING_APPROACH:
            if stable is True:
                self.state = JointState.HOMING_BACKOFF
            return self.status()

        # HOMING_BACKOFF: require debounced switch release AND confirmed motor stop
        # before establishing the physical encoder reference.
        if stable is False and motor_stopped:
            self.encoder.reference(self.config.home_angle_rad, a, b, timestamp_ns)
            self._commanded_steps = self.config.angle_to_steps(self.config.home_angle_rad)
            self.state = JointState.READY
        return self.status()

    @property
    def homed(self) -> bool:
        return self.state in (JointState.READY, JointState.MOVING)

    def sync_external_homed(self, commanded_steps: int = 0) -> SupervisorStatus:
        """Mark joint READY when an external MCU (e.g. ESP32) completes onboard homing."""
        if self.state in (JointState.FAULT_HOLD, JointState.FAULT_DISABLED):
            raise SupervisorFault("Explicit clear_fault_and_rehome() required after a fault")
        self.driver_enabled = True
        self._target_steps = None
        self._external_angle_rad = None
        self._commanded_steps = int(commanded_steps)
        self.state = JointState.READY
        return self.status()

    def command_target(self, target_rad: float) -> int:
        """Validate a target angle against homing state and soft limits; return steps."""
        if self.state not in (JointState.READY, JointState.MOVING):
            raise SupervisorFault(
                f"{self.config.name}: cannot command motion in state {self.state.value}"
            )
        self.config.check_target(target_rad)
        self.state = JointState.MOVING
        self._target_steps = self.config.angle_to_steps(target_rad)
        return self._target_steps

    def observe_controller_motion(self, steps: int, idle: bool, encoder_count: int | None) -> None:
        """Record a homed controller sample. Only idle at the requested target completes a move."""
        if not self.homed:
            return
        self._commanded_steps = steps
        self._external_angle_rad = (None if encoder_count is None else
                                    encoder_count * math.tau / self.config.encoder_counts_per_rev)
        if self.state == JointState.MOVING and idle and steps == self._target_steps:
            self.state = JointState.READY
            self._target_steps = None

    def feed_encoder_edge(self, a: int, b: int, timestamp_ns: int) -> SupervisorStatus:
        """Feed one timestamped A/B edge; latches a gravity-safe fault on EncoderFault."""
        try:
            self.encoder.update(a, b, timestamp_ns)
        except EncoderFault as exc:
            self._latch_fault(f"encoder fault: {exc}")
        return self.status()

    def update_motion_feedback(
        self,
        commanded_steps: int,
        at_target: bool = False,
    ) -> SupervisorStatus:
        """Check commanded microsteps against measured output encoder position."""
        if self.state in (JointState.FAULT_HOLD, JointState.FAULT_DISABLED):
            return self.status()
        if self.state not in (JointState.READY, JointState.MOVING):
            raise SupervisorFault(
                f"{self.config.name}: cannot supervise motion in state {self.state.value}"
            )
        self._commanded_steps = commanded_steps
        reading = self.encoder.reading()
        if reading.fault is not None or not reading.referenced or reading.position_rad is None:
            self._latch_fault(reading.fault or "encoder reference lost during motion")
            return self.status()

        cmd_rad = self.config.steps_to_angle(commanded_steps)
        if not self.config.within_limits(cmd_rad):
            self._latch_fault(f"commanded angle {math.degrees(cmd_rad):.2f} deg exceeded soft limits")
            return self.status()

        err = abs(cmd_rad - reading.position_rad)
        if err > self.config.following_error_limit_rad:
            self._latch_fault(
                f"following error {math.degrees(err):.2f} deg exceeded "
                f"{math.degrees(self.config.following_error_limit_rad):.2f} deg limit"
            )
            return self.status()

        if at_target and self.state == JointState.MOVING:
            self.state = JointState.READY
        return self.status()

    def e_stop(self, reason: str = "operator E-stop", drop_torque: bool = False) -> SupervisorStatus:
        """Immediate stop. By default preserves holding torque on gravity-loaded axes."""
        self._latch_fault(reason, force_disable=drop_torque)
        return self.status()

    def clear_fault_and_rehome(self) -> SupervisorStatus:
        """Explicit operator recovery: clears fault and requires a new homing cycle."""
        self._fault_reason = None
        self._commanded_steps = None
        self._target_steps = None
        self._external_angle_rad = None
        self.debouncer.reset()
        self.state = JointState.UNHOMED
        # Keep driver enabled if gravity-loaded so the arm does not drop while preparing to rehome.
        self.driver_enabled = self.config.gravity_loaded
        return self.status()

    def status(self) -> SupervisorStatus:
        reading = self.encoder.reading()
        cmd_rad = (
            self.config.steps_to_angle(self._commanded_steps)
            if self._commanded_steps is not None
            else None
        )
        meas_rad = self._external_angle_rad if self._external_angle_rad is not None else reading.position_rad
        err_rad = (
            abs(cmd_rad - meas_rad)
            if cmd_rad is not None and meas_rad is not None
            else None
        )
        return SupervisorStatus(
            joint=self.config.name,
            state=self.state,
            driver_enabled=self.driver_enabled,
            commanded_angle_rad=cmd_rad,
            measured_angle_rad=meas_rad,
            following_error_rad=err_rad,
            fault_reason=self._fault_reason,
        )
