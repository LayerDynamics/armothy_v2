"""Raspberry Pi 5 40-pin GPIO hardware I/O driver for Armothy 7-DOF.

Owns the Pi 5 half of the $0 split control architecture:
  - J3..J7 internal 24-slot optical quadrature encoders (BCM 9/10, 5/6, 13/19, 26/12, 16/20; floating pull_up=None)
  - J1..J7 + Gripper internal Ender 3 Pro home switches (BCM 14, 15, 11, 4, 24, 25, 8, 7, INPUT_PULLUP, active-LOW)
  - Optional External E-Stop button J36 / J5 pin 40 (BCM 21, INPUT_PULLUP; active-LOW NO or fail-safe NC)
  - 24BYJ-48 parallel-jaw gripper via ULN2003 (BCM 17, 27, 22, 23, 8-step half-step,
    43.24529254 half-steps/mm, 0.0..40.0 mm stroke, 100 ms automatic coil de-energize)

Uses libgpiod v2 queued encoder edges and gpiozero/lgpio for other Pi 5 I/O (returning true raw electrical levels:
0 = LOW/grounded, 1 = HIGH/3.3V so GpioZeroBackend and MockGpioBackend behave identically).
When require_hardware=True (production Pi 5), fails loudly instead of silently falling back to MockGpioBackend.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import os
import threading
import time
from typing import Callable, Mapping

from quadrature import EncoderFault, QuadratureEncoder
from supervisor import SwitchDebouncer


# Locked Raspberry Pi 5 BCM pin map (zero overlap, matches WIRING_AND_ARCHITECTURE.md)
PI5_ENCODER_PINS: dict[str, tuple[int, int]] = {
    "J3": (9, 10),
    "J4": (5, 6),
    "J5": (13, 19),
    "J6": (26, 12),
    "J7": (16, 20),
}
PI5_HOME_PINS: dict[str, int] = {
    "J1": 14,
    "J2": 15,
    "J3": 11,
    "J4": 4,
    "J5": 24,
    "J6": 25,
    "J7": 8,
    "GRIPPER": 7,
}
# Optional External E-Stop (J36 / Pi 5 header pin 40): INPUT_PULLUP
PI5_EXT_ESTOP_PIN: int = 21
PI5_GRIPPER_COIL_PINS: tuple[int, int, int, int] = (17, 27, 22, 23)

# Per-joint quadrature direction sign (+1 or -1); verify physical A/B channel polarity
# on each joint during bench commissioning so positive motion increments encoder count.
PI5_ENCODER_SIGN: dict[str, int] = {
    "J3": 1,
    "J4": 1,
    "J5": 1,
    "J6": 1,
    "J7": 1,
}

# 24BYJ-48 rack-and-pinion constants (12T M1.25 pinion, Ø15.0 mm pitch)
GRIP_HALF_STEPS_PER_MM: float = 43.24529254
GRIP_MIN_OPENING_MM: float = 0.0
GRIP_MAX_OPENING_MM: float = 40.0
GRIP_MAX_STEPS: int = int(round(GRIP_MAX_OPENING_MM * GRIP_HALF_STEPS_PER_MM))  # 1730
GRIP_HOME_MAX_TRAVEL_STEPS: int = GRIP_MAX_STEPS * 115 // 100
GRIP_HOME_BACKOFF_MAX_STEPS: int = int(round(5.0 * GRIP_HALF_STEPS_PER_MM))  # ~5 mm backoff limit
GRIP_STEP_INTERVAL_S: float = 0.002  # 500 Hz half-step rate
GRIP_COIL_IDLE_OFF_S: float = 0.100  # 100 ms auto-coil-off
GRIP_HOME_DEBOUNCE_S: float = 0.006  # 6 ms switch debounce

# Standard 8-step half-step sequence for 24BYJ-48 via ULN2003 (IN1..IN4 bitmask)
GRIP_HALF_STEP_LUT: tuple[int, ...] = (
    0b0001,
    0b0011,
    0b0010,
    0b0110,
    0b0100,
    0b1100,
    0b1000,
    0b1001,
)

@dataclass
class Pi5TelemetrySnapshot:
    encoders: dict[str, int] = field(default_factory=dict)
    encoder_faults: dict[str, int] = field(default_factory=dict)
    home_switches: dict[str, bool] = field(default_factory=dict)
    ext_estop_asserted: bool = False
    gripper_opening_mm: float = 40.0
    gripper_steps: int = GRIP_MAX_STEPS
    gripper_coils_energized: bool = False
    gripper_coil_mask: int = 0
    gripper_homing: bool = False
    gripper_homed: bool = False
    gripper_home_fault: str | None = None
    hardware_mode: bool = False
    backend_name: str = "mock"
    encoder_ab: dict[str, int] = field(default_factory=dict)


class MockGpioBackend:
    """Deterministic host/test GPIO backend mimicking Pi 5 BCM pins (raw electrical levels)."""

    name = "mock"

    def __init__(self) -> None:
        self.inputs: dict[int, int] = {}
        self.pull_ups: dict[int, bool | None] = {}
        self.outputs: dict[int, int] = {}
        self._callbacks: dict[int, list[Callable[[], None]]] = {}

    def setup_input(
        self,
        pin: int,
        pull_up: bool | None = None,
        on_change: Callable[[], None] | None = None,
    ) -> None:
        self.pull_ups[pin] = pull_up
        self.inputs.setdefault(pin, 1 if pull_up is True else 0)
        if on_change is not None:
            self._callbacks.setdefault(pin, []).append(on_change)

    def setup_output(self, pin: int, initial: int = 0) -> None:
        self.outputs[pin] = 1 if initial else 0

    def read(self, pin: int) -> int:
        return self.inputs.get(pin, 0)

    def write(self, pin: int, value: int) -> None:
        self.outputs[pin] = 1 if value else 0

    def inject_input(self, pin: int, value: int) -> None:
        v = 1 if value else 0
        prev = self.inputs.get(pin)
        self.inputs[pin] = v
        if prev != v:
            for cb in self._callbacks.get(pin, ()):
                cb()

    def close(self) -> None:
        self._callbacks.clear()


class GpioZeroBackend:
    """Live Raspberry Pi 5 GPIO backend using gpiozero (lgpio/rp1).

    Always returns true raw electrical pin levels (0 = LOW/grounded, 1 = HIGH/3.3V),
    compensating for gpiozero's active_state=False inversion when pull_up=True.
    Uses pull_up=None (floating, active_state=True) for external-pull-up optical encoders.
    """

    name = "gpiozero"

    def __init__(self, input_cls=None, output_cls=None) -> None:
        if input_cls is None or output_cls is None:
            from gpiozero import DigitalInputDevice, DigitalOutputDevice  # type: ignore

            input_cls = input_cls or DigitalInputDevice
            output_cls = output_cls or DigitalOutputDevice

        self._DigitalInputDevice = input_cls
        self._DigitalOutputDevice = output_cls
        self._in_devs: dict[int, object] = {}
        self._inverted: dict[int, bool] = {}
        self._out_devs: dict[int, object] = {}
        self.encoder_events = None

    def setup_encoders(self, pins, on_edge, on_failure):
        from pi5_encoder_events import GpiodEncoderEvents
        self.encoder_events = GpiodEncoderEvents(pins, on_edge, on_failure)
        return self.encoder_events.initial_levels

    def setup_input(
        self,
        pin: int,
        pull_up: bool | None = None,
        on_change: Callable[[], None] | None = None,
    ) -> None:
        if pull_up is None:
            # Floating input (external pull-up on H2010/LM393): active_state=True -> value matches raw level
            dev = self._DigitalInputDevice(pin, pull_up=None, active_state=True)
            self._inverted[pin] = False
        elif pull_up is True:
            # gpiozero sets active_state=False when pull_up=True (dev.value==1 when grounded).
            # Track inversion so read() returns true raw electrical level (0=LOW, 1=HIGH).
            dev = self._DigitalInputDevice(pin, pull_up=True, bounce_time=0.002)
            self._inverted[pin] = True
        else:
            dev = self._DigitalInputDevice(pin, pull_up=False)
            self._inverted[pin] = False

        if on_change is not None:
            dev.when_activated = on_change
            dev.when_deactivated = on_change
        self._in_devs[pin] = dev

    def setup_output(self, pin: int, initial: int = 0) -> None:
        dev = self._DigitalOutputDevice(pin, initial_value=bool(initial))
        self._out_devs[pin] = dev

    def read(self, pin: int) -> int:
        dev = self._in_devs[pin]
        val = bool(dev.value)  # type: ignore[attr-defined]
        if self._inverted.get(pin, False):
            return 0 if val else 1
        return 1 if val else 0

    def write(self, pin: int, value: int) -> None:
        dev = self._out_devs[pin]
        dev.value = bool(value)  # type: ignore[attr-defined]

    def close(self) -> None:
        if self.encoder_events is not None:
            self.encoder_events.close()
        for dev in list(self._in_devs.values()) + list(self._out_devs.values()):
            try:
                dev.close()  # type: ignore[attr-defined]
            except Exception:
                pass
        self._in_devs.clear()
        self._inverted.clear()
        self._out_devs.clear()


class Pi5GpioController:
    """Thread-safe Pi 5 GPIO controller for J3–J7 encoders, J1–J7/Gripper homes, E-Stop, and ULN2003 gripper."""

    def __init__(
        self,
        backend: MockGpioBackend | GpioZeroBackend | None = None,
        start_worker: bool = True,
        clock: Callable[[], float] = time.monotonic,
        on_ext_estop: Callable[[], None] | None = None,
        on_home_edge: Callable[[str, bool], None] | None = None,
        encoder_signs: Mapping[str, int] | None = None,
        require_hardware: bool = False,
        ext_estop_nc: bool | None = None,
        grip_home_debounce_s: float = GRIP_HOME_DEBOUNCE_S,
    ) -> None:
        if backend is None:
            try:
                backend = GpioZeroBackend()
                self._hardware_mode = True
            except Exception as exc:
                if require_hardware:
                    raise RuntimeError(
                        f"Pi 5 GPIO hardware required but initialization failed: {exc}"
                    ) from exc
                backend = MockGpioBackend()
                self._hardware_mode = False
        else:
            self._hardware_mode = isinstance(backend, GpioZeroBackend)

        self.backend = backend
        self._clock = clock
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._encoders: dict[str, QuadratureEncoder] = {}
        self._encoder_faults: dict[str, int] = {axis: 0 for axis in PI5_ENCODER_PINS}
        self._on_ext_estop: Callable[[], None] | None = on_ext_estop
        self._on_home_edge: Callable[[str, bool], None] | None = on_home_edge
        # Normally-Closed (NC) fail-safe E-Stop: HIGH (broken wire / button pressed) triggers E-Stop.
        # Default False (Rev 1.0 NO active-LOW) unless ARMOTHY_EXT_ESTOP_NC=1 or ext_estop_nc=True.
        self._ext_estop_nc = (
            ext_estop_nc
            if ext_estop_nc is not None
            else (os.environ.get("ARMOTHY_EXT_ESTOP_NC", "0") == "1")
        )
        self._grip_home_debounce_s = max(0.0, float(grip_home_debounce_s))

        signs = dict(PI5_ENCODER_SIGN)
        if encoder_signs:
            signs.update(encoder_signs)

        # Gripper state (boot assumed open 40.0 mm until zero_gripper / home_gripper)
        self._grip_current_steps = GRIP_MAX_STEPS
        self._grip_target_steps = GRIP_MAX_STEPS
        self._grip_phase_idx = 0
        self._grip_coils_energized = False
        self._grip_coil_mask = 0
        self._grip_last_step_t = 0.0
        self._grip_last_active_t = self._clock()
        self._grip_homing = False
        self._grip_home_stage = "idle"  # idle | approach | backoff
        self._grip_home_steps_taken = 0
        self._grip_home_backoff_steps = 0
        self._grip_home_debouncer = SwitchDebouncer(
            debounce_ns=int(round(self._grip_home_debounce_s * 1_000_000_000))
        )
        self._grip_homed = False
        self._grip_home_fault: str | None = None

        # Setup ULN2003 coil outputs (all LOW = de-energized)
        for pin in PI5_GRIPPER_COIL_PINS:
            self.backend.setup_output(pin, initial=0)

        self._encoder_capture_failed = False
        self._encoder_reset_ns: dict[str, int] = {}
        self._encoder_pin_map = {
            pin: (axis, bit) for axis, pair in PI5_ENCODER_PINS.items()
            for pin, bit in zip(pair, (2, 1))
        }
        if self._hardware_mode:
            try:
                levels = self.backend.setup_encoders(
                    self._encoder_pin_map, self._on_encoder_edge, self._on_encoder_failure)
            except Exception:
                self.backend.close()
                raise
        else:
            levels = {}
            for pin in self._encoder_pin_map:
                self.backend.setup_input(pin, pull_up=None)
                levels[pin] = self.backend.read(pin)
        for axis, (pin_a, pin_b) in PI5_ENCODER_PINS.items():
            enc = QuadratureEncoder(slots=24, direction=signs.get(axis, 1))
            enc.update(levels[pin_a], levels[pin_b], 0)
            self._encoders[axis] = enc
        if not self._hardware_mode:
            for pin in self._encoder_pin_map:
                self.backend.setup_input(pin, on_change=lambda pin=pin: self._on_encoder_edge(
                    pin, self.backend.read(pin), time.monotonic_ns()))

        try:
            # Setup J1..J7 + Gripper home switches (INPUT_PULLUP, active-LOW)
            for name, pin in PI5_HOME_PINS.items():
                cb = self._make_home_cb(name, pin) if name != "GRIPPER" else None
                self.backend.setup_input(pin, pull_up=True, on_change=cb)

            # Setup External E-Stop (J36 / BCM 21, INPUT_PULLUP)
            self.backend.setup_input(PI5_EXT_ESTOP_PIN, pull_up=True, on_change=self._on_ext_estop_edge)

            if self._hardware_mode:
                self.backend.encoder_events.start()

        except Exception:
            self.backend.close()
            raise

        self._worker: threading.Thread | None = None
        if start_worker:
            self._worker = threading.Thread(target=self._run_loop, name="pi5-gripper", daemon=True)
            self._worker.start()

    @property
    def hardware_mode(self) -> bool:
        return self._hardware_mode

    @property
    def backend_name(self) -> str:
        return getattr(self.backend, "name", "unknown")

    def set_ext_estop_callback(self, callback: Callable[[], None] | None) -> None:
        """Register or replace the edge callback invoked when BCM 21 E-Stop asserts."""
        with self._lock:
            self._on_ext_estop = callback

    def set_home_edge_callback(self, callback: Callable[[str, bool], None] | None) -> None:
        """Register an edge callback(axis, triggered) for J1..J7 home switch transitions."""
        with self._lock:
            self._on_home_edge = callback

    def _make_home_cb(self, axis: str, pin: int) -> Callable[[], None]:
        def _cb() -> None:
            triggered = self.backend.read(pin) == 0
            with self._lock:
                cb = self._on_home_edge
            if cb is not None:
                cb(axis, triggered)

        return _cb

    def _is_ext_estop_level_asserted(self, raw_level: int) -> bool:
        return (raw_level == 1) if self._ext_estop_nc else (raw_level == 0)

    def _on_ext_estop_edge(self) -> None:
        if not self._is_ext_estop_level_asserted(self.backend.read(PI5_EXT_ESTOP_PIN)):
            return
        with self._lock:
            self._grip_homing = False
            self._grip_home_stage = "idle"
            self._grip_target_steps = self._grip_current_steps
            self._write_coils_locked(0)
            cb = self._on_ext_estop
        if cb is not None:
            cb()

    def read_ext_estop(self) -> bool:
        """Return True when external E-Stop (BCM 21) is asserted."""
        return self._is_ext_estop_level_asserted(self.backend.read(PI5_EXT_ESTOP_PIN))

    def emergency_stop(self) -> None:
        """Immediately halt gripper motion/homing and de-energize all ULN2003 coils."""
        with self._lock:
            self._grip_homing = False
            self._grip_home_stage = "idle"
            self._grip_target_steps = self._grip_current_steps
            self._write_coils_locked(0)

    def reset_encoder(self, axis: str) -> None:
        """Zero encoder count and clear latched quadrature faults for one Pi 5 axis (J3..J7)."""
        if axis not in self._encoders:
            return
        with self._lock:
            # Preserve the phase reconstructed from the queue, never resample A/B.
            self._encoder_reset_ns[axis] = time.monotonic_ns()
            self._encoders[axis].reset()
            self._encoder_faults[axis] = 1 if self._encoder_capture_failed else 0

    def clear_encoder_faults(self) -> None:
        """Clear latched quadrature fault counters on J3..J7 (e.g. on CLEAR_FAULT)."""
        with self._lock:
            for axis, enc in self._encoders.items():
                self._encoder_faults[axis] = int(self._encoder_capture_failed)
                if not self._encoder_capture_failed and enc._fault is not None:
                    enc.reset()

    def _on_encoder_failure(self) -> None:
        with self._lock:
            self._encoder_capture_failed = True
            for axis in self._encoders:
                self._encoder_faults[axis] += 1

    def feed_encoder_ab(self, axis: str, a: int, b: int, timestamp_ns: int | None = None) -> None:
        """Feed one A/B sample to an axis QuadratureEncoder, latching faults on EncoderFault."""
        with self._lock:
            enc = self._encoders[axis]
            ts = time.monotonic_ns() if timestamp_ns is None else timestamp_ns
            if enc._timestamp is not None and ts <= enc._timestamp:
                ts = enc._timestamp + 1
            try:
                enc.update(a, b, ts)
            except EncoderFault:
                self._encoder_faults[axis] += 1

    def _on_encoder_edge(self, pin: int, level: int, timestamp_ns: int) -> None:
        axis, bit = self._encoder_pin_map[pin]
        with self._lock:
            enc = self._encoders[axis]
            prev_ab = 0 if enc.phase is None else enc.phase
            cur = (prev_ab & ~bit) | (bit if level else 0)
            if self._hardware_mode and cur == prev_ab:
                raise RuntimeError("Encoder edge repeats the previous electrical level")
            count = enc.count
            ts = timestamp_ns
            if not self._hardware_mode and enc._timestamp is not None and ts <= enc._timestamp:
                ts = enc._timestamp + 1
            try:
                enc.update((cur >> 1) & 1, cur & 1, ts)
            except EncoderFault:
                self._encoder_faults[axis] += 1
                return
            if timestamp_ns <= self._encoder_reset_ns.get(axis, 0):
                # Replay old phase transitions, but do not count pre-datum motion.
                enc.count = count

    def _write_coils_locked(self, mask: int) -> None:
        self._grip_coil_mask = mask & 0x0F
        self._grip_coils_energized = self._grip_coil_mask != 0
        for bit, pin in enumerate(PI5_GRIPPER_COIL_PINS):
            self.backend.write(pin, (self._grip_coil_mask >> bit) & 1)

    def set_gripper_mm(self, opening_mm: float) -> float:
        clamped = max(GRIP_MIN_OPENING_MM, min(GRIP_MAX_OPENING_MM, float(opening_mm)))
        target = int(round(clamped * GRIP_HALF_STEPS_PER_MM))
        with self._lock:
            self._grip_homing = False
            self._grip_home_stage = "idle"
            self._grip_target_steps = max(0, min(GRIP_MAX_STEPS, target))
        return clamped

    def zero_gripper(self) -> None:
        """Zero gripper in place (or stop homing and latch 0.0 mm closed datum)."""
        with self._lock:
            self._grip_homing = False
            self._grip_home_stage = "idle"
            self._grip_home_fault = None
            self._grip_homed = True
            self._grip_current_steps = 0
            self._grip_target_steps = 0
            self._write_coils_locked(0)

    def home_gripper(self) -> None:
        """Begin safe 2-stage debounced homing toward internal -Z switch (BCM 7, active-LOW).

        Travel is strictly bounded to GRIP_HOME_MAX_TRAVEL_STEPS (<= 1.15x stroke).
        Stage 1 (approach): close until switch debounces pressed.
        Stage 2 (backoff): open until switch debounces released, then latch 0.0 mm and de-energize.
        """
        raw_sw = self.backend.read(PI5_HOME_PINS["GRIPPER"]) == 0
        now = self._clock()
        with self._lock:
            if self._grip_homing:
                return
            self._grip_homing = True
            self._grip_homed = False
            self._grip_home_fault = None
            self._grip_home_steps_taken = 0
            self._grip_home_backoff_steps = 0
            self._grip_home_debouncer.reset()
            self._grip_home_debouncer.update(raw_sw, int(round(now * 1_000_000_000)))
            if raw_sw:
                # Already on the switch: go straight to backoff
                self._grip_home_stage = "backoff"
                self._grip_target_steps = self._grip_current_steps + GRIP_HOME_BACKOFF_MAX_STEPS
            else:
                self._grip_home_stage = "approach"
                self._grip_target_steps = self._grip_current_steps - GRIP_HOME_MAX_TRAVEL_STEPS

    def step_once(self, now: float | None = None) -> None:
        """Advance gripper state machine by one tick (called by worker thread or unit tests)."""
        t = self._clock() if now is None else now
        home_triggered = self.backend.read(PI5_HOME_PINS["GRIPPER"]) == 0
        with self._lock:
            if self._grip_homing:
                sw_stable = self._grip_home_debouncer.update(
                    home_triggered, int(round(t * 1_000_000_000))
                )
                if self._grip_home_stage == "approach":
                    if sw_stable:
                        self._grip_home_stage = "backoff"
                        self._grip_home_backoff_steps = 0
                        self._grip_target_steps = self._grip_current_steps + GRIP_HOME_BACKOFF_MAX_STEPS
                        return
                elif self._grip_home_stage == "backoff":
                    if not sw_stable:
                        self._grip_homing = False
                        self._grip_home_stage = "idle"
                        self._grip_homed = True
                        self._grip_current_steps = 0
                        self._grip_target_steps = 0
                        self._grip_last_active_t = t
                        self._write_coils_locked(0)
                        return
                    if self._grip_home_backoff_steps >= GRIP_HOME_BACKOFF_MAX_STEPS:
                        self._grip_homing = False
                        self._grip_home_stage = "idle"
                        self._grip_home_fault = "gripper_home_backoff_limit_exceeded"
                        self._grip_target_steps = self._grip_current_steps
                        self._write_coils_locked(0)
                        return

                if self._grip_home_steps_taken >= GRIP_HOME_MAX_TRAVEL_STEPS:
                    self._grip_homing = False
                    self._grip_home_stage = "idle"
                    self._grip_home_fault = "gripper_home_travel_limit_exceeded"
                    self._grip_target_steps = self._grip_current_steps
                    self._write_coils_locked(0)
                    return

            if self._grip_current_steps == self._grip_target_steps:
                if self._grip_coils_energized and (t - self._grip_last_active_t >= GRIP_COIL_IDLE_OFF_S):
                    self._write_coils_locked(0)
                return

            if t - self._grip_last_step_t < GRIP_STEP_INTERVAL_S:
                return

            direction = 1 if self._grip_target_steps > self._grip_current_steps else -1
            self._grip_current_steps += direction
            if self._grip_homing:
                self._grip_home_steps_taken += 1
                if self._grip_home_stage == "backoff":
                    self._grip_home_backoff_steps += 1
            self._grip_phase_idx = (self._grip_phase_idx + direction) & 0x07
            self._grip_last_step_t = t
            self._grip_last_active_t = t
            self._write_coils_locked(GRIP_HALF_STEP_LUT[self._grip_phase_idx])

    def _run_loop(self) -> None:
        while not self._stop_evt.is_set():
            self.step_once()
            time.sleep(0.001)

    def read_home_switches(self) -> dict[str, bool]:
        return {name: (self.backend.read(pin) == 0) for name, pin in PI5_HOME_PINS.items()}

    def snapshot(self) -> Pi5TelemetrySnapshot:
        homes = self.read_home_switches()
        ext_estop = self.read_ext_estop()
        with self._lock:
            encs = {ax: enc.count for ax, enc in self._encoders.items()}
            faults = dict(self._encoder_faults)
            steps = self._grip_current_steps
            mm = round(max(0.0, steps / GRIP_HALF_STEPS_PER_MM), 2)
            return Pi5TelemetrySnapshot(
                encoders=encs,
                encoder_faults=faults,
                encoder_ab={
                    ax: (0 if enc.phase is None else enc.phase)
                    for ax, enc in self._encoders.items()
                },
                home_switches=homes,
                ext_estop_asserted=ext_estop,
                gripper_opening_mm=mm,
                gripper_steps=steps,
                gripper_coils_energized=self._grip_coils_energized,
                gripper_coil_mask=self._grip_coil_mask,
                gripper_homing=self._grip_homing,
                gripper_homed=self._grip_homed,
                gripper_home_fault=self._grip_home_fault,
                hardware_mode=self._hardware_mode,
                backend_name=self.backend_name,
            )

    def close(self) -> None:
        self._stop_evt.set()
        if self._worker is not None and self._worker.is_alive():
            self._worker.join(timeout=0.5)
        with self._lock:
            self._grip_homing = False
            self._grip_home_stage = "idle"
            self._write_coils_locked(0)
        self.backend.close()
