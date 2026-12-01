"""Raspberry Pi 5 40-pin GPIO hardware I/O driver for Armothy 6-DOF.

Owns the Pi 5 half of the $0 split control architecture:
  - J3..J6 internal 96-slot optical quadrature encoders (BCM 5/6, 13/19, 26/12, 16/20)
  - J3..J6 + Gripper internal Ender 3 Pro home switches (BCM 4, 24, 25, 8, 7, active-LOW)
  - 24BYJ-48 parallel-jaw gripper via ULN2003 (BCM 17, 27, 22, 23, 8-step half-step,
    43.46012 half-steps/mm, 0.0..40.0 mm stroke, 100 ms automatic coil de-energize)

Uses gpiozero/gpiod on Raspberry Pi 5 hardware, and falls back to a deterministic
in-memory mock backend on macOS/host machines so unit tests and simulation run cleanly.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import threading
import time
from typing import Callable, Mapping


# Locked Raspberry Pi 5 BCM pin map (zero overlap, matches WIRING_AND_ARCHITECTURE.md)
PI5_ENCODER_PINS: dict[str, tuple[int, int]] = {
    "J3": (5, 6),
    "J4": (13, 19),
    "J5": (26, 12),
    "J6": (16, 20),
}
PI5_HOME_PINS: dict[str, int] = {
    "J3": 4,
    "J4": 24,
    "J5": 25,
    "J6": 8,
    "GRIPPER": 7,
}
PI5_GRIPPER_COIL_PINS: tuple[int, int, int, int] = (17, 27, 22, 23)

# 24BYJ-48 rack-and-pinion constants (12T M1.25 pinion, Ø15.0 mm pitch)
GRIP_HALF_STEPS_PER_MM: float = 43.46012
GRIP_MIN_OPENING_MM: float = 0.0
GRIP_MAX_OPENING_MM: float = 40.0
GRIP_MAX_STEPS: int = int(round(GRIP_MAX_OPENING_MM * GRIP_HALF_STEPS_PER_MM))  # 1738
GRIP_STEP_INTERVAL_S: float = 0.002  # 500 Hz half-step rate
GRIP_COIL_IDLE_OFF_S: float = 0.100  # 100 ms auto-coil-off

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

# 4x Gray-code quadrature transition table: (prev_ab << 2) | cur_ab -> delta (-1, 0, +1) or None (fault)
_QUAD_TABLE: tuple[int | None, ...] = (
    0, -1, +1, None,
    +1, 0, None, -1,
    -1, None, 0, +1,
    None, +1, -1, 0,
)


class _QuadratureState:
    __slots__ = ("prev_ab", "count", "faults")

    def __init__(self, initial_ab: int = 0) -> None:
        self.prev_ab = initial_ab & 0x03
        self.count = 0
        self.faults = 0

    def update(self, a: int, b: int) -> int:
        cur = ((1 if a else 0) << 1) | (1 if b else 0)
        delta = _QUAD_TABLE[(self.prev_ab << 2) | cur]
        self.prev_ab = cur
        if delta is None:
            self.faults += 1
            return 0
        self.count += delta
        return delta


@dataclass
class Pi5TelemetrySnapshot:
    encoders: dict[str, int] = field(default_factory=dict)
    encoder_faults: dict[str, int] = field(default_factory=dict)
    home_switches: dict[str, bool] = field(default_factory=dict)
    gripper_opening_mm: float = 40.0
    gripper_steps: int = GRIP_MAX_STEPS
    gripper_coils_energized: bool = False
    gripper_coil_mask: int = 0
    hardware_mode: bool = False


class MockGpioBackend:
    """Deterministic host/test GPIO backend mimicking Pi 5 BCM pins."""

    def __init__(self) -> None:
        self.inputs: dict[int, int] = {}
        self.outputs: dict[int, int] = {}
        self._callbacks: dict[int, list[Callable[[], None]]] = {}

    def setup_input(self, pin: int, pull_up: bool = False, on_change: Callable[[], None] | None = None) -> None:
        self.inputs.setdefault(pin, 1 if pull_up else 0)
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
    """Live Raspberry Pi 5 GPIO backend using gpiozero (lgpio/rp1)."""

    def __init__(self) -> None:
        from gpiozero import DigitalInputDevice, DigitalOutputDevice  # type: ignore

        self._DigitalInputDevice = DigitalInputDevice
        self._DigitalOutputDevice = DigitalOutputDevice
        self._in_devs: dict[int, object] = {}
        self._out_devs: dict[int, object] = {}

    def setup_input(self, pin: int, pull_up: bool = False, on_change: Callable[[], None] | None = None) -> None:
        dev = self._DigitalInputDevice(pin, pull_up=pull_up, bounce_time=0.002 if pull_up else None)
        if on_change is not None:
            dev.when_activated = on_change
            dev.when_deactivated = on_change
        self._in_devs[pin] = dev

    def setup_output(self, pin: int, initial: int = 0) -> None:
        dev = self._DigitalOutputDevice(pin, initial_value=bool(initial))
        self._out_devs[pin] = dev

    def read(self, pin: int) -> int:
        dev = self._in_devs[pin]
        return 1 if dev.value else 0  # type: ignore[attr-defined]

    def write(self, pin: int, value: int) -> None:
        dev = self._out_devs[pin]
        dev.value = bool(value)  # type: ignore[attr-defined]

    def close(self) -> None:
        for dev in list(self._in_devs.values()) + list(self._out_devs.values()):
            try:
                dev.close()  # type: ignore[attr-defined]
            except Exception:
                pass
        self._in_devs.clear()
        self._out_devs.clear()


class Pi5GpioController:
    """Thread-safe Pi 5 GPIO controller for J3-J6 sensing and ULN2003 gripper drive."""

    def __init__(
        self,
        backend: MockGpioBackend | GpioZeroBackend | None = None,
        start_worker: bool = True,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if backend is None:
            try:
                backend = GpioZeroBackend()
                self._hardware_mode = True
            except Exception:
                backend = MockGpioBackend()
                self._hardware_mode = False
        else:
            self._hardware_mode = isinstance(backend, GpioZeroBackend)

        self.backend = backend
        self._clock = clock
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._encoders: dict[str, _QuadratureState] = {}

        # Gripper state (boot assumed open 40.0 mm until zero_gripper)
        self._grip_current_steps = GRIP_MAX_STEPS
        self._grip_target_steps = GRIP_MAX_STEPS
        self._grip_phase_idx = 0
        self._grip_coils_energized = False
        self._grip_coil_mask = 0
        self._grip_last_step_t = 0.0
        self._grip_last_active_t = self._clock()
        self._grip_homing = False

        # Setup ULN2003 coil outputs (all LOW = de-energized)
        for pin in PI5_GRIPPER_COIL_PINS:
            self.backend.setup_output(pin, initial=0)

        # Setup J3..J6 optical quadrature encoders
        for axis, (pin_a, pin_b) in PI5_ENCODER_PINS.items():
            self.backend.setup_input(pin_a, pull_up=False, on_change=self._make_enc_cb(axis))
            self.backend.setup_input(pin_b, pull_up=False, on_change=self._make_enc_cb(axis))
            init_ab = (self.backend.read(pin_a) << 1) | self.backend.read(pin_b)
            self._encoders[axis] = _QuadratureState(init_ab)

        # Setup J3..J6 + Gripper home switches (INPUT_PULLUP, active-LOW)
        for pin in PI5_HOME_PINS.values():
            self.backend.setup_input(pin, pull_up=True)

        self._worker: threading.Thread | None = None
        if start_worker:
            self._worker = threading.Thread(target=self._run_loop, name="pi5-gripper", daemon=True)
            self._worker.start()

    def _make_enc_cb(self, axis: str) -> Callable[[], None]:
        pin_a, pin_b = PI5_ENCODER_PINS[axis]

        def _cb() -> None:
            a = self.backend.read(pin_a)
            b = self.backend.read(pin_b)
            with self._lock:
                self._encoders[axis].update(a, b)

        return _cb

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
            self._grip_target_steps = max(0, min(GRIP_MAX_STEPS, target))
        return clamped

    def zero_gripper(self) -> None:
        """Zero gripper in place (or stop homing and latch 0.0 mm closed datum)."""
        with self._lock:
            self._grip_homing = False
            self._grip_current_steps = 0
            self._grip_target_steps = 0
            self._write_coils_locked(0)

    def home_gripper(self) -> None:
        """Begin closing toward internal -Z Ender 3 Pro home switch (BCM 7, active-LOW)."""
        with self._lock:
            self._grip_homing = True
            self._grip_target_steps = -GRIP_MAX_STEPS

    def step_once(self, now: float | None = None) -> None:
        """Advance gripper state machine by one tick (called by worker thread or unit tests)."""
        t = self._clock() if now is None else now
        home_triggered = self.backend.read(PI5_HOME_PINS["GRIPPER"]) == 0
        with self._lock:
            if self._grip_homing and home_triggered:
                self._grip_homing = False
                self._grip_current_steps = 0
                self._grip_target_steps = 0
                self._grip_last_active_t = t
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
        with self._lock:
            encs = {ax: st.count for ax, st in self._encoders.items()}
            faults = {ax: st.faults for ax, st in self._encoders.items()}
            steps = self._grip_current_steps
            mm = round(max(0.0, steps / GRIP_HALF_STEPS_PER_MM), 2)
            return Pi5TelemetrySnapshot(
                encoders=encs,
                encoder_faults=faults,
                home_switches=homes,
                gripper_opening_mm=mm,
                gripper_steps=steps,
                gripper_coils_energized=self._grip_coils_energized,
                gripper_coil_mask=self._grip_coil_mask,
                hardware_mode=self._hardware_mode,
            )

    def close(self) -> None:
        self._stop_evt.set()
        if self._worker is not None and self._worker.is_alive():
            self._worker.join(timeout=0.5)
        with self._lock:
            self._write_coils_locked(0)
        self.backend.close()
