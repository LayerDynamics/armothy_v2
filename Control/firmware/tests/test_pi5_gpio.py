"""Unit tests for Raspberry Pi 5 GPIO driver (J3-J7 encoders, J1-J7/Gripper home switches, E-Stop, ULN2003 gripper)."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest
from unittest.mock import patch, Mock

FW_DIR = Path(__file__).resolve().parents[1]
if str(FW_DIR) not in sys.path:
    sys.path.insert(0, str(FW_DIR))

from pi5_gpio import (  # noqa: E402
    GRIP_COIL_IDLE_OFF_S,
    GRIP_HALF_STEP_LUT,
    GRIP_HOME_MAX_TRAVEL_STEPS,
    GRIP_MAX_STEPS,
    GRIP_STEP_INTERVAL_S,
    GpioZeroBackend,
    MockGpioBackend,
    PI5_ENCODER_PINS,
    PI5_EXT_ESTOP_PIN,
    PI5_HOME_PINS,
    Pi5GpioController,
)


class _FakeGpioZeroInput:
    """Mimics gpiozero.DigitalInputDevice polarity semantics exactly."""

    def __init__(self, pin, pull_up=False, active_state=None, bounce_time=None):
        self.pin = pin
        self.pull_up = pull_up
        self.bounce_time = bounce_time
        # gpiozero sets active_state=False when pull_up=True (value=1 when grounded)
        if pull_up is True:
            self.active_state = False
            self._raw_level = 1  # pulled HIGH by default
        elif pull_up is False:
            self.active_state = True
            self._raw_level = 0
        else:
            self.active_state = bool(active_state)
            self._raw_level = 0
        self.when_activated = None
        self.when_deactivated = None
        self.closed = False

    @property
    def value(self) -> int:
        return int((self._raw_level == 1) if self.active_state else (self._raw_level == 0))

    def set_raw(self, raw_level: int) -> None:
        self._raw_level = 1 if raw_level else 0

    def close(self) -> None:
        self.closed = True


class _FakeGpioZeroOutput:
    def __init__(self, pin, initial_value=False):
        self.pin = pin
        self.value = bool(initial_value)
        self.closed = False

    def close(self) -> None:
        self.closed = True


class Pi5GpioTests(unittest.TestCase):
    def test_gpiozero_backend_active_low_polarity_and_floating_encoders(self) -> None:
        backend = GpioZeroBackend(input_cls=_FakeGpioZeroInput, output_cls=_FakeGpioZeroOutput)
        backend.encoder_events = Mock()
        backend.setup_encoders = Mock(return_value={p: 0 for pair in PI5_ENCODER_PINS.values() for p in pair})
        ctrl = Pi5GpioController(backend=backend, start_worker=False, ext_estop_nc=False)
        self.addCleanup(ctrl.close)

        # All 10 encoder pins must use pull_up=None (floating, no ~50k internal pull-down)
        for pin_a, pin_b in PI5_ENCODER_PINS.values():
            self.assertNotIn(pin_a, backend._in_devs)
            self.assertNotIn(pin_b, backend._in_devs)

        # Home switches & External E-Stop use pull_up=True and return RAW level (1=open, 0=grounded)
        for axis, pin in PI5_HOME_PINS.items():
            with self.subTest(axis=axis):
                switch = backend._in_devs[pin]
                self.assertIs(switch.pull_up, True)
                self.assertFalse(ctrl.read_home_switches()[axis])
                switch.set_raw(0)
                self.assertEqual(switch.value, 1)
                self.assertEqual(backend.read(pin), 0)
                self.assertTrue(ctrl.read_home_switches()[axis])
                switch.set_raw(1)
                self.assertFalse(ctrl.read_home_switches()[axis])

        # External E-Stop BCM 21: open (HIGH) = NOT asserted, grounded (LOW) = asserted
        self.assertFalse(ctrl.read_ext_estop())
        backend._in_devs[PI5_EXT_ESTOP_PIN].set_raw(0)  # type: ignore[attr-defined]
        self.assertTrue(ctrl.read_ext_estop())

    def test_require_hardware_fails_loudly_when_unavailable(self) -> None:
        with patch("pi5_gpio.GpioZeroBackend", side_effect=OSError("GPIO unavailable")):
            with self.assertRaisesRegex(RuntimeError, "GPIO hardware required.*GPIO unavailable"):
                Pi5GpioController(backend=None, start_worker=False, require_hardware=True)

    def test_quadrature_decoder_counts_forward_reverse_and_fault(self) -> None:
        backend = MockGpioBackend()
        now = [0.0]
        ctrl = Pi5GpioController(backend=backend, start_worker=False, clock=lambda: now[0])
        pa, pb = PI5_ENCODER_PINS["J3"]
        # Verify encoder pins configured as floating (pull_up=None)
        self.assertIsNone(backend.pull_ups[pa])
        self.assertIsNone(backend.pull_ups[pb])
        # Forward: 00 -> 01 -> 11 -> 10 -> 00 must yield +4
        for a, b in ((0, 1), (1, 1), (1, 0), (0, 0)):
            backend.inject_input(pa, a)
            backend.inject_input(pb, b)
        snap = ctrl.snapshot()
        self.assertEqual(snap.encoders["J3"], 4)
        self.assertEqual(snap.encoder_faults["J3"], 0)

        # Reverse: 00 -> 10 -> 11 -> 01 -> 00 must yield -4 (back to 0)
        for a, b in ((1, 0), (1, 1), (0, 1), (0, 0)):
            backend.inject_input(pa, a)
            backend.inject_input(pb, b)
        self.assertEqual(ctrl.snapshot().encoders["J3"], 0)

        # Illegal 2-bit jump (00 -> 11) records a quadrature fault
        ctrl.feed_encoder_ab("J3", 1, 1)
        self.assertEqual(ctrl.snapshot().encoder_faults["J3"], 1)

        ctrl.reset_encoder("J3")
        snap_rst = ctrl.snapshot()
        self.assertEqual(snap_rst.encoders["J3"], 0)
        self.assertEqual(snap_rst.encoder_faults["J3"], 0)
        ctrl.close()

    def test_external_estop_bcm21_active_low_callback_and_coil_cutoff(self) -> None:
        backend = MockGpioBackend()
        triggered = []
        now = [1.0]
        ctrl = Pi5GpioController(
            backend=backend,
            start_worker=False,
            clock=lambda: now[0],
            on_ext_estop=lambda: triggered.append(True),
        )
        self.assertFalse(ctrl.read_ext_estop())
        self.assertFalse(ctrl.snapshot().ext_estop_asserted)

        # Energize gripper coils, then assert BCM 21 LOW (E-Stop pressed)
        ctrl.zero_gripper()
        ctrl.set_gripper_mm(5.0)
        now[0] += GRIP_STEP_INTERVAL_S + 0.001
        ctrl.step_once(now[0])
        self.assertTrue(ctrl.snapshot().gripper_coils_energized)

        backend.inject_input(PI5_EXT_ESTOP_PIN, 0)
        self.assertEqual(len(triggered), 1)
        self.assertTrue(ctrl.read_ext_estop())
        snap = ctrl.snapshot()
        self.assertTrue(snap.ext_estop_asserted)
        self.assertFalse(snap.gripper_coils_energized)
        self.assertEqual(snap.gripper_coil_mask, 0)

        # Release BCM 21 HIGH -> does not re-trigger callback
        backend.inject_input(PI5_EXT_ESTOP_PIN, 1)
        self.assertEqual(len(triggered), 1)
        self.assertFalse(ctrl.read_ext_estop())
        ctrl.close()

    def test_emergency_stop_halts_gripper_and_deenergizes_coils(self) -> None:
        backend = MockGpioBackend()
        now = [1.0]
        ctrl = Pi5GpioController(backend=backend, start_worker=False, clock=lambda: now[0])
        ctrl.zero_gripper()
        ctrl.set_gripper_mm(10.0)
        now[0] += GRIP_STEP_INTERVAL_S + 0.001
        ctrl.step_once(now[0])
        self.assertTrue(ctrl.snapshot().gripper_coils_energized)
        ctrl.emergency_stop()
        snap = ctrl.snapshot()
        self.assertFalse(snap.gripper_coils_energized)
        self.assertEqual(snap.gripper_coil_mask, 0)
        self.assertFalse(snap.gripper_homing)
        ctrl.close()

    def test_home_switches_are_active_low(self) -> None:
        backend = MockGpioBackend()
        ctrl = Pi5GpioController(backend=backend, start_worker=False)
        self.assertFalse(ctrl.read_home_switches()["J4"])
        backend.inject_input(PI5_HOME_PINS["J4"], 0)
        self.assertTrue(ctrl.read_home_switches()["J4"])
        ctrl.close()

    def test_uln2003_half_step_and_100ms_auto_coil_off(self) -> None:
        backend = MockGpioBackend()
        now = [1.0]
        ctrl = Pi5GpioController(backend=backend, start_worker=False, clock=lambda: now[0])
        ctrl.zero_gripper()
        self.assertEqual(ctrl.snapshot().gripper_steps, 0)
        self.assertFalse(ctrl.snapshot().gripper_coils_energized)

        ctrl.set_gripper_mm(1.0)
        seen_masks = []
        for _ in range(10):
            now[0] += GRIP_STEP_INTERVAL_S + 0.0001
            ctrl.step_once(now[0])
            seen_masks.append(ctrl.snapshot().gripper_coil_mask)
        self.assertEqual(ctrl.snapshot().gripper_steps, 10)
        self.assertTrue(ctrl.snapshot().gripper_coils_energized)
        for m in seen_masks:
            self.assertIn(m, GRIP_HALF_STEP_LUT)

        for _ in range(40):
            now[0] += GRIP_STEP_INTERVAL_S + 0.0001
            ctrl.step_once(now[0])
        self.assertEqual(ctrl.snapshot().gripper_steps, 43)
        self.assertTrue(ctrl.snapshot().gripper_coils_energized)

        now[0] += GRIP_COIL_IDLE_OFF_S + 0.01
        ctrl.step_once(now[0])
        self.assertFalse(ctrl.snapshot().gripper_coils_energized)
        self.assertEqual(ctrl.snapshot().gripper_coil_mask, 0)
        ctrl.close()

    def test_late_switch_and_repeated_home_share_one_travel_budget(self):
        backend = MockGpioBackend()
        now = [0.0]
        ctrl = Pi5GpioController(backend=backend, start_worker=False,
                                 clock=lambda: now[0], grip_home_debounce_s=0.004)
        self.addCleanup(ctrl.close)
        ctrl.home_gripper()
        previous = ctrl.snapshot().gripper_steps
        travel = 0
        limit = GRIP_MAX_STEPS * 115 // 100
        for tick in range(limit + 20):
            if tick == limit - 9:
                backend.inject_input(PI5_HOME_PINS["GRIPPER"], 0)
            if tick == limit - 12:
                ctrl.home_gripper()
            now[0] += 0.003
            ctrl.step_once()
            snap = ctrl.snapshot()
            travel += abs(snap.gripper_steps - previous)
            previous = snap.gripper_steps
            if not snap.gripper_homing:
                break
        self.assertEqual(travel, limit)
        self.assertEqual(snap.gripper_home_fault, "gripper_home_travel_limit_exceeded")
        self.assertFalse(snap.gripper_homed)
        self.assertFalse(snap.gripper_coils_energized)

    def test_gripper_homing_debounced_approach_backoff_and_travel_limit(self) -> None:
        backend = MockGpioBackend()
        now = [1.0]
        ctrl = Pi5GpioController(
            backend=backend,
            start_worker=False,
            clock=lambda: now[0],
            grip_home_debounce_s=0.004,
        )
        self.assertEqual(ctrl.snapshot().gripper_steps, GRIP_MAX_STEPS)
        ctrl.home_gripper()
        now[0] += GRIP_STEP_INTERVAL_S + 0.001
        ctrl.step_once(now[0])
        self.assertEqual(ctrl.snapshot().gripper_steps, GRIP_MAX_STEPS - 1)

        # Trigger internal -Z home switch and wait past debounce
        backend.inject_input(PI5_HOME_PINS["GRIPPER"], 0)
        ctrl.step_once(now[0])
        now[0] += 0.005
        ctrl.step_once(now[0])  # enters backoff stage
        now[0] += GRIP_STEP_INTERVAL_S + 0.001
        ctrl.step_once(now[0])  # backs off +1 step

        # Release switch and wait past debounce -> completes homing at 0 steps & coils off
        backend.inject_input(PI5_HOME_PINS["GRIPPER"], 1)
        ctrl.step_once(now[0])
        now[0] += 0.005
        ctrl.step_once(now[0])
        snap = ctrl.snapshot()
        self.assertEqual(snap.gripper_steps, 0)
        self.assertTrue(snap.gripper_homed)
        self.assertFalse(snap.gripper_homing)
        self.assertIsNone(snap.gripper_home_fault)
        self.assertFalse(snap.gripper_coils_energized)

        # Verify travel limit fault if switch never triggers
        ctrl.home_gripper()
        for _ in range(GRIP_HOME_MAX_TRAVEL_STEPS + 2):
            now[0] += GRIP_STEP_INTERVAL_S + 0.001
            ctrl.step_once(now[0])
        snap_fault = ctrl.snapshot()
        self.assertEqual(snap_fault.gripper_home_fault, "gripper_home_travel_limit_exceeded")
        self.assertFalse(snap_fault.gripper_homing)
        self.assertFalse(snap_fault.gripper_coils_energized)
        ctrl.close()


if __name__ == "__main__":
    unittest.main()
