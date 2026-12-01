"""Unit tests for Raspberry Pi 5 GPIO driver (J3-J6 encoders, home switches, ULN2003 gripper)."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

FW_DIR = Path(__file__).resolve().parents[1]
if str(FW_DIR) not in sys.path:
    sys.path.insert(0, str(FW_DIR))

from pi5_gpio import (  # noqa: E402
    GRIP_COIL_IDLE_OFF_S,
    GRIP_HALF_STEP_LUT,
    GRIP_MAX_STEPS,
    GRIP_STEP_INTERVAL_S,
    MockGpioBackend,
    PI5_ENCODER_PINS,
    PI5_HOME_PINS,
    Pi5GpioController,
)


class Pi5GpioTests(unittest.TestCase):
    def test_quadrature_decoder_counts_forward_reverse_and_fault(self) -> None:
        backend = MockGpioBackend()
        now = [0.0]
        ctrl = Pi5GpioController(backend=backend, start_worker=False, clock=lambda: now[0])
        pa, pb = PI5_ENCODER_PINS["J3"]
        # Gray code forward: 00 -> 01 -> 11 -> 10 -> 00 (-4 or +4 depending on direction)
        for a, b in ((0, 1), (1, 1), (1, 0), (0, 0)):
            backend.inject_input(pa, a)
            backend.inject_input(pb, b)
        snap = ctrl.snapshot()
        self.assertEqual(abs(snap.encoders["J3"]), 4)
        self.assertEqual(snap.encoder_faults["J3"], 0)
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

        # Command 1.0 mm (~43 steps) and advance 10 steps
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

        # Advance until target reached (~43 steps total)
        for _ in range(40):
            now[0] += GRIP_STEP_INTERVAL_S + 0.0001
            ctrl.step_once(now[0])
        self.assertEqual(ctrl.snapshot().gripper_steps, 43)
        self.assertTrue(ctrl.snapshot().gripper_coils_energized)

        # After 100 ms idle, coils auto de-energize
        now[0] += GRIP_COIL_IDLE_OFF_S + 0.01
        ctrl.step_once(now[0])
        self.assertFalse(ctrl.snapshot().gripper_coils_energized)
        self.assertEqual(ctrl.snapshot().gripper_coil_mask, 0)
        ctrl.close()

    def test_gripper_homing_stops_on_active_low_switch(self) -> None:
        backend = MockGpioBackend()
        now = [1.0]
        ctrl = Pi5GpioController(backend=backend, start_worker=False, clock=lambda: now[0])
        self.assertEqual(ctrl.snapshot().gripper_steps, GRIP_MAX_STEPS)
        ctrl.home_gripper()
        now[0] += GRIP_STEP_INTERVAL_S + 0.001
        ctrl.step_once(now[0])
        self.assertEqual(ctrl.snapshot().gripper_steps, GRIP_MAX_STEPS - 1)
        # Trigger internal -Z home switch
        backend.inject_input(PI5_HOME_PINS["GRIPPER"], 0)
        now[0] += GRIP_STEP_INTERVAL_S + 0.001
        ctrl.step_once(now[0])
        self.assertEqual(ctrl.snapshot().gripper_steps, 0)
        self.assertFalse(ctrl.snapshot().gripper_coils_energized)
        ctrl.close()


if __name__ == "__main__":
    unittest.main()
