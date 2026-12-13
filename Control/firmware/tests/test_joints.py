import math
import unittest

from joints import (
    ARMOTHY_J1,
    ARMOTHY_J2,
    JointConfig,
    plan_trapezoidal_move,
)


class JointConfigTests(unittest.TestCase):
    def test_j1_and_j2_step_scaling(self):
        # J1: 200 * 16 * 6 = 19,200 microsteps/rev
        self.assertEqual(ARMOTHY_J1.steps_per_output_rev, 19200.0)
        self.assertAlmostEqual(ARMOTHY_J1.degrees_per_step, 360.0 / 19200.0)
        self.assertEqual(ARMOTHY_J1.angle_to_steps(math.pi / 2), 4800)
        self.assertAlmostEqual(ARMOTHY_J1.steps_to_angle(4800), math.pi / 2)

        # J2: 200 * 16 * 36 = 115,200 microsteps/rev
        self.assertEqual(ARMOTHY_J2.steps_per_output_rev, 115200.0)
        self.assertAlmostEqual(ARMOTHY_J2.degrees_per_step, 360.0 / 115200.0)
        self.assertEqual(ARMOTHY_J2.angle_to_steps(math.pi / 2), 28800)
        self.assertAlmostEqual(ARMOTHY_J2.steps_to_angle(-28800), -math.pi / 2)
        self.assertLessEqual(ARMOTHY_J2.max_step_rate_hz, 10000.0)
        self.assertEqual(ARMOTHY_J1.encoder_slots, 36)
        self.assertEqual(ARMOTHY_J2.encoder_slots, 36)
        self.assertTrue(ARMOTHY_J2.gravity_loaded)
        self.assertFalse(ARMOTHY_J1.gravity_loaded)

    def test_invert_motor_direction(self):
        cfg = JointConfig(name="J2_inv", gear_ratio=16.0, invert_motor_dir=True)
        self.assertEqual(cfg.angle_to_steps(math.pi / 2), -12800)
        self.assertAlmostEqual(cfg.steps_to_angle(-12800), math.pi / 2)

    def test_soft_limits_and_validation(self):
        self.assertTrue(ARMOTHY_J2.within_limits(0.0))
        self.assertTrue(ARMOTHY_J2.within_limits(math.pi / 2))
        self.assertFalse(ARMOTHY_J2.within_limits(math.radians(95.0)))
        with self.assertRaises(ValueError):
            ARMOTHY_J2.check_target(math.radians(-91.0))
        with self.assertRaises(ValueError):
            JointConfig(name="bad", gear_ratio=-2.0)
        with self.assertRaises(ValueError):
            JointConfig(name="bad_ms", gear_ratio=6.0, microstepping=12)

    def test_trapezoidal_and_triangular_move_profiles(self):
        # Short move -> triangular
        short = plan_trapezoidal_move(ARMOTHY_J2, 0.0, math.radians(5.0))
        self.assertTrue(short.triangular)
        self.assertEqual(short.cruise_time_s, 0.0)
        self.assertGreater(short.total_time_s, 0.0)
        self.assertLess(short.peak_speed_rad_s, ARMOTHY_J2.max_speed_rad_s)

        # Full 180 deg J2 sweep -> trapezoidal
        full = plan_trapezoidal_move(ARMOTHY_J2, -math.pi / 2, math.pi / 2)
        self.assertFalse(full.triangular)
        self.assertGreater(full.cruise_time_s, 0.0)
        self.assertAlmostEqual(full.peak_speed_rad_s, ARMOTHY_J2.max_speed_rad_s)
        self.assertAlmostEqual(full.peak_step_rate_hz, ARMOTHY_J2.max_step_rate_hz)

        # Zero move
        zero = plan_trapezoidal_move(ARMOTHY_J1, 0.2, 0.2)
        self.assertEqual(zero.total_time_s, 0.0)

        # Out-of-range target rejected
        with self.assertRaises(ValueError):
            plan_trapezoidal_move(ARMOTHY_J2, 0.0, math.radians(100.0))


if __name__ == "__main__":
    unittest.main()
