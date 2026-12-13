from dataclasses import replace
import math
import unittest

from joints import ARMOTHY_JOINTS
from trajectory import plan_synchronized_move


class TrajectoryTest(unittest.TestCase):
    def test_synchronized_move_finishes_together_within_limits(self):
        starts = {"J1": 0.0, "J2": 0.0}
        targets = {"J1": math.radians(120.0), "J2": math.radians(30.0)}
        traj = plan_synchronized_move(ARMOTHY_JOINTS, starts, targets, speed_scale=0.8)

        self.assertGreater(traj.duration_s, 0.0)
        s1, s2 = traj.segments["J1"], traj.segments["J2"]
        self.assertAlmostEqual(s1.total_time_s, traj.duration_s, places=9)
        self.assertAlmostEqual(s2.total_time_s, traj.duration_s, places=9)

        # Neither axis exceeds its configured speed or accel bounds
        for name, seg in traj.segments.items():
            cfg = ARMOTHY_JOINTS[name]
            self.assertLessEqual(seg.peak_speed_rad_s, cfg.max_speed_rad_s + 1e-9)
            self.assertLessEqual(seg.accel_rad_s2, cfg.max_accel_rad_s2 + 1e-9)

        # Exact boundary conditions at t=0 and t=T
        p0 = traj.sample(0.0)
        pT = traj.sample(traj.duration_s)
        for name in ("J1", "J2"):
            self.assertAlmostEqual(p0[name][0], starts[name], places=9)
            self.assertAlmostEqual(p0[name][1], 0.0, places=9)
            self.assertAlmostEqual(pT[name][0], targets[name], places=9)
            self.assertAlmostEqual(pT[name][1], 0.0, places=9)

    def test_shared_phases_respect_independent_speed_and_accel_caps(self):
        # The longest solo move can have a short ramp or a high triangular peak.
        for limits in [((0.4, 8.0), (3.0, 0.8)), ((3.0, 0.5), (0.5, 4.0))]:
            configs = {
                name: replace(ARMOTHY_JOINTS[name], max_speed_rad_s=v, max_accel_rad_s2=a)
                for name, (v, a) in zip(("J1", "J2"), limits)
            }
            for scale in (1.0, 0.7):
                with self.subTest(limits=limits, scale=scale):
                    traj = plan_synchronized_move(configs, {"J1": 0, "J2": 0},
                                                  {"J1": 1.0, "J2": -1.0}, scale)
                    for name, seg in traj.segments.items():
                        self.assertLessEqual(seg.peak_speed_rad_s, configs[name].max_speed_rad_s * scale + 1e-12)
                        self.assertLessEqual(seg.accel_rad_s2, configs[name].max_accel_rad_s2 * scale + 1e-12)
                        self.assertAlmostEqual(seg.peak_speed_rad_s * (seg.accel_time_s + seg.cruise_time_s), 1.0)
                        self.assertAlmostEqual(2 * seg.accel_time_s + seg.cruise_time_s, traj.duration_s)

    def test_negative_direction_and_monotonicity(self):
        starts = {"J1": math.radians(45.0), "J2": math.radians(30.0)}
        targets = {"J1": math.radians(-45.0), "J2": math.radians(-30.0)}
        traj = plan_synchronized_move(ARMOTHY_JOINTS, starts, targets)
        samples = traj.discretize(0.05)
        self.assertGreater(len(samples), 2)
        prev_j1 = starts["J1"] + 1e-9
        prev_j2 = starts["J2"] + 1e-9
        for _, state in samples:
            self.assertLessEqual(state["J1"][0], prev_j1)
            self.assertLessEqual(state["J2"][0], prev_j2)
            prev_j1 = state["J1"][0]
            prev_j2 = state["J2"][0]

    def test_zero_distance_axis_holds_position(self):
        starts = {"J1": 0.2, "J2": -0.1}
        targets = {"J1": 0.2, "J2": 0.4}
        traj = plan_synchronized_move(ARMOTHY_JOINTS, starts, targets)
        mid = traj.sample(traj.duration_s / 2.0)
        self.assertAlmostEqual(mid["J1"][0], 0.2, places=9)
        self.assertAlmostEqual(mid["J1"][1], 0.0, places=9)
        self.assertGreater(mid["J2"][1], 0.0)

    def test_zero_total_move(self):
        starts = {"J1": 0.0, "J2": 0.0}
        traj = plan_synchronized_move(ARMOTHY_JOINTS, starts, starts)
        self.assertEqual(traj.duration_s, 0.0)
        self.assertEqual(len(traj.discretize(0.05)), 1)

    def test_rejects_bad_inputs(self):
        with self.assertRaises(ValueError):
            plan_synchronized_move(ARMOTHY_JOINTS, {"J1": 0.0}, {})
        traj = plan_synchronized_move(ARMOTHY_JOINTS, {"J1": 0.0}, {"J1": 0.5})
        with self.assertRaises(ValueError):
            traj.discretize(0.0)


if __name__ == "__main__":
    unittest.main()
