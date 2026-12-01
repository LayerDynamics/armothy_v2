import math
import unittest

from kinematics import SHOULDER_HEIGHT_M, UPPER_ARM_LEN_M, fk_j1_j2, ik_j1_j2


class KinematicsTest(unittest.TestCase):
    def test_fk_upright_home(self):
        pose = fk_j1_j2(0.0, 0.0)
        self.assertAlmostEqual(pose.x, 0.0, places=9)
        self.assertAlmostEqual(pose.y, 0.0, places=9)
        self.assertAlmostEqual(pose.z, SHOULDER_HEIGHT_M + UPPER_ARM_LEN_M, places=9)

    def test_fk_horizontal_cardinals(self):
        # J1=0, J2=+90 deg -> points along +X at z = shoulder height
        p_x = fk_j1_j2(0.0, math.pi / 2.0)
        self.assertAlmostEqual(p_x.x, UPPER_ARM_LEN_M, places=9)
        self.assertAlmostEqual(p_x.y, 0.0, places=9)
        self.assertAlmostEqual(p_x.z, SHOULDER_HEIGHT_M, places=9)

        # J1=+90 deg, J2=+90 deg -> points along +Y at z = shoulder height
        p_y = fk_j1_j2(math.pi / 2.0, math.pi / 2.0)
        self.assertAlmostEqual(p_y.x, 0.0, places=9)
        self.assertAlmostEqual(p_y.y, UPPER_ARM_LEN_M, places=9)
        self.assertAlmostEqual(p_y.z, SHOULDER_HEIGHT_M, places=9)

    def test_ik_roundtrip_both_branches(self):
        for q1_deg in (-135.0, -45.0, 30.0, 120.0):
            for q2_deg in (-60.0, -25.0, 25.0, 75.0):
                q1 = math.radians(q1_deg)
                q2 = math.radians(q2_deg)
                target = fk_j1_j2(q1, q2)
                sols = ik_j1_j2(target.x, target.y, target.z)
                self.assertEqual(len(sols), 2)
                for s1, s2 in sols:
                    check = fk_j1_j2(s1, s2)
                    self.assertAlmostEqual(check.x, target.x, places=6)
                    self.assertAlmostEqual(check.y, target.y, places=6)
                    self.assertAlmostEqual(check.z, target.z, places=6)

    def test_ik_gimbal_singularity_upright(self):
        sols = ik_j1_j2(0.0, 0.0, SHOULDER_HEIGHT_M + UPPER_ARM_LEN_M)
        self.assertEqual(sols, [(0.0, 0.0)])

    def test_ik_rejects_off_sphere_and_below_horizon(self):
        with self.assertRaises(ValueError):
            ik_j1_j2(0.5, 0.0, SHOULDER_HEIGHT_M)
        # Straight down (z = shoulder - arm_len) violates J2 +/-90 deg limit
        with self.assertRaises(ValueError):
            ik_j1_j2(0.0, 0.0, SHOULDER_HEIGHT_M - UPPER_ARM_LEN_M)

    def test_rejects_non_finite(self):
        with self.assertRaises(ValueError):
            fk_j1_j2(math.nan, 0.0)
        with self.assertRaises(ValueError):
            ik_j1_j2(0.0, math.inf, 0.3)


if __name__ == "__main__":
    unittest.main()
