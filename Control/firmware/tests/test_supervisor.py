import math
import unittest

from joints import ARMOTHY_J1, ARMOTHY_J2
from supervisor import JointState, JointSupervisor, SupervisorFault, SwitchDebouncer


class DebouncerTests(unittest.TestCase):
    def test_requires_full_dwell_duration(self):
        d = SwitchDebouncer(debounce_ns=10_000_000)
        self.assertIsNone(d.update(False, 0))
        self.assertIsNone(d.update(False, 5_000_000))
        self.assertFalse(d.update(False, 10_000_000))
        # Brief glitch does not flip state
        self.assertFalse(d.update(True, 15_000_000))
        self.assertFalse(d.update(False, 20_000_000))
        # Sustained press flips after 10 ms
        self.assertFalse(d.update(True, 25_000_000))
        self.assertTrue(d.update(True, 35_000_000))


class SupervisorTests(unittest.TestCase):
    def _home_joint(self, sup: JointSupervisor):
        sup.start_homing()
        self.assertEqual(sup.state, JointState.HOMING_APPROACH)
        # Switch initially unasserted, then asserted for 10 ms -> HOMING_BACKOFF
        sup.update_homing(False, 0, 0, 0)
        sup.update_homing(True, 0, 0, 10_000_000)
        sup.update_homing(True, 0, 0, 20_000_000)
        self.assertEqual(sup.state, JointState.HOMING_BACKOFF)
        # Switch released for 10 ms, motor still moving -> still HOMING_BACKOFF
        sup.update_homing(False, 0, 0, 30_000_000, motor_stopped=False)
        sup.update_homing(False, 0, 0, 40_000_000, motor_stopped=False)
        self.assertEqual(sup.state, JointState.HOMING_BACKOFF)
        # Motor stops -> referenced and READY
        st = sup.update_homing(False, 0, 0, 50_000_000, motor_stopped=True)
        self.assertEqual(st.state, JointState.READY)
        self.assertTrue(st.driver_enabled)
        self.assertAlmostEqual(st.measured_angle_rad, 0.0)
        self.assertAlmostEqual(st.commanded_angle_rad, 0.0)

    def test_cannot_command_before_homing(self):
        sup = JointSupervisor(ARMOTHY_J2)
        with self.assertRaises(SupervisorFault):
            sup.command_target(0.1)

    def test_j2_gravity_axis_holds_torque_on_following_error(self):
        sup = JointSupervisor(ARMOTHY_J2)
        self._home_joint(sup)
        target_steps = sup.command_target(math.radians(20.0))
        self.assertEqual(sup.state, JointState.MOVING)

        # Within 3 deg tolerance -> stays MOVING
        small_steps = ARMOTHY_J2.angle_to_steps(math.radians(1.5))
        st = sup.update_motion_feedback(small_steps)
        self.assertEqual(st.state, JointState.MOVING)

        # Command 5 deg without encoder moving -> exceeds 3 deg limit -> FAULT_HOLD
        st = sup.update_motion_feedback(target_steps)
        self.assertEqual(st.state, JointState.FAULT_HOLD)
        self.assertTrue(st.driver_enabled)  # Must preserve holding torque on J2!
        self.assertIn("following error", st.fault_reason)

        # Further motion commands rejected until explicit clear + rehome
        with self.assertRaises(SupervisorFault):
            sup.command_target(0.0)
        st = sup.clear_fault_and_rehome()
        self.assertEqual(st.state, JointState.UNHOMED)
        self.assertTrue(st.driver_enabled)  # Still holds torque while awaiting rehome

    def test_j1_non_gravity_axis_disables_on_fault(self):
        sup = JointSupervisor(ARMOTHY_J1)
        self._home_joint(sup)
        sup.command_target(math.radians(30.0))
        # Illegal 2-bit jump on encoder -> FAULT_DISABLED on non-gravity J1
        st = sup.feed_encoder_edge(1, 1, 60_000_000)
        self.assertEqual(st.state, JointState.FAULT_DISABLED)
        self.assertFalse(st.driver_enabled)
        self.assertIn("encoder fault", st.fault_reason)

    def test_explicit_estop_can_preserve_or_drop_torque(self):
        sup = JointSupervisor(ARMOTHY_J2)
        self._home_joint(sup)
        st = sup.e_stop(drop_torque=False)
        self.assertEqual(st.state, JointState.FAULT_HOLD)
        self.assertTrue(st.driver_enabled)

        st = sup.e_stop(drop_torque=True)
        self.assertEqual(st.state, JointState.FAULT_DISABLED)
        self.assertFalse(st.driver_enabled)


if __name__ == "__main__":
    unittest.main()
