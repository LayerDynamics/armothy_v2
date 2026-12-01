from __future__ import annotations

import json
import math
import unittest

from esp32_bridge import ArmothyEsp32Bridge, parse_telemetry_line
from joints import ARMOTHY_JOINTS
from supervisor import JointState


class FakeTransport:
    def __init__(self, rx_lines=None):
        self.tx = []
        self.rx = list(rx_lines or [])

    def write_line(self, line: str) -> None:
        self.tx.append(line)

    def read_line(self) -> str | None:
        return self.rx.pop(0) if self.rx else None


class Esp32BridgeV2Test(unittest.TestCase):
    def test_parse_v2_telemetry_line(self):
        pkt = json.dumps({
            "type": "telem",
            "ms": 1234,
            "fault_hold": False,
            "fault": "",
            "en_grav": True,
            "en_other": True,
            "homed": [True, True],
            "mode": [1, 1],
            "steps": [100, -200, 0, 0, 0, 0],
            "speed_hz": [450.5, -320.0],
            "enc": [2, -1],
            "enc_ab": [3, 1],
            "enc_fault": [False, False],
            "home": [False, True],
        })
        t = parse_telemetry_line(pkt)
        self.assertIsNotNone(t)
        self.assertEqual(t.ms, 1234)
        self.assertEqual(t.homed, (True, True))
        self.assertEqual(t.mode, (1, 1))
        self.assertEqual(t.steps[:2], (100, -200))
        self.assertAlmostEqual(t.speed_hz[0], 450.5)
        self.assertEqual(t.home, (False, True))

    def test_configure_safety_limits_emits_limit_and_ferr(self):
        tr = FakeTransport()
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_JOINTS)
        bridge.configure_safety_limits()
        self.assertIn("LIMIT 0 -9600 9600", tr.tx)
        self.assertIn("LIMIT 1 -12800 12800", tr.tx)
        self.assertTrue(any(cmd.startswith("FERR 0 ") for cmd in tr.tx))
        self.assertTrue(any(cmd.startswith("FERR 1 ") for cmd in tr.tx))

    def test_start_homing_emits_home_command(self):
        tr = FakeTransport()
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_JOINTS)
        st = bridge.start_homing("J2", direction=-1)
        self.assertEqual(st.state, JointState.HOMING_APPROACH)
        self.assertEqual(len(tr.tx), 1)
        self.assertTrue(tr.tx[0].startswith("HOME 1 -1 "))

    def test_move_joint_ramped_v2_and_refuses_unhomed(self):
        tr = FakeTransport()
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_JOINTS)
        with self.assertRaises(RuntimeError):
            bridge.move_joint("J2", math.radians(15.0))

        bridge.supervisors["J2"].sync_external_homed()
        steps = bridge.move_joint("J2", math.radians(45.0))
        self.assertEqual(steps, 6400)
        self.assertEqual(len(tr.tx), 1)
        parts = tr.tx[0].split()
        self.assertEqual(parts[0], "MOVE")
        self.assertEqual(parts[1], "1")
        self.assertEqual(parts[2], "6400")
        self.assertGreater(float(parts[3]), 0.0)
        self.assertGreater(float(parts[4]), 0.0)

    def test_move_synchronized_emits_move_sync(self):
        tr = FakeTransport()
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_JOINTS)
        for name in ("J1", "J2"):
            bridge.supervisors[name].sync_external_homed()
        traj = bridge.move_synchronized(
            {"J1": 0.0, "J2": 0.0},
            {"J1": math.radians(90.0), "J2": math.radians(45.0)},
            speed_scale=0.5,
        )
        self.assertGreater(traj.duration_s, 0.0)
        self.assertEqual(len(tr.tx), 1)
        parts = tr.tx[0].split()
        self.assertEqual(parts[0], "MOVE_SYNC")
        self.assertEqual(parts[1], "4800")   # J1 +90 deg
        self.assertEqual(parts[4], "6400")   # J2 +45 deg

    def test_encoder_fault_triggers_gravity_safe_estop(self):
        fault_pkt = json.dumps({
            "type": "telem",
            "ms": 500,
            "fault_hold": False,
            "fault": "",
            "en_grav": True,
            "en_other": True,
            "homed": [True, True],
            "mode": [1, 1],
            "steps": [0, 1000, 0, 0, 0, 0],
            "speed_hz": [0.0, 200.0],
            "enc": [0, 5],
            "enc_ab": [0, 0],
            "enc_fault": [False, True],
            "home": [False, False],
        })
        tr = FakeTransport([fault_pkt])
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_JOINTS)
        bridge.supervisors["J2"].sync_external_homed()

        bridge.poll_telemetry()
        self.assertEqual(bridge.supervisors["J2"].state, JointState.FAULT_HOLD)
        self.assertTrue(bridge.supervisors["J2"].driver_enabled)
        self.assertIn("ESTOP", tr.tx)

        bridge.clear_fault_and_rehome()
        self.assertIn("CLEAR_FAULT", tr.tx)
        self.assertEqual(bridge.supervisors["J2"].state, JointState.UNHOMED)

    def test_configure_safety_limits_emits_home_limit_and_malformed_telem_safe(self):
        tr = FakeTransport()
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_JOINTS)
        bridge.configure_safety_limits()
        self.assertTrue(any(cmd.startswith("HOME_LIMIT 0 ") for cmd in tr.tx))
        self.assertTrue(any(cmd.startswith("HOME_LIMIT 1 ") for cmd in tr.tx))
        # Truncated/missing-key telemetry lines must return None instead of crashing
        self.assertIsNone(parse_telemetry_line('{"type":"telem","ms":1}'))
        self.assertIsNone(parse_telemetry_line('{"type":"telem","ms":1,"steps":[0]}'))
        self.assertIsNone(parse_telemetry_line("not json"))


if __name__ == "__main__":
    unittest.main()
