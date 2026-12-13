from __future__ import annotations

import json
import math
import os
import pty
import unittest

from esp32_bridge import ArmothyEsp32Bridge, SerialLineTransport, parse_telemetry_line
from joints import ARMOTHY_JOINTS, ARMOTHY_UR_6DOF_JOINTS
from supervisor import JointState


class FakeTransport:
    def __init__(self, rx_lines=None):
        self.tx = []
        self.rx = list(rx_lines or [])

    def write_line(self, line: str) -> None:
        self.tx.append(line)

    def has_pending_input(self) -> bool:
        return bool(self.rx)

    def read_line(self) -> str | None:
        return self.rx.pop(0) if self.rx else None


class Esp32BridgeV2Test(unittest.TestCase):
    def test_poll_processes_fault_and_replies_before_newest_telemetry(self):
        packet = dict(type="telem", ms=10, fault_hold=False, en_grav=True, en_other=True,
                      homed=[True]*7, mode=[0]*7, steps=[0]*7, speed_hz=[0]*7,
                      enc=[0, 0], enc_ab=[0, 0], enc_fault=[True, False], home=[False, False])
        replies = [{"type": "boot", "fw": "armothy-esp32-v4"}, {"type": "ack", "cmd": "ENABLE"},
                   {"type": "err", "msg": "axis_disabled"}]
        frames = [replies[0], packet, replies[1], replies[2], dict(packet, ms=60, enc_fault=[False]*2)]
        transport = FakeTransport(list(map(json.dumps, frames)))
        bridge = ArmothyEsp32Bridge(transport)
        self.assertEqual(bridge.poll_telemetry().ms, 60)
        self.assertEqual(transport.tx, ["ESTOP"])
        self.assertEqual(bridge.supervisors["J1"].state, JointState.FAULT_DISABLED)
        self.assertEqual(bridge.drain_replies(), replies)
        self.assertEqual(bridge.drain_replies(), [])
        self.assertEqual(set(bridge.supervisors), set(ARMOTHY_UR_6DOF_JOINTS))

    def test_serial_backlog_and_split_frame(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        transport = SerialLineTransport(os.ttyname(slave), baudrate=115200)
        self.addCleanup(transport.close)
        bridge = ArmothyEsp32Bridge(transport)
        packet = dict(type="telem", ms=10, fault_hold=False, en_grav=True, en_other=True,
                      homed=[True]*7, mode=[0]*7, steps=[0]*7, speed_hz=[0]*7,
                      enc=[0, 0], enc_ab=[0, 0], enc_fault=[False]*2, home=[False]*2)
        replies = [dict(type="ack", seq=i) for i in range(17)]
        frames = [*replies, dict(packet, ms=20)]
        partial = json.dumps(dict(packet, ms=30)).encode()
        os.set_blocking(master, False)
        os.write(master, b"".join(json.dumps(f).encode() + b"\n" for f in frames) + partial[:12])
        self.assertEqual(bridge.poll_telemetry().ms, 20)
        self.assertEqual(bridge.drain_replies(), replies)
        os.write(master, partial[12:] + b"\n")
        self.assertEqual(bridge.poll_telemetry().ms, 30)

    def test_move_all_validates_the_whole_batch_before_writing(self):
        packet = dict(type="telem", ms=50, fault_hold=False, en_grav=True, en_other=True,
                      homed=[True]*7, mode=[0]*7, steps=[0]*7, speed_hz=[0]*7,
                      enc=[0, 0], enc_ab=[0, 0], enc_fault=[False]*2, home=[False]*2)
        tr = FakeTransport([json.dumps(packet)])
        bridge = ArmothyEsp32Bridge(tr)
        bridge.poll_telemetry()
        for joint in ("J1", "J2", "J3", "J4", "J5", "J6"):
            bridge.supervisors[joint].sync_external_homed()
        with self.assertRaisesRegex(RuntimeError, "J7"):
            bridge.move_all([8]*7)
        bridge.supervisors["J7"].sync_external_homed()
        for last, duration in [(100000, 1500), (1000, 50), (8, 0)]:
            with self.assertRaises(ValueError):
                bridge.move_all([8]*6 + [last], duration)
        self.assertEqual(tr.tx, [])
        self.assertTrue(all(s.state == JointState.READY for s in bridge.supervisors.values()))
        bridge.move_all([8]*7)
        self.assertEqual(tr.tx, ["MOVE_ALL 8 8 8 8 8 8 8 1500"])
        self.assertTrue(all(s.state == JointState.MOVING for s in bridge.supervisors.values()))
        # Arrival needs both target equality and idle mode, independently for each joint.
        tr.rx.append(json.dumps(dict(packet, steps=[8, 7, 8, 8, 8, 8], mode=[1, 0, 0, 0, 0, 0])))
        bridge.poll_telemetry()
        self.assertEqual(bridge.supervisors["J1"].state, JointState.MOVING)
        self.assertEqual(bridge.supervisors["J2"].state, JointState.MOVING)
        self.assertEqual(bridge.supervisors["J6"].state, JointState.READY)
        self.assertIsNone(bridge.supervisors["J6"].status().measured_angle_rad)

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
        self.assertIn("LIMIT 1 -28800 28800", tr.tx)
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
        self.assertEqual(steps, 14400)
        self.assertEqual(len(tr.tx), 1)
        parts = tr.tx[0].split()
        self.assertEqual(parts[0], "MOVE")
        self.assertEqual(parts[1], "1")
        self.assertEqual(parts[2], "14400")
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
        self.assertEqual(parts[4], "14400")   # J2 +45 deg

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

    def test_parse_6dof_telemetry_and_home_jog_commands(self):
        pkt = json.dumps({
            "type": "telem",
            "ms": 2000,
            "fault_hold": False,
            "fault": "",
            "en_grav": True,
            "en_other": True,
            "homed": [True, True, True, False, False, False],
            "mode": [0, 0, 1, 2, 0, 0],
            "steps": [0, 0, 100, -50, 0, 0],
            "speed_hz": [0.0, 0.0, 250.0, 120.0, 0.0, 0.0],
            "enc": [0, 0],
            "enc_ab": [0, 0],
            "enc_fault": [False, False],
            "home": [False, False],
        })
        t = parse_telemetry_line(pkt)
        self.assertIsNotNone(t)
        self.assertEqual(t.homed, (True, True, True, False, False, False))
        self.assertEqual(t.mode, (0, 0, 1, 2, 0, 0))
        self.assertEqual(len(t.speed_hz), 6)
        self.assertAlmostEqual(t.speed_hz[2], 250.0)

        tr = FakeTransport()
        bridge = ArmothyEsp32Bridge(tr, ARMOTHY_UR_6DOF_JOINTS)
        bridge.configure_safety_limits()
        # FERR only emitted for ESP32-encoded J1/J2, LIMIT for all 6 axes
        self.assertTrue(any(cmd.startswith("LIMIT 5 ") for cmd in tr.tx))
        self.assertFalse(any(cmd.startswith("FERR 2 ") for cmd in tr.tx))
        bridge.home_jog("J3", direction=-1, speed_hz=200.0, max_steps=1000, stage=0)
        bridge.stop_axis("J3")
        self.assertIn("HOME_JOG 2 -1 200.0 1000 0", tr.tx)
        self.assertIn("STOP 2", tr.tx)


if __name__ == "__main__":
    unittest.main()
