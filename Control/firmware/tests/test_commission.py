from __future__ import annotations

import json
import math
import unittest
from unittest.mock import patch

import commission
from joints import ARMOTHY_UR_7DOF_JOINTS


class _FakeSerialTransport:
    def __init__(self, responder):
        self.tx: list[str] = []
        self.rx: list[str] = []
        self.closed = False
        self._responder = responder

    def write_line(self, line: str) -> None:
        self.tx.append(line)
        self.rx.extend(self._responder(line, self.tx))

    def has_pending_input(self) -> bool:
        return bool(self.rx)

    def read_line(self) -> str | None:
        return self.rx.pop(0) if self.rx else None

    def close(self) -> None:
        self.closed = True


def _telem_json(
    *,
    ms: int = 100,
    homed: list[bool] | None = None,
    mode: list[int] | None = None,
    steps: list[int] | None = None,
    fault_hold: bool = False,
    fault: str = "",
) -> str:
    return json.dumps(
        {
            "type": "telem",
            "ms": ms,
            "fault_hold": fault_hold,
            "fault": fault,
            "en_grav": True,
            "en_other": True,
            "homed": homed or [True] * 7,
            "mode": mode or [0] * 7,
            "steps": steps or [0] * 7,
            "speed_hz": [0] * 7,
            "enc": [0, 0],
            "enc_ab": [0, 0],
            "enc_fault": [False, False],
            "home": [False, False],
        }
    )


class CommissionCliTests(unittest.TestCase):
    def test_ping_prints_all_7_joints_without_keyerror(self):
        transport = _FakeSerialTransport(lambda line, _tx: [_telem_json()] if line == "PING" else [])
        with patch.object(commission, "SerialLineTransport", return_value=transport):
            rc = commission.main(["--port", "/dev/mock", "ping"])
        self.assertEqual(rc, 0)
        self.assertTrue(transport.closed)
        self.assertIn("PING", transport.tx)

    def test_jog_j3_sends_ping_until_ack_and_target_idle(self):
        target_steps = ARMOTHY_UR_7DOF_JOINTS["J3"].angle_to_steps(math.radians(10.0))
        pings_after_move = 0

        def respond(line: str, tx: list[str]) -> list[str]:
            nonlocal pings_after_move
            if line.startswith("MOVE 2 "):
                return [json.dumps({"type": "ack", "cmd": "MOVE"})]
            if line == "PING":
                if any(cmd.startswith("MOVE 2 ") for cmd in tx):
                    pings_after_move += 1
                    steps = [0] * 7
                    mode = [0] * 7
                    if pings_after_move == 1:
                        mode[2] = 1
                        steps[2] = target_steps // 2
                    else:
                        steps[2] = target_steps
                    return [_telem_json(ms=100 + 20 * pings_after_move, steps=steps, mode=mode)]
                return [_telem_json(ms=100)]
            return []

        transport = _FakeSerialTransport(respond)
        with patch.object(commission, "SerialLineTransport", return_value=transport), \
                patch.object(commission.time, "sleep", return_value=None):
            rc = commission.main(["--port", "/dev/mock", "jog", "J3", "10"])
        self.assertEqual(rc, 0)
        self.assertTrue(transport.closed)
        self.assertGreaterEqual(pings_after_move, 2)
        self.assertTrue(any(cmd.startswith(f"MOVE 2 {target_steps} ") for cmd in transport.tx))

    def test_move_all_7dof_emits_move_all_and_waits_for_arrival(self):
        degs = [5.0, -5.0, 10.0, 15.0, -10.0, 20.0, -15.0]
        target_steps = [
            ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].angle_to_steps(math.radians(degs[k]))
            for k in range(7)
        ]

        def respond(line: str, tx: list[str]) -> list[str]:
            if line.startswith("MOVE_ALL "):
                return [json.dumps({"type": "ack", "cmd": "MOVE_ALL"})]
            if line == "PING":
                if any(cmd.startswith("MOVE_ALL ") for cmd in tx):
                    return [_telem_json(ms=200, steps=target_steps, mode=[0] * 7)]
                return [_telem_json(ms=100)]
            return []

        transport = _FakeSerialTransport(respond)
        with patch.object(commission, "SerialLineTransport", return_value=transport), \
                patch.object(commission.time, "sleep", return_value=None):
            rc = commission.main(
                ["--port", "/dev/mock", "move-all", *[str(d) for d in degs], "--duration-ms", "1500"]
            )
        self.assertEqual(rc, 0)
        self.assertTrue(transport.closed)
        expected_prefix = "MOVE_ALL " + " ".join(str(s) for s in target_steps) + " 1500"
        self.assertIn(expected_prefix, transport.tx)

    def test_offline_fk_ik_and_mock_gripper_commands(self):
        self.assertEqual(commission.main(["fk", "0", "0", "0", "0", "0", "0", "0"]), 0)
        self.assertEqual(commission.main(["ik", "0.0", "0.0", "0.672"]), 0)
        self.assertEqual(commission.main(["pi5-status"]), 0)
        self.assertEqual(commission.main(["grip-set", "10", "--timeout", "10"]), 0)
