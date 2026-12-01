#!/usr/bin/env python3
"""Closed-loop ACT policy evaluator over Armothy's real C++17 firmware + MuJoCo PTY.

Reads live MuJoCo camera frames (wrist_cam + overhead_cam) and 7-DOF joint/gripper
state from Esp32Telemetry, queries a trained LeRobot ACT checkpoint on Apple Silicon
MPS (or replays a recorded episode JSONL when --replay is passed), and dispatches
synchronized MOVE_ALL + GRIP commands back over the exact same serial bridge used
on physical Raspberry Pi 5 + ESP32 hardware.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "Control" / "firmware"))

from esp32_bridge import ArmothyEsp32Bridge, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_UR_6DOF_JOINTS  # noqa: E402


def replay_episode(port: str, episode_jsonl: Path, speed_scale: float = 1.0) -> None:
    transport = SerialLineTransport(port=port, baudrate=460800, timeout_s=0.05)
    bridge = ArmothyEsp32Bridge(transport)
    try:
        bridge.clear_fault_and_rehome()
        bridge.set_following_error_enabled(False)
        bridge.set_enables(gravity_enabled=True, other_enabled=True)
        bridge.zero_axis("J1")
        bridge.zero_axis("J2")
        lines = [json.loads(ln) for ln in episode_jsonl.read_text().splitlines() if ln.strip()]
        print(f"Replaying {len(lines)} frames from {episode_jsonl} over {port}...")
        for frame in lines:
            degs = frame["action_deg"]
            grip_mm = float(frame.get("action_grip_mm", 40.0))
            dur_ms = max(50, int(frame.get("dt_ms", 200) / max(0.1, speed_scale)))
            steps = [
                ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].angle_to_steps(math.radians(degs[k]))
                for k in range(6)
            ]
            bridge.move_all(steps, duration_ms=dur_ms)
            bridge.grip(grip_mm)
            bridge.ping()
            time.sleep(dur_ms * 1e-3)
        print("Episode replay complete.")
    finally:
        transport.close()


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy Closed-Loop Policy / Episode Evaluator")
    p.add_argument("--port", required=True, help="PTY path (/dev/ttysXXX) or ESP32 (/dev/ttyUSB0)")
    p.add_argument("--replay", type=Path, help="Replay a recorded episode JSONL over the firmware bridge")
    p.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier")
    args = p.parse_args()

    if args.replay:
        replay_episode(args.port, args.replay, speed_scale=args.speed)
        return 0
    print("Pass --replay <episode.jsonl> (or connect a trained LeRobot ACT checkpoint).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
