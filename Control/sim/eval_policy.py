#!/usr/bin/env python3
"""Closed-loop ACT policy evaluator over Armothy's real C++17 firmware + MuJoCo PTY.

Reads live 7-DOF joint/gripper state from Esp32Telemetry, queries a trained LeRobot
ACT checkpoint on Apple Silicon MPS (or replays a recorded episode JSONL when
--replay is passed), and dispatches synchronized MOVE_ALL + GRIP commands back over
the exact same serial bridge used on physical Raspberry Pi 5 + ESP32 hardware.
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


def eval_checkpoint(
    port: str,
    checkpoint: Path,
    device_name: str = "mps",
    steps_count: int = 100,
    dt_ms: int = 100,
) -> None:
    """Run closed-loop LeRobot ACT policy inference on Apple Silicon MPS (or CPU fallback)."""
    import torch  # type: ignore
    from lerobot.policies.act.modeling_act import ACTPolicy  # type: ignore

    device = torch.device(
        device_name
        if (device_name != "mps" or torch.backends.mps.is_available())
        else "cpu"
    )
    policy = ACTPolicy.from_pretrained(str(checkpoint))
    policy.to(device)
    policy.eval()
    policy.reset()

    transport = SerialLineTransport(port=port, baudrate=460800, timeout_s=0.05)
    bridge = ArmothyEsp32Bridge(transport)
    try:
        bridge.clear_fault_and_rehome()
        bridge.set_following_error_enabled(False)
        bridge.set_enables(gravity_enabled=True, other_enabled=True)
        bridge.zero_axis("J1")
        bridge.zero_axis("J2")
        print(f"Running closed-loop ACT checkpoint {checkpoint} on {device} for {steps_count} steps...")
        with torch.no_grad():
            for _ in range(steps_count):
                telem = bridge.poll_telemetry()
                if telem is not None:
                    state = [
                        math.degrees(ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].steps_to_angle(
                            telem.steps[k] if k < len(telem.steps) else 0
                        ))
                        for k in range(6)
                    ] + [float(telem.grip_mm)]
                else:
                    state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 40.0]

                obs = {
                    "observation.state": torch.tensor([state], dtype=torch.float32, device=device),
                }
                action = policy.select_action(obs).squeeze(0).detach().cpu().tolist()
                degs = [float(action[k]) for k in range(6)]
                grip_mm = max(0.0, min(40.0, float(action[6]) if len(action) > 6 else 40.0))
                motor_steps = [
                    ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].angle_to_steps(math.radians(degs[k]))
                    for k in range(6)
                ]
                bridge.move_all(motor_steps, duration_ms=dt_ms)
                bridge.grip(grip_mm)
                bridge.ping()
                time.sleep(dt_ms * 1e-3)
        print("Closed-loop ACT evaluation complete.")
    finally:
        transport.close()


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy Closed-Loop Policy / Episode Evaluator")
    p.add_argument("--port", required=True, help="PTY path (/dev/ttysXXX) or ESP32 (/dev/ttyUSB0)")
    p.add_argument("--replay", type=Path, help="Replay a recorded episode JSONL over the firmware bridge")
    p.add_argument("--checkpoint", type=Path, help="Path to trained LeRobot ACT pretrained_model directory")
    p.add_argument("--device", default="mps", help="Torch device (mps or cpu)")
    p.add_argument("--steps", type=int, default=100, help="Closed-loop inference steps")
    p.add_argument("--dt-ms", type=int, default=100, help="Control interval in ms")
    p.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier")
    args = p.parse_args()

    if args.replay:
        replay_episode(args.port, args.replay, speed_scale=args.speed)
        return 0
    if args.checkpoint:
        eval_checkpoint(args.port, args.checkpoint, device_name=args.device, steps_count=args.steps, dt_ms=args.dt_ms)
        return 0
    p.error("Pass either --replay <episode.jsonl> or --checkpoint <pretrained_model_dir>")
    return 1


if __name__ == "__main__":
    sys.exit(main())
