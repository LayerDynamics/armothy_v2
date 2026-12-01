#!/usr/bin/env python3
"""Interactive Keyboard Teleop & LeRobot Episode Recorder (plus Workbench GIF demo).

Connects over Armothy's real C++17 firmware + MuJoCo PTY so every teleop command
passes through the exact MOVE_ALL + GRIP + safety limits used on physical hardware.
Exports both replay JSONL and a LeRobot-compatible Parquet + metadata dataset
under datasets/armothy_workbench/ for Control/learning/train_act.sh.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "Control" / "firmware"))
sys.path.insert(0, str(REPO_ROOT / "Control" / "sim"))

from esp32_bridge import ArmothyEsp32Bridge, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_UR_6DOF_JOINTS  # noqa: E402


RUNTIME_TMP = REPO_ROOT / ".armothy-runtime" / "tmp" / "armothy_mj_frames"


def _write_ppm(path: Path, rgb) -> None:
    h, w, _ = rgb.shape
    with path.open("wb") as f:
        f.write(f"P6\n{w} {h}\n255\n".encode("ascii"))
        f.write(rgb.tobytes())


def export_lerobot_episode(
    dataset_root: Path,
    episode_index: int,
    frames: list[dict],
    fps: int = 10,
    task_text: str = "Transfer red vial to target tray on Armothy 6-DOF workbench",
) -> Path:
    """Write a LeRobot-compatible Parquet episode + meta/{info.json,episodes.jsonl,tasks.jsonl}."""
    import pyarrow as pa  # type: ignore
    import pyarrow.parquet as pq  # type: ignore

    data_dir = dataset_root / "data" / "chunk-000"
    meta_dir = dataset_root / "meta"
    data_dir.mkdir(parents=True, exist_ok=True)
    meta_dir.mkdir(parents=True, exist_ok=True)

    obs_states = [
        [float(v) for v in fr.get("obs_state", fr["action_deg"] + [fr["action_grip_mm"]])]
        for fr in frames
    ]
    actions = [
        [float(v) for v in (fr["action_deg"] + [fr["action_grip_mm"]])]
        for fr in frames
    ]
    timestamps = [round(i / float(fps), 4) for i in range(len(frames))]
    ep_indices = [episode_index] * len(frames)
    frame_indices = list(range(len(frames)))
    global_indices = list(range(len(frames)))
    task_indices = [0] * len(frames)

    table = pa.table(
        {
            "observation.state": pa.array(obs_states, type=pa.list_(pa.float32(), 7)),
            "action": pa.array(actions, type=pa.list_(pa.float32(), 7)),
            "timestamp": pa.array(timestamps, type=pa.float32()),
            "episode_index": pa.array(ep_indices, type=pa.int64()),
            "frame_index": pa.array(frame_indices, type=pa.int64()),
            "index": pa.array(global_indices, type=pa.int64()),
            "task_index": pa.array(task_indices, type=pa.int64()),
        }
    )
    pq_path = data_dir / f"episode_{episode_index:06d}.parquet"
    pq.write_table(table, pq_path)

    info = {
        "codebase_version": "v2.1",
        "robot_type": "armothy_ur_coaxial_6dof",
        "total_episodes": episode_index + 1,
        "total_frames": len(frames),
        "total_tasks": 1,
        "fps": fps,
        "splits": {"train": f"0:{episode_index + 1}"},
        "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
        "features": {
            "observation.state": {
                "dtype": "float32",
                "shape": [7],
                "names": ["j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg", "grip_mm"],
            },
            "action": {
                "dtype": "float32",
                "shape": [7],
                "names": ["j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg", "grip_mm"],
            },
            "timestamp": {"dtype": "float32", "shape": [1]},
            "episode_index": {"dtype": "int64", "shape": [1]},
            "frame_index": {"dtype": "int64", "shape": [1]},
            "index": {"dtype": "int64", "shape": [1]},
            "task_index": {"dtype": "int64", "shape": [1]},
        },
    }
    (meta_dir / "info.json").write_text(json.dumps(info, indent=2) + "\n")
    (meta_dir / "tasks.jsonl").write_text(json.dumps({"task_index": 0, "task": task_text}) + "\n")
    (meta_dir / "episodes.jsonl").write_text(
        json.dumps({"episode_index": episode_index, "tasks": [task_text], "length": len(frames)}) + "\n"
    )
    return pq_path


def render_workbench_demo_gif(out_gif: Path, out_cams_png: Path) -> None:
    """Run a real compiled-C++17 + MuJoCo 6-DOF workbench motion demo and save GIF + multi-cam PNG."""
    import numpy as np  # type: ignore
    import mujoco  # type: ignore
    from run_sil import ArmothySilRunner

    runner = ArmothySilRunner(physics="mujoco", model_name="workbench", init_q1_deg=0.0, init_q2_deg=0.0)
    plant = runner.plant
    renderer_hero = mujoco.Renderer(plant.model, height=480, width=640)
    renderer_cam = mujoco.Renderer(plant.model, height=240, width=320)

    for cmd in ("ENABLE 1 1", "ZERO 0", "ZERO 1", "FERR 0 0", "FERR 1 0", "GRIP 40.0"):
        runner.fw.rx_line(cmd, 0, 0)

    waypoints = [
        ([0, 0, 0, 0, 0, 0], 40.0, 400),
        ([-35, 32, 55, 25, -20, 45], 40.0, 900),
        ([-35, 42, 68, 30, -20, 45], 4.0, 800),
        ([25, 22, 42, 20, 30, -45], 4.0, 1000),
        ([45, 36, 60, 28, 45, 0], 40.0, 900),
        ([0, 0, 0, 0, 0, 0], 40.0, 900),
    ]

    RUNTIME_TMP.mkdir(parents=True, exist_ok=True)
    for old_f in RUNTIME_TMP.glob("*.ppm"):
        old_f.unlink()

    frame_idx = 0
    cam_preview_saved = False
    sim_us = 0
    dt_us = 1000

    for degs, grip_mm, dur_ms in waypoints:
        steps = [
            ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].angle_to_steps(math.radians(degs[k]))
            for k in range(6)
        ]
        t_ms = sim_us // 1000
        runner.fw.rx_line(
            f"MOVE_ALL {steps[0]} {steps[1]} {steps[2]} {steps[3]} {steps[4]} {steps[5]} {dur_ms}",
            t_ms, sim_us,
        )
        runner.fw.rx_line(f"GRIP {grip_mm:.1f}", t_ms, sim_us)

        total_ms = dur_ms + 150
        for ms in range(total_ms):
            sim_us += dt_us
            now_ms = sim_us // 1000
            if ms % 200 == 0:
                runner.fw.rx_line("PING", now_ms, sim_us)
            runner.step_once(dt_us)
            if ms % 65 == 0:
                renderer_hero.update_scene(plant.data, camera="hero_cam")
                _write_ppm(RUNTIME_TMP / f"m_{frame_idx:04d}.ppm", renderer_hero.render())
                frame_idx += 1
                if not cam_preview_saved and frame_idx == 22:
                    renderer_cam.update_scene(plant.data, camera="overhead_cam")
                    ov = renderer_cam.render()
                    renderer_cam.update_scene(plant.data, camera="wrist_cam")
                    wr = renderer_cam.render()
                    combo = np.concatenate([ov, wr], axis=1)
                    combo_ppm = RUNTIME_TMP / "dual_cam.ppm"
                    _write_ppm(combo_ppm, combo)
                    out_cams_png.parent.mkdir(parents=True, exist_ok=True)
                    subprocess.run(["ffmpeg", "-y", "-i", str(combo_ppm), str(out_cams_png)],
                                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    cam_preview_saved = True

    out_gif.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([
        "ffmpeg", "-y", "-framerate", "14", "-i", str(RUNTIME_TMP / "m_%04d.ppm"),
        "-vf", "fps=14,scale=600:-1:flags=lanczos,split[s0][s1];[s0]palettegen[p];[s1][p]paletteuse",
        str(out_gif),
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    runner.stop()
    print(f"Saved MuJoCo workbench GIF ({frame_idx} frames): {out_gif}")
    print(f"Saved dual-camera preview: {out_cams_png}")


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy Teleop & LeRobot Episode Recorder")
    p.add_argument("--port", help="PTY path (/dev/ttysXXX) or ESP32 serial port")
    p.add_argument("--out", type=Path, default=Path("datasets/armothy_workbench/episode_000.jsonl"))
    p.add_argument("--lerobot-root", type=Path, default=Path("datasets/armothy_workbench"),
                   help="LeRobot dataset root directory for Parquet + meta/ export")
    p.add_argument("--episode-index", type=int, default=0)
    p.add_argument("--demo-gif", action="store_true", help="Render 6-DOF MuJoCo workbench demo GIF (regular macOS terminal)")
    p.add_argument("--gif-out", type=Path, default=REPO_ROOT / ".armothy-runtime" / "tmp" / "armothy-mujoco-workbench.gif")
    p.add_argument("--cams-out", type=Path, default=REPO_ROOT / ".armothy-runtime" / "tmp" / "armothy-dual-cam-preview.png")
    args = p.parse_args()

    if args.demo_gif:
        render_workbench_demo_gif(args.gif_out, args.cams_out)
        return 0

    if not args.port:
        p.error("--port is required unless --demo-gif is specified")

    transport = SerialLineTransport(port=args.port, baudrate=460800, timeout_s=0.05)
    bridge = ArmothyEsp32Bridge(transport)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    degs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    grip_mm = 40.0
    print("Teleop connected. Enter: 'j1 j2 j3 j4 j5 j6 [grip_mm]' or 'q' to save & quit.")
    recorded = []
    try:
        bridge.clear_fault_and_rehome()
        bridge.set_following_error_enabled(False)
        bridge.set_enables(gravity_enabled=True, other_enabled=True)
        bridge.zero_axis("J1")
        bridge.zero_axis("J2")
        while True:
            raw = input("pose> ").strip()
            if raw.lower() in ("q", "quit", "exit"):
                break
            parts = [float(x) for x in raw.split()]
            if len(parts) not in (6, 7):
                print("Expected 6 joint degrees (+ optional gripper mm 0..40)")
                continue
            telem = bridge.poll_telemetry()
            obs_state = (
                [
                    round(math.degrees(ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].steps_to_angle(
                        telem.steps[k] if k < len(telem.steps) else 0
                    )), 3)
                    for k in range(6)
                ]
                + [round(telem.grip_mm, 2)]
                if telem is not None
                else degs + [grip_mm]
            )
            degs = parts[:6]
            if len(parts) == 7:
                grip_mm = max(0.0, min(40.0, parts[6]))
            steps = [ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].angle_to_steps(math.radians(degs[k])) for k in range(6)]
            bridge.move_all(steps, duration_ms=800)
            bridge.grip(grip_mm)
            recorded.append({
                "ts": time.time(),
                "obs_state": obs_state,
                "action_deg": degs,
                "action_grip_mm": grip_mm,
                "dt_ms": 800,
            })
    finally:
        transport.close()
    args.out.write_text("\n".join(json.dumps(r) for r in recorded) + "\n")
    print(f"Saved {len(recorded)} replay frames to {args.out}")
    if recorded:
        pq_path = export_lerobot_episode(args.lerobot_root, args.episode_index, recorded)
        print(f"Exported LeRobot Parquet dataset episode to {pq_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
