#!/usr/bin/env python3
"""Interactive Keyboard Teleop & LeRobot Episode Recorder (plus headless Workbench GIF demo).

Connects over Armothy's real C++17 firmware + MuJoCo PTY so every teleop command
passes through the exact MOVE_ALL + GRIP + safety limits used on physical hardware.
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
sys.path.insert(0, str(REPO_ROOT / "Control" / "sim"))

from esp32_bridge import ArmothyEsp32Bridge, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_UR_6DOF_JOINTS  # noqa: E402


def _write_ppm(path: Path, rgb) -> None:
    h, w, _ = rgb.shape
    with path.open("wb") as f:
        f.write(f"P6\n{w} {h}\n255\n".encode("ascii"))
        f.write(rgb.tobytes())


def render_workbench_demo_gif(out_gif: Path, out_cams_png: Path) -> None:
    """Run a real compiled-C++17 + MuJoCo 6-DOF workbench motion demo and save GIF + multi-cam PNG."""
    import subprocess
    import numpy as np  # type: ignore
    import mujoco  # type: ignore
    from run_sil import ArmothySilRunner

    runner = ArmothySilRunner(physics="mujoco", model_name="workbench", init_q1_deg=0.0, init_q2_deg=0.0)
    plant = runner.plant
    renderer_hero = mujoco.Renderer(plant.model, height=480, width=640)
    renderer_cam = mujoco.Renderer(plant.model, height=240, width=320)

    # Enable & zero J1/J2 in compiled C++17 firmware
    for cmd in ("ENABLE 1 1", "ZERO 0", "ZERO 1", "FERR 0 0", "FERR 1 0", "GRIP 40.0"):
        runner.fw.rx_line(cmd, 0, 0)

    # Smooth 6-DOF + Gripper showcase waypoints: (degs[6], grip_mm, duration_ms)
    waypoints = [
        ([0, 0, 0, 0, 0, 0], 40.0, 400),
        ([-35, 32, 55, 25, -20, 45], 40.0, 900),
        ([-35, 42, 68, 30, -20, 45], 4.0, 800),     # Close jaws over red vial
        ([25, 22, 42, 20, 30, -45], 4.0, 1000),     # Carry across workbench
        ([45, 36, 60, 28, 45, 0], 40.0, 900),       # Release over blue tray
        ([0, 0, 0, 0, 0, 0], 40.0, 900),            # Return upright
    ]

    tmp_dir = Path("/tmp/armothy_mj_frames")
    tmp_dir.mkdir(parents=True, exist_ok=True)
    for old_f in tmp_dir.glob("*.ppm"):
        old_f.unlink()

    frame_idx = 0
    cam_preview_saved = False
    sim_us = 0
    dt_us = 1000  # 1 ms step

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
                _write_ppm(tmp_dir / f"m_{frame_idx:04d}.ppm", renderer_hero.render())
                frame_idx += 1
                if not cam_preview_saved and frame_idx == 22:
                    renderer_cam.update_scene(plant.data, camera="overhead_cam")
                    ov = renderer_cam.render()
                    renderer_cam.update_scene(plant.data, camera="wrist_cam")
                    wr = renderer_cam.render()
                    combo = np.concatenate([ov, wr], axis=1)
                    combo_ppm = tmp_dir / "dual_cam.ppm"
                    _write_ppm(combo_ppm, combo)
                    out_cams_png.parent.mkdir(parents=True, exist_ok=True)
                    subprocess.run(["ffmpeg", "-y", "-i", str(combo_ppm), str(out_cams_png)],
                                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    cam_preview_saved = True

    out_gif.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([
        "ffmpeg", "-y", "-framerate", "14", "-i", str(tmp_dir / "m_%04d.ppm"),
        "-vf", "fps=14,scale=600:-1:flags=lanczos,split[s0][s1];[s0]palettegen[p];[s1][p]paletteuse",
        str(out_gif),
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    runner.stop()
    print(f"Saved MuJoCo workbench GIF ({frame_idx} frames): {out_gif}")
    print(f"Saved dual-camera preview: {out_cams_png}")


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy Teleop & Episode Recorder")
    p.add_argument("--port", help="PTY path (/dev/ttysXXX) or ESP32 serial port")
    p.add_argument("--out", type=Path, default=Path("datasets/armothy_workbench/episode_000.jsonl"))
    p.add_argument("--demo-gif", action="store_true", help="Render headless 6-DOF MuJoCo workbench demo GIF")
    args = p.parse_args()

    if args.demo_gif:
        render_workbench_demo_gif(
            REPO_ROOT / "Docs" / "media" / "armothy-mujoco-workbench.gif",
            REPO_ROOT / "Docs" / "media" / "armothy-dual-cam-preview.png",
        )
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
            degs = parts[:6]
            if len(parts) == 7:
                grip_mm = max(0.0, min(40.0, parts[6]))
            steps = [ARMOTHY_UR_6DOF_JOINTS[f"J{k+1}"].angle_to_steps(math.radians(degs[k])) for k in range(6)]
            bridge.move_all(steps, duration_ms=800)
            bridge.grip(grip_mm)
            recorded.append({"ts": time.time(), "action_deg": degs, "action_grip_mm": grip_mm, "dt_ms": 800})
    finally:
        transport.close()
    args.out.write_text("\n".join(json.dumps(r) for r in recorded) + "\n")
    print(f"Saved {len(recorded)} episode frames to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
