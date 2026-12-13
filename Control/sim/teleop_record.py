#!/usr/bin/env python3
"""Interactive Keyboard Teleop & LeRobot v3.0 Episode Recorder (plus Workbench GIF demo).

Connects over Armothy's real C++17 firmware + MuJoCo PTY (or physical ESP32 + Pi 5 GPIO)
so every teleop command passes through the exact MOVE_ALL + safety limits used on hardware.
Exports both replay JSONL and a LeRobot 0.7.0 (v3.0) dataset under datasets/armothy_workbench/
for Control/learning/train_act.sh.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import threading
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "Control" / "firmware"))
sys.path.insert(0, str(REPO_ROOT / "Control" / "sim"))

from esp32_bridge import ArmothyEsp32Bridge, Esp32Telemetry, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_UR_7DOF_JOINTS  # noqa: E402


RUNTIME_TMP = REPO_ROOT / ".armothy-runtime" / "tmp" / "armothy_mj_frames"
DEFAULT_VIAL_XYZ = (-0.16, -0.24, 0.025)
DEFAULT_TRAY_XYZ = (0.22, -0.24, 0.004)
ALL_AXES = ("J1", "J2", "J3", "J4", "J5", "J6", "J7")


def _write_ppm(path: Path, rgb) -> None:
    h, w, _ = rgb.shape
    with path.open("wb") as f:
        f.write(f"P6\n{w} {h}\n255\n".encode("ascii"))
        f.write(rgb.tobytes())


def check_bridge_replies(bridge: ArmothyEsp32Bridge, context: str, wait_s: float = 0.05) -> list[dict]:
    """Poll telemetry and drain replies, raising RuntimeError if the firmware reports an error."""
    if wait_s > 0:
        time.sleep(wait_s)
    bridge.poll_telemetry()
    replies = bridge.drain_replies()
    errs = [r for r in replies if r.get("type") == "err"]
    if errs:
        raise RuntimeError(f"Firmware error during {context}: {errs}")
    return replies


def poll_telemetry_required(
    bridge: ArmothyEsp32Bridge,
    attempts: int = 10,
    delay_s: float = 0.02,
) -> Esp32Telemetry:
    """Poll until telemetry arrives or raise RuntimeError (never fabricate zero state)."""
    for _ in range(max(1, attempts)):
        telem = bridge.poll_telemetry()
        if telem is not None:
            return telem
        time.sleep(delay_s)
    if bridge._telemetry is not None:
        return bridge._telemetry
    raise RuntimeError("ESP32 telemetry unavailable; aborting to preserve safety")


def compute_move_duration_ms(
    cur_steps: list[int],
    target_steps: list[int],
    min_ms: int = 400,
) -> int:
    """Compute a rest-to-rest MOVE_ALL duration in ms within all 7-axis speed/accel limits."""
    dur_s = max(0.05, min_ms / 1000.0)
    for k in range(7):
        cfg = ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"]
        dist = abs(int(target_steps[k]) - int(cur_steps[k]))
        if dist > 0:
            v_req = dist / (0.8 * cfg.max_step_rate_hz)
            a_req = math.sqrt(dist / (0.16 * cfg.step_rate_hz(cfg.max_accel_rad_s2)))
            dur_s = max(dur_s, v_req, a_req)
    return int(math.ceil(dur_s * 1000.0 * 1.15))


class _PingKeepAlive:
    """Background PING + telemetry poller so the 1000 ms ESP32 watchdog never trips during input()."""

    def __init__(self, bridge: ArmothyEsp32Bridge, lock: threading.Lock, interval_s: float = 0.25) -> None:
        self._bridge = bridge
        self._lock = lock
        self._interval_s = interval_s
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="teleop-ping-keepalive", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop_evt.wait(self._interval_s):
            with self._lock:
                try:
                    self._bridge.ping()
                    self._bridge.poll_telemetry()
                except Exception:
                    return

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)


def export_lerobot_episode(
    dataset_root: Path,
    episode_index: int,
    frames: list[dict[str, Any]],
    fps: int | None = None,
    task_text: str = "Transfer red vial to target tray on Armothy 7-DOF workbench",
    repo_id: str = "local/armothy_workbench",
) -> Path:
    """Write or append a LeRobot 0.7.0 (v3.0) episode via LeRobotDataset.create() / resume()."""
    import numpy as np  # type: ignore
    from lerobot.datasets.lerobot_dataset import LeRobotDataset  # type: ignore

    if not frames:
        raise ValueError("Cannot export empty episode")
    for i, frame in enumerate(frames):
        state = np.asarray(frame.get("obs_state"), dtype=float)
        if state.shape != (8,) or not np.isfinite(state).all() or not 0 <= state[7] <= 40:
            raise ValueError(f"Missing or invalid feedback at frame {i}")
    for camera in ("overhead_cam", "overhead_right_cam", "wrist_cam"):
        present = [frame.get(camera) is not None for frame in frames]
        if any(present) and not all(present):
            raise ValueError(f"Incomplete {camera} stream")

    if fps is None:
        ts_list = [float(fr["ts"]) for fr in frames if "ts" in fr]
        if len(ts_list) >= 2 and ts_list[-1] > ts_list[0]:
            est_fps = round((len(ts_list) - 1) / (ts_list[-1] - ts_list[0]))
            fps = max(1, int(est_fps))
        else:
            fps = 10

    has_overhead = all(fr.get("overhead_cam") is not None for fr in frames)
    has_right = all(fr.get("overhead_right_cam") is not None for fr in frames)
    has_wrist = all(fr.get("wrist_cam") is not None for fr in frames)
    default_env = list(DEFAULT_VIAL_XYZ) + list(DEFAULT_TRAY_XYZ)

    features: dict[str, dict[str, Any]] = {
        "observation.state": {
            "dtype": "float32",
            "shape": (8,),
            "names": ["j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg", "j7_deg", "grip_mm"],
        },
        "observation.environment_state": {
            "dtype": "float32",
            "shape": (6,),
            "names": ["vial_x", "vial_y", "vial_z", "tray_x", "tray_y", "tray_z"],
        },
        "action": {
            "dtype": "float32",
            "shape": (8,),
            "names": ["j1_deg", "j2_deg", "j3_deg", "j4_deg", "j5_deg", "j6_deg", "j7_deg", "grip_mm"],
        },
    }
    if has_overhead:
        h, w, _ = np.asarray(frames[0]["overhead_cam"]).shape
        features["observation.images.overhead_cam"] = {
            "dtype": "image",
            "shape": (h, w, 3),
            "names": ["height", "width", "channels"],
        }
    if has_right:
        features["observation.images.overhead_right_cam"] = dict(features["observation.images.overhead_cam"])
    if has_wrist:
        h, w, _ = np.asarray(frames[0]["wrist_cam"]).shape
        features["observation.images.wrist_cam"] = {
            "dtype": "image",
            "shape": (h, w, 3),
            "names": ["height", "width", "channels"],
        }

    info_path = dataset_root / "meta" / "info.json"
    if info_path.exists():
        dataset = LeRobotDataset.resume(repo_id=repo_id, root=dataset_root)
    else:
        dataset = LeRobotDataset.create(
            repo_id=repo_id,
            fps=int(fps),
            features=features,
            root=dataset_root,
            robot_type="armothy_ur_coaxial_7dof",
            use_videos=False,
        )

    for fr in frames:
        obs_state = np.asarray(fr["obs_state"], dtype=np.float32)
        action = np.asarray(
            list(fr["action_deg"]) + [fr["action_grip_mm"]],
            dtype=np.float32,
        )
        env_state = np.asarray(fr.get("env_state", default_env), dtype=np.float32)
        frame_dict: dict[str, Any] = {
            "observation.state": obs_state,
            "observation.environment_state": env_state,
            "action": action,
            "task": task_text,
        }
        if has_overhead:
            frame_dict["observation.images.overhead_cam"] = np.asarray(fr["overhead_cam"], dtype=np.uint8)
        if has_right:
            frame_dict["observation.images.overhead_right_cam"] = np.asarray(fr["overhead_right_cam"], dtype=np.uint8)
        if has_wrist:
            frame_dict["observation.images.wrist_cam"] = np.asarray(fr["wrist_cam"], dtype=np.uint8)
        dataset.add_frame(frame_dict)

    dataset.save_episode()
    dataset.finalize()
    return dataset_root


def compute_workbench_pick_place_waypoints(
    vial_xyz: tuple[float, float, float] = DEFAULT_VIAL_XYZ,
    tray_xyz: tuple[float, float, float] = DEFAULT_TRAY_XYZ,
) -> list[tuple[list[float], float]]:
    """Compute 7-DOF IK waypoints (degs, grip_mm) for picking vial_red and placing on target_tray."""
    vx, vy, vz = vial_xyz
    tx, ty, tz = tray_xyz
    # Use the compiled workbench chain, including the eccentric J3 and v22 wrist.
    import numpy as np
    import mujoco as mj
    from run_sil import MuJoCoPlant
    plant = MuJoCoPlant(0,0,model_name='workbench')
    m,d = plant.model,plant.data
    tip = m.site('tcp_site').id
    jp,jr = np.zeros((2,3,m.nv))
    lo,hi = m.jnt_range[:7].T
    def solve(target, seed):
        q = np.asarray(seed).copy()
        for _ in range(240):
            d.qpos[:7] = q
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
            R = d.body('j7_tool').xmat.reshape(3,3)
            xyz = d.body('j7_tool').xpos+R@m.site_pos[tip]
            err = target-xyz
            # Keep the gripper top above the jaws and preserve horizontal closure.
            angle = .75
            goal = np.array([[1.,0,0],[0,np.cos(angle),-np.sin(angle)],[0,np.sin(angle),np.cos(angle)]])
            turn = np.cross(R.T,goal.T).sum(axis=0)*.5
            if np.linalg.norm(err)<.00012 and np.linalg.norm(R-goal)<.01:
                return q
            mj.mj_jac(m,d,jp,jr,xyz,m.site_bodyid[tip])
            J = np.vstack((jp[:,:7],.1*jr[:,:7]))
            dq = J.T @ np.linalg.solve(J@J.T+.0001*np.eye(6),np.r_[err,.1*turn])
            q = np.clip(q+np.clip(dq,-.17,.17),lo,hi)
        raise ValueError('Unreachable workbench pose')
    def approach(x,y,z,low,side):
        rng = np.random.default_rng(137)
        for seed in [np.radians([side*70,55,0,90,20,-60,0]),*rng.uniform(lo,hi,(50,7))]:
            try:
                high = solve(np.array([x,y,z]),seed)
                close = solve(np.array([x,y,low]),high)
            except ValueError:
                continue
            for q in np.linspace(high,close,9):
                d.qpos[:7] = q
                mj.mj_forward(m,d)
                if any(m.geom(i).group[0]==3 for i in d.contact.geom.ravel()):
                    break
            else:
                return high,close
        raise ValueError('No clear approach in the workbench model')
    q_vh,q_vg = approach(vx,vy,vz+.095,vz+.015,-1)
    q_th,q_tp = approach(tx,ty,tz+.115,tz+.042,1)

    def _deg(q: list[float]) -> list[float]:
        return [round(math.degrees(v), 2) for v in q]

    return [
        ([0.0] * 7, 40.0),
        (_deg(q_vh), 40.0),   # hover over vial_red
        (_deg(q_vg), 40.0),   # descend to vial_red
        (_deg(q_vg), 16.0),   # close gripper on vial_red
        (_deg(q_vh), 16.0),   # lift vial_red
        (_deg(q_th), 16.0),   # move over target_tray
        (_deg(q_tp), 16.0),   # lower onto target_tray
        (_deg(q_tp), 40.0),   # release vial_red
        (_deg(q_th), 40.0),   # retract above tray
        ([0.0] * 7, 40.0),    # return home
    ]


def check_vial_jaw_contacts(model, data, target_geom="vial_red_geom") -> list[tuple[str, str]]:
    """Return active MuJoCo contacts between jaw_l/jaw_r and the scored object."""
    import mujoco  # type: ignore

    hits: list[tuple[str, str]] = []
    for idx in range(data.ncon):
        c = data.contact[idx]
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1) or ""
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2) or ""
        pair = (g1, g2)
        if (target_geom in pair) and ("jaw_l" in pair or "jaw_r" in pair):
            hits.append(pair)
    return hits


def get_vial_qpos(model, data) -> tuple[float, float, float]:
    """Read vial_red freejoint XYZ from MuJoCo data.qpos."""
    import mujoco  # type: ignore

    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "vial_red_free")
    adr = int(model.jnt_qposadr[jid])
    return (float(data.qpos[adr]), float(data.qpos[adr + 1]), float(data.qpos[adr + 2]))


def render_workbench_demo_gif(out_gif: Path, out_cams_png: Path) -> None:
    """Run a real compiled-C++17 + MuJoCo 7-DOF workbench motion demo and save GIF + multi-cam PNG."""
    import numpy as np  # type: ignore
    import mujoco  # type: ignore
    from run_sil import ArmothySilRunner

    runner = ArmothySilRunner(
        physics="mujoco", model_name="workbench", init_q1_deg=0.0, init_q2_deg=0.0, use_pty=False
    )
    plant = runner.plant
    tr = runner.open_transport()
    renderer_hero = mujoco.Renderer(plant.model, height=480, width=640)
    renderer_cam = mujoco.Renderer(plant.model, height=240, width=320)

    for cmd in (
        "ENABLE 1 1",
        "ZERO 0", "ZERO 1", "ZERO 2", "ZERO 3", "ZERO 4", "ZERO 5", "ZERO 6",
        "FERR 0 0", "FERR 1 0",
        "GRIP 40.0",
    ):
        tr.write_line(cmd)
        runner.step_once(1000)
    tr.read_pending_lines()

    vial_init = get_vial_qpos(plant.model, plant.data)
    tray_id = mujoco.mj_name2id(plant.model, mujoco.mjtObj.mjOBJ_GEOM, "target_tray")
    tray_pos = tuple(float(v) for v in plant.data.geom_xpos[tray_id])
    waypoints = compute_workbench_pick_place_waypoints(vial_xyz=vial_init, tray_xyz=tray_pos)

    RUNTIME_TMP.mkdir(parents=True, exist_ok=True)
    for old_f in RUNTIME_TMP.glob("*.ppm"):
        old_f.unlink()

    frame_idx = 0
    cam_preview_saved = False
    cur_steps = [0] * 7
    grasp_contacts_seen: list[tuple[str, str]] = []
    max_vial_z = vial_init[2]

    for wp_idx, (degs, grip_mm) in enumerate(waypoints):
        steps = [
            ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].angle_to_steps(math.radians(degs[k]))
            for k in range(7)
        ]
        dur_ms = compute_move_duration_ms(cur_steps, steps, min_ms=500)
        extra_ms = 2600 if wp_idx in (3, 7) else 300
        tr.write_line("MOVE_ALL " + " ".join(map(str, steps)) + f" {dur_ms}")
        tr.write_line(f"GRIP {grip_mm:.1f}")
        cur_steps = steps

        for ms in range(dur_ms + extra_ms):
            if ms % 200 == 0:
                tr.write_line("PING")
            runner.step_once(1000)
            contacts = check_vial_jaw_contacts(plant.model, plant.data)
            if contacts:
                grasp_contacts_seen.extend(contacts)
            vpos = get_vial_qpos(plant.model, plant.data)
            if vpos[2] > max_vial_z:
                max_vial_z = vpos[2]

            if ms % 80 == 0:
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
                    subprocess.run(
                        ["ffmpeg", "-y", "-i", str(combo_ppm), str(out_cams_png)],
                        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    )
                    cam_preview_saved = True

        replies = tr.read_pending_lines()
        errs = [ln for ln in replies if '"err"' in ln]
        if errs:
            raise RuntimeError(f"Firmware error at demo waypoint {wp_idx}: {errs}")

    vial_final = get_vial_qpos(plant.model, plant.data)
    tray_dist_xy = math.hypot(vial_final[0] - tray_pos[0], vial_final[1] - tray_pos[1])
    print(
        f"Demo grasp check: jaw_contacts={len(grasp_contacts_seen)}, "
        f"max_vial_z={max_vial_z:.4f}m, final_vial={tuple(round(v, 4) for v in vial_final)}, "
        f"tray_xy_dist={tray_dist_xy:.4f}m"
    )

    out_gif.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            "ffmpeg", "-y", "-framerate", "14", "-i", str(RUNTIME_TMP / "m_%04d.ppm"),
            "-vf", "fps=14,scale=600:-1:flags=lanczos,split[s0][s1];[s0]palettegen[p];[s1][p]paletteuse",
            str(out_gif),
        ],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    runner.stop()
    print(f"Saved MuJoCo workbench GIF ({frame_idx} frames): {out_gif}")
    print(f"Saved dual-camera preview: {out_cams_png}")


def _capture_mujoco_obs(plant, renderer_cam) -> tuple[list[float], Any, Any, Any]:
    """Capture environment_state and all three camera previews at one pose."""
    import mujoco  # type: ignore

    vial_pos = get_vial_qpos(plant.model, plant.data)
    tray_id = mujoco.mj_name2id(plant.model, mujoco.mjtObj.mjOBJ_GEOM, "target_tray")
    tray_pos = tuple(float(v) for v in plant.data.geom_xpos[tray_id])
    env_state = list(vial_pos) + list(tray_pos)

    from vision_inputs import CAMERAS, preview_images
    views = preview_images(plant, renderer_cam, CAMERAS)
    return env_state, views["overhead_cam"], views["overhead_right_cam"], views["wrist_cam"]


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy 7-DOF Teleop & LeRobot v3.0 Episode Recorder")
    p.add_argument("--port", help="PTY path (/dev/ttysXXX) or ESP32 serial port (/dev/ttyUSB0)")
    p.add_argument("--out", type=Path, default=Path("datasets/armothy_workbench/episode_000.jsonl"))
    p.add_argument("--lerobot-root", type=Path, default=Path("datasets/armothy_workbench"),
                   help="LeRobot v3.0 dataset root directory")
    p.add_argument("--repo-id", default="local/armothy_workbench", help="LeRobot dataset repo_id")
    p.add_argument("--episode-index", type=int, default=0)
    p.add_argument("--fps", type=int, default=10, help="Fixed-rate recording tick frequency (Hz)")
    p.add_argument("--sim-unsafe-zero", action="store_true",
                   help="SIL ONLY: disable following-error protection and zero all 7 axes in place")
    p.add_argument("--pi5-gpio", action="store_true",
                   help="Force Pi5GpioController for gripper commands (auto-enabled when grip_owned_by_pi5=True)")
    p.add_argument("--allow-mock-pi5", action="store_true",
                   help="Allow MockGpioBackend when Pi 5 GPIO hardware is unavailable (for host testing)")
    p.add_argument("--capture-mujoco-cams", action="store_true",
                   help="Render both overhead cameras and the hand camera during teleop")
    p.add_argument("--workbench-sensors", type=Path,
                   help="Offline workbench dataset directory. No serial connection.")
    p.add_argument("--oh4-rgb", action="store_true", help="Use OH4 overhead and H4 macro in offline workbench export")
    p.add_argument("--feedback-jsonl", type=Path, help="Replay recorded feedback instead of the physics demo")
    p.add_argument("--wrist-profile", help="Offline optics trial, e.g. h3-36-folded or h3-36-folded-oh3-oblique")
    p.add_argument("--demo-gif", action="store_true", help="Render 7-DOF MuJoCo workbench demo GIF")
    p.add_argument("--gif-out", type=Path, default=REPO_ROOT / ".armothy-runtime" / "tmp" / "armothy-mujoco-workbench.gif")
    p.add_argument("--cams-out", type=Path, default=REPO_ROOT / ".armothy-runtime" / "tmp" / "armothy-dual-cam-preview.png")
    args = p.parse_args()
    if args.oh4_rgb and not args.workbench_sensors:
        p.error("--oh4-rgb requires --workbench-sensors")
    if args.workbench_sensors:
        from workbench_vision import export_episode, WRIST_PROFILES, FOLDS, H4_MACRO
        if args.wrist_profile is None:
            args.wrist_profile = H4_MACRO
            args.oh4_rgb = True
        if args.oh4_rgb:
            if args.wrist_profile not in (None,H4_MACRO):
                p.error("OH4 requires the H4 macro profile")
            args.wrist_profile = H4_MACRO
        profiles = (*WRIST_PROFILES, *FOLDS)
        if args.wrist_profile is not None and args.wrist_profile not in profiles:
            p.error("Choose a wrist profile from " + ", ".join(profiles))
        frames = None
        if args.feedback_jsonl:
            frames = [json.loads(line) for line in args.feedback_jsonl.read_text().splitlines() if line.strip()]
        export_episode(args.workbench_sensors, frames, wrist_profile=args.wrist_profile or 'standard',
                       rgb_oh4=args.oh4_rgb)
        return 0
    if args.wrist_profile is not None:
        p.error("--wrist-profile requires --workbench-sensors")
    if args.feedback_jsonl:
        p.error("--feedback-jsonl requires --workbench-sensors")

    if args.demo_gif:
        render_workbench_demo_gif(args.gif_out, args.cams_out)
        return 0

    if not args.port:
        p.error("--port is required unless --demo-gif is specified")

    transport = SerialLineTransport(port=args.port, baudrate=460800, timeout_s=0.05)
    bridge = ArmothyEsp32Bridge(transport, ARMOTHY_UR_7DOF_JOINTS)
    bridge_lock = threading.Lock()
    keepalive = _PingKeepAlive(bridge, bridge_lock, interval_s=0.25)
    pi5_ctrl = None
    mj_plant = None
    mj_renderer = None

    if args.capture_mujoco_cams:
        import mujoco  # type: ignore
        from run_sil import MuJoCoPlant

        mj_plant = MuJoCoPlant(init_q1_rad=0.0, init_q2_rad=0.0, model_name="workbench")
        mj_renderer = mujoco.Renderer(mj_plant.model, height=240, width=320, max_geom=3000)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    degs = [0.0] * 7
    grip_mm = 40.0
    print("Teleop connected. Enter: 'j1 j2 j3 j4 j5 j6 j7 [grip_mm]' or 'q' to save & quit.")
    recorded: list[dict[str, Any]] = []
    tick_s = 1.0 / max(1, args.fps)

    try:
        with bridge_lock:
            bridge.clear_fault_and_rehome()
            check_bridge_replies(bridge, "clear_fault_and_rehome")
            if args.sim_unsafe_zero:
                bridge.set_following_error_enabled(False)
                check_bridge_replies(bridge, "set_following_error_enabled")
            bridge.set_enables(gravity_enabled=True, other_enabled=True)
            check_bridge_replies(bridge, "set_enables")
            for axis in ALL_AXES:
                bridge.zero_axis(axis)
                check_bridge_replies(bridge, f"zero_axis({axis})", wait_s=0.02)
            telem = poll_telemetry_required(bridge)

            if args.pi5_gpio or telem.grip_owned_by_pi5:
                from pi5_gpio import Pi5GpioController  # noqa: E402

                pi5_ctrl = Pi5GpioController(require_hardware=not args.allow_mock_pi5)

        keepalive.start()
        t_ep_start = time.monotonic()

        while True:
            raw = input("pose> ").strip()
            if raw.lower() in ("q", "quit", "exit"):
                break
            if not raw:
                continue
            try:
                parts = [float(x) for x in raw.split()]
            except ValueError:
                print("Invalid number; expected 7 joint degrees (+ optional gripper mm 0..40)")
                continue
            if len(parts) not in (7, 8):
                print("Expected 7 joint degrees (+ optional gripper mm 0..40)")
                continue

            degs = parts[:7]
            if len(parts) == 8:
                grip_mm = max(0.0, min(40.0, parts[7]))

            with bridge_lock:
                telem = poll_telemetry_required(bridge)
                cur_steps = list(telem.steps[:7]) if len(telem.steps) >= 7 else [0] * 7
                target_steps = [
                    ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].angle_to_steps(math.radians(degs[k]))
                    for k in range(7)
                ]
                dur_ms = compute_move_duration_ms(cur_steps, target_steps, min_ms=800)
                bridge.move_all(target_steps, duration_ms=dur_ms)
                if pi5_ctrl is not None:
                    pi5_ctrl.set_gripper_mm(grip_mm)
                else:
                    bridge.grip(grip_mm)
                check_bridge_replies(bridge, "move_all+grip", wait_s=0.02)

            # Record fixed-rate ticks across the commanded motion with real monotonic timestamps
            num_ticks = max(1, int(round((dur_ms / 1000.0) / tick_s)))
            for _ in range(num_ticks):
                t_tick = time.monotonic()
                with bridge_lock:
                    telem = poll_telemetry_required(bridge)
                    if pi5_ctrl is not None:
                        obs_grip = float(pi5_ctrl.snapshot().gripper_opening_mm)
                    elif telem.grip_mm is not None:
                        obs_grip = float(telem.grip_mm)
                    else:
                        raise RuntimeError("Gripper telemetry unavailable from both ESP32 and Pi 5 GPIO")
                    obs_degs = [
                        round(math.degrees(ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].steps_to_angle(telem.steps[k])), 3)
                        for k in range(7)
                    ]

                frame_entry: dict[str, Any] = {
                    "ts": t_tick - t_ep_start,
                    "obs_state": obs_degs + [round(obs_grip, 2)],
                    "action_deg": list(degs),
                    "action_grip_mm": grip_mm,
                    "dt_ms": int(round(tick_s * 1000)),
                    "env_state": list(DEFAULT_VIAL_XYZ) + list(DEFAULT_TRAY_XYZ),
                }
                if mj_plant is not None and mj_renderer is not None:
                    mj_plant.set_preview_feedback(frame_entry["obs_state"])
                    env_s, ov, right, wr = _capture_mujoco_obs(mj_plant, mj_renderer)
                    frame_entry["overhead_right_cam"] = right
                    frame_entry["env_state"] = env_s
                    frame_entry["overhead_cam"] = ov
                    frame_entry["wrist_cam"] = wr

                recorded.append(frame_entry)
                elapsed = time.monotonic() - t_tick
                if elapsed < tick_s:
                    time.sleep(tick_s - elapsed)
    finally:
        keepalive.stop()
        if pi5_ctrl is not None:
            pi5_ctrl.close()
        transport.close()

    jsonl_lines = [
        json.dumps({k: v for k, v in r.items() if k not in ("overhead_cam", "overhead_right_cam", "wrist_cam")})
        for r in recorded
    ]
    args.out.write_text("\n".join(jsonl_lines) + ("\n" if jsonl_lines else ""))
    print(f"Saved {len(recorded)} replay frames to {args.out}")
    if recorded:
        ds_path = export_lerobot_episode(
            args.lerobot_root,
            args.episode_index,
            recorded,
            fps=args.fps,
            repo_id=args.repo_id,
        )
        print(f"Exported LeRobot v3.0 dataset episode to {ds_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
