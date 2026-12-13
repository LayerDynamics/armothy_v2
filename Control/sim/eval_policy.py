#!/usr/bin/env python3
"""Closed-loop ACT / ONNX policy evaluator for Armothy 7-DOF (SIL MuJoCo PTY or Pi 5 Daemon).

Supports:
  - Unified Pi 5 daemon mode (--portal-url http://armothy.local:8080): drives the
    full 7-DOF arm + Pi 5 ULN2003 gripper with all safety limits intact (never disables
    following-error or homing on physical hardware).
  - Direct SIL / serial PTY mode (--port /dev/ttysXXX): drives the compiled C++17 firmware,
    routing gripper commands to Pi5GpioController whenever grip_owned_by_pi5=True.
  - PyTorch LeRobot 0.7.0 ACTPolicy (--checkpoint) with make_pre_post_processors normalization
    and required observation.images.* / observation.environment_state inputs, or ONNX Runtime
    (--onnx) for CPU inference on the 8 GB Raspberry Pi 5.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "Control" / "firmware"))
sys.path.insert(0, str(REPO_ROOT / "Control" / "sim"))

from esp32_bridge import ArmothyEsp32Bridge, Esp32Telemetry, SerialLineTransport  # noqa: E402
from joints import ARMOTHY_UR_7DOF_JOINTS  # noqa: E402


DEFAULT_ENV_STATE = [-0.16, -0.24, 0.025, 0.22, -0.24, 0.004]


def validate_action(
    current_degs: list[float],
    target_degs: list[float],
    grip_mm: float,
    duration_ms: int,
) -> tuple[list[float], float]:
    """Validate predicted 7-DOF target against soft joint limits, velocity limits, and gripper bounds."""
    if len(current_degs) != 7 or len(target_degs) != 7:
        raise ValueError("validate_action requires 7 current and 7 target joint angles")
    if duration_ms <= 0:
        raise ValueError("duration_ms must be positive")
    if not math.isfinite(grip_mm) or not (0.0 <= grip_mm <= 40.0):
        raise ValueError(f"Predicted gripper opening {grip_mm} mm outside [0.0, 40.0]")

    dt_s = duration_ms / 1000.0
    validated_degs: list[float] = []
    for k in range(7):
        cfg = ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"]
        cur_deg = float(current_degs[k])
        tgt_deg = float(target_degs[k])
        if not (math.isfinite(cur_deg) and math.isfinite(tgt_deg)):
            raise ValueError(f"{cfg.name}: non-finite joint angle")
        tgt_rad = math.radians(tgt_deg)
        cfg.check_target(tgt_rad)
        vel_rad_s = abs(tgt_rad - math.radians(cur_deg)) / dt_s
        if vel_rad_s > cfg.max_speed_rad_s:
            raise ValueError(
                f"{cfg.name}: predicted velocity {math.degrees(vel_rad_s):.1f} deg/s "
                f"exceeds limit {math.degrees(cfg.max_speed_rad_s):.1f} deg/s"
            )
        validated_degs.append(tgt_deg)
    return validated_degs, float(grip_mm)


class _PortalClient:
    """Drives the unified Pi 5 controller daemon over HTTP without disabling safety limits."""

    def __init__(self, portal_url: str, token: str | None = None, env_state: list[float] | None = None,
                 vision=None) -> None:
        import httpx
        self.vision = vision

        headers = {"X-Client-Id": "armothy-policy-eval"}
        if token:
            headers["X-Armothy-Token"] = token
        self._http = httpx.Client(base_url=portal_url.rstrip("/"), timeout=5.0, headers=headers)
        if vision is None:
            self._http.post("/api/lease/acquire", json={"client_id": "armothy-policy-eval", "force": False}).raise_for_status()
        self._env_state = list(env_state) if env_state is not None else list(DEFAULT_ENV_STATE)

    def read_state(self) -> list[float]:
        snap = self._http.get("/api/state").json()
        if snap.get("fault_hold"):
            raise RuntimeError(f"Robot entered FAULT_HOLD: {snap.get('fault')}")
        degs = [float(v) for v in snap.get("joints_7dof_deg", [])]
        if len(degs) != 7:
            raise RuntimeError(f"Expected 7 joint angles from portal, got {len(degs)}")
        grip_mm = snap.get("gripper", {}).get("opening_mm")
        if grip_mm is None:
            raise RuntimeError("Policy observation requires a gripper position")
        return degs + [float(grip_mm)]

    def read_env_state(self) -> list[float]:
        return list(self._env_state)

    def read_images(self, camera_keys: list[str], state_degs: list[float] | None = None) -> dict[str, Any]:
        from vision_inputs import images
        if self.vision is None:
            raise RuntimeError("Camera policy requires --vision-input and --vision-clock")
        return images(self.vision.read(), camera_keys)

    def send_action(self, degs: list[float], grip_mm: float, duration_ms: int) -> None:
        if self.vision is not None:
            print(json.dumps(dict(observation_only=True, predicted_joints=degs, predicted_grip=grip_mm)))
            return
        self._http.post("/api/move-all", json={"degs": degs, "duration_ms": duration_ms}).raise_for_status()
        self._http.post("/api/gripper", json={"opening_mm": max(0.0, min(40.0, grip_mm))}).raise_for_status()

    def close(self) -> None:
        if self.vision is not None:
            self._http.close()
            return
        try:
            self._http.post("/api/lease/release", json={"client_id": "armothy-policy-eval"})
        except Exception:
            pass
        self._http.close()


class _DirectPtyClient:
    """Drives the SIL C++17 firmware + MuJoCo PTY (or direct serial + Pi 5 GPIO)."""

    def __init__(
        self,
        port: str,
        sim_unsafe_zero: bool = False,
        pi5_gpio: Any = None,
        use_pi5_gpio: bool = False,
        allow_mock_pi5: bool = False,
        capture_mujoco_cams: bool = False,
        env_state: list[float] | None = None,
    ) -> None:
        self._transport = SerialLineTransport(port=port, baudrate=460800, timeout_s=0.05)
        self._bridge = ArmothyEsp32Bridge(self._transport, ARMOTHY_UR_7DOF_JOINTS)
        self._pi5_ctrl = pi5_gpio
        self._owns_pi5 = False
        self._use_pi5_gpio = use_pi5_gpio
        self._allow_mock_pi5 = allow_mock_pi5
        self._env_state = list(env_state) if env_state is not None else list(DEFAULT_ENV_STATE)
        self._mj_plant = None
        self._mj_renderer = None

        if capture_mujoco_cams:
            import mujoco  # type: ignore
            from run_sil import MuJoCoPlant

            self._mj_plant = MuJoCoPlant(init_q1_rad=0.0, init_q2_rad=0.0, model_name="workbench")
            self._mj_renderer = mujoco.Renderer(self._mj_plant.model, height=240, width=320, max_geom=3000)

        if sim_unsafe_zero:
            self._bridge.clear_fault_and_rehome()
            self._bridge.set_following_error_enabled(False)
            self._bridge.set_enables(gravity_enabled=True, other_enabled=True)
            for j_name in ("J1", "J2", "J3", "J4", "J5", "J6", "J7"):
                self._bridge.zero_axis(j_name)
            time.sleep(0.05)
            self._bridge.poll_telemetry()
            errs = [r for r in self._bridge.drain_replies() if r.get("type") == "err"]
            if errs:
                raise RuntimeError(f"Firmware error during --sim-unsafe-zero setup: {errs}")

    def _ensure_pi5(self, telem: Esp32Telemetry) -> None:
        if self._pi5_ctrl is None and (self._use_pi5_gpio or telem.grip_owned_by_pi5):
            from pi5_gpio import Pi5GpioController  # noqa: E402

            self._pi5_ctrl = Pi5GpioController(require_hardware=not self._allow_mock_pi5)
            self._owns_pi5 = True

    def _poll_required(self) -> Esp32Telemetry:
        for _ in range(5):
            telem = self._bridge.poll_telemetry()
            if telem is not None:
                return telem
            time.sleep(0.01)
        if self._bridge._telemetry is not None:
            return self._bridge._telemetry
        raise RuntimeError("ESP32 telemetry unavailable; aborting policy step to hold position")

    def read_state(self) -> list[float]:
        telem = self._poll_required()
        if telem.fault_hold:
            raise RuntimeError(f"ESP32 entered FAULT_HOLD: {telem.fault}")
        self._ensure_pi5(telem)
        if self._pi5_ctrl is not None:
            grip_mm = float(self._pi5_ctrl.snapshot().gripper_opening_mm)
        elif telem.grip_mm is not None:
            grip_mm = float(telem.grip_mm)
        else:
            raise RuntimeError("Policy observation requires Pi 5 gripper telemetry")

        if len(telem.steps) < 7:
            raise RuntimeError(f"Expected 7-axis telemetry steps, got {len(telem.steps)}")
        return [
            math.degrees(ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].steps_to_angle(telem.steps[k]))
            for k in range(7)
        ] + [grip_mm]

    def read_env_state(self) -> list[float]:
        return list(self._env_state)

    def read_images(self, camera_keys: list[str], state_degs: list[float] | None = None) -> dict[str, Any]:
        if self._mj_plant is None or self._mj_renderer is None:
            raise RuntimeError(
                f"Policy requires camera inputs {camera_keys}; pass --capture-mujoco-cams for MuJoCo rendering"
            )
        self._mj_plant.set_preview_feedback(state_degs)

        from vision_inputs import preview_images
        return preview_images(self._mj_plant, self._mj_renderer, camera_keys)

    def send_action(self, degs: list[float], grip_mm: float, duration_ms: int) -> None:
        steps = [
            ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].angle_to_steps(math.radians(degs[k]))
            for k in range(7)
        ]
        self._bridge.move_all(steps, duration_ms=duration_ms)
        if self._pi5_ctrl is not None:
            self._pi5_ctrl.set_gripper_mm(grip_mm)
        else:
            self._bridge.grip(grip_mm)
        self._bridge.ping()

    def close(self) -> None:
        if self._mj_renderer is not None:
            self._mj_renderer.close()
            self._mj_renderer = None
        if self._owns_pi5 and self._pi5_ctrl is not None:
            self._pi5_ctrl.close()
        self._transport.close()


def replay_episode(client, episode_jsonl: Path, speed_scale: float = 1.0) -> None:
    lines = [json.loads(ln) for ln in episode_jsonl.read_text().splitlines() if ln.strip()]
    print(f"Replaying {len(lines)} frames from {episode_jsonl}...")
    for frame in lines:
        cur_state = client.read_state()
        degs = [float(v) for v in frame["action_deg"]]
        grip_mm = float(frame.get("action_grip_mm", 40.0))
        dur_ms = max(50, int(frame.get("dt_ms", 200) / max(0.1, speed_scale)))
        degs, grip_mm = validate_action(cur_state[:7], degs, grip_mm, dur_ms)
        client.send_action(degs, grip_mm, dur_ms)
        time.sleep(dur_ms * 1e-3)
    print("Episode replay complete.")


def vision_feed(record, state, names):
    import numpy as np
    from vision_inputs import images, features
    requested = [n for n in names if n.startswith('observation.images.')]
    feed = {'observation.state':state}
    for key, arr in images(record,requested).items():
        feed[key] = arr.transpose(2,0,1)[None].astype(np.float32)/255
    for key, arr in features(record).items():
        feed[key] = arr[None]
    required = {'observation.images.'+s for s in ('overhead_cam','overhead_right_cam','wrist_cam')}
    if 'overhead_rgb8' in record or record.get('rgb_required',False):
        required.add('observation.images.oh4_rgb')
    if set(names) != set(feed) or set(requested) != required:
        raise ValueError('Multisensor model must consume all configured cameras, state and all calibrated vision tensors')
    return feed


def eval_onnx(client, onnx_path: Path, steps_count: int = 100, dt_ms: int = 100) -> None:
    """Run lightweight CPU ONNX policy inference (suitable for 8 GB Raspberry Pi 5)."""
    import numpy as np  # type: ignore
    import onnxruntime as ort  # type: ignore

    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    print(f"Running ONNX policy {onnx_path} on CPU for {steps_count} steps...")
    for _ in range(steps_count):
        cur_state = client.read_state()
        state = np.asarray([cur_state], dtype=np.float32)
        feed = {in_name:state}
        if getattr(client,'vision',None) is not None:
            feed = vision_feed(client.vision.read(),state,[i.name for i in sess.get_inputs()])
        out = sess.run(None, feed)[0][0]
        degs = [float(out[k]) for k in range(7)]
        grip_mm = max(0.0, min(40.0, float(out[7]) if len(out) > 7 else 40.0))
        degs, grip_mm = validate_action(cur_state[:7], degs, grip_mm, dt_ms)
        client.send_action(degs, grip_mm, dt_ms)
        time.sleep(dt_ms * 1e-3)
    print("ONNX evaluation complete.")


def eval_checkpoint(
    client,
    checkpoint: Path,
    device_name: str = "mps",
    steps_count: int = 100,
    dt_ms: int = 100,
) -> None:
    """Run closed-loop LeRobot 0.7.0 ACT policy inference on MPS or CPU with pre/post processors."""
    import torch  # type: ignore
    from lerobot.policies.act.modeling_act import ACTPolicy  # type: ignore
    from lerobot.policies.factory import make_pre_post_processors  # type: ignore

    device = torch.device(
        device_name
        if (device_name != "mps" or torch.backends.mps.is_available())
        else "cpu"
    )
    policy = ACTPolicy.from_pretrained(str(checkpoint))
    policy.to(device)
    policy.eval()
    policy.reset()
    preprocessor, postprocessor = make_pre_post_processors(
        policy.config, pretrained_path=str(checkpoint)
    )

    image_keys = list(policy.config.image_features.keys()) if policy.config.image_features else []
    needs_env_state = policy.config.env_state_feature is not None
    if getattr(client,'vision',None) is not None and (not image_keys or needs_env_state):
        raise ValueError('Vision ACT requires image inputs and cannot use a simulated environment state')

    print(f"Running closed-loop ACT checkpoint {checkpoint} on {device} for {steps_count} steps...")
    with torch.no_grad():
        for _ in range(steps_count):
            state = client.read_state()
            obs: dict[str, Any] = {
                "observation.state": torch.tensor([state], dtype=torch.float32, device=device)
            }
            if needs_env_state:
                env_state = client.read_env_state()
                obs["observation.environment_state"] = torch.tensor(
                    [env_state], dtype=torch.float32, device=device
                )
            if image_keys:
                imgs = client.read_images(image_keys, state_degs=state)
                for key in image_keys:
                    arr = imgs[key]
                    if getattr(client,'vision',None) is not None:
                        import cv2
                        channels,h,w = policy.config.image_features[key].shape
                        if channels != 3 or arr.shape[0]*w != arr.shape[1]*h:
                            raise ValueError('Image geometry differs from training calibration')
                        if arr.shape[:2] != (h,w):
                            arr = cv2.resize(arr,(w,h),interpolation=cv2.INTER_AREA)
                    tensor = torch.from_numpy(arr).permute(2, 0, 1).unsqueeze(0).to(
                        device=device, dtype=torch.float32
                    )
                    if arr.dtype.kind in ("u", "i"):
                        tensor = tensor / 255.0
                    obs[key] = tensor

            batch = preprocessor(obs)
            raw_action = policy.select_action(batch)
            unnorm_action = postprocessor(raw_action)
            action = unnorm_action.squeeze(0).detach().cpu().tolist()
            degs = [float(action[k]) for k in range(7)]
            grip_mm = max(0.0, min(40.0, float(action[7]) if len(action) > 7 else 40.0))
            degs, grip_mm = validate_action(state[:7], degs, grip_mm, dt_ms)
            client.send_action(degs, grip_mm, dt_ms)
            time.sleep(dt_ms * 1e-3)
    print("Closed-loop ACT evaluation complete.")


def main() -> int:
    p = argparse.ArgumentParser(description="Armothy 7-DOF Closed-Loop Policy / Episode Evaluator")
    p.add_argument("--port", help="Direct SIL PTY path (/dev/ttysXXX) — use --portal-url for physical Pi 5")
    p.add_argument("--portal-url", help="Unified Pi 5 web-portal URL (e.g. http://armothy.local:8080)")
    p.add_argument("--vision-input",type=Path,help="Latest complete local OH3/H3 trial bundle, observation only")
    p.add_argument("--vision-clock",type=Path,help="Calibrated overhead to host monotonic clock JSON")
    p.add_argument("--vision-max-age-us",type=int,default=50000)
    p.add_argument("--api-token", default=None, help="Optional X-Armothy-Token for secured LAN portals")
    p.add_argument(
        "--sim-unsafe-zero",
        action="store_true",
        help="SIM ONLY: disable FERR and zero all 7 axes on PTY (never use on physical hardware)",
    )
    p.add_argument("--pi5-gpio", action="store_true", help="Route gripper commands through Pi5GpioController")
    p.add_argument("--allow-mock-pi5", action="store_true", help="Allow MockGpioBackend for host tests")
    p.add_argument("--capture-mujoco-cams", action="store_true", help="Render MuJoCo camera observations")
    p.add_argument("--replay", type=Path, help="Replay a recorded episode JSONL")
    p.add_argument("--checkpoint", type=Path, help="Path to trained LeRobot ACT pretrained_model directory")
    p.add_argument("--onnx", type=Path, help="Path to exported ONNX policy model (for Pi 5 CPU)")
    p.add_argument("--device", default="mps", help="Torch device (mps or cpu)")
    p.add_argument("--steps", type=int, default=100, help="Closed-loop inference steps")
    p.add_argument("--dt-ms", type=int, default=100, help="Control interval in ms")
    p.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier")
    args = p.parse_args()

    if not args.portal_url and not args.port:
        p.error("Pass either --portal-url <url> (physical Pi 5) or --port <pty> (SIL simulator)")

    vision = None
    if args.vision_input or args.vision_clock:
        if not (args.vision_input and args.vision_clock and args.portal_url and
                (args.onnx or args.checkpoint)) or args.replay or args.port:
            p.error('Provide both vision paths with --portal-url and a policy, without replay or PTY')
        from vision_inputs import VisionInput
        vision = VisionInput(args.vision_input,args.vision_clock,args.vision_max_age_us)
    client = (
        _PortalClient(args.portal_url, token=args.api_token,vision=vision)
        if args.portal_url
        else _DirectPtyClient(
            args.port,
            sim_unsafe_zero=args.sim_unsafe_zero,
            use_pi5_gpio=args.pi5_gpio,
            allow_mock_pi5=args.allow_mock_pi5,
            capture_mujoco_cams=args.capture_mujoco_cams,
        )
    )
    try:
        if args.replay:
            replay_episode(client, args.replay, speed_scale=args.speed)
            return 0
        if args.onnx:
            eval_onnx(client, args.onnx, steps_count=args.steps, dt_ms=args.dt_ms)
            return 0
        if args.checkpoint:
            eval_checkpoint(client, args.checkpoint, device_name=args.device, steps_count=args.steps, dt_ms=args.dt_ms)
            return 0
        p.error("Specify one of --replay, --checkpoint, or --onnx")
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
