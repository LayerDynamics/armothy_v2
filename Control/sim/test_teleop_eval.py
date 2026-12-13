#!/usr/bin/env python3
"""Unit and SIL integration tests for Control/sim/teleop_record.py and Control/sim/eval_policy.py."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import threading
import time
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "Control" / "firmware"))
sys.path.insert(0, str(REPO_ROOT / "Control" / "sim"))

import eval_policy  # noqa: E402
import teleop_record  # noqa: E402
from esp32_bridge import Esp32Telemetry  # noqa: E402
from joints import ARMOTHY_UR_7DOF_JOINTS  # noqa: E402
from pi5_gpio import MockGpioBackend, Pi5GpioController  # noqa: E402


def test_policy_preview_uses_feedback_and_both_jaws():
    from vision_inputs import CAMERAS
    with patch.object(eval_policy, 'SerialLineTransport'), patch('mujoco.Renderer') as renderer:
        client = eval_policy._DirectPtyClient('mock', capture_mujoco_cams=True)
        renderer.return_value.render.return_value = np.full((3,4,3), [255,0,0],np.uint8)
        try:
            for gap in (40.,20.,0.):
                state = [1.,2.,3.,4.,5.,6.,7.,gap]
                frames = client.read_images(list(CAMERAS),state)
                hw = client._mj_plant.read_sensors()
                np.testing.assert_allclose(np.rad2deg(hw['q']),state[:7])
                np.testing.assert_allclose(hw['grip_jaws_m'],[(40-gap)/2000]*2)
                assert set(frames) == set(CAMERAS)
                for image in frames.values():
                    assert np.all(image == 76)
            for bad in (None, state[:7], state[:7]+[41], state[:7]+[np.nan]):
                with pytest.raises(ValueError):
                    client.read_images(['wrist_cam'],bad)
            with pytest.raises(ValueError):
                client.read_images(['hero_cam'],state)
        finally:
            client.close()
        renderer.return_value.close.assert_called_once()


def test_export_cannot_replace_feedback_with_action_or_drop_camera(tmp_path):
    frame = dict(action_deg=[0]*7, action_grip_mm=0)
    with pytest.raises(ValueError, match="feedback"):
        teleop_record.export_lerobot_episode(tmp_path,0,[frame])
    frame['obs_state'] = [0]*7+[40]
    with pytest.raises(ValueError, match="Incomplete wrist_cam"):
        teleop_record.export_lerobot_episode(tmp_path,0,[frame,dict(frame,wrist_cam=np.zeros((2,2,3)))])


def test_export_lerobot_v3_multi_episode_append(tmp_path: Path) -> None:
    ds_root = tmp_path / "armothy_ds"
    ep0 = [
        {
            "ts": 0.0,
            "obs_state": [0.0] * 7 + [40.0],
            "action_deg": [1.0] * 7,
            "action_grip_mm": 35.0,
            "env_state": [-0.16, -0.24, 0.025, 0.22, -0.24, 0.004],
        }
        for _ in range(3)
    ]
    ep1 = [
        {
            "ts": 0.1 * i,
            "obs_state": [2.0] * 7 + [20.0],
            "action_deg": [3.0] * 7,
            "action_grip_mm": 18.0,
            "env_state": [-0.16, -0.24, 0.025, 0.22, -0.24, 0.004],
        }
        for i in range(2)
    ]

    teleop_record.export_lerobot_episode(ds_root, 0, ep0, fps=10, repo_id="local/test_armothy")
    teleop_record.export_lerobot_episode(ds_root, 1, ep1, fps=10, repo_id="local/test_armothy")

    info = json.loads((ds_root / "meta" / "info.json").read_text())
    assert info["codebase_version"] == "v3.0"
    assert info["total_episodes"] == 2
    assert info["total_frames"] == 5
    assert info["features"]["observation.state"]["shape"] == [8]
    assert info["features"]["action"]["shape"] == [8]
    assert info["features"]["observation.environment_state"]["shape"] == [6]


def test_ping_keepalive_sends_pings() -> None:
    bridge = MagicMock()
    lock = threading.Lock()
    ka = teleop_record._PingKeepAlive(bridge, lock, interval_s=0.03)
    ka.start()
    time.sleep(0.12)
    ka.stop()
    assert bridge.ping.call_count >= 2
    assert bridge.poll_telemetry.call_count >= 2


def test_check_bridge_replies_raises_on_err() -> None:
    bridge = MagicMock()
    bridge.drain_replies.return_value = [{"type": "err", "msg": "grip_owned_by_pi5"}]
    with pytest.raises(RuntimeError, match="grip_owned_by_pi5"):
        teleop_record.check_bridge_replies(bridge, "grip", wait_s=0.0)


def test_workbench_ik_waypoints_and_mujoco_contact() -> None:
    from run_sil import ArmothySilRunner

    waypoints = teleop_record.compute_workbench_pick_place_waypoints()
    assert len(waypoints) == 10
    for degs, grip_mm in waypoints:
        assert len(degs) == 7
        assert 0.0 <= grip_mm <= 40.0

    runner = ArmothySilRunner(
        physics="mujoco", model_name="workbench", init_q1_deg=0.0, init_q2_deg=0.0, use_pty=False
    )
    try:
        tr = runner.open_transport()
        for cmd in (
            "ENABLE 1 1",
            "ZERO 0", "ZERO 1", "ZERO 2", "ZERO 3", "ZERO 4", "ZERO 5", "ZERO 6",
            "FERR 0 0", "FERR 1 0", "GRIP 40.0",
        ):
            tr.write_line(cmd)
            runner.step_once(1000)
        tr.read_pending_lines()

        cur_steps = [0] * 7
        contacts_seen = 0
        for idx, (degs, grip_mm) in enumerate(waypoints[:4]):
            steps = [
                ARMOTHY_UR_7DOF_JOINTS[f"J{k + 1}"].angle_to_steps(math.radians(degs[k]))
                for k in range(7)
            ]
            dur_ms = teleop_record.compute_move_duration_ms(cur_steps, steps, min_ms=500)
            extra_ms = 2600 if idx == 3 else 250
            tr.write_line("MOVE_ALL " + " ".join(map(str, steps)) + f" {dur_ms}")
            tr.write_line(f"GRIP {grip_mm:.1f}")
            cur_steps = steps
            for ms in range(dur_ms + extra_ms):
                if ms % 200 == 0:
                    tr.write_line("PING")
                runner.step_once(1000)
                contacts_seen += len(teleop_record.check_vial_jaw_contacts(runner.plant.model, runner.plant.data))
            errs = [ln for ln in tr.read_pending_lines() if '"err"' in ln]
            assert not errs, f"Unexpected firmware errors: {errs}"
        assert contacts_seen > 0
    finally:
        runner.stop()


def test_validate_action_enforces_limits() -> None:
    cur = [0.0] * 7
    ok_degs, ok_grip = eval_policy.validate_action(cur, [5.0] * 7, 20.0, 500)
    assert ok_degs == [5.0] * 7
    assert ok_grip == 20.0

    # Soft limit violation (J2 max is 90 deg)
    with pytest.raises(ValueError, match="outside"):
        eval_policy.validate_action(cur, [0.0, 120.0, 0.0, 0.0, 0.0, 0.0, 0.0], 20.0, 5000)

    # Velocity limit violation (J2 max is 30 deg/s; 25 deg in 0.1 s = 250 deg/s)
    with pytest.raises(ValueError, match="velocity"):
        eval_policy.validate_action(cur, [0.0, 25.0, 0.0, 0.0, 0.0, 0.0, 0.0], 20.0, 100)

    # Gripper bounds
    with pytest.raises(ValueError, match="gripper"):
        eval_policy.validate_action(cur, [0.0] * 7, 45.0, 500)


def test_direct_pty_client_no_zero_state_and_safe_default() -> None:
    with patch("eval_policy.SerialLineTransport") as mock_tr_cls, patch("eval_policy.ArmothyEsp32Bridge") as mock_br_cls:
        mock_br = mock_br_cls.return_value
        mock_br._telemetry = None
        mock_br.poll_telemetry.return_value = None

        client = eval_policy._DirectPtyClient("/dev/ttys999", sim_unsafe_zero=False)
        # Must NOT disable FERR or zero axes when sim_unsafe_zero=False
        mock_br.set_following_error_enabled.assert_not_called()
        mock_br.zero_axis.assert_not_called()

        # Must abort instead of returning fake zero state when telemetry is None
        with pytest.raises(RuntimeError, match="Telemetry unavailable|telemetry unavailable"):
            client.read_state()
        client.close()
        mock_tr_cls.return_value.close.assert_called_once()


def test_direct_pty_client_routes_gripper_to_pi5_gpio() -> None:
    pi5 = Pi5GpioController(backend=MockGpioBackend(), start_worker=False)
    pi5.set_gripper_mm(12.5)
    for _ in range(1500):
        pi5.step_once(now=time.monotonic() + _ * 0.002)

    telem = Esp32Telemetry(
        ms=100,
        fault_hold=False,
        fault="",
        en_grav=True,
        en_other=True,
        homed=(True,) * 7,
        mode=(0,) * 7,
        steps=(0,) * 7,
        speed_hz=(0.0,) * 7,
        enc=(0, 0),
        enc_ab=(0, 0),
        enc_fault=(False, False),
        home=(False, False),
        grip_steps=None,
        grip_mm=None,
        grip_owned_by_pi5=True,
    )

    try:
        with patch("eval_policy.SerialLineTransport"), patch("eval_policy.ArmothyEsp32Bridge") as mock_br_cls:
            mock_br = mock_br_cls.return_value
            mock_br._telemetry = telem
            mock_br.poll_telemetry.return_value = telem

            client = eval_policy._DirectPtyClient("/dev/ttyUSB0", sim_unsafe_zero=False, pi5_gpio=pi5)
            state = client.read_state()
            assert len(state) == 8
            assert abs(state[7] - 12.5) < 0.2

            client.send_action([0.0] * 7, 25.0, 200)
            mock_br.move_all.assert_called_once()
            mock_br.grip.assert_not_called()
            assert pi5._grip_target_steps != 0
            client.close()
    finally:
        pi5.close()


@pytest.mark.parametrize("with_cameras", [False, True])
def test_eval_checkpoint_runs_with_pre_post_processors(tmp_path: Path, with_cameras: bool) -> None:
    from lerobot.configs.types import FeatureType, PolicyFeature
    from lerobot.policies.act.configuration_act import ACTConfig
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors

    from vision_inputs import CAMERAS
    inputs = {"observation.state": PolicyFeature(type=FeatureType.STATE, shape=(8,))}
    keys = ['observation.images.' + name for name in CAMERAS]
    if with_cameras:
        inputs.update({k:PolicyFeature(type=FeatureType.VISUAL, shape=(3, 48, 64)) for k in keys})
    else:
        inputs["observation.environment_state"] = PolicyFeature(type=FeatureType.ENV, shape=(6,))
    cfg = ACTConfig(
        input_features=inputs,
        device="cpu",
        pretrained_backbone_weights=None,
        output_features={
            "action": PolicyFeature(type=FeatureType.ACTION, shape=(8,)),
        },
        chunk_size=4,
        n_action_steps=4,
    )
    policy = ACTPolicy(cfg)
    pre, post = make_pre_post_processors(cfg)
    ckpt_dir = tmp_path / "act_ckpt"
    policy.save_pretrained(ckpt_dir)
    pre.save_pretrained(ckpt_dir)
    post.save_pretrained(ckpt_dir)

    client = MagicMock()
    client.vision = None
    client.read_images.return_value = {k:np.zeros((48,64,3),dtype=np.uint8) for k in keys}
    client.read_state.return_value = [0.0] * 7 + [40.0]
    client.read_env_state.return_value = [-0.16, -0.24, 0.025, 0.22, -0.24, 0.004]

    with patch("eval_policy.validate_action", side_effect=lambda cur, tgt, g, d: (tgt, g)):
        eval_policy.eval_checkpoint(client, ckpt_dir, device_name="cpu", steps_count=2, dt_ms=100)

    assert client.send_action.call_count == 2
    if with_cameras:
        client.read_env_state.assert_not_called()
        assert client.read_images.call_count == 2
        assert set(client.read_images.call_args.args[0]) == set(keys)
        assert client.read_images.call_args.kwargs["state_degs"] == client.read_state.return_value
