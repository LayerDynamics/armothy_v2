"""Offline free-body manipulation regressions for the H3 placement trial."""

import numpy as np
import pytest
import h3_grasp as grasp


def test_rate_comparison_uses_same_exposure_times():
    bench = grasp.Workbench(
        grasp.vision_plant(grasp.OBLIQUE), wrist_profile=grasp.OBLIQUE
    )
    result = grasp.retention_trial(bench, 0.5, compare_rates=True)
    assert result["folded_crop_xywh"] == [448, 160, 640, 480]
    rates = result["optical_rates"]
    assert set(rates) == {30, 60, 120}
    for hz, rows in rates.items():
        assert len(rows) == hz * 3 // 2
        assert not any(r["warning"] for r in rows if r["time_s"] < 3.55)
        assert any(r["warning"] for r in rows)
        step = 120 // hz
        for e, f in zip(rows, rates[120][step - 1 :: step], strict=True):
            assert (e["time_s"], e["shift_px"]) == (f["time_s"], f["shift_px"])
    assert result["events"][-1]["state"] == "lost"
    assert len(result["events"]) == 38


def test_retention_reports_simulated_drop():
    bench = grasp.Workbench(
        grasp.vision_plant(grasp.OBLIQUE), wrist_profile=grasp.OBLIQUE
    )
    result = grasp.retention_trial(bench, 1.0)
    events = result["events"]
    motion = result["optical_motion"]
    assert len(motion) == 45
    assert np.max(abs(np.diff([e["time_s"] for e in motion]) - 1 / 30)) < 0.002
    assert result["first_contact_free_step_s"] <= result["first_five_free_steps_s"]
    assert result["first_contact_free_step_s"] <= result["first_contact_free_sample_s"]
    assert not any(e["warning"] for e in motion if e["time_s"] < 3.55)
    assert np.max(abs(np.diff([e["time_s"] for e in events]) - 1 / 15)) < 0.002
    assert all(e["state"] == "consistent" for e in events if 2.5 < e["time_s"] < 3.55)
    assert result["final_contacts"] == 0
    assert events[-1]["state"] == "lost"
    first = next(e for e in events if e["state"] == "lost")
    assert 0 < first["time_s"] - result["first_contact_free_sample_s"] < 0.2


def test_retention_needs_both_sensors_and_fresh_history():
    from vial_retention import Retention

    monitor = Retention()
    frame = np.full((200, 320), 40, np.uint8)
    frame[70:130, 120:200] = 110
    mask = np.zeros_like(frame, bool)
    z = np.zeros(
        (42, 54),
        dtype=[("mm", "u2"), ("status", "u1"), ("sigma", "u2"), ("count", "u1")],
    )
    z[:] = (65, 5, 1, 1)
    points = np.zeros((42, 54, 3))
    points[:, :, 2] = -20

    def update(i):
        return monitor.update(
            i / 15, frame, mask, [160, 100], z, points, "baseline" if i < 3 else "lift"
        )["state"]

    for i in range(3):
        assert update(i) == "baseline"
    assert monitor.optical_motion(4 / 30, frame, mask)["warning"] is None
    shifted = np.roll(frame, 3, axis=1)
    optical = monitor.optical_motion(5 / 30, shifted, mask)
    assert optical["warning"] and optical["speed_px_s"] == pytest.approx(90.0)
    assert monitor.failures == 0 and not monitor.lost
    with pytest.raises(ValueError, match="Out-of-order"):
        monitor.optical_motion(5 / 30, shifted, mask)
    assert monitor.optical_motion(6 / 30, frame, ~mask)["warning"] is None
    assert monitor.optical_motion(8 / 30, shifted, mask)["warning"] is None
    assert update(3) == "consistent"
    # A shrinking silhouette can precede a range shift while the sidewall
    # is still visible. Flag change without claiming the object has fallen.
    frame[70:74, 120:200] = 40
    assert update(4) == "changed"
    frame[70:74, 120:200] = 110
    mask[:] = True
    assert update(5) == "unknown"
    mask[:] = False
    z["status"] = 0
    assert update(6) == "unknown"
    z["status"] = 5
    z["mm"] = 130
    points[:, :, 2] = -80
    assert update(7) == "changed"
    frame[70:130, 120:160] = 40
    assert update(8) == "loss_candidate"
    assert update(10) == "unknown"
    with pytest.raises(ValueError, match="Out-of-order"):
        update(10)


def test_mixed_geometry_rejected_before_calibration():
    from workbench_vision import Workbench, replay

    bench = grasp.station36()
    bench.plant.model.body("j5_wrist1").quat[:] = [0, 0, 0, 1]
    with pytest.raises(ValueError, match="J5 frame mismatch"):
        Workbench(bench.plant)
    with pytest.raises(ValueError, match="v22 feedback"):
        replay([{"fusion_source_state": "compact"}], None)


def test_hover_intersection_and_timing():
    grid = np.full((42, 54, 3), np.nan)
    phase = np.linspace(-1, 1, 40)
    grid[0, :40, :2] = [-160, -240] + 14 * np.column_stack(
        (np.cos(phase), np.sin(phase))
    )
    grid[0, :40, 2] = 25
    history = [(t, grid.copy()) for t in (0.066, 0.134, 0.2)]
    # Alternating radial errors exceed the single-grid limit, cancel over time.
    error = (
        np.column_stack((np.cos(phase), np.sin(phase)))
        * (-1.0) ** np.arange(40)[:, None]
    )
    history[0][1][0, :40, :2] += error
    history[2][1][0, :40, :2] -= error
    assert grasp.hover_fit(history[-1:], 0.2) is None
    np.testing.assert_allclose(grasp.hover_fit(history, 0.2), [-160, -240])
    assert grasp.hover_fit(history, 0.3) is None
    assert grasp.hover_fit(history[::2], 0.2) is None
    history[1][1][:, :, 0] += 4.0
    assert grasp.hover_fit(history, 0.2) is None
    history[1][1][:] = np.nan
    assert grasp.hover_fit(history, 0.2) is None


def test_range_cadence(monkeypatch):
    bench = grasp.station36()
    times = []
    original = grasp.observe

    def observe(b):
        times.append(b.plant.data.time)
        return original(b)

    monkeypatch.setattr(grasp, "observe", observe)
    grasp.score(bench, 0, 0)
    np.testing.assert_allclose(times, [0.066, 0.134, 0.2])


def test_reject_insufficient_or_ambiguous_support():
    assert grasp.fit(np.empty((0, 2))) is None
    assert grasp.fit(np.zeros((40, 2))) is None
    assert grasp.fit(np.full((40, 2), np.nan)) is None
    phase = np.arange(30) * np.pi / 15
    circle = np.column_stack((np.cos(phase), np.sin(phase)))
    assert grasp.fit([-160, -240] + circle * 8) is None
    assert grasp.fit([-145, -240] + circle * 14) is None


def test_no_depth_stops_before_descent(monkeypatch):
    bench = grasp.station36()
    monkeypatch.setattr(grasp, "observe", lambda bench: np.empty((0, 2)))
    with pytest.raises(ValueError, match="No supported cylinder"):
        list(grasp.trial(bench, 0, 0))
    assert bench.plant.data.time == pytest.approx(0.2)


def test_recover_negative_x_without_branch_jump():
    bench = grasp.station36()
    nominal = grasp.score(bench, -5, 0, guided=False)
    corrected = grasp.score(bench, -5, 0)
    assert corrected["close_error_mm"] < nominal["close_error_mm"]
    assert corrected["close_error_mm"] < 1
    assert corrected["fit_error_mm"] < 0.2
    assert corrected["close_contacts"] == 2
    assert corrected["bilateral_lift_samples"] == corrected["lift_samples"] == 30
    assert corrected["lift_mm"] > 75


def test_unseen_diagonal_offset():
    result = grasp.score(grasp.station36(), 2.5, -3.5)
    assert result["close_error_mm"] < 1
    assert result["lift_mm"] > 75


def test_descent_correction_recovers_displaced_vial():
    bench = grasp.Workbench(
        grasp.vision_plant(grasp.OBLIQUE), wrist_profile=grasp.OBLIQUE
    )
    fixed = grasp.disturbance_score(bench, 14, False)
    tracked = grasp.disturbance_score(bench, 14, True)
    np.testing.assert_allclose(
        fixed["displacement_mm"], tracked["displacement_mm"], atol=0.01
    )
    assert fixed["aim_error_mm"] > 6 and fixed["lift_mm"] < 5
    assert tracked["observations"] == 9
    assert 0 < tracked["stable_pairs"] < 8
    assert tracked["aim_error_mm"] < 0.5
    assert tracked["preclose_error_mm"] < 1
    assert tracked["lift_mm"] > 75 and tracked["bilateral_samples"] == 30


def test_lost_lock_aborts_before_closing(monkeypatch):
    bench = grasp.Workbench(
        grasp.vision_plant(grasp.OBLIQUE), wrist_profile=grasp.OBLIQUE
    )
    xy = np.array([-160.0, -240.0])

    def views(view):
        return [(xy, 1.0)] * 3 if view.plant.data.time < 0.78 else [None] * 3

    monkeypatch.setattr(grasp, "hover_views", views)
    with pytest.raises(ValueError, match="No stable multiview lock"):
        grasp.disturbance_score(bench, 0, True)
    assert bench.plant.data.time == pytest.approx(0.8)


def test_multiview_localizes_with_occluded_outline():
    bench = grasp.Workbench(
        grasp.vision_plant(grasp.OBLIQUE), wrist_profile=grasp.OBLIQUE
    )
    result = grasp.score(bench, 0, 10, multiview=True)
    assert result["fit_error_mm"] < 0.5
    assert result["close_error_mm"] < 1
    assert result["bilateral_lift_samples"] == 30
    assert result["lift_mm"] > 75


def test_multiview_refuses_mismatched_or_missing_data(monkeypatch):
    bench = grasp.Workbench(
        grasp.vision_plant(grasp.OBLIQUE), wrist_profile=grasp.OBLIQUE
    )
    xy = np.array([-160.0, -240.0])
    views = [(xy, 1.0)] * 3
    assert grasp.consensus(views, xy + [2, 0]) is None
    assert grasp.consensus(views[:2] + [None], xy) is None
    original = bench.cast

    def blind_right(name):
        if name == "overhead_right_cam":
            return np.zeros((480, 640), np.uint8), np.zeros((480, 640), bool)
        return original(name)

    monkeypatch.setattr(bench, "cast", blind_right)
    with pytest.raises(ValueError, match="conflicting hover"):
        list(grasp.trial(bench, 0, 0, multiview=True))
    assert bench.plant.data.time == pytest.approx(0.2)
