"""Geometry, time sampling and isolation checks for the offline H3 optics."""

import numpy as np
import pytest
from h3_optics import Lens, Exposure, bundle
from h3_grasp import station36, tracking_views


def test_mirror_paths_and_focus():
    view = tracking_views(station36())
    rays = view.rays["wrist_cam"]
    lens = Lens(65)
    origin, unit, valid, path = bundle(rays, lens, np.zeros(3))
    np.testing.assert_allclose(origin, view.virtual_mm)
    np.testing.assert_allclose(unit, rays, atol=1e-12)
    np.testing.assert_array_equal(valid, view.wrist_support)
    np.testing.assert_allclose(path[valid], view.mirror_m[valid])
    points = np.array(list(lens.points()))
    np.testing.assert_allclose(points.mean(axis=0), 0, atol=1e-12)
    assert np.max(np.linalg.norm(points, axis=1)) < 2.1 / 4.8
    central = rays[100:101, 160:161]
    axis = np.array([0.0, np.sin(np.radians(37.5)), np.cos(np.radians(37.5))])

    def spot(depth):
        hits = []
        for pupil in points:
            center, ray, supported, _ = bundle(central, lens, pupil)
            assert supported.item()
            r = ray[0, 0]
            hits.append(
                center + r * ((depth - (center - origin).dot(axis)) / r.dot(axis))
            )
        return np.max(np.linalg.norm(np.array(hits) - np.mean(hits, axis=0), axis=1))

    assert spot(65) < 1e-10
    assert spot(130) == pytest.approx(np.linalg.norm(points, axis=1).max())


def test_scratch_exposure_does_not_advance_plant():
    view = tracking_views(station36())
    view.rays["wrist_cam"] = view.rays["wrist_cam"][::10, ::10]
    d = view.plant.data
    d.qvel[0] = 1.0
    before = d.qpos.copy()
    exposure = Exposure(view, Lens(65))
    image, mask = exposure.capture()
    assert image.shape == mask.shape == (20, 32)
    assert mask.dtype == bool and image.dtype == np.uint8
    assert exposure.view.plant.data.qpos[0] == pytest.approx(
        before[0] - 0.0005 * (1 + 1 / np.sqrt(3))
    )
    np.testing.assert_array_equal(before, d.qpos)
    assert d.qvel[0] == 1.0
    assert d.time == 0


@pytest.mark.parametrize(
    "settings", [(np.nan,), (65, 0), (65, 2.4, 2.1), (65, 2.4, 1, 5)]
)
def test_reject_invalid_lens(settings):
    with pytest.raises(ValueError):
        Lens(*settings)


@pytest.mark.parametrize("recess,revision", [(0, 15), (2, 16)])
def test_revised_fold_host_and_finite_aperture(recess, revision):
    from workbench_vision import (
        MIRROR20, RECESSED, Workbench, vision_plant, transform, Record, HAND_IMAGE,
    )
    from fusion import register_hand

    profile = RECESSED if recess else MIRROR20
    plant = vision_plant(profile)
    w = Workbench(plant, wrist_profile=profile)
    assert w.cal["hand"]["revision"] == revision
    camera = w.cal["hand"]["camera"]
    assert camera["pupil_recess_mm"] == recess
    view = tracking_views(w)
    origin, rays, valid, distance = bundle(
        view.rays["wrist_cam"], Lens(65), np.zeros(3), w.fold
    )
    np.testing.assert_allclose(origin, w.virtual_mm)
    np.testing.assert_allclose(rays, view.rays["wrist_cam"], atol=1e-12)
    np.testing.assert_array_equal(valid, view.wrist_support)
    np.testing.assert_allclose(distance[valid], view.mirror_m[valid])
    # Independent cap-frame mirror intersection for the on-axis ray.
    theta = np.radians(38)
    axis = np.array([0, np.sin(theta), np.cos(theta)])
    np.testing.assert_allclose(origin + (10 + recess) * axis, [0, 0, 10], atol=1e-12)
    uv = np.array([[640, 400], [550, 290], [850, 510]])
    rays = w.rays["wrist_cam"][uv[:, 1], uv[:, 0]]
    cap = transform(plant.data.cam("wrist_cam"), True)
    pose = transform(plant.data.body("j7_tool"))
    points = cap[:3, 3] + np.einsum("ij,nj->ni", cap[:3, :3], origin + 100*rays)
    frame = Record(HAND_IMAGE, 7, 43, 7, 1, 0, 1000, 50, revision, bytes(1280*800))
    answer = register_hand(points[None], frame, frame, [(900, pose), (1100, pose)],
                           camera, ~w.wrist_support, 1)
    np.testing.assert_array_equal(answer["hand_stereo_index"][uv[:, 1], uv[:, 0]], [0, 1, 2])


def test_learning_samples_reject_cross_profile_data(tmp_path):
    import json
    from workbench_vision import MIRROR20, RECESSED, calibration_hash, learning_samples

    cal = {"revision": 4, "hand": {"revision": 16, "pupil_recess_mm": 2}}
    manifest = tmp_path / "episode.json"
    def save(profile):
        manifest.write_text(json.dumps({"wrist_profile": profile, "calibration": cal}))

    frame = tmp_path / "100.npz"
    save(RECESSED)
    np.savez(frame, **{"sensor.workbench_calibration_sha256": calibration_hash(cal)})
    assert next(learning_samples(tmp_path))["hand_revision"] == 16
    save(MIRROR20)
    with pytest.raises(ValueError, match="profile"):
        next(learning_samples(tmp_path))
    cal["hand"]["pupil_recess_mm"] = 0
    save(RECESSED)
    with pytest.raises(ValueError, match="mismatched"):
        next(learning_samples(tmp_path))
    np.savez(frame, time_us=100)
    with pytest.raises(ValueError, match="Missing"):
        next(learning_samples(tmp_path))


def test_forward_station_is_distinct_across_all_sensors():
    from workbench_vision import RECESSED, FORWARD39, Workbench, vision_plant
    p = vision_plant(FORWARD39)
    with pytest.raises(ValueError, match="ring mount"):
        Workbench(p, wrist_profile=RECESSED)
    w = Workbench(p, wrist_profile=FORWARD39)
    base = Workbench(vision_plant(RECESSED), wrist_profile=RECESSED)
    assert w.cal["hand"]["revision"] == 17
    for name in ("range", "thermal", "hand"):
        def pose(bench):
            entry = bench.cal[name]
            return (entry["camera"] if name == "hand" else entry)["wrist_from_sensor"]
        diff = pose(w) - pose(base)
        np.testing.assert_allclose(diff[:3, 3], [0, -3, 0], atol=1e-9)
        np.testing.assert_allclose(diff[:3, :3], 0, atol=1e-9)
    np.testing.assert_allclose(w.cal["base_from_left"], base.cal["base_from_left"])


def test_close_focus_exposure_centered_in_packet_window():
    view = tracking_views(station36())
    view.rays["wrist_cam"] = view.rays["wrist_cam"][::10, ::10]
    d = view.plant.data
    d.qvel[0] = 1
    exposure = Exposure(view, Lens(50))
    samples = []
    cast = exposure.view.cast

    def log(name):
        samples.append(exposure.view.plant.data.qpos[0] - d.qpos[0])
        return cast(name)

    exposure.view.cast = log
    exposure.capture(midpoint=True)
    assert len(samples) == 16
    np.testing.assert_allclose(samples, np.repeat([1, -1], 8) * .0005 / np.sqrt(3))
    assert d.time == 0


def test_close_focus_profiles_preserve_stereo_and_reject_mixed_lenses(tmp_path):
    import json
    from workbench_vision import CLOSE_FOCUS, Workbench, vision_plant, learning_samples
    overhead = None
    revisions = set()
    for key, (base, focus, revision) in CLOSE_FOCUS.items():
        bench = Workbench(vision_plant(key), wrist_profile=key)
        assert bench.cal["revision"] == 4
        assert bench.cal["hand"]["revision"] == revision
        assert bench.wrist_lens == Lens(focus)
        revisions.add(revision)
        if overhead is None:
            overhead = bench.cal["base_from_left"]
        np.testing.assert_array_equal(bench.cal["base_from_left"], overhead)
        bench.cal["hand"]["camera"]["simulated_lens"]["focus_mm"] = 115 - focus
        (tmp_path / "episode.json").write_text(json.dumps(
            dict(wrist_profile=key, calibration=bench.cal), default=lambda a:a.tolist()))
        with pytest.raises(ValueError, match="lens disagree"):
            list(learning_samples(tmp_path))
    assert revisions == {18, 19, 20, 21, 0x48040001}
    assert len(revisions) == len(CLOSE_FOCUS)


def test_partial_episode_preserves_sparse_links_without_reusing_them(tmp_path):
    import json
    from workbench_vision import RECESSED, calibration_hash, learning_samples

    cal = {"revision": 4, "hand": {"revision": 16}}
    (tmp_path / "episode.json").write_text(json.dumps(
        dict(wrist_profile=RECESSED, calibration=cal)))
    common = {"sensor.workbench_calibration_sha256": calibration_hash(cal),
              "sensor.snapshot_complete": False, "has_all_tensors": False}
    links = {"sensor.hand_stereo_index": np.array([[4, -1]]),
             "sensor.hand_range_index": np.array([[-1, 7]]),
             "sensor.hand_range_z_mm": np.array([[np.nan, 63.0]]),
             "sensor.range_observed_us": 100, "sensor.hand_us": 100}
    np.savez(tmp_path / "100.npz", **common, **links,
             **{"sensor.scene_hand_veto": False})
    np.savez(tmp_path / "200.npz", **common,
             **{"sensor.scene_hand_veto": False, "sensor.scene_hand_camera_age_us": 100,
                "sensor.scene_hand_camera_new": False})
    np.savez(tmp_path / "300.npz", **common, **links,
             **{"sensor.scene_hand_veto": True})
    now, old, rejected = learning_samples(tmp_path)
    for name, value in links.items():
        np.testing.assert_equal(now["observation.registration." + name[7:]], value)
    assert old["observation.history.hand_camera_age_us"] == 100
    assert not old["observation.history.hand_camera_new"]
    for s in old, rejected:
        assert not any(k.startswith("observation.registration.") for k in s)
    for s in now, old, rejected:
        assert not s["sensor.snapshot_complete"] and not s["has_all_tensors"]
        assert not any(k.startswith("observation.vision.") for k in s)
