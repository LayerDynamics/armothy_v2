"""Recompute decisions on the same rendered frames with different instructions."""
import mujoco as mj
import numpy as np
import pytest

from h4_place import H4_MACRO, Workbench, compute_workbench_pick_place_waypoints, vision_plant
from oh4_rgb import ColorTrack
from search_tasks import Search, decide, landing, Rejected


def test_tray_glare_preserves_obstruction_checks():
    from search_tasks import tray_paint
    rng = np.random.default_rng(19)
    paint = np.array([46, 89, 140])
    samples = np.rint(.52*paint + 29 + rng.normal(0, 1, (253, 3))).astype(np.uint8)
    assert tray_paint(samples)
    for obstacle in ([53, 53, 53], [100, 74, 52], [0, 0, 0], [52, 85, 100]):
        samples[120] = obstacle
        assert not tray_paint(samples)


@pytest.mark.parametrize('seed', [1, 2])
def test_search_and_refusal(seed):
    p = vision_plant(H4_MACRO, rgb_oh4=True)
    bench = Workbench(p, wrist_profile=H4_MACRO)
    scene = Search(seed, 'red')
    scene.prepare(bench, ColorTrack(bench))
    m, d = p.model, p.data
    mj.mj_resetData(m, d)
    d.joint('vial_red_free').qpos[:2] += np.array(scene.offset)/1000
    d.qpos[p._qpos_adr] = np.radians(compute_workbench_pick_place_waypoints()[1][0])
    mj.mj_forward(m, d)
    left, mask = bench.cast('overhead_cam')
    right, _ = bench.cast('overhead_right_cam')
    rgb, blocked = bench.cast('oh4_rgb')
    for color in ('red', 'green'):
        xy, slot = decide(left, right, mask, rgb, blocked, bench.cal, color)
        expected = d.joint('vial_'+color+'_free').qpos[:2]*1000
        assert np.linalg.norm(xy-expected) <= 1
        assert slot == scene.slot
    goal, margins = landing(bench, scene.slot, left, right, mask, rgb, blocked)
    assert margins[-1][1] >= 5
    if seed == 2:
        assert margins[0][1] < 0 and goal != scene.slot
        cropped = blocked.copy()
        cropped[:, 437:] = True
        with pytest.raises(Rejected, match='approach'):
            landing(bench, scene.slot, left, right, mask, rgb, cropped)
    else:
        assert goal == scene.slot
    with pytest.raises(Rejected, match='unique'):
        decide(left, right, mask, rgb, blocked, bench.cal, 'blue')
    lost = blocked.copy()
    lost[:, 370:] = True
    with pytest.raises(Rejected, match='tray'):
        decide(left, right, mask, rgb, lost, bench.cal, 'green')
    with pytest.raises(Rejected, match='unique'):
        decide(left, right, mask, np.zeros_like(rgb), blocked, bench.cal, 'red')
