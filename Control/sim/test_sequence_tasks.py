"""Ordered pickup must use fresh observations and preserve the previous delivery."""
import numpy as np
import pytest

from sequence_tasks import sequence, pickup_positions
from shape_tasks import H4_MACRO, Rejected, ShapeLift, Workbench, select_station
from shape_transfer import exclude_stationary
from oh4_rgb import locate_red


def test_sort_by_order_instead_of_leftmost():
    result, frames = sequence('hexagon', 'box', seed=3, order=('box', 'hexagon'))
    assert result['success'], result
    assert result['first']['shape'] == 'box'
    assert result['second']['shape'] == 'hexagon'
    assert frames['first_survey_xy'][0, 0] > frames['second_survey_xy'][0, 0]
    for key, slot in zip(('first', 'second'), result['slots_mm']):
        np.testing.assert_allclose(frames[key+'_vial_mm'][-1, :2], slot[:2], atol=2)


def test_missing_shape_refuses_order_before_approach():
    result, frames = sequence('hexagon', 'box', seed=3, order=('box', 'cylinder'))
    assert not result['success']
    assert result['first']['reason'] == 'Observed shapes disagree with sorting order'
    assert 'first_approach_qpos' not in frames and 'first_qpos' not in frames
    assert 'second' not in result


def test_neighbor_clearance_through_placement():
    result, frames = sequence('box', 'hexagon', seed=2, order=('hexagon', 'box'))
    assert result['success'], result
    assert 0 < result['first']['grasp_raise_mm'] <= 6
    assert frames['first_plate_clearance_mm'] >= 1
    for key in ('first', 'second'):
        assert not frames[key+'_plate_hit'].any()
        assert result[key]['checks']['bilateral']
        assert result[key]['checks']['supported']


def test_second_survey_and_continuous_motion():
    result, frames = sequence('box', 'cylinder')
    assert result['success'], result
    assert result['first']['strategy'] == 'flat'
    assert result['second']['strategy'] == 'radial'
    assert result['first_drift_mm'] <= 1
    assert result['blue_shift_mm'] <= 1
    assert result['second_start_s'] == pytest.approx(frames['first_time'][-1]+3.5)
    assert frames['second_time'][0] > result['second_start_s']
    np.testing.assert_array_equal(frames['return_qpos'][-1], frames['second_approach_qpos'][0])
    assert not np.array_equal(frames['first_search_left'], frames['second_search_left'])
    cal = Workbench(ShapeLift('box').fixture(), wrist_profile=H4_MACRO).cal
    for wrong in [('box', [-98, -270]), ('cylinder', [-102, -270])]:
        with pytest.raises(Rejected, match='Remaining object'):
            select_station(frames['second_search_left'], frames['second_search_right'],
                           frames['second_search_masks'], cal, frames['second_search_rgb'],
                           frames['second_search_blocked'], 'high-x', wrong)


def test_displaced_part_reacquired_before_descent():
    result, frames = sequence('box', 'cylinder', push=14.)
    assert result['success'], result
    assert result['first']['target_shift_mm'] > 5
    assert result['first']['corrected']
    assert result['first']['position_error_mm'] < 1
    assert frames['first_search_t'] < frames['first_check_t'] < frames['first_confirm_t']
    assert frames['first_confirm_t'] < frames['first_time'][0]
    before, after = frames['first_survey_xy']
    center = frames['first_vial_mm'][0,:2]
    assert np.linalg.norm(before-center) > 5 and np.linalg.norm(after-center) < 1
    assert not result['second']['corrected']


@pytest.mark.parametrize('pulse,reason', [(16.5,'Target left local correction region'),
                                          (18.,'Ambiguous shape or color')])
def test_excessive_displacement_stops_before_descent(pulse, reason):
    result, frames = sequence('box', 'cylinder', push=pulse)
    assert not result['success']
    assert result['first']['reason'] == reason
    assert 'first_qpos' not in frames and 'second' not in result
    assert 'first_check_t' in frames


@pytest.mark.parametrize('seed,left,right', [(2,'box','hexagon'), (3,'hexagon','box'),
                                            (4,'hexagon','cylinder')])
def test_nearby_silhouettes_in_same_crop(seed, left, right):
    import mujoco as mj
    from teleop_record import compute_workbench_pick_place_waypoints
    task = ShapeLift(left)
    task.neighbor_shape = right
    p = task.fixture()
    bench = Workbench(p, wrist_profile=H4_MACRO)
    positions = pickup_positions(seed)
    for name, xy in zip(('red','green'), positions):
        p.data.joint('vial_'+name+'_free').qpos[:2] = xy/1000
    p.data.qpos[p._qpos_adr] = np.radians(compute_workbench_pick_place_waypoints()[1][0])
    mj.mj_forward(p.model, p.data)
    l, lm = bench.cast('overhead_cam')
    r, rm = bench.cast('overhead_right_cam')
    selected, fits = select_station(l, r, (lm,rm), bench.cal, *bench.cast('oh4_rgb'), 'flat-first')
    assert selected == left
    for name, xy in zip((left,right), positions):
        assert np.linalg.norm(fits[name]['xy']-xy) < 1


def test_stationary_neighbor_cannot_authorize_release():
    ref = np.zeros((80, 80, 3), dtype=np.uint8)
    ref[20:30, 50:60, 0] = 220
    frame = ref.copy()
    exclude_stationary(frame, ref)
    assert locate_red(frame, [55,25], held=True)[0] == 'missing'
    frame[20:30, 20:30, 0] = 220
    frame[20:30, 50:60, 0] = 180
    exclude_stationary(frame, ref)
    assert locate_red(frame, [25,25], held=True)[0] == 'ambiguous'


def test_small_rgb_fragment_requires_jaw_and_main_component():
    image = np.zeros((64,64,3), dtype=np.uint8)
    bounds = np.array([[16,18], [41,35]])
    image[24:28, 20:24, 0] = 220
    image[22:30, 33:41, 0] = 220
    from oh4_rgb import locate_color
    def locate():
        return locate_color(image, np.array([27,26]), 'red', held=True, bounds=bounds)
    assert locate()[0] == 'displaced'
    image[20:32, 26:31] = [230,200,20]
    assert locate()[:3:2] == ('matched', 80)
    image[:,33:] = 0
    assert locate()[0] == 'missing'
