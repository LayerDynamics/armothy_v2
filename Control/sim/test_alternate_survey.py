"""OH4 simulated partial obstruction, including rejection paths."""
import numpy as np
import pytest

from optical_trials import PROFILES
from shape_tasks import (H4_MACRO, ShapeLift, UnclearSurvey, Workbench,
                         identify, stable_backup)


def test_alternative_repeatability():
    first = {'hexagon': dict(xy=[0., 0.], yaw_deg=29.)}
    second = {'hexagon': dict(xy=[0., .5], yaw_deg=-29.)}
    assert stable_backup(first, second, .1)
    for elapsed in [0., -.1, .2, np.nan]:
        assert not stable_backup(first, second, elapsed)
    for x, yaw in [(2, 29), (0, 11), (np.nan, 29)]:
        assert not stable_backup(first, {'hexagon': dict(xy=[x, 0], yaw_deg=yaw)}, .1)


def test_partial_obstruction_recovery_and_bad_views():
    task = ShapeLift('box', True)
    task.conditions = PROFILES['persistent']
    report, a = task.execute(place=True)
    assert report['success'] and report['backup_confirmed']
    assert a['backup_first_t'] < a['search_t'] < a['backup_confirmed_t'] < a['time'][0]
    assert task.conditions.obstruction_s > a['time'][-1]
    assert report['rays'] >= 20 and report['residual_mm'] <= 1
    assert report['fits']['box']['views'] == ['left', 'rgb']
    cal = Workbench(task.fixture(), wrist_profile=H4_MACRO).cal
    left, right, rgb = (a['search_'+k] for k in ('left','right','rgb'))

    def recover(color, other=right, config=cal):
        return identify(left,other,a['search_masks'],config,color,a['search_blocked'],
                        color_backup=True)
    crop = np.zeros_like(rgb)
    crop[120:360,160:480] = rgb[120:360,160:480]
    assert recover(crop) == report['fits']
    for bad in (np.zeros_like(rgb), np.roll(rgb,20,axis=1)):
        with pytest.raises(UnclearSurvey):
            recover(bad)
    with pytest.raises(UnclearSurvey):
        recover(rgb, np.indices(right.shape).sum(axis=0).astype('u1') % 2 * 255)
    with pytest.raises(UnclearSurvey):
        recover(rgb, config=dict(cal,rgb=dict(cal['rgb'],base_from_rgb=cal['base_from_left'])))


@pytest.mark.parametrize('lost', ['oh4_rgb', 'overhead_cam', 'overhead_right_cam', 'hand_tof'])
def test_incomplete_observations_do_not_close(monkeypatch, lost):
    original = Workbench.cast
    def cast(self, name, *args, **kwargs):
        result = original(self, name, *args, **kwargs)
        if name != lost:
            return result
        if name == 'hand_tof':
            return np.zeros_like(result)
        return np.zeros_like(result[0]), result[1]
    monkeypatch.setattr(Workbench,'cast',cast)
    task = ShapeLift('box', True)
    task.conditions = PROFILES['persistent']
    report, frames = task.execute(place=True)
    assert not report['success'] and not report['backup_confirmed']
    assert ('approach_qpos' in frames) == (lost == 'hand_tof')
    assert 'qpos' not in frames
