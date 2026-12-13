"""Simulation only. Regress the physical score and independent tray observation."""
import numpy as np
import pytest
from h4_place import run, assess


def test_vial_transfer_and_false_successes():
    result, frames = run(3, -4, multiview=False)
    assert result['success'], result
    assert result['approach'] == 'tof_only'
    assert np.linalg.norm(frames['tray_xy'][0] - [220, -240]) <= 5
    with pytest.raises(ValueError, match='Incomplete'):
        assess(dict(frames, phase=frames['phase'][:-1]))
    for field, phase, replacement, check in (
        ('contacts', 5, 1, 'bilateral'),
        ('on_tray', 9, False, 'supported'),
        ('vial_mm', 7, [0, 0, 25], 'lift'),
        ('vial_mm', 11, [220, -240, 31], 'stable'),
        ('upright', 11, 0, 'upright'),
        ('tcp_mm', 11, [220, -240, 33], 'retreat'),
        ('gap', 11, 28, 'released'),
    ):
        changed = frames[field].copy()
        changed[np.flatnonzero(frames['phase'] == phase)[0]] = replacement
        failed = assess({**frames, field: changed})
        assert not failed['success'] and not failed['checks'][check]
    for sighting in (np.empty((0, 2)), np.zeros((2, 2)), np.array([[224., -240.]])):
        assert not assess(dict(frames, tray_xy=sighting))['success']


def test_uncertain_grip_prevents_release():
    result, frames = run(3, -4, multiview=False, load_n=.8)
    assert not result['success'] and result['interrupted']
    assert 5.1 <= result['first_inconsistent_s'] <= 5.17
    assert result['vial_collision'] and result['lost_s'] is None
    assert frames['contacts'][-1] == 2
    assert 12 in frames['phase'] and not np.isin(frames['phase'], [8,9,10,11]).any()


def test_unobstructed_loss():
    result, frames = run(3, -4, multiview=False, load_n=.8, onset=6.5)
    assert result['interrupted'] and not result['success']
    assert not result['vial_collision']
    assert 6.5 <= result['first_inconsistent_s'] <= 6.57
    assert result['first_inconsistent_s'] < result['lost_s'] < 7.3
    assert frames['contacts'][-1] == 0 and frames['phase'][-1] == 12
