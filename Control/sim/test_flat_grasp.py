import numpy as np
import pytest

from box_geometry import rotation
from flat_grasp import NeedView, face, edge_extent
from search_tasks import Rejected
from shape_tasks import ShapeLift


def test_raster_step_requires_independent_depth_agreement():
    values = np.array([13.99,13.12,13.03,14.95,14.86,14.77,14.68,14.59])
    assert edge_extent(values, -13.987, 2.) == pytest.approx(13.99)
    assert edge_extent(values, 13.94, 2., .05) == pytest.approx(13.99)
    with pytest.raises(Rejected):
        edge_extent(values, 13.987, 1.9, .35)
    for plane, pitch in [(13., 2.), (13.987, 1.)]:
        with pytest.raises(Rejected):
            edge_extent(values, plane, pitch)


def test_face_without_shape_dimensions_or_labels():
    y, z = np.mgrid[-11:12:1, 5:40:4]
    y, z = y.ravel(), z.ravel()
    for sign in (-1, 1):
        side = np.column_stack((np.full_like(y, 13)*sign, y)) @ rotation(.16).T
        angle, plane, _, _ = face(np.column_stack((side, z)))
        assert angle == pytest.approx(.16)
        assert plane == pytest.approx(sign*13)
    arc = np.column_stack((np.sqrt(12**2-y**2), y, z))
    with pytest.raises(NeedView):
        face(arc)
    with pytest.raises(NeedView):
        face(np.column_stack((np.full_like(y, 13), y, z*0)))
    with pytest.raises(Rejected):
        face(arc*np.nan)


def test_scan_reacquires_flat_contact():
    task = ShapeLift('hexagon', swap=True, prism_deg=-9)
    task.flat_grasp = True
    report, frames = task.execute(place=True)
    assert report['success'], report
    fit = report['fits']['hexagon']['patch']
    assert fit['views'] == 2 and abs(fit['yaw_deg']+9) < 2
    assert abs(fit['width_mm']-28) < 1
    assert frames['flat_t'] < frames['scan_t'] < frames['return_t']
    assert len(frames['scan_qpos']) == 24


def test_cylinder_refuses_flat_mode_before_descent():
    task = ShapeLift('cylinder')
    task.flat_grasp = True
    report, frames = task.execute()
    assert not report['success'] and 'qpos' not in frames
    assert report['reason'] == 'No supported flat jaw face'
