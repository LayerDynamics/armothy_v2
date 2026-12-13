"""OH4/H4 geometry fusion regression tests, simulation only."""
import numpy as np
import pytest

from box_geometry import refine_face, rotation, top_plane
from rotated_tasks import RotatedBox
from search_tasks import Rejected


def test_round_distractor_needs_evidence_in_each_eye():
    from box_geometry import cylinder_edges
    y, x = np.mgrid[-16:17, -16:17]*.95
    base = np.stack((x, y), axis=-1)
    mask = np.zeros_like(x, bool)
    def view(silhouette):
        return base, np.zeros_like(base), silhouette, np.arange(x.size).reshape(x.shape)
    round_view = view(x*x+y*y <= 12**2)
    square = view((abs(x) <= 10.5) & (abs(y) <= 10.5))
    args = ((mask, mask), np.zeros(2), np.zeros(2), dict(size_mm=[21., 21.], yaw_deg=0.))
    assert len(cylinder_edges((round_view, round_view), *args)) == 2
    for pair in ((round_view, square), (square, round_view), (round_view, view(mask))):
        with pytest.raises(Rejected):
            cylinder_edges(pair, *args)


def test_registered_cloud_preserves_invalid_zones_and_sensor_pose():
    from h3_grasp import registered_grid
    zones = np.array([[(5, 1, 1, 60), (1, 1, 1, 60), (5, 2, 1, 60),
                       (5, 1, 3, 60), (5, 1, 1, 0)]],
                     dtype=[('status', 'u1'), ('count', 'u1'), ('sigma', 'u2'), ('mm', 'u2')])
    rays = np.broadcast_to([1., 0., 0.], (1, 5, 3))
    pose = np.eye(4)
    pose[:2, :2] = rotation(np.pi/2)
    pose[:3, 3] = [12., 7., 93.]
    cloud = registered_grid(zones, rays, pose)
    np.testing.assert_allclose(cloud[0, 0], [12., 67., 93.])
    assert np.isnan(cloud[0, 1:]).all()


def test_sparse_face_second_view_and_moving_cloud():
    report, frames = RotatedBox(34, swap=True, variable_height=True).execute(position_seed=54)
    assert report['success'], report
    assert report['fits']['box']['second_view']
    assert frames['flat_t'] < frames['scan_t'] < frames['return_t'] < frames['wrist_t'][0]
    assert report['alignment_mm'] < 1 and report['refined_error_deg'] < .5
    assert len(frames['wrist_t']) == len(frames['wrist']) == len(frames['base_from_tcp_mm'])
    assert np.all(np.abs(np.diff(frames['wrist_t']) - 1/15) <= .002)
    xyz = frames['wrist_cloud_mm']
    distance = np.linalg.norm(xyz - frames['base_from_tof_mm'][:, None, None, :3, 3], axis=-1)
    valid = np.isfinite(distance)
    assert valid.any(axis=(1, 2)).all()
    np.testing.assert_allclose(distance[valid], frames['wrist_zones']['mm'][valid], atol=.001)


def test_face_angle_requires_spatial_support():
    xy = np.array([-90., -270.])
    angle = np.radians(-7.)
    local = np.column_stack((np.full(24, 13.), np.linspace(-14., 14., 24)))
    side = local @ rotation(angle).T+xy
    fitted, count = refine_face(side, xy, [26, 32], np.radians(-6.))
    assert count == 24 and abs(fitted-angle) < 1e-8
    for invalid in (side[:9], np.repeat(side[:1], 30, axis=0), np.vstack((side, 2*xy-side))):
        with pytest.raises(Rejected):
            refine_face(invalid, xy, [26, 32], angle)
    with pytest.raises(Rejected):
        refine_face(side, xy, [26, 32], angle+np.radians(4))


def test_measured_angle_controls_grasp_at_second_station():
    report, frames = RotatedBox(6, swap=True).execute(place=False)
    assert report['success'], report
    assert report['size_error_mm'] < 1
    assert report['refined_error_deg'] < .5
    assert report['refined_error_deg'] < report['yaw_error_deg']
    assert report['alignment_mm'] < 1
    assert np.all(frames['contacts'][frames['phase'] >= 4] == 2)


def test_height_needs_valid_two_dimensional_flat_support():
    cloud = np.zeros((5, 5, 3))
    cloud[:, :, :2] = np.mgrid[-6:7:3, -6:7:3].transpose(1, 2, 0)
    cloud[:, :, 2] = 57.
    assert top_plane(cloud, [0., 0.]) == (57., 25)
    for invalid in (cloud[:1], cloud*np.nan, cloud*[1, 0, 1], cloud+[0, 0, 12]):
        with pytest.raises(Rejected):
            top_plane(invalid, [0., 0.])
    cloud[:2, :, 2] = 45.
    with pytest.raises(Rejected):
        top_plane(cloud, [0., 0.])


def test_target_height_does_not_change_distractor_classification():
    report, frames = RotatedBox(4, swap=True, variable_height=True).execute(place=False)
    assert report['success'], report
    assert report['height_error_mm'] <= .5
    assert frames['hover_cloud_mm'].shape == (42, 54, 3)
    assert report['fits']['box']['top_returns'] >= 10


def test_grip_region_follows_tool_and_rejects_lost_box():
    from vial_retention import Retention
    monitor = Retention()
    monitor.set_box([26, 34], 57, np.pi/2)
    turn = np.diag([-1., -1., 1.])
    points = np.broadcast_to([17., 12., -20.], (8, 8, 3))
    image = np.full((120, 160), 40, np.uint8)
    image[30:90, 30:130] = 105
    zones = dict(status=np.full((8, 8), 5), count=np.ones((8, 8)),
                 sigma=np.ones((8, 8)), mm=np.full((8, 8), 60.))
    for i in range(6):
        phase = 'baseline' if i < 3 else 'lift'
        rot = np.eye(3) if i < 3 else turn
        if i == 4:
            points = points+[0, 0, -40]
            zones['mm'] += 25
            image[:, :70] = 40
        local = monitor.registered(points @ rot.T, rot, phase)
        result = monitor.update(i/15, image, np.zeros_like(image, bool), (85, 60), zones, local, phase)
        assert result['state'] == (['baseline']*3+['consistent','loss_candidate','lost'])[i]


def test_partial_box_requires_both_vertical_edges_and_depth():
    from vial_retention import Retention
    monitor = Retention(interior_px=11)
    monitor.set_box([26., 34.], 50., 0.)
    image = np.full((120, 160), 40, np.uint8)
    image[20:100, 60:120] = 105
    mask = np.zeros_like(image, bool)
    points = np.broadcast_to([13., 0., -18.], (8, 8, 3)).copy()
    zones = dict(status=np.full((8, 8), 5), count=np.ones((8, 8)),
                 sigma=np.ones((8, 8)), mm=np.full((8, 8), 60.))

    def check(i):
        return monitor.update(i/15, image, mask, (90, 60), zones, points,
                              'baseline' if i < 3 else 'lift')['state']

    assert [check(i) for i in range(3)] == ['baseline']*3
    image[40:72, 39:60] = 105
    assert check(3) == 'consistent'
    zones['mm'][:2] += 5
    assert check(4) == 'changed'
    zones['mm'][:2] -= 5
    points[:2, :, 0] = 20
    assert check(5) == 'changed'
    points[:2, :, 0] = 13
    image[20:24, 60:120] = 40
    image[100:104, 60:120] = 105
    assert check(6) == 'changed'
