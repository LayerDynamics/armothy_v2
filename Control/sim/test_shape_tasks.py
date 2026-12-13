"""Same images must support different commands without position or color shortcuts."""
import numpy as np
import pytest
from shape_tasks import ShapeLift, residual


def test_station_only_opposite_grasps_same_pixels():
    from shape_tasks import select_station, Workbench, H4_MACRO, Rejected
    records = []
    for shape, neighbor, station, strategy in (
        ('box', 'cylinder', 'low-x', 'flat'),
        ('cylinder', 'box', 'high-x', 'radial'),
    ):
        task = ShapeLift(shape)
        task.station = station
        task.neighbor_shape = neighbor
        result, frames = task.execute()
        assert result['success'] and result['strategy'] == strategy, result
        assert result['shape'] == shape
        records.append(frames)
    for key in ('search_left', 'search_right', 'search_rgb', 'search_masks', 'search_blocked'):
        np.testing.assert_array_equal(records[0][key], records[1][key])
    cal = Workbench(task.fixture(), wrist_profile=H4_MACRO).cal
    for bad in (np.zeros_like(frames['search_right']), np.roll(frames['search_right'], 50, axis=1)):
        with pytest.raises(Rejected):
            select_station(frames['search_left'], bad, frames['search_masks'], cal,
                           frames['search_rgb'], frames['search_blocked'], 'low-x')


def test_unknown_triangle_does_not_start_approach():
    task = ShapeLift('triangle')
    task.station = 'low-x'
    report, frames = task.execute()
    assert not report['success'] and report['shape'] is None
    assert 'approach_qpos' not in frames and 'qpos' not in frames
    assert report['reason'] == 'Ambiguous shape or color'


def test_radial_grip_requires_arc_and_height():
    from shape_tasks import confirm_radial, Rejected
    angles = np.linspace(-.7, .7, 40)
    side = np.column_stack((12*np.cos(angles), 12*np.sin(angles), np.linspace(4, 46, 40)))
    assert confirm_radial(side, [0, 0])['radius_mm'] == pytest.approx(12)
    for bad in (side*[1, 1, 0], side*[1, .1, 1], side*[1.5, 1.5, 1], side*np.nan):
        with pytest.raises(Rejected):
            confirm_radial(bad, [0, 0])


def test_prism_mesh_faces_match_visual_model():
    import mujoco as mj
    p = ShapeLift('hexagon').fixture()
    m, d = p.model, p.data
    mj.mj_resetData(m, d)
    mj.mj_forward(m, d)
    geom = m.geom('vial_red_geom')
    assert geom.type[0] == mj.mjtGeom.mjGEOM_MESH
    mesh = m.mesh(geom.dataid[0])
    start = mesh.vertadr[0]
    vertices = m.mesh_vert[start:start+mesh.vertnum[0]] @ d.geom(geom.id).xmat.reshape(3, 3).T * 1000
    assert len(vertices) == 12
    np.testing.assert_allclose(abs(vertices[:, 2]), 25, atol=1e-4)
    np.testing.assert_allclose(residual(vertices[:, :2], 'hexagon'), 0, atol=1e-4)
    assert residual(np.array([14., 8.]), 'hexagon') <= 0
    assert residual(np.array([14., 9.]), 'hexagon') > 0


def test_prism_transfer_uses_opposing_faces():
    report, frames = ShapeLift('hexagon', prism_deg=9.).execute(place=True)
    assert report['success'], report
    assert report['face_error_deg'] <= 2
    assert set(report['fits']) == {'hexagon', 'cylinder'}
    assert frames['on_tray'][171:].all()
    assert (frames['contacts'][50:172] == 2).all()


@pytest.mark.parametrize('swap', [False, True])
def test_same_color_different_geometry(swap):
    box, first = ShapeLift('box', swap).execute()
    cylinder, second = ShapeLift('cylinder', swap).execute()
    for key in ('search_left', 'search_right', 'search_rgb'):
        np.testing.assert_array_equal(first[key], second[key])
    for report in (box, cylinder):
        assert report['success'], report
        assert report['position_error_mm'] < 1
        assert report['rays'] >= 20 and report['residual_mm'] <= 1
        assert report['neighbor_drift_mm'] <= 1
    # Check actual tool alignment at closure as well as the stereo estimate.
    assert np.linalg.norm(first['tcp_mm'][35, :2]-first['vial_mm'][35, :2]) < 1
    assert abs(first['gap'][-1]-26) < .5
    assert abs(second['gap'][-1]-24) < .5


def test_geometry_contract():
    corners = np.array([[13, 16], [-13, -16]])
    assert np.allclose(residual(corners, 'box'), 0)
    assert np.all(residual(corners, 'cylinder') > 8)
    with pytest.raises(ValueError):
        residual(corners, 'other')


def test_rectangle_fragments_must_fit_projection_and_show_jaw():
    from oh4_rgb import locate_color
    image = np.zeros((60, 60, 3), np.uint8)
    image[19:29, 17:43] = [230, 40, 40]
    image[32:41, 19:41] = [230, 40, 40]
    bounds = np.array([[16, 18], [44, 42]])
    assert locate_color(image, [30, 30], 'red', held=True, bounds=bounds)[0] == 'ambiguous'
    image[29:32, 17:43] = [230, 210, 20]
    assert locate_color(image, [30, 30], 'red', held=True, bounds=bounds)[0] == 'matched'
    assert locate_color(image, [30, 30], 'red', held=True, bounds=bounds+5)[0] == 'ambiguous'
    assert locate_color(image, [30, 30], 'red', held=True)[0] == 'ambiguous'
    image[29:32, 17:43] = [122, 100, 35]
    assert locate_color(image, [30, 30], 'red', held=True, bounds=bounds)[0] == 'matched'
    image[29:32, 17:43] = [122, 122, 122]
    assert locate_color(image, [30, 30], 'red', held=True, bounds=bounds)[0] == 'ambiguous'


def test_wrist_glare_requires_unchanged_range_and_silhouette():
    from vial_retention import Retention
    monitor = Retention(interior_px=11)
    image = np.full((120, 160), 25, np.uint8)
    image[20:100, 60:110] = 65
    mask = np.zeros_like(image, bool)
    zones = dict(status=np.full((8, 8), 5), count=np.ones((8, 8)),
                 sigma=np.ones((8, 8)), mm=np.full((8, 8), 60.))
    points = np.zeros((8, 8, 3))
    points[:, :, 2] = -15

    def check(n):
        return monitor.update(n/15, image, mask, (85, 60), zones, points,
                              'baseline' if n < 3 else 'lift')['state']

    assert [check(n) for n in range(3)] == ['baseline']*3
    y, x = np.mgrid[20:100, 60:110]
    image[20:100, 60:110] = 65 + 14*np.exp(-((x-85)**2+(y-60)**2)/260)
    assert check(3) == 'consistent'
    zones['mm'] += 6
    assert check(4) == 'changed'
    zones['mm'] -= 6
    image[20:100, 60:70] = 25
    assert check(5) == 'changed'


def test_cylinder_monitor_rejects_slip_and_loss_with_table_bridge():
    from vial_retention import Retention
    monitor = Retention(interior_px=11)
    image = np.full((120, 160), 40, np.uint8)
    image[20:100, 60:110] = 105
    mask = np.zeros_like(image, bool)
    zones = dict(status=np.full((8, 8), 5), count=np.ones((8, 8)),
                 sigma=np.ones((8, 8)), mm=np.full((8, 8), 60.))
    points = np.zeros((8, 8, 3))
    points[:, :, 2] = -15

    def check(n):
        return monitor.update(n/15, image, mask, (85, 60), zones, points,
                              'baseline' if n < 3 else 'lift')['state']

    assert [check(n) for n in range(3)] == ['baseline']*3
    image[50:59, 30:60] = 105
    assert check(3) == 'consistent'
    image[50:65, 30:60] = 105
    assert check(4) == 'consistent'
    zones['mm'][:3] += 5
    assert check(5) == 'changed'
    zones['mm'][:3] -= 5
    image[20:100, 60:70] = 40
    assert check(6) == 'changed'
    image[:, 60:] = 40
    zones['mm'] += 20
    points[:, :, 0] = 25
    assert check(7) == 'loss_candidate'
    assert check(8) == 'lost'


def test_carry_past_same_color_neighbor_and_verify_after_release():
    report, frames = ShapeLift('cylinder', swap=True).execute(place=True)
    assert report['success'] and all(report['checks'].values()), report
    assert len(report['landing_observations']) == 32
    assert np.linalg.norm(frames['tray_xy'][0]-frames['vial_mm'][-1, :2]) <= 1
    assert frames['phase'][-1] == 11
    assert frames['contacts'][-1] == 0
