import numpy as np
import mujoco as mj
from workbench_vision import Workbench, vision_plant, H4_MACRO
from oh4_rgb import classify


def test_oh4_registered_color():
    p = vision_plant(H4_MACRO, rgb_oh4=True)
    bench = Workbench(p, wrist_profile=H4_MACRO)
    camera = bench.cal['rgb']
    origin = np.linalg.inv(bench.cal['base_from_left']) @ camera['base_from_rgb']
    np.testing.assert_allclose(origin[:3,3], [21,24,0], atol=1e-7)
    np.testing.assert_allclose(origin[:3,:3], np.eye(3), atol=1e-7)
    np.testing.assert_allclose(bench.cal['right_from_left'][0,3], -42, atol=1e-7, rtol=0)
    assert bench.cal['revision'] == 5
    mj.mj_forward(p.model,p.data)
    image, mask = bench.cast('oh4_rgb')
    assert image.shape == (480,640,3)
    for name in ('red','green','blue'):
        # Scoring uses geometry only to define the test query.
        xyz = p.data.geom('vial_'+name+'_geom').xpos * 1000
        assert classify(image,mask,camera,xyz) == name
        assert classify(image,np.ones_like(mask),camera,xyz) is None
        assert classify(np.full_like(image,200),mask,camera,xyz) is None


def test_red_track_requires_unique_visible_cluster_and_consistent_bearing():
    from oh4_rgb import locate_red
    rgb = np.zeros((80,100,3), np.uint8)
    assert locate_red(rgb, [25,25])[0] == 'missing'
    rgb[20:31,20:31,0] = 220
    assert locate_red(rgb, [25,25]) == ('matched', [25.,25.], 121, 0.)
    assert locate_red(rgb, [35,25])[0] == 'displaced'
    assert locate_red(rgb, [np.nan,25])[0] == 'unsupported'
    rgb[40:50,70:80,0] = 190
    assert locate_red(rgb, [25,25])[0] == 'ambiguous'
    assert locate_red(rgb[20:38], [25,5])[0] == 'unsupported'


def test_jaw_split_requires_compact_fragments_and_held_state():
    from oh4_rgb import locate_red
    rgb = np.zeros((50,50,3), np.uint8)
    rgb[20:30,16:22,0] = rgb[20:30,27:34,0] = 220
    assert locate_red(rgb, [25,25], held=True)[0] == 'ambiguous'
    rgb[20:30,22:27] = [234,186,22]
    assert locate_red(rgb, [25,25])[0] == 'ambiguous'
    state, _, area, _ = locate_red(rgb, [25,25], held=True)
    assert state == 'matched' and area == 130
    assert locate_red(rgb, [3,25], held=True)[0] == 'ambiguous'
    for gain in (1., .75, .5, .35):
        image = (gain*rgb).astype('u1')
        assert locate_red(image, [25,25], held=True)[0] == 'matched'
        image[:,22:27] = 50
        assert locate_red(image, [25,25], held=True)[0] == 'ambiguous'
    assert locate_red((.05*rgb).astype('u1'), [25,25], held=True)[0] == 'missing'


def test_release_needs_current_consecutive_color_and_wrist_confirmation():
    from oh4_rgb import release_ready
    colors = [dict(time_s=t, phase=8, state='matched') for t in [8.5,8.55,8.6]]
    wrist = [dict(time_s=8.6, state='consistent')]
    assert release_ready(8.6, colors, wrist)
    for change in (dict(time_s=8.5), dict(state='missing'), dict(phase=7)):
        assert not release_ready(8.6, [colors[0], dict(colors[1], **change), colors[2]], wrist)
    for change in (dict(time_s=8.61), dict(time_s=8.52), dict(state='lost')):
        assert not release_ready(8.6, colors, [dict(wrist[0], **change)])
    assert not release_ready(8.6, colors, [])
    assert not release_ready(8.6, colors[1:], wrist)


def test_oh4_preserves_color_for_learning():
    from vision_inputs import images
    import pytest
    name = 'observation.images.oh4_rgb'
    frame = np.zeros((240,320,3), np.uint8)
    frame[12,10] = [7,19,55]
    np.testing.assert_array_equal(images({'overhead_rgb8':frame},[name])[name],frame)
    with pytest.raises(ValueError):
        images({},[name])


def test_combined_workbench_surface_and_injected_range_fault(monkeypatch):
    """Same physics, same stereo. A biased ToF must prevent complete input."""
    from workbench_vision import physics
    original = Workbench.cast
    samples = []
    def collect(t, hw, action, r, feed):
        samples.append((r, feed))
    def biased(self, name, **kw):
        data = original(self, name, **kw)
        if name == 'hand_tof':
            data['mm'][data['status']==5] += 15
        return data
    for inject in (False,True):
        if inject:
            monkeypatch.setattr(Workbench,'cast',biased)
        physics(collect,duration_us=17000,wrist_profile=H4_MACRO,rgb_oh4=True)
    (clean,feed),(bad,withheld) = samples
    np.testing.assert_array_equal(clean['base_mm'],bad['base_mm'])
    np.testing.assert_array_equal(clean['stereo_plane_coefficients'],bad['stereo_plane_coefficients'])
    assert clean['snapshot_complete'] and feed is not None
    rows = clean['scene_color_rows']
    pixels = clean['scene_color_pixel']
    np.testing.assert_array_equal(clean['scene_color_rgb8'], clean['overhead_rgb8'].reshape(-1,3)[pixels])
    assert np.any((clean['scene_cloud_source'][rows] == 2) & (clean['scene_color_wrist_pixel'] >= 0))
    assert 'observation.images.oh4_rgb' in feed and 'observation.vision.surface' in feed
    used = clean['range_plane_used']
    assert used.sum() > 500 and np.all(clean['range_plane_count'][used]>=2)
    assert not used[~clean['range_reciprocal']].any()
    assert (abs(clean['range_raw_residual_mm'])>8).any()
    assert not clean['range_disagreement'].any()
    assert bad['range_disagreement'].any() and not bad['snapshot_complete'] and withheld is None
