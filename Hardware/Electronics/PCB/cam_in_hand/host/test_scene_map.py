import unittest
import numpy as np
from scene_map import SceneMap


class SceneTests(unittest.TestCase):
    def setUp(self):
        self.scene = SceneMap(10000)

    def sample(self, t, z=200., session=1, veto=False, **extra):
        r = dict(reference_us=t, left_mm=np.array([[[0.,0.,float(z)]]]),
                 base_mm=np.array([[[float(z),0.,0. if np.isfinite(z) else np.nan]]]), **extra)
        channel = dict(duration_us=100, uncertainty_us=10, usable=True, sequence=7)
        channels = dict.fromkeys(['range','thermal_0','thermal_1','hand_camera'],channel)
        return self.scene.update(r,session,channels,dict(residual_mm_s=500,budget_mm=2),veto)

    def test_hidden_and_revealed(self):
        for depth in (200,250,150):
            self.scene.reset()
            first = self.sample(100)
            hidden = self.sample(200,np.nan)
            self.assertFalse(hidden['scene_live'].item())
            self.assertEqual(hidden['scene_age_us'].item(),100)
            self.assertTrue(np.isnan(hidden['scene_delta_z_mm']).all())
            new = self.sample(300,depth)
            self.assertEqual(new['scene_delta_z_mm'].item(),depth-200)
            self.assertEqual(new['scene_prior_age_us'].item(),200)
            self.assertEqual(first['scene_base_mm'][0,0,0],200)

    def test_expire_reconnect_and_rewind(self):
        for t,session in [(10101,1),(300,2),(99,1)]:
            self.scene.reset()
            self.sample(100)
            self.sample(200,np.nan)
            r = self.sample(t,np.nan,session)
            self.assertTrue(np.isnan(r['scene_base_mm']).all())
            self.assertTrue(np.isnan(r['scene_age_us']).all())

    def test_disagreement_freshness_and_veto(self):
        obs = dict(range_observed_us=100, range_observed_base_mm=np.ones((1,3,3)),
                   range_usable=np.array([[True,False,False]]),
                   range_disagreement=np.array([[False,True,False]]))
        first = self.sample(100,**obs)
        self.assertTrue(first['scene_range_new'])
        np.testing.assert_array_equal(first['scene_range_stereo_support'],[[1,-1,0]])
        self.assertTrue(np.isnan(first['scene_range_base_mm'][0,1]).all())
        self.assertTrue(np.isfinite(obs['range_observed_base_mm']).all())
        again = self.sample(5000,**obs)
        self.assertFalse(again['scene_range_new'])
        self.assertFalse(again['scene_range_within_budget'])
        self.assertNotIn('scene_range_base_mm',self.sample(5100,veto=True))
        self.assertNotIn('scene_range_base_mm',self.sample(5200))

    def test_distinct_subpage_and_hand_timestamps(self):
        data = self.sample(200,hand_us=195,hand_mono8=np.array([[42,91]]),
                           hand_jaw_mask=np.array([[True,False]]),
                           hand_stereo_index=np.array([[-1,0]]), thermal_0_C_us=130,
                           thermal_0_support_base_mm=np.ones((1,1,3)),thermal_0_C=np.array([[23.]]))
        self.assertEqual(data['scene_hand_camera_mono8'].item(),91)
        self.assertEqual(data['scene_thermal_0_age_us'],70)
        self.assertEqual(data['scene_hand_camera_age_us'],5)
        self.assertNotIn('scene_thermal_1_C',data)

    def test_relief_preserves_conflict_and_expires(self):
        y,x = np.indices((42,54))
        p = np.stack((4*x,4*y,0.02*x),axis=-1)
        p[4:8,7:11,2] += 35
        p[4:8,11:15,2] += 60
        p[5,9] = np.nan
        p[25,32,2] += 22
        original = p.copy()
        conflict = np.zeros_like(x,bool)
        conflict[4:8,11:15] = True
        obs = dict(range_observed_us=100,range_observed_base_mm=p,
                   range_usable=np.zeros_like(conflict),range_disagreement=conflict)
        r = self.sample(100, **obs)
        label = r['scene_range_relief_label']
        self.assertEqual(label[5,9],0)
        self.assertEqual(label[25,32],0)
        patches = r['scene_range_relief_patches']
        np.testing.assert_allclose(patches[:,3:],[[35,15,0,0],[60,16,0,16]],atol=1e-8)
        self.assertTrue(np.isnan(r['scene_range_base_mm'][conflict]).all())
        np.testing.assert_equal(original,p)
        r = self.sample(5000)
        self.assertFalse(r['scene_range_within_budget'])
        self.assertFalse(r['scene_range_new'])
        self.assertNotIn('scene_range_relief_patches',self.sample(5100,session=2))

    def test_no_relief_without_level_spatial_support(self):
        from wrist_relief import relief
        y,x = np.indices((42,54))
        for points in [np.stack((x*4,y*4,x*2),-1), np.stack((x*4,x*4,x*0),-1),
                       np.full((42,54,3),np.nan),np.ones((8,8,3))]:
            self.assertEqual(relief(points,np.zeros(points.shape[:2])),{})


class CloudTests(unittest.TestCase):
    def test_source_identity_and_freshness(self):
        from scene_map import measured_cloud
        r = dict(reference_us=100, scene_hand_veto=False,
                 base_mm=np.arange(12.).reshape(1,4,3), scene_live=np.array([[1,0,1,1]],bool),
                 scene_jaw_mask=np.array([[0,0,1,0]],bool), confidence=np.ones((1,4),np.float32),
                 scene_range_new=True, scene_range_within_budget=True, range_observed_us=95,
                 scene_range_base_mm=np.arange(18.).reshape(1,6,3)+20,
                 scene_range_stereo_support=np.array([[0,1,-1,0,0,0]]),
                 range_disagreement=np.array([[0,0,1,0,0,0]],bool),
                 range_sigma_mm=np.array([[1,2,1,1,1,1]]),
                 range_status=np.array([[5,5,5,5,0,5]]),
                 range_target_count=np.array([[1,1,1,2,1,1]]),
                 scene_hand_camera_new=True, scene_hand_camera_within_budget=True, hand_us=96,
                 hand_stereo_index=np.array([[3,-1,-1,0]]),
                 hand_range_index=np.array([[-1,1,0,-1]]),
                 hand_jaw_mask=np.array([[0,0,0,1]],bool))
        r['scene_range_base_mm'][0,5,1] = np.nan
        out = measured_cloud(r)
        np.testing.assert_equal(out['scene_cloud_source'], [0,0,1,2])
        np.testing.assert_equal(out['scene_cloud_source_index'], [0,3,0,1])
        np.testing.assert_equal(out['scene_cloud_base_mm'][:,0], [0,9,20,23])
        np.testing.assert_equal(out['scene_cloud_wrist_pixel'], [-1,0,2,1])
        np.testing.assert_equal(out['scene_cloud_range_sigma_mm'], [np.nan,np.nan,1,2])
        np.testing.assert_equal(out['scene_cloud_stereo_confidence'], [1,1,np.nan,np.nan])
        for change in ({'scene_range_new':False}, {'scene_range_within_budget':False},
                       {'range_observed_us':101}, {'scene_hand_veto':True}):
            out = measured_cloud(dict(r,**change))
            np.testing.assert_equal(out['scene_cloud_source'], [0,0])
        for change in ({'scene_hand_camera_new':False},{'hand_us':101},{'scene_hand_veto':True}):
            self.assertTrue((measured_cloud(dict(r,**change))['scene_cloud_wrist_pixel']==-1).all())


def test_cloud_raster_order_and_masking(monkeypatch):
    import fusion
    from scene_map import measured_cloud
    rng = np.random.default_rng(734)
    for size in [(480,640), (800,1280), (2,3)]:
        xyz = rng.normal(size=(*size,3))
        xyz[0,:3] = np.diag([np.nan, np.inf, -np.inf])
        live = rng.random(size) > .22
        live[0,:3] = True
        jaw = rng.random(size) < .08
        jaw[0,:3] = False
        r = dict(base_mm=xyz, scene_live=live, scene_jaw_mask=jaw,
                 confidence=rng.random(size,dtype=np.float32), scene_hand_veto=False,
                 scene_hand_camera_new=True, scene_hand_camera_within_budget=True,
                 hand_us=55, reference_us=56, hand_jaw_mask=jaw,
                 hand_stereo_index=np.arange(live.size).reshape(size))
        if size == (2,3):
            live[1] = False
        actual = measured_cloud(r)
        with monkeypatch.context() as patch:
            patch.setattr(fusion,'_native',None)
            reference = measured_cloud(r)
        ids = np.flatnonzero(live & ~jaw & np.isfinite(xyz).all(axis=2))
        np.testing.assert_array_equal(actual['scene_cloud_source_index'], ids)
        np.testing.assert_array_equal(actual['scene_cloud_wrist_pixel'], ids)
        for key in reference:
            np.testing.assert_array_equal(actual[key], reference[key], strict=True)


def test_history_native_equivalence_and_previous_frame_ownership(monkeypatch):
    import fusion
    def run():
        scene = SceneMap(100)
        frames = []
        for t,z in [(1,100),(50,np.nan),(101,80),(150,-1),(202,np.inf),(209,60)]:
            left = np.array([[[1,2,z],[1,3,t]]],np.float32)
            r = dict(reference_us=t,left_mm=left,base_mm=left.astype(float))
            frames.append(scene.update(r,1,{},{}))
        return frames
    got = run()
    assert got[0]['scene_base_mm'][0,0,2] == 100
    assert got[2]['scene_delta_z_mm'][0,0] == -20
    assert np.isnan(got[4]['scene_base_mm'][0,0,2])
    monkeypatch.setattr(fusion,'_native',None)
    for frame,ref in zip(got,run()):
        for key in ref:
            np.testing.assert_array_equal(frame[key],ref[key])
