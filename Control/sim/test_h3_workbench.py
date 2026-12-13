"""No hardware. Exercise H3 registration and two independent light paths."""
import unittest
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from workbench_vision import MuJoCoPlant, Workbench, transform, frames_mm, WristInertia, physics
from functools import partial

# This module preserves the historical H3/OH3 optical baseline explicitly.
# Current default-launch coverage lives in test_pcb_geometry.py.
MuJoCoPlant = partial(MuJoCoPlant, oblique_oh3=False, rgb_oh4=False, h4_geometry=False)


class HandRingTest(unittest.TestCase):
    def test_folded_rays_to_host(self):
        from workbench_vision import vision_plant, OBLIQUE, FOLDED, Record, HAND_IMAGE
        from fusion import register_hand
        p = vision_plant(OBLIQUE)
        with self.assertRaises(ValueError):
            Workbench(p, wrist_profile=FOLDED)
        w = Workbench(p, wrist_profile=OBLIQUE)
        self.assertEqual(w.cal['revision'],4)
        np.testing.assert_allclose(w.cal['right_from_left'][:3,3],[-42,0,0],atol=1e-8)
        np.testing.assert_allclose(w.cal['base_from_left'][:3,3],[-21,-560,980])
        view = transform(p.data.cam('wrist_cam'),True)
        pose = transform(p.data.body('j7_tool'))
        cal = w.cal['hand']['camera']
        self.assertAlmostEqual(np.linalg.det(cal['wrist_from_sensor'][:3,:3]),1)
        self.assertTrue(.59 < w.wrist_support.mean() < .61)
        uv = np.array([[640,400],[550,290],[850,510]])
        rays = w.rays['wrist_cam'][uv[:,1],uv[:,0]]
        points = view[:3,3] + np.einsum('ij,nj->ni',view[:3,:3],w.virtual_mm+100*rays)
        frame = Record(HAND_IMAGE,7,43,7,1,0,1000,50,14,bytes(1280*800))
        answer = register_hand(points[None],frame,frame,[(900,pose),(1100,pose)],
                               cal,~w.wrist_support,1)
        np.testing.assert_array_equal(answer['hand_stereo_index'][uv[:,1],uv[:,0]],[0,1,2])

    def test_table_bias_requires_independent_stereo_and_angular_support(self):
        from workbench_vision import table_bias_screen
        y,x = np.mgrid[-440:-260:4,-140:-60:4]
        table = np.stack([x,y,np.zeros_like(x)],axis=-1)
        origin = np.array([-120,-180,120])
        unit = (table-origin)/np.linalg.norm(table-origin,axis=-1,keepdims=True)
        for bias in (-3,0,3):
            answer = table_bias_screen(table,table+bias*unit,origin)
            self.assertAlmostEqual(answer['table_bias_mm'],bias)
            self.assertEqual(answer['table_bias_suspect'],bool(bias))
        self.assertIsNone(table_bias_screen(table+np.array([0,0,25]),table,origin))
        self.assertIsNone(table_bias_screen(table,np.repeat(table[:1],25,axis=0),origin))

    def test_portrait_host_projection(self):
        from workbench_vision import WRIST_PROFILES, Record, HAND_IMAGE
        from fusion import register_hand
        p = MuJoCoPlant(0,0,model_name='workbench')
        p.set_preview_feedback([12,17,-23,15,8,-9,63,28])
        self.assertEqual(len({v[0] for v in WRIST_PROFILES.values()}),len(WRIST_PROFILES))
        for profile,(revision,width,focal) in WRIST_PROFILES.items():
            if focal is None:
                continue
            w = Workbench(p,wrist_profile=profile)
            cal = w.cal['hand']['camera']
            cols,rows = cal['size']
            self.assertEqual(cols,width)
            uv = np.array([[cols//2,rows//2],[cols//4,rows//3],[cols*7//8,rows//2]])
            rays = w.rays['wrist_cam'][uv[:,1],uv[:,0]]
            # Physical camera extrinsics before the portrait calibration.
            view = transform(p.data.cam('wrist_cam'),True)
            points = view[:3,3] + 100*rays @ view[:3,:3].T
            pose = transform(p.data.body('j7_tool'))
            record = Record(HAND_IMAGE,7 if width==1280 else 3,43,7,1,0,1000,50,revision,bytes(cols*rows))
            answer = register_hand(points[None],record,record,[(900,pose),(1100,pose)],
                                   cal,~w.wrist_support,1)
            np.testing.assert_array_equal(answer['hand_stereo_index'][uv[:,1],uv[:,0]],[0,1,2])
            self.assertGreater(rays[2,1],0)
            self.assertAlmostEqual(np.linalg.det(cal['wrist_from_sensor'][:3,:3]),1)

    def test_imu_transport_to_optics(self):
        p = MuJoCoPlant(0,0,model_name='workbench')
        m,d = p.model,p.data
        imu = WristInertia(m)
        np.testing.assert_allclose(imu.offsets['wrist_cam'], [-.044,-.01559,.028514])
        d.qpos[p._qpos_adr] = [.2,-.4,.1,.2,-.3,.3,.5]
        d.qvel[p._dof_adr] = [.6,-.3,.9,.1,-.8,.4,-1.7]
        mj.mj_forward(m,d)
        hw = p.read_sensors()
        rot = d.body('h3_ring_trial').xmat.reshape(3,3).T
        truth = np.empty(6)
        # Manufacture an exact constant-alpha history to isolate the geometric
        # transform from the separately measured finite-difference error.
        mj.mj_objectAcceleration(m,d,mj.mjtObj.mjOBJ_SITE,
                                 m.site('wrist_imu_candidate').id,truth,0)
        previous = dict(hw, trial_wrist_gyro=hw['trial_wrist_gyro']-rot@truth[:3]*.002403)
        self.assertFalse(imu.sample(0,previous))
        result = imu.sample(2403,hw)
        for name in imu.offsets:
            mj.mj_objectAcceleration(m,d,mj.mjtObj.mjOBJ_CAMERA,m.cam(name).id,truth,0)
            np.testing.assert_allclose(result['trial_wrist_'+name+'_specific_force_m_s2'],
                                       rot@truth[3:],atol=1e-9,rtol=0)
        self.assertFalse(imu.sample(2403,hw))
        self.assertFalse(imu.sample(4807,hw))
        self.assertFalse(imu.sample(9615,hw))
        self.assertFalse(imu.sample(12019,dict(hw,trial_wrist_gyro=[1,np.nan,2])))
        self.assertFalse(imu.sample(14423,hw))

    def test_asynchronous_wrist_samples(self):
        samples, seen = [], set()
        pages = {}
        def capture(t,hw,action,record,feed):
            samples.extend(hw['trial_wrist_samples_us_accel_gyro'][:,0])
            self.assertEqual(samples[-1],hw['trial_wrist_imu_us'])
            self.assertTrue(0 <= t-samples[-1] < 2404)
            for source in ('wrist','tof','thermal_0','thermal_1'):
                key = 'raw_event_'+source
                if key+'_us' in record:
                    seen.add(source)
                    age = record[key+'_us']-record[key+'_imu_us']
                    self.assertEqual(record[key+'_imu_age_us'],age)
                    self.assertTrue(0 <= age < 2404)
                    self.assertTrue(np.isfinite(record[key+'_specific_force_ring_m_s2']).all())
                    if source.startswith('thermal_'):
                        prefix = 'async_'+source+'_'
                        self.assertEqual(record[prefix+'us'],record[key+'_us'])
                        self.assertEqual(record[prefix+'age_us'],t-record[key+'_us'])
                        self.assertEqual(record[prefix+'sequence'],record[key+'_sequence'])
                        self.assertFalse(record[prefix+'stereo_time_usable'])
                        self.assertNotIn(source+'_C',record)
                        self.assertFalse(record['snapshot_complete'])
                        valid = record[prefix+'valid']
                        self.assertTrue(valid.any())
                        np.testing.assert_allclose(np.linalg.norm(record[prefix+'direction'][valid],axis=1),1)
                        pages[source] = record[prefix+'us']
        physics(capture,140000)
        self.assertEqual(seen,{'wrist','tof','thermal_0','thermal_1'})
        self.assertEqual(samples,[200000+j*1000000//416 for j in range(56)])
        self.assertEqual(pages,{'thermal_0':261900,'thermal_1':324400})

    def test_reject_wrong_controller_geometry(self):
        from workbench_vision import feedback_frames_mm
        p = MuJoCoPlant(model_name='workbench', init_q1_rad=0, init_q2_rad=0)
        hw = p.read_sensors()
        with self.assertRaises(ValueError):
            feedback_frames_mm(dict(hw, fusion_source_state='compact'))
        for field in ('controller_tcp_m', 'controller_wrist_m'):
            changed = np.array(hw[field])
            changed[:2,:3] *= -1
            with self.assertRaises(ValueError):
                feedback_frames_mm(dict(hw, **{field:changed}))
        with self.assertRaises(ValueError):
            MuJoCoPlant(model_name='unknown')

    def test_v22_joint_feedback_and_trial_imu(self):
        from workbench_vision import feedback_frames_mm
        p = MuJoCoPlant(model_name="workbench", init_q1_rad=0, init_q2_rad=0)
        names = ['j1_turret','j2_upper_arm','j3_upper_roll','j4_forearm',
                 'j5_wrist1','j6_wrist2','j7_tool']
        np.testing.assert_allclose(frames_mm(np.zeros(7))[-1,:3,3], [0,-72.5,702])
        for q in [np.zeros(7), *(.37*np.eye(7)), [.4,-.5,.25,.6,-.3,.7,-.8],
                  [-.6,.4,-.35,-.7,.5,-.3,.9]]:
            p.data.qpos[p._qpos_adr] = q
            for rate in (0., 1.5, -2.):
                p.data.joint("j7_roll").qvel[0] = rate
                mj.mj_forward(p.model, p.data)
                values = p.read_sensors()
                frames = frames_mm(values['q'])
                expected = [transform(p.data.body(n)) for n in names]
                expected.append(transform(p.data.site('tcp_site')))
                np.testing.assert_allclose(frames, expected, atol=1e-6, rtol=0)
                np.testing.assert_allclose(feedback_frames_mm(values), expected[-2:], atol=1e-6, rtol=0)
                np.testing.assert_allclose(values['trial_wrist_gyro'], [0,-rate,0], atol=1e-10)
                np.testing.assert_allclose(values['trial_wrist_gyro_sensor'], [0,0,-rate], atol=1e-10)
                raw = values['trial_wrist_accel_sensor']
                np.testing.assert_allclose(values['trial_wrist_accel'],
                                           [raw[0],raw[2],-raw[1]], atol=1e-9)
        for bad in ([0]*6, [0]*6+[np.nan]):
            with self.assertRaises(ValueError):
                frames_mm(bad)

    def test_visible_vial(self):
        p = MuJoCoPlant(model_name='workbench', init_q1_rad=0, init_q2_rad=0)
        w = Workbench(p)
        p.data.joint('vial_red_free').qpos[:3] = p.data.body('j7_tool').xpos + [0, -.27009, 0]
        mj.mj_forward(p.model, p.data)
        image, masked = w.cast('wrist_cam')
        self.assertGreater(w.visibility['wrist_cam'], 1000)
        self.assertTrue(np.any((image > 0) & ~masked))
        self.assertTrue(np.any(w.cast('hand_thermal') == 3800))
        zones = w.cast('hand_tof')
        self.assertTrue(np.any((zones['mm'] >= 180) & (zones['mm'] <= 220)))

    def test_mount(self):
        plant = MuJoCoPlant(model_name="workbench")
        w = Workbench(plant)
        self.assertEqual(w.cal['hand']['revision'], 9)
        for roll in (0, .7):
            plant.data.joint('j7_roll').qpos[0] = roll
            mj.mj_forward(plant.model, plant.data)
            inv = np.linalg.inv(transform(plant.data.body('j7_tool')))
            for name, expected in [('wrist_cam', [0, -70.09, 43.514]),
                                   ('hand_thermal', [-30.759145, -68.095, -30.759145]),
                                   ('hand_tof', [30.759145, -61.235, -34.975145])]:
                pose = inv @ transform(plant.data.cam(name), True)
                np.testing.assert_allclose(pose[:3, 3], expected, atol=1e-7)
                np.testing.assert_allclose(pose[:3, 2], [0, -1, 0], atol=1e-7)
            np.testing.assert_allclose((inv @ transform(plant.data.site('hand_tof_tx')))[:3, 3],
                                       [30.759145, -61.235, -27.809145], atol=1e-7)

    def test_precision_minimum_and_emitter_shadow(self):
        for mm, shadow, valid in [(49, False, False), (50, False, True),
                                  (100, False, True), (100, True, False)]:
            with self.subTest(mm=mm, shadow=shadow):
                # A small opaque obstruction halfway along Tx -> target.
                obstacle = '<geom type="sphere" pos=".003583 0 -.05" size=".001"/>' if shadow else ''
                model = mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
                    <camera name="hand_tof"/>
                    <site name="hand_tof_tx" pos=".007166 0 0"/>
                    <geom type="plane" size="1 1 .01" pos="0 0 -{mm/1000}"/>
                    {obstacle}</worldbody></mujoco>""")
                data = mj.MjData(model)
                mj.mj_forward(model, data)
                w = Workbench.__new__(Workbench)
                w.plant = SimpleNamespace(model=model, data=data)
                w.visibility, w.vial = {}, 0
                w.rays = {'hand_tof': np.array([[[0., 0., 1.]]])}
                zone = w.cast('hand_tof')[0, 0]
                self.assertEqual(zone['mm'], mm if valid else 0)
                self.assertEqual(zone['count'], int(valid))
                self.assertEqual(zone['status'], 5 if valid else 0)


if __name__ == '__main__':
    unittest.main()


def test_single_thermal_startup_and_page_replacement(monkeypatch):
    """Exercise the actual host stream and timing with a cheap wrist image fixture."""
    import json
    from workbench_vision import RECESSED, Exposure

    # Optical integration is tested separately. Keep both thermal pages live.
    monkeypatch.setattr(Exposure, '__init__', lambda self, view, lens: setattr(self, 'view', view))
    monkeypatch.setattr(Exposure, 'capture', lambda self, midpoint: self.view.cast('wrist_cam'))
    seen = []
    def capture(t, hw, action, record, feed):
        decision = json.loads(record['snapshot_json'])
        pages = decision['thermal_observation']['pages']
        assert [p['half'] for p in pages] == [0, 1]
        assert all(p['midpoint_us'] + p['age_us'] == t for p in pages)
        assert all(0 <= p['age_us'] < 125000 for p in pages)
        assert not decision['complete']
        assert feed is None
        if not seen:
            assert pages[1]['stereo_time_usable'] and pages[1]['age_us'] == 0
            assert not pages[0]['stereo_time_usable']
            assert 'thermal_1_visibility_error' not in record
            assert record['thermal_1_candidate'].sum() > 0
            assert record['thermal_1_visible'].sum() < record['thermal_1_candidate'].sum()
            np.testing.assert_equal(np.isfinite(record['thermal_1_C']),record['thermal_1_visible'])
            assert np.isfinite(record['thermal_1_raw_C']).sum() == pages[1]['valid_cells']
        seen.append([p['midpoint_us'] for p in pages])
    bench = physics(capture, 85000, wrist_profile=RECESSED+'-focus50')
    assert bench.preroll_us == 125000
    assert seen == [[278566, 341066]] * 4 + [[403566, 341066]]


def test_h4_optical_event_stream(monkeypatch):
    """Only the H4 optical streams should enter replay, even with a trial IMU."""
    import json
    from workbench_vision import H4_MACRO, Exposure
    monkeypatch.setattr(Exposure, '__init__', lambda self, view, lens: setattr(self, 'view', view))
    monkeypatch.setattr(Exposure, 'capture', lambda self, midpoint: self.view.cast('wrist_cam'))
    seen = []
    frames = []

    def capture(t, hw, action, record, feed):
        assert not any('thermal' in k for k in (*hw, *record))
        decision = json.loads(record['snapshot_json'])
        assert decision['sensor_profile'] == 'H4-optical-v1'
        xyz = record['surface_history_mm']
        ages = record['surface_age_us']
        masks = record['surface_source_mask']
        assert xyz.shape == (len(ages), 3) and masks.shape == ages.shape
        assert np.all((ages >= 0) & (ages <= t - (frames or [t])[0]))
        assert bool(len(xyz)) == (len(frames) >= 2)
        tool = np.asarray(hw['controller_tcp_m'])[:3, 3] * 1000
        assert (np.linalg.norm(xyz-tool, axis=1) > 60).all()
        if len(frames) >= 2 and 'raw_event_tof_us' in record:
            assert np.any((ages == 0) & ((masks & 6) != 0))
        frames.append(t)
        patches = record['scene_tool_surfaces']
        assert patches.shape[1] == 8
        if 'raw_event_tof_us' not in record:
            assert not len(patches)
        else:
            assert len(patches) >= 2 and (patches[:, 5] >= patches[:, 6]).all()
            assert np.isfinite(patches).all()
        assert 'thermal' not in str(decision)
        if 'raw_event_tof_us' in record:
            assert record['raw_event_tof_us'] == record['raw_event_wrist_us'] == t
            assert 'trial_wrist_gyro' in hw
            bad = record['range_disagreement'].ravel()
            source = record['scene_cloud_source'] > 0
            assert not bad[record['scene_cloud_source_index'][source]].any()
            if bad.any():
                assert not decision['complete'] and feed is None
            seen.append(t)

    bench = physics(capture, 85000, wrist_profile=H4_MACRO)
    assert 'thermal' not in bench.cal and 'hand_thermal' not in bench.rays
    assert seen == [341066, 407733]
    assert len(frames) >= 5
