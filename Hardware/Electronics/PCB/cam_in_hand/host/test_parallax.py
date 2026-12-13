import unittest
from dataclasses import replace
from unittest.mock import patch
import numpy as np
from parallax import AxisCheck
from split_distance import Split, benchmark
from stream import encode, RANGE_L9, STREAM_GAP, Record


class Parallax(unittest.TestCase):
    def setUp(self):
        self.texture = np.random.default_rng(13).integers(0,256,(480,640),np.uint8)
        self.mask = np.zeros(self.texture.shape,bool)
        self.camera = dict(K=[[300,0,320],[0,300,240],[0,0,1]],D=[0]*5,projection='pinhole')

    def observe(self,history,us,x,texture=None):
        pose = np.eye(4)
        pose[0,3] = x
        view = np.roll(self.texture if texture is None else texture,-round(x*1.5),axis=1)
        return history.observe(view,self.mask,pose,us,self.camera,50,
                               max_age_us=200000,min_baseline_mm=30)

    def test_translation_and_expiry(self):
        h = AxisCheck()
        self.assertIsNone(self.observe(h,5000,-50))
        self.assertIsNone(self.observe(h,45000,-30))
        point = self.observe(h,105000,0)
        np.testing.assert_allclose(point['base_mm'],[0,0,200],atol=.05)
        self.assertEqual(point['previous_us'],5000)
        point['base_mm'][:] = 0
        np.testing.assert_allclose(self.observe(h,105000,0)['base_mm'],[0,0,200],atol=.05)
        self.assertIsNone(self.observe(h,105000,1))
        self.assertIsNone(self.observe(h,104999,0))
        self.assertIsNone(self.observe(h,305000,50))

    def test_ambiguity_and_occlusion(self):
        repeated = np.tile(self.texture[:,:20],(1,32))
        for texture in (repeated,np.zeros_like(self.texture)):
            h = AxisCheck()
            self.observe(h,5000,-50,texture)
            self.assertIsNone(self.observe(h,105000,0,texture))
        for x in (320,395):
            self.mask[:] = False
            self.mask[240,x] = True
            h = AxisCheck()
            self.observe(h,5000,-50)
            self.assertIsNone(self.observe(h,105000,0))

    def test_correlated_pose_and_range_bias_remains_unobservable(self):
        # A 3% translation scale error can mimic the very same +6 mm error
        # in ToF. Agreement alone must never qualify the installed pose.
        h = AxisCheck()
        pose = np.eye(4)
        pose[0,3] = -51.5
        h.observe(np.roll(self.texture,75,axis=1),self.mask,pose,5000,self.camera,50,
                  max_age_us=200000,min_baseline_mm=30)
        estimate = self.observe(h,105000,0)
        self.assertAlmostEqual(estimate['base_mm'][2],206,delta=.05)

    def test_bias_and_gap_in_encoded_replay(self):
        for bias,interrupt in ((0,False),(6,False),(0,True)):
            def inject(r):
                if r.kind!=RANGE_L9:
                    return encode(r)
                raw = np.frombuffer(r.payload,'<u2').copy()
                raw[::3] += bias
                data = encode(replace(r,payload=raw.tobytes()))
                if interrupt:
                    data = encode(Record(STREAM_GAP,0,43,7,0,0,0,0,0,b'\0'))+data
                return data
            with self.subTest(bias=bias,gap=interrupt), patch('benchmark_split.encode',inject):
                trial = Split('CIL914',780,parallax=True)
                if interrupt:
                    # Extra boundary records must also fail the clean-stream
                    # benchmark's count check after all outputs were scored.
                    with self.assertRaises(AssertionError) as failure:
                        benchmark(640,1,5,moving=True,geometry=trial)
                    stats = failure.exception.args[0]
                    self.assertEqual(stats['records'],181+15)
                    self.assertEqual(stats['stream_gaps'],15)
                    self.assertEqual(stats['snapshot_parallax_unavailable'],60)
                    self.assertEqual(stats['products'],60)
                    self.assertFalse(trial.agreed)
                else:
                    result = benchmark(640,1,5,moving=True,geometry=trial)
                    self.assertGreater(len(trial.visual),10)
                    self.assertLess(result['visual_max_mm'],.5)
                    if bias:
                        self.assertGreater(min(trial.disagreements),5)
                        self.assertFalse(trial.agreed)
                        self.assertEqual(result['snapshots'],0)
                        self.assertGreater(result['reasons']['snapshot_parallax_disagreement'],0)
                    else:
                        self.assertGreater(len(trial.agreed),10)
                        self.assertGreater(result['snapshots'],0)
