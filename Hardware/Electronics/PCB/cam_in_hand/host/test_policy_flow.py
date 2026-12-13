"""Replay the maintained split timing schedule through the policy reader."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from split_distance import Split, benchmark

sys.path.insert(0,str(Path(__file__).resolve().parents[5]/'Control'/'sim'))
from vision_inputs import VisionInput, features, images, CAMERAS


class PolicyFlow(unittest.TestCase):
    def test_moving_profiles(self):
        for width in (640,1280):
            with self.subTest(width=width), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp)/'scene.npz'
                clock = Path(tmp)/'clock.json'
                clock.write_text(json.dumps(dict(identity=[42,1,3],valid_us=[1,1500000],
                    host_start_us=1,uncertainty_us=5,scale=1)))
                reader = VisionInput(path,clock,50000)
                seen = []
                class Probe(Split):
                    def score(inner,r):
                        super().score(r)
                        if not r['snapshot_complete']:
                            return
                        np.savez(path,**r)
                        t = r['reference_us']
                        with patch('vision_inputs.time.monotonic_ns',return_value=int((t+10000)*1000)):
                            data = reader.read()
                            with self.assertRaises(ValueError):
                                reader.read()
                        seen.append(t)
                        if len(seen)==1:
                            self.check_inputs(data)
                            with patch('vision_inputs.time.monotonic_ns',return_value=int((t+50100)*1000)):
                                with self.assertRaises(ValueError):
                                    VisionInput(path,clock,50000).read()
                benchmark(width,1,5,moving=True,geometry=Probe('CIL023',930))
                self.assertEqual(len(seen),8)

    def check_inputs(self,data):
        for key,source in CAMERAS.items():
            np.testing.assert_equal(images(data,[key])[key][...,0],data[source])
        baseline = features(data)
        for key,target in [('thermal_0_C','thermal'),('thermal_1_C','thermal'),
                           ('thermal_0_raw_C','thermal'),('thermal_1_raw_C','thermal'),
                           ('hand_range_z_mm','hand'),('hand_range_index','hand'),
                           ('range_sigma_mm','range'),('range_observed_base_mm','range'),
                           ('scene_age_us','scene'),('hand_jaw_mask','hand'),
                           ('scene_hand_camera_age_us','timing')]:
            changed = dict(data)
            changed[key] = ~data[key] if data[key].dtype==bool else data[key]+1
            name = 'observation.vision.'+target
            self.assertFalse(np.array_equal(features(changed)[name],baseline[name]),key)
            del changed[key]
            with self.assertRaises(KeyError):
                features(changed)
        self.assertTrue(all(np.isfinite(x).all() for x in baseline.values()))
        self.assertEqual(data['thermal_0_raw_C'].shape,(24,32))
        self.assertEqual(np.isfinite(data['thermal_0_raw_C']).sum(),384)
