import unittest
import numpy as np
from surface_history import SurfaceHistory


class HistoryTest(unittest.TestCase):
    def setUp(self):
        self.history = SurfaceHistory()

    def send(self, t, x=(100.,), tool=0):
        xyz = np.zeros((len(x), 3))
        xyz[:, 0] = x
        return self.history.update(t, xyz, [tool, 0, 0], np.ones(len(x)))

    def test_three_distinct_observations_and_expiry(self):
        self.assertFalse(self.send(1, [100]*40)['surface_age_us'].size)
        self.assertFalse(self.send(2)['surface_age_us'].size)
        with self.assertRaises(ValueError):
            self.send(2)
        r = self.send(3, [101.])
        np.testing.assert_array_equal(r['surface_history_mm'], [[101, 0, 0]])
        self.assertEqual(self.send(4, [])['surface_age_us'].item(), 1)
        self.assertFalse(self.send(2000002, [])['surface_age_us'].size)
        self.history.reset()
        self.assertFalse(self.send(1)['surface_age_us'].size)

    def test_tool_sweep_never_leaves_a_trail(self):
        for t in range(1, 4):
            self.send(t)
        for t in range(4, 20):
            r = self.send(t, [np.nan, 30*t, 30*t+10, 500], tool=30*t)
            np.testing.assert_array_equal(r['tool_region_indices'], [1, 2] if abs(500-30*t)>60 else [1, 2, 3])
            self.assertTrue((r['surface_history_mm'][:, 0] == 500).all())
        self.assertFalse(r['surface_age_us'].size)

    def test_shared_cell_counts_once_and_expires_each_source(self):
        for t in range(3):
            out = self.history.update(t, [[100,0,0], [101,0,0]], [0,0,0], [0,2])
            self.assertEqual(out['surface_source_mask'].tolist(), [5] if t == 2 else [])
        self.assertEqual(self.send(3, [])['surface_source_mask'].tolist(), [5])
        self.assertEqual(self.send(4)['surface_source_mask'].tolist(), [2])

    def test_snapshot_time_and_veto(self):
        r = dict(scene_cloud_base_mm=np.array([[100., 0, 0], [200., 0, 0], [0., 0, 0]]),
                 scene_cloud_source=np.array([0, 1, 2]), scene_hand_veto=False,
                 scene_cloud_stereo_confidence=np.array([1., np.nan, np.nan]),
                 scene_cloud_range_sigma_mm=np.array([np.nan, 1., 1.]),
                 scene_range_new=True, scene_range_within_budget=True, reference_us=0)
        with self.assertRaises(ValueError):
            self.history.from_snapshot(r, np.zeros(3), 1)
        for t in range(1, 7):
            r.update(reference_us=t, range_observed_us=t if t>=3 else t-1, scene_hand_veto=t==3)
            out = self.history.from_snapshot(r, np.zeros(3), t)
            self.assertEqual(len(out['tool_region_indices']), int(t>3))
            self.assertEqual(len(out['surface_source']), int(t>=3)+int(t>=6))
