import unittest
import cv2
import numpy as np
from wrist_motion import compare


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.x = np.zeros((6, 7))
        self.x[:, 0] = np.arange(6) * 2404
        self.x[:, 4] = 1
        self.axes = cv2.Rodrigues(np.array([0., 0., np.pi/2]))[0]
        self.after = cv2.Rodrigues(np.array([0., .01, 0.]))[0]

    def run_interval(self, samples, axes):
        return compare(samples, 500, 10500, axes, np.eye(3), self.after)

    def test_axis_mapping(self):
        self.assertAlmostEqual(self.run_interval(self.x, self.axes)['disagreement_deg'], 0.)
        self.assertGreater(self.run_interval(self.x, np.eye(3))['disagreement_deg'], .8)

    def test_reject_invalid(self):
        for bad in [self.x[1:], self.x[:-2], self.x[::-1], np.delete(self.x, 2, axis=0)]:
            with self.assertRaises(ValueError):
                self.run_interval(bad, self.axes)
        with self.assertRaises(ValueError):
            self.run_interval(self.x, -self.axes)
        self.x[2, 5] = np.nan
        with self.assertRaises(ValueError):
            self.run_interval(self.x, self.axes)

    def test_no_future_leak(self):
        self.x[-1, 4] = 500
        self.assertAlmostEqual(self.run_interval(self.x, self.axes)['disagreement_deg'], 0.)
