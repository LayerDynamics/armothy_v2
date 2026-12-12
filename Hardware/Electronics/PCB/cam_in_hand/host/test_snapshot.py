import unittest
from dataclasses import replace
from snapshot import timing
from stream import Record


class Snapshot(unittest.TestCase):
    def setUp(self):
        self.l=Record(1,3,42,1,5,20,1000000,200,7,b'')
        self.pair=(self.l,replace(self.l,kind=2,us=1000080))
        self.aux=[replace(self.l,kind=3,us=999000,exposure=1000),
                  replace(self.l,kind=4,us=937540,payload=b'\0',exposure=1000),
                  replace(self.l,kind=4,us=1000040,payload=b'\1',exposure=1000)]
        self.errors=dict(left=10,right=10,range=50,thermal=100)

    def test_motion(self):
        slow=timing(self.pair,self.aux,self.errors,5,1)
        self.assertTrue(slow['timing_complete'])
        fast=timing(self.pair,self.aux,self.errors,500,1)
        self.assertFalse(fast['timing_complete'])
        self.assertTrue(fast['channels']['range']['usable'])
        self.assertEqual(fast['channels']['thermal_0']['offset_us'],-62500)
        self.assertAlmostEqual(fast['channels']['thermal_0']['motion_bound_mm'],31.55)

    def test_refuse_missing_information(self):
        errors=dict(self.errors)
        del errors['range']
        self.assertFalse(timing(self.pair,self.aux,errors,0,1)['timing_complete'])
        self.assertFalse(timing(self.pair,self.aux[:2],self.errors,0,1)['timing_complete'])
        with self.assertRaises(ValueError):
            timing((self.l,replace(self.pair[1],flags=1)),[],self.errors,0,1)

    def test_uncertainty_counts_against_stereo_limit(self):
        report=timing(self.pair,self.aux,dict(self.errors,left=11),5,1)
        self.assertEqual(report['worst_skew_us'],101)
        self.assertFalse(report['timing_complete'])
