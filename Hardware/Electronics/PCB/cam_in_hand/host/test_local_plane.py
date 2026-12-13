import unittest
from dataclasses import replace
import numpy as np
from fusion import range_observations
from local_plane import axis_intersection
from stream import Record,RANGE_L9


class Local(unittest.TestCase):
    def setUp(self):
        self.mask = np.zeros((480,640),bool)
        self.camera = np.eye(4)
        self.cal = dict(grid=[54,42],distance_model='rectified_radial_mm',max_age_us=3000,
                        max_gap_us=5000,wrist_from_sensor=np.eye(4),
                        K=[[32,0,27],[0,32,21],[0,0,1]])
        self.cal['wrist_from_sensor'][1,3] = -22.7
        self.poses = [(2500,np.eye(4)),(7500,np.eye(4))]
        y,x = np.indices((42,54))
        self.data = np.zeros(x.shape,dtype=[('mm','<u2'),('sigma','<u2'),('count','u1'),('status','u1')])
        self.data['mm'] = np.rint(200*np.sqrt(1+((x-27)/32)**2+((y-21)/32)**2))
        self.data['sigma'],self.data['count'],self.data['status']=1,1,5
        self.r = Record(RANGE_L9,3,43,7,1,0,5000,4000,8,self.data.tobytes())

    def points(self):
        return range_observations(replace(self.r,payload=self.data.tobytes()),self.r,
                                  self.poses,self.cal,25,2)

    def hit(self,xyz):
        return axis_intersection(xyz,self.camera,self.mask,(320,240),max_residual_mm=1,
                                 max_neighbor_mm=10,min_cosine=.8)

    def test_plane_and_common_bias(self):
        hit = self.hit(self.points())
        np.testing.assert_allclose(hit['base_mm'],[0,0,200],atol=.2)
        self.data['mm'] += 6
        biased = self.hit(self.points())
        self.assertLess(biased['max_residual_mm'],1)
        self.assertGreater(biased['base_mm'][2]-200,5)

    def test_edge_mask_and_sparse_data(self):
        xyz = self.points()
        self.mask[240,320] = True
        self.assertIsNone(self.hit(xyz))
        self.mask[:] = False
        xyz[:,28:,2] += 18
        self.assertIsNone(self.hit(xyz))
        for field,value in [('count',2),('sigma',3),('status',0),('mm',0)]:
            with self.subTest(field=field):
                old = self.data[field][25,27]
                self.data[field][25,27] = value
                points = self.points()
                self.assertTrue(np.isnan(points[25,27]).all())
                self.assertIsNone(self.hit(points))
                self.data[field][25,27] = old

    def test_moving_frame_and_pose_window(self):
        self.poses[1][1][0,3] = 2.5
        np.testing.assert_allclose(self.points()[21,27],[1.25,-22.7,200])
        self.poses.pop()
        with self.assertRaises(ValueError):
            self.points()

    def test_unconfirmed_range_convention(self):
        self.cal['distance_model']='axial'
        with self.assertRaises(ValueError):
            self.points()
