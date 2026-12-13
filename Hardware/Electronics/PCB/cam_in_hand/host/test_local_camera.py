"""Local wrist cadence, rejection boundaries and moving grid registration."""
import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np

import fusion
from reconstruct import reconstruct
from stream import HAND_IMAGE, Record, encode


class LocalCamera(unittest.TestCase):
    def setUp(self):
        k = [[300,0,320],[0,300,240],[0,0,1]]
        right = np.eye(4)
        right[0,3] = -42
        self.cam = dict(size=[640,480],projection='pinhole',K=k,D=[0]*5,
                        wrist_from_sensor=np.eye(4),max_gap_us=500,max_age_us=200,
                        max_spread_mm=2,stable_raster=True)
        self.cal = dict(device=42,revision=3,base_from_left=np.eye(4),K_left=k,K_right=k,
                        size=[640,480],right_from_left=right,D_left=[0]*5,D_right=[0]*5,
                        hand=dict(device=43,revision=8,camera=self.cam))
        self.first = Record(HAND_IMAGE,3,43,7,1,0,1000,50,8,bytes(640*480))

    def test_local_stream(self):
        a = self.first
        b = replace(a,seq=2,us=9333)
        gap = replace(b,seq=4,us=26000)
        restart = replace(a,epoch=8)
        seen = []
        report = reconstruct(map(encode,[a,b,b,gap,restart,a]),self.cal,{},{},None,
                             hand_frame=seen.append)
        self.assertEqual(seen,[a,b,None,gap,None,restart])
        self.assertEqual(report['local_hand_frames'],4)

    def test_rejection(self):
        a = self.first
        for change in (dict(us=900),dict(exposure=0),dict(exposure=5000),dict(flags=1),
                       dict(flags=7,payload=bytes(1280*800)),dict(calibration=9),dict(device=42)):
            with self.subTest(fields=list(change)):
                args = dict(us=2000,seq=2)
                args.update(change)
                seen = []
                reconstruct([encode(a)+encode(replace(a,**args))],self.cal,{},{},None,
                            hand_frame=seen.append)
                self.assertEqual(seen,[a,None])
        bad = bytearray(encode(replace(a,seq=2,us=2000)))
        bad[-1] ^= 1
        seen = []
        reconstruct([encode(a)+bad],self.cal,{},{},None,hand_frame=seen.append)
        self.assertEqual(seen,[a,None])

    def test_half_pixel_sampling(self):
        y,x = np.mgrid[:40,:80]
        for axis in (0,1):
            uv = np.stack([x,y],axis=-1).astype(float)
            uv[:,:,axis] += .5+np.where((x+y)%2,.05,-.05)
            xyz = np.dstack([uv*(200/300),np.full_like(x,200)])
            mask = np.zeros((480,640),bool)
            mask[9,9] = True
            def project():
                return fusion.register_hand(xyz,self.first,self.first,
                    [(900,np.eye(4)),(1100,np.eye(4))],self.cam,mask,0)['hand_stereo_index']
            ids = project()
            with patch.object(fusion,'_native',None):
                np.testing.assert_array_equal(ids,project())
            self.assertEqual(ids[9,9],-1)
            self.assertEqual(len(np.unique(ids[ids>=0])),(ids>=0).sum())
            self.assertGreater((ids[241:279,321:399]>=0).mean(),.98)
            mask[249,329] = True
            self.assertEqual(project()[249,329],-1)

    def test_ambiguous_depth_is_never_restored(self):
        xyz=np.array([[[0,0,200],[0,0,205],[1,0,200]]],float)
        out=fusion.register_hand(xyz,self.first,self.first,[(900,np.eye(4)),(1100,np.eye(4))],
                self.cam,np.zeros((480,640),bool),0)
        self.assertEqual(out['hand_stereo_index'][240,320],-1)
