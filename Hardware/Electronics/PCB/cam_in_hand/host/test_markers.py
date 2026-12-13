"""Synthetic monochrome OH3 marker challenge. No installed geometry implied."""
import json
import unittest
import numpy as np
from markers import MarkerRig
from reconstruct import reconstruct
from stream import Record, encode


def calibration(model,width):
    h = 480 if width==640 else 800
    fish = model=='CIL914'
    f = (1.4 if fish else 2.2)/.003
    k = [[f,0,width/2],[0,f,h/2],[0,0,1]]
    baseline = np.eye(4)
    baseline[0,3] = -42
    return dict(size=(width,h),device=42,revision=3,base_from_left=np.eye(4),
                right_from_left=baseline,max_gap_us=1000,K_left=k,K_right=k,
                projection='fisheye' if fish else 'pinhole',D_left=[0]*4,D_right=[0]*4,
                timing=dict(uncertainty_us=dict(left=5,right=5),residual_mm_s=500,budget_mm=1),
                markers=dict(wrist_mm=[[-18,9,0],[16,9,0],[-18,-11,0]],threshold=90,
                             edge_tolerance_mm=1.5,reprojection_px=.6,pose_error_px=.35,max_age_us=100))


def wrist(x,z,angle=0):
    c,s = np.cos(angle),np.sin(angle)
    return np.array([[c,-s,0,x],[s,c,0,0],[0,0,1,z],[0,0,0,1.]])


def render(cal,pose,*,visible=(3,3),extra=False,sigma=0,seed=73):
    """Analytic optical projection, independent of OpenCV's inverse model."""
    rng = np.random.default_rng(seed)
    w,h = cal['size']
    f = cal['K_left'][0][0]
    pair = []
    for i in range(2):
        im = np.full((h,w),15.)
        points = np.asarray(cal['markers']['wrist_mm'])[:visible[i]]@pose[:3,:3].T+pose[:3,3]
        if extra:
            points = np.vstack([points,[80,80,780]])
        for x,y,z in points:
            ray = np.array([x-i*42,y])/z
            r = np.linalg.norm(ray)
            if cal['projection']=='fisheye' and r:
                ray *= np.arctan(r)/r
            u,v = ray*f+[w/2,h/2]+rng.normal(0,sigma,2)
            a,b = int(u),int(v)
            yy,xx = np.ogrid[b-6:b+7,a-6:a+7]
            im[b-6:b+7,a-6:a+7] += 220*np.exp(-((xx-u)**2+(yy-v)**2)/4)
        data = np.rint(np.clip(im,0,255)).astype('u1').tobytes()
        pair.append(Record(i+1,3 if w==640 else 7,42,1,i+1,1,1000,50,3,data))
    return pair


def samples(pose):
    return [(900,pose),(1100,pose)]


class Markers(unittest.TestCase):
    def test_translation_through_replay(self):
        cal = calibration('CIL023',640)
        positions = []
        for actual,reported,expected in [(-25,-25,'projection_only'),(25,25,'projection_only'),
                                         (25,26.5,'disagreement')]:
            pair = render(cal,wrist(actual,780))
            output = {}
            stats = reconstruct(map(encode,pair),cal,{'1':samples(wrist(reported,780))},
                        {'42-1-1':np.zeros((480,640),bool)},output.__setitem__,overlap=True)
            data = output['42-1-1']
            self.assertEqual(data['marker_status'],expected)
            self.assertEqual(stats.get('marker_veto',0),int(expected=='disagreement'))
            positions.append(data['diagnostic_marker_base_from_wrist'][0,3])
            if expected=='disagreement':
                self.assertIn('marker_disagreement',json.loads(data['snapshot_json'])['reasons'])
                self.assertFalse(data['snapshot_complete'])
        self.assertAlmostEqual(positions[1]-positions[0],50,delta=.1)
        self.assertEqual(positions[1],positions[2])

    def test_axial_ambiguity(self):
        cal = calibration('CIL914',640)
        rig = MarkerRig(cal)
        image = render(cal,wrist(25,930))
        # Same images support two different reported depths. This veto
        # alone cannot establish 3D position to within 1.5 mm.
        for depth in (930,931.5):
            result = rig.compare(image,samples(wrist(25,depth)),{'left':5,'right':5})
            self.assertEqual(result['marker_status'],'projection_only')

    def test_partial_or_ambiguous(self):
        cal = calibration('CIL914',640)
        rig = MarkerRig(cal)
        p = wrist(25,930,.6)
        for seen in [(1,1),(2,2),(3,2),(0,3)]:
            self.assertIsNone(rig.estimate(render(cal,p,visible=seen)))
        self.assertIsNone(rig.estimate(render(cal,p,extra=True)))
        self.assertEqual(rig.compare(render(cal,p),[],{'left':5,'right':5})['marker_status'],
                         'missing_pose')
        cal['markers']['wrist_mm'] = [[0,-15,0],[-10,10,0],[10,10,0]]
        with self.assertRaises(ValueError):
            MarkerRig(cal)


def sweep():
    for model in ('CIL914','CIL023'):
        for width in (640,1280):
            cal = calibration(model,width)
            rig = MarkerRig(cal)
            for noise in (0,.1):
                accepted = wrong = missed = total = 0
                depths,angles = [],[]
                for z in (780,930,980):
                    for i in range(12):
                        p = wrist(25,z,i*np.pi/6)
                        pair = render(cal,p,sigma=noise,seed=z+i)
                        def check(dx,dz):
                            prediction = p.copy()
                            prediction[:3,3] += [dx,0,dz]
                            return rig.compare(pair,samples(prediction),{'left':5,'right':5})
                        truth = check(0,0)
                        total += 1
                        wrong += check(1.5,0)['marker_status']=='projection_only'
                        missed += check(0,1.5)['marker_status']=='projection_only'
                        if truth['marker_status']=='projection_only':
                            accepted += 1
                            fit = truth['diagnostic_marker_base_from_wrist']
                            depths.append(abs(float(fit[2,3]-z)))
                            cos = (np.trace(fit[:3,:3].T@p[:3,:3])-1)/2
                            angles.append(float(np.degrees(np.arccos(np.clip(cos,-1,1)))))
                print(json.dumps(dict(model=model,width=width,centroid_sigma_px=noise,
                                      trials=total,correct_consistent=accepted,
                                      lateral_false_consistent=wrong,axial_false_consistent=missed,
                                      max_depth_error_mm=max(depths,default=None),
                                      max_orientation_error_deg=max(angles,default=None))),flush=True)


if __name__=='__main__':
    sweep()
