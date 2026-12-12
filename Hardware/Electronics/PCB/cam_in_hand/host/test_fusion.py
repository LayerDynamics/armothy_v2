from test_stream import unittest,Record,replace
from fusion import *
from stream import Pairs

class Reconstruction(unittest.TestCase):
    def test_stereo(self):
        k = [[300,0,320],[0,300,240],[0,0,1]]
        m = np.eye(4)
        m[0,3] = -42
        cal = dict(K_left=k,K_right=k,D_left=[0]*5,D_right=[0]*5,device=42,
                   right_from_left=m,wrist_from_left=np.eye(4),size=(640,480),revision=3)
        img = np.random.default_rng(42).integers(0,255,(480,640),dtype='u1')
        l = Record(1,3,42,1,1,1,1000,50,3,img.tobytes())
        r = replace(l,kind=2,seq=2,payload=np.roll(img,-63,axis=1).tobytes())
        pairs = Pairs()
        pairs.accept(l)
        mask = np.zeros_like(img,bool)
        mask[:10] = True
        xyz,conf = Stereo(cal).reconstruct(pairs.accept(r),mask)
        self.assertTrue(np.isnan(xyz[:10]).all())
        self.assertTrue(qualification(xyz[:,:,2],200,np.s_[50:400,200:490],2)['passed'])
        self.assertFalse(qualification(xyz[:,:,2],200,np.s_[:10],2)['passed'])

    def test_motion(self):
        m = np.eye(4)
        m[1,3] = 10
        samples = [(0,np.eye(4)),(100,m)]
        self.assertAlmostEqual(pose(samples,50,100)[1,3],5)
        with self.assertRaises(ValueError):pose(samples,101,100)
        with self.assertRaises(ValueError):pose(samples,50,99)

    def test_auxiliary(self):
        t = Record(4,3,42,1,1,0,100,0,3,b'\0'+np.full(384,2560,'<i2').tobytes())
        data,ok = auxiliary(t)
        self.assertEqual(ok.sum(),384)
        self.assertEqual(data[0,0],25.6)
        self.assertTrue(np.isnan(data[0,1]))
        r = replace(t,kind=3,payload=bytes([200,0,1,0,1,5])*64)
        c = dict(max_age_us=500,max_gap_us=1000,wrist_from_sensor=np.eye(4),K=np.eye(3),
                 max_spread_mm=5,min_support=2)
        pts = np.array([[[0.,0,200],[0,0,201]]])
        result = associate(pts,r,t,[(100,np.eye(4))],c)
        self.assertEqual(result[0,0],-.5)
        l9 = replace(r,kind=7,payload=bytes([200,0,1,0,1,5])*2268)
        with self.assertRaises(ValueError):
            associate(pts,l9,t,[(100,np.eye(4))],c)
        full = associate(pts,l9,t,[(100,np.eye(4))],dict(c,grid=[54,42]))
        self.assertEqual(full.shape,(42,54))
        self.assertEqual(full[0,0],-.5)
        self.assertEqual(np.isfinite(full).sum(),1)
        pts[0,1,2]=300
        self.assertTrue(np.isnan(associate(pts,r,t,[(100,np.eye(4))],c)).all())
        with self.assertRaises(ValueError):associate(pts,replace(r,us=1000),t,[],c)

    def test_replay_both_profiles(self):
        from stream import encode
        from reconstruct import reconstruct
        for w,h,f,d,flags in [(640,480,300,63,3),(1280,800,600,126,7)]:
            k = [[f,0,w/2],[0,f,h/2],[0,0,1]]
            m = np.eye(4)
            m[0,3]=-42
            cal=dict(K_left=k,K_right=k,D_left=[0]*5,D_right=[0]*5,device=42,
                     right_from_left=m,wrist_from_left=np.eye(4),size=(w,h),
                     revision=3,max_gap_us=1000)
            img=np.random.default_rng(15).integers(0,255,(h,w),dtype='u1')
            l=Record(1,flags,42,1,1,1,1000,50,3,img.tobytes())
            r=replace(l,kind=2,seq=2,payload=np.roll(img,-d,axis=1).tobytes())
            mask=np.zeros_like(img,bool)
            out={}
            packet=encode(l)+encode(r)
            args=([packet],cal,{'1':[(1000,np.eye(4))]},{'42-1-1':mask},out.__setitem__)
            stats=reconstruct(*args,200,np.s_[50:h-50,w//3:2*w//3])
            self.assertEqual(stats['outside_limit'],0)
            self.assertEqual(stats['products'],1)
            self.assertEqual(stats['incomplete_aux'],1)
            broken=b''.join(encode(replace(eye,seq=n*2+i,pair=key,us=us))
                     for n,(key,us) in enumerate([(1,1000),(5,500),(6,0)])
                     for i,eye in enumerate([l,r]))
            fault=reconstruct([broken],*args[1:])
            self.assertEqual((fault['products'],fault['missing_pairs'],fault['clock_faults']),(1,3,2))
            self.assertAlmostEqual(np.nanmedian(out['42-1-1']['base_mm'][:,:,2]),200)
            self.assertEqual(reconstruct([packet],cal,{},args[3],args[4])['withheld'],1)
            if w==640:
                cal['timing']=dict(uncertainty_us=dict(left=5,right=5,thermal=10,range=10),
                                   residual_mm_s=500,budget_mm=1)
                t=replace(l,kind=4,seq=0,pair=0,payload=bytes([2])+bytes(768))
                bad=reconstruct([encode(t)+packet],*args[1:])
                self.assertEqual(bad['malformed_thermal'],1)
                self.assertFalse(out['42-1-1']['snapshot_complete'])
                for key,focal,x,y in [('range',4,4,4),('thermal',15,16,12)]:
                    cal[key]=dict(max_age_us=500,max_gap_us=1000,wrist_from_sensor=np.eye(4),
                            K=[[focal,0,x],[0,focal,y],[0,0,1]],max_spread_mm=50,min_support=2)
                records=[replace(t,us=1000+i*10,payload=bytes([i])+np.full(384,2560,'<i2').tobytes()) for i in (0,1)]
                records.extend([replace(t,kind=3,payload=bytes([200,0,1,0,1,5])*64),l,r])
                wire=b''.join(encode(replace(a,seq=n)) for n,a in enumerate(records))
                out.clear()
                reconstruct([wire],*args[1:])
                self.assertFalse(out['42-1-1']['snapshot_complete'])  # no policy
                # Synthetic plane radial distance at each zone center.
                import json
                y,x=np.indices((8,8))
                radial=np.rint(200*np.sqrt(1+((x-4)/4)**2+((y-4)/4)**2))
                raw=np.zeros((8,8),dtype=[('mm','<u2'),('sigma','<u2'),('count','u1'),('status','u1')])
                raw['mm'],raw['sigma'],raw['count'],raw['status']=radial,1,1,5
                records[2]=replace(records[2],payload=raw.tobytes())
                cal['snapshot']=dict(max_sigma_mm=2,max_residual_mm=35,min_range_zones=4,
                                     min_thermal_cells_per_half=4,max_subpage_gap_us=100)
                records[-1]=replace(r,us=1020)
                records.extend([replace(l,pair=2,us=1040),replace(r,pair=2,us=1060)])
                end=np.eye(4)
                end[0,3]=1
                def run():
                    out.clear()
                    wire=b''.join(encode(replace(a,seq=n)) for n,a in enumerate(records))
                    return reconstruct([wire],cal,{'1':[(1000,np.eye(4)),(1100,end)]},
                                       {'42-1-1':mask,'42-1-2':mask},out.__setitem__)
                stats=run()
                first=out['42-1-1']
                self.assertTrue(first['snapshot_complete'], first['snapshot_json'])
                self.assertEqual(stats['complete_snapshots'],1)
                self.assertFalse(out['42-1-2']['snapshot_complete'])
                self.assertIn('reused_range',json.loads(out['42-1-2']['snapshot_json'])['reasons'])
                self.assertEqual(first['reference_us'],1010)
                self.assertAlmostEqual(np.nanmedian(first['base_mm'][:,:,0]-first['left_mm'][:,:,0]),0.1)
                raw['mm'][4,4]=900
                raw['sigma'][4,4]=65534
                records[2]=replace(records[2],payload=raw.tobytes())
                stats=run()
                self.assertEqual(stats['snapshot_range_disagreement'],2)
                self.assertEqual(stats['snapshot_uncertain_range'],2)
                self.assertFalse(out['42-1-1']['snapshot_complete'])
                self.assertFalse(out['42-1-1']['range_usable'][4,4])
