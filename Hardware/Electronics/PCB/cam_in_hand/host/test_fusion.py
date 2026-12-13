from test_stream import unittest,Record,replace
from fusion import *
from stream import Pairs

class Reconstruction(unittest.TestCase):
    def test_thermal_line_of_sight(self):
        # Downward thermal and ToF views separated by 20 mm. The ray crosses
        # multiple range cells on its way to the same table point.
        rays = dict(valid=np.ones((1,1),bool),origin_mm=np.array([0.,0.,100.]),
                    direction=np.array([[[0.,0.,-1.]]]))
        sensor = np.diag([1.,-1.,-1.,1.])
        sensor[:3,3] = [20,0,100]
        k = np.array([[20,0,12],[0,20,0],[0,0,1]])
        points = np.zeros((1,13,3))
        points[0,:,0] = 20+5*(np.arange(13)-12)
        endpoint = np.zeros((1,1,3))
        def screen():
            return thermal_visibility(endpoint,endpoint,rays,points,sensor,k,60).item()
        self.assertTrue(screen())
        points[0,5] = [6,0,60]
        self.assertFalse(screen())
        points[0,5] = np.nan
        self.assertFalse(screen())
        points[0,5] = [-15,0,0]
        rays['valid'][0,0] = False
        self.assertFalse(screen())

    def test_thermal_rays_at_acquisition_pose(self):
        raw = np.full(384,3100,dtype='<i2')
        raw[1] = -32768
        page = Record(THERMAL,3,42,1,12,0,10000,1000,3,b'\0'+raw.tobytes())
        ref = replace(page,kind=1,us=40000)
        cfg = dict(ray_model='rectified_pinhole',K=[[20,0,0],[0,20,0],[0,0,1]],
                   wrist_from_sensor=np.eye(4),max_gap_us=1500,max_age_us=50000)
        timing = dict(residual_mm_s=500,budget_mm=1)
        ch = dict(uncertainty_us=5,usable=False)
        poses = []
        for t in [9400,10600]:
            pose = np.eye(4)
            pose[0,3] = t/1000
            poses.append((t,pose))
        out = thermal_rays(page,ref,poses,cfg,timing,ch)
        np.testing.assert_allclose(out['origin_mm'],[10,0,0])
        np.testing.assert_allclose(out['direction'][0,0],[0,0,1])
        self.assertEqual(out['valid'].sum(),383)
        self.assertEqual(out['age_us'],30000)
        from snapshot import thermal_observation
        import json
        result = {'reference_us':ref.us, 'async_thermal_0_source':np.array([43,7,12,15000,1000,18])}
        result.update({'async_thermal_0_'+k:v for k,v in out.items()})
        payload = json.loads(json.dumps(thermal_observation(result),allow_nan=False))
        self.assertEqual(len(payload['pages']),1)
        first = payload['pages'][0]
        self.assertEqual(first['centiC'][:3],[3100,None,3100])
        self.assertEqual(first['valid_cells'],383)
        self.assertEqual(first['midpoint_us']+first['age_us'],ref.us)
        self.assertFalse(first['stereo_time_usable'])
        self.assertAlmostEqual(first['base_from_sensor'][0][3],10)
        self.assertIsNone(thermal_observation(dict(result,scene_hand_veto=True)))
        self.assertIsNone(thermal_observation({}))
        self.assertFalse(out['stereo_time_usable'])
        self.assertGreater(out['motion_bound_mm'],1)
        self.assertTrue(np.isnan(out['direction'][0,1:3]).all())
        for bad in [dict(flags=1),dict(flags=2),dict(epoch=2),dict(calibration=2),
                    dict(exposure=5000),dict(us=40001),dict(payload=b'\2'+raw.tobytes())]:
            with self.assertRaises(ValueError):
                thermal_rays(replace(page,**bad),ref,poses,cfg,timing,ch)
        for bad in [dict(max_gap_us=1000),dict(max_age_us=30000),
                    dict(D=[.1]),dict(ray_model='unknown')]:
            with self.assertRaises(ValueError):
                thermal_rays(page,ref,poses,dict(cfg,**bad),timing,ch)

    def test_full_integration_pose(self):
        base = Record(7,3,42,1,1,0,1000,500,3,bytes([200,0,1,0,1,5])*2268)
        cal = dict(max_age_us=255,max_gap_us=100,wrist_from_sensor=np.eye(4),
                   K=np.eye(3),max_spread_mm=5,min_support=2,grid=[54,42])
        pts = np.array([[[0.,0,200],[0,0,201]]])
        poses = [(t,np.eye(4)) for t in (745,800,900,1000,1100,1200,1255)]
        for r in (base,replace(base,kind=4,payload=bytes(769))):
            self.assertTrue(np.isfinite(associate(pts,r,r,poses,cal,5)[0,0]))
            values,centers = associate(pts,r,r,poses,cal,5,spatial=True)
            np.testing.assert_array_equal(centers[0,0],[0,0,200.5])
            self.assertTrue(np.isnan(centers[~np.isfinite(values)]).all())
            edge = pts.copy()
            edge[0,1,2] = 220
            values,centers = associate(edge,r,r,poses,cal,5,spatial=True)
            self.assertTrue(np.isnan(values).all() and np.isnan(centers).all())
            for bad in (poses[3:4],poses[1:],poses[:-1],poses[:2]+poses[3:],
                        poses[:2]+[(900,np.zeros((4,4)))]+poses[3:],
                        poses[:2]+[(np.nan,np.eye(4))]+poses[3:]):
                with self.assertRaises(ValueError):
                    associate(pts,r,r,bad,cal,5)
            with self.assertRaises(ValueError):
                associate(pts,r,r,poses,dict(cal,max_age_us=254),5)
            with self.assertRaises(ValueError):
                associate(pts,replace(r,exposure=0),r,poses,cal,5)

    def test_grid_equivalence(self):
        import fusion
        from unittest.mock import patch
        rng = np.random.default_rng(923)
        pts = rng.uniform([-120,-90,190],[120,90,210],(240,320,3))
        pts[::15] = np.nan
        pts[::19,:,2] = -1
        mount = np.eye(4)
        mount[:3,:3] = cv2.Rodrigues(np.array([.12,-.19,.04]))[0]
        mount[:3,3] = [11,4,3]
        sample = Record(4,3,42,1,1,0,100,8,3,b'')
        for kind,w,h,page in [(3,8,8,0),(7,54,42,0),(4,32,24,0),(4,32,24,1)]:
            if kind==4:
                payload = bytes([page])+rng.integers(-2000,4000,384,dtype='<i2').tobytes()
            else:
                payload = b''.join(bytes([200,0,1,0,1,5 if j%7 else 0]) for j in range(w*h))
            r = replace(sample,kind=kind,payload=payload)
            cal = dict(K=[[w*.65,0,w/2],[0,h*.7,h/2],[0,0,1]],wrist_from_sensor=mount,
                       min_support=3,max_age_us=50,max_gap_us=200,grid=[w,h])
            for spread in (10,100):
                args = pts[:,::-1],r,sample,[(90,np.eye(4)),(110,np.eye(4))],dict(cal,max_spread_mm=spread)
                with patch.object(fusion,'_native',None):
                    expected,centers = associate(*args,spatial=True)
                actual,positions = associate(*args,spatial=True)
                np.testing.assert_allclose(positions,centers,rtol=0,atol=1e-10)
                np.testing.assert_array_equal(np.isfinite(positions).all(axis=2),np.isfinite(actual))
                np.testing.assert_array_equal(np.isfinite(actual),np.isfinite(expected))
                np.testing.assert_allclose(actual,expected,rtol=0,atol=1e-10)
                if spread==100:
                    self.assertGreater(np.isfinite(actual).sum(),0)

    def test_range_medians_with_empty_tied_and_ordered_zones(self):
        # Project each group onto a separate integer ray. Include a rejected
        # zone before valid ones so dropping it cannot shift later offsets.
        rng = np.random.default_rng(29)
        batches = []
        for n in (0,1,2,3,4,5,16,127,128,513,1024,4097):
            z = np.linspace(100,300,n)
            batches.extend([z,z[::-1],rng.permutation(z),np.full(n,200.),
                            np.minimum(z,z[::-1]),rng.integers(100,104,n)])
        groups = []
        expected = np.full((42,54),np.nan)
        for j,z in enumerate(batches):
            y,x = divmod(j,54)
            groups.append(np.column_stack((z*x/32,z*y/32,z)))
            if len(z)>=2:
                expected[y,x] = 200-np.median(np.linalg.norm(groups[-1],axis=1))
        pts = np.concatenate(groups)[None,:,:]
        record = Record(7,3,42,1,1,0,100,8,3,bytes([200,0,1,0,1,5])*2268)
        cal = dict(K=np.diag([32.,32.,1.]),wrist_from_sensor=np.eye(4),
                   min_support=2,max_spread_mm=1000,max_age_us=50,max_gap_us=200,grid=[54,42])
        actual = associate(pts,record,record,[(90,np.eye(4)),(110,np.eye(4))],cal)
        np.testing.assert_allclose(actual,expected,rtol=0,atol=1e-10)

    def test_stereo(self):
        k = [[300,0,320],[0,300,240],[0,0,1]]
        m = np.eye(4)
        m[0,3] = -42
        cal = dict(K_left=k,K_right=k,D_left=[0]*5,D_right=[0]*5,device=42,
                   right_from_left=m,mount='wrist',wrist_from_left=np.eye(4),size=(640,480),revision=3)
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
        t = Record(4,3,42,1,1,0,100,8,3,b'\0'+np.full(384,2560,'<i2').tobytes())
        data,ok = auxiliary(t)
        self.assertEqual(ok.sum(),384)
        self.assertEqual(data[0,0],25.6)
        self.assertTrue(np.isnan(data[0,1]))
        r = replace(t,kind=3,payload=bytes([200,0,1,0,1,5])*64)
        c = dict(max_age_us=500,max_gap_us=1000,wrist_from_sensor=np.eye(4),K=np.eye(3),
                 max_spread_mm=5,min_support=2)
        pts = np.array([[[0.,0,200],[0,0,201]]])
        result = associate(pts,r,t,[(90,np.eye(4)),(110,np.eye(4))],c)
        self.assertEqual(result[0,0],-.5)
        l9 = replace(r,kind=7,payload=bytes([200,0,1,0,1,5])*2268)
        with self.assertRaises(ValueError):
            associate(pts,l9,t,[(90,np.eye(4)),(110,np.eye(4))],c)
        full = associate(pts,l9,t,[(90,np.eye(4)),(110,np.eye(4))],dict(c,grid=[54,42]))
        self.assertEqual(full.shape,(42,54))
        self.assertEqual(full[0,0],-.5)
        self.assertEqual(np.isfinite(full).sum(),1)
        pts[0,1,2]=300
        self.assertTrue(np.isnan(associate(pts,r,t,[(90,np.eye(4)),(110,np.eye(4))],c)).all())
        with self.assertRaises(ValueError):associate(pts,replace(r,us=1000),t,[],c)

    def test_replay_both_profiles(self):
        from stream import encode
        from reconstruct import reconstruct
        for w,h,f,d,flags in [(640,480,300,63,3),(1280,800,600,126,7)]:
            k = [[f,0,w/2],[0,f,h/2],[0,0,1]]
            m = np.eye(4)
            m[0,3]=-42
            cal=dict(K_left=k,K_right=k,D_left=[0]*5,D_right=[0]*5,device=42,
                     right_from_left=m,mount='wrist',wrist_from_left=np.eye(4),size=(w,h),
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
                    return reconstruct([wire],cal,{'1':[(900,np.eye(4)),(1000,np.eye(4)),(1100,end)]},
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
