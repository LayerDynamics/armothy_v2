"""Fixed stereo camera, moving hand, identical 200 mm synthetic scenes."""
import unittest
import numpy as np
from reconstruct import reconstruct
from stream import Record, encode, Pairs, RANGE_L9


class Overhead(unittest.TestCase):
    def test_parallel_sampling_limit(self):
        from sampling_study import sampling_bound
        for width,side in ((640,89),(1280,155)):
            limit = sampling_bound(width)
            self.assertEqual(limit['max_hand_columns'],side)
            self.assertLess(limit['max_direct_fraction'],.9)
            # Independently check all pitches smaller than the bound in
            # micrometre increments against the 6300-sample bench.
            pitch = np.arange(1,int(1000*limit['min_pitch_mm']))/1000
            height = 480 if width==640 else 800
            nx = np.minimum(90,1+np.floor(width*pitch/10))
            ny = np.minimum(70,1+np.floor(height*pitch/10))
            self.assertLess(np.max(nx*ny),5670)

    def test_split_geometry_cannot_override_latency_failure(self):
        from itertools import count
        from unittest.mock import patch
        from benchmark_split import benchmark
        from split_distance import Split
        # Advance a simulated clock by 25 ms per trace event. Even perfect
        # geometry cannot make a late stream pass the timed replay.
        ticks = count(0,25_000_000)
        model = Split('CIL914',780)
        with patch.object(model,'report',return_value={'passed':True}), \
             patch('benchmark_split.time.perf_counter_ns',side_effect=lambda:next(ticks)):
            result = benchmark(640,1,5,paced=True,moving=True,geometry=model)
        self.assertEqual(result['pairs'],60)
        self.assertTrue(result['geometry_passed'])
        self.assertGreater(result['queued_ms_p95'],50)
        self.assertFalse(result['latency_passed'])
        self.assertFalse(result['passed'])

    def test_grid_oracle_rejects_wrong_sensor_mount(self):
        from benchmark_split import benchmark
        from fusion import associate
        from stream import THERMAL
        from unittest.mock import patch
        for kind in (THERMAL,RANGE_L9):
            def misplaced(points,record,eye,poses,cal,*args,**kwargs):
                if record.kind==kind:
                    mount = cal['wrist_from_sensor'].copy()
                    mount[0,3] += 6
                    cal = dict(cal,wrist_from_sensor=mount)
                return associate(points,record,eye,poses,cal,*args,**kwargs)
            with self.subTest(kind=kind), patch('reconstruct.associate',misplaced):
                with self.assertRaisesRegex(AssertionError,'moving grid registration outside 2 mm'):
                    benchmark(640,1,5,moving=True)

    def test_motion_oracle_detects_pose_lag(self):
        from unittest.mock import patch
        from benchmark_split import benchmark, traverse
        # At 500 mm/s, 8 ms shifts the projection 6 pixels. At 10 ms
        # a 7.5 pixel offset can also cause nearest-pixel collisions.
        for lag,reason in [(8000,'registration outside 2 mm'),
                           (10000,'insufficient moving hand support|registration outside 2 mm')]:
            with self.subTest(lag=lag), patch('benchmark_split.traverse',
                                              side_effect=lambda us: traverse(us-lag)):
                with self.assertRaisesRegex(AssertionError,reason):
                    benchmark(640,1,5,moving=True)

    def setUp(self):
        k = [[300,0,320],[0,300,240],[0,0,1]]
        baseline = np.eye(4)
        baseline[0,3] = -42
        self.cal = dict(K_left=k,K_right=k,D_left=[0]*5,D_right=[0]*5,device=42,
                        right_from_left=baseline,base_from_left=np.eye(4),
                        size=(640,480),revision=3,max_gap_us=1000)
        img = np.random.default_rng(15).integers(0,255,(480,640),dtype='u1')
        self.records = [Record(i,3,42,1,2*j+i,j+1,1000+j*50000,50,3,
                               np.roll(img,-63*(i-1),axis=1).tobytes())
                        for j in range(2) for i in (1,2)]
        self.masks = {f'42-1-{i}':np.zeros_like(img,bool) for i in (1,2)}

    def test_invalid_device_or_revision_cannot_alias_valid_calibration(self):
        from fusion import Stereo
        for key in ('device','revision'):
            for value in (0, -1, 2**32, True, str(self.cal[key]), self.cal[key]+0.1):
                bad = dict(self.cal, **{key:value})
                with self.assertRaises(ValueError):
                    Stereo(bad)
                bad = dict(self.cal, hand=dict(device=43,revision=8))
                bad['hand'][key] = value
                with self.assertRaises(ValueError):
                    reconstruct([],bad,{},self.masks,lambda *_:None)

    def test_opposing_search_margins(self):
        from dataclasses import replace
        from fusion import Stereo
        k = [[2.2/.003,0,320],[0,2.2/.003,240],[0,0,1]]
        stereo = Stereo(dict(self.cal,K_left=k,K_right=k))
        l,r = self.records[:2]
        mask = self.masks['42-1-1']
        img = np.frombuffer(l.payload,dtype='u1').reshape(mask.shape)
        self.assertGreater(2*stereo.n,640+31)
        for shift in (31,308):
            other = np.zeros_like(img)
            other[:,:-shift] = img[:,shift:]
            xyz,c = stereo.reconstruct((l,replace(r,payload=other.tobytes())),mask)
            self.assertFalse(c[:,:shift].any())
            self.assertFalse(c[:,-3:].any())
            self.assertTrue(np.isnan(xyz[c==0]).all())
            self.assertGreater((c[:,shift:]>0).mean(),.90)
            self.assertAlmostEqual(np.nanmedian(xyz[:,:,2]),30800/shift,places=3)
        blank = bytes(img.size)
        xyz,c = stereo.reconstruct(tuple(replace(v,payload=blank) for v in (l,r)),mask)
        self.assertFalse(c.any())
        self.assertTrue(np.isnan(xyz).all())

    def test_repeated_and_unrelated(self):
        from dataclasses import replace
        from fusion import Stereo
        stereo = Stereo(self.cal)
        self.assertEqual(stereo.algorithm,'bm')
        with self.assertRaises(ValueError):
            Stereo(dict(self.cal,matcher='unknown'))
        mask = self.masks['42-1-1']
        l,r = self.records[:2]
        img = np.frombuffer(l.payload,'u1').reshape(mask.shape)
        pattern = np.tile(img[:,:16],(1,40))
        noise = np.random.default_rng(100).integers(0,256,img.shape,'u1')
        for left,right in [(pattern,np.roll(pattern,-31,1)),(img,noise)]:
            xyz,c = stereo.reconstruct((replace(l,payload=left.tobytes()),
                                        replace(r,payload=right.tobytes())),mask)
            self.assertFalse(c.any())
            self.assertTrue(np.isnan(xyz).all())

    def test_flat_foreground_cannot_borrow_background_texture(self):
        from dataclasses import replace
        from fusion import Stereo
        l,r = self.records[:2]
        mask = self.masks['42-1-1']
        left = np.frombuffer(l.payload,'u1').reshape(mask.shape).copy()
        right = np.roll(left,-20,axis=1)
        # A small smooth object one disparity pixel nearer than the table.
        # Its width is comparable to the 15-pixel block matcher window.
        y,x = np.indices(mask.shape)
        target = (x-320)**2 + (y-240)**2 <= 7**2
        left[target] = 105
        right[np.roll(target,-21,axis=1)] = 105
        pair = (replace(l,payload=left.tobytes()),replace(r,payload=right.tobytes()))
        for matcher in ('bm','sgbm'):
            with self.subTest(matcher=matcher):
                xyz,c = Stereo(dict(self.cal,matcher=matcher)).reconstruct(pair,mask)
                self.assertFalse(c[target].any())
                self.assertTrue(np.isnan(xyz[target]).all())
                self.assertGreater((c[80:160,100:540]>0).mean(),.90)

    def test_depth_step_and_occlusion(self):
        from dataclasses import replace
        from fusion import Stereo
        l,r = self.records[:2]
        mask = self.masks['42-1-1']
        img = np.frombuffer(l.payload,'u1').reshape(mask.shape)
        # Foreground starts at column 360. Its disparity of 63 obscures
        # 45 columns of the background (disparity 18) in the right image.
        other = np.zeros_like(img)
        other[:,:297] = img[:,18:315]
        other[:,297:577] = img[:,360:]
        xyz,c = Stereo(self.cal).reconstruct((l,replace(r,payload=other.tobytes())),mask)
        for columns,depth in [(slice(30,305),700),(slice(370,620),200)]:
            roi = xyz[10:-10,columns,2]
            self.assertGreater(np.isfinite(roi).mean(),.90)
            self.assertLess(np.nanpercentile(abs(roi-depth),95),25 if depth==700 else 2)
        self.assertLess((c[:,321:354]>0).mean(),.01)

    def test_synthetic_distance_sweep(self):
        from optics_replay import scene
        from reconstruct import LIMITS
        # Fixed central 40% x 40% rectified ROI is within binocular
        # coverage at the nearest test distance.
        for width,rows,depth in [(640,480,z) for z in LIMITS]+[(1280,800,200)]:
            _,stereo,pair,_,_ = scene('CIL914',width,rows,depth,seed=777)
            xyz,_ = stereo.reconstruct(pair,np.zeros((rows,width),bool))
            z = xyz[rows*3//10:rows*7//10,width*3//10:width*7//10,2]
            with self.subTest(width=width,depth=depth):
                self.assertGreaterEqual(np.isfinite(z).mean(),.9)
                self.assertLessEqual(np.nanpercentile(abs(z-depth),95),
                                     1 if width==1280 else LIMITS[depth])

    def test_rotated_ray_cache(self):
        import cv2
        from fusion import Stereo
        matrix = self.cal['right_from_left'].copy()
        matrix[:3,:3] = cv2.Rodrigues(np.array([.005,.01,-.003]))[0]
        for algorithm in ('bm','sgbm'):
            s = Stereo(dict(self.cal,matcher=algorithm,right_from_left=matrix))
            self.assertEqual(s.algorithm,algorithm)
            # Compare finite-depth rays with non-identity rectification
            # against direct homogeneous reprojection in original left axes.
            for u,v,d in [(112,192,31.75),(351,131,95.125),(512,279,14.5)]:
                raw = s.q @ [u,v,d,1.]
                expected = s.left_from_rect @ (raw/raw[3])
                np.testing.assert_allclose(s.unit[v,u]/d,expected[:3],rtol=2e-6)

    def test_map_comparison_equal_coverage_can_hide_swaps(self):
        from rectification_check import paired_changes
        a = np.array([200.,np.nan,200.,200.])
        b = np.array([np.nan,200.,200.5,200.])
        self.assertEqual(paired_changes(a,b),
                         dict(lost=1,gained=1,common=2,changed=1,max_mm=.5))
        self.assertIsNone(paired_changes(a[:1],b[:1])['max_mm'])

    def test_packed_stereo_equivalence(self):
        from unittest.mock import patch
        import fusion
        from rectification_check import off_axis
        for w,h,fish,depth in ((640,480,False,100),(640,480,True,200),
                               (1280,800,False,300),(1280,800,True,1000)):
            stereo,pair = off_axis(w,h,fish,depth)
            mask = np.zeros((h,w),bool)
            mask[h//2:,w//2:w//2+25] = True
            actual = stereo.reconstruct(pair,mask)
            if getattr(fusion._native, 'reciprocal_padded', None) is not None:
                with patch.object(fusion._native, 'reciprocal_padded', None):
                    legacy = stereo.reconstruct(pair,mask)
                for result,ref in zip(actual,legacy):
                    np.testing.assert_array_equal(result,ref)
            with patch.object(fusion,'_native',None):
                expected = stereo.reconstruct(pair,mask)
            for result,ref in zip(actual,expected):
                np.testing.assert_array_equal(result,ref)
            self.assertGreater(np.count_nonzero(actual[1]),1000)
            self.assertFalse(actual[1][mask].any())
            # Simulate the delivery worker retaining a frame while the next
            # one overwrites all matcher scratch with unrelated inputs.
            from dataclasses import replace
            blank = [replace(eye,payload=bytes(w*h)) for eye in pair]
            empty = stereo.reconstruct(blank,mask)
            self.assertFalse(empty[1].any())
            repeated = stereo.reconstruct(pair,mask)
            for result,again,other,ref in zip(actual,repeated,empty,expected):
                self.assertFalse(np.shares_memory(result,again))
                self.assertFalse(np.shares_memory(result,other))
                np.testing.assert_array_equal(result,ref)
                np.testing.assert_array_equal(again,ref)

    def test_bm_search_margin_and_ownership(self):
        import cv2
        from rectification_check import off_axis
        stereo,pair = off_axis(640,480,True,300)
        mask = np.zeros((480,640),bool)
        stereo.reconstruct(pair,mask)
        padded, matches = stereo._bm_buffers
        images = [cv2.remap(np.frombuffer(r.payload,np.uint8).reshape(mask.shape),
                            *maps,cv2.INTER_LINEAR) for r,maps in zip(pair,stereo.maps)]
        for i in (0,1):
            original = cv2.vconcat([images[i],cv2.flip(images[1-i],1)])
            expected = cv2.copyMakeBorder(original,0,0,stereo.n,0,cv2.BORDER_REPLICATE)
            np.testing.assert_array_equal(padded[i],expected)
        with self.assertRaises(ValueError):
            stereo.reconstruct(pair[:1],mask)
        stereo.reconstruct(pair,mask)
        self.assertIs(padded,stereo._bm_buffers[0])
        self.assertIs(matches,stereo._bm_buffers[1])

    def test_off_axis_depth(self):
        from rectification_check import off_axis
        for w,h,fish,limit in [(640,480,False,2),(640,480,True,2),(1280,800,True,1)]:
            stereo,pair = off_axis(w,h,fish,200)
            xyz,_ = stereo.reconstruct(pair,np.zeros((h,w),bool))
            z = xyz[h*3//10:h*7//10,w*3//10:w*7//10,2]
            self.assertGreaterEqual(np.isfinite(z).mean(),.90)
            self.assertLessEqual(np.nanpercentile(abs(z-200),95),limit)

    def test_fixed(self):
        hand = np.eye(4)
        hand[0,3] = 25
        poses = {'1':[(1000,np.eye(4)),(51000,hand)]}
        out = {}
        stats = reconstruct(map(encode,self.records),self.cal,poses,self.masks,out.__setitem__)
        self.assertEqual(stats['products'],2)
        a,b = (out[f'42-1-{i}']['base_mm'] for i in (1,2))
        self.assertAlmostEqual(np.nanmedian(a[:,:,2]),200)
        np.testing.assert_allclose(a,b,equal_nan=True)

    def test_interleaved_restart(self):
        from dataclasses import replace
        left,right = self.records[:2]
        p = Pairs()
        p.accept(left)
        hand = Record(RANGE_L9,3,43,7,1,0,6000,50,8,bytes(13608))
        p.accept(hand)
        p.accept(replace(hand,epoch=8))
        p.accept(replace(hand,seq=2))
        self.assertEqual(p.stats['retired'],1)
        self.assertEqual(p.accept(right),(left,right))
        self.assertEqual(p.stats['orphan'],0)

    def test_fusion_requires_clock(self):
        import json
        link = dict(hand_device=43,overhead_device=42,hand_epoch=7,overhead_epoch=1,
                    valid_us=[5000,7000],scale=1.00001,overhead_start_us=0,uncertainty_us=2)
        self.cal['hand'] = dict(device=43,revision=8,clocks={'7/1':link})
        self.cal['timing'] = dict(uncertainty_us=dict(left=5,right=5,range=5),
                                  residual_mm_s=500,budget_mm=1)
        self.cal['range'] = dict(max_age_us=500,max_gap_us=1000,wrist_from_sensor=np.eye(4),
                                  K=[[4,0,4],[0,4,4],[0,0,1]],max_spread_mm=50,min_support=2)
        left,right = self.records[:2]
        hand = Record(3,3,43,7,1,0,6000,50,8,bytes([200,0,1,0,1,5])*64)
        poses = {'1':[(900,np.eye(4)),(1100,np.eye(4))]}
        def replay():
            out = {}
            reconstruct(map(encode,[left,hand,right]),self.cal,poses,self.masks,out.__setitem__)
            return out['42-1-1']
        result = replay()
        self.assertAlmostEqual(result['range_residual_mm_us'],1000.01)
        self.assertTrue(np.isfinite(result['range_residual_mm']).any())
        self.assertEqual(next(iter(json.loads(result['aux_sources_json']).values()))[:2],[43,7])
        link['uncertainty_us'] = 5000
        self.assertNotIn('range_residual_mm',replay())
        self.cal['timing']['residual_mm_s'] = 0
        self.assertNotIn('range_residual_mm',replay())
        link['uncertainty_us'] = 1001
        self.assertNotIn('range_residual_mm',replay())
        link['uncertainty_us'] = 1000
        from reconstruct import map_hand
        self.assertEqual(map_hand(hand,left,self.cal['hand'])[1],1000)
        # A legal clock error can still exceed the available pose interval.
        self.assertNotIn('range_residual_mm',replay())
        link['uncertainty_us'] = 2
        self.cal['hand']['clocks'].clear()
        self.assertNotIn('range_residual_mm',replay())

    def test_split_snapshot(self):
        from dataclasses import replace
        from stream import HAND_IMAGE, THERMAL
        import json
        optical = dict(wrist_from_sensor=np.eye(4),max_gap_us=500,max_age_us=100,
                       min_support=2,max_spread_mm=20)
        camera = dict(optical,K=self.cal['K_left'],D=[0]*5,size=[640,480],projection='pinhole')
        link = dict(hand_device=43,overhead_device=42,hand_epoch=7,overhead_epoch=1,
                    valid_us=[5000,7000],scale=1,overhead_start_us=0,uncertainty_us=2)
        self.cal.update(hand=dict(device=43,revision=8,clocks={'7/1':link},camera=camera),
                        timing=dict(uncertainty_us=dict(left=5,right=5,range=5,thermal=5,hand_camera=5),
                                    residual_mm_s=500,budget_mm=1),
                        snapshot=dict(max_sigma_mm=2,max_residual_mm=8,min_range_zones=30,
                                      min_thermal_cells_per_half=4,max_subpage_gap_us=100,min_hand_pixels=1000),
                        range=dict(optical,K=[[32,0,27],[0,32,21],[0,0,1]],grid=[54,42]),
                        thermal=dict(optical,K=[[20,0,16],[0,20,12],[0,0,1]]))
        left,right = self.records[:2]
        image = Record(HAND_IMAGE,3,43,7,4,0,6000,50,8,left.payload)
        halves = [replace(image,seq=i+1,kind=THERMAL,us=5970+i*20,exposure=10,
                          payload=bytes([i])+np.full(384,2500,'<i2').tobytes()) for i in (0,1)]
        y,x=np.indices((42,54))
        zones = np.zeros((42,54),dtype=[('mm','<u2'),('sigma','<u2'),('count','u1'),('status','u1')])
        zones['mm'] = np.rint(200*np.sqrt(1+((x-27)/32)**2+((y-21)/32)**2))
        zones['sigma'],zones['count'],zones['status']=1,1,5
        tof = replace(image,seq=3,kind=RANGE_L9,payload=zones.tobytes())
        end = np.eye(4)
        end[0,3]=4
        poses = {'1':[(900,np.eye(4)),(1100,end)]}
        self.masks['hand-43-7-4']=np.zeros((480,640),bool)
        def run(images):
            out = {}
            wire = b''.join(map(encode,[left,*halves,tof,*images,right]))
            reconstruct([wire[:117],wire[117:]],self.cal,poses,self.masks,out.__setitem__)
            return out['42-1-1']
        good = run([image])
        self.assertTrue(good['snapshot_complete'],good['snapshot_json'])
        self.assertEqual(good['hand_us'],1000)
        self.assertEqual(good['base_from_hand_camera'][0,3],2)
        self.assertEqual(good['hand_stereo_index'][240,317],240*640+320)
        self.cal['scene_history_us'] = 150000
        self.cal['range']['distance_model'] = 'rectified_radial_mm'
        mapped = run([image])
        for channel in ('range','hand_camera','thermal_0','thermal_1'):
            self.assertTrue(mapped['scene_'+channel+'_new'])
        np.testing.assert_equal(mapped['scene_base_mm'],good['base_mm'])
        self.assertEqual(mapped['snapshot_json'],good['snapshot_json'])
        original = self.masks['42-1-1']
        self.masks['42-1-1'] = np.ones_like(original)
        hidden = run([image])
        self.masks['42-1-1'] = original
        self.assertFalse(hidden['snapshot_complete'])
        self.assertFalse(hidden['scene_live'].any())
        self.assertTrue(hidden['hand_feedback_available'])
        self.assertTrue(hidden['policy_local_only'])
        for half in (0,1):
            points = hidden[f'thermal_{half}_tof_base_mm']
            self.assertGreater(np.isfinite(points[...,2]).sum(),100)
            self.assertLess(np.nanmax(abs(points[...,2]-200)),0.51)
        self.assertEqual(hidden['hand_range_index'][240,320],21*54+27)
        self.assertAlmostEqual(hidden['hand_range_z_mm'][240,320],200)
        self.assertFalse((hidden['hand_stereo_index']>=0).any())
        self.assertEqual(np.isfinite(hidden['thermal_0_raw_C']).sum(),384)
        self.assertNotIn('hand_direct_covered',good)
        self.cal['hand']['direct_roi'] = [230,150,180,180]
        self.assertTrue(run([image])['hand_direct_covered'])
        self.masks['hand-43-7-4'][150:330,230:410] = True
        sparse = run([image])
        self.assertTrue(sparse['scene_hand_camera_jaw_mask'][240,320])
        self.assertEqual(sparse['hand_range_index'][240,320],-1)
        np.testing.assert_equal(sparse['scene_jaw_mask'],self.masks['42-1-1'])
        self.assertTrue(sparse['snapshot_complete'])
        self.assertEqual(sparse['hand_direct_fraction'],0)
        self.assertFalse(sparse['hand_direct_covered'])
        self.masks['hand-43-7-4'][:] = False
        for bad in ([230,150,0,180],[230,150,180,331],[True,0,4,5],None):
            self.cal['hand']['direct_roi'] = bad
            with self.assertRaises(ValueError):
                run([image])
        del self.cal['hand']['direct_roi']
        self.assertEqual(good['hand_mono8'].tobytes(),left.payload)
        self.assertEqual(json.loads(good['aux_sources_json'])['(8, 0)'][:3],[43,7,4])
        self.assertNotIn('range_observed_base_mm',good)
        self.cal['range']['distance_model']='rectified_radial_mm'
        self.cal['hand']['axis_diagnostic']=dict(max_residual_mm=1,max_neighbor_mm=10,min_cosine=.8)
        measured=run([image])
        self.assertEqual(measured['range_observed_us'],1000)
        np.testing.assert_allclose(measured['range_observed_base_mm'][21,27],[2,0,200])
        np.testing.assert_allclose(measured['diagnostic_axis_base_mm'],[2,0,200],atol=.25)
        self.assertEqual(measured['diagnostic_axis_window_us'],64)
        self.masks['hand-43-7-4'][240,320]=True
        self.assertNotIn('diagnostic_axis_base_mm',run([image]))
        self.masks['hand-43-7-4'][240,320]=False
        del self.cal['range']['distance_model']
        del self.cal['hand']['axis_diagnostic']
        # 20 us nominal separation plus two 5 us sensor errors and
        # two 2 us clock mapping uncertainties, with no correlation guarantee.
        self.cal['snapshot']['max_subpage_gap_us']=33
        uncertain=run([image])
        self.assertFalse(uncertain['snapshot_complete'])
        self.assertIn('subpage_gap',json.loads(uncertain['snapshot_json'])['reasons'])
        self.cal['snapshot']['max_subpage_gap_us']=34
        exact=run([image])
        self.assertTrue(exact['snapshot_complete'])
        self.assertEqual(json.loads(exact['timing_json'])['worst_subpage_gap_us'],34)
        self.cal['snapshot']['max_subpage_gap_us']=100
        # Replay one more valid stereo pair before any hand channel updates.
        out = {}
        wire = b''.join(map(encode,[left,*halves,tof,image,right,
                           replace(left,pair=2,seq=3,us=1020),
                           replace(right,pair=2,seq=4,us=1020)]))
        stats = reconstruct([wire],self.cal,poses,self.masks,out.__setitem__)
        self.assertEqual(stats['complete_snapshots'],1)
        self.assertEqual(stats['already_fused'],4)
        self.assertEqual(stats['pending_aux'],0)
        self.assertNotIn('superseded_hand_camera',stats)
        second = out['42-1-2']
        self.assertFalse(second['snapshot_complete'])
        self.assertEqual(second['aux_sources_json'],good['aux_sources_json'])
        self.assertFalse(any(json.loads(second['snapshot_json'])['fresh'].values()))
        for field in ('range_residual_mm','thermal_0_C','thermal_1_C','hand_stereo_index'):
            self.assertNotIn(field,second)
        overlap = {}
        self.assertEqual(reconstruct([wire],self.cal,poses,self.masks,
                                     overlap.__setitem__,overlap=True),stats)
        self.assertEqual(list(overlap),list(out))
        for name,fields in out.items():
            self.assertEqual(fields.keys(),overlap[name].keys())
            for field,value in fields.items():
                np.testing.assert_array_equal(value,overlap[name][field],err_msg=field)
        # A device restart must commit the old epoch before resetting freshness.
        self.cal['hand']['clocks']['8/1'] = dict(link,hand_epoch=8,overhead_start_us=20)
        self.masks['hand-43-8-4'] = self.masks['hand-43-7-4']
        restart = [left,*halves,tof,image,right,
                   *(replace(a,epoch=8) for a in (*halves,tof,image)),
                   replace(left,pair=2,seq=3,us=1020),replace(right,pair=2,seq=4,us=1020)]
        overlap.clear()
        rebooted = reconstruct(map(encode,restart),self.cal,poses,self.masks,
                               overlap.__setitem__,overlap=True)
        self.assertEqual(rebooted['complete_snapshots'],2)
        # Reusing a previous clock under the new key must keep only stereo.
        self.cal['hand']['clocks']['8/1'] = link.copy()
        stale = {}
        replayed = reconstruct(map(encode,restart),self.cal,poses,self.masks,
                               stale.__setitem__,overlap=True)
        self.assertEqual(replayed['complete_snapshots'],1)
        self.assertEqual(replayed['withheld_aux'],4)
        self.assertFalse(stale['42-1-2']['snapshot_complete'])
        self.assertEqual(json.loads(stale['42-1-2']['aux_sources_json']),{})
        self.cal['hand']['clocks']['8/1'] = dict(link,hand_epoch=8,overhead_start_us=20)
        self.assertEqual([json.loads(o['aux_sources_json'])['(8, 0)'][1]
                          for o in overlap.values()],[7,8])
        from stream import DISCONNECT
        # Loss of the hand endpoint invalidates cached measurements, while
        # the independently clocked overhead pair remains valid for stereo.
        lost = [left,*halves,tof,image,Record(DISCONNECT,0,43,7,0,0,0,0,0,b'\0'),right]
        overlap.clear()
        interrupted = reconstruct(map(encode,lost),self.cal,poses,self.masks,
                                  overlap.__setitem__,overlap=True)
        self.assertEqual(interrupted['discarded_on_disconnect'],4)
        self.assertEqual(interrupted['pairs'],1)
        self.assertFalse(overlap['42-1-1']['snapshot_complete'])
        self.assertEqual(overlap['42-1-1']['aux_sources_json'],'{}')
        # A corrupt final hand update has no later hand sequence to expose
        # its loss. A valid OH3 pair may survive, but cannot use the cache.
        from stream import STREAM_GAP
        gap = Record(STREAM_GAP,0,43,7,0,0,0,0,0,b'\0')
        overlap.clear()
        damaged = reconstruct(map(encode,[left,*halves,tof,image,gap,right]),
                              self.cal,poses,self.masks,overlap.__setitem__,overlap=True)
        self.assertEqual(damaged['discarded_on_gap'],4)
        self.assertEqual(damaged['stream_gaps'],1)
        self.assertEqual(overlap['42-1-1']['aux_sources_json'],'{}')
        self.assertFalse(overlap['42-1-1']['snapshot_complete'])
        def fail_write(name,result):
            raise OSError('failed archive write')
        with self.assertRaisesRegex(OSError,'failed archive write'):
            reconstruct([wire],self.cal,poses,self.masks,fail_write,overlap=True)
        self.assertFalse(run([])['snapshot_complete'])
        self.assertFalse(run([replace(image,calibration=9)])['snapshot_complete'])
        self.assertFalse(run([replace(image,us=6200)])['snapshot_complete'])
        self.masks['hand-43-7-4'][:]=True
        self.assertFalse(run([image])['snapshot_complete'])
        self.masks.pop('hand-43-7-4')
        self.assertNotIn('hand_stereo_index',run([image]))

    def test_clock_fit(self):
        from clock_fit import fit
        from reconstruct import map_hand
        from dataclasses import replace
        events = [dict(event=i+1,hand_device=43,overhead_device=42,hand_epoch=7,
                       overhead_epoch=1,hand_us=1000000+i*1000000,
                       overhead_us=9000000+i*1000020+(i==1)*3) for i in range(3)]
        data = dict(events=events,event_error_us=5,relative_rate_ppm=50)
        hand = dict(device=43,revision=8,clocks=fit(data))
        left = self.records[0]
        sample = replace(left,epoch=7,device=43,calibration=8,us=2000000)
        mapped,bound = map_hand(sample,left,hand)
        self.assertEqual(mapped.us,10000020)
        for field in ('hand_device','overhead_device','hand_epoch','overhead_epoch'):
            with self.assertRaises(ValueError):
                fit(dict(data,events=[dict(e,**{field:2**32}) for e in events]))
            old = hand['clocks']['7/1'].copy()
            del old[field]
            with self.assertRaises(ValueError):
                map_hand(sample,left,dict(hand,clocks={'7/1':old}))
        self.assertEqual(bound,44)
        for bad in (replace(sample,epoch=8),replace(sample,us=3000000)):
            with self.assertRaises((ValueError,KeyError)):
                map_hand(bad,left,hand)
        with self.assertRaises(ValueError):
            map_hand(sample,replace(left,device=99),hand)
        for change in (dict(event=4),dict(hand_epoch=8),dict(overhead_us=12000000)):
            with self.assertRaises(ValueError):
                fit(dict(data,events=[events[0],dict(events[1],**change),events[2]]))
        with self.assertRaises(ValueError):
            fit(dict(data,relative_rate_ppm=2000))

    def test_hand_projection(self):
        from unittest.mock import patch
        import fusion
        from stream import HAND_IMAGE
        rng = np.random.default_rng(804)
        points = rng.uniform([-120,-80,100],[120,80,300],(120,240,3))
        mount = np.eye(4)
        mount[0,3] = 3
        poses = [(900,np.eye(4)),(1100,np.eye(4))]
        for w,h,flags in [(640,480,3),(1280,800,7)]:
            r = Record(HAND_IMAGE,flags,42,1,4,0,1000,50,3,bytes(h*w))
            mask = np.zeros((h,w),bool)
            mask[:,::7] = True
            for lens,d in [('pinhole',[.1,-.03,.002,-.004,.001]),('fisheye',[.1,-.03,.002,-.004])]:
                cal = dict(K=[[400,0,w/2],[0,400,h/2],[0,0,1]],D=d,projection=lens,
                           size=[w,h],wrist_from_sensor=mount,max_age_us=100,
                           max_gap_us=250,max_spread_mm=10)
                def project(xyz):
                    return fusion.register_hand(xyz,r,r,poses,cal,mask,2)['hand_stereo_index']
                actual = project(points)
                with patch.object(fusion,'_native',None):
                    np.testing.assert_array_equal(actual,project(points))
                target = np.array([[[3.,0,204],[3,0,200],[3,0,-1],[np.nan,0,20]]])
                self.assertEqual(project(target)[h//2,w//2],1)
                target[0,0,2] = 211
                self.assertFalse((project(target)>=0).any())
                with self.assertRaises(ValueError):
                    fusion.register_hand(points,r,r,poses,cal,mask[:-1],2)
                with self.assertRaises(ValueError):
                    fusion.register_hand(points,r,r,poses,cal,mask,76)

    def test_fisheye_projection(self):
        import cv2
        from fusion import Stereo
        cal = dict(self.cal,projection='fisheye',D_left=[0.0]*4,D_right=[0.0]*4)
        stereo = Stereo(cal)
        # A point 42 mm to the right of the left optical axis at Z=200.
        # Input radius for the equidistant model is f*atan(X/Z).
        f = stereo.q[2,3]
        cx,cy = -stereo.q[0,3],-stereo.q[1,3]
        disp = f*42/200
        point = stereo.q @ [cx+disp,cy,disp,1]
        np.testing.assert_allclose(point[:3]/point[3],[42,0,200],atol=1e-4)
        sx = cv2.getRectSubPix(stereo.maps[0][0],(1,1),(cx+disp,cy))[0,0]
        self.assertAlmostEqual(float(sx),320+300*np.arctan(42/200),delta=.01)
        with self.assertRaises(ValueError):
            Stereo(dict(cal,projection='unknown'))

    def test_disconnect_retires_epoch_before_new_pair(self):
        import io
        from queue import Queue
        from threading import Event
        from dataclasses import replace
        from capture_split import collect
        from stream import Decoder, DISCONNECT, STREAM_GAP
        left,right = self.records[:2]
        stop,events,raw = Event(),Queue(),io.BytesIO()
        first = encode(left)
        second = b''.join(map(encode,[right,replace(left,epoch=2),replace(right,epoch=2)]))
        def source():
            if not raw.tell():
                yield first
                raise ConnectionError('unplug')
            yield second
            stop.set()
        collect('overhead',42,source,raw,events,stop)
        self.assertEqual(raw.getvalue(),first+second)
        archive = [e for _,e in events.queue if isinstance(e,Record)]
        self.assertEqual([r.kind for r in archive],[1,DISCONNECT,STREAM_GAP,1,2])
        self.assertEqual(events.queue[-1][1]['stale_epoch'],1)
        self.assertEqual(list(Decoder().feed(encode(archive[1]))),[])
        # Even if old bytes are reinserted after the boundary, no old
        # right image can complete the interrupted pair.
        archive.insert(2,right)
        result = {}
        stats = reconstruct(map(encode,archive),self.cal,{},
                            {'42-2-1':self.masks['42-1-1']},result.__setitem__,overlap=True)
        self.assertEqual(list(result),['42-2-1'])
        for key in ('disconnects','orphan','retired','products'):
            self.assertEqual(stats[key],1)

    def test_capture_corruption_boundary(self):
        import io
        from dataclasses import replace
        from queue import Queue
        from threading import Event
        from capture_split import collect
        from stream import Decoder, HEALTH, STREAM_GAP
        left,right = self.records[:2]
        bad = bytearray(encode(Record(HEALTH,1,42,1,3,0,1000,0,3,b'{}')))
        bad[-1] ^= 1
        fresh = [replace(a,seq=a.seq+2,pair=2,us=a.us+100) for a in (left,right)]
        for damage in (bad,b'junk'):
            stop,events,raw = Event(),Queue(),io.BytesIO()
            def port():
                yield encode(left)+damage[:3]
                yield damage[3:]+encode(right)+b''.join(map(encode,fresh))
                stop.set()
            collect('overhead',42,port,raw,events,stop)
            records = [e for _,e in events.queue if isinstance(e,Record)]
            self.assertEqual([e.kind for e in records],[1,STREAM_GAP,2,1,2])
            self.assertEqual(list(Decoder().feed(encode(records[1]))),[])
            for chunks in (map(encode,records), [raw.getvalue()]):
                out = {}
                stats = reconstruct(chunks,self.cal,{},self.masks,out.__setitem__)
                self.assertEqual(stats['stream_gaps'],1)
                self.assertEqual(list(out),['42-1-2'])

    def test_reader_reconnect(self):
        import io
        from queue import Queue
        from threading import Event
        from capture_split import collect
        wire = encode(self.records[0])
        stop,events,raw = Event(),Queue(),io.BytesIO()
        def source():
            if raw.tell()==0:
                yield wire[:35]
                raise ConnectionError('disconnected')
            yield wire[:35]
            yield wire[35:]
            stop.set()
        collect('overhead',42,source,raw,events,stop)
        self.assertEqual(events.get_nowait()[1],'disconnected')
        from stream import STREAM_GAP
        self.assertEqual(events.get_nowait()[1],Record(STREAM_GAP,0,42,0,0,0,0,0,0,b'\0'))
        self.assertEqual(events.get_nowait()[1]['trailing'],35)
        self.assertEqual(events.get_nowait()[1],self.records[0])
        self.assertEqual(raw.getvalue(),wire[:35]+wire)

    def test_partial_shutdown(self):
        import io
        from queue import Queue
        from threading import Event
        from capture_split import collect
        from stream import STREAM_GAP
        stop,events = Event(),Queue()
        def source():
            yield b''.join(map(encode,self.records[:2]))+encode(self.records[2])[:70]
            stop.set()
        collect('overhead',42,source,io.BytesIO(),events,stop)
        self.assertEqual(events.queue[-1][1]['trailing'],70)
        self.assertEqual(events.queue[-2][1],Record(STREAM_GAP,0,42,1,0,0,0,0,0,b'\0'))
