"""Split optical distance screen. Simulated plane and provisional mount offsets."""
import argparse
import json
import cv2
import numpy as np
from optics_replay import scene
from benchmark_split import benchmark


class Split:
    def __init__(self,model,depth,seed=139,*,parallax=False):
        self.model,self.depth,self.seed = model,depth,seed
        self.camera,self.stereo,self.zones,self.local = {},[],[],{}
        self.hits = {}
        self.parallax = parallax
        self.visual = {}
        self.agreed = set()
        self.disagreements = []
        self.updates = dict.fromkeys(('hand_camera','range','thermal_0','thermal_1'),0)

    def configure(self,cal):
        w,h = cal['size']
        self.width = w
        texture = np.random.default_rng(self.seed).integers(0,256,(2200,2200),np.uint8)
        optics,_,pair,self.indices,self.total = scene(self.model,w,h,self.depth,texture=texture)
        # Base frame coincides with the hand camera at traverse center.
        # Both cameras face +Z and the left eye is 21 mm left of center.
        optics['base_from_left'][:3,3] = [-21,0,200-self.depth]
        cal.update(optics)
        cal['scene_history_us'] = 150000
        cal['hand']['direct_roi'] = [230,150,180,180]
        cal['range']['distance_model'] = 'rectified_radial_mm'
        cal['hand']['axis_diagnostic'] = dict(max_residual_mm=1,max_neighbor_mm=10,min_cosine=.8)
        if self.parallax:
            cal['hand']['parallax'] = dict(max_age_us=200000,min_baseline_mm=30,max_disagreement_mm=2)
        for key,y in [('range',-22.7),('thermal',14)]:
            mount = np.eye(4)
            mount[1,3] = y
            cal[key]['wrist_from_sensor'] = mount
        # Hand pitch = 2/3 mm on the scene. Texture pitch = 2 mm.
        y,x = np.indices((480,640),dtype=np.float32)
        mask = np.zeros((480,640),bool)
        self.views = {s:(cv2.remap(texture,1100+(x-320+s)/3,1100+(y-240)/3,
                                   cv2.INTER_LINEAR).tobytes(),mask) for s in range(-75,76,25)}
        return tuple(r.payload for r in pair), self.views

    def score(self,out):
        for channel in self.updates:
            self.updates[channel] += int(out.get('scene_'+channel+'_new',False))
        if not np.array_equal(out['scene_live'],np.isfinite(out['base_mm'][...,2])):
            raise AssertionError('scene promoted historical pixels')
        z = out['base_mm'][:,:,2][self.indices]
        valid = z[np.isfinite(z)]
        self.stereo.append((len(valid)/self.total,float(np.percentile(abs(valid-200),95))
                            if len(valid) else None))
        if 'hand_stereo_index' in out and out['hand_us'] not in self.camera:
            image = out['hand_mono8'].tobytes()
            shifts = [s for s,(data,_) in self.views.items() if image==data]
            if len(shifts)!=1:
                raise AssertionError('unknown hand texture')
            y,x = np.mgrid[150:330,230:410]
            ids = out['hand_stereo_index'][y,x]
            good = ids>=0
            if (out['hand_direct_fraction']!=good.mean()
                    or out['hand_direct_covered']!=bool(good.mean()>=.9)):
                raise AssertionError('hand ROI differs from independent score')
            xyz = out['base_mm'].reshape(-1,3)[ids[good]]
            truth = np.stack([(x+shifts[0]-320)*2/3,(y-240)*2/3,np.full_like(x,200)],axis=-1)
            error = np.linalg.norm(xyz-truth[good],axis=1)
            self.camera[out['hand_us']] = (float(good.mean()),float(np.percentile(error,95))
                                           if len(error) else None)
        if 'range_usable' in out:
            self.zones.append(int(out['range_usable'].sum()))
        if 'range_observed_base_mm' in out:
            raw = json.loads(out['aux_sources_json'])['(3, 0)']
            j = round((raw[3]-205000)*15/1e6)
            dx = (0,100/3,100/3,0,-100/3,-100/3)[j%6]
            y,x = np.indices((42,54))
            truth = np.stack(((x-27)*6.25+dx,(y-21)*6.25-22.7,np.full_like(x,200)),axis=-1)
            error = np.linalg.norm(out['range_observed_base_mm']-truth,axis=-1)
            if not np.isfinite(error).all():
                raise AssertionError('missing ideal range return')
            self.local[j] = float(np.percentile(error,95))
            if 'axis_disagreement_mm' in out:
                image = out['hand_mono8'].tobytes()
                shift, = [s for s,(data,_) in self.views.items() if image==data]
                err = np.linalg.norm(out['parallax_base_mm']-[shift*2/3,0,200])
                self.visual[out['hand_us']] = float(err)
                self.disagreements.append(out['axis_disagreement_mm'])
                if out['axis_corroborated']:
                    self.agreed.add(j)
            if 'diagnostic_axis_base_mm' in out and j not in self.hits:
                image = out['hand_mono8'].tobytes()
                shift, = [s for s,(data,_) in self.views.items() if image==data]
                self.hits[j] = float(np.linalg.norm(out['diagnostic_axis_base_mm']-[shift*2/3,0,200]))

    def report(self,complete,seconds,stats,stages):
        worst = max((p for _,p in self.camera.values() if p is not None),default=None)
        coverage = min((c for c,_ in self.camera.values()),default=0)
        overhead = min(c for c,_ in self.stereo)
        count = (30 if self.width==640 else 15)*seconds
        if len(self.local)!=15*seconds:
            raise AssertionError('missing range map')
        visual_max = max(self.visual.values(),default=None)
        corroborated = (len(self.agreed)==15*seconds and visual_max is not None and visual_max<=2
                        and max(self.disagreements,default=np.inf)<=2)
        return dict(model=self.model,width=self.width,overhead_mm=self.depth,hand_mm=200,seed=self.seed,
                    scene_updates=stats.get('scene_updates',0),
                    scene_layer_updates=self.updates,
                    parallax_enabled=self.parallax,visual_samples=len(self.visual),
                    visual_max_mm=visual_max,corroborated_range_maps=len(self.agreed),
                    max_disagreement_mm=max(self.disagreements,default=None),
                    overhead_coverage=overhead,overhead_p95_mm=max((p for _,p in self.stereo
                                                               if p is not None),default=None),
                    hand_images=len(self.camera),hand_pixel_support=coverage,hand_p95_mm=worst,
                    ideal_range_p95_mm=max(self.local.values()),range_maps=len(self.local),
                    ideal_axis_samples=len(self.hits),ideal_axis_max_mm=max(self.hits.values(),default=None),
                    min_usable_zones=min(self.zones,default=0),snapshots=complete,
                    reasons={k:v for k,v in stats.items() if k.startswith('snapshot_')},
                    covered_snapshots=stats.get('covered_snapshots',0),
                    sparse_snapshots=stats.get('sparse_snapshots',0),
                    stereo_ms=stages['stereo']['mean'],
                    passed=bool((not self.parallax or corroborated)
                                and stats.get('covered_snapshots',0)==complete
                                and not stats.get('sparse_hand_roi')
                                and overhead>=.9 and coverage>=.9 and worst is not None and worst<=2
                                and len(self.hits)==15*seconds and max(self.hits.values())<=2
                                and max(self.local.values())<=2 and len(self.camera)==count and complete==8*seconds))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--model',choices=['CIL914','CIL023'],default='CIL914')
    p.add_argument('--depth',type=int,choices=[780,930,980],nargs='+',default=[780,930,980])
    p.add_argument('--width',type=int,choices=[640,1280],nargs='+',default=[640,1280])
    p.add_argument('--seconds',type=int,default=1)
    p.add_argument('--parallax',action='store_true',help='require visual corroboration of the local plane')
    p.add_argument('--overlap',action='store_true',help='pace input and check queued latency')
    args=p.parse_args()
    if args.seconds<1:
        p.error('positive duration required')
    failures=0
    for width in args.width:
        for depth in args.depth:
            result=benchmark(width,args.seconds,5,moving=True,geometry=Split(args.model,depth,parallax=args.parallax),
                             paced=args.overlap,overlap=args.overlap)
            print(json.dumps(result,allow_nan=False),flush=True)
            failures+=int(not result['passed'])
    raise SystemExit(int(failures>0))
