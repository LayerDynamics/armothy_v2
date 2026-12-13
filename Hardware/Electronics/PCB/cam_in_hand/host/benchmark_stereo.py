"""In-memory encoded stereo replay. USB and file output are outside the timer."""
import argparse
import json
import time
from dataclasses import replace

import cv2
import numpy as np
from optics_replay import scene
from reconstruct import reconstruct
from stream import encode


def benchmark(algorithm,width,count,model='CIL914'):
    rows,hz = {640:(480,60),1280:(800,15)}[width]
    warmup = 4
    depths = [980,930,780]
    bank = []
    for i,depth in enumerate(depths):
        cal,_,pair,indices,total = scene(model,width,rows,depth,algorithm,seed=201+i)
        bank.append((pair,indices))
    cal['timing'] = dict(uncertainty_us=dict(left=10,right=10),residual_mm_s=500,budget_mm=1)
    cal['base_from_left'] = np.diag([1.,-1.,-1.,1.])
    cal['base_from_left'][:3,3] = [-21,-220,980]
    blank = np.zeros((rows,width),bool)
    masks = {}
    packets = []
    for i in range(count+warmup):
        pair,_ = bank[i%len(bank)]
        masks[f'42-1-{i+1}'] = blank
        packets.append(b''.join(encode(replace(r,pair=i+1,seq=2*i+j+1,us=1000+i*1000000//hz))
                                for j,r in enumerate(pair)))
    elapsed = []
    scores = []
    start = None
    wall = []
    def chunks():
        nonlocal start
        for i,packet in enumerate(packets):
            start = time.perf_counter_ns()
            if i==warmup:
                wall.append(start)
            yield packet
    def emit(name,result):
        elapsed.append((time.perf_counter_ns()-start)/1e6)
        i = len(elapsed)-1
        if result['matcher'] != algorithm:
            raise AssertionError('requested matcher not used')
        if name != f'42-1-{i+1}' or result['snapshot_complete']:
            raise AssertionError('wrong pair or unsupported auxiliary completion')
        k = i%len(bank)
        z = result['base_mm'][:,:,2][bank[k][1]]
        error = np.abs(z[np.isfinite(z)]-(980-depths[k]))
        if not len(error):
            raise ValueError('empty reconstruction')
        scores.append((len(error)/total,float(np.percentile(error,95))))
    stats = reconstruct(chunks(),cal,{},masks,emit)
    wall_seconds = (time.perf_counter_ns()-wall[0])/1e9
    if stats.get('products') != len(packets) or stats.get('unpaired') or stats.get('trailing'):
        raise ValueError(stats)
    dt = np.array(elapsed[warmup:])
    quality = np.array(scores[warmup:])
    # A late pair can delay the next one. Model a periodic unbuffered source.
    queue_ms = 0.
    max_lag_ms = 0.
    for duration in dt:
        queue_ms = max(0.,queue_ms+duration-1000/hz)
        max_lag_ms = max(max_lag_ms,queue_ms)
    return dict(consumer_pairs_s=count/wall_seconds,max_lag_ms=max_lag_ms,
                final_lag_ms=queue_ms,opencv=cv2.__version__,model=model,matcher=algorithm,width=width,count=count,threads=cv2.getNumThreads(),
                mean_ms=dt.mean(),p95_ms=np.percentile(dt,95),pairs_s=1000/dt.mean(),
                over_period=int((dt>1000/hz).sum()),min_coverage=quality[:,0].min(),
                worst_frame_p95_mm=quality[:,1].max())


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--count',type=int,default=24)
    parser.add_argument('--matcher',choices=['sgbm','bm','both'],default='both')
    args=parser.parse_args()
    if args.count<3:
        parser.error('at least three pairs required')
    for width in (640,1280):
        for matcher in (['sgbm','bm'] if args.matcher=='both' else [args.matcher]):
            print(json.dumps(benchmark(matcher,width,args.count)),flush=True)
