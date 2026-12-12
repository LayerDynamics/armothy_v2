"""Offline, conservative AVIS reconstruction. No controller or actuator writes."""
import argparse
from collections import Counter
import json
from pathlib import Path
import numpy as np
from fusion import Stereo, pose, transform, associate, qualification
from snapshot import timing, evaluate
from dataclasses import replace
from stream import Decoder, Pairs, RANGE_SHAPES, RANGE, THERMAL, VALID, MIDPOINT, PRECISION

LIMITS = {100:2,150:2,200:2,300:4,500:10,750:25,1000:45}


def reconstruct(chunks, cal, poses, masks, output, truth=None, roi=None):
    decoder, pairs, stereo = Decoder(),Pairs(),Stereo(cal)
    aux, metrics = {},Counter()
    consumed, latest = {}, {}
    for data in chunks:
        for r in decoder.feed(data):
            previous = pairs.session
            previous_seq = pairs.last if previous == (r.device,r.epoch) else None
            lost = pairs.stats['lost_records']
            pair = pairs.accept(r)
            if previous != pairs.session:
                consumed.clear()
                latest.clear()
            if previous != pairs.session or lost != pairs.stats['lost_records']:
                aux.clear()
            if r.kind in RANGE_SHAPES or r.kind==THERMAL:
                if (r.device,r.epoch) != pairs.session or r.seq != pairs.last or r.seq == previous_seq:
                    continue
                if r.kind==THERMAL and r.payload[0] not in (0,1):
                    aux.pop((THERMAL,0),None)
                    aux.pop((THERMAL,1),None)
                    metrics['malformed_thermal']+=1
                    continue
                key = (THERMAL,r.payload[0]) if r.kind==THERMAL else (RANGE,0)
                if r.kind == THERMAL:
                    other = (THERMAL,1-r.payload[0])
                    if latest.get(key,-1) >= latest.get(other,-1) or r.us <= latest.get(other,-1):
                        aux.pop(other,None)
                if r.us <= latest.get(key, -1):
                    aux.pop(key, None)
                    metrics['aux_clock_faults'] += 1
                    continue
                latest[key] = r.us
                if (r.flags & 3)==(VALID|MIDPOINT) and r.calibration==cal['revision']:
                    aux[key] = r
                else:
                    aux.pop(key,None)
                continue
            if not pair:
                continue
            left,right=pair
            name=f'{left.device}-{left.epoch}-{left.pair}'
            try:
                samples=poses[str(left.epoch)]
                mask=masks[name]
                if mask.dtype!=bool or mask.shape!=stereo.size[::-1]:
                    raise ValueError('jaw mask must match rectified profile')
                reference = replace(left, us=(left.us+right.us)/2)
                wrist = pose(samples,reference.us,cal['max_gap_us'])
                xyz,confidence=stereo.reconstruct(pair,mask)
            except (KeyError,ValueError) as exc:
                metrics['withheld']+=1
                print(json.dumps(dict(pair=name,reason=str(exc))))
                continue
            base=transform(xyz,wrist @ stereo.wrist)
            result=dict(left_mm=xyz,base_mm=base,confidence=confidence,reference_us=reference.us,
                        timestamps_us=[left.us,right.us],calibration=left.calibration)
            timing_report = None
            if 'timing' in cal:
                tc=cal['timing']
                timing_report=timing(pair,aux.values(),tc['uncertainty_us'],
                                     tc['residual_mm_s'],tc['budget_mm'])
                result['timing_json']=json.dumps(timing_report)
                if not all(timing_report['channels'][k]['usable'] for k in ('left','right')):
                    metrics['withheld']+=1
                    continue
            else:
                metrics['timing_unknown']+=1
            for (kind,half),a in aux.items():
                channel='range' if kind==RANGE else f'thermal_{half}'
                if not timing_report or not timing_report['channels'][channel]['usable']:
                    metrics['withheld_aux']+=1
                    continue
                sensor='range' if kind==RANGE else 'thermal'
                key='range_residual_mm' if kind==RANGE else f'thermal_{half}_C'
                try:
                    result[key]=associate(base,a,reference,samples,cal[sensor])
                    result[key+'_us']=a.us
                except (ValueError,KeyError):
                    metrics['withheld_aux']+=1
            decision = evaluate(result, aux, timing_report, cal.get('snapshot'), consumed)
            result['snapshot_complete'] = decision['complete']
            result['snapshot_json'] = json.dumps(decision)
            metrics['complete_snapshots' if decision['complete'] else 'incomplete_aux'] += 1
            for reason in decision['reasons']:
                metrics['snapshot_' + reason] += 1
            output(name,result)
            metrics['products']+=1
            if truth is not None:
                z=xyz[:,:,2]
                limit=1 if left.flags&PRECISION and truth==200 else LIMITS[truth]
                quality=qualification(z,truth,roi,limit)
                print(json.dumps(dict(pair=name,scope='stereo ROI only',**quality)))
                metrics['outside_limit']+=int(not quality['passed'])
    return dict({**decoder.stats, **pairs.stats, **metrics},trailing=len(decoder.buf),unpaired=len(pairs.pending))


def main():
    p=argparse.ArgumentParser()
    for k in ['archive','calibration','poses','masks','out']:
        p.add_argument(k,type=Path)
    p.add_argument('--require-aux',action='store_true')
    p.add_argument('--truth',type=int,choices=LIMITS)
    p.add_argument('--roi',type=Path)
    a=p.parse_args()
    if bool(a.truth)!=bool(a.roi):
        p.error('supply both --truth and --roi')
    roi=np.load(a.roi,allow_pickle=False) if a.roi else None
    cal=json.loads(a.calibration.read_text())
    if roi is not None and (roi.dtype!=bool or roi.shape!=tuple(cal['size'][::-1])):
        p.error('invalid ROI')
    a.out.mkdir(exist_ok=False)
    def write(name,result):
        with (a.out/(name+'.npz')).open('xb') as f:
            np.savez(f,**result)
    with a.archive.open('rb') as f, np.load(a.masks,allow_pickle=False) as masks:
        stats=reconstruct(iter(lambda:f.read(65536),b''),cal,json.loads(a.poses.read_text()),
                          masks,write,a.truth,roi)
        print(json.dumps(stats))
        if not stats.get('products') or (a.require_aux and stats.get('incomplete_aux')) or any(stats.get(k) for k in
            ('missing_pairs','clock_faults','bad_header','bad_payload','lost_records','withheld','outside_limit','trailing',
             'unpaired','rejected','orphan','late','retired','replayed','discarded_bytes','malformed_thermal','aux_clock_faults','withheld_aux')):
            raise SystemExit(1)


if __name__=='__main__':
    main()
