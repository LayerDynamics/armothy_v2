"""Mixed-cadence synthetic split AVIS replay. No USB, file writes or control."""
import argparse
import json
import platform
from pathlib import Path
import time
import cv2
import numpy as np
import fusion
from stream import Record, encode, THERMAL, RANGE_L9, HAND_IMAGE, OH4_RGB
from reconstruct import reconstruct


def traverse(us):
    """Ideal transverse translation in mm relative to the replay origin."""
    return 50-abs((us+100000)%400000-200000)/2000


def benchmark(width,seconds,speed,*,paced=False,overlap=False,moving=False,geometry=None,hand_hz=30,h4=False,
              oh4=False, matcher=None, drop_expired=False, stall_ms=0):
    if (drop_expired or stall_ms) and not (paced and h4 and oh4 and geometry is None):
        raise ValueError('deadline experiments require paced OH4/H4 replay')
    if type(stall_ms) is not int or stall_ms < 0:
        raise ValueError('expected nonnegative integer stall_ms')
    if hand_hz not in (30,60,120) or (hand_hz != 30 and geometry is not None):
        raise ValueError('split-distance geometry is defined for 30 Hz hand images')
    if overlap and not paced:
        raise ValueError('overlap requires a paced benchmark')
    h,hz,f,flags = {640:(480,60,300,3),1280:(800,15,600,7)}[width]
    k = [[f,0,width//2],[0,f,h//2],[0,0,1]]
    baseline = np.eye(4)
    baseline[0,3] = -42
    # All views see a static ideal plane. Speed is a *bound* supplied to
    # the timing policy, independent of the known synthetic pose history.
    img = np.random.default_rng(139).integers(0,256,(h,width),dtype='u1')
    eyes = (img.tobytes(),np.roll(img,-int(f*42/200),axis=1).tobytes())
    mask = np.zeros(img.shape,bool)
    hand_mask = np.zeros((480,640),bool)
    mounts = dict(wrist_from_sensor=np.eye(4),max_gap_us=5000,max_age_us=130000,
                  min_support=2,max_spread_mm=20)
    end = (seconds+1)*1000000
    clocks = {'7/1':dict(valid_us=[5000,end+5000],overhead_start_us=0,
                         hand_device=43,overhead_device=42,hand_epoch=7,overhead_epoch=1,
                         uncertainty_us=20,scale=1)}
    hand = dict(device=43,revision=8,clocks=clocks,camera=dict(mounts,
                size=[640,480],stable_raster=hand_hz>30,projection='pinhole',D=[0]*5,K=[[300,0,320],[0,300,240],[0,0,1]]))
    cal = dict(device=42,revision=3,size=[width,h],K_left=k,K_right=k,
               D_left=[0]*5,D_right=[0]*5,right_from_left=baseline,
               base_from_left=np.eye(4),hand=hand,
               timing=dict(uncertainty_us=dict(left=5,right=5,range=5,thermal=5,hand_camera=5),
                           residual_mm_s=speed,budget_mm=1),
               snapshot=dict(max_sigma_mm=2,max_residual_mm=8,min_range_zones=30,
                             min_thermal_cells_per_half=4,max_subpage_gap_us=63000,min_hand_pixels=1000),
               range=dict(mounts,K=[[32,0,27],[0,32,21],[0,0,1]],grid=[54,42]),
               thermal=dict(mounts,K=[[20,0,16],[0,20,12],[0,0,1]]))
    if h4:
        if geometry is not None:
            raise ValueError('split-distance fixture requires thermal')
        from snapshot import H4
        cal['sensor_profile'] = H4
        hand['revision'] = 0x48040001
        del cal['thermal'], cal['timing']['uncertainty_us']['thermal']
        del cal['snapshot']['min_thermal_cells_per_half'], cal['snapshot']['max_subpage_gap_us']
    if matcher is not None:
        cal['matcher'] = matcher
    color_support = []
    if oh4:
        if not h4:
            raise ValueError('OH4 benchmark requires H4')
        # 200 mm frontoparallel fixture. RGB is 21 mm right and 24 mm
        # above the left camera. Reproject the same texture into the crop.
        rgb_pose = np.eye(4)
        rgb_pose[:3,3] = [21,-24,0]
        cal.update(scene_history_us=150000, rgb_max_window_us=2000,
                   rgb=dict(size=[640,480], K=[[300,0,320],[0,300,240],[0,0,1]],
                            D=[0]*5, base_from_rgb=rgb_pose))
        cal['timing']['uncertainty_us']['rgb'] = 5
        v,u = np.indices((240,320),np.float32)
        mono = cv2.remap(img,width/2+(u-160+31.5)*f/300,h/2+(v-120-36)*f/300,cv2.INTER_LINEAR)
        color = np.stack([mono,mono//2,mono//3],axis=-1).tobytes()
    poses = {'1':[(t,np.eye(4)) for t in range(0,end+1,5000)]}
    if moving:
        for t,pose in poses['1']:
            pose[0,3] = traverse(t-200000)
    y,x = np.indices((42,54))
    zones = np.zeros((42,54),dtype=[('mm','<u2'),('sigma','<u2'),('count','u1'),('status','u1')])
    zones['mm'] = np.rint(200*np.sqrt(1+((x-27)/32)**2+((y-21)/32)**2))
    zones['sigma'],zones['count'],zones['status'] = 1,1,5
    pages = [bytes([i])+np.full(384,2500,'<i2').tobytes() for i in (0,1)]
    ty,tx = np.indices((24,32))
    # Fixed scene with temperature increasing by 0.05 degrees C per mm
    # along base X. Each subpage samples the gradient from its own origin.
    def thermal_page(j):
        # At 16 Hz the 400 ms motion cycle repeats after 32 samples.
        offset = 50-abs(((j+1)*31.25+50)%200-100)
        values = np.rint(2500+5*((tx-16)*10+offset)).astype('<i2')
        return bytes([j%2])+values[(tx+ty)%2==j%2].tobytes()
    grid_errors = {'range':[]} if h4 else {'thermal':[],'range':[]}
    # Center the VGA hand view on the same optical axis. Its wider
    # vertical field has no texture outside the precision source crop.
    hand_image = np.zeros((480,640),np.uint8)
    if width==1280:
        hand_image[40:440] = img[::2,::2]
        hand_mask[:40] = hand_mask[440:] = True
    else:
        hand_image[:] = img
    views = {}
    # Independent triangular texture trajectory in native pixels. Use
    # nearest-pixel sampling for fractional positions at 60 and 120 Hz.
    cycle = 2*hand_hz//5
    offsets = [round(75-abs((j+cycle//4)%cycle-cycle//2)*300/cycle)
               for j in range(1,cycle+1)] if moving else [0]
    for shift in sorted(set(offsets)):
        # One pixel at 200 mm corresponds to 2/3 mm. No wraparound texture.
        view = np.roll(hand_image,-shift,axis=1)
        hidden = hand_mask.copy()
        if shift>0:
            hidden[:,-shift:] = True
        elif shift<0:
            hidden[:,:-shift] = True
        view[hidden] = 0
        views[shift] = view.tobytes(),hidden
    registration = []
    hand_times = set()
    support = []
    if geometry is not None:
        if not moving:
            raise ValueError('split-distance replay requires moving hand')
        eyes,views = geometry.configure(cal)
    masks = {}
    starts = []
    deadlines = []
    deliveries = []
    stages = {}
    delivered_ids = []
    deadline_ms = 50 if width==640 else 100
    stall_at = hz*seconds//2+1
    def expiry(left,right):
        # Only this synthetic producer knows the intended host exposure time.
        return deadlines[left.pair-1] + deadline_ms*1_000_000
    def trace(name,stage):
        stages.setdefault(name,{})[stage] = time.perf_counter_ns()
        if stall_ms and stage=='stereo' and name==f'42-1-{stall_at}':
            time.sleep(stall_ms/1000)
    elapsed = []
    complete = []
    used = set()
    coverage = []
    errors = []
    def chunks():
        events = sorted(((j+1)*1000000//rate,kind,j) for kind,rate in
                        [(HAND_IMAGE,hand_hz),(THERMAL,0 if h4 else 16),(RANGE_L9,15)]
                        for j in range(seconds*rate))
        index = 0
        overhead_seq = 0
        for i in range(hz*seconds):
            # Close each period at its end so every source event is delivered.
            t = (i+1)*1000000//hz
            now = t+200000
            masks[f'42-1-{i+1}'] = mask
            wire = []
            while index<len(events) and events[index][0]<=t:
                us,kind,j = events[index]
                index+=1
                if kind==HAND_IMAGE:
                    shift = offsets[j%len(offsets)]
                    payload,masks[f'hand-43-7-{index}'] = views[shift]
                elif kind==THERMAL:
                    payload = thermal_page(j) if moving else pages[j%2]
                else:
                    payload = zones.tobytes()
                exposure = 50 if kind==HAND_IMAGE else 1000
                if geometry is not None and kind==RANGE_L9:
                    exposure = 4000
                wire.append(encode(Record(kind,3,43,7,index,0,us+205000,exposure,hand['revision'],payload)))
            if oh4 and (i+1) % (hz//15) == 0:
                overhead_seq += 1
                wire.append(encode(Record(OH4_RGB,3,42,1,overhead_seq,0,now,50,3,color)))
            for eye in (1,2):
                overhead_seq += 1
                wire.append(encode(Record(eye,flags,42,1,overhead_seq,i+1,now,50,3,eyes[eye-1])))
            packet = b''.join(wire)
            if not deadlines:
                origin = time.perf_counter_ns()
            deadline = origin+i*1000000000//hz
            deadlines.append(deadline)
            wait = deadline-time.perf_counter_ns()
            if paced and wait>0:
                time.sleep(wait/1e9)
            starts.append(time.perf_counter_ns())
            yield packet
    def emit(name,out):
        delivered = time.perf_counter_ns()
        seq = int(name.split('-')[-1])
        if name!=f'42-1-{seq}' or seq <= (delivered_ids[-1] if delivered_ids else 0):
            raise AssertionError('sequence mismatch')
        delivered_ids.append(seq)
        deliveries.append(delivered)
        if matcher is not None and out['matcher'] != matcher:
            raise AssertionError('unexpected matcher')
        if oh4 and seq % (hz//15) == 0:
            color_support.append(len(out['scene_color_rows']))
            if not color_support[-1]:
                raise AssertionError('missing color associations')
        elapsed.append((delivered-starts[seq-1])/1e6)
        if 'hand_rejection' in out:
            raise AssertionError(out['hand_rejection'])
        if not drop_expired and seq!=len(elapsed):
            raise AssertionError('sequence mismatch')
        if geometry is not None:
            geometry.score(out)
        else:
            roi = out['base_mm'][3*h//10:7*h//10,3*width//10:7*width//10,2]
            valid = np.isfinite(roi)
            coverage.append(float(valid.mean()))
            if not valid.any():
                raise AssertionError('empty stereo depth')
            errors.append(float(np.percentile(abs(roi[valid]-200),95)))
        if 'hand_stereo_index' in out and out['hand_mono8'].shape!=(480,640):
            raise AssertionError('unexpected hand profile')
        if geometry is None and moving and 'hand_stereo_index' in out:
            y,x = np.mgrid[150:330:5,230:410:5]
            ids = out['hand_stereo_index'][y,x]
            visible = ids>=0
            support.append(float(visible.mean()))
            if support[-1]<.9:
                raise AssertionError('insufficient moving hand support')
            # Match the raw hand image to the known target, independently
            # of the pose series, calibration transforms and mapped time.
            pix = out['hand_mono8'][y,x]
            shifts = [s for s in views if np.array_equal(pix,hand_image[y,x+s])]
            if len(shifts)!=1:
                raise AssertionError('hand target not identifiable')
            expected = np.stack([(x+shifts[0]-320)*2/3,(y-240)*2/3,np.full_like(x,200)],axis=-1)
            xyz = out['base_mm'].reshape(-1,3)[ids[visible]]
            error = np.linalg.norm(xyz-expected[visible],axis=1)
            if not np.isfinite(error).all():
                raise AssertionError('invalid mapped world point')
            registration.append(float(np.percentile(error,95)))
            hand_times.add(out['hand_us'])
            if registration[-1]>2:
                raise AssertionError('moving hand registration outside 2 mm')
        if out['snapshot_complete']:
            if geometry is None and moving:
                for half in (() if h4 else (0,1)):
                    key = f'thermal_{half}_C'
                    temperature = out[key]
                    xyz = out[f'thermal_{half}_support_base_mm']
                    region = ((tx+ty)%2==half)&(abs(tx-16)<=4)&(abs(ty-12)<=4)
                    predicted = np.stack([(temperature-25)*20,(ty-12)*10,
                                          np.full_like(tx,200)],axis=-1)
                    grid_errors['thermal'].append(float(np.percentile(
                        np.linalg.norm(xyz[region]-predicted[region],axis=1),95)))
                xyz = out['range_support_base_mm']
                raw_us = json.loads(out['aux_sources_json'])['(3, 0)'][3]
                j = round((raw_us-205000)*15/1e6)
                dx = (0,100/3,100/3,0,-100/3,-100/3)[j%6]
                gy,gx = np.indices((42,54))
                region = (abs(gx-27)<=6)&(abs(gy-21)<=6)
                predicted = np.stack([(gx-27)*6.25+dx,(gy-21)*6.25,np.full_like(gx,200)],axis=-1)
                if not out['range_usable'][region].all():
                    raise AssertionError('missing range support in evaluation region')
                grid_errors['range'].append(float(np.percentile(
                    np.linalg.norm(xyz[region]-predicted[region],axis=1),95)))
                if any(not np.isfinite(v[-1]) or v[-1]>2 for v in grid_errors.values()):
                    raise AssertionError(f'moving grid registration outside 2 mm: {grid_errors}')
            src = json.loads(out['aux_sources_json'])
            keys = {tuple(v[:3]) for v in src.values()}
            if len(keys)!=(2 if h4 else 4) or keys & used or not json.loads(out['timing_json'])['timing_complete']:
                raise AssertionError('reused or unqualified auxiliary observation')
            used.update(keys)
            complete.append(seq)
    local_times = []
    resets = 0
    def observe(record):
        nonlocal resets
        if record is None:
            resets += 1
            return
        if geometry is None:
            expected = offsets[len(local_times)%len(offsets)]
            if record.payload != views[expected][0]:
                raise AssertionError('wrong local image at exposure')
        local_times.append(record.us)
    stats = reconstruct(chunks(),cal,poses,masks,emit,overlap=overlap,trace=trace,hand_frame=observe,
                        deadline_ns=expiry if drop_expired else None)
    finished = time.perf_counter_ns()
    if resets:
        raise AssertionError(dict(stats,local_resets=resets))
    if local_times != [205000+j*1000000//hand_hz for j in range(1,hand_hz*seconds+1)]:
        raise AssertionError('lost or repeated local hand frame')
    dropped = sum(stats.get(key,0) for key in ('expired_before_stereo',
                  'expired_before_registration','expired_at_delivery'))
    if len(elapsed)+dropped!=hz*seconds or stats['records']!=(2*hz+hand_hz+(15 if h4 else 31)+15*oh4)*seconds:
        raise AssertionError(stats)
    if drop_expired:
        delays = [(t-deadlines[i-1])/1e6 for i,t in zip(delivered_ids,deliveries)]
        duration = max(seconds,(finished-deadlines[0])/1e9)
        return dict(width=width, seconds=seconds, residual_mm_s=speed, paced=True,
                    overlap=overlap, requested_matcher=matcher, drop_expired=True,
                    offered=hz*seconds, pairs=len(deliveries), delivered_pairs_s=len(deliveries)/duration,
                    dropped=dropped, delivered_ids=delivered_ids, delivery_ms=delays,
                    latency_target_ms=deadline_ms, late_outputs=sum(d>deadline_ms for d in delays),
                    queued_ms_p95=float(np.percentile(delays,95)) if delays else None,
                    complete=len(complete), expected_complete=15*seconds, complete_ids=complete,
                    color_frames=len(color_support), local_images=len(local_times),
                    stall_ms=stall_ms, stall_pair=stall_at if stall_ms else None,
                    stall_injected=bool(stall_ms and 'stereo' in stages[f'42-1-{stall_at}']),
                    min_coverage=min(coverage,default=None),worst_roi_p95_mm=max(errors,default=None),
                    worst_hand_p95_mm=max(registration,default=None),
                    worst_grid_p95_mm={k:max(v,default=None) for k,v in grid_errors.items()},
                    stats=stats)
    if stats.get('superseded_hand_camera',0)!=max(0,hand_hz-hz)*seconds or stats['pending_aux']:
        raise AssertionError('unaccounted observations between stereo pairs')
    if h4 and speed in (5,500) and len(complete)!=15*seconds:
        raise AssertionError(f'H4 optical cadence failure: {len(complete)}')
    if not h4 and speed==500 and complete:
        raise AssertionError('thermal separation exceeds fast motion budget')
    if not h4 and geometry is None and speed==5 and len(complete)!=8*seconds:
        raise AssertionError('lost or reused slow snapshot')
    if geometry is None and moving and len(hand_times)!=min(hz,hand_hz)*seconds:
        raise AssertionError('missing distinct moving hand images')
    lag = 0
    delays = []
    for dt in elapsed:
        delays.append(lag+dt)
        lag = max(0,lag+dt-1000/hz)
    if paced:
        delays = [(out-due)/1e6 for out,due in zip(deliveries,deadlines)]
        lag = max(0, delays[-1]-1000/hz)
    windows = np.asarray(delays).reshape(seconds,hz)
    p95 = np.percentile(windows,95,axis=1)
    names = ('decode','stereo','mapping','previous_output_wait','registration_and_delivery')
    boundaries = np.array([[starts[i],*(stages[f'42-1-{i+1}'][s] for s in
                            ('decoded','stereo','mapped','joined')),deliveries[i]]
                           for i in range(len(starts))],np.int64)
    durations = np.diff(boundaries,axis=1)/1e6
    if np.any(durations<0) or not np.allclose(durations.sum(axis=1),elapsed):
        raise AssertionError('invalid stage ordering')
    breakdown = {k:dict(mean=float(np.mean(v)),p95=float(np.percentile(v,95)),peak=float(max(v)))
                 for k,v in zip(names,durations.T)}
    performance = dict(stall_ms=stall_ms,stall_pair=stall_at if stall_ms else None,
                delivery_ms=delays if stall_ms else None,
                sensor_profile=cal.get("sensor_profile","thermal"),hand_hz=hand_hz,width=width,seconds=seconds,residual_mm_s=speed,pairs=len(elapsed),
                wrist_mm_s=500 if moving else 0,
                paced=paced,overlap=overlap,peak_delay_ms=max(delays),
                latency_target_ms=deadline_ms,late_outputs=sum(d>deadline_ms for d in delays),
                p95_by_second_ms=p95.tolist(),
                outputs_over_one_period=sum(d>1000/hz for d in delays),
                final_input_late_ms=(starts[-1]-deadlines[-1])/1e6 if paced else None,
                input_late_p95_ms=float(np.percentile([(s-d)/1e6 for s,d in zip(starts,deadlines)],95)) if paced else None,
                threads=cv2.getNumThreads(),
                complete=len(complete),service_ms_mean=float(np.mean(elapsed)),
                service_ms_p95=float(np.percentile(elapsed,95)),queued_ms_p95=float(np.percentile(delays,95)),
                final_backlog_ms=lag,stages_ms=breakdown,stats=stats)
    if geometry is not None:
        report = geometry.report(len(complete),seconds,stats,breakdown)
        report.update(performance)
        report['geometry_passed'] = report['passed']
        report['latency_passed'] = (bool(report['queued_ms_p95']<=deadline_ms)
                                    if paced else None)
        if paced:
            report['passed'] = report['geometry_passed'] and report['latency_passed']
        return report
    return dict(performance,oh4=oh4,color_frames=len(color_support),
                min_color_points=min(color_support,default=None),requested_matcher=matcher,
                scored_hand_images=len(hand_times),
                scored_projections=len(registration),
                worst_grid_p95_mm={k:max(v,default=None) for k,v in grid_errors.items()},
                min_hand_support=min(support,default=None),worst_hand_p95_mm=max(registration,default=None),
                min_coverage=min(coverage),worst_roi_p95_mm=max(errors))


def host_info():
    model = Path('/proc/device-tree/model')
    name = model.read_bytes().rstrip(b'\0').decode() if model.is_file() else 'unknown'
    return dict(model=name, system=platform.system(), machine=platform.machine(),
                opencv=cv2.__version__, numpy=np.__version__, source='synthetic AVIS replay')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds',type=int,default=2)
    parser.add_argument('--require-pi5', action='store_true',
                        help='Refuse to benchmark without a Raspberry Pi 5 device tree')
    parser.add_argument('--reference-cloud', action='store_true',
                        help='Disable only native cloud packing for a paired timing comparison')
    parser.add_argument('--hand-hz',type=int,choices=(30,60,120),default=30)
    parser.add_argument('--h4',action='store_true')
    parser.add_argument('--oh4',action='store_true',help='Include OH4 RGB and scene registration with H4')
    parser.add_argument('--matcher',choices=('bm','sgbm'))
    parser.add_argument('--paced',action='store_true')
    parser.add_argument('--drop-expired', action='store_true',help='Measure overload recovery separately from throughput')
    parser.add_argument('--stall-ms',type=int,default=0,help='Pause after stereo on the middle pair')
    parser.add_argument('--overlap',action='store_true')
    parser.add_argument('--moving',action='store_true')
    parser.add_argument('--threads',type=int,help='OpenCV thread count for this benchmark process')
    args = parser.parse_args()
    host = host_info()
    if args.require_pi5 and not host['model'].startswith('Raspberry Pi 5 Model B '):
        parser.error(f'Raspberry Pi 5 Model B required, observed {host}')
    if args.reference_cloud and fusion._native is not None:
        fusion._native.pack_cloud = None
    host.update(native_projector=fusion._native is not None,
                native_cloud_enabled=getattr(fusion._native, 'pack_cloud', None) is not None)
    if args.seconds<1:
        parser.error('positive duration required')
    if args.threads is not None:
        if args.threads<1:
            parser.error('positive thread count required')
        cv2.setNumThreads(args.threads)
    for width in (640,1280):
        for speed in (500,5):
            result = benchmark(width,args.seconds,speed,paced=args.paced or args.overlap,
                                       overlap=args.overlap,moving=args.moving,hand_hz=args.hand_hz,h4=args.h4,
                                       oh4=args.oh4,matcher=args.matcher,drop_expired=args.drop_expired,
                                       stall_ms=args.stall_ms)
            result.update(host=host)
            if not args.drop_expired:
                result['delivered_pairs_s'] = result['pairs']/(
                    args.seconds+result['final_backlog_ms']/1000) if result['paced'] else None
            print(json.dumps(result,allow_nan=False),flush=True)
