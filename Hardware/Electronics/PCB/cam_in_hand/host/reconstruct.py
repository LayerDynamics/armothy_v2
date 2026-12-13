"""Offline, conservative AVIS reconstruction. No controller or actuator writes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from collections import Counter
import json
import math
import time
from pathlib import Path
import numpy as np
from fusion import Stereo, pose, transform, associate, qualification, register_hand, PoseSeries
from snapshot import h4_optical, H4
from vial_stereo import vial_stereo, check_vial_ranges
from snapshot import timing, evaluate, thermal_observation
from fusion import thermal_visibility, observation_pose
from fusion import range_observations, auxiliary, local_feedback, thermal_rays
from local_plane import axis_intersection
from parallax import AxisCheck
from scene_map import SceneMap, measured_cloud, range_faces
from markers import MarkerRig
from dataclasses import replace
from stream import Decoder, Pairs, RANGE_SHAPES, RANGE, THERMAL, VALID, MIDPOINT, PRECISION, HAND_IMAGE, LEFT, RIGHT

LIMITS = {100:2,150:2,200:2,300:4,500:10,750:25,1000:45}
from clock_fit import MAX_CLOCK_ERROR_US
from stream import DISCONNECT, STREAM_GAP, valid_id
from stream import OH4_RGB
from overhead_color import register_color, cloud_appearance
from work_surface import reciprocal_surface


def map_hand(record, left, hand):
    """Map a measured hand window into the overhead epoch for fusion only."""
    if (not record.epoch or not left.epoch or not record.device
            or record.device != hand['device'] or record.calibration != hand['revision']):
        raise ValueError('hand calibration mismatch')
    model = hand['clocks'][f'{record.epoch}/{left.epoch}']
    identity = (record.device,left.device,record.epoch,left.epoch)
    keys = ('hand_device','overhead_device','hand_epoch','overhead_epoch')
    if (not isinstance(model,dict) or record.device==left.device or
            any(not valid_id(model.get(k)) or model[k]!=v for k,v in zip(keys,identity))):
        raise ValueError('clock model does not identify this device and epoch pair')
    start, end = model['valid_us']
    scale = model['scale']
    error = model['uncertainty_us']
    anchor = model['overhead_start_us']
    if (not all(type(x) in (int,float) and math.isfinite(x)
                for x in (start,end,scale,error,anchor)) or scale <= 0 or not 0 <= error <= MAX_CLOCK_ERROR_US
            or record.exposure <= 0 or record.us-record.exposure/2 < start
            or record.us+record.exposure/2 > end):
        raise ValueError('outside calibrated clock interval')
    us = anchor + (record.us-start)*scale
    duration = record.exposure*scale
    if not (math.isfinite(us) and math.isfinite(duration) and us>duration/2 and duration>0):
        raise ValueError('invalid clock mapping')
    return replace(record,device=left.device,epoch=left.epoch,calibration=left.calibration,
                   us=us,exposure=duration), error


def screen_thermal(result, aux, report, cal, samples, reference):
    """Require direct ToF support before counting thermal coverage on the wrist."""
    cfg = cal.get('thermal', {})
    if 'vertical_clearance_mm' not in cfg:
        return
    for half in (0, 1):
        key = f'thermal_{half}'
        if key+'_C' not in result:
            continue
        support = result[key+'_support_base_mm']
        candidate = np.isfinite(result[key+'_C'])
        result[key+'_candidate'] = candidate
        visible = np.zeros_like(candidate)
        try:
            channels = report['channels']
            c, b = channels[key], channels['range']
            page, scan = aux[THERMAL,half], aux[RANGE,0]
            window = abs(page.us-scan.us) + sum(
                d['duration_us']/2+d['uncertainty_us'] for d in (c,b))
            timing_cal = cal['timing']
            if (b['usable'] and c['usable'] and
                    window*timing_cal['residual_mm_s'] <= timing_cal['budget_mm']*1e6):
                rays = thermal_rays(page,reference,samples,cfg,timing_cal,c)
                sensor = observation_pose(samples,scan,reference,cal['range'],b['uncertainty_us'])
                points = result['range_observed_base_mm'].copy()
                points[np.abs(result['range_residual_mm']) > cal['snapshot']['max_residual_mm']] = np.nan
                _,centers = associate(points,page,reference,samples,cfg,c['uncertainty_us'],spatial=True)
                visible = thermal_visibility(support,centers,rays,points,sensor,
                                             cal['range']['K'],cfg['vertical_clearance_mm'])
        except (KeyError,ValueError,TypeError,np.linalg.LinAlgError) as exc:
            result[key+'_visibility_error'] = str(exc)
        result[key+'_visible'] = visible
        result[key+'_C'][~visible] = np.nan
        support[~visible] = np.nan


def _finish(jobs,result,aux,timing_report,cal,consumed,hand,name,output,truth,roi,left,hand_mask,history,scene,samples,reference,deadline):
    metrics = Counter()
    xyz = result['left_mm']
    for key,us,job in jobs:
        if key == 'rgb':
            # Invalid RGB calibration must still fail reconstruction.
            registered = job.result()
            result.update(registered)
            metrics['registered_rgb' if registered else 'withheld_rgb'] += 1
            continue
        try:
            if key is None:
                result.update(job.result())
            else:
                channel = 'range' if key=='range_residual_mm' else key.removesuffix('_C')
                result[key],result[channel+'_support_base_mm']=job.result()
                result[key+'_us']=us
        except (ValueError,KeyError,TypeError) as exc:
            metrics['withheld_aux']+=1
            if key is None:
                result['hand_rejection']=str(exc)
    screen_thermal(result,aux,timing_report,cal,samples,reference)
    h4 = cal.get('sensor_profile') == H4
    if 'range_residual_mm' in result and 'surface_projection' in result:
        result.update(reciprocal_surface(
            result['base_mm'], result['scene_jaw_mask'], result['range_observed_base_mm'],
            result['range_origin_mm'], result['surface_projection'],
            result['range_residual_mm'], result['range_support_base_mm'],
            forward=(np.asarray(cal['base_from_left'])[:3,3], result['base_from_range'], cal['range'])))
    decision = evaluate(result, aux, timing_report, cal.get('snapshot'), consumed,
                        split=hand is not None, h4=h4)
    if h4:
        decision['sensor_profile'] = H4
    if (hand and ('axis_diagnostic' in hand or scene is not None) and 'base_from_hand_camera' in result
            and 'range_observed_base_mm' in result):
        # Each input was independently time-gated. Their mutual timing error
        # can be larger than either bound relative to the stereo midpoint.
        channels = timing_report['channels']
        a,b = channels['hand_camera'],channels['range']
        window = (abs(result['hand_us']-result['range_observed_us'])
                  +sum(c['uncertainty_us']+c['duration_us']/2 for c in (a,b)))
        tc = cal['timing']
        if window*tc['residual_mm_s']/1e6<=tc['budget_mm']:
            if scene is not None and 'range_disagreement' in result:
                result.update(local_feedback(result,hand['camera'],hand_mask))
            hit = axis_intersection(result['range_observed_base_mm'],result['base_from_hand_camera'],
                                    hand_mask,np.asarray(hand['camera']['K'])[:2,2],
                                    **hand['axis_diagnostic']) if 'axis_diagnostic' in hand else None
            if hit is not None:
                result.update({'diagnostic_axis_'+key:value for key,value in hit.items()})
                result['diagnostic_axis_window_us'] = window
    if result.get('marker_status','projection_only')!='projection_only':
        metrics['marker_veto'] += 1
        decision['complete'] = False
        decision['reasons'].append('marker_'+result['marker_status'])
    if hand and 'parallax' in hand and result.get('marker_status','projection_only')=='projection_only':
        reason = 'parallax_unavailable'
        if 'base_from_hand_camera' in result:
            channel = timing_report['channels']['hand_camera']
            limits = hand['parallax']
            tc = cal['timing']
            age = limits['max_age_us']
            if tc['residual_mm_s']>0:
                age = min(age,1e6*tc['budget_mm']/tc['residual_mm_s'])
            visual = history.observe(result['hand_mono8'],hand_mask,result['base_from_hand_camera'],
                                     result['hand_us'],hand['camera'],
                                     channel['duration_us']/2+channel['uncertainty_us'],
                                     max_age_us=age,min_baseline_mm=limits['min_baseline_mm'])
            if visual is not None:
                result.update({'parallax_'+k:v for k,v in visual.items()})
                if 'diagnostic_axis_base_mm' in result:
                    delta = float(np.linalg.norm(visual['base_mm']-result['diagnostic_axis_base_mm']))
                    result['axis_disagreement_mm'] = delta
                    reason = None if delta<=limits['max_disagreement_mm'] else 'parallax_disagreement'
        if reason:
            decision['complete'] = False
            decision['reasons'].append(reason)
        result['axis_corroborated'] = reason is None
    if scene is not None:
        if 'hand_us' in result:
            result['hand_jaw_mask'] = hand_mask.copy()
        veto = ('parallax_disagreement' in decision['reasons'] or
                result.get('marker_status','projection_only') != 'projection_only')
        if veto:
            result['hand_feedback_available'] = False
        elif cal.get('thermal',{}).get('ray_model') == 'rectified_pinhole':
            # Archive historical observations separately from snapshot tensors.
            # Repeated sequence IDs denote the same measurement, never new evidence.
            for half in (0,1):
                page = aux.get((THERMAL,half))
                if page is None:
                    continue
                try:
                    rays = thermal_rays(page,reference,samples,cal['thermal'],cal['timing'],
                                        timing_report['channels'][f'thermal_{half}'])
                except (KeyError,TypeError,ValueError):
                    metrics['thermal_ray_rejections'] += 1
                    continue
                source = json.loads(result['aux_sources_json'])[str((THERMAL,half))]
                rays['source'] = np.asarray(source,dtype=np.uint64)
                result.update({f'async_thermal_{half}_'+key:value for key,value in rays.items()})
        if result.get('hand_feedback_available'):
            # Only zone centres that survived wrist visibility and conflict checks.
            ids = result['hand_range_index']
            points = np.full_like(result['range_observed_base_mm'],np.nan)
            visible = ids[ids>=0]
            points.reshape(-1,3)[visible] = result['range_observed_base_mm'].reshape(-1,3)[visible]
            for half in (0,1):
                key = f'thermal_{half}'
                if key+'_C' not in result:
                    continue
                c = channels[key]
                record = aux[THERMAL,half]
                window = abs(record.us-result['range_observed_us']) + sum(
                    s['duration_us']/2+s['uncertainty_us'] for s in (b,c))
                if window*tc['residual_mm_s'] <= tc['budget_mm']*1e6:
                    _,result[key+'_tof_base_mm'] = associate(
                        points,record,reference,samples,cal['thermal'],c['uncertainty_us'],spatial=True)
                    if key+'_visible' in result:
                        result[key+'_tof_base_mm'][~result[key+'_visible']] = np.nan
        allowed = {'range_coverage','hand_camera_coverage','thermal_0_coverage','thermal_1_coverage'}
        result['policy_local_only'] = bool(not decision['complete'] and not veto and
                result.get('hand_feedback_available') and set(decision['reasons']) <= allowed and
                'range_usable' in result and (h4 or all(k in result for k in ('thermal_0_C','thermal_1_C'))))
        result.update(scene.update(result, (left.device,left.epoch,left.calibration),
                                   timing_report['channels'], cal['timing'], veto))
        result.update(measured_cloud(result))
        if h4 and 'rgb_nearest_stereo_index' in result:
            result.update(cloud_appearance(result, cal, timing_report['channels']))
        if h4 and not veto:
            result["scene_range_faces"] = range_faces(result)
            # Offline model fits remain separate from snapshot eligibility and measured depth.
            result.update(vial_stereo(result['overhead_mono8'], result['overhead_right_mono8'],
                                      result['scene_jaw_mask'], cal))
            if 'range_plane_used' in result and result.get('scene_range_new'):
                result.update(check_vial_ranges(result['scene_vial_centers_base_mm'],
                                                result['range_origin_mm'],
                                                result['range_observed_base_mm']))
        metrics['scene_updates'] += 1
    result['snapshot_complete'] = decision['complete']
    if hand is not None and 'direct_roi' in hand:
        x,y,w,h = hand['direct_roi']
        index = result.get('hand_stereo_index')
        supported = 0 if index is None else int(np.count_nonzero(index[y:y+h,x:x+w]>=0))
        covered = 10*supported >= 9*w*h
        result['hand_direct_roi'] = tuple(hand['direct_roi'])
        result['hand_direct_fraction'] = supported/(w*h)
        result['hand_direct_covered'] = covered
        if index is not None and not covered:
            metrics['sparse_hand_roi'] += 1
        if decision['complete']:
            metrics['covered_snapshots' if covered else 'sparse_snapshots'] += 1
    thermal = thermal_observation(result)
    if thermal is not None:
        decision['thermal_observation'] = thermal
    result['snapshot_json'] = json.dumps(decision)
    if deadline is not None:
        result['deadline_ns'] = deadline
        if time.perf_counter_ns() > deadline:
            metrics['expired_at_delivery'] += 1
            return metrics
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
    return metrics


def reconstruct(chunks, cal, poses, masks, output, truth=None, roi=None, *, overlap=False, trace=None, hand_frame=None,
                deadline_ns=None):
    """With overlap, one ordered worker delivers results while stereo advances.

    hand_frame receives raw calibrated-size wrist records in device time before
    stereo selection. None resets local temporal history on discontinuities.
    Keep this synchronous callback bounded. World registration still requires
    map_hand, pose and timing validation on the stereo path.

    Optional deadline_ns(left,right) returns an absolute host perf_counter_ns
    deadline from a trusted clock mapping. None returned by that callback
    withholds the pair. Consumers must recheck expiry if they queue outputs.
    Omitting the callback retains lossless offline replay semantics.
    """
    with ThreadPoolExecutor(max_workers=4) as pool, ThreadPoolExecutor(max_workers=1) as writer:
        return _replay(chunks,cal,poses,masks,output,truth,roi,pool,writer,overlap,trace,hand_frame,deadline_ns)


def _replay(chunks,cal,poses,masks,output,truth,roi,pool,writer,overlap,trace,hand_frame,deadline_ns):
    pending = None

    def forget_scene():
        nonlocal history
        history = AxisCheck()
        if scene is not None:
            scene.reset()

    def account(counts):
        metrics.update(counts)
        if counts['expired_at_delivery']:
            forget_scene()

    def drain():
        nonlocal pending
        if pending is not None:
            account(pending.result())
            pending = None

    decoder, pairs, stereo = Decoder(archive=True),Pairs(),Stereo(cal)
    # A live simulator can supply a bounded history once each pair has arrived.
    pose_window = poses if callable(poses) else None
    if pose_window is None:
        poses = {epoch:PoseSeries(samples) for epoch,samples in poses.items()}
    hand = cal.get('hand')
    h4 = h4_optical(cal)
    surface = cal.get('surface_model')
    if surface is not None and (surface != 'dominant-bench-v1' or not stereo.fixed or not h4
            or 'scene_history_us' not in cal or cal['range'].get('distance_model')!='rectified_radial_mm'):
        raise ValueError('expected fixed overhead and calibrated H4 for work surface trial')
    scene = None
    if 'scene_history_us' in cal:
        if not stereo.fixed or not hand or not cal.get('timing') or not cal.get('snapshot'):
            raise ValueError('scene requires fixed stereo, hand registration, timing and snapshot limits')
        scene = SceneMap(cal['scene_history_us'])
    markers = None
    if 'markers' in cal:
        if not stereo.fixed or 'timing' not in cal:
            raise ValueError('markers require fixed stereo with exposure timing')
        markers = MarkerRig(cal)
    if hand is not None and (not stereo.fixed or hand['device']==stereo.device
                             or not valid_id(hand['device']) or not valid_id(hand['revision'])):
        raise ValueError('expected a distinct calibrated hand and fixed stereo')
    if hand is not None and 'direct_roi' in hand:
        roi = hand['direct_roi']
        if (not isinstance(roi,(list,tuple)) or len(roi)!=4
                or any(type(v)!=int for v in roi)):
            raise ValueError('expected integer hand direct_roi [x,y,width,height]')
        x,y,w,h = roi
        cw,ch = hand['camera']['size']
        if min(x,y)<0 or min(w,h)<1 or x+w>cw or y+h>ch:
            raise ValueError('hand direct_roi outside calibrated image')
    aux_device = stereo.device if hand is None else hand['device']
    aux_revision = cal['revision'] if hand is None else hand['revision']
    raw_aux, metrics = {},Counter()
    pending_aux = set()
    color = None
    color_times = {}
    consumed, latest = {}, {}
    history = AxisCheck()
    if hand and 'parallax' in hand:
        if 'axis_diagnostic' not in hand or 'timing' not in cal:
            raise ValueError('parallax requires local axis geometry and timing')
        for key in ('max_disagreement_mm','min_baseline_mm','max_age_us'):
            value = hand['parallax'][key]
            if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                raise ValueError('invalid parallax limits')

    def reset_camera():
        if hand_frame is not None:
            hand_frame(None)

    def invalidate(boundary=None):
        reset_camera()
        nonlocal history, color
        color = None
        if scene is not None:
            drain()
            scene.reset()
        history = AxisCheck()
        # Unknown source means the merged archive itself may be damaged.
        # Clear pending images on both streams but preserve epoch history.
        pairs.accept(boundary)
        metrics['discarded_on_gap'] += len(pending_aux)
        pending_aux.clear()
        raw_aux.clear()

    for data in chunks:
        for r in decoder.feed(data, report_loss=True):
            if r is None:
                invalidate()
                continue
            if r.device not in (stereo.device,aux_device):
                metrics['unknown_device'] += 1
                invalidate()
                continue
            if r.kind == STREAM_GAP:
                invalidate(r)
                continue
            if h4 and r.kind == THERMAL and r.device == aux_device:
                raise ValueError('unexpected thermal stream from H4 wrist')
            is_aux = r.kind in RANGE_SHAPES or r.kind in (THERMAL,HAND_IMAGE)
            if (not r.epoch or (r.kind in (LEFT,RIGHT,OH4_RGB) and r.device!=stereo.device)
                    or (is_aux and (r.device!=aux_device or (r.kind==HAND_IMAGE and hand is None)))):
                metrics['wrong_source'] += 1
                invalidate()
                continue
            if r.kind==DISCONNECT:
                color = None
                reset_camera()
                drain()
                if scene is not None:
                    scene.reset()
                history = AxisCheck()
                pairs.accept(r)
                metrics['discarded_on_disconnect'] += len(pending_aux)
                pending_aux.clear()
                raw_aux.clear()
                consumed.clear()
                if r.device==aux_device:
                    latest.clear()
                continue
            state = pairs.state(r.device)
            previous, previous_seq = state.session,state.last
            lost = pairs.stats['lost_records']
            pair = pairs.accept(r)
            if state.session != (r.device,r.epoch) or (previous == state.session and previous_seq == state.last):
                continue
            if previous != state.session:
                if previous is not None:
                    color = None
                drain()
                if scene is not None:
                    scene.reset()
                history = AxisCheck()
                consumed.clear()
                if r.device == aux_device:
                    latest.clear()
                if previous is not None:
                    reset_camera()
                    metrics['discarded_on_restart'] += len(pending_aux)
                    pending_aux.clear()
                    raw_aux.clear()
            if lost != pairs.stats['lost_records']:
                color = None
                reset_camera()
                if scene is not None:
                    drain()
                    scene.reset()
                history = AxisCheck()
                metrics['discarded_on_gap'] += len(pending_aux)
                pending_aux.clear()
                raw_aux.clear()
            if r.kind == OH4_RGB:
                if color is not None:
                    metrics['superseded_rgb'] += 1
                color = None
                if (not stereo.fixed or 'rgb' not in cal or r.calibration != cal['revision']
                        or r.flags != VALID|MIDPOINT or not r.exposure
                        or r.us <= color_times.get(r.epoch,0)):
                    metrics['invalid_rgb'] += 1
                else:
                    color_times[r.epoch] = r.us
                    color = r
                continue
            if is_aux:
                if r.kind==THERMAL and r.payload[0] not in (0,1):
                    raw_aux.pop((THERMAL,0),None)
                    raw_aux.pop((THERMAL,1),None)
                    metrics['malformed_thermal']+=1
                    continue
                key = (THERMAL,r.payload[0]) if r.kind==THERMAL else (HAND_IMAGE if r.kind==HAND_IMAGE else RANGE,0)
                if key in pending_aux:
                    label = 'hand_camera' if r.kind==HAND_IMAGE else 'thermal' if r.kind==THERMAL else 'range'
                    metrics['superseded_'+label] += 1
                pending_aux.add(key)
                if r.kind == THERMAL:
                    other = (THERMAL,1-r.payload[0])
                    if latest.get(key,-1) >= latest.get(other,-1) or r.us <= latest.get(other,-1):
                        raw_aux.pop(other,None)
                if r.us <= latest.get(key, -1):
                    history = AxisCheck()
                    raw_aux.pop(key, None)
                    if r.kind == HAND_IMAGE:
                        reset_camera()
                    metrics['aux_clock_faults'] += 1
                    continue
                latest[key] = r.us
                if (r.flags & 3)==(VALID|MIDPOINT) and r.calibration==aux_revision:
                    raw_aux[key] = r
                    if r.kind == HAND_IMAGE and hand_frame is not None:
                        size = (1280,800) if r.flags & PRECISION else (640,480)
                        if (tuple(hand['camera']['size']) == size
                                and 0 < r.exposure < 2*r.us):
                            hand_frame(r)
                            metrics['local_hand_frames'] += 1
                        else:
                            reset_camera()
                            metrics['invalid_local_frame'] += 1
                else:
                    if r.kind == HAND_IMAGE:
                        reset_camera()
                    raw_aux.pop(key,None)
                continue
            if not pair or r.device != stereo.device:
                continue
            pending_aux.clear()
            left,right=pair
            rgb, color = color, None
            name=f'{left.device}-{left.epoch}-{left.pair}'
            if trace:
                trace(name,'decoded')
            deadline = None
            if deadline_ns is not None:
                deadline = deadline_ns(left,right)
                if type(deadline) is not int or deadline <= 0 or time.perf_counter_ns() > deadline:
                    drain()
                    forget_scene()
                    raw_aux.clear()
                    metrics['unmapped_deadline' if type(deadline) is not int or deadline <= 0
                            else 'expired_before_stereo'] += 1
                    continue
            try:
                if pose_window is not None:
                    samples = PoseSeries(pose_window(str(left.epoch)))
                else:
                    samples=poses.get(str(left.epoch),[]) if stereo.fixed else poses[str(left.epoch)]
                mask=masks[name]
                if mask.dtype!=bool or mask.shape!=stereo.size[::-1]:
                    raise ValueError('jaw mask must match rectified profile')
                reference = replace(left, us=(left.us+right.us)/2)
                base_from_left = stereo.mount_from_left
                if not stereo.fixed:
                    base_from_left = pose(samples,reference.us,cal['max_gap_us']) @ base_from_left
                xyz,confidence=stereo.reconstruct(pair,mask)
                if trace:
                    trace(name,'stereo')
            except (KeyError,ValueError) as exc:
                metrics['withheld']+=1
                print(json.dumps(dict(pair=name,reason=str(exc))))
                continue
            base=transform(xyz,base_from_left)
            result=dict(matcher=stereo.algorithm,left_mm=xyz,base_mm=base,confidence=confidence,reference_us=reference.us,
                        timestamps_us=[left.us,right.us],calibration=left.calibration)
            if 'rgb' in cal:
                result['rgb_required'] = True
            if scene is not None:
                result['scene_jaw_mask'] = mask.copy()
                result['scene_residual_mm_s'] = cal['timing']['residual_mm_s']
                result['scene_budget_mm'] = cal['timing']['budget_mm']
                result['scene_history_us'] = cal['scene_history_us']
                result['overhead_mono8'] = np.frombuffer(left.payload,np.uint8).reshape(mask.shape)
                result['overhead_right_mono8'] = np.frombuffer(right.payload,np.uint8).reshape(mask.shape)
                result['overhead_identity'] = np.array([left.device,left.epoch,left.pair],np.uint64)
            aux, provenance, uncertainty = {}, {}, {}
            for key, raw in raw_aux.items():
                channel = {RANGE:'range',THERMAL:'thermal',HAND_IMAGE:'hand_camera'}[key[0]]
                try:
                    mapped, error = (raw,0) if hand is None else map_hand(raw,left,hand)
                except (ValueError,KeyError,TypeError,OverflowError):
                    metrics['withheld_aux'] += 1
                    continue
                aux[key] = mapped
                provenance[str(key)] = [raw.device,raw.epoch,raw.seq,raw.us,raw.exposure,raw.calibration]
                uncertainty[channel] = max(error,uncertainty.get(channel,0))
            result['aux_sources_json'] = json.dumps(provenance)
            timing_report = None
            if 'timing' in cal:
                tc=cal['timing']
                errors = dict(tc['uncertainty_us'])
                for channel,error in uncertainty.items():
                    if errors.get(channel) is not None:
                        errors[channel] += error
                timing_report=timing(pair,aux.values(),errors,
                                     tc['residual_mm_s'],tc['budget_mm'],split=hand is not None,h4=h4)
                result['timing_json']=json.dumps(timing_report)
                if not all(timing_report['channels'][k]['usable'] for k in ('left','right')):
                    metrics['withheld']+=1
                    continue
                if markers is not None:
                    result.update(markers.compare(pair,samples,errors))
                    if result['marker_status']!='projection_only':
                        history = AxisCheck()
                        aux.clear()
                        raw_aux.clear()
            else:
                metrics['timing_unknown']+=1
            # Commit the preceding pair before consulting its freshness state.
            if trace:
                trace(name,'mapped')
            drain()
            if trace:
                trace(name,'joined')
            if deadline is not None and time.perf_counter_ns() > deadline:
                forget_scene()
                raw_aux.clear()
                metrics['expired_before_registration'] += 1
                continue
            jobs = []
            if rgb is not None and timing_report is not None:
                # The input generator may reuse its jaw mask on the next pair.
                # Share only this pair's snapshot with the projection worker.
                exclusion = result.get('scene_jaw_mask')
                if exclusion is None:
                    exclusion = mask.copy()
                jobs.append(('rgb',rgb.us,pool.submit(register_color,rgb,pair,cal,base,exclusion)))
            hand_mask = None
            for (kind,half),a in aux.items():
                channel='hand_camera' if kind==HAND_IMAGE else ('range' if kind==RANGE else f'thermal_{half}')
                if hand is not None and a.us<=consumed.get((kind,half),-1):
                    metrics['already_fused']+=1
                    continue
                if not timing_report or not timing_report['channels'][channel]['usable']:
                    metrics['withheld_aux']+=1
                    continue
                if kind==HAND_IMAGE:
                    raw = raw_aux[kind,half]
                    try:
                        hand_mask = masks[f'hand-{raw.device}-{raw.epoch}-{raw.seq}']
                        jobs.append((None,a.us,pool.submit(register_hand,base,a,reference,samples,
                                                          hand['camera'],hand_mask,errors[channel])))
                    except (ValueError,KeyError,TypeError) as exc:
                        metrics['withheld_aux']+=1
                        result['hand_rejection'] = str(exc)
                    continue
                sensor='range' if kind==RANGE else 'thermal'
                key='range_residual_mm' if kind==RANGE else f'thermal_{half}_C'
                try:
                    if scene is not None and kind==THERMAL:
                        result[channel+'_raw_C'] = auxiliary(a)[0]
                    if kind==RANGE and 'distance_model' in cal[sensor]:
                        result['range_observed_base_mm']=range_observations(
                            a,reference,samples,cal[sensor],errors[channel],cal['snapshot']['max_sigma_mm'])
                        result['range_observed_us']=a.us
                        if surface:
                            result['surface_projection'] = stereo.rectified_projection @ np.linalg.inv(base_from_left)[:3]
                            result['base_from_range'] = observation_pose(
                                samples,a,reference,cal[sensor],errors[channel])
                            result['range_origin_mm'] = result['base_from_range'][:3,3]
                    jobs.append((key,a.us,pool.submit(associate,base,a,reference,samples,
                                                     cal[sensor],errors[sensor],spatial=True)))
                except (ValueError,KeyError,TypeError,np.linalg.LinAlgError):
                    metrics['withheld_aux']+=1
            args = (jobs,result,aux,timing_report,cal,consumed,hand,name,output,truth,roi,left,hand_mask,history,scene,samples,reference,deadline)
            if overlap:
                pending = writer.submit(_finish,*args)
            else:
                account(_finish(*args))
    drain()
    return dict({**decoder.stats, **pairs.stats, **metrics},trailing=len(decoder.buf),
                unpaired=len(pairs.pending),pending_aux=len(pending_aux))


def main():
    p=argparse.ArgumentParser()
    for k in ['archive','calibration','poses','masks','out']:
        p.add_argument(k,type=Path)
    p.add_argument('--overlap',action='store_true')
    p.add_argument('--require-aux',action='store_true')
    p.add_argument('--policy-latest',action='store_true',help='Publish complete scene to out/policy-latest.npz')
    p.add_argument('--truth',type=int,choices=LIMITS)
    p.add_argument('--roi',type=Path)
    a=p.parse_args()
    if bool(a.truth)!=bool(a.roi):
        p.error('supply both --truth and --roi')
    roi=np.load(a.roi,allow_pickle=False) if a.roi else None
    cal=json.loads(a.calibration.read_text())
    if a.policy_latest and ('scene_history_us' not in cal or
            cal.get('range',{}).get('distance_model')!='rectified_radial_mm'):
        p.error('Policy output requires scene history and calibrated radial range')
    if roi is not None and (roi.dtype!=bool or roi.shape!=tuple(cal['size'][::-1])):
        p.error('invalid ROI')
    a.out.mkdir(exist_ok=False)
    def write(name,result):
        path = a.out/(name+'.npz')
        with path.open('xb') as f:
            np.savez(f,**result)
        if (a.policy_latest and (result['snapshot_complete'] or result['policy_local_only'])
                and result.get('hand_feedback_available') and 'scene_range_base_mm' in result):
            tmp = a.out/'.policy.tmp'
            tmp.hardlink_to(path)
            tmp.replace(a.out/'policy-latest.npz')
    with a.archive.open('rb') as f, np.load(a.masks,allow_pickle=False) as masks:
        stats=reconstruct(iter(lambda:f.read(65536),b''),cal,json.loads(a.poses.read_text()),
                          masks,write,a.truth,roi,overlap=a.overlap)
        print(json.dumps(stats))
        if ('direct_roi' in (cal.get('hand') or {}) and
                (not stats.get('covered_snapshots') or stats.get('sparse_hand_roi'))):
            raise SystemExit(1)
        if not stats.get('products') or (a.require_aux and stats.get('incomplete_aux')) or any(stats.get(k) for k in
            ('marker_veto','stream_gaps','missing_pairs','clock_faults','bad_header','bad_payload','lost_records','withheld','outside_limit','trailing',
             'unknown_device','wrong_source','unpaired','rejected','orphan','late','retired','replayed','discarded_bytes','malformed_thermal','aux_clock_faults','withheld_aux')):
            raise SystemExit(1)


if __name__=='__main__':
    main()
