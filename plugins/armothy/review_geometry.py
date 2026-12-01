"""Repeatable live geometry/toolkit client using only managed typed operations."""
import argparse
import asyncio
import json
import math
import os
from pathlib import Path
import time
import tomllib
import uuid

from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client
from jobs import TERMINAL
from policy import ROOT,LINEAGE,diagnostic_path,configure_environment


def in_occurrence_scope(path,roots):
    return roots is None or any(path==root or path.startswith(root+'+') for root in roots)


async def call(session,name,args,out):
    stem=args.get('operation_id',name+'-'+uuid.uuid4().hex[:8])
    request=out/(stem+'-request.json')
    request.write_text(json.dumps({'tool':name,'arguments':args},indent=2))
    response=await session.call_tool(name,args)
    for attempt in range(10):
        if not response.isError or 'Native update deferred until pending operations finish' not in str(response.content):break
        # A terminal job may still be releasing its native command handlers.
        # Retry the identical read/request ID, never submit another mutation ID.
        await asyncio.sleep(1)
        response=await session.call_tool(name,args)
    if response.isError:raise RuntimeError(str(response.content))
    data=response.structuredContent
    if data is None:data=json.loads(response.content[0].text)
    started=time.monotonic();last=None
    while 'operation_id' in args and data.get('status') not in TERMINAL:
        await asyncio.sleep(1)
        response=await session.call_tool('fusion_get_job',{'operation_id':args['operation_id']})
        if response.isError:raise RuntimeError(str(response.content))
        data=response.structuredContent
        summary=(data.get('status'),data.get('completed_samples'),data.get('phase'))
        if summary!=last:
            print(json.dumps({'operation':args['operation_id'],'status':summary,'elapsed_s':round(time.monotonic()-started)}),flush=True);last=summary
    (out/(stem+'-response.json')).write_text(response.model_dump_json(indent=2))
    if 'operation_id' in args and data.get('status') not in ('completed','applied_verified','exported_verified','saved_reopened'):
        raise RuntimeError('Native job failed: '+json.dumps(data))
    return data.get('result',data)


async def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('phase',choices=['inventory','compare-print-instances','repair-hardware','repair-reader','repair-home','repair-motor','carrier','interfaces','acceptance-views','capture','toolkit-register','toolkit-load','toolkit-qualify','motion','affected-check','interference','guide'])
    parser.add_argument('--apply-repair',action='store_true')
    parser.add_argument('--names',nargs='*')
    parser.add_argument('--scope',default='all',help='all, Base, Segment, or an exact occurrence path')
    parser.add_argument('--batch',type=int,default=0,help='Motion batch: 0=J1, 1=J2, 2=combined')
    args=parser.parse_args();configure_environment()
    out=diagnostic_path('live/'+time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
    cfg=tomllib.loads((ROOT/'.codex/config.toml').read_text())['mcp_servers']['fusion-reliable']
    async with stdio_client(StdioServerParameters(command=cfg['command'],args=cfg['args'],cwd=cfg['cwd'],env=dict(os.environ,**cfg.get('env',{})))) as (r,w):
        async with ClientSession(r,w) as session:
            await session.initialize()
            baseline=await call(session,'fusion_get_session',{},out)
            if baseline['lineage']!=LINEAGE:raise RuntimeError('Wrong active document')
            (out/'baseline.json').write_text(json.dumps(baseline,indent=2))
            print(json.dumps({'evidence':str(out),'phase':args.phase,'baseline':baseline}),flush=True)
            guard={'lineage':LINEAGE,'expected_state':baseline['state'],'operation_id':'review_'+uuid.uuid4().hex}
            if args.phase.startswith('toolkit-') or args.phase=='guide':
                action='export_guide' if args.phase=='guide' else args.phase.split('-')[1]
                result=await call(session,'fusion_manage_toolkit',dict(guard,action=action,names=args.names or []),out)
            else:
                occurrences=[];offset=0;joints=[];links=[]
                while True:
                    page=await call(session,'fusion_inspect_assembly',{'lineage':LINEAGE,'offset':offset,'limit':1000},out)
                    if page['state']!=baseline['state']:raise RuntimeError('Assembly changed during pagination')
                    occurrences.extend(page['occurrences']);joints=page['joint_entities'];links=page['motion_links']
                    if page['next_offset'] is None:break
                    offset=page['next_offset']
                inventory={'source':baseline,'occurrences':occurrences,'joints':joints,'motion_links':links}
                (out/'inventory.json').write_text(json.dumps(inventory,indent=2))
                scope_roots=None
                if args.phase=='affected-check':
                    suffixes=['320 j2_reader_frame:1','320 j2_home_saddle:1',
                        '02 Reinforced rotating shoulder platform - replaces fork:1',
                        '330 J1 rotor encoder_disk:1','320 j1_A_board:1','320 j1_B_board:1',
                        '320 j2_encoder_disk:1','320 j2_A_board:1','320 j2_B_board:1',
                        '320 j1_home_stand:1','320 j1_home_mount_screw_0:1','320 j1_home_mount_screw_1:1',
                        '320 j1_home_pcb_screw_0:1','320 j1_home_pcb_screw_1:1',
                        'stepper_standard:1','J1 existing motor D-shaft - rotates with pinion:1',
                        '08 Printable 20T GT2 driver - 5.1 mm shaft bore:1','320 j1_pinion_keeper:1',
                        '320 j1_home_switch:1','330 J1 rotor home_cam:1','320 j2_home_switch:1','320 j2_home_cam:1']
                    selections=[]
                    for suffix in suffixes:
                        matches=[o for o in occurrences if o['fullPathName'].split('+')[-1]==suffix]
                        if len(matches)!=1:raise RuntimeError('Affected interface selection is ambiguous: '+suffix)
                        selections.append(matches[0])
                    scope_roots=[o['fullPathName'] for o in selections]
                    scope={'entity_tokens':[o['entity_token'] for o in selections]}
                elif args.scope=='all':scope={'root_component':True}
                else:
                    candidates=[o for o in occurrences if o['fullPathName']==args.scope or o['fullPathName']==args.scope+':1']
                    if len(candidates)!=1:raise RuntimeError('Scope must resolve to one exact occurrence: '+args.scope)
                    scope={'entity_tokens':[candidates[0]['entity_token']]}
                    scope_roots=[candidates[0]['fullPathName']]
                guard['scope']=scope
                if args.phase=='compare-print-instances':
                    mapping=json.loads((ROOT/'CAD/fusion_print_map.json').read_text())
                    rows=[row for row in mapping.values() if row.get('equivalent_instances')]
                    paths={identity['occurrence'] for row in rows for identity in [row,*row['equivalent_instances']]}
                    selected=[o for o in occurrences if o['fullPathName'] in paths]
                    if len(selected)!=len(paths):raise ValueError('Shared-print occurrence missing')
                    compare_scope={'entity_tokens':[o['entity_token'] for o in selected]}
                    info=await call(session,'fusion_inspect_geometry',dict(guard,scope=compare_scope,limit=200),out)
                    def body(identity):
                        found=[b for b in info['bodies'] if b['occurrence']==identity['occurrence'] and b['name']==identity['body']]
                        if len(found)!=1:raise ValueError('Shared-print source body is ambiguous')
                        return {k:found[0][k] for k in ('entity_token','occurrence_token')}
                    pairs=[{'one':body(row),'two':body(other)} for row in rows for other in row['equivalent_instances']]
                    result=await call(session,'fusion_inspect_geometry',dict(guard,operation_id='review_'+uuid.uuid4().hex,
                        scope=compare_scope,limit=200,equivalence_pairs=pairs),out)
                elif args.phase=='repair-hardware':
                    mapping=json.loads((ROOT/'CAD/hardware_joint_map.json').read_text())
                    if mapping['lineage']!=LINEAGE:raise RuntimeError('Hardware recovery map has the wrong lineage')
                    changes=[]
                    for record in mapping['joints']:
                        candidates=[j for j in joints if j['name']==record['name'] and j['owner']==record['owner']]
                        if len(candidates)!=1:raise RuntimeError('Fixed-joint identity is ambiguous: '+record['name'])
                        joint=candidates[0]
                        if joint['occurrenceOne'] and joint['occurrenceTwo']:
                            if joint['occurrenceOne']!=record['one'] or joint['occurrenceTwo']!=record['two']:
                                raise RuntimeError('Fixed joint already has different valid endpoints: '+record['name'])
                            continue
                        def occurrence_token(path):
                            matches=[o for o in occurrences if o['fullPathName']==path]
                            if len(matches)!=1:raise RuntimeError('Missing unique fixed-joint endpoint: '+path)
                            return matches[0]['entity_token']
                        changes.append({'kind':'repair_fixed_joint','entity_token':joint['entity_token'],
                            'one_occurrence_token':occurrence_token(record['one']),'two_occurrence_token':occurrence_token(record['two'])})
                    result={'restored_fixed_joints':len(changes),'changes':await call(session,'fusion_apply_changes',dict(
                        lineage=LINEAGE,expected_state=baseline['state'],operation_id='review_'+uuid.uuid4().hex,changes=changes),out) if changes else []}
                elif args.phase in ('repair-home','repair-motor'):
                    suffix='320 j1_home_stand:1' if args.phase=='repair-home' else 'stepper_standard:1'
                    found=[o for o in occurrences if o['fullPathName'].split('+')[-1]==suffix]
                    if len(found)!=1:raise RuntimeError('Repair source is ambiguous: '+suffix)
                    info=await call(session,'fusion_inspect_geometry',dict(guard,scope={'entity_tokens':[found[0]['entity_token']]},limit=10),out)
                    if info['total_bodies']!=1:raise RuntimeError('Home stand must have one body')
                    body=info['bodies'][0]
                    result=await call(session,'fusion_apply_changes',dict(lineage=LINEAGE,expected_state=baseline['state'],
                        operation_id='review_'+uuid.uuid4().hex,changes=[{'kind':'repair_home_stand' if args.phase=='repair-home' else 'repair_motor_reference',
                        'entity_token':body['entity_token'],'occurrence_token':body['occurrence_token'],'dry_run':not args.apply_repair}]),out)
                elif args.phase in ('repair-reader','carrier'):
                    suffixes=['320 j2_reader_frame:1','330 J1 rotor encoder_disk:1',
                        '02 Reinforced rotating shoulder platform - replaces fork:1','320 j1_B_board:1']
                    found=[]
                    for suffix in suffixes:
                        rows=[o for o in occurrences if o['fullPathName'].split('+')[-1]==suffix]
                        if len(rows)!=1:raise RuntimeError('Carrier interface is ambiguous: '+suffix)
                        found.append(rows[0])
                    frame_scope={'entity_tokens':[found[0]['entity_token']]}
                    if args.phase=='carrier':
                        result=await call(session,'fusion_capture_views',dict(guard,scope={'entity_tokens':[o['entity_token'] for o in found]},
                            views=[{'name':'carrier-conflicts-back','orientation':'back'},
                                {'name':'carrier-conflicts-iso','orientation':'iso'},
                                {'name':'carrier-conflicts-top','orientation':'top'}],isolate=True),out)
                    else:
                        body_info=await call(session,'fusion_inspect_geometry',dict(guard,scope=frame_scope,limit=10),out)
                        if body_info['total_bodies']!=1:raise RuntimeError('Carrier must resolve to one native body')
                        body=body_info['bodies'][0]
                        changes=[{'kind':'repair_reader_carrier','entity_token':body['entity_token'],
                            'occurrence_token':body['occurrence_token'],'dry_run':not args.apply_repair}]
                        result={'changes':await call(session,'fusion_apply_changes',dict(
                            lineage=LINEAGE,expected_state=baseline['state'],operation_id='review_'+uuid.uuid4().hex,changes=changes),out)}
                elif args.phase=='acceptance-views':
                    def occurrence(suffix):
                        matches=[o for o in occurrences if o['fullPathName'].split('+')[-1]==suffix]
                        if len(matches)!=1:raise RuntimeError('Acceptance view scope is ambiguous: '+suffix)
                        return matches[0]
                    groups={
                        'J1-pinion-shaft':['08 Printable 20T GT2 driver - 5.1 mm shaft bore:1','stepper_standard:1','320 j1_pinion_keeper:1'],
                        'home-fasteners':['320 j1_home_stand:1','320 j1_home_switch:1','330 J1 rotor home_cam:1',
                            '320 j1_home_mount_screw_0:1','320 j1_home_mount_screw_1:1',
                            '320 j1_home_pcb_screw_0:1','320 j1_home_pcb_screw_1:1'],
                        'refined-carrier':['320 j2_reader_frame:1','320 j2_home_saddle:1',
                            '330 J1 rotor encoder_disk:1','02 Reinforced rotating shoulder platform - replaces fork:1'],
                        'shoulder-drive':['309 Custom 20T internal-ring pinion:1','306 Positive pinion retaining fork:1',
                            '303 Existing GT2 joined ring A - nominal tooth geometry:1','304 Existing GT2 joined ring B - nominal tooth geometry:1',
                            '300 J2 dual-track belt ring carrier:1','305 J2 front motor bridge:1'],
                        'drive-engagement':['309 Custom 20T internal-ring pinion:1',
                            '303 Existing GT2 joined ring A - nominal tooth geometry:1','304 Existing GT2 joined ring B - nominal tooth geometry:1'],
                        'pinion-retention':['309 Custom 20T internal-ring pinion:1','306 Positive pinion retaining fork:1',
                            '308 Existing motor shaft - relocated:1','310 Hardware keeper_m4x12_0:1','310 Hardware keeper_m4x12_1:1',
                            '310 Hardware keeper_m4_nut_0:1','310 Hardware keeper_m4_nut_1:1'],
                        'cable-passages':['200 Integral rotating hub and BOTH inner raceways:1',
                            '02 Reinforced rotating shoulder platform - replaces fork:1',
                            '01 Stationary deck - motor mount and bearing sleeve:1']}
                    result={'captures':{}}
                    if args.names:
                        if set(args.names)-set(groups):raise ValueError('Unknown acceptance view group')
                        groups={name:groups[name] for name in args.names}
                    for label,suffixes in groups.items():
                        scoped={'entity_tokens':[occurrence(s)['entity_token'] for s in suffixes]}
                        views=[{'name':label+'-front','orientation':'front'},
                               {'name':label+'-back','orientation':'back'},
                               {'name':label+'-iso','orientation':'iso'},
                               {'name':label+'-section','orientation':'right','section':{'axis':'x','offset_mm':0}}]
                        if label=='home-fasteners':views[-1]={'name':label+'-section','orientation':'front','section':{'axis':'y','offset_mm':-8}}
                        if label=='J1-pinion-shaft':views[-1]={'name':label+'-section','orientation':'front','section':{'axis':'y','offset_mm':0}}
                        result['captures'][label]=await call(session,'fusion_capture_views',dict(guard,
                            operation_id='review_'+uuid.uuid4().hex,scope=scoped,views=views,isolate=True,include_hidden=True),out)
                    if 'cable-passages' in groups or 'J1-pinion-shaft' in groups:
                        suffixes=['stepper_standard:1','08 Printable 20T GT2 driver - 5.1 mm shaft bore:1'] if 'J1-pinion-shaft' in groups else [
                            '02 Reinforced rotating shoulder platform - replaces fork:1','200 Integral rotating hub and BOTH inner raceways:1']
                        result['topology']=await call(session,'fusion_inspect_geometry',dict(guard,
                            operation_id='review_'+uuid.uuid4().hex,scope={'entity_tokens':[occurrence(s)['entity_token'] for s in suffixes]},
                            topology=True,include_hidden=True,limit=10),out)
                elif args.phase=='interfaces':
                    def occurrence(suffix):
                        found=[o for o in occurrences if o['fullPathName'].split('+')[-1]==suffix]
                        if len(found)!=1:raise RuntimeError('Interface selection is not unique: '+suffix)
                        return found[0]
                    def selector(suffix):return {'entity_token':occurrence(suffix)['entity_token']}
                    groups={
                        'J1-bearing':['330 J1 rotor journal_flange:1','03 Lower replaceable radial bushing:1','04 Upper replaceable radial bushing:1'],
                        'J1-transmission':['330 J1 rotor gear_120t:1','08 Printable 20T GT2 driver - 5.1 mm shaft bore:1','320 j1_pinion_keeper:1'],
                        'J1-optical':['330 J1 rotor encoder_disk:1','320 j1_A_board:1','320 j1_B_board:1'],
                        'J2-bearing':['200 Integral rotating hub and BOTH inner raceways:1','210 Outer half race rear right:1','210 Outer half race front right:1','240 Bearing end cap rear right:1','240 Bearing end cap front right:1'],
                        'J2-transmission':['309 Custom 20T internal-ring pinion:1','306 Positive pinion retaining fork:1','303 Existing GT2 joined ring A - nominal tooth geometry:1','304 Existing GT2 joined ring B - nominal tooth geometry:1'],
                        'J2-optical':['320 j2_encoder_disk:1','320 j2_reader_frame:1','320 j2_home_cam:1','320 j2_home_switch:1']}
                    result={'captures':{},'measurements':None,'topology':None}
                    for label,suffixes in groups.items():
                        group_scope={'entity_tokens':[occurrence(s)['entity_token'] for s in suffixes]}
                        views=[{'name':label+'-iso','orientation':'iso'},
                            {'name':label+'-section','orientation':'right','section':{'axis':'x','offset_mm':0}}]
                        result['captures'][label]=await call(session,'fusion_capture_views',dict(guard,
                            operation_id='review_'+uuid.uuid4().hex,scope=group_scope,views=views,isolate=False),out)
                    pairs=[('330 J1 rotor journal_flange:1','03 Lower replaceable radial bushing:1'),
                        ('330 J1 rotor journal_flange:1','04 Upper replaceable radial bushing:1'),
                        ('330 J1 rotor gear_120t:1','08 Printable 20T GT2 driver - 5.1 mm shaft bore:1'),
                        ('330 J1 rotor encoder_disk:1','320 j1_A_board:1'),('330 J1 rotor encoder_disk:1','320 j1_B_board:1'),
                        ('200 Integral rotating hub and BOTH inner raceways:1','210 Outer half race rear right:1'),
                        ('200 Integral rotating hub and BOTH inner raceways:1','210 Outer half race front right:1'),
                        ('309 Custom 20T internal-ring pinion:1','306 Positive pinion retaining fork:1'),
                        ('309 Custom 20T internal-ring pinion:1','303 Existing GT2 joined ring A - nominal tooth geometry:1'),
                        ('309 Custom 20T internal-ring pinion:1','304 Existing GT2 joined ring B - nominal tooth geometry:1'),
                        ('320 j2_encoder_disk:1','320 j2_reader_frame:1'),('320 j2_home_cam:1','320 j2_home_switch:1')]
                    measurements=[{'kind':'distance','one':selector(a),'two':selector(b)} for a,b in pairs]
                    result['measurements']=await call(session,'fusion_measure_geometry',dict(guard,
                        operation_id='review_'+uuid.uuid4().hex,measurements=measurements),out)
                    selected=[groups['J1-bearing'][0],groups['J2-bearing'][0],groups['J2-bearing'][1]]
                    result['topology']=await call(session,'fusion_inspect_geometry',dict(guard,
                        operation_id='review_'+uuid.uuid4().hex,scope={'entity_tokens':[occurrence(s)['entity_token'] for s in selected]},topology=True,limit=200),out)
                elif args.phase=='inventory':
                    result=await call(session,'fusion_inspect_geometry',dict(guard,limit=200),out)
                elif args.phase=='capture':
                    views=[{'name':'assembly-iso','orientation':'iso'},{'name':'front','orientation':'front'},
                        {'name':'rear','orientation':'back'},{'name':'top','orientation':'top'},
                        {'name':'bearing-section-y0','orientation':'front','section':{'axis':'y','offset_mm':0}},
                        {'name':'center-section-x0','orientation':'right','section':{'axis':'x','offset_mm':0}}]
                    result=await call(session,'fusion_capture_views',dict(guard,views=views,isolate=args.scope!='all'),out)
                elif args.phase=='interference':
                    result=await call(session,'fusion_check_interference',dict(guard,max_candidates=100000),out)
                else:
                    def selected(names):
                        if isinstance(names,str):names=(names,)
                        found=[j for j in joints if j['name'] in names]
                        if len(found)!=1:raise RuntimeError('Joint name is ambiguous in inspected inventory: '+str(names))
                        selector={'entity_token':found[0]['entity_token']}
                        if found[0].get('occurrence_token'):selector['occurrence_token']=found[0]['occurrence_token']
                        return selector
                    j1=selected(('J1 Base Yaw (6 to 1)','J1 base yaw'));j2=selected(('J2 Shoulder Pitch (16 to 1)','J2 shoulder pitch'))
                    def target(j,a):
                        row={'joint':j,'angle_deg':a}
                        if j is j2:row['datum']={'output_axis':'z','base_axis':'z'}
                        return row
                    if args.phase=='affected-check':
                        poses=[[target(j1,a),target(j2,b)] for a,b in [(0,-90),(0,0),(0,90),(1,0),(-1,0),(0,30)]]
                    elif args.batch==0:poses=[[target(j1,a),target(j2,0)] for a in range(-180,181)]
                    elif args.batch==1:poses=[[target(j1,0),target(j2,a)] for a in range(-90,91)]
                    elif args.batch==2:poses=[[target(j1,a),target(j2,b)] for a in range(-180,181,15) for b in range(-90,91,15)]
                    elif args.batch==3:poses=[[target(j1,a),target(j2,b)] for a,b in [(0,0),(1,0),(0,1),(0,0)]]
                    elif args.batch==4:poses=[[target(j1,0),target(j2,b)] for b in (0,60,80,90)]
                    elif args.batch==5:poses=[[target(j1,0),target(j2,b)] for b in (-90,0,90,30)]
                    else:raise ValueError('Batch must be 0, 1, 2, pilot 3, defect capture 4 or datum endpoints 5')
                    def occurrence_record(suffix):
                        matches=[o for o in occurrences if o['fullPathName'].split('+')[-1]==suffix]
                        if len(matches)!=1:raise RuntimeError('Motion clearance selection is ambiguous: '+suffix)
                        return matches[0]
                    def occurrence_selector(suffix):return {'entity_token':occurrence_record(suffix)['entity_token']}
                    def in_scope(suffix):return in_occurrence_scope(occurrence_record(suffix)['fullPathName'],scope_roots)
                    clearance_pairs=[
                        ('330 J1 rotor encoder_disk:1','320 j1_A_board:1'),
                        ('330 J1 rotor encoder_disk:1','320 j1_B_board:1'),
                        ('320 j2_encoder_disk:1','320 j2_reader_frame:1'),
                        ('320 j2_encoder_disk:1','320 j2_A_board:1'),
                        ('320 j2_encoder_disk:1','320 j2_B_board:1'),
                        ('309 Custom 20T internal-ring pinion:1','306 Positive pinion retaining fork:1'),
                        ('320 j2_reader_frame:1','02 Reinforced rotating shoulder platform - replaces fork:1')]
                    if any(o['fullPathName'].split('+')[-1]=='J1 existing motor D-shaft - rotates with pinion:1' for o in occurrences):
                        clearance_pairs.append(('J1 existing motor D-shaft - rotates with pinion:1','08 Printable 20T GT2 driver - 5.1 mm shaft bore:1'))
                    measurements=[{'kind':'distance','one':occurrence_selector(a),'two':occurrence_selector(b)}
                        for a,b in clearance_pairs if in_scope(a) and in_scope(b)]
                    contact_suffixes=['320 j1_home_switch:1','330 J1 rotor home_cam:1','320 j2_home_switch:1','320 j2_home_cam:1']
                    contact_indices=[i for i in range(2) if all(in_scope(s) for s in contact_suffixes[2*i:2*i+2])]
                    contact_geometry=await call(session,'fusion_inspect_geometry',dict(guard,
                        operation_id='review_'+uuid.uuid4().hex,scope={'entity_tokens':[
                            occurrence_selector(s)['entity_token'] for i in contact_indices for s in contact_suffixes[2*i:2*i+2]]},limit=10),out) if contact_indices else {'bodies':[]}
                    def contact_body(suffix):
                        matches=[b for b in contact_geometry['bodies'] if b['occurrence'].split('+')[-1]==suffix]
                        if len(matches)!=1:raise ValueError('Home contact body is ambiguous: '+suffix)
                        return {k:matches[0][k] for k in ('entity_token','occurrence_token')}
                    angle=math.radians(-40);co=math.cos(angle);si=math.sin(angle)
                    transforms=[[1,0,0,115,0,1,0,0,0,0,1,40,0,0,0,1],
                        [co,-si,0,58.8*co,0,0,-1,81.5,si,co,0,58.8*si,0,0,0,1]]
                    contacts=[]
                    for index in contact_indices:
                        switch=contact_body(contact_suffixes[2*index]);cam=contact_body(contact_suffixes[2*index+1])
                        contacts.append({'one':switch,'two':cam,
                            'reason':'Modeled Ender metal-leaf actuation within the exact source-defined leaf window; physical trip and overtravel remain unmeasured.',
                            'allowed_overlap_region':{'frame':switch,'minimum_mm':[-14.1,-4.1,2.9],
                                'maximum_mm':[-10.999,9.1,7.1],'local_transform_mm':transforms[index]}})
                    extra={}
                    if args.phase=='affected-check':
                        extra['captures']=[{'sample_index':1,'isolate':True,'views':[
                            {'name':'repaired-interfaces-iso','orientation':'iso'},
                            {'name':'repaired-interfaces-front','orientation':'front'},
                            {'name':'home-mount-section','orientation':'front','section':{'axis':'y','offset_mm':-8}}]}]
                    elif args.batch in (4,5):extra['captures']=[{'sample_index':i,'views':[
                        {'name':'J2-%d-iso'%b,'orientation':'iso'},
                        {'name':'J2-%d-front'%b,'orientation':'front'},
                        {'name':'J2-%d-section'%b,'orientation':'front','section':{'axis':'y','offset_mm':0}}]}
                        for i,b in enumerate((0,60,80,90) if args.batch==4 else (-90,0,90,30))]
                    if measurements:extra['measurements']=measurements
                    result=await call(session,'fusion_check_motion',dict(guard,poses=poses,interference=True,
                        intended_contacts=contacts,max_candidates=100000,**extra),out)
            (out/'result.json').write_text(json.dumps(result,indent=2))
            final=await call(session,'fusion_get_session',{},out)
            mutating=args.phase=='repair-hardware' or (args.phase in ('repair-reader','repair-home','repair-motor') and args.apply_repair)
            if not mutating:
                if final['state']!=baseline['state'] or final['modified']!=baseline['modified']:raise RuntimeError('Final native state differs')
            (out/'final.json').write_text(json.dumps(final,indent=2))
            print(json.dumps({'evidence':str(out),'phase':args.phase,'restored':not mutating,'source_changed':final['state']!=baseline['state'],
                'result_keys':list(result),'result_file':str(out/'result.json')}),flush=True)

if __name__=='__main__':asyncio.run(main())
