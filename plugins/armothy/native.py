"""Runs inside Fusion; its bootstrap must retain the script owning event handlers."""
import hashlib,json,os,re,threading,time,traceback,uuid
from pathlib import Path
import adsk.core,adsk.fusion
import math
import policy as _policy
if not hasattr(_policy,'diagnostic_path'):
    import importlib
    importlib.reload(_policy)
from jobs import Jobs,TERMINAL
from assembly import assembly_digest as digest
from policy import ROOT, runtime_path, within_repo, LINEAGE, configure_native_environment, diagnostic_path
configure_native_environment()
STATE=runtime_path('fusion-mcp')
ledger=Jobs(STATE/'jobs.sqlite3');BOOT=uuid.uuid4().hex;ledger.recover(BOOT)
handlers={};deferred={};diagnostic_runs={};EVENT='CodexFusionReliableDeferred'
app=adsk.core.Application.get()
_body_metrics=globals().get('_body_metrics',{})
_timeline_cache=[row for row in globals().get('_timeline_cache',[]) if len(row)==3]

def body_metrics(b):
    # Fusion's documented revisionId changes whenever a body changes. Retain
    # actual API objects and compare those, never token strings, as identity.
    revision=b.revisionId
    bucket=_body_metrics.setdefault(revision,[])
    for old,metrics in bucket:
        if old.isValid and old==b:
            return dict(metrics,name=b.name,attributes=attrs(b),appearance=appearance_ref(b))
    vol=optional(b,'volume') if b.isSolid else 0.0
    area=optional(b,'area')
    metrics={'volume':round(vol,8) if vol is not None else None,'area':round(area,8) if area is not None else None,'bounds':bounds(b),
             'faces':b.faces.count,'edges':b.edges.count,'solid':b.isSolid}
    bucket.append((b,metrics))
    return dict(metrics,name=b.name,attributes=attrs(b),appearance=appearance_ref(b))
def items(c):return [c.item(i) for i in range(c.count)]
def optional(o,k,default=None):
    try:return getattr(o,k)
    except Exception:return default
def attrs(o):
    a=optional(o,'attributes')
    return sorted([(x.groupName,x.name,x.value) for x in items(a)]) if a else []
def rounded(v):return [round(float(x),8) for x in v]
def bounds(o):
    b=optional(o,'boundingBox')
    return rounded(list(b.minPoint.asArray())+list(b.maxPoint.asArray())) if b else None
def token(o):return optional(o,'entityToken')
def appearance_ref(o):
    a=optional(o,'appearance')
    return {'id':a.id,'name':a.name} if a else None
def describe(o):
    r={'type':o.objectType,'name':optional(o,'name'),'entity_token':token(o),'valid':optional(o,'isValid'),'attributes':attrs(o)}
    for prop in ['fullPathName','isLightBulbOn','isVisible','isGrounded','isSolid','volume','area',
                 'isBodiesFolderLightBulbOn','isJointsFolderLightBulbOn','opacity','visibleOpacity']:
        v=optional(o,prop)
        if v is not None:r[prop]=v
    r['bounds_cm']=bounds(o)
    if o.objectType in ('adsk::fusion::Occurrence','adsk::fusion::BRepBody'):
        r['appearance']=appearance_ref(o)
    if o.objectType=='adsk::fusion::AsBuiltJoint':
        frame=optional(o,'transform')
        geometry=optional(o,'geometry')
        r['joint_transform_cm']=rounded(frame.asArray()) if frame else None
        direction=optional(geometry,'primaryAxisVector') if geometry else None
        r['joint_primary_axis']=rounded(direction.asArray()) if direction else None
        r['joint_motion']=joint_data(o)
        rotation=optional(optional(o,'jointMotion'),'rotationAxisVector')
        r['rotation_axis_vector']=rounded(rotation.asArray()) if rotation else None
    return r
def context(lineage=None):
    doc=app.activeDocument
    if not doc:raise ValueError('No active document')
    d=adsk.fusion.Design.cast(app.activeProduct)
    if not d:raise ValueError('The active product is not a Fusion Design; activate the intended design.')
    identity=doc.dataFile.id if doc.dataFile else None
    if lineage is not None and identity!=lineage:raise ValueError('WRONG_DOCUMENT: expected '+lineage+', active '+str(identity))
    return doc,d,identity
def entity(d,t=None,root=False):
    if root:
        if t is not None:raise ValueError('Choose root_component or entity_token, not both')
        return d.rootComponent
    found=d.findEntityByToken(t)
    if len(found)!=1:raise ValueError('ENTITY_NOT_UNIQUE: token resolved to '+str(len(found))+' entities; inspect and choose again.')
    if not found[0].isValid:raise ValueError('Entity is invalid')
    return found[0]
def joint_data(j):
    m=j.jointMotion
    r={'name':j.name,'kind':int(m.jointType),'occurrenceOne':optional(optional(j,'occurrenceOne'),'fullPathName'),'occurrenceTwo':optional(optional(j,'occurrenceTwo'),'fullPathName'),'suppressed':optional(j,'isSuppressed'),'health':optional(j,'healthState'),'error':optional(j,'errorOrWarningMessage')}
    for k in ['rotationValue','slideValue','pitch','rotationAxis','slideDirection']:
        v=optional(m,k)
        if isinstance(v,(int,float,bool,str)):r[k]=round(v,8) if isinstance(v,float) else v
    for k in ['rotationLimits','slideLimits']:
        lim=optional(m,k)
        if lim:r[k]={p:optional(lim,p) for p in ['isMinimumValueEnabled','minimumValue','isMaximumValueEnabled','maximumValue','isRestValueEnabled','restValue']}
    return r
def snapshot(d):
    started=time.monotonic()
    root=d.rootComponent
    occurrences=[]
    for o in items(root.allOccurrences):
        occurrences.append({'path':o.fullPathName,'component':o.component.name,'transform':rounded(o.transform2.asArray()),'grounded':o.isGrounded,'visible':o.isLightBulbOn,'attributes':attrs(o),'appearance':appearance_ref(o)})
    occurrence_seconds=time.monotonic()-started
    components=[];joints=[];links=[]
    for c in items(d.allComponents):
        bodies=[body_metrics(b) for b in items(c.bRepBodies)]
        components.append({'name':c.name,'attributes':attrs(c),'bodies':bodies,'sketches':c.sketches.count})
        for collection in ['joints','asBuiltJoints']:
            for j in items(getattr(c,collection)):joints.append(dict(joint_data(j),owner=c.name,collection=collection))
        for m in items(c.motionLinks):
            first=optional(m,'motionOne');second=optional(m,'motionTwo')
            links.append({'owner':c.name,'name':m.name,'jointOne':optional(optional(m,'jointOne'),'name'),
                'jointTwo':optional(optional(m,'jointTwo'),'name'),'motionOne':int(first) if first is not None else None,
                'motionTwo':int(second) if second is not None else None,
                'valueOne':optional(optional(m,'valueOne'),'expression'),'valueTwo':optional(optional(m,'valueTwo'),'expression'),
                'reversed':m.isReversed,'suppressed':m.isSuppressed})
    component_seconds=time.monotonic()-started-occurrence_seconds
    health=[];health_get_seconds=0;health_name_seconds=0;health_message_seconds=0
    timeline=optional(d,'timeline')
    cached=next((row for row in _timeline_cache if row[0].isValid and row[0]==d),None)
    count=timeline.count if timeline else 0
    # Component.revisionId changes on any modification (native API contract).
    # Cache API object handles only; health/name/messages are still read live.
    revisions=[(c,c.revisionId) for c in items(d.allComponents)]
    if cached and len(cached[1])==count and cached[2]==revisions:
        elements=cached[1]
    else:
        elements=[timeline.item(i) for i in range(count)]
        _timeline_cache[:]=[row for row in _timeline_cache if row[0].isValid and row[0]!=d]
        _timeline_cache.append((d,elements,revisions))
    for i,element in enumerate(elements):
        tick=time.monotonic();h=element.healthState
        health_get_seconds+=time.monotonic()-tick
        if h!=adsk.fusion.FeatureHealthStates.UnknownFeatureHealthState:
            tick=time.monotonic();name=element.name;health_name_seconds+=time.monotonic()-tick
            tick=time.monotonic()
            message=element.errorOrWarningMessage if h in (adsk.fusion.FeatureHealthStates.WarningFeatureHealthState,adsk.fusion.FeatureHealthStates.ErrorFeatureHealthState) else ''
            health_message_seconds+=time.monotonic()-tick
            health.append({'index':i,'name':name,'health':int(h),'message':message})
    health_seconds=time.monotonic()-started-occurrence_seconds-component_seconds
    parameters=[{'name':p.name,'expression':p.expression,'unit':p.unit} for p in items(d.allParameters)] if timeline else []
    profile={'total_s':time.monotonic()-started,'occurrences_s':occurrence_seconds,'components_joints_s':component_seconds,
        'timeline_health_s':health_seconds,'parameters_s':time.monotonic()-started-occurrence_seconds-component_seconds-health_seconds,
        'health_get_s':health_get_seconds,'health_name_s':health_name_seconds,'health_message_s':health_message_seconds}
    path=diagnostic_path('performance/latest-snapshot.json');path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(profile))
    return {'occurrences':occurrences,'components':components,'joints':joints,'motion_links':links,'parameters':parameters,'timeline_count':count,'timeline_marker':timeline.markerPosition if timeline else None,'feature_health':health}
def session():
    doc,d,identity=context();s=snapshot(d)
    return {'name':doc.name,'lineage':identity,'version':doc.dataFile.versionNumber if doc.dataFile else None,'modified':doc.isModified,'fusion_version':app.version,'active_command':app.userInterface.activeCommand,'state':digest(s),'occurrences':len(s['occurrences']),'components':len(s['components']),'joint_count':len(s['joints']),'motion_link_count':len(s['motion_links']),'root_entity_token':token(d.rootComponent),'fingerprint_scope':'assembly structure, pose, parameters, appearances, body bounds/volume/area/topology counts, attributes, feature health; not a full BRep equivalence proof'}
def guard(args):
    doc,d,identity=context(args['lineage'])
    if identity!=LINEAGE:raise ValueError('WRONG_DOCUMENT: only the canonical Armothy lineage may be edited')
    s=snapshot(d)
    if digest(s)!=args['expected_state']:raise ValueError('STALE_STATE: document changed since inspection; inspect again before editing.')
    return doc,d,s
def inspect(name,args):
    if name=='fusion_get_session':return session()
    if name=='fusion_list_open_documents':
        result=[]
        for doc in items(app.documents):
            data=doc.dataFile
            result.append({'name':doc.name,'lineage':data.id if data else None,
                           'version':data.versionNumber if data else None,
                           'modified':doc.isModified,'active':doc==app.activeDocument})
        return {'documents':result,'active_command':app.userInterface.activeCommand}
    doc,d,identity=context(args['lineage'])
    if name=='fusion_phase2_step':
        if identity!=LINEAGE:raise ValueError('WRONG_DOCUMENT: only canonical Armothy lineage may be accessed')
        import importlib.util
        from policy import ROOT
        script=ROOT/'CAD/UR_Coaxial/phase2_remediation.py'
        spec=importlib.util.spec_from_file_location('armothy_phase2_remediation',script)
        mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
        return mod.run_step(d, args['step'], args.get('params'))
    if name=='fusion_inspect_entity':return describe(entity(d,args.get('entity_token'),args.get('root_component',False)))
    s=snapshot(d);state=digest(s)
    if name=='fusion_verify_assembly':
        return {'state':state,'matches_expected':state==args['expected_state'] if 'expected_state'in args else None,'signature':s,'verification':'native state inspection only; no motion sweep, recompute, serviceability or print qualification'}
    occ=items(d.rootComponent.allOccurrences);offset=args.get('offset',0);limit=args.get('limit',50)
    joint_entities=[]
    for c in items(d.allComponents):
        owners=items(d.rootComponent.allOccurrencesByComponent(c)) if c!=d.rootComponent else []
        for collection in ('joints','asBuiltJoints'):
            for j in items(getattr(c,collection)):
                joint_entities.append(dict(joint_data(j),entity_token=token(j),owner=c.name,
                    occurrence_token=token(owners[0]) if len(owners)==1 else None))
    return {'state':state,'total':len(occ),'offset':offset,'next_offset':offset+limit if offset+limit<len(occ) else None,'occurrences':[describe(o) for o in occ[offset:offset+limit]],'joints':s['joints'],'joint_entities':joint_entities,'motion_links':s['motion_links'],'parameters':s['parameters']}
def style_armothy_current(d):
    """Style printed parts, installed hardware, and the modeled electronics."""
    mapping=json.loads((ROOT/'CAD/fusion_print_map.json').read_text())
    occurrences=items(d.rootComponent.allOccurrences)
    by_path={}
    for o in occurrences:
        path=o.fullPathName
        if path in by_path:raise ValueError('Duplicate occurrence path: '+path)
        by_path[path]=o
    print_paths=set()
    print_bodies=[]
    body_by_filename={}
    for filename,row in mapping.items():
        path=row['occurrence'];name=row['body']
        o=by_path.get(path)
        if not o:raise ValueError('Printable occurrence missing for '+filename+': '+path)
        bodies=[b for b in items(o.component.bRepBodies) if b.name==name]
        if len(bodies)!=1:raise ValueError('Printable body is not unique for '+filename+': '+path+' / '+name)
        print_paths.add(path)
        body_by_filename[filename]=bodies[0]
        if not any(old==bodies[0] for old in print_bodies):print_bodies.append(bodies[0])
    parents={path.rsplit('+',1)[0] for path in by_path if '+' in path}
    hardware=[]
    for path,o in by_path.items():
        if path in print_paths or path in parents:continue
        leaf=path.split('+')[-1]
        fastener=bool(re.search(r'(?i)(?:\bball\b|\bnut\b|\bscrew\b|\bshaft\b|\bwasher\b)',leaf))
        if (path.startswith('Base:1+Hardware:1+') or leaf.startswith('310 Hardware ')
                or (path.startswith('Segment:1+') and fastener)
                or (path.startswith('Electronics:1+') and 'Screw' in leaf)):
            hardware.append(o)
    if len(mapping)!=77 or len(print_bodies)<70 or len(hardware)<150:
        raise ValueError('Unexpected current appearance scope: '+str((len(mapping),len(print_bodies),len(hardware))))
    accent_stls={
        'upper_arm_shell_front.stl', 'upper_arm_shell_rear.stl',
        'J2_shoulder_bearing_end_cap_front_left.stl',
        'J2_shoulder_bearing_end_cap_front_right.stl',
        'J2_shoulder_bearing_end_cap_rear_left.stl',
        'J2_shoulder_bearing_end_cap_rear_right.stl',
    }
    if not accent_stls <= body_by_filename.keys():
        raise ValueError('A matte yellow accent is missing from the current print map')
    accent_bodies=[body_by_filename[name] for name in sorted(accent_stls)]
    if any(one==two for index,one in enumerate(accent_bodies) for two in accent_bodies[index+1:]):
        raise ValueError('A matte yellow accent shares a source body with another mapped part')
    definitions=(('Armothy black printed parts',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(36,38,41),0.76),
                 ('Armothy matte yellow accents',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(242,190,38),0.82),
                 ('Armothy polished stainless visual',adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface,(232,237,241),0.06),
                 ('Armothy blue PCB visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(28,78,146),0.63),
                 ('Armothy red driver PCB visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(151,27,34),0.64),
                 ('Armothy black electronics visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(27,29,32),0.56),
                 ('Armothy green terminal visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(48,126,75),0.62),
                 ('Armothy gold contact visual',adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface,(208,168,75),0.24))
    styles=[]
    for name,surface,rgb,roughness in definitions:
        found=[a for a in items(d.appearances) if a.name==name]
        if len(found)>1:raise ValueError('Duplicate design appearance: '+name)
        a=found[0] if found else d.appearances.add(name,surface)
        if not a:raise RuntimeError('Could not create design appearance: '+name)
        a.color=adsk.core.Color.create(*rgb,255)
        a.roughness=roughness
        color_readback=a.color.getColor()
        if not color_readback[0] or tuple(color_readback[1:4])!=rgb or abs(a.roughness-roughness)>1e-6:
            raise RuntimeError('Appearance settings readback failed for '+name)
        styles.append(a)
    black,yellow,steel,pcb_blue,pcb_red,electronics_black,terminal_green,gold=styles
    for b in print_bodies:
        b.appearance=black
    for b in accent_bodies:
        b.appearance=yellow
    for o in hardware:
        o.appearance=steel
    by_component={c.name:c for c in items(d.allComponents)}
    def body_style(component_name,body_name,style):
        c=by_component.get(component_name)
        if not c:raise ValueError('Missing electronics component '+component_name)
        matches=[b for b in items(c.bRepBodies) if b.name==body_name]
        if len(matches)!=1:raise ValueError('Electronics body is not unique: '+component_name+'/'+body_name)
        matches[0].appearance=style
        return matches[0]
    electronic_bodies=[]
    buck_base='BASE,  LM2596 Buck Converter 4.0-40 to 1.3-37V'
    electronic_bodies.append((body_style(buck_base,'Body1',pcb_blue),pcb_blue))
    electronic_bodies.append((body_style('Board','Body1',pcb_red),pcb_red))
    for c in items(d.allComponents):
        name=c.name
        if 'LM2596 Buck Converter' in name and name!=buck_base:
            if name.startswith('DG301-5.0-02'):
                style=terminal_green
            elif name.startswith('Trimpot 3296W'):
                style=pcb_blue
            elif name.startswith('220 35V CAPACITOR') or name.startswith('3 DIGIT'):
                style=electronics_black
            else:continue
            for b in items(c.bRepBodies):
                b.appearance=style;electronic_bodies.append((b,style))
        elif name in ('282 ADXL345 upper board and M3 fixings',
                      '283 ADXL345 stationary board and M3 fixings'):
            if c.bRepBodies.count!=36:raise ValueError('ADXL345 body layout changed: '+name)
            for b in items(c.bRepBodies):
                index=int(b.name[4:])
                style=pcb_blue if index==2 else steel if index>=33 else gold if 4<=index<=32 else electronics_black
                b.appearance=style;electronic_bodies.append((b,style))
        elif name in ('284 ADXL345 upper upright header - nominal 2.54 mm',
                      '286 ADXL345 stationary upright header - nominal 2.54 mm'):
            if c.bRepBodies.count!=9:raise ValueError('ADXL345 header layout changed: '+name)
            for b in items(c.bRepBodies):
                style=electronics_black if b.name=='Body1' else gold
                b.appearance=style;electronic_bodies.append((b,style))
        elif name in ('320 j1_A_board','320 j1_B_board','320 j2_A_board','320 j2_B_board'):
            if c.bRepBodies.count!=67:raise ValueError('LM393 sensor body layout changed: '+name)
            for b in items(c.bRepBodies):
                index=int(b.name[4:])
                style=pcb_blue if index==62 else electronics_black if index in (61,63,64) else gold if index>=65 else steel
                b.appearance=style;electronic_bodies.append((b,style))
        elif (name.startswith('Bearing M') or re.search(r'(?i)(?:\bscrew\b|\bnut\b|\bwasher\b|\bshaft\b|^J2 M[345] x\d+)',name)):
            for b in items(c.bRepBodies):
                if b.appearance and b.appearance.name=='Plastic - Matte (Gray)':
                    b.appearance=steel;electronic_bodies.append((b,steel))
        elif name in ('303 Existing GT2 joined ring A - nominal tooth geometry',
                      '304 Existing GT2 joined ring B - nominal tooth geometry',
                      'stepper_standard','307 Existing 42-34 stator - relocated',
                      '320 j1_home_switch','320 j2_home_switch',
                      '285 ADXL345 upper plug withdrawal allowance - 20 mm',
                      '287 ADXL345 stationary plug withdrawal allowance - 20 mm'):
            for b in items(c.bRepBodies):
                if b.appearance and b.appearance.name=='Plastic - Matte (Gray)':
                    b.appearance=electronics_black;electronic_bodies.append((b,electronics_black))
    hidden_clearance=[]
    for name in ('285 ADXL345 upper plug withdrawal allowance - 20 mm',
                 '287 ADXL345 stationary plug withdrawal allowance - 20 mm'):
        path='Electronics:1+'+name+':1'
        o=by_path.get(path)
        if not o:raise ValueError('Missing presentation clearance occurrence '+path)
        o.isLightBulbOn=False
        if o.isLightBulbOn:raise RuntimeError('Clearance envelope remains visible: '+path)
        hidden_clearance.append(path)
    def assert_style(target,expected,label):
        actual=target.appearance
        if not actual or actual.name!=expected.name:
            raise RuntimeError('Appearance name readback failed for '+label)
        expected_color=expected.color.getColor()
        actual_color=actual.color.getColor()
        if (not expected_color[0] or not actual_color[0]
                or tuple(actual_color[1:4])!=tuple(expected_color[1:4])
                or abs(actual.roughness-expected.roughness)>1e-6):
            raise RuntimeError('Appearance color or finish readback failed for '+label)
    # Fusion can report the same asset ID for distinct design appearances.
    # Check each final assignment by name, color and roughness after all edits.
    for b in print_bodies:
        target=yellow if any(b==accent for accent in accent_bodies) else black
        assert_style(b,target,b.name)
    for o in hardware:
        assert_style(o,steel,o.fullPathName)
    for b,style in electronic_bodies:
        assert_style(b,style,b.name)
    remaining_grey=[(c.name,b.name) for c in items(d.allComponents) for b in items(c.bRepBodies)
                    if b.appearance and b.appearance.name=='Plastic - Matte (Gray)']
    if remaining_grey:raise RuntimeError('Unstyled original-grey bodies remain: '+str(remaining_grey))
    return {'kind':'style_armothy_current','print_map_entries':len(mapping),'unique_print_bodies':len(print_bodies),
            'hardware_occurrences':len(hardware),'matte_yellow_print_bodies':len(accent_bodies),
            'hidden_presentation_clearance_envelopes':hidden_clearance,
            'styled_electronic_and_other_bodies':len(electronic_bodies),
            'matte_yellow_stls':sorted(accent_stls),
            'styles':[{'name':a.name,'id':a.id,'rgb':list(definition[2]),'roughness':a.roughness}
                for a,definition in zip(styles,definitions)],
            'printed_body_names':[b.name for b in print_bodies],
            'hardware_paths':[o.fullPathName for o in hardware],
            'qualification':'visual appearance assignments only; physical materials and hardware alloys are not established'}

def style_armothy_v87(d):
    """Apply canonical Armothy appearance palette across all new/changed v86 components."""
    definitions=(
        ('Armothy black printed parts',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(36,38,41),0.76),
        ('Armothy matte yellow accents',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(242,190,38),0.82),
        ('Armothy polished stainless visual',adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface,(232,237,241),0.06),
        ('Armothy blue PCB visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(28,78,146),0.63),
        ('Armothy red driver PCB visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(151,27,34),0.64),
        ('Armothy black electronics visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(27,29,32),0.56),
        ('Armothy green terminal visual',adsk.core.AppearanceSurfaceTypes.OpaqueAppearanceSurface,(48,126,75),0.62),
        ('Armothy gold contact visual',adsk.core.AppearanceSurfaceTypes.MetallicAppearanceSurface,(208,168,75),0.24),
    )
    styles={}
    for name,surface,rgb,roughness in definitions:
        found=[a for a in items(d.appearances) if a.name==name]
        if len(found)>1:raise ValueError('Duplicate design appearance: '+name)
        a=found[0] if found else d.appearances.add(name,surface)
        if not a:raise RuntimeError('Could not create design appearance: '+name)
        a.color=adsk.core.Color.create(*rgb,255)
        a.roughness=roughness
        rb=a.color.getColor()
        if not rb[0] or tuple(rb[1:4])!=rgb or abs(a.roughness-roughness)>1e-6:
            raise RuntimeError('Appearance settings readback failed for '+name)
        styles[name]=a
    black=styles['Armothy black printed parts']
    yellow=styles['Armothy matte yellow accents']
    steel=styles['Armothy polished stainless visual']
    pcb_blue=styles['Armothy blue PCB visual']
    elec_black=styles['Armothy black electronics visual']
    gold=styles['Armothy gold contact visual']

    yellow_components={
        '250 Upper arm shell front',
        '250 Upper arm shell rear',
        'J2 608 left outer retainer',
        'J2 608 right outer retainer',
    }
    black_printed_components={
        'J2 608 left bearing cheek',
        'J2 608 right bearing cheek',
        'J2 16 to 1 moving hub core',
        'J2 intermediate shaft left half',
        'J2 intermediate shaft right half',
        'J2 20T motor involute spur',
        'J2 20 degree belt-end clamp',
        'J1 internal 96-slot encoder disk',
        'J1 H2010 reader stand A',
        'J1 H2010 removable saddle A',
        'J1 H2010 reader stand B',
        'J1 H2010 removable saddle B',
        '6x A4988 and LM2596 electronics carrier',
        '6x A4988 open airflow retainer',
        'J1 608-ZZ perimeter roller bracket 1',
        'J1 608-ZZ perimeter roller bracket 2',
        'J1 608-ZZ perimeter roller bracket 3',
        '320 j1_home_stand',
    }
    stainless_components={
        'J2 main 608 left inner',
        'J2 main 608 left outer',
        'J2 main 608 right inner',
        'J2 main 608 right outer',
        'J2 intermediate 608 left',
        'J2 intermediate 608 right',
        'J1 608-ZZ perimeter roller bearing 1',
        'J1 608-ZZ perimeter roller bearing 2',
        'J1 608-ZZ perimeter roller bearing 3',
        'J2 belt routing idler 1',
        'J2 belt routing idler 2',
        'J2 17HE15-1504S D shaft reference',
        'J2 M4 x25 arm seam 33.5 145',
        'J2 M4 x25 arm seam 33.5 173',
        'J2 M5 x25 maintenance pin REMOVED for motion',
    }

    applied=[]
    for c in items(d.allComponents):
        cname=c.name
        for b in items(c.bRepBodies):
            target=None
            if cname in yellow_components:
                target=yellow
            elif cname in black_printed_components:
                target=black
            elif cname in stainless_components:
                target=steel
            elif cname=='J2 17HE15-1504S motor hardware reference':
                target=steel if 'pilot' in b.name.lower() else elec_black
            elif cname in ('J2 internal H2010 A hardware reference','J2 internal H2010 B hardware reference'):
                low=b.name.lower()
                if 'pcb' in low:target=pcb_blue
                elif 'fork' in low:target=elec_black
                elif 'pin' in low or 'leg' in low:target=gold
                else:target=elec_black
            elif cname in ('J1 H2010 hardware reference A','J1 H2010 hardware reference B'):
                target=pcb_blue if b.name=='Body1' else elec_black
            if target is not None:
                b.appearance=target
                applied.append((cname,b,target))

    for cname,b,expected in applied:
        actual=b.appearance
        if not actual or actual.name!=expected.name:
            raise RuntimeError('Appearance readback failed for '+cname+'/'+b.name)
        ec=expected.color.getColor();ac=actual.color.getColor()
        if not ec[0] or not ac[0] or tuple(ac[1:4])!=tuple(ec[1:4]) or abs(actual.roughness-expected.roughness)>1e-6:
            raise RuntimeError('Appearance color/roughness readback failed for '+cname+'/'+b.name)

    remaining_grey=[(c.name,b.name) for c in items(d.allComponents) for b in items(c.bRepBodies)
                    if b.appearance and b.appearance.name=='Plastic - Matte (Gray)']
    if remaining_grey:
        raise RuntimeError('Unstyled Plastic - Matte (Gray) bodies remain: '+str(remaining_grey))

    counts={}
    for _,_,t in applied:
        counts[t.name]=counts.get(t.name,0)+1
    return {
        'kind':'style_armothy_v87',
        'styled_body_count':len(applied),
        'counts_by_appearance':counts,
        'remaining_matte_gray_count':0,
        'styles':[{'name':name,'rgb':list(rgb),'roughness':roughness} for name,_,rgb,roughness in definitions],
    }

def render_v87_views(d):
    """Capture 5 clean 1920x1440 native Fusion renders into Docs/renders_v87/."""
    import adsk, geometry
    viewport=app.activeViewport
    original_camera=geometry.copy_camera(viewport.camera)
    original_visual_style=viewport.visualStyle
    all_comps=items(d.allComponents)
    joint_vis=[(c,c.isJointsFolderLightBulbOn) for c in all_comps]
    origin_vis=[(c,c.isOriginFolderLightBulbOn) for c in all_comps]
    constr_vis=[(c,c.isConstructionFolderLightBulbOn) for c in all_comps]
    sketch_vis=[(c,c.isSketchFolderLightBulbOn) for c in all_comps]
    sec_vis=[(s,s.isLightBulbOn) for s in items(d.analyses.sectionAnalyses)]
    out_dir=ROOT/'Docs'/'renders_v87'
    out_dir.mkdir(parents=True,exist_ok=True)
    width,height=1920,1440
    aspect=width/height
    rendered=[]
    try:
        for s,vis in sec_vis:
            if vis:s.isLightBulbOn=False
        for c,vis in joint_vis:
            if vis:c.isJointsFolderLightBulbOn=False
        for c,vis in origin_vis:
            if vis:c.isOriginFolderLightBulbOn=False
        for c,vis in constr_vis:
            if vis:c.isConstructionFolderLightBulbOn=False
        for c,vis in sketch_vis:
            if vis:c.isSketchFolderLightBulbOn=False

        bodies=geometry.scoped_bodies(d,{'root_component':True},include_hidden=False)
        solids=[b for b in bodies if b.isSolid and b.isVisible]
        if not solids:raise ValueError('No visible solid bodies to render')
        boxes=[geometry.box_mm(b) for b in solids]
        lo=[min(b[i] for b in boxes)/10.0 for i in range(3)]
        hi=[max(b[i+3] for b in boxes)/10.0 for i in range(3)]
        center=[(lo[i]+hi[i])/2.0 for i in range(3)]
        corners=[(lo[0] if (m&1)==0 else hi[0], lo[1] if (m&2)==0 else hi[1], lo[2] if (m&4)==0 else hi[2]) for m in range(8)]
        diag=math.sqrt(sum((hi[i]-lo[i])**2 for i in range(3)))

        views=[
            ('01_overview_iso.png',(1.15,-1.25,0.68),(0,0,1),adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle,'ortho',1.14),
            ('02_profile_front.png',(0,-1,0),(0,0,1),adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle,'ortho',1.14),
            ('03_profile_right.png',(1,0,0),(0,0,1),adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle,'ortho',1.14),
            ('04_profile_left.png',(-1,0,0),(0,0,1),adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle,'ortho',1.14),
            ('05_marketing_hero_clean.png',(1.08,-1.35,0.58),(0,0,1),adsk.core.VisualStyles.ShadedVisualStyle,'perspective',1.12),
        ]

        for fname,dir_xyz,up_xyz,vstyle,proj,pad in views:
            viewport.visualStyle=vstyle
            direction=adsk.core.Vector3D.create(*dir_xyz);direction.normalize()
            up=adsk.core.Vector3D.create(*up_xyz)
            proj_vec=direction.copy();proj_vec.scaleBy(up.dotProduct(direction))
            up.subtract(proj_vec);up.normalize()
            right=up.crossProduct(direction);right.normalize()

            # Compute tight projected width & height of all 8 bbox corners
            u_vals=[sum((p[i]-center[i])*right.asArray()[i] for i in range(3)) for p in corners]
            v_vals=[sum((p[i]-center[i])*up.asArray()[i] for i in range(3)) for p in corners]
            proj_w=max(u_vals)-min(u_vals)
            proj_h=max(v_vals)-min(v_vals)
            view_h=max(proj_h,proj_w/aspect)*pad
            view_w=view_h*aspect

            camera=adsk.core.Camera.create()
            camera.target=adsk.core.Point3D.create(*center)
            camera.upVector=up
            camera.isSmoothTransition=False
            if proj=='ortho':
                camera.cameraType=adsk.core.CameraTypes.OrthographicCameraType
                eye_vec=direction.copy();eye_vec.scaleBy(max(diag,1.0)*2.5)
                eye=adsk.core.Point3D.create(*center);eye.translateBy(eye_vec)
                camera.eye=eye
                camera.setExtents(view_w,view_h)
                viewport.camera=camera
                adsk.doEvents();viewport.refresh()
                bound=viewport.camera
                bound.setExtents(view_w,view_h)
                bound.isSmoothTransition=False
                viewport.camera=bound
            else:
                camera.cameraType=adsk.core.CameraTypes.PerspectiveCameraType
                fov=math.radians(28.0)
                camera.perspectiveAngle=fov
                dist=(view_h/2.0)/math.tan(fov/2.0)+diag*0.42
                eye_vec=direction.copy();eye_vec.scaleBy(dist)
                eye=adsk.core.Point3D.create(*center);eye.translateBy(eye_vec)
                camera.eye=eye
                viewport.camera=camera
                adsk.doEvents();viewport.refresh()
                bound=viewport.camera
                bound.perspectiveAngle=fov
                bound.target=adsk.core.Point3D.create(*center)
                bound.eye=eye
                bound.upVector=up
                bound.isSmoothTransition=False
                viewport.camera=bound
            adsk.doEvents();viewport.refresh()
            dest=out_dir/fname
            if not viewport.saveAsImageFile(str(dest),width,height):
                raise RuntimeError('Native viewport saveAsImageFile failed for '+fname)
            rendered.append({'file':str(dest),'name':fname,'width':width,'height':height,'bytes':dest.stat().st_size,'projection':proj})
    finally:
        for s,vis in sec_vis:
            if s.isValid and s.isLightBulbOn!=vis:s.isLightBulbOn=vis
        for c,vis in joint_vis:
            if c.isValid and c.isJointsFolderLightBulbOn!=vis:c.isJointsFolderLightBulbOn=vis
        for c,vis in origin_vis:
            if c.isValid and c.isOriginFolderLightBulbOn!=vis:c.isOriginFolderLightBulbOn=vis
        for c,vis in constr_vis:
            if c.isValid and c.isConstructionFolderLightBulbOn!=vis:c.isConstructionFolderLightBulbOn=vis
        for c,vis in sketch_vis:
            if c.isValid and c.isSketchFolderLightBulbOn!=vis:c.isSketchFolderLightBulbOn=vis
        viewport.visualStyle=original_visual_style
        geometry.restore_camera(viewport,original_camera)
        adsk.doEvents();viewport.refresh()
    return {'kind':'render_v87_views','output_dir':str(out_dir),'rendered_count':len(rendered),'images':rendered}

def change(d,op):
    kind=op['kind']
    if kind=='style_armothy_v87':return style_armothy_v87(d)
    if kind=='render_v87_views':return render_v87_views(d)
    if kind=='build_six_driver_carrier':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location('armothy_six_driver_carrier',folder/'six_driver_carrier_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        return dict(kind=kind,**module.apply(d))
    if kind=='build_j1_perimeter_rollers':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location('armothy_j1_perimeter_rollers',folder/'j1_base_upgrades_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        return dict(kind=kind,**module.apply(d))
    if kind=='trim_j1_roller_bottom_clearance':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location('armothy_j1_perimeter_rollers_trim',folder/'j1_base_upgrades_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        return dict(kind=kind,**module.trim_bottom_clearance(d))
    if kind=='hide_legacy_floating_hardware':
        hidden=[]
        prefixes=('310 Hardware ', '301 Recessed belt-end connector', '302 Recessed belt-end connector', '330 J1 rotor encoder_disk')
        for occ in items(d.rootComponent.allOccurrences):
            leaf=occ.fullPathName.split('+')[-1]
            if any(leaf.startswith(p) for p in prefixes):
                if occ.isLightBulbOn:
                    occ.isLightBulbOn=False
                    hidden.append(occ.fullPathName)
        return {'kind':kind,'hidden_count':len(hidden),'hidden':hidden}
    if kind=='export_v86_stls':
        import struct, shutil
        from policy import ROOT
        out_dir = ROOT / 'Print' / 'STL_v86'
        out_dir.mkdir(parents=True, exist_ok=True)
        stl_dir = ROOT / 'Print' / 'STL'
        # Map exact component names -> canonical STL filenames in Print/STL
        direct_map = {
            '6x A4988 and LM2596 electronics carrier': 'electronics_buck_and_stepper_driver_carrier.stl',
            '6x A4988 open airflow retainer': 'electronics_board_retainer.stl',
            'J1 internal 96-slot encoder disk': 'J1_base_rotor_encoder_disk.stl',
            'J1 H2010 reader stand A': 'J1_base_encoder_reader_A_stand.stl',
            'J1 H2010 removable saddle A': 'J1_base_encoder_reader_A_saddle.stl',
            'J1 H2010 reader stand B': 'J1_base_encoder_reader_B_stand.stl',
            'J1 H2010 removable saddle B': 'J1_base_encoder_reader_B_saddle.stl',
            'J1 608-ZZ perimeter roller bracket 1': 'J1_base_608zz_perimeter_roller_bracket_x3.stl',
        }
        skip_words = ('hardware reference', '608-zz bearing', 'roller bearing', 'm4 ', 'm3 ', 'm5 ', 'nut', 'bolt', 'washer', 'screw', 'motor case', 'd-shaft', '608 bearing')
        exported = []
        seen_comp = set()
        for occ in items(d.rootComponent.allOccurrences):
            if not occ.isVisible:
                continue
            cname = occ.component.name
            if cname in seen_comp:
                continue
            low = cname.lower()
            is_mapped = cname in direct_map
            is_j2_new = cname.startswith('J2 ') and not any(w in low for w in skip_words)
            if not (is_mapped or is_j2_new):
                continue
            solids = [b for b in items(occ.bRepBodies) if b.isSolid and b.isVisible]
            if len(solids) != 1:
                continue
            seen_comp.add(cname)
            fname = direct_map.get(cname) or (re.sub(r'[^A-Za-z0-9]+', '_', cname).strip('_') + '.stl')
            dest = out_dir / fname
            opts = d.exportManager.createSTLExportOptions(solids[0], str(dest))
            opts.isBinaryFormat = True
            opts.unitType = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
            opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            if not d.exportManager.execute(opts):
                raise RuntimeError('STL export failed for ' + cname)
            raw = dest.read_bytes()
            tris = struct.unpack_from('<I', raw, 80)[0] if len(raw) >= 84 else 0
            if len(raw) != 84 + tris * 50 or tris == 0:
                raise RuntimeError('Invalid binary STL for ' + cname)
            # Also install into Print/STL/
            shutil.copy2(dest, stl_dir / fname)
            exported.append({'component': cname, 'file': fname, 'triangles': tris, 'bytes': len(raw)})
        links = [{'name': m.name, 'v1': optional(optional(m,'valueOne'),'expression'), 'v2': optional(optional(m,'valueTwo'),'expression'), 'suppressed': m.isSuppressed}
                 for c in items(d.allComponents) for m in items(c.motionLinks)]
        return {'kind': kind, 'exported_count': len(exported), 'exported': exported, 'motion_links': links}
    if kind=='verify_named_interference':
        from geometry import interference as native_interference
        names=set(op['target_names'])
        target_bodies=[];other_bodies=[]
        for occ in items(d.rootComponent.allOccurrences):
            if not occ.isVisible:continue
            is_target=occ.component.name in names
            for b in items(occ.bRepBodies):
                if not b.isSolid or not b.isVisible:continue
                if is_target:target_bodies.append(b)
                else:other_bodies.append(b)
        if not target_bodies:raise ValueError('No visible solid bodies matched target_names: '+repr(sorted(names)))
        def relevant(one,two):
            t1=any(one==b for b in target_bodies);t2=any(two==b for b in target_bodies)
            return (t1 and not t2) or (t2 and not t1)
        res=native_interference(d,target_bodies+other_bodies,
            {'scope':{'root_component':True},'max_candidates':10000,'intended_contacts':[]},
            changed=relevant)
        return {'kind':kind,'target_body_count':len(target_bodies),'other_body_count':len(other_bodies),'interference':res}
    if kind=='redesign_j1_inner_encoder_disk':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=82 or doc.isModified:
            raise ValueError('J1 inner encoder redesign requires clean canonical v82')
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location(
            'armothy_j1_inner_rim_disk',folder/'internal_encoder_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        base=entity(d,op['base_occurrence_token'])
        gear=entity(d,op['gear_occurrence_token'])
        disk=entity(d,op['disk_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (base,gear,disk)):
            raise ValueError('J1 inner encoder redesign requires resolved native occurrences')
        if base.fullPathName!='Base:1':
            raise ValueError('J1 inner encoder redesign requires Base:1')
        if gear.fullPathName!='Base:1+330 J1 rotor gear_120t:1':
            raise ValueError('J1 inner encoder redesign requires the exact 120T gear')
        if disk.fullPathName!='Base:1+J1 internal 96-slot encoder disk:1':
            raise ValueError('J1 inner encoder redesign requires the exact v82 disk')
        return dict(kind=kind,**module.replace_with_inner_rim_disk(d,base,gear,disk))
    if kind=='repair_j1_inner_encoder_annulus':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=82 or not doc.isModified:
            raise ValueError('J1 annulus repair requires the unsaved v82 redesign stage')
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location(
            'armothy_j1_inner_rim_disk_repair',folder/'internal_encoder_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        base=entity(d,op['base_occurrence_token'])
        gear=entity(d,op['gear_occurrence_token'])
        disk=entity(d,op['disk_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (base,gear,disk)):
            raise ValueError('J1 annulus repair requires resolved native occurrences')
        if (base.fullPathName!='Base:1' or
                gear.fullPathName!='Base:1+330 J1 rotor gear_120t:1' or
                disk.fullPathName!='Base:1+J1 internal 96-slot encoder disk:1'):
            raise ValueError('J1 annulus repair requires exact current v82 occurrences')
        return dict(kind=kind,**module.replace_with_inner_rim_disk(
            d,base,gear,disk,current_joint_name=
            'J1 encoder disk fixed to 120T rotor gear'))
    if kind=='redesign_j1_low_readers':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber<83 or doc.isModified:
            raise ValueError('J1 reader replacement requires a clean saved canonical v83-or-later document')
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location(
            'armothy_j1_low_reader_native',folder/'j1_reader_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        base=entity(d,op['base_occurrence_token'])
        deck=entity(d,op['deck_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (base,deck)):
            raise ValueError('J1 reader redesign requires resolved Base and deck occurrences')
        if base.fullPathName!='Base:1' or not deck.fullPathName.endswith(
                'Base - stationary deck:1'):
            raise ValueError('J1 reader redesign requires the inspected stationary deck')
        disks=[joint for joint in base.component.asBuiltJoints
               if joint.name=='J1 encoder disk fixed to 120T rotor gear']
        if len(disks)!=1:
            raise ValueError('J1 reader redesign requires the new gear-mounted encoder disk')
        return dict(kind=kind,**module.replace_readers(d,base,deck))
    if kind=='add_j1_internal_readers':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J1_Belt_Base'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j1_reader_native',folder/'j1_reader_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['base_occurrence_token'])
        deck=entity(d,op['deck_occurrence_token'])
        if any(x.objectType!='adsk::fusion::Occurrence' for x in (parent,deck)):
            raise ValueError('J1 reader creation requires resolved Base and stationary-deck occurrences')
        if parent.fullPathName!='Base:1':raise ValueError('J1 readers must be direct children of Base:1')
        if not deck.fullPathName.endswith('Base - stationary deck:1'):
            raise ValueError('J1 readers require the inspected stationary deck datum')
        return dict(kind=kind,**module.add_readers(d,parent,deck))
    if kind=='verify_j1_reader_clearance':
        from geometry import interference as native_interference
        parent=entity(d,op['base_occurrence_token'])
        if getattr(parent,'objectType','')!='adsk::fusion::Occurrence' or parent.fullPathName!='Base:1':
            raise ValueError('J1 reader clearance check requires the exact Base:1 occurrence')
        root=d.rootComponent
        suffixes={
            'J1 H2010 reader stand A:1','J1 H2010 removable saddle A:1','J1 H2010 hardware reference A:1',
            'J1 H2010 reader stand B:1','J1 H2010 removable saddle B:1','J1 H2010 hardware reference B:1',
            'J1 internal 96-slot encoder disk:1',
            '02 Reinforced rotating shoulder platform - replaces fork:1',
            '330 J1 rotor gear_120t:1',
            '01 Stationary deck - motor mount and bearing sleeve:1'}
        occurrences={}
        for occ in items(root.allOccurrences):
            for suffix in suffixes:
                if occ.fullPathName.endswith(suffix):
                    if suffix in occurrences:raise RuntimeError('Duplicate J1 clearance occurrence: '+suffix)
                    occurrences[suffix]=occ
        missing=sorted(suffixes-set(occurrences))
        if missing:raise ValueError('Missing native J1 clearance occurrences: '+repr(missing))
        reader_paths=[name for name in suffixes if name.startswith('J1 H2010')]
        reader_bodies=[];moving_bodies=[]
        for name in reader_paths:
            reader_bodies.extend(items(occurrences[name].bRepBodies))
        for name in ('J1 internal 96-slot encoder disk:1',
                     '02 Reinforced rotating shoulder platform - replaces fork:1',
                     '330 J1 rotor gear_120t:1',
                     '01 Stationary deck - motor mount and bearing sleeve:1'):
            moving_bodies.extend(items(occurrences[name].bRepBodies))
        if not reader_bodies or len(moving_bodies)!=4:
            raise RuntimeError('J1 reader or moving-part BRep set is incomplete')
        def relevant(one,two):
            one_reader=any(one==body for body in reader_bodies)
            two_reader=any(two==body for body in reader_bodies)
            one_moving=any(one==body for body in moving_bodies)
            two_moving=any(two==body for body in moving_bodies)
            return (one_reader and two_moving) or (two_reader and one_moving)
        result=native_interference(d,reader_bodies+moving_bodies,
            {'scope':{'root_component':True},'max_candidates':10000,'intended_contacts':[]},
            changed=relevant)
        return {'kind':kind,'reader_body_count':len(reader_bodies),
            'moving_body_count':len(moving_bodies),'interference':result,
            'scope':'new J1 reader BReps vs encoder disk, rotating platform, 120T gear and stationary deck at current pose',
            'J1_yaw_sweep_verified':False,'saved':False}
    if kind=='complete_j2_motor_mount':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        if 'redesign_layout' in sys.modules:importlib.reload(sys.modules['redesign_layout'])
        spec=importlib.util.spec_from_file_location('armothy_current_j2_motor_mount',folder/'motor_reference_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        housing=entity(d,op['housing_occurrence_token'])
        cheek=entity(d,op['right_cheek_occurrence_token'])
        if any(x.objectType!='adsk::fusion::Occurrence' for x in (parent,housing,cheek)):
            raise ValueError('J2 motor mount needs three resolved native occurrences')
        if not parent.fullPathName.endswith('Segment - shoulder and upper arm:1'):
            raise ValueError('J2 motor mount parent is not the integrated Segment')
        if not housing.fullPathName.endswith('230 Bearing housing right:1'):
            raise ValueError('J2 motor mount fixed datum differs from inspected housing')
        if not cheek.fullPathName.endswith('J2 608 right bearing cheek:1'):
            raise ValueError('J2 motor mount must modify the right 608 cheek')
        names={c.name for c in d.allComponents}
        if not {module.NAME,module.SHAFT_NAME}.issubset(names):
            raise ValueError('J2 motor case and D-shaft references are missing')
        if not module.mount_web_exists(cheek):
            return dict(kind=kind,**module.add_mount_web(d,parent,housing,cheek))
        if not module.mount_web_ring_exists(cheek):
            return dict(kind=kind,**module.add_mount_web_ring(d,cheek))
        return dict(kind=kind,**module.verify_mount_web(parent,housing,cheek))
    if kind=='set_j2_motion_ratio':
        root=d.rootComponent
        matches=[link for component in items(d.allComponents)
                 for link in items(component.motionLinks)
                 if link.name in ('J2 dual belt ring reduction 8 to 1',
                                  'J2 dual belt ring reduction 16 to 1')]
        if len(matches)!=1:raise ValueError('Expected one named J2 motion link; inspect before editing')
        old=matches[0]
        if old.jointOne.name!='J2 ring motor rotation' or old.jointTwo.name!='J2 shoulder pitch':
            raise ValueError('J2 motion-link endpoints differ from the verified assembly')
        input_turns=float(op['input_turns']);output_turns=float(op['output_turns'])
        if abs(input_turns/output_turns-16)>1e-9:raise ValueError('J2 ratio must remain 16:1')
        one=old.jointOne;two=old.jointTwo
        if old.name=='J2 dual belt ring reduction 16 to 1':
            link=old
        else:
            motion_one=old.motionOne;motion_two=old.motionTwo
            reversed_=old.isReversed;suppressed=old.isSuppressed
            if not old.deleteMe():raise RuntimeError('Could not replace existing J2 motion link')
            definition=root.motionLinks.createInput(one,two)
            definition.motionOne=motion_one;definition.motionTwo=motion_two
            definition.valueOne=adsk.core.ValueInput.createByString(str(input_turns)+' deg')
            definition.valueTwo=adsk.core.ValueInput.createByString(str(output_turns)+' deg')
            definition.isReversed=reversed_
            link=root.motionLinks.add(definition)
            if not link:raise RuntimeError('Fusion did not create the corrected J2 motion link')
            link.name='J2 dual belt ring reduction 16 to 1';link.isSuppressed=suppressed
        read_one=d.unitsManager.evaluateExpression(link.valueOne.expression,'rad')
        read_two=d.unitsManager.evaluateExpression(link.valueTwo.expression,'rad')
        # Fusion may return fresh proxy wrappers for the same native joints;
        # compare their native names and endpoint occurrence paths instead of
        # Python wrapper equality. The resolved links themselves were selected
        # by the exact canonical joint names above.
        same_one=(link.jointOne.name==one.name and
            link.jointOne.occurrenceOne.fullPathName==one.occurrenceOne.fullPathName and
            link.jointOne.occurrenceTwo.fullPathName==one.occurrenceTwo.fullPathName)
        same_two=(link.jointTwo.name==two.name and
            link.jointTwo.occurrenceOne.fullPathName==two.occurrenceOne.fullPathName and
            link.jointTwo.occurrenceTwo.fullPathName==two.occurrenceTwo.fullPathName)
        if not same_one or not same_two or abs(read_one-math.radians(input_turns))>1e-9 or abs(read_two-math.radians(output_turns))>1e-9:
            raise RuntimeError('Corrected J2 motion link failed native readback: '+repr({
                'same_one':same_one,'same_two':same_two,'value_one_rad':read_one,
                'expected_one_rad':math.radians(input_turns),'value_two_rad':read_two,
                'expected_two_rad':math.radians(output_turns)}))
        return {'kind':kind,'name':link.name,'jointOne':one.name,'jointTwo':two.name,
                'valueOne':link.valueOne.expression,'valueTwo':link.valueTwo.expression,
                'reversed':link.isReversed,'suppressed':link.isSuppressed}
    if kind=='style_armothy_current':return style_armothy_current(d)
    if kind=='thin_j2_encoder_disk':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=60 or doc.isModified:
            raise ValueError('J2 encoder disk relief requires clean canonical v60')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_encoder_disk',folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        hub=entity(d,op['hub_occurrence_token'])
        if hub.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 encoder disk requires a resolved native occurrence')
        return dict(kind=kind,**module.thin_encoder_disk(hub))
    if kind=='cut_j2_encoder_sector':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=61:
            raise ValueError('J2 encoder slots require the saved canonical v61 disk')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_encoder_sector',folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        hub=entity(d,op['hub_occurrence_token'])
        if hub.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 encoder slots require a resolved native occurrence')
        return dict(kind=kind,**module.cut_encoder_slots(hub,op['start_slot']))
    if kind=='cut_j2_belt_clamp_sector':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=64 or doc.isModified:
            raise ValueError('J2 belt clamp relief requires clean canonical v64')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_belt_clamp_sector',folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        hub=entity(d,op['hub_occurrence_token'])
        if hub.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 belt clamp relief requires a resolved native occurrence')
        return dict(kind=kind,**module.cut_belt_clamp_sector(hub))
    if kind=='relocate_j2_belt_clamp_sector':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=79 or doc.isModified:
            raise ValueError('J2 clamp relocation requires clean canonical v79')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_belt_clamp_relocation',folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        hub=entity(d,op['hub_occurrence_token'])
        if hub.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 clamp relocation requires a resolved hub occurrence')
        return dict(kind=kind,**module.relocate_belt_clamp_sector(d,hub,26.6))
    if kind=='add_j2_belt_end_clamp':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=79 or not doc.isModified:
            raise ValueError('J2 belt-end clamp requires the modified v79 relocation batch')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_belt_end_clamp',folder/'j2_clamp_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        hub=entity(d,op['hub_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (parent,hub)):
            raise ValueError('J2 belt-end clamp requires resolved Segment and hub occurrences')
        return dict(kind=kind,**module.add(d,parent,hub,26.6))
    if kind=='attach_j2_belt_end_clamp':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=79 or not doc.isModified:
            raise ValueError('J2 clamp attachment requires the modified v79 batch')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_belt_end_clamp_attach',folder/'j2_clamp_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        hub=entity(d,op['hub_occurrence_token'])
        clamp=entity(d,op['clamp_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (parent,hub,clamp)):
            raise ValueError('J2 clamp attachment requires resolved occurrences')
        return dict(kind=kind,**module.attach(parent,clamp,hub))
    if kind=='add_j2_hub_gt2_teeth':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=74 or doc.isModified:
            raise ValueError('J2 160T GT2 drum teeth require clean canonical v74')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_belt_native',folder/'j2_belt_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        hub=entity(d,op['hub_occurrence_token'])
        if hub.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 GT2 drum requires a resolved hub occurrence')
        return dict(kind=kind,**module.add_hub_drum_teeth(d,hub))
    if kind=='add_j2_intermediate_gt2_pinion':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=77 or doc.isModified:
            raise ValueError('J2 20T GT2 pinion requires clean canonical v77')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_belt_native',folder/'j2_belt_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        shaft=entity(d,op['shaft_occurrence_token'])
        if shaft.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 GT2 pinion requires a resolved shaft occurrence')
        return dict(kind=kind,**module.add_intermediate_gt2_pinion(d,shaft))
    if kind=='add_j2_belt_idlers':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=78 or doc.isModified:
            raise ValueError('J2 routing idlers require clean canonical v78')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_idler_native',folder/'j2_idler_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        cheek=entity(d,op['left_cheek_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (parent,cheek)):
            raise ValueError('J2 idlers require resolved Segment and cheek occurrences')
        return dict(kind=kind,**module.apply(parent,cheek))
    if kind=='repair_j2_belt_idler_washers':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=78 or not doc.isModified:
            raise ValueError('J2 washer repair requires the inspected dirty v78 idler batch')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_idler_washer_repair',folder/'j2_idler_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        occurrences=[entity(d,token) for token in op['idler_occurrence_tokens']]
        if any(item.objectType!='adsk::fusion::Occurrence' for item in occurrences):
            raise ValueError('J2 washer repair requires resolved idler occurrences')
        return dict(kind=kind,**module.repair_washer_centers(occurrences))
    if kind=='inspect_j2_belt_idler_washer_profiles':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=78 or not doc.isModified:
            raise ValueError('J2 washer profile inspection requires modified canonical v78')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_idler_profile_inspection',folder/'j2_idler_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        occurrences=[entity(d,token) for token in op['idler_occurrence_tokens']]
        if any(item.objectType!='adsk::fusion::Occurrence' for item in occurrences):
            raise ValueError('J2 washer inspection requires resolved idler occurrences')
        return dict(kind=kind,**module.inspect_washer_profiles(occurrences))
    if kind=='rollback_partial_j2_gt2_pinion':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=75 or not doc.isModified:
            raise ValueError('Partial J2 GT2 rollback requires the dirty v75 source')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location(
            'armothy_j2_belt_native',folder/'j2_belt_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        shaft=entity(d,op['shaft_occurrence_token'])
        if shaft.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 GT2 rollback requires a resolved shaft occurrence')
        return dict(kind=kind,**module.rollback_partial_intermediate_gt2_pinion(d,shaft))
    if kind=='restore_j1_dshaft_saved_appearance':
        import importlib.util
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=76 or doc.isModified:
            raise ValueError('J1 appearance restoration requires clean canonical v76')
        path=ROOT/'CAD/J1_Belt_Base'/'appearance_repair_native.py'
        spec=importlib.util.spec_from_file_location('armothy_j1_appearance_repair',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        occurrence=entity(d,op['occurrence_token'])
        if occurrence.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J1 appearance repair requires a resolved occurrence')
        return dict(kind=kind,**module.restore_j1_dshaft_appearance(d,occurrence))
    if kind=='stage_j1_internal_encoder_disk':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=68 or doc.isModified:
            raise ValueError('J1 internal disk requires clean canonical v68')
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location('armothy_j1_internal_disk',folder/'internal_encoder_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        base=entity(d,op['base_occurrence_token'])
        platform=entity(d,op['platform_occurrence_token'])
        old_disk=entity(d,op['old_disk_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (base,platform,old_disk)):
            raise ValueError('J1 disk placement requires three resolved occurrences')
        return dict(kind=kind,**module.stage(d,base,platform,old_disk))
    if kind=='remove_legacy_j1_external_disk':
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=69 or doc.isModified:
            raise ValueError('J1 external disk removal requires clean canonical v69')
        old=entity(d,op['disk_occurrence_token'])
        joint=entity(d,op['joint_token'])
        expected='Base:1+330 J1 rotor encoder_disk:1'
        if old.objectType!='adsk::fusion::Occurrence' or old.fullPathName!=expected:
            raise ValueError('Expected resolved external J1 encoder disk')
        if joint.objectType!='adsk::fusion::AsBuiltJoint' or joint.name!='Bolted J1 rotor j1_rotor_encoder_disk':
            raise ValueError('Expected resolved external J1 disk joint')
        if expected not in (joint.occurrenceOne.fullPathName,joint.occurrenceTwo.fullPathName):
            raise ValueError('External J1 disk joint misses selected occurrence')
        if not joint.deleteMe():raise RuntimeError('Could not remove external J1 disk joint')
        native=old.nativeObject or old
        if not native.deleteMe():raise RuntimeError('Could not remove external J1 disk')
        residue=[o for o in d.rootComponent.occurrences if o.fullPathName=='330 J1 rotor encoder_disk:1']
        if len(residue)>1:raise RuntimeError('Ambiguous root J1 disk residue')
        if residue and not residue[0].deleteMe():
            raise RuntimeError('Could not remove root J1 disk residue')
        return dict(kind=kind,removed='330 J1 rotor encoder_disk:1',saved=False)
    if kind=='add_j1_internal_disk_mounts':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=71:
            raise ValueError('J1 internal mounts require canonical v71')
        folder=ROOT/'CAD/J1_Belt_Base'
        helpers=ROOT/'CAD/J2_Shoulder'
        for path in (str(folder),str(helpers)):
            if path not in sys.path:sys.path.insert(0,path)
        spec=importlib.util.spec_from_file_location('armothy_j1_internal_disk_mounts',folder/'internal_encoder_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        disk=entity(d,op['disk_occurrence_token'])
        if disk.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J1 mounts require resolved disk occurrence')
        if not doc.isModified:
            return dict(kind=kind,**module.add_mounts(disk))
        if disk.component.bRepBodies.count==9:
            return dict(kind=kind,**module.repair_failed_mounts(disk))
        completed={feature.name for feature in disk.component.features.extrudeFeatures}
        if disk.component.bRepBodies.count!=1 or 'Eight J1 M3 captive nut seats AF5.8' not in completed:
            raise ValueError('J1 disk is not at the inspected mounted stage')
        bases=[item for item in d.rootComponent.occurrences
               if item.fullPathName=='Base:1']
        if len(bases)!=1:
            raise ValueError('Canonical Base occurrence is not unique')
        joints=[item for item in bases[0].component.asBuiltJoints
                if item.name=='J1 internal disk fixed to rotating platform']
        if len(joints)!=1:
            raise ValueError('J1 internal disk joint is not unique')
        endpoints=[joints[0].occurrenceOne,joints[0].occurrenceTwo]
        if disk.fullPathName not in [item.fullPathName for item in endpoints]:
            raise ValueError('J1 disk is not an endpoint of its platform joint')
        platforms=[item for item in endpoints
                   if item.fullPathName!='Base:1+J1 internal 96-slot encoder disk:1']
        if len(platforms)!=1 or platforms[0].fullPathName!='Base:1+Base - rotating shoulder platform:1':
            raise ValueError('J1 disk joint does not reach the inspected platform')
        expected=platforms[0].fullPathName+'+02 Reinforced rotating shoulder platform - replaces fork:1'
        parts=[item for item in d.rootComponent.allOccurrences
               if item.fullPathName==expected]
        if len(parts)!=1:
            raise ValueError('J1 platform body occurrence is not unique')
        pocket_name='J1 eight encoder pocket entrances opened to underside'
        pocket_features=[feature for feature in parts[0].component.features.extrudeFeatures
                         if feature.name.startswith(pocket_name)]
        if not pocket_features:
            return dict(kind=kind,**module.open_platform_pocket_entrances(parts[0]))
        if len(pocket_features)==2:
            module.remove_failed_duplicate_pocket_cut(parts[0])
        elif len(pocket_features)!=1:
            raise ValueError('J1 platform pocket feature count is unexpected')
        return dict(kind=kind,**module.cut_next_encoder_sector(disk))
    if kind=='remove_legacy_j1_reader_parts':
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=70:
            raise ValueError('J1 legacy reader removal requires canonical v70')
        board=op['board']
        suffixes={'stand','saddle','board','mount_screw_0','mount_nut_0',
                  'mount_screw_1','mount_nut_1','carriage_screw_0','carriage_nut_0',
                  'carriage_screw_1','carriage_nut_1','pcb_screw_0','pcb_nut_0',
                  'pcb_screw_1','pcb_nut_1'}
        targets=op['targets']
        selected={item['suffix'] for item in targets}
        if not 1<=len(targets)<=4 or len(selected)!=len(targets) or not selected<=suffixes:
            raise ValueError('J1 reader removal batch is invalid')
        resolved=[]
        for item in targets:
            expected='320 j1_'+board+'_'+item['suffix']
            occurrence=entity(d,item['occurrence_token'])
            joint=entity(d,item['joint_token'])
            if occurrence.objectType!='adsk::fusion::Occurrence' or not occurrence.fullPathName.endswith(expected+':1'):
                raise ValueError('J1 legacy reader occurrence does not match '+expected)
            if item['suffix'] in ('stand','saddle','board'):
                if not occurrence.fullPathName.startswith('Base:1+'):
                    raise ValueError('J1 legacy reader is outside Base')
            elif not occurrence.fullPathName.startswith('Base:1+Hardware:1+Base Fasteners:1+'):
                raise ValueError('J1 reader fastener is outside Base Fasteners')
            if joint.objectType!='adsk::fusion::AsBuiltJoint' or joint.name!='Installed '+expected:
                raise ValueError('J1 legacy reader joint does not match '+expected)
            if occurrence.fullPathName not in (joint.occurrenceOne.fullPathName,joint.occurrenceTwo.fullPathName):
                raise ValueError('J1 reader joint misses '+expected)
            resolved.append((occurrence,joint,expected))
        for _,joint,expected in resolved:
            if not joint.deleteMe():raise RuntimeError('Could not remove J1 joint '+expected)
        for occurrence,_,expected in resolved:
            native=occurrence.nativeObject or occurrence
            if not native.deleteMe():raise RuntimeError('Could not remove J1 part '+expected)
            residue=[candidate for candidate in d.rootComponent.occurrences
                     if candidate.fullPathName==expected+':1']
            if len(residue)>1:raise RuntimeError('Ambiguous root J1 reader residue '+expected)
            if residue and not residue[0].deleteMe():
                raise RuntimeError('Could not remove root J1 reader residue '+expected)
        return dict(kind=kind,board=board,removed=[item[2] for item in resolved],saved=False)
    if kind=='cut_j2_internal_board_pocket':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62:
            raise ValueError('J2 internal board pockets require canonical v62')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_board_pocket',folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        cheek=entity(d,op['right_cheek_token'])
        if cheek.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 internal pocket requires a resolved native occurrence')
        return dict(kind=kind,**module.cut_internal_encoder_board_pocket(cheek,op['board']))
    if kind=='remove_legacy_j2_reader_frame':
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62 or not doc.isModified:
            raise ValueError('J2 legacy frame removal requires inspected unsaved v62')
        frame=entity(d,op['frame_token'])
        joint=entity(d,op['joint_token'])
        if frame.objectType!='adsk::fusion::Occurrence' or not frame.fullPathName.endswith('320 j2_reader_frame:1'):
            raise ValueError('Expected resolved external J2 reader frame')
        if joint.objectType!='adsk::fusion::AsBuiltJoint' or joint.name!='Installed 320 j2_reader_frame':
            raise ValueError('Expected resolved legacy reader frame joint')
        if frame.fullPathName not in {joint.occurrenceOne.fullPathName,joint.occurrenceTwo.fullPathName}:
            raise ValueError('Legacy reader joint does not attach to selected frame')
        if not joint.deleteMe():raise RuntimeError('Could not remove external reader joint')
        if not frame.deleteMe():raise RuntimeError('Could not remove external reader frame')
        return dict(kind=kind,removed='320 j2_reader_frame:1',saved=False)
    if kind=='remove_legacy_j2_root_frame':
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62 or not doc.isModified:
            raise ValueError('Root J2 frame removal requires inspected unsaved v62')
        frame=entity(d,op['frame_token'])
        if frame.objectType!='adsk::fusion::Occurrence' or frame.fullPathName!='320 j2_reader_frame:1':
            raise ValueError('Expected exact root-level legacy J2 reader frame')
        if not any(candidate==frame for candidate in d.rootComponent.occurrences):
            raise ValueError('Selected legacy reader frame is not a root occurrence')
        if not frame.deleteMe():raise RuntimeError('Could not remove root-level reader frame')
        if any(candidate.name=='320 j2_reader_frame:1' for candidate in d.rootComponent.occurrences):
            raise RuntimeError('Root-level legacy reader frame remains after deletion')
        return dict(kind=kind,removed='root 320 j2_reader_frame:1',saved=False)
    if kind=='remove_legacy_j2_reader_board':
        doc,_,_=context(LINEAGE)
        board=op['board']
        if board!='B' or doc.dataFile.versionNumber!=67:
            raise ValueError('J2 B reader removal requires canonical v67')
        suffixes={
            'saddle','board','pcb_screw_0','pcb_nut_0','pcb_screw_1','pcb_nut_1',
            'frame_screw_0','frame_nut_0','frame_screw_1','frame_nut_1'}
        targets=op['targets']
        selected={item['suffix'] for item in targets}
        if not 1<=len(targets)<=4 or len(selected)!=len(targets) or not selected<=suffixes:
            raise ValueError('J2 old reader target batch is invalid')
        resolved=[]
        for item in targets:
            suffix=item['suffix']
            occurrence=entity(d,item['occurrence_token'])
            joint=entity(d,item['joint_token'])
            expected='320 j2_'+board+'_'+suffix
            if occurrence.objectType!='adsk::fusion::Occurrence' or not occurrence.fullPathName.endswith(expected+':1'):
                raise ValueError('J2 legacy reader occurrence does not match '+expected)
            if suffix in ('saddle','board'):
                if not occurrence.fullPathName.startswith('Segment:1+'):
                    raise ValueError('J2 legacy reader is outside Segment')
            elif not occurrence.fullPathName.startswith('Base:1+Hardware:1+Segment Fasteners:1+'):
                raise ValueError('J2 legacy reader fastener is outside Segment Fasteners')
            if joint.objectType!='adsk::fusion::AsBuiltJoint' or joint.name!='Installed '+expected:
                raise ValueError('J2 legacy reader joint does not match '+expected)
            if occurrence.fullPathName not in (joint.occurrenceOne.fullPathName,
                                               joint.occurrenceTwo.fullPathName):
                raise ValueError('J2 legacy reader joint misses '+expected)
            resolved.append((occurrence,joint,expected))
        for _,joint,expected in resolved:
            if not joint.deleteMe():raise RuntimeError('Could not remove joint '+expected)
        for occurrence,_,expected in resolved:
            native=occurrence.nativeObject or occurrence
            if not native.deleteMe():raise RuntimeError('Could not remove '+expected)
            root_matches=[candidate for candidate in d.rootComponent.occurrences
                          if candidate.fullPathName==expected+':1']
            if len(root_matches)>1:
                raise RuntimeError('Ambiguous root residue for '+expected)
            if root_matches and not root_matches[0].deleteMe():
                raise RuntimeError('Could not remove root residue for '+expected)
        return dict(kind=kind,board=board,removed=[item[2] for item in resolved],saved=False)
    if kind=='remove_legacy_j2_root_reader_parts':
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=67:
            raise ValueError('Root J2 reader cleanup requires canonical v67')
        roots=[]
        for token in op['part_tokens']:
            occurrence=entity(d,token)
            if occurrence.objectType!='adsk::fusion::Occurrence' or not occurrence.fullPathName.startswith('320 j2_B_') or '+' in occurrence.fullPathName:
                raise ValueError('Expected resolved root-level obsolete J2 B part')
            if not any(candidate==occurrence for candidate in d.rootComponent.occurrences):
                raise ValueError('J2 B part is not a root occurrence')
            roots.append(occurrence)
        if len({item.fullPathName for item in roots})!=len(roots):
            raise ValueError('Duplicate J2 B root part')
        names=[item.fullPathName for item in roots]
        for occurrence in roots:
            if not occurrence.deleteMe():raise RuntimeError('Could not remove J2 B root residue')
        if any(candidate.fullPathName in names for candidate in d.rootComponent.occurrences):
            raise RuntimeError('J2 B root residue survived deletion')
        return dict(kind=kind,removed=names,saved=False)
    if kind=='cut_j2_internal_board_mounts':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62 or not doc.isModified:
            raise ValueError('J2 internal board mounts require inspected unsaved v62')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_board_mounts',folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        cheek=entity(d,op['right_cheek_token'])
        if cheek.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 internal mounts require a resolved native occurrence')
        return dict(kind=kind,**module.cut_internal_encoder_mounts(cheek,op['board']))
    if kind=='cut_j2_internal_fork_clearance':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62 or not doc.isModified:
            raise ValueError('J2 fork clearance requires inspected unsaved v62')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_fork_clearance',folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        cheek=entity(d,op['right_cheek_token'])
        if cheek.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 fork clearance requires a resolved native occurrence')
        return dict(kind=kind,**module.cut_internal_encoder_fork_clearance(cheek,op['board']))
    if kind=='add_j2_internal_reader_reference':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62 or not doc.isModified:
            raise ValueError('J2 internal readers require inspected unsaved v62')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_reader_reference',folder/'encoder_board_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        cheek=entity(d,op['right_cheek_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (parent,cheek)):
            raise ValueError('J2 internal reader requires two native occurrences')
        return dict(kind=kind,**module.add_reference(d,parent,cheek,op['board']))
    if kind=='add_j2_downward_headers':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=62 or not doc.isModified:
            raise ValueError('J2 downward headers require inspected unsaved v62')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_downward_headers',folder/'encoder_board_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        reader=entity(d,op['reader_occurrence_token'])
        if reader.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 downward header requires a resolved native occurrence')
        return dict(kind=kind,**module.add_downward_headers(reader,op['board']))
    if kind=='stage_j2_motor_reference':
        import importlib,importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if (doc.dataFile.versionNumber not in (58,73,78)
                or (doc.dataFile.versionNumber==58 and doc.isModified)):
            raise ValueError('J2 motor reference staging requires canonical v58, v73, or v78')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        if 'redesign_layout' in sys.modules:
            importlib.reload(sys.modules['redesign_layout'])
        spec=importlib.util.spec_from_file_location('armothy_j2_motor_reference',
                                                   folder/'motor_reference_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        cheek=entity(d,op['right_cheek_token'])
        if any(item.objectType!='adsk::fusion::Occurrence'
               for item in (parent,cheek)):
            raise ValueError('J2 motor reference requires resolved parent and cheek occurrences')
        if doc.dataFile.versionNumber in (73,78):
            references=[item for item in parent.component.occurrences
                        if item.fullPathName.endswith('230 Bearing housing right:1')]
            if len(references)!=1:
                raise ValueError('J2 fixed housing datum is not unique under the resolved segment')
            reference=references[0]
            if module.mount_web_exists(cheek):
                if not module.mount_web_ring_exists(cheek):
                    return dict(kind=kind,**module.add_mount_web_ring(d,cheek))
                return dict(kind=kind,**module.verify_mount_web(parent,reference,cheek))
            return dict(kind=kind,**module.add_mount_web(d,parent,reference,cheek))
        reference=entity(d,op['reference_occurrence_token'])
        if reference.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 motor reference requires a resolved motor occurrence')
        return dict(kind=kind,**module.apply(d,parent,reference,cheek))
    if kind=='repair_j2_motor_pilot_bore':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=58 or not doc.isModified:
            raise ValueError('J2 motor pilot repair requires the unsaved canonical v58 stage')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_motor_pilot',
                                                   folder/'motor_reference_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        motor=entity(d,op['motor_occurrence_token'])
        shaft=entity(d,op['shaft_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (motor,shaft)):
            raise ValueError('J2 pilot repair requires resolved native occurrences')
        return dict(kind=kind,**module.repair_pilot_bore(d,motor,shaft))
    if kind=='stage_j2_20t_motor_spur':
        import importlib,importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=59 or doc.isModified:
            raise ValueError('J2 20T motor spur requires clean canonical v59')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        if 'redesign_layout' in sys.modules:
            importlib.reload(sys.modules['redesign_layout'])
        spec=importlib.util.spec_from_file_location('armothy_j2_20t_motor_spur',
                                                   folder/'motor_spur_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        motor_shaft=entity(d,op['motor_shaft_token'])
        intermediate=entity(d,op['intermediate_shaft_token'])
        if any(item.objectType!='adsk::fusion::Occurrence'
               for item in (parent,motor_shaft,intermediate)):
            raise ValueError('J2 motor spur requires three resolved occurrences')
        return dict(kind=kind,**module.apply(d,parent,motor_shaft,intermediate))
    if kind=='phase_j2_20t_motor_spur':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=59 or not doc.isModified:
            raise ValueError('J2 gear phase requires the inspected unsaved v59 gear')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_20t_phase',
                                                   folder/'motor_spur_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        gear=entity(d,op['gear_occurrence_token'])
        joint=entity(d,op['motor_joint_token'])
        if gear.objectType!='adsk::fusion::Occurrence' or joint.objectType!='adsk::fusion::AsBuiltJoint':
            raise ValueError('J2 gear phase requires resolved native gear and joint')
        return dict(kind=kind,**module.set_mesh_phase(d,gear,joint))
    if kind=='replace_j2_20t_clear_phase':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=59 or not doc.isModified:
            raise ValueError('20T phase replacement requires inspected unsaved v59')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_20t_clear_phase',
                                                   folder/'motor_spur_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        keys=('parent_occurrence_token','gear_occurrence_token','motor_shaft_token',
              'intermediate_shaft_token','rigid_joint_token')
        parent,gear,motor,intermediate,joint=[entity(d,op[key]) for key in keys]
        if any(item.objectType!='adsk::fusion::Occurrence'
               for item in (parent,gear,motor,intermediate)) or joint.objectType!='adsk::fusion::AsBuiltJoint':
            raise ValueError('20T phase replacement requires resolved native scope')
        return dict(kind=kind,**module.replace_for_clear_phase(
            d,parent,gear,motor,intermediate,joint))
    if kind=='stage_j2_608_cheeks':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_608_cheeks',folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if parent.objectType!='adsk::fusion::Occurrence' or reference.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 cheek staging requires two resolved native occurrences')
        return dict(kind=kind,**module.apply(d,parent,reference))
    if kind=='stage_j2_hub_core':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_hub_core',folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if parent.objectType!='adsk::fusion::Occurrence' or reference.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 hub staging requires two resolved native occurrences')
        return dict(kind=kind,**module.apply(d,parent,reference))
    if kind=='stage_j2_608_hardware':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_608_hardware',folder/'bearing_hardware_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if parent.objectType!='adsk::fusion::Occurrence' or reference.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 bearing hardware staging requires two resolved native occurrences')
        return dict(kind=kind,**module.apply(d,parent,reference))
    if kind=='repair_j2_intermediate_lips':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_intermediate_lip_repair',folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        left=entity(d,op['left_occurrence_token'])
        right=entity(d,op['right_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (parent,left,right,reference)):
            raise ValueError('J2 intermediate lip repair requires four resolved native occurrences')
        return dict(kind=kind,**module.repair_intermediate_lips(d,parent,left,right,reference))
    if kind=='replace_j2_cheeks_for_spur_clearance':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=55:
            raise ValueError('J2 cheek relocation requires canonical v55')
        if doc.isModified:
            if digest(snapshot(d))!='783258fc7a1e50a0c343bba607e6b377efb6c199bbe321eaa94d10984dfb6e31':
                raise ValueError('Dirty J2 cheek stage differs from the exact interrupted repair')
        else:
            baseline=json.loads(diagnostic_path(
                'verification/j2-intermediate-40t-teeth-save-v55-01a224d0/after.json').read_text())
            if canonical_saved_signature(snapshot(d),False)!=canonical_saved_signature(baseline,False):
                raise ValueError('Canonical v55 differs mechanically from the recorded saved design')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        import importlib
        if 'redesign_layout' in sys.modules:
            importlib.reload(sys.modules['redesign_layout'])
        spec=importlib.util.spec_from_file_location('armothy_j2_cheek_spur_clearance',folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        keys=('left_cheek_token','right_cheek_token','left_retainer_token','right_retainer_token')
        old=[entity(d,op[key]) for key in keys]
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in [parent,reference]+old):
            raise ValueError('J2 cheek relocation requires six resolved occurrences')
        return dict(kind=kind,**module.replace_for_spur_clearance(d,parent,reference,old))
    if kind=='stage_j2_intermediate_shaft':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_intermediate_shaft',folder/'intermediate_shaft_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if parent.objectType!='adsk::fusion::Occurrence' or reference.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 intermediate shaft staging requires two resolved native occurrences')
        return dict(kind=kind,**module.apply(d,parent,reference))
    if kind=='relocate_j2_intermediate_axis':
        import importlib,importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=56 or doc.isModified:
            raise ValueError('J2 intermediate replacement requires clean canonical v56')
        baseline=json.loads(diagnostic_path(
            'verification/j2-cheeks-layout-save-v56-01a224d0/after.json').read_text())
        if canonical_saved_signature(snapshot(d),False)!=canonical_saved_signature(baseline,False):
            raise ValueError('Canonical v56 differs mechanically from the recorded saved design')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        if 'redesign_layout' in sys.modules:
            importlib.reload(sys.modules['redesign_layout'])
        spec=importlib.util.spec_from_file_location('armothy_j2_axis_relocation',folder/'axis_relocation_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        keys=('left_bearing_token','right_bearing_token','left_shaft_token','right_shaft_token')
        affected=[entity(d,op[key]) for key in keys]
        if any(item.objectType!='adsk::fusion::Occurrence' for item in [parent,reference]+affected):
            raise ValueError('J2 intermediate relocation requires six resolved native occurrences')
        return dict(kind=kind,**module.replace_occurrences_at_axis(
            d,parent,reference,affected))
    if kind=='set_j2_intermediate_initial_axis':
        import importlib,importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=56 or doc.isModified:
            raise ValueError('J2 initial-position edit requires clean canonical v56')
        baseline=json.loads(diagnostic_path(
            'verification/j2-cheeks-layout-save-v56-01a224d0/after.json').read_text())
        if canonical_saved_signature(snapshot(d),False)!=canonical_saved_signature(baseline,False):
            raise ValueError('Canonical v56 differs mechanically from recorded saved design')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        if 'redesign_layout' in sys.modules:
            importlib.reload(sys.modules['redesign_layout'])
        spec=importlib.util.spec_from_file_location('armothy_j2_initial_axis',folder/'axis_relocation_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        keys=('left_bearing_token','right_bearing_token','left_shaft_token','right_shaft_token')
        affected=[entity(d,op[key]) for key in keys]
        if any(item.objectType!='adsk::fusion::Occurrence' for item in [parent,reference]+affected):
            raise ValueError('J2 initial-position edit requires six resolved occurrences')
        return dict(kind=kind,**module.set_initial_axis(d,parent,reference,affected))
    if kind=='repair_j2_intermediate_revolute_axis':
        import importlib.util,sys
        from policy import ROOT
        doc,_,_=context(LINEAGE)
        if doc.dataFile.versionNumber!=57 or doc.isModified:
            raise ValueError('J2 revolute axis repair requires clean canonical v57')
        baseline=json.loads(diagnostic_path(
            'verification/j2-intermediate-axis-reinsert-save-v57-01a224d0/after.json').read_text())
        if canonical_saved_signature(snapshot(d),False)!=canonical_saved_signature(baseline,False):
            raise ValueError('Canonical v57 differs mechanically from recorded saved design')
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_revolute_axis',folder/'axis_relocation_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        shaft=entity(d,op['shaft_occurrence_token'])
        joint=entity(d,op['joint_token'])
        if any(item.objectType!='adsk::fusion::Occurrence' for item in (parent,reference,shaft)) or joint.objectType!='adsk::fusion::AsBuiltJoint':
            raise ValueError('J2 revolute axis repair requires resolved native scope')
        return dict(kind=kind,**module.repair_revolute_axis(d,parent,reference,shaft,joint))
    if kind in ('add_j2_intermediate_spur','repair_j2_intermediate_spur',
                'add_j2_intermediate_spur_root','join_j2_intermediate_spur_root'):
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_intermediate_spur',folder/'intermediate_shaft_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        shaft=entity(d,op['shaft_occurrence_token'])
        if shaft.objectType!='adsk::fusion::Occurrence':
            raise ValueError('J2 intermediate spur requires a resolved native shaft occurrence')
        action={'add_j2_intermediate_spur':module.add_intermediate_spur,
                'repair_j2_intermediate_spur':module.repair_intermediate_spur,
                'add_j2_intermediate_spur_root':module.add_intermediate_spur_root,
                'join_j2_intermediate_spur_root':module.join_intermediate_spur_root}[kind]
        return dict(kind=kind,**action(d,shaft))
    if kind=='repair_j2_hub_pose':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_hub_pose',folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=entity(d,op['parent_occurrence_token'])
        hub=entity(d,op['hub_occurrence_token'])
        reference=entity(d,op['reference_occurrence_token'])
        if any(o.objectType!='adsk::fusion::Occurrence' for o in (parent,hub,reference)):
            raise ValueError('J2 hub pose repair requires three resolved native occurrences')
        return dict(kind=kind,**module.repair_pose(d,parent,hub,reference))
    if kind in ('repair_reader_carrier','repair_home_stand','repair_motor_reference'):
        import geometry,importlib.util
        from policy import ROOT
        path=ROOT/{'repair_reader_carrier':'CAD/reader_carrier_repair.py',
            'repair_home_stand':'CAD/home_stand_relief.py','repair_motor_reference':'CAD/motor_reference_repair.py'}[kind]
        spec=importlib.util.spec_from_file_location('armothy_reader_carrier_repair',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        body=geometry.resolve(d,{'entity_token':op['entity_token'],'occurrence_token':op['occurrence_token']})
        return dict(kind=kind,**module.apply(d,body,dry_run=op['dry_run']))
    if kind=='repair_fixed_joint':
        joint=entity(d,op['entity_token'])
        if joint.objectType!='adsk::fusion::AsBuiltJoint' or int(joint.jointMotion.jointType)!=0:
            raise ValueError('Fixed-joint recovery only accepts a rigid as-built joint')
        if joint.parentComponent!=d.rootComponent or (optional(joint,'occurrenceOne') and optional(joint,'occurrenceTwo')):
            raise ValueError('Recovery requires a root-owned joint with a missing endpoint')
        one=entity(d,op['one_occurrence_token']);two=entity(d,op['two_occurrence_token'])
        if one.objectType!='adsk::fusion::Occurrence' or two.objectType!='adsk::fusion::Occurrence' or one==two:
            raise ValueError('Recovery requires two distinct resolved assembly occurrences')
        name=joint.name;attributes=attrs(joint)
        definition=d.rootComponent.asBuiltJoints.createInput(one,two,None)
        definition.setAsRigidJointMotion()
        if not joint.deleteMe():raise RuntimeError('Could not remove orphaned fixed-joint definition')
        replacement=d.rootComponent.asBuiltJoints.add(definition);replacement.name=name
        for group,key,value in attributes:replacement.attributes.add(group,key,value)
        if replacement.occurrenceOne!=one or replacement.occurrenceTwo!=two:
            raise RuntimeError('Fixed-joint endpoint readback disagrees with resolved inputs')
        return {'kind':kind,'name':name,'one':describe(one),'two':describe(two),'entity_token':replacement.entityToken}
    if kind=='set_parameter':
        p=d.userParameters.itemByName(op['name'])
        if not p:raise ValueError('Unknown user parameter '+op['name'])
        p.expression=op['expression']
        return {'kind':kind,'name':p.name,'expression':p.expression,'value':p.value}
    e=entity(d,op.get('entity_token'),op.get('root_component',False))
    if kind=='rename':e.name=op['name'];assert e.name==op['name']
    elif kind=='set_visibility':e.isLightBulbOn=op['visible'];assert e.isLightBulbOn==op['visible']
    elif kind=='set_attribute':
        e.attributes.add(op['group'],op['name'],op['value']);assert e.attributes.itemByName(op['group'],op['name']).value==op['value']
    elif kind=='delete_attribute':
        a=e.attributes.itemByName(op['group'],op['name'])
        if a:assert a.deleteMe()
        assert not e.attributes.itemByName(op['group'],op['name'])
    else:raise ValueError('Unsupported operation')
    return {'kind':kind,'entity':describe(e)}
def run_edit(key,name,args,event_args):
    mutated=False
    try:
        doc,d,before=guard(args)
        ledger.update(key,before_state=digest(before),phase='native_command_execute')
        mutated=True
        result=[change(d,c) for c in args['changes']];status='applied_verified'
        after=snapshot(d)
        if any(c['kind']=='repair_motor_reference' for c in args['changes']):
            new_component='J1 existing motor D-shaft - rotates with pinion'
            shaft_path='Base:1+Hardware:1+'+new_component+':1'
            for field in ('motion_links','parameters'):
                if digest({field:before[field]})!=digest({field:after[field]}):
                    raise RuntimeError('Reference kinematics repair changed '+field)
            old_occurrences=[o for o in after['occurrences'] if o['path']!=shaft_path]
            old_components=[c for c in after['components'] if c['name'] not in (new_component,'stepper_standard')]
            old_joints=[j for j in after['joints'] if j['name']!='J1 existing motor shaft to driven pinion']
            expected_components=[c for c in before['components'] if c['name']!='stepper_standard']
            for field,left,right in (('occurrences',before['occurrences'],old_occurrences),
                    ('components',expected_components,old_components),('joints',before['joints'],old_joints)):
                if digest({field:left})!=digest({field:right}):
                    raise RuntimeError('Reference kinematics repair changed unrelated '+field)
        if any(c['kind'] in ('repair_reader_carrier','repair_home_stand') for c in args['changes']):
            for field in ('occurrences','joints','motion_links','parameters'):
                if digest({field:after[field]})!=digest({field:before[field]}):
                    raise RuntimeError('Local geometry repair changed unrelated assembly state: '+field)
            changed_names={'320 j2_reader_frame' if c['kind']=='repair_reader_carrier' else '320 j1_home_stand'
                for c in args['changes'] if c['kind'] in ('repair_reader_carrier','repair_home_stand')}
            for name in changed_names:
                if sum(c['name']==name for c in before['components'])!=1 or sum(c['name']==name for c in after['components'])!=1:
                    raise RuntimeError('Local repair component correspondence is ambiguous')
            if digest({'components':[c for c in before['components'] if c['name'] not in changed_names]})!=digest(
                    {'components':[c for c in after['components'] if c['name'] not in changed_names]}):
                raise RuntimeError('Local repair changed an unrelated component definition')
        if any(c['kind']=='repair_fixed_joint' for c in args['changes']):
            for field in ('occurrences','components','motion_links','parameters'):
                if digest({field:after[field]})!=digest({field:before[field]}):
                    raise RuntimeError('Fixed-joint recovery changed unrelated assembly state: '+field)
        ledger.update(key,status=status,result=result,after_state=digest(after),verification='typed property readback and native snapshot; mechanical and physical qualification remain separate')
    except Exception as e:
        ledger.update(key,status='applied_verification_failed' if mutated else 'failed_before_mutation',error=str(e),traceback=traceback.format_exc(),recovery='Inspect native state. Partial edits may exist; do not blindly retry with a new ID.')
        # Keep Fusion's transaction visible for explicit Undo; no false rollback claim.
class Execute(adsk.core.CommandEventHandler):
    def __init__(self,key,name,args):super().__init__();self.key=key;self.name=name;self.args=args
    def notify(self,args):run_edit(self.key,self.name,self.args,args)
class Destroyed(adsk.core.CommandEventHandler):
    def __init__(self,key):super().__init__();self.key=key
    def notify(self,args):
        if ledger.get(self.key)['status']=='running':ledger.update(self.key,status='failed_before_mutation',error='Native command ended without executing')
        def cleanup():
            retained=handlers.pop(self.key,[])
            for item in retained:
                if isinstance(item,adsk.core.CommandDefinition) and item.isValid:item.deleteMe()
        later(cleanup)
class Created(adsk.core.CommandCreatedEventHandler):
    def __init__(self,key,name,args):super().__init__();self.key=key;self.name=name;self.args=args
    def notify(self,args):
        h=Execute(self.key,self.name,self.args);args.command.execute.add(h);handlers[self.key].append(h)
        destroyed=Destroyed(self.key);args.command.destroy.add(destroyed);handlers[self.key].append(destroyed)
        args.command.isAutoExecute=True

def native_edit(key,name,args):
    guard(args)
    cid='CodexFusionReliable_'+key
    old=app.userInterface.commandDefinitions.itemById(cid)
    if old:old.deleteMe()
    cmd=app.userInterface.commandDefinitions.addButtonDefinition(cid,'Fusion MCP '+name.removeprefix('fusion_'),'Guarded native operation')
    h=Created(key,name,args);handlers[key]=[h,cmd];cmd.commandCreated.add(h)
    if not cmd.execute():raise RuntimeError('Fusion refused the command')

class Deferred(adsk.core.CustomEventHandler):
    def notify(self,args):
        key=args.additionalInfo
        f=deferred.pop(key,None)
        if f:f()
_event=app.registerCustomEvent(EVENT);_handler=Deferred();_event.add(_handler)
def later(callback,seconds=0.5):
    key=uuid.uuid4().hex;deferred[key]=callback
    # fireCustomEvent is the supported cross-thread entry point; all API work is in notify.
    def fire():
        try:
            sent=app.fireCustomEvent(EVENT,key)
            value={'runtime_id':BOOT,'key':key,'sent':sent,'time':time.time()}
        except Exception as e:value={'runtime_id':BOOT,'key':key,'error':str(e),'time':time.time()}
        runtime_path('fusion-mcp/event-'+key+'.json').write_text(json.dumps(value))
    timer=threading.Timer(seconds,fire);timer.daemon=True;timer.start()
def canonical_saved_signature(signature,include_appearance=True):
    # Fusion can enumerate components and joints in a different order after
    # reopening.  Preserve every record while comparing each collection as
    # a multiset.  Keep timeline health in timeline order.
    result=json.loads(json.dumps(signature,allow_nan=False))
    if not include_appearance:
        for occurrence in result['occurrences']:
            occurrence.pop('appearance',None)
        for component in result['components']:
            for body in component['bodies']:
                body.pop('appearance',None)
    for name in ('occurrences','components','joints','motion_links','parameters'):
        result[name].sort(key=lambda row:json.dumps(row,sort_keys=True,separators=(',',':')))
    return result

def save_verify(key,args):
    import geometry
    doc,d,before=guard(args);camera=geometry.copy_camera(app.activeViewport.camera)
    evidence=diagnostic_path('verification/'+key);evidence.mkdir(parents=True,exist_ok=True)
    (evidence/'before.json').write_text(json.dumps(before,allow_nan=False))
    if not doc.dataFile:raise ValueError('Document has no cloud lineage')
    original_version=doc.dataFile.versionNumber
    changed=doc.isModified
    if changed:
        if not doc.save(args['description']):raise RuntimeError('Fusion save returned false')
    deadline=time.monotonic()+180
    ledger.update(key,phase='waiting_for_cloud_save',before_state=digest(before),original_version=original_version)
    def check():
        try:
            if time.monotonic()>deadline:raise RuntimeError('Cloud save not complete within 180 seconds; document left open')
            if app.activeDocument!=doc:raise RuntimeError('Active document switched during save; will not close it')
            if not doc.dataFile.isComplete:later(check);return
            if doc.isModified:raise RuntimeError('Document has intervening unsaved edits; will not close it')
            if digest(snapshot(d))!=digest(before):raise RuntimeError('Native state changed during save; will not close it')
            data=doc.dataFile
            if changed and data.versionNumber<=original_version:later(check);return
            if not doc.close(False):raise RuntimeError('Close refused')
            reopened=app.documents.open(data,True)
            if not reopened:raise RuntimeError('Reopen failed')
            newdoc,newdesign,identity=context(args['lineage']);after=snapshot(newdesign)
            (evidence/'after.json').write_text(json.dumps(after,allow_nan=False))
            ledger.update(key,after_state=digest(after),reopened_version=newdoc.dataFile.versionNumber,evidence=str(evidence))
            geometry.restore_camera(app.activeViewport,camera)
            appearance_equal=(canonical_saved_signature(after)==canonical_saved_signature(before))
            mechanical_equal=(canonical_saved_signature(after,False)==canonical_saved_signature(before,False))
            if not mechanical_equal:raise RuntimeError('Reopened assembly geometry, pose, joints or feature health differs; inspect result before export')
            ledger.update(key,status='saved_reopened',version=newdoc.dataFile.versionNumber,after_state=digest(after),
                result={'lineage':identity,'signature_equal':appearance_equal,
                        'mechanical_signature_equal':True,'appearance_equal':appearance_equal,
                        'evidence':str(evidence)})
        except Exception as e:ledger.update(key,status='applied_verification_failed',error=str(e),traceback=traceback.format_exc())
    later(check)


def discard_failed_j2_spur(key,args):
    """Recover only this failed unsaved tooth batch from known saved v53."""
    import geometry
    doc,design,current=guard(args)
    if doc.dataFile.versionNumber!=53 or not doc.isModified:
        raise ValueError('J2 spur recovery requires the inspected dirty v53 document')
    baseline_path=diagnostic_path('verification/j2-intermediate-shaft-save-v53-01a224d0/after.json')
    baseline=json.loads(baseline_path.read_text())
    name='J2 intermediate shaft right half'
    prior=[c for c in baseline['components'] if c['name']==name]
    now=[c for c in current['components'] if c['name']==name]
    if len(prior)!=1 or len(now)!=1 or len(prior[0]['bodies'])!=1 or len(now[0]['bodies'])!=3:
        raise ValueError('J2 spur recovery body correspondence changed')
    old_body=prior[0]['bodies'][0].copy();old_body.pop('appearance',None)
    matching=[b.copy() for b in now[0]['bodies'] if b['name']==old_body['name']]
    for body in matching:body.pop('appearance',None)
    if matching!=[old_body] or sorted(b['name'] for b in now[0]['bodies'])!=['Body2','Body3',name]:
        raise ValueError('Original J2 shaft changed outside the failed spur features')
    if current['feature_health'][:len(baseline['feature_health'])]!=baseline['feature_health']:
        raise ValueError('Saved v53 timeline prefix changed; discard refused')
    import collections
    encoded=lambda rows:collections.Counter(json.dumps(row,sort_keys=True) for row in rows)
    missing=list((encoded(baseline['parameters'])-encoded(current['parameters'])).elements())
    added=[json.loads(row) for row in
           (encoded(current['parameters'])-encoded(baseline['parameters'])).elements()]
    expected_expressions=['15.0 mm','0.00 mm','10.0 mm','0.0 deg']*2
    if (missing or len(added)!=8 or
            [row['expression'] for row in sorted(added,key=lambda item:item['name'])]!=expected_expressions or
            [row['name'] for row in sorted(added,key=lambda item:item['name'])]!=
            [f'd{index}' for index in range(2348,2356)]):
        raise ValueError('Saved v53 parameters differ beyond the eight failed spur feature parameters')
    def unrelated(signature):
        copied=json.loads(json.dumps(signature))
        copied['components']=[c for c in copied['components'] if c['name']!=name]
        saved_names={row['name'] for row in baseline['parameters']}
        copied['parameters']=[row for row in copied['parameters'] if row['name'] in saved_names]
        for field in ('feature_health','timeline_count','timeline_marker'):
            copied.pop(field,None)
        return canonical_saved_signature(copied,False)
    if unrelated(current)!=unrelated(baseline):
        raise ValueError('Unrelated assembly or pose differs from saved v53; discard refused')
    data=doc.dataFile
    camera=geometry.copy_camera(app.activeViewport.camera)
    if not doc.close(False):raise RuntimeError('Fusion refused unsaved spur discard')
    reopened=app.documents.open(data,True)
    if not reopened:raise RuntimeError('Could not reopen saved canonical v53')
    newdoc,newdesign,identity=context(args['lineage'])
    after=snapshot(newdesign)
    if newdoc.dataFile.versionNumber!=53 or newdoc.isModified or canonical_saved_signature(after,False)!=canonical_saved_signature(baseline,False):
        raise RuntimeError('Reopened canonical v53 differs mechanically from saved source')
    geometry.restore_camera(app.activeViewport,camera)
    ledger.update(key,status='completed',result={'lineage':identity,'version':53,
        'modified':False,'state':digest(after),'discarded_unsaved_j2_spur':True,
        'mechanical_signature_equal':True})

def discard_failed_j2_axis(key,args):
    """Discard only the exact failed jointed-position experiment on v56."""
    import geometry
    doc,design,current=guard(args)
    if (doc.dataFile.versionNumber!=56 or not doc.isModified or
            digest(current)!='2ae8e0ef18b24025b024f6ab5134bebce66760025e414a525127353673c5d27a'):
        raise ValueError('J2 axis recovery requires the exact inspected dirty v56 state')
    baseline=json.loads(diagnostic_path(
        'verification/j2-cheeks-layout-save-v56-01a224d0/after.json').read_text())
    data=doc.dataFile
    camera=geometry.copy_camera(app.activeViewport.camera)
    if not doc.close(False):raise RuntimeError('Fusion refused unsaved J2 axis discard')
    if not app.documents.open(data,True):raise RuntimeError('Could not reopen canonical v56')
    newdoc,newdesign,identity=context(args['lineage'])
    after=snapshot(newdesign)
    if (newdoc.dataFile.versionNumber!=56 or newdoc.isModified or
            canonical_saved_signature(after,False)!=canonical_saved_signature(baseline,False)):
        raise RuntimeError('Reopened canonical v56 differs mechanically from saved source')
    geometry.restore_camera(app.activeViewport,camera)
    ledger.update(key,status='completed',result={'lineage':identity,'version':56,
        'modified':False,'state':digest(after),'discarded_failed_j2_axis':True,
        'mechanical_signature_equal':True})
def export_stl(key,args):
    doc,d,before=guard(args);e=entity(d,args['entity_token']);p=within_repo(args['path'])
    if not p.is_absolute() or p.suffix.lower()!='.stl':raise ValueError('Export requires an absolute .stl path')
    if p.exists():raise ValueError('Destination exists; choose a staging path, then explicitly promote after verification')
    if not p.parent.is_dir():raise ValueError('Destination directory does not exist')
    options=d.exportManager.createSTLExportOptions(e,str(p));options.isBinaryFormat=True
    options.unitType=adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    options.meshRefinement=adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    if not d.exportManager.execute(options):raise RuntimeError('Native STL export failed')
    data=p.read_bytes()
    if len(data)<84:raise RuntimeError('Native export file is truncated')
    import struct
    triangles=struct.unpack_from('<I',data,80)[0]
    if len(data)!=84+triangles*50 or triangles==0:raise RuntimeError('Invalid binary STL triangle data')
    ledger.update(key,status='exported_verified',result={'path':str(p),'sha256':hashlib.sha256(data).hexdigest(),'bytes':len(data),'triangles':triangles,'units':'mm','source_state':digest(before),'print_ready':False})

DIAGNOSTICS={'fusion_inspect_geometry','fusion_capture_views','fusion_measure_geometry','fusion_check_interference','fusion_check_motion'}

def display_state(d):
    rows=[]
    for component in items(d.allComponents):
        selector={'root_component':True} if component==d.rootComponent else {'entity_token':token(component)}
        paths=[] if component==d.rootComponent else [o.fullPathName for o in items(d.rootComponent.allOccurrencesByComponent(component))]
        rows.append({'selector':selector,'occurrence_paths':paths,'fields':{'isBodiesFolderLightBulbOn':component.isBodiesFolderLightBulbOn},
            'bodies':[{'entity_token':token(body),'visible':body.isLightBulbOn,'index':i,'metrics':body_metrics(body)}
                for i,body in enumerate(items(component.bRepBodies))]})
    return {'components':rows,'occurrences':[{'entity_token':token(o),'visible':o.isLightBulbOn} for o in items(d.rootComponent.allOccurrences)]}

def restore_clean_display(doc,d,before,display):
    """Discard only this operation's transient display edits from a CLEAN source.

    Caller has checked the complete native signature and holds the writer job.
    Never use this on an initially dirty document or a changed model.
    """
    import geometry
    camera=geometry.copy_camera(app.activeViewport.camera);data=doc.dataFile
    if not data:raise RuntimeError('Clean diagnostic source has no saved cloud version')
    if digest(snapshot(d))!=digest(before):raise RuntimeError('Model changed; diagnostic reopen refused')
    if not doc.close(False):raise RuntimeError('Transient display recovery close refused')
    if not app.documents.open(data,True):raise RuntimeError('Transient display recovery reopen failed')
    newdoc,newdesign,_=context(data.id)
    placements={o.fullPathName:o for o in items(newdesign.rootComponent.allOccurrences)}
    for row in display['components']:
        selector=row['selector']
        if selector.get('root_component'):component=newdesign.rootComponent
        else:
            paths=row['occurrence_paths']
            if not paths or any(p not in placements for p in paths):
                raise RuntimeError('Display component lost its recorded assembly context')
            component=placements[paths[0]].component
            if any(placements[p].component!=component for p in paths):
                raise RuntimeError('Display component instances no longer share their native definition')
        for field,value in row['fields'].items():
            if getattr(component,field)!=value:setattr(component,field,value)
        for saved in row['bodies']:
            # The entire ordered native snapshot was verified before reopen.
            # Re-resolve through its actual component and verify the recorded
            # body metrics; old tokens can alias several replacement bodies.
            body=component.bRepBodies.item(saved['index'])
            actual=body_metrics(body)
            expected=dict(saved['metrics'])
            actual.pop('appearance',None);expected.pop('appearance',None)
            if actual!=expected:raise RuntimeError('Display body correspondence changed after reopen')
            if body.isLightBulbOn!=saved['visible']:body.isLightBulbOn=saved['visible']
    for saved in display['occurrences']:
        occurrence=entity(newdesign,saved['entity_token'])
        if occurrence.isLightBulbOn!=saved['visible']:occurrence.isLightBulbOn=saved['visible']
    geometry.restore_camera(app.activeViewport,camera)
    if newdoc.isModified or canonical_saved_signature(snapshot(newdesign),False)!=canonical_saved_signature(before,False):
        raise RuntimeError('Saved source or display restoration differs; inspect before proceeding')
    return newdoc,newdesign

def diagnostic_result(key,name,args,doc,d,before):
    import geometry
    out=diagnostic_path(key)
    def progress(done,total):ledger.update(key,phase='native_geometry',completed_samples=done,total_samples=total)
    result=geometry.execute(name,args,d,out,progress)
    result.update(source={'lineage':args['lineage'],'version':doc.dataFile.versionNumber,
        'state':digest(before),'fusion_version':app.version,'captured_at':time.time()},
        units={'length':'mm','area':'mm2','volume':'mm3','angle':'deg'},scope=args['scope'],
        include_hidden=args.get('include_hidden',False))
    (out/'result.json').write_text(json.dumps(result,allow_nan=False))
    return result

def recover_diagnostic(key,args):
    doc,d,before=guard(args)
    previous=ledger.get(args['failed_operation_id'])
    if previous['tool'] not in DIAGNOSTICS or previous['status']!='applied_verification_failed':
        raise ValueError('Only a recorded failed transient diagnostic can be recovered')
    result=previous.get('partial_result') or previous.get('result') or {}
    source=result.get('source',{})
    baselines=[]
    for request in diagnostic_path('live').glob('*/'+args['failed_operation_id']+'-request.json'):
        baseline=json.loads((request.parent/'baseline.json').read_text())
        if baseline['state']==source.get('state') and baseline['lineage']==LINEAGE and not baseline['modified']:
            baselines.append(baseline)
    if len(baselines)!=1:raise ValueError('No unique recorded clean pre-diagnostic baseline; automatic discard refused')
    if source.get('state')!=digest(before) or source.get('version')!=doc.dataFile.versionNumber:
        raise ValueError('Model or saved version changed; automatic discard refused')
    camera=app.activeViewport.camera;data=doc.dataFile
    out=diagnostic_path(key);out.mkdir(parents=True,exist_ok=False)
    (out/'before.json').write_text(json.dumps(before))
    if not doc.close(False):raise RuntimeError('Diagnostic recovery close refused')
    reopened=app.documents.open(data,True)
    if not reopened:raise RuntimeError('Diagnostic recovery reopen failed')
    newdoc,newdesign,_=context(LINEAGE);after=snapshot(newdesign)
    (out/'after.json').write_text(json.dumps(after))
    if digest(after)!=source['state'] or newdoc.isModified:raise RuntimeError('Recovery changed geometry or did not restore clean source')
    app.activeViewport.fit();app.activeViewport.refresh()
    image=out/'recovered.png'
    if not app.activeViewport.saveAsImageFile(str(image),1600,1200):raise RuntimeError('Recovery image failed')
    ledger.update(key,status='completed',result={'reopened_version':newdoc.dataFile.versionNumber,
        'state':digest(after),'modified':newdoc.isModified,'image':str(image),'recovered_failed_operation':args['failed_operation_id']})

class DiagnosticPreview(adsk.core.CommandEventHandler):
    def __init__(self,key,name,args):super().__init__();self.key=key;self.name=name;self.args=args
    def notify(self,event):
        run=diagnostic_runs[self.key]
        if run.get('executed'):return
        run['executed']=True
        try:
            doc,d,before=guard(self.args)
            run.update(doc=doc,before=before,modified=doc.isModified)
            if not doc.isModified:run['display']=display_state(d)
            ledger.update(self.key,before_state=digest(before),before_modified=doc.isModified)
            run['result']=diagnostic_result(self.key,self.name,self.args,doc,d,before)
        except Exception as error:
            run.update(error=str(error),traceback=traceback.format_exc())
        finally:
            # Never commit a diagnostic preview. Cancellation rolls back section
            # analyses and solver edits, including Fusion's document dirty flag.
            event.isValidResult=False
            def cancel():
                if app.userInterface.activeCommand!=run['command_id']:
                    run['error']='Diagnostic command was preempted; inspect restoration'
                else:app.userInterface.terminateActiveCommand()
            later(cancel,0.1)

class DiagnosticDestroyed(adsk.core.CommandEventHandler):
    def __init__(self,key):super().__init__();self.key=key
    def notify(self,event):
        def finish():
            run=diagnostic_runs.pop(self.key,{})
            try:
                if 'before' not in run:raise RuntimeError(run.get('error','Preview did not execute'))
                doc,d,_=context(LINEAGE);after=snapshot(d)
                if digest(after)==digest(run['before']) and not run['modified'] and doc.isModified:
                    doc,d=restore_clean_display(doc,d,run['before'],run['display']);after=snapshot(d)
                restored=digest(after)==digest(run['before']) and doc.isModified==run['modified']
                evidence=diagnostic_path(self.key);evidence.mkdir(parents=True,exist_ok=True)
                (evidence/'restoration.json').write_text(json.dumps({'before_state':digest(run['before']),
                    'after_state':digest(after),'before_modified':run['modified'],'after_modified':doc.isModified}))
                if run.get('error'):raise RuntimeError(run['error'])
                if not restored:raise RuntimeError('DIAGNOSTIC_RESTORATION_FAILED: state or dirty flag differs after preview cancellation')
                if run.get('after_restore'):
                    ledger.update(self.key,phase='motion_probe_verified',restored=True,
                        before_state=digest(run['before']),after_state=digest(after),evidence=str(evidence))
                    later(lambda:run['after_restore'](run['result']),0.1)
                else:
                    ledger.update(self.key,status='completed',result=run['result'],restored=True,
                        before_state=digest(run['before']),after_state=digest(after),evidence=str(diagnostic_path(self.key)))
            except Exception as error:
                ledger.update(self.key,status='applied_verification_failed',error=str(error),
                    traceback=run.get('traceback',traceback.format_exc()),partial_result=run.get('result'),
                    recovery='Inspect state and existing evidence before another operation; no automatic replay.')
            finally:
                for value in handlers.pop(self.key,[]):
                    if isinstance(value,adsk.core.CommandDefinition) and value.isValid:value.deleteMe()
        later(finish,0.1)

class DiagnosticCreated(adsk.core.CommandCreatedEventHandler):
    def __init__(self,key,name,args):super().__init__();self.key=key;self.name=name;self.args=args
    def notify(self,event):
        command=event.command;command.isAutoExecute=False;command.isExecutedWhenPreEmpted=False
        preview=DiagnosticPreview(self.key,self.name,self.args);destroy=DiagnosticDestroyed(self.key)
        command.executePreview.add(preview);command.destroy.add(destroy)
        handlers[self.key].extend([preview,destroy])
        later(lambda:command.doExecutePreview(),0.1)

def diagnostic(key,name,args,guarded=None,after_restore=None):
    doc,d,before=guarded if guarded is not None else guard(args)
    if name!='fusion_check_motion':
        was_modified=doc.isModified
        display=display_state(d) if name=='fusion_capture_views' and not was_modified else None
        result=diagnostic_result(key,name,args,doc,d,before)
        if name=='fusion_capture_views' and d.timeline.count==before['timeline_count']:
            # Capture only changes camera/display/temporary analyses. Retain
            # timeline API handles across display revision changes; read every
            # handle's health/name/message live in the following full snapshot.
            # Invalid handles or changed metrics still fail that verification.
            cached=next((row for row in _timeline_cache if row[0].isValid and row[0]==d),None)
            if cached and len(cached[1])==d.timeline.count:
                cached[2][:]=[(c,c.revisionId) for c in items(d.allComponents)]
        if digest(snapshot(d))!=digest(before):raise RuntimeError('Read diagnostic changed native state')
        if doc.isModified!=was_modified:
            if name=='fusion_capture_views' and not was_modified:
                doc,d=restore_clean_display(doc,d,before,display)
                result['clean_source_reopened_for_display_restoration']=True
                result['appearance_equal_after_reopen']=(
                    canonical_saved_signature(snapshot(d))==canonical_saved_signature(before))
                ledger.update(key,status='completed',result=result,restored=True,evidence=str(diagnostic_path(key)))
                return
            ledger.update(key,status='applied_verification_failed',partial_result=result,
                error='Diagnostic preserved geometry but changed the document dirty flag; inspect before recovery')
            return
        ledger.update(key,status='completed',result=result,restored=True,evidence=str(diagnostic_path(key)))
        return
    cid='ArmothyDiagnostic_'+key
    definition=app.userInterface.commandDefinitions.addButtonDefinition(cid,'Armothy geometry inspection','Transient native diagnostic; cancelled after inspection')
    created=DiagnosticCreated(key,name,args);definition.commandCreated.add(created)
    handlers[key]=[created,definition];diagnostic_runs[key]={'command_id':cid,'after_restore':after_restore}
    if not definition.execute():raise RuntimeError('Fusion refused diagnostic command')


def export_print_package(key,args,guarded):
    """Drive through a native preview transaction, cancel, then export clean CAD."""
    import geometry,math
    if guarded[0].isModified:raise ValueError('Save and verify the canonical document before release export')
    request=runtime_path('fusion-release/request.json')
    prepared=json.loads(request.read_text()) if request.is_file() else {'mode':'inventory'}
    if prepared.get('mode')!=args['mode']:raise ValueError('Prepared release mode differs; run release_package.py prepare for export')
    if args['mode']=='export':
        placements={o.fullPathName:o for o in items(guarded[1].rootComponent.allOccurrences)}
        errors=[]
        for filename,row in prepared['parts'].items():
            for identity in [row,*row.get('equivalent_instances',[])]:
                occurrence=placements.get(identity['occurrence'])
                available=[] if occurrence is None else [b.name for b in items(occurrence.bRepBodies) if b.isSolid]
                if available.count(identity['body'])!=1:
                    errors.append({'file':filename,'mapped':identity,'available_solid_bodies':available})
        if errors:
            ledger.update(key,status='failed_before_mutation',error='Prepared native body map is stale or ambiguous',mapping_errors=errors)
            return
    runtime_path('fusion-release/fusion_result.json').write_text(json.dumps({'state':'motion_probe_pending','operation_id':key}))
    selectors=[];angles=[]
    for name in ('J1 base yaw','J2 shoulder pitch'):
        matches=[j for j in guarded[1].rootComponent.allAsBuiltJoints if j.name==name]
        if len(matches)!=1:raise ValueError('Release axis is not unique: '+name)
        joint=matches[0];identity=geometry.identity(joint)
        selectors.append({k:identity[k] for k in ('entity_token','occurrence_token') if identity.get(k)})
        angles.append(math.degrees(joint.jointMotion.rotationValue))
    poses=[[{'joint':selector,'angle_deg':angle+offset} for selector,angle,offset in zip(selectors,angles,increments)]
           for increments in ((0,0),(1,0),(0,1),(0,0))]
    probe=dict(args,scope={'root_component':True},poses=poses,interference=False)
    probe.pop('mode')
    def complete(result):
        try:
            doc,d,before=guard(args)
            if doc.isModified or result['motion_failures']:raise RuntimeError('Release motion probe failed or did not restore clean source')
            import importlib.util
            from policy import ROOT
            script=ROOT/'CAD/fusion_release.py'
            spec=importlib.util.spec_from_file_location('armothy_native_print_release',script)
            module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            ledger.update(key,phase='exporting_saved_native_geometry')
            module.run(None,motion_evidence=result)
            exported=json.loads(runtime_path('fusion-release/fusion_result.json').read_text())
            if exported.get('state') not in ('inventory','exported'):raise RuntimeError('Native release exporter did not qualify its result')
            ledger.update(key,status='completed',result=exported)
        except Exception as error:
            ledger.update(key,status='applied_verification_failed',error=str(error),traceback=traceback.format_exc(),partial_result=result)
    diagnostic(key,'fusion_check_motion',probe,guarded,after_restore=complete)
def dispatch(name,args):
    if 'operation_id' not in args:return inspect(name,args)
    key=args['operation_id']
    # Payload is checked in the native process as well as the external adapter.
    ledger.submit(key,name,args)
    if ledger.get(key)['status']!='queued':return ledger.get(key)
    def execute_idle():
        if not ledger.start(key,BOOT):return
        started=False
        try:
            guarded=guard(args)
            started=True
            if name=='fusion_apply_changes':native_edit(key,name,args)
            elif name=='fusion_save_and_verify':save_verify(key,args)
            elif name=='fusion_discard_failed_j2_spur':discard_failed_j2_spur(key,args)
            elif name=='fusion_discard_failed_j2_axis':discard_failed_j2_axis(key,args)
            elif name=='fusion_export_stl':export_stl(key,args)
            elif name=='fusion_export_print_package':
                export_print_package(key,args,guarded)
            elif name in DIAGNOSTICS:diagnostic(key,name,args,guarded)
            elif name=='fusion_recover_diagnostic':recover_diagnostic(key,args)
            elif name=='fusion_manage_toolkit':
                import toolkit_native
                if args['action']=='qualify':
                    def complete(result):
                        try:
                            doc,d,before=guarded
                            if app.activeDocument!=doc or digest(snapshot(d))!=digest(before) or doc.isModified!=initial_modified:
                                raise RuntimeError('Toolkit qualification did not restore the source document')
                            ledger.update(key,status='completed',result=result,restored=True)
                        except Exception:ledger.update(key,status='applied_verification_failed',error=traceback.format_exc(),partial_result=result)
                    initial_modified=guarded[0].isModified
                    toolkit_native.qualify_async(args,complete,lambda error:ledger.update(key,status='applied_verification_failed',error=error))
                    return
                result=toolkit_native.execute(args)
                ledger.update(key,status='completed',result=result)
            else:raise ValueError('Unsupported native operation')
        except Exception as e:ledger.update(key,status='interrupted_state_unknown' if started else 'failed_before_mutation',error=str(e),traceback=traceback.format_exc())
    # Built-in MCP may hold a command transaction. Start commands and saves only after it returns.
    later(execute_idle)
    return ledger.get(key)

def write_response(path,name,args):
    try:value=dispatch(name,args)
    except Exception as e:value={'isError':True,'error':str(e),'traceback':traceback.format_exc()}
    target=within_repo(path);tmp=within_repo(target.with_suffix('.tmp'))
    tmp.write_text(json.dumps(value,allow_nan=False));os.replace(tmp,target)
