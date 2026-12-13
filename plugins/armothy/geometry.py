"""Bounded diagnostic operations executed only on Fusion's main thread.

All internal linear values are Fusion cm. Public results use mm, mm², mm³ and
degrees. Transient display/pose edits run in a preview transaction that the
native dispatcher cancels before accepting restoration.
"""
import hashlib
import itertools
import json
import math
import re
import time
from pathlib import Path

from policy import diagnostic_path


def items(collection):
    return [collection.item(i) for i in range(collection.count)]


def point_mm(point):
    return [round(float(v)*10, 8) for v in point.asArray()] if point else None


def box_mm(entity):
    box=entity.boundingBox
    return point_mm(box.minPoint)+point_mm(box.maxPoint)


def boxes_overlap(a,b):
    # Includes touching pairs; only the native kernel can distinguish contact.
    return all(a[i]<=b[i+3] and b[i]<=a[i+3] for i in range(3))


def resolve(design, selector):
    found=design.findEntityByToken(selector['entity_token'])
    if selector.get('occurrence_token'):
        occurrence=resolve(design,{'entity_token':selector['occurrence_token']})
        if occurrence.objectType!='adsk::fusion::Occurrence':raise ValueError('Context must be an occurrence')
        candidates=[]
        for candidate in found:
            if not candidate.isValid:continue
            native=getattr(candidate,'nativeObject',None) or candidate
            parent=getattr(native,'parentComponent',None)
            if parent is None and hasattr(native,'body'):parent=native.body.parentComponent
            if parent is not None and parent!=occurrence.component:continue
            if not any(native==old for old in candidates):candidates.append(native)
        if not candidates:raise ValueError('Entity does not belong to requested occurrence')
        if len(candidates)!=1:raise ValueError('ENTITY_NOT_UNIQUE: occurrence context did not resolve the ambiguity')
        native=candidates[0]
        if not hasattr(native,'createForAssemblyContext'):raise ValueError('Entity has no assembly context')
        entity=native.createForAssemblyContext(occurrence)
        if not entity:raise ValueError('Could not create entity in the requested occurrence')
        return entity
    if len(found)!=1 or not found[0].isValid:
        raise ValueError('ENTITY_NOT_UNIQUE: select a fresh native entity token')
    entity=found[0]
    if getattr(entity,'objectType','') in ('adsk::fusion::BRepBody','adsk::fusion::BRepFace','adsk::fusion::BRepEdge','adsk::fusion::Joint','adsk::fusion::AsBuiltJoint'):
        parent=getattr(entity,'parentComponent',None)
        if parent is None:parent=entity.body.parentComponent
        if not getattr(entity,'assemblyContext',None) and parent!=design.rootComponent:
            occurrences=items(design.rootComponent.allOccurrencesByComponent(parent))
            if len(occurrences)!=1:raise ValueError('ENTITY_NOT_UNIQUE: select an explicit occurrence context for the instanced entity')
            entity=entity.createForAssemblyContext(occurrences[0])
    return entity


def identity(entity):
    context=getattr(entity,'assemblyContext',None)
    return {'entity_token':getattr(entity,'entityToken',None), 'type':entity.objectType,
            'name':getattr(entity,'name',None),
            'occurrence':getattr(entity,'fullPathName',None) or (context.fullPathName if context else None),
            'occurrence_token':context.entityToken if context else None}


def scoped_bodies(design, scope, include_hidden=False):
    import adsk.fusion
    root=design.rootComponent
    if scope.get('root_component'):
        chosen=[root]
    else:
        # A token lookup can legitimately return both an occurrence and its
        # native definition in Fusion. Scope entries are specifically placed
        # occurrences, so resolve by Fusion's token locator and then filter by
        # native object type before enforcing uniqueness.
        chosen=[]
        for token in scope['entity_tokens']:
            matches=[]
            for candidate in design.findEntityByToken(token):
                occurrence=adsk.fusion.Occurrence.cast(candidate)
                if occurrence and occurrence.isValid and not any(occurrence==old for old in matches):
                    matches.append(occurrence)
            if len(matches)!=1:
                raise ValueError('ENTITY_NOT_UNIQUE: scope token must resolve to one placed occurrence')
            chosen.append(matches[0])
    result=[]
    def add(body):
        if not body.assemblyContext and body.parentComponent!=root:
            occurrences=items(root.allOccurrencesByComponent(body.parentComponent))
            if len(occurrences)!=1:raise ValueError('Body definition has multiple instances; scope its occurrence instead')
            body=body.createForAssemblyContext(occurrences[0])
        if include_hidden or body.isVisible:
            # Compare actual native API objects, never their token strings.
            # Native body collections in a single root/occurrence scope already
            # enumerate each placed body once. Only overlapping input scopes
            # need the more expensive native object equality comparisons.
            if len(chosen)==1 or not any(body==old for old in result):result.append(body)
    for entity in chosen:
        body=adsk.fusion.BRepBody.cast(entity)
        occurrence=adsk.fusion.Occurrence.cast(entity)
        component=adsk.fusion.Component.cast(entity)
        if body:add(body)
        elif occurrence:
            for body in items(occurrence.bRepBodies):add(body)
            for child in items(root.allOccurrences):
                if child.fullPathName.startswith(occurrence.fullPathName+'+'):
                    for body in items(child.bRepBodies):add(body)
        elif component==root:
            for body in items(root.bRepBodies):add(body)
            for child in items(root.allOccurrences):
                for body in items(child.bRepBodies):add(body)
        else:raise ValueError('Scope requires root_component, occurrence or BRepBody; a component definition is ambiguous')
    return result


def analytic(entity):
    geometry=entity.geometry
    data={'type':geometry.objectType}
    for name in ('radius','majorRadius','minorRadius','length'):
        if hasattr(geometry,name):data[name+'_mm']=float(getattr(geometry,name))*10
    for name in ('origin','center','startPoint','endPoint'):
        if hasattr(geometry,name):data[name+'_mm']=point_mm(getattr(geometry,name))
    for name in ('axis','normal'):
        if hasattr(geometry,name):data[name]=list(getattr(geometry,name).asArray())
    return data


def body_record(body, topology=False):
    bounds=box_mm(body)
    context=body.assemblyContext
    record=dict(identity(body), revision=body.revisionId, solid=body.isSolid,
        api_entity_valid=body.isValid,
        bounds_mm=bounds, dimensions_mm=[bounds[i+3]-bounds[i] for i in range(3)],
        volume_mm3=body.volume*1000 if body.isSolid else None, area_mm2=body.area*100,
        face_count=body.faces.count,edge_count=body.edges.count,lump_count=body.lumps.count,
        transform=context.transform2.asArray() if context else None,
        transform_translation_units='cm', visible=body.isVisible)
    if topology:
        record['faces']=[dict(identity(face), area_mm2=face.area*100,
            bounds_mm=box_mm(face), geometry=analytic(face)) for face in items(body.faces)]
        record['edges']=[dict(identity(edge),length_mm=edge.length*10,
            geometry=analytic(edge)) for edge in items(body.edges)]
    return record


def inspect_geometry(design,args):
    bodies=scoped_bodies(design,args['scope'],args.get('include_hidden',False))
    offset=args.get('offset',0);limit=args.get('limit',50)
    result={'total_bodies':len(bodies),'offset':offset,
        'next_offset':offset+limit if offset+limit<len(bodies) else None,
        'bodies':[body_record(body,args.get('topology',False)) for body in bodies[offset:offset+limit]],
        'limitations':'Native BRep topology and metrics; not fit, strength or physical qualification.'}
    if args.get('equivalence_pairs'):
        import importlib.util
        from policy import ROOT
        spec=importlib.util.spec_from_file_location('armothy_native_equivalence',ROOT/'CAD/fusion_release.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        comparisons=[]
        for request in args['equivalence_pairs']:
            one=resolve(design,request['one']);two=resolve(design,request['two'])
            for body in (one,two):
                assert_measurement_scope(design,body,args['scope'])
                if body.objectType!='adsk::fusion::BRepBody' or not body.isSolid:raise ValueError('Congruence requires two native solid bodies')
            diagnostics={};proof=module.equivalent_placement(one,two,diagnostics)
            comparisons.append({'one':identity(one),'two':identity(two),'congruent':proof is not None,'proof':proof,'diagnostics':diagnostics})
        result['equivalence_comparisons']=comparisons
    return result


def assert_measurement_scope(design,entity,scope):
    """Reject selectors outside the declared placed-geometry scope."""
    if scope.get('root_component'):return
    context=getattr(entity,'assemblyContext',None)
    path=getattr(entity,'fullPathName',None) or (context.fullPathName if context else None)
    body=entity if entity.objectType=='adsk::fusion::BRepBody' else getattr(entity,'body',None)
    for locator in scope['entity_tokens']:
        selected=resolve(design,{'entity_token':locator})
        if selected==entity or (body is not None and selected==body):return
        if selected.objectType=='adsk::fusion::Occurrence' and path:
            if path==selected.fullPathName or path.startswith(selected.fullPathName+'+'):return
    raise ValueError('MEASUREMENT_OUTSIDE_SCOPE: select geometry within the declared occurrence/body scope')


def measure(design,requests,scope=None):
    import adsk.core
    manager=adsk.core.Application.get().measureManager
    # Validate every selector before performing even the first measurement.
    if scope is not None:
        for request in requests:
            for key in ('one','two','three'):
                if key in request:assert_measurement_scope(design,resolve(design,request[key]),scope)
    results=[]
    for request in requests:
        one=resolve(design,request['one']);kind=request['kind']
        row={'kind':kind,'one':identity(one)}
        if kind=='bounds':row.update(bounds_mm=box_mm(one),units='mm')
        elif kind=='radius':
            data=analytic(one)
            if 'radius_mm' not in data:raise ValueError('Selected entity has no analytic radius')
            row.update(value=data['radius_mm'],units='mm',geometry=data)
        else:
            if 'two' not in request:raise ValueError(kind+' requires two entities')
            two=resolve(design,request['two']);row['two']=identity(two)
            if kind=='distance':result=manager.measureMinimumDistance(one,two)
            elif kind=='angle':
                third=resolve(design,request['three']) if 'three' in request else None
                result=manager.measureAngle(one,two,third)
            else:raise ValueError('Unknown measurement')
            if not result:raise RuntimeError('Native measurement failed')
            row.update(value=result.value*(10 if kind=='distance' else 180/math.pi),
                units='mm' if kind=='distance' else 'deg',
                witness_one_mm=point_mm(result.positionOne), witness_two_mm=point_mm(result.positionTwo))
        results.append(row)
    return results


def intended_reason(design,one,two,contacts,overlap=None):
    for entry in contacts:
        a=resolve(design,entry['one']);b=resolve(design,entry['two'])
        if (a==one and b==two) or (a==two and b==one):
            region=entry.get('allowed_overlap_region')
            if region is None:return entry['reason'],None
            import adsk.core,adsk.fusion
            frame=resolve(design,region['frame'])
            if frame!=one and frame!=two:raise ValueError('Contact region frame must be one of its actual placed bodies')
            values=region['local_transform_mm'];lo=region['minimum_mm'];hi=region['maximum_mm']
            if not all(math.isfinite(v) for v in [*values,*lo,*hi]) or any(a>=b for a,b in zip(lo,hi)):
                raise ValueError('Invalid intended-contact region dimensions')
            if max(abs(values[12+i]-v) for i,v in enumerate((0,0,0,1)))>1e-8:
                raise ValueError('Contact region requires an affine transform')
            rotation=[values[4*i:4*i+3] for i in range(3)]
            if max(abs(sum(rotation[k][i]*rotation[k][j] for k in range(3))-float(i==j)) for i in range(3) for j in range(3))>1e-8:
                raise ValueError('Contact region transform must be a rigid rotation')
            determinant=sum(rotation[0][i]*(rotation[1][(i+1)%3]*rotation[2][(i+2)%3]-rotation[1][(i+2)%3]*rotation[2][(i+1)%3]) for i in range(3))
            if abs(determinant-1)>1e-8:raise ValueError('Contact region transform must preserve handedness')
            translated=list(values)
            for i in (3,7,11):translated[i]/=10
            matrix=adsk.core.Matrix3D.create();matrix.setWithArray(translated)
            center=adsk.core.Point3D.create(*[(a+b)/20 for a,b in zip(lo,hi)])
            x=adsk.core.Vector3D.create(1,0,0);y=adsk.core.Vector3D.create(0,1,0)
            for transform in [matrix]+([frame.assemblyContext.transform2] if frame.assemblyContext else []):
                center.transformBy(transform);x.transformBy(transform);y.transformBy(transform)
            box=adsk.core.OrientedBoundingBox3D.create(center,x,y,*[(b-a)/10 for a,b in zip(lo,hi)])
            manager=adsk.fusion.TemporaryBRepManager.get();remainder=manager.copy(overlap)
            if not manager.booleanOperation(remainder,manager.createBox(box),adsk.fusion.BooleanTypes.DifferenceBooleanType):
                raise RuntimeError('Native intended-contact region verification failed')
            outside=remainder.volume*1000 if remainder.isValid and remainder.faces.count else 0
            proof=dict(region,frame=identity(frame),outside_volume_mm3=outside,accepted=outside<=1e-6)
            return (entry['reason'] if proof['accepted'] else None),proof
    return None,None


def interference(design,bodies,args,changed=None):
    import adsk.core
    for contact in args.get('intended_contacts',[]):
        for side in ('one','two'):
            selected=resolve(design,contact[side])
            if selected.objectType!='adsk::fusion::BRepBody':
                raise ValueError('Intended contact requires an actual placed BRepBody, not a component or occurrence')
            assert_measurement_scope(design,selected,args.get('scope',{'root_component':True}))
    started=time.monotonic()
    solids=[b for b in bodies if b.isSolid]
    indexes={id(body):index for index,body in enumerate(solids)}
    bounds=[box_mm(b) for b in solids];candidates=[];tested=0
    for i,j in itertools.combinations(range(len(solids)),2):
        if changed is not None and not changed(solids[i],solids[j]):continue
        tested+=1
        if boxes_overlap(bounds[i],bounds[j]):candidates.append((i,j))
    maximum=args.get('max_candidates',10000)
    if len(candidates)>maximum:
        raise ValueError(f'{len(candidates)} native candidates exceed {maximum}; narrow the explicit scope, no truncated pass returned')
    findings=[]
    broad_seconds=time.monotonic()-started
    if candidates:
        # One kernel call lets Fusion reuse its own broad-phase acceleration;
        # per-pair calls make a whole-assembly sweep needlessly expensive.
        indices=sorted({index for pair in candidates for index in pair})
        collection=adsk.core.ObjectCollection.create()
        for index in indices:collection.add(solids[index])
        native_input=design.createInterferenceInput(collection)
        native_input.areCoincidentFacesIncluded=False
        result=design.analyzeInterference(native_input)
        if result is None:raise RuntimeError('Native interference analysis unavailable; no passing result')
        ambiguous=[];reported=[];by_revision={}
        for body in solids:
            native=getattr(body,'nativeObject',None) or body
            by_revision.setdefault(native.revisionId,[]).append((native,body))
        def matches(entity):
            native=getattr(entity,'nativeObject',None) or entity
            return [b for original,b in by_revision.get(native.revisionId,[]) if original==native]
        def record(one,two,hit):
            if changed is not None and not changed(one,two):return
            volume=hit.interferenceBody.volume*1000 if hit.interferenceBody else 0.0
            reason,region=intended_reason(design,one,two,args.get('intended_contacts',[]),hit.interferenceBody)
            findings.append({'one':identity(one),'two':identity(two),
                'scope_body_indices':[indexes[id(one)],indexes[id(two)]],
                'overlap_bounds_mm':box_mm(hit.interferenceBody) if hit.interferenceBody else None,
                'volume_mm3':volume,'classification':'intended_contact' if reason else 'unresolved_interference',
                'reason':reason,'allowed_region_check':region})
        for hit in items(result):
            ones=matches(hit.entityOne);twos=matches(hit.entityTwo)
            if not ones or not twos:raise RuntimeError('Native interference result could not be mapped to its declared assembly scope')
            if len(ones)==len(twos)==1:record(ones[0],twos[0],hit)
            else:ambiguous.extend((a,b) for a in ones for b in twos if a!=b)
        # This Fusion build can strip occurrence context from result entities.
        # For repeated definitions re-test explicit input pairs, never guess
        # which copy participated from its name or native token.
        for one,two in ambiguous:
            if any((one==a and two==b) or (one==b and two==a) for a,b in reported):continue
            reported.append((one,two))
            if not boxes_overlap(box_mm(one),box_mm(two)):continue
            pair=adsk.core.ObjectCollection.create();pair.add(one);pair.add(two)
            pair_input=design.createInterferenceInput(pair);pair_input.areCoincidentFacesIncluded=False
            pair_results=design.analyzeInterference(pair_input)
            if pair_results is None:raise RuntimeError('Explicit occurrence-pair interference analysis failed')
            for hit in items(pair_results):record(one,two,hit)
    return {'solid_count':len(solids),'pair_count':tested,'native_candidate_count':len(candidates),
        'timing_s':{'broad_phase':broad_seconds,'native_and_context_resolution':time.monotonic()-started-broad_seconds},
        'bounds_rejected':tested-len(candidates),'findings':findings,
        'unresolved_count':sum(f['classification']=='unresolved_interference' for f in findings),
        'non_solid_exclusions':[identity(b) for b in bodies if not b.isSolid],
        'limitations':'Native intersections at this pose. Nonintersecting bounds are a conservative rejection only; no positive clearance value is inferred.'}


def copy_camera(original):
    import adsk.core
    saved=adsk.core.Camera.create()
    saved.cameraType=original.cameraType
    if original.cameraType!=adsk.core.CameraTypes.OrthographicCameraType:
        saved.perspectiveAngle=original.perspectiveAngle
    saved.eye=original.eye.copy();saved.target=original.target.copy()
    saved.upVector=original.upVector.copy()
    if original.cameraType==adsk.core.CameraTypes.OrthographicCameraType:
        ok,width,height=original.getExtents()
        if not ok:raise RuntimeError('Cannot read original camera extents')
        if not saved.setExtents(width,height):raise RuntimeError('Cannot preserve original camera extents')
    saved.isSmoothTransition=False
    return saved


def restore_camera(viewport,saved):
    import adsk.core
    saved.isFitView=False;viewport.camera=saved
    # Switching projection type initializes Fusion's viewport zoom from its
    # previous projection. Reapply geometry to the bound camera after that
    # transition, just as orthographic extents require a bound second pass.
    bound=viewport.camera
    if saved.cameraType==adsk.core.CameraTypes.OrthographicCameraType:
        ok,width,height=saved.getExtents()
        if not ok or not bound.setExtents(width,height):raise RuntimeError('Could not restore camera extents')
    else:bound.perspectiveAngle=saved.perspectiveAngle
    bound.target=saved.target.copy();bound.eye=saved.eye.copy();bound.upVector=saved.upVector.copy()
    bound.isFitView=False;bound.isSmoothTransition=False;viewport.camera=bound
    viewport.refresh();actual=viewport.camera
    mismatch=(actual.cameraType!=saved.cameraType or actual.eye.distanceTo(saved.eye)>1e-7
              or actual.target.distanceTo(saved.target)>1e-7
              or max(abs(a-b) for a,b in zip(actual.upVector.asArray(),saved.upVector.asArray()))>1e-7)
    if saved.cameraType==adsk.core.CameraTypes.OrthographicCameraType:
        observed=actual.getExtents();expected=saved.getExtents()
        mismatch=mismatch or not observed[0] or max(abs(a-b) for a,b in zip(observed[1:],expected[1:]))>1e-7
    else:mismatch=mismatch or abs(actual.perspectiveAngle-saved.perspectiveAngle)>1e-7
    if mismatch:
        def record(camera):
            row={'type':str(camera.cameraType),'eye_cm':list(camera.eye.asArray()),
                 'target_cm':list(camera.target.asArray()),'up':list(camera.upVector.asArray())}
            if camera.cameraType==adsk.core.CameraTypes.OrthographicCameraType:row['extents_cm']=list(camera.getExtents())
            else:row['perspective_angle_rad']=camera.perspectiveAngle
            return row
        raise RuntimeError('CAMERA_RESTORATION_FAILED: '+json.dumps({'expected':record(saved),'observed':record(actual)}))


def capture(design,args,out):
    import adsk.core
    app=adsk.core.Application.get();viewport=app.activeViewport
    bodies=scoped_bodies(design,args['scope'],args.get('include_hidden',False))
    if not bodies:raise ValueError('No visible bodies in capture scope')
    original_camera=copy_camera(viewport.camera)
    original_visual_style=viewport.visualStyle
    occurrences=items(design.rootComponent.allOccurrences)
    visibility=[(o,o.isLightBulbOn) for o in occurrences]
    existing_sections=[(s,s.isLightBulbOn) for s in items(design.analyses.sectionAnalyses)]
    analysis_folder_visible=design.analyses.isLightBulbOn
    joint_visibility=[(c,c.isJointsFolderLightBulbOn) for c in items(design.allComponents)]
    body_visibility=[(b,b.isLightBulbOn) for b in bodies]
    folder_visibility=[(c,c.isBodiesFolderLightBulbOn) for c in items(design.allComponents)]
    sections=[];images=[]
    try:
        viewport.visualStyle=adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
        for s,visible in existing_sections:
            if visible:s.isLightBulbOn=False
        for c,visible in joint_visibility:
            if visible:c.isJointsFolderLightBulbOn=False
        if args.get('include_hidden',False):
            for c,visible in folder_visibility:
                if not visible:c.isBodiesFolderLightBulbOn=True
            for b,visible in body_visibility:
                if not visible:b.isLightBulbOn=True
        if args.get('isolate',False):
            paths={b.assemblyContext.fullPathName for b in bodies if b.assemblyContext}
            for o in occurrences:
                desired=any(p==o.fullPathName or p.startswith(o.fullPathName+'+') for p in paths)
                if o.isLightBulbOn!=desired:o.isLightBulbOn=desired
        boxes=[box_mm(b) for b in bodies]
        lo=[min(b[i] for b in boxes)/10 for i in range(3)]
        hi=[max(b[i+3] for b in boxes)/10 for i in range(3)]
        center=[(lo[i]+hi[i])/2 for i in range(3)];extent=max(hi[i]-lo[i] for i in range(3))
        orientations={'front':((0,-1,0),(0,0,1)),'back':((0,1,0),(0,0,1)),
            'left':((-1,0,0),(0,0,1)),'right':((1,0,0),(0,0,1)),
            'top':((0,0,1),(0,1,0)),'bottom':((0,0,-1),(0,-1,0)),
            'iso':((1,-1,1),(0,0,1))}
        for index,view in enumerate(args['views']):
            section=None
            if 'section' in view:
                spec=view['section'];root=design.rootComponent
                # A section's own light bulb does not override a hidden
                # Analyses folder. Otherwise captures silently show no cut.
                design.analyses.isLightBulbOn=True
                plane={'x':root.yZConstructionPlane,'y':root.xZConstructionPlane,'z':root.xYConstructionPlane}[spec['axis']]
                # xZ plane's native normal is not assumed to be +Y. The user
                # offset is a world coordinate; use the native plane normal.
                sign=getattr(plane.geometry.normal,spec['axis'])
                section=design.analyses.sectionAnalyses.add(design.analyses.sectionAnalyses.createInput(plane,spec['offset_mm']/10/sign))
                if not section:raise RuntimeError('Native section creation failed')
                sections.append(section);section.isLightBulbOn=True
                if not section.isVisible:
                    raise RuntimeError('Requested native section is not visible')
            camera=adsk.core.Camera.create()
            camera.cameraType=adsk.core.CameraTypes.OrthographicCameraType
            direction_xyz,up_xyz=orientations[view['orientation']]
            if 'azimuth_deg' in view:
                azimuth=math.radians(view['azimuth_deg'])
                cs,sn=math.cos(azimuth),math.sin(azimuth)
                direction_xyz=(direction_xyz[0]*cs-direction_xyz[1]*sn,
                    direction_xyz[0]*sn+direction_xyz[1]*cs,direction_xyz[2])
            direction=adsk.core.Vector3D.create(*direction_xyz);direction.normalize()
            up=adsk.core.Vector3D.create(*up_xyz)
            projection=direction.copy();projection.scaleBy(up.dotProduct(direction))
            up.subtract(projection)
            if not up.normalize():raise RuntimeError('Invalid camera up vector')
            direction.scaleBy(max(extent,1)*3)
            camera.target=adsk.core.Point3D.create(*center)
            eye=adsk.core.Point3D.create(*center);eye.translateBy(direction);camera.eye=eye
            camera.upVector=up
            side=max(math.sqrt(sum((hi[i]-lo[i])**2 for i in range(3)))*1.12,1)
            if not camera.setExtents(side*args.get('width',1600)/args.get('height',1200),side):
                raise RuntimeError('Native camera extents update failed')
            camera.isSmoothTransition=False
            viewport.camera=camera
            import adsk
            adsk.doEvents();viewport.refresh()
            # First assignment may initialize the viewport with its old scale.
            # Apply extents to the bound camera after that initialization.
            bound=viewport.camera
            bound.cameraType=adsk.core.CameraTypes.OrthographicCameraType
            if not bound.setExtents(side*args.get('width',1600)/args.get('height',1200),side):
                raise RuntimeError('Viewport rejected bound camera extents')
            bound.isSmoothTransition=False
            viewport.camera=bound
            adsk.doEvents();viewport.refresh()
            actual=viewport.camera
            if actual.eye.distanceTo(camera.eye)>1e-4 or actual.target.distanceTo(camera.target)>1e-4:
                raise RuntimeError('Viewport camera did not reach requested view')
            name=re.sub('[^A-Za-z0-9_-]','_',view['name'])[:80]
            path=out/f'{index:02d}-{name}.png'
            if path.exists():raise ValueError('Capture destination exists')
            if not viewport.saveAsImageFile(str(path),args.get('width',1600),args.get('height',1200)):
                raise RuntimeError('Native viewport image export failed')
            images.append({'path':str(path),'view':view,'bytes':path.stat().st_size,
                'visual_style':'shaded_with_visible_edges',
                'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                'camera':{'eye_cm':list(camera.eye.asArray()),'target_cm':list(camera.target.asArray()),'extents_cm':list(viewport.camera.getExtents())[1:]},
                'visual_review':'required: caller must open and examine this image'})
            if section:section.deleteMe();sections.remove(section)
    finally:
        for section in sections:
            if section.isValid:section.deleteMe()
        for occurrence,visible in visibility:
            if occurrence.isValid and occurrence.isLightBulbOn!=visible:occurrence.isLightBulbOn=visible
        for s,visible in existing_sections:
            if s.isValid and s.isLightBulbOn!=visible:s.isLightBulbOn=visible
        design.analyses.isLightBulbOn=analysis_folder_visible
        for c,visible in joint_visibility:
            if c.isValid and c.isJointsFolderLightBulbOn!=visible:c.isJointsFolderLightBulbOn=visible
        for b,visible in body_visibility:
            if b.isValid and b.isLightBulbOn!=visible:b.isLightBulbOn=visible
        for c,visible in folder_visibility:
            if c.isValid and c.isBodiesFolderLightBulbOn!=visible:c.isBodiesFolderLightBulbOn=visible
        viewport.visualStyle=original_visual_style
        restore_camera(viewport,original_camera)
    return {'images':images,'scope_body_count':len(bodies),'visual_inspection_completed':False}


def transform_difference(a,b):
    return max(abs(x-y) for x,y in zip(a,b))


def multiply_rotation(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose_rotation(a):return [list(row) for row in zip(*a)]


def rotation_frame(joint):
    def rotation(occurrence):
        values=occurrence.transform2.asArray()
        return [[values[4*i+j] for j in range(3)] for i in range(3)]
    one=rotation(joint.occurrenceOne);two=transpose_rotation(rotation(joint.occurrenceTwo))
    vector=joint.jointMotion.rotationAxisVector.asArray()
    axis=[sum(two[i][k]*vector[k] for k in range(3)) for i in range(3)]
    return multiply_rotation(two,one),axis


def frame_angle(before,after):
    rotation=multiply_rotation(after[0],transpose_rotation(before[0]));axis=before[1]
    sine=sum(axis[i]*v for i,v in enumerate((rotation[2][1]-rotation[1][2],rotation[0][2]-rotation[2][0],rotation[1][0]-rotation[0][1])))/2
    cosine=(sum(rotation[i][i] for i in range(3))-1)/2
    return math.degrees(math.atan2(sine,cosine))


def wrapped_degrees(value):return (value+180)%360-180


def occurrence_axis_angle(joint,datum):
    """Engineering angle from actual placed component axes, about joint axis.

    Drive Joints coordinates can start at zero in a saved nonzero arm pose.
    A caller must explicitly identify native component axes defining its datum.
    """
    rotation,normal=rotation_frame(joint)
    normal_length=math.sqrt(sum(v*v for v in normal))
    if normal_length<1e-12:raise ValueError('Joint datum has no rotation axis')
    normal=[v/normal_length for v in normal]
    moving=[row['xyz'.index(datum['output_axis'])] for row in rotation]
    fixed=[float(i=='xyz'.index(datum['base_axis'])) for i in range(3)]
    def projected(vector):
        dot=sum(a*b for a,b in zip(vector,normal))
        vector=[v-dot*n for v,n in zip(vector,normal)]
        length=math.sqrt(sum(v*v for v in vector))
        if length<1e-8:raise ValueError('Datum direction is parallel to the revolute axis')
        return [v/length for v in vector]
    moving=projected(moving);fixed=projected(fixed)
    cross=[fixed[1]*moving[2]-fixed[2]*moving[1],fixed[2]*moving[0]-fixed[0]*moving[2],fixed[0]*moving[1]-fixed[1]*moving[0]]
    return math.degrees(math.atan2(sum(a*b for a,b in zip(normal,cross)),sum(a*b for a,b in zip(fixed,moving))))


def rigid_delta(before,after):
    inverse=[0.0]*16;inverse[15]=1.0
    for i in range(3):
        for j in range(3):inverse[4*i+j]=before[4*j+i]
        inverse[4*i+3]=-sum(inverse[4*i+j]*before[4*j+3] for j in range(3))
    return [sum(after[4*i+k]*inverse[4*k+j] for k in range(4)) for i in range(4) for j in range(4)]


def check_motion(design,args,out,progress=None):
    import adsk.core
    app=adsk.core.Application.get()
    viewport=getattr(app,'activeViewport',None)
    original_camera=copy_camera(viewport.camera) if viewport else None
    root=design.rootComponent;occurrences=items(root.allOccurrences)
    original=[(o,list(o.transform2.asArray())) for o in occurrences]
    originals=[];driven=[]
    links=[]
    for c in items(design.allComponents):
        contexts=items(root.allOccurrencesByComponent(c)) if c!=root else []
        for collection in ('joints','asBuiltJoints'):
            for joint in items(getattr(c,collection)):
                if int(joint.jointMotion.jointType)==1:
                    if c!=root:
                        if len(contexts)!=1:raise ValueError('Revolute joint owner is multiply instanced; explicit workflow required')
                        joint=joint.createForAssemblyContext(contexts[0])
                    originals.append((joint,joint.jointMotion.rotationValue))
        for link in items(c.motionLinks):
            if link.isSuppressed:continue
            unit_one = 'rad' if int(link.jointOne.jointMotion.jointType) == 1 else 'cm'
            unit_two = 'rad' if int(link.jointTwo.jointMotion.jointType) == 1 else 'cm'
            one=design.unitsManager.evaluateExpression(link.valueOne.expression,unit_one)
            two=design.unitsManager.evaluateExpression(link.valueTwo.expression,unit_two)
            if abs(one)<1e-12:raise ValueError('Motion link has zero driving range')
            coordinate = lambda joint: (joint.jointMotion.rotationValue if int(joint.jointMotion.jointType) == 1 else joint.jointMotion.slideValue)
            links.append((link,coordinate(link.jointOne),coordinate(link.jointTwo),
                two/one*(-1 if link.isReversed else 1),unit_one,unit_two))
    for pose in args['poses']:
        for target in pose:
            joint=resolve(design,target['joint'])
            if not hasattr(joint,'jointMotion') or int(joint.jointMotion.jointType)!=1:
                raise ValueError('Motion requires a native revolute joint')
            if joint.isSuppressed:raise ValueError('Cannot drive a suppressed joint')
            if not any(joint==j for j in driven):driven.append(joint)
    rows=[];failed=[]
    captures=args.get('captures',[])
    if any(c['sample_index']>=len(args['poses']) for c in captures):
        raise ValueError('Capture sample index exceeds submitted pose count')
    collision_bodies=None;collision_revisions=None;collision_findings={}
    try:
        # Compute All regenerates design history and resets transient Drive
        # Joints coordinates. Regenerate before the sweep, then use the native
        # Drive Joints solver at each pose and read actual assembly transforms.
        if not design.computeAll():raise RuntimeError('Initial full design recompute failed')
        for index,pose in enumerate(args['poses']):
            sample_started=time.monotonic()
            previous={o.fullPathName:list(o.transform2.asArray()) for o in occurrences}
            joint_before=[]
            for joint,value in originals:
                frame=rotation_frame(joint) if hasattr(joint,'occurrenceTwo') and hasattr(joint.jointMotion,'rotationAxisVector') else None
                joint_before.append((joint,joint.jointMotion.rotationValue,frame))
            targets=[]
            for target in pose:
                joint=resolve(design,target['joint'])
                datum=target.get('datum');requested=target['angle_deg']
                coordinate=requested if datum is None else math.degrees(joint.jointMotion.rotationValue)+wrapped_degrees(requested-occurrence_axis_angle(joint,datum))
                # Nested-joint proxy setters can silently leave the assembly
                # stationary. Drive the definition, retain its placed proxy
                # for world-frame movement and motion-link readback.
                driver=(getattr(joint,'nativeObject',None) or joint) if args.get('drive_native_definition',True) else joint
                driver.jointMotion.rotationValue=math.radians(coordinate)
                targets.append((joint,coordinate,requested,datum))
            import adsk
            if hasattr(adsk,'doEvents'):adsk.doEvents()
            drive_seconds=time.monotonic()-sample_started
            moved=[o.fullPathName for o in occurrences if transform_difference(previous[o.fullPathName],o.transform2.asArray())>1e-7]
            row={'index':index,'targets':[{'joint':identity(j),'requested_deg':requested,
                 'observed_deg':occurrence_axis_angle(j,datum) if datum else math.degrees(j.jointMotion.rotationValue),
                 'datum':datum or 'joint_coordinate','requested_joint_coordinate_deg':coordinate,
                 'observed_joint_coordinate_deg':math.degrees(j.jointMotion.rotationValue),
                 'wrapped_target_error_deg':wrapped_degrees((occurrence_axis_angle(j,datum) if datum else math.degrees(j.jointMotion.rotationValue))-requested)}
                 for j,coordinate,requested,datum in targets],
                 'moved_occurrences':moved,'joint_angles_deg':[{'joint':j.name,'angle_deg':math.degrees(j.jointMotion.rotationValue)} for j,_ in originals]}
            for joint,angle,requested,datum in targets:
                if abs(wrapped_degrees(math.degrees(joint.jointMotion.rotationValue)-angle))>1e-5:
                    failed.append({'pose':index,'joint':joint.name,'reason':'requested joint angle did not survive recompute'})
                if datum and abs(wrapped_degrees(occurrence_axis_angle(joint,datum)-requested))>1e-5:
                    failed.append({'pose':index,'joint':joint.name,'reason':'actual occurrence angle did not reach declared engineering datum'})
                baseline=next(value for j,value in originals if j==joint)
                if abs(wrapped_degrees(math.degrees(joint.jointMotion.rotationValue-baseline)))>1e-5:
                    output=joint.occurrenceOne
                    base=next((t for o,t in original if o==output),None)
                    if base is None:raise RuntimeError('Output occurrence is absent from root assembly context: '+joint.name)
                    if transform_difference(base,output.transform2.asArray())<1e-7:
                        failed.append({'pose':index,'joint':joint.name,'reason':'angle changed without output occurrence movement'})
            row['motion_links']=[]
            for link,start_one,start_two,ratio,unit_one,unit_two in links:
                coordinate = lambda joint: (joint.jointMotion.rotationValue if int(joint.jointMotion.jointType) == 1 else joint.jointMotion.slideValue)
                delta_one=coordinate(link.jointOne)-start_one
                delta_two=coordinate(link.jointTwo)-start_two
                error_deg=math.degrees(delta_two-ratio*delta_one) if unit_two == 'rad' else (delta_two-ratio*delta_one)*10
                row['motion_links'].append({'name':link.name,'expected_output_per_input':ratio,
                    'input_delta':delta_one,'output_delta':delta_two,'input_unit':unit_one,'output_unit':unit_two,
                    'error':error_deg,'error_unit':'deg' if unit_two == 'rad' else 'mm'})
                if unit_one == unit_two == 'rad':
                    row['motion_links'][-1].update(input_delta_deg=math.degrees(delta_one),
                        output_delta_deg=math.degrees(delta_two),error_deg=error_deg)
                if abs(error_deg)>1e-5:failed.append({'pose':index,'link':link.name,'reason':'motion-link ratio or direction mismatch','error_deg':error_deg})
            if args.get('frame_occurrence_tokens'):
                row['world_frames']=[]
                for token_ in args['frame_occurrence_tokens']:
                    occurrence=resolve(design,{'entity_token':token_})
                    if occurrence.objectType!='adsk::fusion::Occurrence':raise ValueError('Frame witness requires an occurrence')
                    row['world_frames'].append({'occurrence':identity(occurrence),
                        'matrix_cm':list(occurrence.transform2.asArray())})
            row['measured_joint_rotations']=[]
            for joint,start,frame in joint_before:
                if frame is None:continue
                observed=frame_angle(frame,rotation_frame(joint))
                expected=math.degrees(joint.jointMotion.rotationValue-start)
                error=wrapped_degrees(observed-expected)
                row['measured_joint_rotations'].append({'joint':identity(joint),
                    'relative_occurrence_increment_deg':observed,'joint_coordinate_increment_deg':expected,
                    'wrapped_error_deg':error})
                if abs(error)>1e-4:failed.append({'pose':index,'joint':joint.name,
                    'reason':'occurrence rotation disagrees with joint coordinate','wrapped_error_deg':error})
            if args.get('measurements'):row['measurements']=measure(design,args['measurements'],args['scope'])
            if args.get('interference',False):
                if collision_bodies is None:
                    collision_bodies=scoped_bodies(design,args['scope'],args.get('include_hidden',False))
                    collision_bodies=[b for b in collision_bodies if b.isSolid]
                revisions=[b.revisionId for b in collision_bodies]
                deltas={o.fullPathName:rigid_delta(previous[o.fullPathName],o.transform2.asArray()) for o in occurrences}
                identity_matrix=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
                motions=[deltas[b.assemblyContext.fullPathName] if b.assemblyContext else identity_matrix for b in collision_bodies]
                groups=[];motion_groups=[]
                for delta in motions:
                    group=next((i for i,value in enumerate(groups) if transform_difference(value,delta)<1e-9),None)
                    if group is None:group=len(groups);groups.append(delta)
                    motion_groups.append(group)
                positions={id(body):i for i,body in enumerate(collision_bodies)}
                def changed(one,two):return motion_groups[positions[id(one)]]!=motion_groups[positions[id(two)]]
                full_check=collision_revisions is None or revisions!=collision_revisions
                if full_check:
                    collision_findings.clear()
                    checked=interference(design,collision_bodies,args)
                else:
                    collision_findings={pair:hit for pair,hit in collision_findings.items() if motion_groups[pair[0]]==motion_groups[pair[1]]}
                    checked=interference(design,collision_bodies,args,changed=changed)
                reused=len(collision_findings)
                for hit in checked['findings']:
                    pair=tuple(sorted(hit['scope_body_indices']));collision_findings[pair]=hit
                collision_revisions=revisions
                checked.update(findings=list(collision_findings.values()),
                    unresolved_count=sum(h['classification']=='unresolved_interference' for h in collision_findings.values()),
                    declared_scope_pair_count=len(collision_bodies)*(len(collision_bodies)-1)//2,
                    full_native_check=full_check,reused_rigid_pair_findings=reused,
                    reuse_basis='Unchanged native body revisions and equal measured rigid world-motion increments; relative geometry is unchanged. Transform tolerance 1e-9 (cm translation, dimensionless rotation).')
                row['interference']=checked
            for number,request in enumerate(captures):
                if request['sample_index']==index:
                    capture_path=out/('pose-%04d-capture-%02d'%(index,number))
                    capture_path.mkdir()
                    row.setdefault('captures',[]).append(capture(design,dict(args,
                        views=request['views'],isolate=request.get('isolate',False)),capture_path))
            rows.append(row)
            row['timing_s']={'drive_and_solve':drive_seconds,'total':time.monotonic()-sample_started}
            (out/'progress.json').write_text(json.dumps({'completed':index+1,'total':len(args['poses']),'latest':row},allow_nan=False))
            with (out/'samples.jsonl').open('a') as stream:
                stream.write(json.dumps(row,allow_nan=False)+'\n')
            if progress:progress(index+1,len(args['poses']))
            # Permit viewport/event processing during long declared sweeps.
            import adsk
            if hasattr(adsk,'doEvents'):adsk.doEvents()
    finally:
        try:
            # Drive only requested outputs back first; linked motor coordinates
            # follow the solver. Verify every revolute angle and occurrence.
            for joint in reversed(driven):
                driver=(getattr(joint,'nativeObject',None) or joint) if args.get('drive_native_definition',True) else joint
                driver.jointMotion.rotationValue=next(v for j,v in originals if j==joint)
            if not design.computeAll():raise RuntimeError('Recompute failed while restoring motion')
            angle_errors=[j.name for j,v in originals if abs(j.jointMotion.rotationValue-v)>1e-7]
            transform_errors=[o.fullPathName for o,t in original if transform_difference(t,o.transform2.asArray())>1e-6]
            if angle_errors or transform_errors:
                raise RuntimeError('MOTION_RESTORATION_FAILED: '+json.dumps({'joints':angle_errors,'occurrences':transform_errors}))
        finally:
            if original_camera:restore_camera(viewport,original_camera)
    payload={'source':{'lineage':args.get('lineage'),'state':args.get('expected_state')},
        'scope':args['scope'],'include_hidden':args.get('include_hidden',False),
        'units':{'distance':'mm','angle':'deg','overlap_volume':'mm3'},'samples':rows}
    samples_path=out/'samples.json'
    samples_path.write_text(json.dumps(payload,allow_nan=False))
    return {'sample_count':len(rows),'samples_path':str(samples_path),
        'samples_sha256':hashlib.sha256(samples_path.read_bytes()).hexdigest(),'motion_failures':failed,
        'recompute':'Compute All before sweep; each rotationValue assignment invokes native Drive Joints and its assembly solver; actual occurrence transforms are read after event processing.',
        'restored':True,'continuous_collision_proof':False,'physical_travel_qualified':False,
        'limitations':'Only the submitted poses and explicit geometry scope were tested. No physical harness, fit, load or continuous-path claim.'}


def execute(name,args,design,out,progress=None):
    out.mkdir(parents=True,exist_ok=False)
    if name=='fusion_inspect_geometry':result=inspect_geometry(design,args)
    elif name=='fusion_capture_views':result=capture(design,args,out)
    elif name=='fusion_measure_geometry':result={'measurements':measure(design,args['measurements'],args['scope'])}
    elif name=='fusion_check_interference':result=interference(design,scoped_bodies(design,args['scope'],args.get('include_hidden',False)),args)
    elif name=='fusion_check_motion':result=check_motion(design,args,out,progress)
    elif name=='fusion_trial_compact_placement':
        import importlib.util
        from policy import ROOT
        spec=importlib.util.spec_from_file_location('armothy_fold_clearance',ROOT/'CAD/UR_Coaxial/fold_clearance_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        result=module.place_compact_native(design,[resolve(design,{'entity_token':t}) for t in args['occurrence_tokens']])
    elif name=='fusion_trial_j5_service':
        import importlib.util,sys
        from policy import ROOT
        folder=ROOT/'CAD/UR_Coaxial'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j5_service',folder/'j5_service_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        result=module.preview(design,args,out)
    elif name=='fusion_trial_compact_wrist':
        import importlib.util
        from policy import ROOT
        spec=importlib.util.spec_from_file_location('armothy_fold_clearance',ROOT/'CAD/UR_Coaxial/fold_clearance_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        result=module.preview_compact_wrist(design,args,out)
    else:raise ValueError('Unsupported geometry operation')
    return result
