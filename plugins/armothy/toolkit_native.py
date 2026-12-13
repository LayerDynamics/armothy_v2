"""Allowlisted native installation and disposable qualification operations."""
import importlib.util
import hashlib
import json
import math
from pathlib import Path
import sys
import traceback
import xml.etree.ElementTree as ET

from policy import ROOT,diagnostic_path,runtime_path
from toolkit_inventory import native_entries,thread_sources,REPOSITORIES


def load_module(entry):
    folder=Path(entry['stage']);name='armothy_tool_'+entry['name'].replace('-','_')
    # Helpers can change while the entry point remains identical. Include the
    # complete maintained Python package before reusing its imported modules.
    source=b''.join(str(p.relative_to(folder)).encode()+b'\0'+p.read_bytes() for p in sorted(folder.rglob('*.py')))
    if entry['repository']=='Fusion360-Scripts':
        import importlib,fusion_camera_compat
        importlib.reload(fusion_camera_compat)
        source+=(ROOT/'plugins/armothy/fusion_camera_compat.py').read_bytes()
    revision=hashlib.sha256(source).hexdigest()
    if name in sys.modules:
        if getattr(sys.modules[name],'_armothy_revision',None)==revision:return sys.modules[name]
        for key in list(sys.modules):
            if key==name or key.startswith(name+'.'):del sys.modules[key]
    spec=importlib.util.spec_from_file_location(name,folder/(entry['name']+'.py'),submodule_search_locations=[str(folder)])
    module=importlib.util.module_from_spec(spec);sys.modules[name]=module
    try:spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(name,None);raise
    module._armothy_revision=revision
    return module


def register_or_status(action,names):
    import adsk.core,adsk.fusion
    app=adsk.core.Application.get();rows=[]
    for entry in native_entries():
        if names and entry['repository'] not in names and entry['name'] not in names:continue
        stage=Path(entry['stage'])
        if not stage.is_dir():raise ValueError('Run toolkit installer first: '+str(stage))
        script=app.scripts.itemByPath(str(stage))
        if not script and action in ('register','load'):script=app.scripts.addExisting(str(stage))
        if not script:
            rows.append(dict(entry,discovered=False));continue
        error=None
        if action=='load' and entry['kind']=='addin':
            # A repeat installation may change helper modules without changing
            # the registered entry path. Reload the actual Fusion add-in too.
            if script.isRunning:
                if not script.stop():raise RuntimeError('Fusion refused add-in stop: '+entry['name'])
            if not script.run(False):error='Fusion refused add-in start'
        rows.append(dict(entry,discovered=True,id=script.id,folder=script.folder,
            running=script.isRunning,is_addin=script.isAddIn,error=error))
    library_path=ROOT/'tools/Fusion360PrinterMaterials/FusionPrintingMaterials.adsklib'
    libraries=[app.materialLibraries.item(i) for i in range(app.materialLibraries.count)]
    library=next((x for x in libraries if x.name=='FusionPrintingMaterials'),None)
    if action in ('register','load'):
        library=app.materialLibraries.load(str(library_path)) or library
    materials=[library.materials.item(i).name for i in range(library.materials.count)] if library else []
    query=adsk.fusion.ThreadDataQuery.create(False);available=list(query.allThreadTypes)
    thread_rows=[]
    for path in thread_sources():
        root=ET.parse(path).getroot();name=root.findtext('Name')
        thread_rows.append({'source':str(path),'type':name,'available':name in available})
    return {'native_entries':rows,'materials':materials,'material_library_loaded':bool(library),
        'threads':thread_rows,'all_threads_available':all(row['available'] for row in thread_rows),
        'qualification':'Discovery/load only; fixture evidence is a separate gate.'}


def make_box(component,x,y,z,width=1,length=1,height=1):
    import adsk.core,adsk.fusion
    manager=adsk.fusion.TemporaryBRepManager.get()
    box=adsk.core.OrientedBoundingBox3D.create(adsk.core.Point3D.create(x+width/2,y+length/2,z+height/2),
        adsk.core.Vector3D.create(1,0,0),adsk.core.Vector3D.create(0,1,0),width,length,height)
    return component.bRepBodies.add(manager.createBox(box))


def geometry_fixture(app,out):
    import adsk.core,adsk.fusion
    import geometry
    original=app.activeDocument;doc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    try:
        design=adsk.fusion.Design.cast(app.activeProduct);design.designType=adsk.fusion.DesignTypes.DirectDesignType
        root=design.rootComponent
        a=make_box(root,0,0,0);a.name='outer 10mm cube'
        b=make_box(root,.5,0,0);b.name='known 500mm3 overlap'
        c=make_box(root,3,0,0);c.name='known 20mm gap from outer'
        hidden=make_box(root,.3,.3,.3,.2,.2,.2);hidden.name='hidden internal 8mm3 overlap'
        assigned_material=None
        for index in range(app.materialLibraries.count):
            material=app.materialLibraries.item(index).materials.itemByName('Printed PLA Plastic')
            if material:
                a.material=material;assigned_material=a.material.name;break
        if assigned_material!='Printed PLA Plastic':raise RuntimeError('Installed printed material cannot be selected on native geometry')
        tests=geometry.interference(design,[a,b,c,hidden],{})
        volumes=sorted(round(row['volume_mm3'],5) for row in tests['findings'])
        if volumes!=[8.0,500.0]:raise RuntimeError('Unexpected native overlap volumes '+str(volumes))
        contact={'one':{'entity_token':a.entityToken},'two':{'entity_token':hidden.entityToken},
            'reason':'Deliberate fixture containment region',
            'allowed_overlap_region':{'frame':{'entity_token':a.entityToken},'minimum_mm':[3,3,3],
                'maximum_mm':[5,5,5],'local_transform_mm':[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}}
        accepted_region=geometry.interference(design,[a,hidden],{'intended_contacts':[contact]})
        if accepted_region['findings'][0]['classification']!='intended_contact':
            raise RuntimeError('Exact contained contact region was not accepted')
        contact=dict(contact,allowed_overlap_region=dict(contact['allowed_overlap_region'],minimum_mm=[3.5,3,3]))
        rejected_region=geometry.interference(design,[a,hidden],{'intended_contacts':[contact]})
        proof=rejected_region['findings'][0]
        if proof['classification']!='unresolved_interference' or abs(proof['allowed_region_check']['outside_volume_mm3']-2)>1e-6:
            raise RuntimeError('Contact outside its declared native region was not refused')
        measurements=geometry.measure(design,[{'kind':'distance','one':{'entity_token':a.entityToken},'two':{'entity_token':c.entityToken}}])
        if abs(measurements[0]['value']-20)>1e-6:raise RuntimeError('Wrong native gap units')
        app.activeViewport.fit();adsk.doEvents();app.activeViewport.refresh()
        captures=geometry.capture(design,{'scope':{'root_component':True},'views':[
            {'name':'known-defects','orientation':'iso'},
            {'name':'internal-defect','orientation':'front','section':{'axis':'z','offset_mm':4}}]},out)
        # Two placements of one component must never be silently resolved to
        # the first occurrence. Native interference results sometimes lose that
        # context, so also test exact attribution to the two placed copies.
        first=root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        first.component.name='repeated-definition';shared=make_box(first.component,6,0,0)
        shift=adsk.core.Matrix3D.create();shift.translation=adsk.core.Vector3D.create(.5,0,0)
        second=root.occurrences.addExistingComponent(first.component,shift)
        try:geometry.resolve(design,{'entity_token':shared.entityToken})
        except ValueError as error:
            if 'ENTITY_NOT_UNIQUE' not in str(error):raise
        else:raise RuntimeError('Repeated native body definition was accepted without occurrence context')
        contextual=geometry.resolve(design,{'entity_token':shared.entityToken,'occurrence_token':second.entityToken})
        if contextual.assemblyContext!=second:raise RuntimeError('Repeated body resolved in the wrong occurrence')
        repeated=geometry.interference(design,[first.bRepBodies.item(0),second.bRepBodies.item(0)],{})
        if len(repeated['findings'])!=1 or abs(repeated['findings'][0]['volume_mm3']-500)>1e-5:
            raise RuntimeError('Repeated occurrence overlap attribution failed')
        actual={repeated['findings'][0][key]['occurrence'] for key in ('one','two')}
        if actual!={first.fullPathName,second.fullPathName}:raise RuntimeError('Repeated occurrence result lost assembly context')
        congruence=geometry.inspect_geometry(design,{'scope':{'entity_tokens':[first.entityToken,second.entityToken]},
            'equivalence_pairs':[{'one':{'entity_token':shared.entityToken,'occurrence_token':first.entityToken},
                'two':{'entity_token':shared.entityToken,'occurrence_token':second.entityToken}}]})['equivalence_comparisons'][0]
        if not congruence['congruent']:raise RuntimeError('Identical native solids at different placements failed congruence')
        # Force an error after native section creation and visibility changes.
        # The complete finally path must restore display state on that failure.
        before_camera=geometry.copy_camera(app.activeViewport.camera)
        before_visibility=[(o,o.isLightBulbOn) for o in geometry.items(root.allOccurrences)]
        section_count=design.analyses.sectionAnalyses.count
        try:
            geometry.capture(design,{'scope':{'entity_tokens':[first.entityToken]},'isolate':True,
                'views':[{'name':'injected-failed-capture','orientation':'deliberate-invalid-fixture',
                          'section':{'axis':'z','offset_mm':4}}]},out)
        except KeyError:pass
        else:raise RuntimeError('Capture failure injection did not fail')
        after_camera=app.activeViewport.camera
        if design.analyses.sectionAnalyses.count!=section_count or any(o.isLightBulbOn!=v for o,v in before_visibility):
            raise RuntimeError('Failed native capture did not restore sections/visibility')
        if before_camera.eye.distanceTo(after_camera.eye)>1e-7 or before_camera.target.distanceTo(after_camera.target)>1e-7:
            raise RuntimeError('Failed native capture did not restore camera')
        return {'passed':True,'interference':tests,'measurements':measurements,'captures':captures,'selected_material':assigned_material,
            'repeated_instances':{'ambiguous_definition_refused':True,'contextual_overlap':repeated},
            'placed_solid_congruence':congruence,
            'failed_capture_restored':True,
            'contact_regions':{'contained':accepted_region,'outside_refused':rejected_region},
            'qualification':'Known native overlap, hidden internal defect and mm clearance; images still require visual review.'}
    finally:
        doc.close(False);original.activate()


def qualify(app,names,key,skip_version=False):
    out=diagnostic_path('qualification/'+key);out.mkdir(parents=True,exist_ok=False)
    result={'repositories':{},'geometry':None}
    try:
        geometry_out=out/'geometry';geometry_out.mkdir()
        result['geometry']=geometry_fixture(app,geometry_out)
    except Exception as error:
        result['geometry']={'passed':False,'error':str(error),'traceback':traceback.format_exc()}
    for entry in native_entries():
        if names and entry['repository'] not in names and entry['name'] not in names:continue
        if skip_version and entry['name']=='Design-Version-Timelapse':continue
        row={'entry':entry['name'],'passed':False}
        try:
            module=load_module(entry)
            row.update(imported=True,run_callable=callable(getattr(module,'run',None)))
            if entry['kind']=='addin':
                script=app.scripts.itemByPath(entry['stage'])
                row['running']=bool(script and script.isRunning)
            # Helpers perform real work on disposable geometry, not the robot.
            if entry['name']=='ChangeComparer_Python':
                import adsk.core,adsk.fusion
                original=app.activeDocument;doc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
                try:
                    design=adsk.fusion.Design.cast(app.activeProduct);design.designType=adsk.fusion.DesignTypes.DirectDesignType
                    make_box(design.rootComponent,0,0,0);app.activeViewport.fit()
                    first=out/'compare-before.png';module.saveImage(str(first))
                    make_box(design.rootComponent,1,0,0);module.restoreCamera(module.snapshotCamera)
                    second=out/'compare-after.png';module.saveImage(str(second))
                    row.update(passed=first.stat().st_size>0 and second.stat().st_size>0,images=[str(first),str(second)])
                finally:doc.close(False);original.activate()
            elif entry['name']=='fusion_joint_diagnostics':
                design=__import__('adsk.fusion',fromlist=['Design']).Design.cast(app.activeProduct)
                report=module.collect_report(app,design);path=out/'native-joint-diagnostics.json'
                path.write_text(json.dumps(report));row.update(passed=True,report=str(path))
                import toolkit_fixtures
                fault_out=out/'grounded-output-fault';fault_out.mkdir()
                try:row['native_motion_fault']=toolkit_fixtures.grounded_output_fault(app,fault_out)
                except Exception:row['native_motion_fault']={'passed':False,'error':traceback.format_exc()}
            else:
                import toolkit_fixtures
                row.update(toolkit_fixtures.execute(app,module,entry,out))
        except Exception as error:row.update(error=str(error),traceback=traceback.format_exc())
        result['repositories'].setdefault(entry['repository'],[]).append(row)
    result['evidence']=str(out)
    (out/'result.json').write_text(json.dumps(result,indent=2))
    return result


def qualify_async(args,done,failed):
    """Release Fusion's event callback while disposable cloud saves complete."""
    import adsk.core
    import toolkit_fixtures
    import geometry
    app=adsk.core.Application.get();original=app.activeDocument
    original_camera=geometry.copy_camera(app.activeViewport.camera)
    names=args.get('names',[]);key=args['operation_id']
    allowed=set(REPOSITORIES)|{entry['name'] for entry in native_entries()}|{'J2-608-cheek','J2-hub-core','J2-608-hardware','J2-intermediate-lip-repair','J2-intermediate-shaft'}
    if set(names)-allowed:raise ValueError('Unknown toolkit entries: '+str(set(names)-allowed))
    if names==['J2-608-cheek']:
        try:
            out=diagnostic_path('qualification/'+key+'/j2-608-cheek')
            result=toolkit_fixtures.j2_608_cheek_fixture(app,out)
            original.activate()
            geometry.restore_camera(app.activeViewport,original_camera)
            done(result)
        except Exception:failed(traceback.format_exc())
        return
    if names==['J2-hub-core']:
        try:
            out=diagnostic_path('qualification/'+key+'/j2-hub-core')
            result=toolkit_fixtures.j2_hub_core_fixture(app,out)
            original.activate()
            geometry.restore_camera(app.activeViewport,original_camera)
            done(result)
        except Exception:failed(traceback.format_exc())
        return
    if names==['J2-608-hardware']:
        try:
            out=diagnostic_path('qualification/'+key+'/j2-608-hardware')
            result=toolkit_fixtures.j2_608_hardware_fixture(app,out)
            done(result)
        except Exception:failed(traceback.format_exc())
        return
    if names==['J2-intermediate-lip-repair']:
        try:
            out=diagnostic_path('qualification/'+key+'/j2-intermediate-lip-repair')
            result=toolkit_fixtures.j2_intermediate_lip_repair_fixture(app,out)
            done(result)
        except Exception:failed(traceback.format_exc())
        return
    if names==['J2-intermediate-shaft']:
        try:
            out=diagnostic_path('qualification/'+key+'/j2-intermediate-shaft')
            result=toolkit_fixtures.j2_intermediate_shaft_fixture(app,out)
            done(result)
        except Exception:failed(traceback.format_exc())
        return
    result=qualify(app,names,key,skip_version=True)
    selected=not names or 'Fusion360-Scripts' in names or 'Design-Version-Timelapse' in names
    def finish(row=None):
        try:
            original.activate()
            if app.activeDocument!=original:raise RuntimeError('Original Armothy document could not be reactivated')
            geometry.restore_camera(app.activeViewport,original_camera)
            result['source_camera_restored']=True
            if row:result['repositories'].setdefault('Fusion360-Scripts',[]).append(row)
            (Path(result['evidence'])/'result.json').write_text(json.dumps(result,indent=2))
            done(result)
        except Exception:failed(traceback.format_exc())
    if not selected:finish();return
    entry=next(e for e in native_entries() if e['name']=='Design-Version-Timelapse')
    try:
        module=load_module(entry)
        finish(toolkit_fixtures.version_existing_history(app,module,Path(result['evidence'])))
    except Exception:finish({'entry':entry['name'],'passed':False,'traceback':traceback.format_exc()})


def execute(args):
    if args['action']=='export_simulation':
        from simulation_export import export_simulation
        return export_simulation(args)
    import adsk.core
    names=args.get('names',[])
    allowed=set(REPOSITORIES)|{entry['name'] for entry in native_entries()}|{'J2-608-cheek','J2-hub-core','J2-608-hardware','J2-intermediate-lip-repair','J2-intermediate-shaft'}
    if set(names)-allowed:raise ValueError('Unknown toolkit entries: '+str(set(names)-allowed))
    app=adsk.core.Application.get()
    if args['action']=='qualify' and names==['J2-608-cheek']:
        import toolkit_fixtures
        out=diagnostic_path('qualification/'+args['operation_id']+'/j2-608-cheek')
        return toolkit_fixtures.j2_608_cheek_fixture(app,out)
    if args['action']=='qualify' and names==['J2-hub-core']:
        import toolkit_fixtures
        out=diagnostic_path('qualification/'+args['operation_id']+'/j2-hub-core')
        return toolkit_fixtures.j2_hub_core_fixture(app,out)
    if args['action']=='qualify' and names==['J2-608-hardware']:
        import toolkit_fixtures
        out=diagnostic_path('qualification/'+args['operation_id']+'/j2-608-hardware')
        return toolkit_fixtures.j2_608_hardware_fixture(app,out)
    if args['action']=='qualify' and names==['J2-intermediate-lip-repair']:
        import toolkit_fixtures
        out=diagnostic_path('qualification/'+args['operation_id']+'/j2-intermediate-lip-repair')
        return toolkit_fixtures.j2_intermediate_lip_repair_fixture(app,out)
    if args['action']=='qualify' and names==['J2-intermediate-shaft']:
        import toolkit_fixtures
        out=diagnostic_path('qualification/'+args['operation_id']+'/j2-intermediate-shaft')
        return toolkit_fixtures.j2_intermediate_shaft_fixture(app,out)
    if args['action']=='export_guide':
        out=diagnostic_path('assembly-guide/'+args['operation_id']+'/export')
        if out.exists():raise ValueError('Guide export destination already exists')
        script=ROOT/'tools/assembly-guide/skills/fusion-assembly-guide/scripts/fusion_export.py'
        parameters={'out_dir':str(out),'quality':.5,'tri_cap':5000,'mesh':True,'step':False}
        source=script.read_text().replace('__PARAMS__',json.dumps(parameters))
        namespace={'__name__':'__armothy_assembly_export__','__file__':str(script)}
        exec(compile(source,str(script),'exec'),namespace)
        if not (out/'assembly.json').is_file():namespace['run']('')
        meta=json.loads((out/'assembly.json').read_text())
        if meta.get('transformMaxErrorMm',0)>.001:raise RuntimeError('Guide export world transforms do not agree')
        return {'export':str(out),'parts':len(meta['parts']),'instances':len(meta['instances']),
            'units':meta['units'],'geometry_source':'native Fusion tessellation',
            'limitations':'Preview meshes are simplified; use native BRep for dimensional and interference acceptance.'}
    if args['action']=='qualify':return qualify(app,names,args['operation_id'])
    return register_or_status(args['action'],names)
