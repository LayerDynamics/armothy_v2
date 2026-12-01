"""Native acceptance cases for fixed installed tools, never caller code."""
import importlib
import json
import math
from pathlib import Path
import time
import types
import uuid
import xml.etree.ElementTree as ET

import adsk.core,adsk.fusion


class Proxy:
    def __init__(self,wrapped,**overrides):
        object.__setattr__(self,'wrapped',wrapped)
        object.__setattr__(self,'overrides',overrides)
    def __getattr__(self,name):return self.overrides[name] if name in self.overrides else getattr(self.wrapped,name)
    def __setattr__(self,name,value):
        if name in self.overrides:self.overrides[name]=value
        else:setattr(self.wrapped,name,value)


def new_fixture(app):
    original=app.activeDocument
    document=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design=adsk.fusion.Design.cast(app.activeProduct)
    design.designType=adsk.fusion.DesignTypes.ParametricDesignType
    return original,document,design


def j2_608_cheek_fixture(app,out):
    """Qualify the fixed J2 cheek generator in an unsaved native document."""
    import importlib.util,sys
    from policy import ROOT
    out.mkdir(parents=True,exist_ok=False)
    original,document,design=new_fixture(app)
    try:
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_608_fixture',
                                                  folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=design.rootComponent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        parent.component.name='Segment - shoulder and upper arm'
        housing=parent.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        housing.component.name='230 Bearing housing right'
        parametric_box(housing.component,1,1,1)
        result=module.apply(design,parent,housing)
        if not design.computeAll():raise RuntimeError('J2 cheek fixture did not recompute')
        if len(result['parts'])!=4 or any(row['volume_mm3']<=0 for row in result['parts']):
            raise RuntimeError('J2 cheek fixture did not create four solid parts')
        housing.isLightBulbOn=False
        for child in parent.component.occurrences:
            if child!=housing:child.isLightBulbOn=True
        app.activeViewport.fit()
        image=out/'j2-608-cheeks.png'
        if not app.activeViewport.saveAsImageFile(str(image),1600,1200):
            raise RuntimeError('J2 cheek fixture image could not be captured')
        result.update(passed=True,image=str(image),fixture='unsaved native Fusion document',
                      canonical_design_changed=False)
        (out/'result.json').write_text(json.dumps(result,indent=2))
        return result
    finally:
        if not document.close(False):raise RuntimeError('J2 cheek fixture close refused')
        original.activate()


def j2_hub_core_fixture(app,out):
    """Check the moving-hub feature sequence in an unsaved Fusion fixture."""
    import importlib.util,sys
    from policy import ROOT
    out.mkdir(parents=True,exist_ok=False)
    original,document,design=new_fixture(app)
    try:
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_hub_fixture',
                                                  folder/'hub_core_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent_pose=adsk.core.Matrix3D.create()
        parent_pose.translation=adsk.core.Vector3D.create(0,0,12)
        parent=design.rootComponent.occurrences.addNewComponent(parent_pose)
        parent.component.name='Segment - shoulder and upper arm'
        pose=adsk.core.Matrix3D.create()
        pose.setToRotation(math.radians(30),adsk.core.Vector3D.create(0,1,0),
                           adsk.core.Point3D.create(0,0,0))
        reference=parent.component.occurrences.addNewComponent(pose)
        reference.component.name='200 Integral rotating hub and BOTH inner raceways'
        parametric_box(reference.component,1,1,1)
        paths={child.fullPathName:child for child in design.rootComponent.allOccurrences}
        parent_proxy=paths['Segment - shoulder and upper arm:1']
        reference_proxy=paths['Segment - shoulder and upper arm:1+200 Integral rotating hub and BOTH inner raceways:1']
        # Build the same incorrect local placement as the unsaved v49 hub.
        wrong=parent.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        wrong.component.name='J2 16 to 1 moving hub core'
        module.build(wrong.component)
        reference_native=reference_proxy.nativeObject or reference_proxy
        wrong_input=parent.component.asBuiltJoints.createInput(wrong,reference_native,None)
        wrong_input.setAsRigidJointMotion()
        wrong_joint=parent.component.asBuiltJoints.add(wrong_input)
        wrong_joint.name='J2 hub core follows native pitch datum'
        wrong.isLightBulbOn=False
        if not design.computeAll():raise RuntimeError('Wrong-pose fixture did not recompute')
        core_proxy=next(child for child in design.rootComponent.allOccurrences
                        if child.fullPathName.endswith('J2 16 to 1 moving hub core:1'))
        if all(abs(a-b)<=1e-7 for a,b in zip(core_proxy.transform2.asArray(),
                                              reference_proxy.transform2.asArray())):
            raise RuntimeError('Wrong-pose fixture did not reproduce the error: '+repr({
                'after_joint':list(core_proxy.transform2.asArray()),
                'reference':list(reference_proxy.transform2.asArray())}))
        result=module.repair_pose(design,parent_proxy,core_proxy,reference_proxy)
        core_proxy=next(child for child in design.rootComponent.allOccurrences
                        if child.component.name=='J2 16 to 1 moving hub core')
        if any(abs(a-b)>1e-7 for a,b in zip(core_proxy.transform2.asArray(),
                                              reference_proxy.transform2.asArray())):
            raise RuntimeError('J2 repair fixture did not align after recompute')
        if result['replacement']['volume_mm3']<=0:raise RuntimeError('J2 hub fixture is empty')
        reference.isLightBulbOn=False
        for child in parent.component.occurrences:
            if child!=reference:child.isLightBulbOn=True
        app.activeViewport.fit()
        image=out/'j2-hub-core.png'
        if not app.activeViewport.saveAsImageFile(str(image),1600,1200):
            raise RuntimeError('J2 hub fixture image could not be captured')
        result.update(passed=True,image=str(image),fixture='unsaved native Fusion document',
                      canonical_design_changed=False)
        (out/'result.json').write_text(json.dumps(result,indent=2))
        return result
    finally:
        if not document.close(False):raise RuntimeError('J2 hub fixture close refused')
        original.activate()


def j2_608_hardware_fixture(app,out):
    """Qualify six bearing hardware references in a disposable Fusion design."""
    import importlib.util,sys
    from policy import ROOT
    out.mkdir(parents=True,exist_ok=False)
    original,document,design=new_fixture(app)
    try:
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_608_hardware_fixture',
                                                  folder/'bearing_hardware_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=design.rootComponent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        parent.component.name='Segment - shoulder and upper arm'
        housing=parent.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        housing.component.name='230 Bearing housing right'
        parametric_box(housing.component,1,1,1)
        result=module.apply(design,parent,housing)
        if not design.computeAll():raise RuntimeError('J2 bearing hardware fixture did not recompute')
        if len(result['references'])!=6 or any(row['volume_mm3']<=0 for row in result['references']):
            raise RuntimeError('J2 hardware fixture did not create six solid 608 rings')
        housing.isLightBulbOn=False
        for child in parent.component.occurrences:
            if child!=housing:child.isLightBulbOn=True
        app.activeViewport.fit()
        image=out/'j2-608-hardware.png'
        if not app.activeViewport.saveAsImageFile(str(image),1600,1200):
            raise RuntimeError('J2 bearing hardware fixture image could not be captured')
        result.update(passed=True,image=str(image),fixture='unsaved native Fusion document',
                      canonical_design_changed=False)
        (out/'result.json').write_text(json.dumps(result,indent=2))
        return result
    finally:
        if not document.close(False):raise RuntimeError('J2 hardware fixture close refused')
        original.activate()


def j2_intermediate_lip_repair_fixture(app,out):
    """Reproduce and repair the old 8.3 mm intermediate passage natively."""
    import importlib.util,sys
    from policy import ROOT
    out.mkdir(parents=True,exist_ok=False)
    original,document,design=new_fixture(app)
    try:
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_lip_repair_fixture',
                                                  folder/'bearing_cheek_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent=design.rootComponent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        parent.component.name='Segment - shoulder and upper arm'
        housing=parent.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        housing.component.name='230 Bearing housing right'
        parametric_box(housing.component,1,1,1)
        true_hole=module._axis_hole
        def old_hole(component,x,z,y0,length,radius,name):
            if name=='Intermediate bearing inboard lip aperture':
                radius,name=4.15,'Intermediate printed journal clearance'
            return true_hole(component,x,z,y0,length,radius,name)
        module._axis_hole=old_hole
        try:module.apply(design,parent,housing)
        finally:module._axis_hole=true_hole
        paths={child.component.name:child for child in parent.component.occurrences}
        result=module.repair_intermediate_lips(design,parent,
            paths['J2 608 left bearing cheek'],paths['J2 608 right bearing cheek'],housing)
        if len(result['cheeks'])!=2 or any(row['bore_diameter_mm']!=19.8
                                            for row in result['cheeks']):
            raise RuntimeError('Intermediate passage repair fixture failed readback')
        housing.isLightBulbOn=False
        for child in parent.component.occurrences:
            if child!=housing:child.isLightBulbOn=True
        app.activeViewport.fit()
        image=out/'j2-intermediate-lips.png'
        if not app.activeViewport.saveAsImageFile(str(image),1600,1200):
            raise RuntimeError('J2 intermediate lip image could not be captured')
        result.update(passed=True,image=str(image),fixture='unsaved native Fusion document',
                      canonical_design_changed=False)
        (out/'result.json').write_text(json.dumps(result,indent=2))
        return result
    finally:
        if not document.close(False):raise RuntimeError('J2 intermediate lip fixture close refused')
        original.activate()


def j2_intermediate_shaft_fixture(app,out):
    """Check the two printed halves and true off-axis revolute motion."""
    import importlib.util,sys
    from policy import ROOT
    out.mkdir(parents=True,exist_ok=False)
    original,document,design=new_fixture(app)
    try:
        folder=ROOT/'CAD/J2_Shoulder'
        if str(folder) not in sys.path:sys.path.insert(0,str(folder))
        spec=importlib.util.spec_from_file_location('armothy_j2_intermediate_shaft_fixture',
                                                  folder/'intermediate_shaft_native.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        parent_pose=adsk.core.Matrix3D.create()
        parent_pose.translation=adsk.core.Vector3D.create(0,0,12)
        parent=design.rootComponent.occurrences.addNewComponent(parent_pose)
        parent.component.name='Segment - shoulder and upper arm'
        housing=parent.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        housing.component.name='230 Bearing housing right'
        parametric_box(housing.component,1,1,1)
        result=module.apply(design,parent,housing)
        if not design.computeAll():raise RuntimeError('Intermediate shaft fixture did not recompute')
        if len(result['parts'])!=2 or any(row['volume_mm3']<=0 for row in result['parts']):
            raise RuntimeError('Intermediate shaft fixture did not create two solids')
        joint=next(j for j in parent.component.asBuiltJoints
                   if j.name=='J2 intermediate shaft revolute in 608 pair')
        def poses():
            found={child.component.name:list(child.transform2.asArray())
                   for child in design.rootComponent.allOccurrences
                   if child.component.name in ('J2 intermediate shaft left half',
                                               'J2 intermediate shaft right half')}
            if len(found)!=2:raise RuntimeError('Intermediate shaft occurrence readback failed')
            return found
        start=poses()
        joint.jointMotion.rotationValue=math.radians(30)
        adsk.doEvents()
        moved=poses()
        for name in start:
            if any(abs(start[name][i]-moved[name][i])>1e-6 for i in (3,7,11)):
                raise RuntimeError('Intermediate shaft rotated around wrong axis location: '+repr((start,moved)))
            if all(abs(start[name][i]-moved[name][i])<1e-6 for i in (0,2,8,10)):
                raise RuntimeError('Intermediate shaft occurrence did not rotate: '+repr({
                    'start':start,'moved':moved,
                    'joint_coordinate':joint.jointMotion.rotationValue}))
        if any(abs(a-b)>1e-6 for a,b in zip(*moved.values())):
            raise RuntimeError('Intermediate shaft halves did not move together')
        joint.jointMotion.rotationValue=0
        adsk.doEvents()
        if not design.computeAll():raise RuntimeError('Intermediate shaft restore failed')
        restored=poses()
        if any(abs(a-b)>1e-6 for name in start for a,b in zip(start[name],restored[name])):
            raise RuntimeError('Intermediate shaft fixture pose did not restore')
        housing.isLightBulbOn=False
        for child in parent.component.occurrences:
            if child!=housing:child.isLightBulbOn=True
        app.activeViewport.fit()
        image=out/'j2-intermediate-shaft.png'
        if not app.activeViewport.saveAsImageFile(str(image),1600,1200):
            raise RuntimeError('Intermediate shaft fixture image could not be captured')
        result.update(passed=True,image=str(image),fixture='unsaved native Fusion document',
                      canonical_design_changed=False,motion_test_deg=30,
                      motion_restored=True)
        (out/'result.json').write_text(json.dumps(result,indent=2))
        return result
    finally:
        if not document.close(False):raise RuntimeError('Intermediate shaft fixture close refused')
        original.activate()


def parametric_box(component,width=2,length=2,height=1):
    sketch=component.sketches.add(component.xYConstructionPlane)
    sketch.sketchCurves.sketchLines.addTwoPointRectangle(adsk.core.Point3D.create(0,0,0),adsk.core.Point3D.create(width,length,0))
    feature=component.features.extrudeFeatures.addSimple(sketch.profiles.item(0),adsk.core.ValueInput.createByReal(height),adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    return feature


def robot_fixture(app):
    original,document,design=new_fixture(app);root=design.rootComponent
    base=root.occurrences.addNewComponent(adsk.core.Matrix3D.create());base.component.name='base_link'
    arm=root.occurrences.addNewComponent(adsk.core.Matrix3D.create());arm.component.name='arm_link'
    parametric_box(base.component,1,1,1);parametric_box(arm.component,3,1,1)
    base.isGrounded=True
    a=adsk.fusion.JointGeometry.createByPoint(arm.bRepBodies.item(0).vertices.item(0))
    b=adsk.fusion.JointGeometry.createByPoint(base.bRepBodies.item(0).vertices.item(0))
    joint_input=root.joints.createInput(a,b)
    joint_input.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    joint=root.joints.add(joint_input);joint.name='fixture_revolute'
    return original,document,design,joint


def exporter(app,module,entry,out):
    original,document,design,joint=robot_fixture(app)
    messages=[];old_adsk=module.adsk;old_dialog=module.utils.file_dialog
    try:
        target=out/entry['name'];target.mkdir()
        module.utils.file_dialog=lambda ui:str(target)
        module.adsk=Proxy(adsk,core=Proxy(adsk.core,Application=types.SimpleNamespace(get=lambda:Proxy(app,userInterface=Proxy(app.userInterface,messageBox=lambda message,*a:messages.append(message))))))
        module.run(None)
        xml=list(target.rglob('*.xacro'))+list(target.rglob('*.urdf'))
        if not xml:raise RuntimeError('Exporter wrote no robot XML: '+repr(messages))
        parsed=[ET.parse(path) for path in xml]
        joints=[j for tree in parsed for j in tree.findall('.//joint') if j.attrib.get('type') in ('revolute','continuous')]
        if not joints:raise RuntimeError('Exporter omitted articulated joint: '+repr(messages))
        meshes=list(target.rglob('*.stl'))
        if len(meshes)<2:raise RuntimeError('Exporter omitted link meshes: '+repr(messages))
        references=[node.attrib['filename'] for tree in parsed for node in tree.findall('.//mesh')]
        missing=[ref for ref in references if not any(path.name==Path(ref).name for path in meshes)]
        if missing:raise RuntimeError('Missing referenced meshes: '+repr(missing))
        return {'passed':True,'xml':[str(path) for path in xml],'meshes':[str(path) for path in meshes],
            'joints':len(joints),'mesh_references_resolved':True,'messages':messages,
            'units':'exported mesh and XML units require independent numerical readback'}
    finally:
        module.adsk=old_adsk;module.utils.file_dialog=old_dialog
        document.close(False);original.activate()


def grounded_output_fault(app,out):
    """Try an actual overconstrained native joint; retain what Fusion does.

    Success requires observing the specific angle-without-output failure. A
    solver refusal is useful evidence but does not qualify that failure case.
    """
    import geometry
    original,document,design,joint=robot_fixture(app)
    try:
        joint.occurrenceOne.isGrounded=True
        if not design.computeAll():raise RuntimeError('Grounded-output fixture did not recompute')
        result=geometry.check_motion(design,{'scope':{'root_component':True},
            'poses':[[{'joint':{'entity_token':joint.entityToken},'angle_deg':10}]]},out)
        detected=any(f['reason']=='angle changed without output occurrence movement' for f in result['motion_failures'])
        if detected:return dict(passed=True,construction='Both native joint occurrences grounded',result=result)
        # Current Fusion correctly refuses this overconstrained command. Test
        # the distinct stale-coordinate failure by injecting only that faulty
        # interface; occurrences, geometry, frames and recompute remain native.
        # Do not misreport the injected coordinate as observed Fusion behavior.
        class FaultyCoordinate:
            rotationValue=0.0
            def __getattr__(self,name):return getattr(joint.jointMotion,name)
        fault=Proxy(joint,jointMotion=FaultyCoordinate())
        resolve=geometry.resolve;items=geometry.items
        def resolved(design,selector):
            entity=resolve(design,selector)
            return fault if entity.objectType==joint.objectType and entity==joint else entity
        def fixture_items(collection):
            return [fault if row.objectType==joint.objectType and row==joint else row for row in items(collection)]
        injected=out/'injected-coordinate';injected.mkdir()
        try:
            geometry.resolve=resolved;geometry.items=fixture_items
            injected_result=geometry.check_motion(design,{'scope':{'root_component':True},
                'poses':[[{'joint':{'entity_token':joint.entityToken},'angle_deg':10}]]},injected)
        finally:geometry.resolve=resolve;geometry.items=items
        if not any(f['reason']=='angle changed without output occurrence movement' for f in injected_result['motion_failures']):
            raise RuntimeError('Injected stale-coordinate fault was not detected')
        return {'passed':True,'native_grounded_command':result,'injected_fault':injected_result,
            'injection':'Only joint-coordinate read/write is replaced; actual grounded native occurrences and native recompute are retained',
            'limitations':'Fault injection tests detection; the real native grounded joint refused the command rather than returning a false changed angle.'}
    finally:
        document.close(False);original.activate()


def acdc(app,module,entry,out):
    original,document,design,joint=robot_fixture(app)
    try:
        target=out/'ACDC4Robot';target.mkdir()
        package=module.__name__
        generator=importlib.import_module(package+'.core.mjcf')
        command=importlib.import_module(package+'.commands.ACDC4Robot.acdc4robot')
        links,joints=command.get_link_joint_list(design)
        command.export_stl(design,str(target),links)
        xml=generator.get_mjcf(design.rootComponent,'ArmothyFixture',str(target))
        path=target/'fixture.xml';ET.ElementTree(xml).write(path,encoding='utf-8',xml_declaration=True)
        parsed=ET.parse(path)
        meshes=list(target.rglob('*.stl'))
        if not parsed.findall('.//joint') or len(meshes)<2:raise RuntimeError('Articulated MJCF/meshes incomplete')
        return {'passed':True,'xml':str(path),'mesh_count':len(meshes),'joint_count':len(joints),
                'simulator_qualification':False}
    finally:document.close(False);original.activate()


def cycloidal(app,module,out):
    original,document,design=new_fixture(app)
    try:
        root=design.rootComponent
        module.drawCycloidalBodies(root.features.combineFeatures,app,root.xYConstructionPlane,
            root.sketches,root.features.extrudeFeatures,.5,10,1,.15,.05,.5,.5,.5,.5)
        bodies=[root.bRepBodies.item(i) for i in range(root.bRepBodies.count)]
        if len(bodies)!=3 or not all(body.isSolid and body.volume>0 for body in bodies):
            raise RuntimeError('Generator did not produce three positive-volume solids')
        path=out/'cycloidal.png';app.activeViewport.fit();app.activeViewport.saveAsImageFile(str(path),1200,1000)
        return {'passed':True,'bodies':[{'name':b.name,'volume_mm3':b.volume*1000} for b in bodies],'image':str(path)}
    finally:document.close(False);original.activate()


def devtools(app,module):
    data=importlib.import_module(module.__name__+'.commands.data.fusion_data').FusionData(app.activeDocument.dataFile)
    if data.lineage_urn!=app.activeDocument.dataFile.id:raise RuntimeError('Native identity inspection disagrees')
    return {'passed':True,'lineage':data.lineage_urn,'version':data.version_urn,
        'qualification':'Real native document identity inspection and add-in load; no destructive Close All command executed.'}


def camera(app,module,out):
    messages=[];old_ui=module.ui;old_adsk=module.adsk
    try:
        module.ui=Proxy(app.userInterface,messageBox=lambda message,*a:messages.append(message))
        module.adsk=Proxy(adsk,terminate=lambda:None)
        module.run(None)
        if not messages or not all(word in messages[0] for word in ('eye','target','upVector','viewExtents')):raise RuntimeError('Camera script did not report camera state')
        path=out/'camera-state.txt';path.write_text(messages[0])
        return {'passed':True,'output':str(path)}
    finally:module.ui=old_ui;module.adsk=old_adsk


def captive(app,module,out):
    helper=importlib.import_module(module.__name__+'.CaptiveJointCommand')
    original,document,design=new_fixture(app)
    try:
        root=design.rootComponent;feature=parametric_box(root,2,2,.3)
        body=feature.bodies.item(0)
        plane_input=root.constructionPlanes.createInput()
        plane_input.setByOffset(root.xYConstructionPlane,adsk.core.ValueInput.createByReal(-1.7))
        plane=root.constructionPlanes.add(plane_input)
        vertical=root.sketches.add(plane)
        vertical.sketchCurves.sketchLines.addTwoPointRectangle(adsk.core.Point3D.create(0,.85,0),adsk.core.Point3D.create(2,1.15,0))
        root.features.extrudeFeatures.addSimple(vertical.profiles.item(0),adsk.core.ValueInput.createByReal(1.7),adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        before=sum(b.volume for b in root.bRepBodies)
        top=max((face for face in body.faces if face.geometry.objectType=='adsk::core::Plane'),
                key=lambda face:face.pointOnFace.z)
        sketch=root.sketches.add(top)
        point=sketch.sketchPoints.add(sketch.modelToSketchSpace(adsk.core.Point3D.create(1,1,.3)))
        config={'bolt_radius':.15,'bolt_length':1.5,'nut_width':.54,'nut_depth':.237,'extra_tail':.3}
        next_face=helper.create_top_hole(point,config)
        helper.create_side_hole(next_face,point,config)
        if not design.computeAll():raise RuntimeError('Captive-hole fixture recompute failed')
        remaining=list(root.bRepBodies);after=sum(b.volume for b in remaining)
        if len(remaining)!=2 or not all(b.isSolid for b in remaining) or after>=before:raise RuntimeError('Captive add-in did not cut its native T-panel fixture')
        path=out/'captive-joint.png';app.activeViewport.fit();app.activeViewport.saveAsImageFile(str(path),1000,800)
        return {'passed':True,'removed_volume_mm3':(before-after)*1000,
                'solid_count':len(remaining),'image':str(path),'qualification':'Actual upstream bolt bore and side-entry captive-nut pocket on two perpendicular native enclosure panels.'}
    finally:document.close(False);original.activate()


def animation(app,module,entry,out):
    original,document,design=new_fixture(app)
    old_app=module.app;volumes=[]
    try:
        feature=parametric_box(design.rootComponent,width=3,length=2,height=1)
        app.activeViewport.fit();adsk.doEvents();app.activeViewport.refresh()
        viewport=old_app.activeViewport
        def save_frame(*args):
            adsk.doEvents();app.activeViewport.refresh()
            volumes.append(sum(body.volume*1000 for body in design.rootComponent.bRepBodies))
            return viewport.saveAsImageFile(*args)
        module.app=Proxy(old_app,activeViewport=Proxy(viewport,saveAsImageFile=save_frame))
        if entry['name']=='Spin-Animation':
            recorder=module.FrameRecorder();recorder.filename='fixture';recorder.outputPath=str(out)+'/'
            recorder.width=512;recorder.height=512;recorder.framesPerRotation=3;recorder.numRotations=1
            (out/'Spin_Animation_fixture').mkdir();recorder.collectFrames()
        else:
            recorder=module.HistoryTimelapse(design);recorder.filename='fixture';recorder.outputPath=str(out)+'/'
            recorder.width=512;recorder.height=512;recorder.start=1;recorder.end=design.timeline.count
            recorder.interpolationFrames=2;recorder.rotate=False;recorder.finalFrames=0
            (out/'History_Animation_fixture').mkdir(exist_ok=True)
            # The upstream output directory name is derived below by its code.
            (out/'Design_History_Animation_fixture').mkdir(exist_ok=True)
            recorder.collectFrames()
        directory=out/('Spin_Animation_fixture' if entry['name']=='Spin-Animation' else 'History_Animation_fixture')
        images=sorted(directory.glob('*.png'))
        import hashlib
        unique=len({hashlib.sha256(p.read_bytes()).hexdigest() for p in images})
        if len(images)<2 or unique<2:raise RuntimeError('Animation did not produce distinct representative frames')
        if entry['name']=='Design-History-Animation' and max(volumes)-min(volumes)<1e-6:
            raise RuntimeError('History animation did not change actual native geometry')
        return {'passed':True,'frames':[str(p) for p in images],'distinct_frames':unique,'native_frame_volumes_mm3':volumes}
    finally:
        module.app=old_app
        if document.isValid:document.close(False)
        original.activate()


def version_existing_history(app,module,out):
    """Exercise real saved versions without creating another editable file.

    Only the identified earlier Armothy development lineage can be opened or
    closed. The active canonical document is retained throughout, including
    unsaved work. No geometry, cloud version or editability setting is changed.
    """
    import native
    original=app.activeDocument
    files=list(original.dataFile.parentFolder.dataFiles)
    allowed={
        'urn:adsk.wipprod:dm.lineage:5xR6SbdSSZysJYZxE6LYcg':'J2 integral hub bearing - development',
        'urn:adsk.wipprod:dm.lineage:6w2MSWEvRiSwGgQ_9P2V9Q':'Armothy-old',
        'urn:adsk.wipprod:dm.lineage:178BDcH5QYG6sqn3FWRCUA':'Armothy-V2'}
    candidates=[]
    for file in files:
        if allowed.get(file.id)==file.name:
            versions={v.versionNumber:v for v in list(file.versions)}
            versions[file.latestVersion.versionNumber]=file.latestVersion
            candidates.append((file,versions))
    (out/'history-lookup.json').write_text(json.dumps({'folder':original.dataFile.parentFolder.name,
        'candidates':[{'name':file.name,'lineage':file.id,'versions':sorted(versions)} for file,versions in candidates]}))
    eligible=[row for row in candidates if len(row[1])>=2]
    if not eligible:raise RuntimeError('No identified earlier Armothy document has two saved versions in this folder; see history-lookup.json')
    data,versions=eligible[0];lineage=data.id
    borrowed=[]
    # Closing a cloud assembly can also close hidden dependency documents.
    # Retain native handles before mutating this live collection.
    documents=[app.documents.item(index) for index in range(app.documents.count)]
    for document in reversed(documents):
        if not document.isValid:continue
        if document.dataFile and document.dataFile.id==lineage:
            if document.isModified:raise RuntimeError('Preserve unsaved work in the already-open historical document')
            import geometry
            document.activate()
            borrowed.append((document.dataFile,geometry.copy_camera(app.activeViewport.camera)))
            if not document.close(False):raise RuntimeError('Could not close clean historical version for bounded inspection')
            original.activate()
    selected=[versions[number] for number in sorted(versions)[-2:]]
    if len(selected)!=2:raise RuntimeError('Development fixture needs two saved versions')
    owned=[];states={};observed=[];messages=[]
    old_app=module.app;old_ui=module.ui
    def open_version(version,visible=True):
        if version.id!=lineage or version.versionNumber not in [v.versionNumber for v in selected]:
            raise RuntimeError('Version timelapse attempted to open an unrelated cloud document')
        document=app.documents.open(version,visible)
        if not document or document==original or document.dataFile.id!=lineage:
            raise RuntimeError('Historical document open did not return the owned development version')
        if document.dataFile.versionNumber!=version.versionNumber:
            raise RuntimeError('Historical document open returned the wrong version')
        owned.append(document)
        states[version.versionNumber]=native.digest(native.snapshot(adsk.fusion.Design.cast(app.activeProduct)))
        observed.append({'lineage':lineage,'version':document.dataFile.versionNumber,'version_id':document.dataFile.versionId})
        (out/'existing-history-state.json').write_text(json.dumps({'opened_versions':observed}))
        return document
    def close_owned(document,save):
        if save or document==original or not any(document==old for old in owned if old.isValid):
            raise RuntimeError('Timelapse may close only its own unmodified historical documents')
        if native.digest(native.snapshot(adsk.fusion.Design.cast(document.products.itemByProductType('DesignProductType'))))!=states[document.dataFile.versionNumber]:
            raise RuntimeError('Historical model changed unexpectedly; automatic discard refused')
        return document.close(False)
    class HistoryApp:
        def __getattr__(self,name):return getattr(old_app,name)
        @property
        def activeDocument(self):return Proxy(app.activeDocument,close=lambda save:close_owned(app.activeDocument,save))
        @property
        def documents(self):return Proxy(app.documents,open=open_version)
    try:
        open_version(selected[-1]);app.activeViewport.fit();adsk.doEvents()
        module.app=HistoryApp();module.ui=Proxy(old_ui,messageBox=lambda message,*args:messages.append(message))
        recorder=module.VersionTimelapse();recorder._versions=selected
        recorder._filename='saved_development_fixture';recorder._outputPath=str(out)+'/'
        recorder._width=512;recorder._height=512;recorder._start=1;recorder._end=2
        recorder._rotate=False;recorder._turnOffSectionAnalysis=False;recorder._finalFrames=0
        frame_directory=out/'Version_Timelapse_saved_development_fixture';frame_directory.mkdir()
        recorder.collectFrames()
        frames=sorted(frame_directory.glob('*.png'))
        if messages or len(frames)!=2 or any(p.stat().st_size==0 for p in frames):
            raise RuntimeError('Saved-version timelapse did not produce both frames: '+repr(messages))
        return {'entry':'Design-Version-Timelapse','passed':True,'frames':[str(p) for p in frames],
            'fixture_kind':'existing saved Armothy development history; inspected without modeling or saving',
            'versions':observed,'cloud_writes':False,'editable_slot_changes':False}
    finally:
        module.app=old_app;module.ui=old_ui
        current=app.activeDocument
        try:
            if current!=original and any(current==old for old in owned if old.isValid):close_owned(current,False)
            for file,camera in borrowed:
                restored=app.documents.open(file,True)
                if not restored or restored.dataFile.versionId!=file.versionId or restored.isModified:
                    raise RuntimeError('Could not restore borrowed clean historical tab')
                geometry.restore_camera(app.activeViewport,camera)
        finally:original.activate()


def version_animation_async(app,module,out,done):
    # A saved history is intrinsic to this tool. Use an explicitly disposable
    # fixture in the current project's cloud folder; never the Armothy lineage.
    original=app.activeDocument;folder=original.dataFile.parentFolder
    import native,traceback
    for index in reversed(range(app.documents.count)):
        owned=app.documents.item(index)
        if owned.name=='Armothy-toolkit-disposable-b212162a':
            if not owned.close(False):raise RuntimeError('The earlier owned save fixture remains locked; no additional fixture created')
    original,document,design=new_fixture(app)
    feature=parametric_box(design.rootComponent)
    state={'data':None,'version':0,'deadline':time.monotonic()+600}
    name='Armothy-toolkit-disposable-'+uuid.uuid4().hex[:8]
    state_file=out/'version-fixture-state.json'
    def finish(row):
        try:
            data=state['data']
            current=app.activeDocument
            if current and current!=original:
                if current==document or (data and current.dataFile and current.dataFile.id==data.id):current.close(False)
            original.activate()
            if data and not data.deleteMe():raise RuntimeError('Owned disposable fixture could not be deleted: '+data.id)
        except Exception:row.update(passed=False,cleanup_error=traceback.format_exc())
        row['entry']='Design-Version-Timelapse';done(row)
    def render():
        nonlocal document,design
        fixture_data=state['data']
        # Exercise the difficult clean-source section case on this disposable
        # saved fixture, retaining the robot's dirty document untouched.
        import geometry,native
        baseline=native.snapshot(design);visibility=native.display_state(design)
        capture_out=out/'clean-source-section';capture_out.mkdir()
        geometry.capture(design,{'scope':{'root_component':True},'views':[
            {'name':'clean-fixture-section','orientation':'iso','section':{'axis':'z','offset_mm':5}}]},capture_out)
        if document.isModified:
            document,design=native.restore_clean_display(document,design,baseline,visibility)
        if document.isModified or native.digest(native.snapshot(design))!=native.digest(baseline):
            raise RuntimeError('Clean-source section inspection did not restore the fixture')
        recorder=module.VersionTimelapse()
        recorder._filename='fixture';recorder._outputPath=str(out)+'/'
        recorder._width=512;recorder._height=512
        recorder._start=1;recorder._end=len(recorder._versions)
        recorder._rotate=False;recorder._turnOffSectionAnalysis=False;recorder._finalFrames=0
        if not recorder._versions:raise RuntimeError('Saved fixture has no readable version history')
        (out/'Version_Timelapse_fixture').mkdir()
        recorder.collectFrames()
        images=list((out/'Version_Timelapse_fixture').glob('*.png'))
        if not images:raise RuntimeError('Saved-version animation produced no frames')
        return {'passed':True,'fixture_lineage':fixture_data.id,'clean_source_capture_restored':True,
            'saved_versions':fixture_data.versionNumber,'frames':[str(path) for path in images],
            'fixture_cleanup':'owned cloud fixture deleted after closing'}
    def poll():
        try:
            state_file.write_text(json.dumps({'name':name,'phase':'awaiting-first-ui-save' if state['version']==0 else 'awaiting-second-ui-save',
                'folder_name':folder.name,'folder_id':folder.id,'minimum_version':state['version']+1,
                'active_command':app.userInterface.activeCommand,
                'elapsed_to_deadline_s':state['deadline']-time.monotonic()}))
            if time.monotonic()>state['deadline']:raise RuntimeError('Disposable cloud fixture save timed out')
            if app.activeDocument!=document:raise RuntimeError('Active document changed during owned fixture save')
            if not document.isSaved or document.isModified:
                native.later(poll,1);return
            # The operator uses Fusion's ordinary Save UI for this fixture.
            # The fresh-document API saveAs path was observed to stall even
            # outside a command; preserve that failure instead of retrying it.
            try:data=document.dataFile
            except RuntimeError as error:
                state_file.write_text(json.dumps({'name':name,'phase':'waiting-for-data-file',
                    'active_command':app.userInterface.activeCommand,'error':str(error)}));data=None
            minimum=state['version']+1
            if not data or not data.isComplete or document.isModified or data.versionNumber<minimum:
                native.later(poll,1);return
            if data.name!=name or data.parentFolder.id!=folder.id:
                raise RuntimeError('UI saved the disposable fixture under an unexpected name or folder')
            state['data']=data
            if state['version']==0:
                state['version']=data.versionNumber;state['deadline']=time.monotonic()+600
                feature.extentOne.distance.expression='12 mm'
                native.later(poll,1);return
            finish(render())
        except Exception:finish({'passed':False,'error':traceback.format_exc()})
    document.name=name
    native.later(poll,1)


def execute(app,module,entry,out):
    repository=entry['repository'];name=entry['name']
    if repository in ('fusion2urdf','fusion2urdf-ros2'):return exporter(app,module,entry,out)
    if name=='ACDC4Robot':return acdc(app,module,entry,out)
    if repository=='cycloidal-gears':return cycloidal(app,module,out)
    if repository=='Fusion360DevTools':return devtools(app,module)
    if name=='Print-Camera-State':return camera(app,module,out)
    if name in ('Spin-Animation','Design-History-Animation'):return animation(app,module,entry,out)
    if name=='Design-Version-Timelapse':raise RuntimeError('Saved-version qualification requires the asynchronous operation')
    if repository=='Fusion360CaptiveJointAddin':
        return captive(app,module,out)
    raise ValueError('No fixture for '+name)
