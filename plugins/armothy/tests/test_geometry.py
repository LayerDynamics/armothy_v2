import types
import json
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

import jsonschema
import geometry
from contracts import BY_NAME


class GeometryContractTests(unittest.TestCase):
    def test_surface_reference_does_not_request_undefined_volume(self):
        class Surface:
            assemblyContext=None
            revisionId='surface-revision'
            isSolid=False
            isValid=True
            isVisible=True
            area=1.0
            faces=edges=lumps=types.SimpleNamespace(count=1)
            @property
            def volume(self):
                raise RuntimeError('ASMInterface::getEntityVolume')
        with patch.object(geometry,'box_mm',return_value=[0,0,0,10,10,0]), \
             patch.object(geometry,'identity',return_value={'name':'surface reference'}):
            record=geometry.body_record(Surface())
        self.assertIsNone(record['volume_mm3'])
        self.assertFalse(record['solid'])
        self.assertEqual(record['area_mm2'],100)

    def test_engineering_datum_uses_actual_occurrence_axes(self):
        import math
        angle=math.radians(30)
        frame=([[math.cos(angle),0,math.sin(angle)],[0,1,0],[-math.sin(angle),0,math.cos(angle)]],[0,1,0])
        with patch.object(geometry,'rotation_frame',return_value=frame):
            self.assertAlmostEqual(geometry.occurrence_axis_angle(object(),{'output_axis':'z','base_axis':'z'}),30)
            with self.assertRaisesRegex(ValueError,'parallel'):
                geometry.occurrence_axis_angle(object(),{'output_axis':'y','base_axis':'z'})

    def test_scope_and_state_are_required(self):
        schema=BY_NAME['fusion_capture_views']['inputSchema']
        valid={'lineage':'lineage','expected_state':'fresh','operation_id':'capture',
               'scope':{'root_component':True},'views':[{'name':'section','orientation':'front','section':{'axis':'z','offset_mm':4}}]}
        jsonschema.validate(valid,schema)
        for key in ('scope','expected_state','operation_id'):
            invalid=dict(valid);invalid.pop(key)
            with self.assertRaises(jsonschema.ValidationError):jsonschema.validate(invalid,schema)
        invalid=dict(valid,scope={'root_component':True,'entity_tokens':['ambiguous']})
        with self.assertRaises(jsonschema.ValidationError):jsonschema.validate(invalid,schema)

    def test_ambiguous_entity_and_wrong_occurrence_are_refused(self):
        entity=types.SimpleNamespace(isValid=True,parentComponent=object())
        occurrence=types.SimpleNamespace(isValid=True,objectType='adsk::fusion::Occurrence',component=object())
        design=types.SimpleNamespace(findEntityByToken=lambda token:[entity,entity])
        with self.assertRaisesRegex(ValueError,'ENTITY_NOT_UNIQUE'):geometry.resolve(design,{'entity_token':'duplicate'})
        design.findEntityByToken=lambda token:[occurrence if token=='context' else entity]
        with self.assertRaisesRegex(ValueError,'does not belong'):geometry.resolve(design,{'entity_token':'body','occurrence_token':'context'})

    def test_broad_phase_does_not_discard_touching_or_containment(self):
        outer=[0,0,0,10,10,10]
        self.assertTrue(geometry.boxes_overlap(outer,[10,0,0,20,10,10]))
        self.assertTrue(geometry.boxes_overlap(outer,[3,3,3,5,5,5]))
        self.assertFalse(geometry.boxes_overlap(outer,[10.001,0,0,20,10,10]))

    def test_mm_conversion_and_transform_rotation_detection(self):
        point=types.SimpleNamespace(asArray=lambda:[1,.2,-.5])
        self.assertEqual(geometry.point_mm(point),[10,2,-5])
        before=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
        after=list(before);after[0]=0;after[1]=1
        self.assertEqual(geometry.transform_difference(before,after),1)
        self.assertAlmostEqual(geometry.wrapped_degrees(209-(-151)),0)
        self.assertAlmostEqual(geometry.wrapped_degrees(209-(-150)),-1)

    def test_toolkit_does_not_expose_code_or_paths(self):
        schema=BY_NAME['fusion_manage_toolkit']['inputSchema']
        args={'lineage':'lineage','expected_state':'fresh','operation_id':'test','action':'qualify'}
        jsonschema.validate(args,schema)
        for key in ('script','path','command'):
            with self.assertRaises(jsonschema.ValidationError):jsonschema.validate(dict(args,**{key:'unsafe'}),schema)

    def test_measurement_scope_uses_placed_occurrences_and_refuses_sibling(self):
        selected=types.SimpleNamespace(isValid=True,objectType='adsk::fusion::Occurrence',fullPathName='Base:1+axis:1')
        child=types.SimpleNamespace(objectType='adsk::fusion::BRepBody',
            assemblyContext=types.SimpleNamespace(fullPathName='Base:1+axis:1+bearing:1'))
        sibling=types.SimpleNamespace(objectType='adsk::fusion::BRepBody',
            assemblyContext=types.SimpleNamespace(fullPathName='Base:1+axis:10+bearing:1'))
        design=types.SimpleNamespace(findEntityByToken=lambda token:[selected])
        geometry.assert_measurement_scope(design,child,{'entity_tokens':['scope']})
        with self.assertRaisesRegex(ValueError,'MEASUREMENT_OUTSIDE_SCOPE'):
            geometry.assert_measurement_scope(design,sibling,{'entity_tokens':['scope']})

    def test_rigid_increment_compares_world_motion_not_absolute_pose(self):
        identity=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
        offset=list(identity);offset[3]=7;offset[7]=-3
        turn=[0,-1,0,2,1,0,0,5,0,0,1,0,0,0,0,1]
        placed=[sum(turn[4*i+k]*offset[4*k+j] for k in range(4)) for i in range(4) for j in range(4)]
        self.assertLess(geometry.transform_difference(geometry.rigid_delta(identity,turn),
            geometry.rigid_delta(offset,placed)),1e-12)
        self.assertGreater(geometry.transform_difference(geometry.rigid_delta(identity,identity),
            geometry.rigid_delta(offset,placed)),1)

    def test_changed_joint_angle_without_output_motion_is_detected_and_restored(self):
        class Collection:
            def __init__(self,values):self.values=values;self.count=len(values)
            def item(self,index):return self.values[index]
        transform=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
        occurrence=types.SimpleNamespace(fullPathName='fixed-output',transform2=types.SimpleNamespace(asArray=lambda:transform))
        joint=types.SimpleNamespace(jointMotion=types.SimpleNamespace(jointType=1,rotationValue=0),
            isValid=True,isSuppressed=False,name='broken joint',occurrenceOne=occurrence,
            objectType='adsk::fusion::AsBuiltJoint',entityToken='joint')
        component=types.SimpleNamespace(joints=Collection([joint]),asBuiltJoints=Collection([]),
            motionLinks=Collection([]),allOccurrences=Collection([occurrence]))
        joint.parentComponent=component
        design=types.SimpleNamespace(rootComponent=component,
            allComponents=Collection([component]),findEntityByToken=lambda token:[joint],computeAll=lambda:True)
        core=types.SimpleNamespace(Application=types.SimpleNamespace(get=lambda:object()))
        adsk=types.ModuleType('adsk');adsk.core=core
        with tempfile.TemporaryDirectory() as directory,patch.dict('sys.modules',{'adsk':adsk,'adsk.core':core}):
            result=geometry.check_motion(design,{'poses':[[{'joint':{'entity_token':'joint'},'angle_deg':10}]],
                'scope':{'root_component':True}},Path(directory))
        self.assertEqual(joint.jointMotion.rotationValue,0)
        self.assertEqual(result['motion_failures'][0]['reason'],'angle changed without output occurrence movement')
        self.assertFalse(result['continuous_collision_proof'])

    def test_ignored_proxy_drive_uses_definition_and_observes_output_movement(self):
        class Collection:
            def __init__(self,values):self.values=values;self.count=len(values)
            def item(self,index):return self.values[index]
        transform=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
        state={'angle':0.0}
        class NativeMotion:
            jointType=1
            @property
            def rotationValue(self):return state['angle']
            @rotationValue.setter
            def rotationValue(self,value):
                state['angle']=value;transform[3]=value
        class ProxyMotion(NativeMotion):
            @NativeMotion.rotationValue.setter
            def rotationValue(self,value):pass
        occurrence=types.SimpleNamespace(fullPathName='moving-output',
            transform2=types.SimpleNamespace(asArray=lambda:list(transform)))
        native=types.SimpleNamespace(jointMotion=NativeMotion())
        joint=types.SimpleNamespace(jointMotion=ProxyMotion(),nativeObject=native,
            isValid=True,isSuppressed=False,name='nested gripper',occurrenceOne=occurrence,
            objectType='adsk::fusion::AsBuiltJoint',entityToken='joint')
        component=types.SimpleNamespace(joints=Collection([joint]),asBuiltJoints=Collection([]),
            motionLinks=Collection([]),allOccurrences=Collection([occurrence]))
        joint.parentComponent=component
        def recompute():
            native.jointMotion.rotationValue=0;return True
        design=types.SimpleNamespace(rootComponent=component,allComponents=Collection([component]),
            findEntityByToken=lambda token:[joint],computeAll=recompute)
        core=types.SimpleNamespace(Application=types.SimpleNamespace(get=lambda:object()))
        adsk=types.ModuleType('adsk');adsk.core=core
        with tempfile.TemporaryDirectory() as directory,patch.dict('sys.modules',{'adsk':adsk,'adsk.core':core}):
            result=geometry.check_motion(design,{'poses':[[{'joint':{'entity_token':'joint'},'angle_deg':10}]],
                'scope':{'root_component':True}},Path(directory))
            samples=json.loads((Path(directory)/'samples.json').read_text())
        self.assertEqual(result['motion_failures'],[])
        self.assertEqual(samples['samples'][0]['moved_occurrences'],['moving-output'])
        self.assertAlmostEqual(samples['samples'][0]['targets'][0]['observed_deg'],10)
        self.assertAlmostEqual(state['angle'],0)
        self.assertEqual(transform[3],0)

if __name__=='__main__':unittest.main()
