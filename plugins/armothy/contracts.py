"""Shared, dependency-free MCP contracts. Native execution stays in Fusion."""
S = {"type": "string", "minLength": 1}
B = {"type": "boolean"}
I = {"type": "integer", "minimum": 0}
def obj(properties, required=()):
    return {"type": "object", "properties": properties, "required": list(required), "additionalProperties": False}
GUARD = {"lineage": S, "expected_state": S}
JOB = dict(GUARD, operation_id={"type":"string","pattern":"^[A-Za-z0-9_-]{1,100}$"})
TOOLS = []
def tool(name, description, schema, read=True):
    TOOLS.append({"name":name, "description":description, "inputSchema":schema,
                  "annotations":{"readOnlyHint":read,"destructiveHint":not read,"idempotentHint":True,"openWorldHint":False}})
tool("fusion_get_session", "Read the active Fusion document identity, saved version, dirty state and state fingerprint. Always call before editing. All geometry runs inside Fusion.", obj({}))
tool("fusion_list_open_documents", "Read names, cloud lineage, versions and active status of documents open in the connected Fusion process.", obj({}))
tool("fusion_inspect_assembly", "Read native occurrences, joints, motion links and parameters. Paginated occurrences; match state across pages. Linear units are cm, angles radians.", obj({"lineage":S,"offset":I,"limit":{"type":"integer","minimum":1,"maximum":1000}}, ["lineage"]))
tool("fusion_inspect_entity", "Resolve a native entity token in the specified document; returns type, identity, bounds and volume where available. Tokens are locators, not string identities.", obj({"lineage":S,"entity_token":S}, ["lineage","entity_token"]))
tool("fusion_verify_assembly", "Read native assembly signature, feature health, joint endpoints, motion links and pose. Does not recompute or move joints. Optional expected_state checks equality.", obj({"lineage":S,"expected_state":S},["lineage"]))
OP = {"oneOf":[
 obj({"kind":{"const":"set_parameter"},"name":S,"expression":S},["kind","name","expression"]),
 obj({"kind":{"const":"rename"},"entity_token":S,"name":S},["kind","entity_token","name"]),
 obj({"kind":{"const":"set_visibility"},"entity_token":S,"visible":B},["kind","entity_token","visible"]),
 obj({"kind":{"const":"set_attribute"},"entity_token":S,"group":S,"name":S,"value":{"type":"string"}},["kind","entity_token","group","name","value"]),
 obj({"kind":{"const":"delete_attribute"},"entity_token":S,"group":S,"name":S},["kind","entity_token","group","name"])
]}
OP['oneOf'].append(obj({'kind':{'const':'set_j2_motion_ratio'},'input_turns':{'type':'number','minimum':1,'maximum':1000},'output_turns':{'type':'number','minimum':1,'maximum':1000}},['kind','input_turns','output_turns']))
OP['oneOf'].append(obj({'kind':{'const':'complete_j2_motor_mount'},'parent_occurrence_token':S,'housing_occurrence_token':S,'right_cheek_occurrence_token':S},['kind','parent_occurrence_token','housing_occurrence_token','right_cheek_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j1_internal_readers'},'base_occurrence_token':S,'deck_occurrence_token':S},['kind','base_occurrence_token','deck_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'verify_j1_reader_clearance'},'base_occurrence_token':S},['kind','base_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'redesign_j1_inner_encoder_disk'},
    'base_occurrence_token':S,'gear_occurrence_token':S,'disk_occurrence_token':S},
    ['kind','base_occurrence_token','gear_occurrence_token','disk_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j1_inner_encoder_annulus'},
    'base_occurrence_token':S,'gear_occurrence_token':S,'disk_occurrence_token':S},
    ['kind','base_occurrence_token','gear_occurrence_token','disk_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'redesign_j1_low_readers'},
    'base_occurrence_token':S,'deck_occurrence_token':S},
    ['kind','base_occurrence_token','deck_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'build_six_driver_carrier'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'verify_named_interference'},
    'target_names':{'type':'array','minItems':1,'maxItems':20,'items':S}},
    ['kind','target_names']))
OP['oneOf'].append(obj({'kind':{'const':'build_j1_perimeter_rollers'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'trim_j1_roller_bottom_clearance'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'hide_legacy_floating_hardware'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'export_v86_stls'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'style_armothy_v87'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'render_v87_views'}}, ['kind']))
OP['oneOf'].append(obj({'kind':{'const':'repair_reader_carrier'},'entity_token':S,'occurrence_token':S,'dry_run':B},
    ['kind','entity_token','occurrence_token','dry_run']))
OP['oneOf'].append(obj({'kind':{'const':'repair_home_stand'},'entity_token':S,'occurrence_token':S,'dry_run':B},
    ['kind','entity_token','occurrence_token','dry_run']))
OP['oneOf'].append(obj({'kind':{'const':'repair_motor_reference'},'entity_token':S,'occurrence_token':S,'dry_run':B},
    ['kind','entity_token','occurrence_token','dry_run']))
OP['oneOf'].append(obj({'kind':{'const':'repair_fixed_joint'},'entity_token':S,'one_occurrence_token':S,'two_occurrence_token':S},
    ['kind','entity_token','one_occurrence_token','two_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j2_608_cheeks'},'parent_occurrence_token':S,
    'reference_occurrence_token':S},['kind','parent_occurrence_token','reference_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j2_hub_core'},'parent_occurrence_token':S,
    'reference_occurrence_token':S},['kind','parent_occurrence_token','reference_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j2_608_hardware'},'parent_occurrence_token':S,
    'reference_occurrence_token':S},['kind','parent_occurrence_token','reference_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j2_intermediate_lips'},'parent_occurrence_token':S,
    'left_occurrence_token':S,'right_occurrence_token':S,'reference_occurrence_token':S},
    ['kind','parent_occurrence_token','left_occurrence_token','right_occurrence_token','reference_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'replace_j2_cheeks_for_spur_clearance'},
    'parent_occurrence_token':S,'reference_occurrence_token':S,
    'left_cheek_token':S,'right_cheek_token':S,
    'left_retainer_token':S,'right_retainer_token':S},
    ['kind','parent_occurrence_token','reference_occurrence_token',
     'left_cheek_token','right_cheek_token','left_retainer_token','right_retainer_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j2_intermediate_shaft'},'parent_occurrence_token':S,
    'reference_occurrence_token':S},['kind','parent_occurrence_token','reference_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'relocate_j2_intermediate_axis'},
    'parent_occurrence_token':S,'reference_occurrence_token':S,
    'left_bearing_token':S,'right_bearing_token':S,
    'left_shaft_token':S,'right_shaft_token':S},
    ['kind','parent_occurrence_token','reference_occurrence_token',
     'left_bearing_token','right_bearing_token','left_shaft_token','right_shaft_token']))
OP['oneOf'].append(obj({'kind':{'const':'set_j2_intermediate_initial_axis'},
    'parent_occurrence_token':S,'reference_occurrence_token':S,
    'left_bearing_token':S,'right_bearing_token':S,
    'left_shaft_token':S,'right_shaft_token':S},
    ['kind','parent_occurrence_token','reference_occurrence_token',
     'left_bearing_token','right_bearing_token','left_shaft_token','right_shaft_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j2_intermediate_revolute_axis'},
    'parent_occurrence_token':S,'reference_occurrence_token':S,
    'shaft_occurrence_token':S,'joint_token':S},
    ['kind','parent_occurrence_token','reference_occurrence_token',
     'shaft_occurrence_token','joint_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j2_motor_reference'},
    'parent_occurrence_token':S,'reference_occurrence_token':S,
    'right_cheek_token':S},
    ['kind','parent_occurrence_token','reference_occurrence_token','right_cheek_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j2_motor_pilot_bore'},
    'motor_occurrence_token':S,'shaft_occurrence_token':S},
    ['kind','motor_occurrence_token','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j2_20t_motor_spur'},
    'parent_occurrence_token':S,'motor_shaft_token':S,
    'intermediate_shaft_token':S},
    ['kind','parent_occurrence_token','motor_shaft_token','intermediate_shaft_token']))
OP['oneOf'].append(obj({'kind':{'const':'phase_j2_20t_motor_spur'},
    'gear_occurrence_token':S,'motor_joint_token':S},
    ['kind','gear_occurrence_token','motor_joint_token']))
OP['oneOf'].append(obj({'kind':{'const':'replace_j2_20t_clear_phase'},
    'parent_occurrence_token':S,'gear_occurrence_token':S,
    'motor_shaft_token':S,'intermediate_shaft_token':S,'rigid_joint_token':S},
    ['kind','parent_occurrence_token','gear_occurrence_token',
     'motor_shaft_token','intermediate_shaft_token','rigid_joint_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_intermediate_spur'},'shaft_occurrence_token':S},
    ['kind','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_intermediate_spur_root'},'shaft_occurrence_token':S},
    ['kind','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'join_j2_intermediate_spur_root'},'shaft_occurrence_token':S},
    ['kind','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j2_intermediate_spur'},'shaft_occurrence_token':S},
    ['kind','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j2_hub_pose'},'parent_occurrence_token':S,
    'hub_occurrence_token':S,'reference_occurrence_token':S},
    ['kind','parent_occurrence_token','hub_occurrence_token','reference_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'thin_j2_encoder_disk'},'hub_occurrence_token':S},
    ['kind','hub_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'cut_j2_encoder_sector'},
    'hub_occurrence_token':S,'start_slot':{'type':'integer','minimum':0,'maximum':84}},
    ['kind','hub_occurrence_token','start_slot']))
OP['oneOf'].append(obj({'kind':{'const':'cut_j2_belt_clamp_sector'},
    'hub_occurrence_token':S},['kind','hub_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'relocate_j2_belt_clamp_sector'},
    'hub_occurrence_token':S},['kind','hub_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_belt_end_clamp'},
    'parent_occurrence_token':S,'hub_occurrence_token':S},
    ['kind','parent_occurrence_token','hub_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'attach_j2_belt_end_clamp'},
    'parent_occurrence_token':S,'hub_occurrence_token':S,
    'clamp_occurrence_token':S},
    ['kind','parent_occurrence_token','hub_occurrence_token','clamp_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_hub_gt2_teeth'},
    'hub_occurrence_token':S},['kind','hub_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_intermediate_gt2_pinion'},
    'shaft_occurrence_token':S},['kind','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_belt_idlers'},
    'parent_occurrence_token':S,'left_cheek_token':S},
    ['kind','parent_occurrence_token','left_cheek_token']))
OP['oneOf'].append(obj({'kind':{'const':'repair_j2_belt_idler_washers'},
    'idler_occurrence_tokens':{'type':'array','minItems':2,'maxItems':2,'items':S}},
    ['kind','idler_occurrence_tokens']))
OP['oneOf'].append(obj({'kind':{'const':'inspect_j2_belt_idler_washer_profiles'},
    'idler_occurrence_tokens':{'type':'array','minItems':2,'maxItems':2,'items':S}},
    ['kind','idler_occurrence_tokens']))
OP['oneOf'].append(obj({'kind':{'const':'rollback_partial_j2_gt2_pinion'},
    'shaft_occurrence_token':S},['kind','shaft_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'restore_j1_dshaft_saved_appearance'},
    'occurrence_token':S},['kind','occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'stage_j1_internal_encoder_disk'},
    'base_occurrence_token':S,'platform_occurrence_token':S,
    'old_disk_occurrence_token':S},
    ['kind','base_occurrence_token','platform_occurrence_token','old_disk_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'remove_legacy_j1_external_disk'},
    'disk_occurrence_token':S,'joint_token':S},
    ['kind','disk_occurrence_token','joint_token']))
OP['oneOf'].append(obj({'kind':{'const':'add_j1_internal_disk_mounts'},
    'disk_occurrence_token':S},['kind','disk_occurrence_token']))
OP['oneOf'].append(obj({'kind':{'const':'remove_legacy_j1_reader_parts'},
    'board':{'enum':['A','B']},
    'targets':{'type':'array','minItems':1,'maxItems':4,'items':obj({
        'suffix':S,'occurrence_token':S,'joint_token':S},
        ['suffix','occurrence_token','joint_token'])}},
    ['kind','board','targets']))
OP['oneOf'].append(obj({'kind':{'const':'cut_j2_internal_board_pocket'},
    'right_cheek_token':S,'board':{'enum':['A','B']}},
    ['kind','right_cheek_token','board']))
OP['oneOf'].append(obj({'kind':{'const':'remove_legacy_j2_reader_frame'},
    'frame_token':S,'joint_token':S},['kind','frame_token','joint_token']))
OP['oneOf'].append(obj({'kind':{'const':'remove_legacy_j2_root_frame'},
    'frame_token':S},['kind','frame_token']))
OP['oneOf'].append(obj({'kind':{'const':'remove_legacy_j2_reader_board'},
    'board':{'enum':['A','B']},
    'targets':{'type':'array','minItems':1,'maxItems':4,'items':obj({
        'suffix':S,'occurrence_token':S,'joint_token':S},
        ['suffix','occurrence_token','joint_token'])}},
    ['kind','board','targets']))
OP['oneOf'].append(obj({'kind':{'const':'remove_legacy_j2_root_reader_parts'},
    'part_tokens':{'type':'array','minItems':1,'maxItems':4,'items':S}},
    ['kind','part_tokens']))
OP['oneOf'].append(obj({'kind':{'const':'cut_j2_internal_board_mounts'},
    'right_cheek_token':S,'board':{'enum':['A','B']}},
    ['kind','right_cheek_token','board']))
OP['oneOf'].append(obj({'kind':{'const':'cut_j2_internal_fork_clearance'},
    'right_cheek_token':S,'board':{'enum':['A','B']}},
    ['kind','right_cheek_token','board']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_internal_reader_reference'},
    'parent_occurrence_token':S,'right_cheek_token':S,'board':{'enum':['A','B']}},
    ['kind','parent_occurrence_token','right_cheek_token','board']))
OP['oneOf'].append(obj({'kind':{'const':'add_j2_downward_headers'},
    'reader_occurrence_token':S,'board':{'enum':['A','B']}},
    ['kind','reader_occurrence_token','board']))
OP['oneOf'].append(obj({'kind':{'const':'style_armothy_current'}}, ['kind']))
tool("fusion_apply_changes", "Apply a guarded batch in one Fusion command. Reuse operation_id after a timeout; conflicting payloads are rejected. Returns a persistent job; poll fusion_get_job. Failures may leave partial edits: inspect before recovery.", obj(dict(JOB, changes={"type":"array","items":OP,"minItems":1,"maxItems":100}),list(JOB)+["changes"]),False)
tool("fusion_get_job", "Read persistent job state/result without touching Fusion. A queued/running job is not failure or permission to repeat with a new ID.", obj({"operation_id":S},["operation_id"]))
tool("fusion_cancel_job", "Cancel only a queued job. Running native kernel operations cannot be forcibly cancelled; returns cancellation refusal without pretending rollback.", obj({"operation_id":S},["operation_id"]),False)
tool("fusion_export_stl", "Export one native BRep body/component/occurrence as binary millimeter STL in Fusion. Requires explicit absolute .stl destination inside the Armothy checkout; refuses overwrite. Returns hash, bytes and source state. Does not qualify slicing or print readiness.", obj(dict(JOB,entity_token=S,path=S),list(JOB)+["entity_token","path"]),False)
tool("fusion_save_and_verify", "Save the current native document, await cloud save completion, close and reopen the same lineage, then compare assembly and pose. Requires exact precondition. Fails rather than discarding intervening edits. Returns persistent job to poll.",obj(dict(JOB,description=S),list(JOB)+["description"]),False)
tool("fusion_discard_failed_j2_spur", "Discard only the inspected unsaved J2 spur attempt and reopen the saved canonical v53. Compares all unrelated geometry, joints, pose and timeline prefix with the recorded v53 snapshot; refuses changed user work.",obj(JOB,list(JOB)),False)
tool("fusion_discard_failed_j2_axis", "Discard only the exact inspected failed J2 occurrence-position attempt and reopen the saved canonical v56. Refuses changed user work.",obj(JOB,list(JOB)),False)
BY_NAME={t['name']:t for t in TOOLS}

# Fusion exposes a root token which some versions cannot resolve. An explicit
# root selector is unambiguous within the already guarded document lineage.
def root_or_token(schema):
    schema['properties']['root_component']={'const':True}
    schema['required'].remove('entity_token')
    schema['oneOf']=[{'required':['entity_token'],'not':{'required':['root_component']}},
                     {'required':['root_component'],'not':{'required':['entity_token']}}]
root_or_token(BY_NAME['fusion_inspect_entity']['inputSchema'])
for schema in OP['oneOf']:
    if schema['properties']['kind']['const'] in ('set_attribute','delete_attribute'):
        root_or_token(schema)

# Diagnostics use the same durable single-writer ledger: camera/section/motion
# operations are transient edits and must never race a design edit.
N = {'type': 'number'}
SELECT = obj({'entity_token': S, 'occurrence_token': S}, ['entity_token'])
SCOPE = {'oneOf': [obj({'root_component': {'const': True}}, ['root_component']),
    obj({'entity_tokens': {'type': 'array', 'items': S, 'minItems': 1, 'maxItems': 500}}, ['entity_tokens'])]}
BASE = dict(JOB, scope=SCOPE, include_hidden=B)
def diagnostic(name, description, properties, required=(), read=True):
    tool(name, description, obj(dict(BASE, **properties), list(JOB)+['scope']+list(required)), read)

diagnostic('fusion_inspect_geometry', 'Inspect native bodies, analytic faces/edges and world transforms with explicit units and source state. Paginate bodies; use occurrence context to distinguish instances.',
    {'offset': I, 'limit': {'type':'integer','minimum':1,'maximum':200}, 'topology': B,
     'equivalence_pairs':{'type':'array','maxItems':100,'items':obj({'one':SELECT,'two':SELECT},['one','two'])}})
VIEW = obj({'name':S, 'orientation':{'enum':['front','back','left','right','top','bottom','iso']},
    'azimuth_deg':N,
    'section':obj({'axis':{'enum':['x','y','z']},'offset_mm':N},['axis','offset_mm'])}, ['name','orientation'])
diagnostic('fusion_capture_views', 'Capture native overview/close-up/section PNGs. Restores camera, visibility and temporary analyses, then verifies source state. The caller must OPEN and examine the returned images.',
    {'views':{'type':'array','items':VIEW,'minItems':1,'maxItems':20}, 'isolate':B,
     'width':{'type':'integer','minimum':256,'maximum':4096}, 'height':{'type':'integer','minimum':256,'maximum':4096}}, ['views'], False)
MEASURE = obj({'kind':{'enum':['distance','angle','radius','bounds']},'one':SELECT,'two':SELECT,'three':SELECT},['kind','one'])
diagnostic('fusion_measure_geometry', 'Measure native minimum distances/angles/radii/bounds with units and witness locations. Zero distance alone does not distinguish touching from overlap.',
    {'measurements':{'type':'array','items':MEASURE,'minItems':1,'maxItems':100}}, ['measurements'])
VEC3={'type':'array','items':N,'minItems':3,'maxItems':3}
REGION=obj({'frame':SELECT,'minimum_mm':VEC3,'maximum_mm':VEC3,
    'local_transform_mm':{'type':'array','items':N,'minItems':16,'maxItems':16}},
    ['frame','minimum_mm','maximum_mm','local_transform_mm'])
CONTACT = obj({'one':SELECT,'two':SELECT,'reason':S,'allowed_overlap_region':REGION},['one','two','reason'])
diagnostic('fusion_check_interference', 'Analyze exact native solid intersections after conservative world-bounds filtering. Report every tested candidate, volumes and explicitly justified intended contacts; never infer clearance from bounds.',
    {'intended_contacts':{'type':'array','items':CONTACT,'maxItems':500},'max_candidates':{'type':'integer','minimum':1,'maximum':100000}})
AXIS={'enum':['x','y','z']}
POSE = obj({'joint':SELECT,'angle_deg':N,
    'datum':obj({'output_axis':AXIS,'base_axis':AXIS},['output_axis','base_axis'])},['joint','angle_deg'])
diagnostic('fusion_check_motion', 'Sample specified native revolute-joint poses, recompute, verify actual occurrence movement and motion links, and measure/check scoped geometry. Restores original state. Samples are not continuous collision proof.',
    {'poses':{'type':'array','items':{'type':'array','items':POSE,'minItems':1,'maxItems':6},'minItems':1,'maxItems':2000},
     'interference':B,'measurements':{'type':'array','items':MEASURE,'maxItems':100},
     'intended_contacts':{'type':'array','items':CONTACT,'maxItems':500},
     'captures':{'type':'array','maxItems':20,'items':obj({'sample_index':I,
        'views':{'type':'array','items':VIEW,'minItems':1,'maxItems':6},'isolate':B},['sample_index','views'])},
     'width':{'type':'integer','minimum':256,'maximum':4096},
     'height':{'type':'integer','minimum':256,'maximum':4096},
     'max_candidates':{'type':'integer','minimum':1,'maximum':100000}}, ['poses'], False)
tool('fusion_manage_toolkit', 'Register or inspect only the repo toolkit inventory, load selected add-ins/materials, or run bounded disposable native qualification fixtures. Never runs caller-supplied code.',
    obj(dict(JOB, action={'enum':['register','status','load','qualify','export_guide']}, names={'type':'array','items':S,'maxItems':30}), list(JOB)+['action']), False)
BY_NAME.update({t['name']:t for t in TOOLS})

tool('fusion_export_print_package', 'Run the maintained native release exporter against the unchanged saved canonical cloud version. Reopens and verifies joints, motion links and actual occurrence motion, then exports the fixed prepared body map to the release stage. No caller script or output path is accepted.',
    obj(dict(JOB,mode={'enum':['inventory','export']}),list(JOB)+['mode']),False)
BY_NAME.update({t['name']:t for t in TOOLS})
tool('fusion_recover_diagnostic', 'Recover a failed transient diagnostic by reopening its recorded clean saved source ONLY when the current full assembly fingerprint is unchanged. Refuses unrelated dirty model edits. Restores visible model and fits viewport; no save.',
    obj(dict(JOB,failed_operation_id=S),list(JOB)+['failed_operation_id']),False)
tool('fusion_phase2_step', 'Run a reviewed, bounded Phase 2 remediation or inspection step from CAD/UR_Coaxial/phase2_remediation.py against the canonical Armothy lineage.',
    obj({'lineage':S,'step':{'enum':['inspect_plinth_and_gripper','inspect_plinth_cavity_for_pcb','inspect_pcb_and_plinth_exact','import_and_mount_carrier_pcb','import_real_esp32_from_project','style_pcb_black_and_orient_esp32','fix_j5_j6_saddle_neck','verify_carrier_pcb_fit','render_docs_media','render_motion_frames','capture_verification_views','fix_fan_and_pi_cutout','add_second_lm2596_and_holes','detail_plinth_blocks_and_fasteners','align_gripper_0_to_40mm','audit_interference_and_wire_bores','export_updated_steps_and_f3d','save_canonical_doc']},'params':{'type':'object'}},['lineage','step']),False)
BY_NAME.update({t['name']:t for t in TOOLS})
