"""Bounded native cartridge repair for the canonical imported J2 solid.

All geometry is constructed by Fusion's BRep kernel, in component-local cm.
The original body remains hidden to preserve existing joint references. New
single-lump bodies share its component and therefore its existing rigid motion.
Insert bore dimensions are explicit inputs, never inferred from thread size.
"""
import math
import adsk.core as core
import adsk.fusion as fusion


def cut_y_circles(body, centers, radius, start, end, name):
    """Explicitly scoped native cut; dimensions in component-local cm."""
    comp=body.parentComponent
    inp=comp.constructionPlanes.createInput();normal=comp.xZConstructionPlane.geometry.normal.y
    inp.setByOffset(comp.xZConstructionPlane,core.ValueInput.createByReal(start if normal>0 else -start))
    plane=comp.constructionPlanes.add(inp);sketch=comp.sketches.add(plane)
    for x,z in centers:
        p=sketch.modelToSketchSpace(core.Point3D.create(x,start,z))
        sketch.sketchCurves.sketchCircles.addByCenterRadius(p,radius)
    profiles=core.ObjectCollection.create()
    for profile in sketch.profiles:profiles.add(profile)
    cut=comp.features.extrudeFeatures.createInput(profiles,fusion.FeatureOperations.CutFeatureOperation)
    cut.participantBodies=[body]
    cut.setDistanceExtent(False,core.ValueInput.createByReal((end-start)*(1 if normal>0 else -1)))
    feature=comp.features.extrudeFeatures.add(cut);feature.name=name
    sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    return feature


def match_m4_insert(design, occurrence, body, target):
    config={'J2':(4,18.2,.15,-1),'J3':(3.7,36.2,4.27,1),'J4':(3.4,54.2,.39,-1)}[target]
    if occurrence.component!=body.parentComponent or body.name!=target+'_service_motor_housing':
        raise ValueError('Insert cut requires the resolved service motor housing')
    r,z,face,sign=config
    name=target+' on-hand M4 5.85 OD x 8 mm inserts'
    if any(f.name==name for f in body.parentComponent.features.extrudeFeatures):
        raise ValueError('Insert pockets already matched; inspect before repeating')
    centers=[(r*math.cos(math.radians(a)),z+r*math.sin(math.radians(a))) for a in (45,135,225,315)]
    # 0.25 mm diametral heat-setting allowance; it is a manufacturing choice,
    # not an assertion of measured pull-out or final printed bore size.
    cut_y_circles(body,centers,.28,face,face+sign*.8,name)
    body.parentComponent.attributes.add('ArmothyAssemblyAccess',target+'Insert',
        'User stock: M4, OD 5.85 mm, length 8 mm; designed bore 5.60 mm; printed fit unverified')
    return {'insert_od_mm':5.85,'insert_length_mm':8,'designed_bore_mm':5.6,
        'physical_fit_verified':False,'saved':False}


def box(manager, lo, hi):
    center=core.Point3D.create(*[(a+b)/2 for a,b in zip(lo,hi)])
    oriented=core.OrientedBoundingBox3D.create(center,
        core.Vector3D.create(1,0,0),core.Vector3D.create(0,1,0),
        hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2])
    return manager.createBox(oriented)


def boolean(manager, target, tool, operation):
    if not manager.booleanOperation(target,tool,operation):
        raise RuntimeError('Native cartridge boolean failed')
    return target


def cylinder(manager,x,z,r,y0,y1):
    return manager.createCylinderOrCone(core.Point3D.create(x,y0,z),r,
        core.Point3D.create(x,y1,z),r)


def cylinder_z(manager,x,y,r,z0,z1):
    return manager.createCylinderOrCone(core.Point3D.create(x,y,z0),r,
        core.Point3D.create(x,y,z1),r)


def cylinder_x(manager,y,z,r,x0,x1):
    return manager.createCylinderOrCone(core.Point3D.create(x0,y,z),r,
        core.Point3D.create(x1,y,z),r)


def install_parts(comp, source, parts, label):
    rows=[]
    for name,solid in parts:
        if not solid.isSolid or solid.lumps.count!=1:
            raise RuntimeError(name+' must be one connected native solid')
        bb=solid.boundingBox
        dimensions=[(b-a)*10 for a,b in zip(bb.minPoint.asArray(),bb.maxPoint.asArray())]
        if max(dimensions)>256:raise RuntimeError(name+' exceeds P1S envelope')
        rows.append({'name':name,'volume_mm3':solid.volume*1000,'dimensions_mm':dimensions,'lumps':solid.lumps.count})
    if label is None:return rows
    feature=comp.features.baseFeatures.add();feature.name=label
    feature.startEdit()
    try:
        for name,solid in parts:
            added=comp.bRepBodies.add(solid,feature);added.name=name;added.appearance=source.appearance
    finally:feature.finishEdit()
    # Base-feature source and result bodies are distinct native objects.
    # Apply release names to the persisted results after leaving edit mode.
    if feature.bodies.count!=len(parts):raise RuntimeError('Unexpected persisted cartridge body count')
    for index,(name,_) in enumerate(parts):
        result=feature.bodies.item(index);result.name=name;result.appearance=source.appearance
    source.isLightBulbOn=False
    return rows


def gripper_mount_cylinder(design, housing_occ, housing, flange_occ, flange, dry_run):
    if housing_occ.name!='Gripper_Housing:1' or flange_occ.name!='J6_Tool_Flange_Single_Body:1':
        raise ValueError('Wrong resolved gripper/J6 mounting interface')
    if housing.parentComponent!=housing_occ.component or flange.parentComponent!=flange_occ.component:
        raise ValueError('Body/occurrence context mismatch')
    for comp in (housing.parentComponent,flange.parentComponent):
        if any(b.name in ('Gripper_internal_mount_housing','J6_uniform_mount_flange') for b in comp.bRepBodies):
            raise ValueError('Internal cylindrical mount already exists; inspect before repeating')
    m=fusion.TemporaryBRepManager.get();union=fusion.BooleanTypes.UnionBooleanType
    diff=fusion.BooleanTypes.DifferenceBooleanType
    new_housing=m.copy(housing);new_flange=m.copy(flange)
    for solid,y0,y1 in ((new_housing,-4.3,-1.22),(new_flange,-1.2,-.4)):
        shell=cylinder(m,0,72.8,4.43,y0,y1)
        boolean(m,shell,cylinder(m,0,72.8,3.2,y0-.01,y1+.01),diff)
        boolean(m,solid,shell,union)
    centers=[(-3.68,72.8),(3.68,72.8),(0,69.12),(0,76.48)]
    for x,z in centers:
        boolean(m,new_housing,cylinder(m,x,z,.22,-4.31,-1.21),diff)
        boolean(m,new_housing,cylinder(m,x,z,.4,-4.31,-3.85),diff)
        boolean(m,new_flange,cylinder(m,x,z,.28,-1.21,-.39),diff)
    housing_parts=[('Gripper_internal_mount_housing',new_housing)]
    flange_parts=[('J6_uniform_mount_flange',new_flange)]
    # Validate BOTH shapes before changing either native component.
    rows=install_parts(housing.parentComponent,housing,housing_parts,None)
    rows+=install_parts(flange.parentComponent,flange,flange_parts,None)
    if not dry_run:
        install_parts(housing.parentComponent,housing,housing_parts,'Smooth cylindrical gripper with internal bolts')
        install_parts(flange.parentComponent,flange,flange_parts,'Smooth cylindrical J6 mounting plate')
    return {'parts':rows,'dry_run':dry_run,'centers_xz_mm':[[10*x,10*z] for x,z in centers],
        'through_holes_mm':4.4,'head_counterbores_mm':[8,4.5],
        'insert_stock_mm':{'od':5.85,'length':8,'designed_bore':5.6},
        'front_access':'Recessed screw axes in a continuous 88.6 mm cylindrical housing, outside the 64 mm faceplate and rack travel bands',
        'external_flanges_or_bolt_ears':False,
        'physical_fit_verified':False,'bearing_assembly_repair_complete':False,'saved':False}


def trial_j6_front_sensors(design, readers):
    """Test real reader BReps against the proposed front bearing support."""
    if {o.name for o in readers}!={'J6_H2010_Internal_A:1','J6_H2010_Internal_B:1'}:
        raise ValueError('Requires both resolved current J6 reader occurrences')
    m=fusion.TemporaryBRepManager.get();diff=fusion.BooleanTypes.DifferenceBooleanType
    common=fusion.BooleanTypes.IntersectionBooleanType
    support=cylinder(m,0,72.8,1.4,-.3,.73)
    boolean(m,support,cylinder(m,0,72.8,1.1075,-.31,.48),diff)
    boolean(m,support,cylinder(m,0,72.8,.85,.48,.74),diff)
    transform=core.Matrix3D.create();transform.translation=core.Vector3D.create(0,-5.6,0)
    findings=[];surfaces=[];tested=0
    for reader in readers:
        for occurrence in design.rootComponent.allOccurrences:
            path=occurrence.fullPathName
            if path!=reader.fullPathName and not path.startswith(reader.fullPathName+'+'):
                continue
            for body in occurrence.bRepBodies:
                if not body.isSolid:
                    surfaces.append({'path':path,'body':body.name});continue
                placed=m.copy(body);m.transform(placed,transform)
                overlap=m.copy(support);tested+=1
                if m.booleanOperation(overlap,placed,common) and overlap.isValid:
                    volume=overlap.volume*1000
                    if volume>1e-5:findings.append({'path':path,'body':body.name,'overlap_mm3':volume})
    return {'tested_solid_bodies':tested,'surface_references':surfaces,
        'reader_translation_y_mm':-56,'encoder_plane_y_mm':18,
        'bearing_support_findings':findings,'document_changed':False}


def split_j6_flange(design, occurrence, source, disk_occ, disk_body, dry_run):
    if occurrence.name!='J6_Tool_Flange_Single_Body:1' or source.name!='J6_uniform_mount_flange':
        raise ValueError('Requires the inspected smooth cylindrical mounting plate')
    if disk_occ.name!='J6_96Slot_Encoder_Disk_Internal:1':
        raise ValueError('Requires the resolved existing 96-slot J6 disk')
    comp=source.parentComponent
    if occurrence.component!=comp:raise ValueError('Flange occurrence context mismatch')
    if any(b.name=='J6_service_keyed_tool_flange' for b in comp.bRepBodies):
        raise ValueError('Split flange exists; inspect before repeating')
    m=fusion.TemporaryBRepManager.get();diff=fusion.BooleanTypes.DifferenceBooleanType
    common=fusion.BooleanTypes.IntersectionBooleanType;union=fusion.BooleanTypes.UnionBooleanType
    hub=boolean(m,m.copy(source),cylinder(m,0,72.8,.98,-1.3,2.35),common)
    boolean(m,hub,box(m,(-2,-2,70),(2,-.5,75)),diff)
    shaft=cylinder(m,0,72.8,.395,-1.2,-.49)
    boolean(m,shaft,box(m,(.33,-1.21,72),(1,-.49,74)),diff)
    boolean(m,hub,shaft,union)
    # Rear shoulder and front keyed flange capture ONLY the bearing inner race.
    boolean(m,hub,cylinder(m,0,72.8,.65,.48,.60),union)
    extension=cylinder(m,0,72.8,.98,2.33,2.84)
    boolean(m,extension,cylinder(m,0,72.8,.765,2.32,2.85),diff)
    boolean(m,hub,extension,union)
    disk=m.copy(disk_body)
    transform=core.Matrix3D.create();transform.translation=core.Vector3D.create(0,-5.6,0)
    m.transform(disk,transform)
    boolean(m,hub,disk,union)
    boolean(m,hub,cylinder(m,0,72.8,.765,.76,2.85),diff)
    flange=m.copy(source)
    boolean(m,flange,cylinder(m,0,72.8,.99,-.5,2.35),diff)
    boolean(m,flange,cylinder(m,0,72.8,.60,-.5,-.22),union)
    boolean(m,flange,cylinder(m,0,72.8,.410,-.51,-.21),diff)
    keyhole=cylinder(m,0,72.8,.410,-1.23,-.49)
    boolean(m,keyhole,box(m,(.345,-1.24,72),(1,-.48,74)),diff)
    boolean(m,flange,keyhole,diff)
    # Space for the stationary bearing retainer and its M4 socket heads.
    relief=cylinder(m,0,72.8,2.4,-.97,-.49)
    boolean(m,relief,cylinder(m,0,72.8,.85,-.98,-.48),diff)
    boolean(m,flange,relief,diff)
    reinforcement=cylinder(m,0,72.8,2.4,-1.22,-1.2)
    boolean(m,reinforcement,cylinder(m,0,72.8,.85,-1.23,-1.19),diff)
    boolean(m,flange,reinforcement,union)
    # A transverse stock M3 x 20-25 bolt is accessible from +X; the nut
    # enters the open -X channel. No fastener occupies the GT2 socket.
    for solid in (hub,flange):
        boolean(m,solid,cylinder_x(m,-.85,72.8,.17,-4.5,4.5),diff)
    for lo,hi in ((.7,4.5),(-4.5,-.7)):
        boolean(m,flange,box(m,(lo,-1.23,72.5),(hi,-.49,73.1)),diff)
    flange=wire_flange_geometry(m,flange)
    parts=[('J6_service_keyed_tool_flange',flange),('J6_service_GT2_hub_front_encoder',hub)]
    rows=install_parts(comp,source,parts,None if dry_run else 'Separable J6 flange and front encoder hub')
    if not dry_run:disk_occ.isLightBulbOn=False
    return {'parts':rows,'dry_run':dry_run,'journal_od_mm':7.9,'bearing_bore_mm':8,
        'key_flat_x_mm':3.3,'flange_key_clearance_mm':.15,
        'retention':'M3 x 20-25 transverse bolt and captive-between-channel-walls M3 nut; hub shoulder and flange collar capture inner race',
        'bearing_installation':'Remove flange/cross-bolt; slide 608 over exposed 7.9 mm journal; refit keyed flange and cross-bolt',
        'encoder_slots':96,'encoder_translation_y_mm':-56,'motor_translation_y_mm':5,
        'physical_retention_load_verified':False,'saved':False}


def wrist_service_case(design, occurrence, source, dry_run):
    """Open J5 encoder base, front J6 sensing and rear-insert motor bay.

    Fixed datums match the inspected canonical native wrist. No external ears.
    Original geometry is preserved hidden after the entire trial validates.
    """
    if occurrence.name!='J5_Rotating_and_J6_Drum:1' or source.name!='Body1':
        raise ValueError('Requires the inspected original J5/J6 wrist body')
    comp=source.parentComponent
    if occurrence.component!=comp:raise ValueError('Wrist occurrence context mismatch')
    if any(b.name.startswith('Wrist_internal_') for b in comp.bRepBodies):
        raise ValueError('Wrist repair already exists; inspect before repeating')
    m=fusion.TemporaryBRepManager.get()
    diff=fusion.BooleanTypes.DifferenceBooleanType
    union=fusion.BooleanTypes.UnionBooleanType
    common=fusion.BooleanTypes.IntersectionBooleanType
    stock=m.copy(source)
    shell=cylinder(m,0,72.8,4.65,-.3,8.6)
    boolean(m,shell,cylinder(m,0,72.8,3.19,-.31,8.61),diff)
    boolean(m,stock,shell,union)
    # Replace the thin rear encoder walls and old motor bulkhead as solid
    # stock, then cut a single rear-open motor bay with a new front bulkhead.
    boolean(m,stock,cylinder(m,0,72.8,3.2,2.4,8.6),union)
    boolean(m,stock,cylinder(m,0,72.8,3.10,3.3,8.61),diff)
    boolean(m,stock,cylinder(m,0,72.8,1.12,2.89,3.31),diff)
    for x in (-1.55,1.55):
        for z in (71.25,74.35):
            boolean(m,stock,cylinder(m,x,z,.17,2.89,3.31),diff)
    # Front sensor pocket. The central bearing boss stays continuous to
    # its rear shoulder; no 0.3/0.5 mm membranes are retained.
    pocket=cylinder(m,0,72.8,3.45,.05,2.9)
    boolean(m,pocket,cylinder(m,0,72.8,1.4,.04,.73),diff)
    boolean(m,stock,pocket,diff)
    boolean(m,stock,cylinder(m,0,72.8,1.1075,-.31,.48),diff)
    boolean(m,stock,cylinder(m,0,72.8,.85,.48,.74),diff)
    # Internal 6 mm harness passage through the 4 mm motor bulkhead.
    boolean(m,stock,cylinder(m,0,75.65,.3,2.89,3.31),diff)
    # Lower the J5 encoder pocket by 4.5 mm. Its 2.5 mm ceiling separates
    # it from the enlarged front J6 chamber, including at their intersection.
    old_pocket=cylinder_z(m,0,4.5,3.1,67.0,69.65)
    boolean(m,old_pocket,cylinder_z(m,0,4.5,.55,66.99,69.66),diff)
    boolean(m,stock,old_pocket,diff)
    ceiling=cylinder_z(m,0,4.5,3.1,69.1,69.65)
    boolean(m,ceiling,cylinder_z(m,0,4.5,.55,69.09,69.66),diff)
    boolean(m,stock,ceiling,union)
    # Independent J5 base, front bearing cap and rear motor cover.
    base=boolean(m,m.copy(stock),box(m,(-8,-8,60),(8,12,68.39)),common)
    case=boolean(m,m.copy(stock),box(m,(-8,-8,68.41),(8,12,82)),common)
    front=boolean(m,m.copy(case),box(m,(-8,-.31,60),(8,.74,82)),common)
    boolean(m,case,box(m,(-8,-1,60),(8,.76,82)),diff)
    rear=cylinder(m,0,72.8,4.65,8.62,9.42)
    # Four axial bolts in the thick continuous cylinder join front cap
    # and rear cover to the case. Heads and all inserts stay inside OD93.
    for angle in (45,135,225,315):
        x=3.98*math.cos(math.radians(angle))
        z=72.8+3.98*math.sin(math.radians(angle))
        boolean(m,front,cylinder(m,x,z,.65,-.3,.4),union)
        boolean(m,case,cylinder(m,x,z,.55,.76,1.81),union)
        boolean(m,front,cylinder(m,x,z,.22,-.31,.75),diff)
        boolean(m,front,cylinder(m,x,z,.4,-.31,.15),diff)
        boolean(m,case,cylinder(m,x,z,.28,.75,1.56),diff)
        boolean(m,rear,cylinder(m,x,z,.22,8.61,9.43),diff)
        boolean(m,rear,cylinder(m,x,z,.4,8.97,9.43),diff)
        boolean(m,case,cylinder(m,x,z,.28,7.79,8.61),diff)
    # Bottom-access M4 fasteners for the removable J5 base. These sit
    # in the enlarged case, radially outside the 62 mm encoder pocket.
    collar=cylinder_z(m,0,4.5,4.3,66.32,68.39)
    boolean(m,collar,cylinder_z(m,0,4.5,3.3,66.31,68.40),diff)
    boolean(m,collar,box(m,(-8,8.6,60),(8,12,82)),diff)
    boolean(m,base,collar,union)
    upper_collar=cylinder_z(m,0,4.5,4.3,68.41,69.49)
    boolean(m,upper_collar,cylinder_z(m,0,4.5,3.1,68.40,69.50),diff)
    boolean(m,upper_collar,box(m,(-8,-8,60),(8,.76,82)),diff)
    boolean(m,upper_collar,box(m,(-8,8.6,60),(8,12,82)),diff)
    boolean(m,case,upper_collar,union)
    for angle in (45,135,225,315):
        x=3.65*math.cos(math.radians(angle));y=4.5+3.65*math.sin(math.radians(angle))
        boolean(m,base,cylinder_z(m,x,y,.22,66.31,68.40),diff)
        boolean(m,base,cylinder_z(m,x,y,.4,66.31,66.78),diff)
        boolean(m,case,cylinder_z(m,x,y,.28,68.40,69.22),diff)
    # Outer-race retention: removable front plate with three internal M4
    # mounting pads. Hub shoulder and keyed flange retain the inner race.
    retainer=cylinder(m,0,72.8,1.6,-.52,-.22)
    boolean(m,retainer,cylinder(m,0,72.8,.85,-.53,-.21),diff)
    for angle in (75,195,315):
        x=1.8*math.cos(math.radians(angle));z=72.8+1.8*math.sin(math.radians(angle))
        boolean(m,front,cylinder(m,x,z,.55,-.3,.73),union)
        boolean(m,retainer,cylinder(m,x,z,.55,-.52,-.22),union)
        boolean(m,retainer,cylinder(m,x,z,.22,-.53,-.21),diff)
        boolean(m,front,cylinder(m,x,z,.28,-.23,.74),diff)
    boolean(m,front,cylinder(m,0,72.8,1.62,-.31,-.22),diff)
    for angle in (75,195,315):
        x=1.8*math.cos(math.radians(angle));z=72.8+1.8*math.sin(math.radians(angle))
        boolean(m,front,cylinder(m,x,z,.56,-.31,-.22),diff)
    boolean(m,front,cylinder(m,-1.8,70.68,.3,-.31,.75),diff)
    parts=[('Wrist_internal_J5_service_base',base),('Wrist_internal_J6_main_case',case),
        ('Wrist_internal_J6_front_cap',front),('Wrist_internal_J6_motor_cover',rear),
        ('Wrist_internal_J6_bearing_retainer',retainer)]
    rows=install_parts(comp,source,parts,None if dry_run else 'Serviceable J5 J6 internal wrist cartridge')
    return {'parts':rows,'dry_run':dry_run,'outside_diameter_mm':93,
        'J5_encoder_translation_z_mm':-4.5,'J6_encoder_translation_y_mm':-56,
        'J6_motor_translation_y_mm':5,'rear_encoder_chamber_removed':True,
        'external_flanges_or_bolt_ears':False,'physical_fit_verified':False,'saved':False}


def relocate_wrist_reference(design, source, hardware, fixed_to, dry_run):
    """Preserve a real hardware reference and rigidly attach its relocated copy.

    Each bounded call handles one named physical assembly. Geometry is copied
    in its inspected world frame, so shared source components and their rigid
    groups are never modified or deleted.
    """
    shifts={
        'J4_17HE15_1504S_Motor:1':(0,-.15,0),
        'J6_H2010_Internal_A:1':(0,-5.6,0),
        'J6_H2010_Internal_B:1':(0,-5.6,0),
        'J6_Ender3_Home_Switch_Internal:1':(0,-5.6,0),
        'J6_Creality_42_34_Motor:1':(0,.5,0),
        'J6_2GT_Pulley_Intact:1':(0,.5,0),
        'J5_H2010_Internal_A:1':(0,0,-.45),
        'J5_H2010_Internal_B:1':(0,0,-.45),
        'J5_Ender3_Home_Switch_Internal:1':(0,0,-.45),
        'J5_96Slot_Encoder_Disk_Internal:1':(0,0,-.45)}
    if source.name not in shifts or hardware.name!='Hardware:1':
        raise ValueError('Outside reviewed wrist hardware relocation')
    expected='J5_Rotating_and_J6_Drum:1'
    if source.name.startswith('J4_'):expected='J4_Stationary_54T_Drum:1'
    if source.name.startswith('J5_') and '96Slot' not in source.name:
        expected='J4_Rotating_and_J5_54T_Drum:1'
    if fixed_to.name!=expected:raise ValueError('Wrong stationary/moving attachment')
    name=source.name.rsplit(':',1)[0]+'_Service'
    if any(o.component.name==name for o in hardware.component.occurrences):
        raise ValueError('Relocated reference exists; inspect before repeating')
    m=fusion.TemporaryBRepManager.get();translation=core.Matrix3D.create()
    translation.translation=core.Vector3D.create(*shifts[source.name])
    copies=[]
    for occurrence in design.rootComponent.allOccurrences:
        path=occurrence.fullPathName
        if path!=source.fullPathName and not path.startswith(source.fullPathName+'+'):
            continue
        for body in occurrence.bRepBodies:
            placed=m.copy(body)
            if not m.transform(placed,translation):raise RuntimeError('Reference translation failed')
            copies.append((body,placed))
    if not copies:raise ValueError('No native reference geometry found')
    result={'source':source.fullPathName,'copy_name':name,'bodies':len(copies),
        'translation_mm':[x*10 for x in shifts[source.name]],'rigid_to':fixed_to.fullPathName,
        'dry_run':dry_run,'physical_mount_verified':False}
    if dry_run:return result
    child=hardware.component.occurrences.addNewComponent(core.Matrix3D.create())
    child.component.name=name
    feature=child.component.features.baseFeatures.add();feature.name='Relocated real hardware reference'
    feature.startEdit()
    try:
        for original,placed in copies:
            added=child.component.bRepBodies.add(placed,feature)
            added.name=original.name;added.appearance=original.appearance
    finally:feature.finishEdit()
    placed_occ=child.createForAssemblyContext(hardware)
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    joint=design.rootComponent.asBuiltJoints.createInput(placed_occ,fixed_to,None)
    joint.setAsRigidJointMotion()
    design.rootComponent.asBuiltJoints.add(joint).name=name+' rigid attachment'
    source.isLightBulbOn=False
    result['occurrence_token']=placed_occ.entityToken
    return result


def trim_wrist_rear_clearance(design, occurrence, bodies):
    if occurrence.name!='J5_Rotating_and_J6_Drum:1':raise ValueError('Wrong wrist')
    required={'Wrist_internal_J5_service_base','Wrist_internal_J6_main_case'}
    if {b.name for b in bodies}!=required:raise ValueError('Wrong collar bodies')
    m=fusion.TemporaryBRepManager.get();parts=[]
    for body in bodies:
        solid=m.copy(body)
        boolean(m,solid,box(m,(-8,8.6,60),(8,12,82)),fusion.BooleanTypes.DifferenceBooleanType)
        parts.append((body.name+'_rear_clearance',solid))
    for body,part in zip(bodies,parts):install_parts(body.parentComponent,body,[part],None)
    rows=[]
    for body,part in zip(bodies,parts):
        rows+=install_parts(body.parentComponent,body,[part],'Internal rear cover clearance')
    return {'parts':rows,'collar_rear_y_mm':86,'cover_front_y_mm':86.2,'gap_mm':.2}


def gripper_switch_access(design, housing_occ, housing, jaw_occ, jaw,
                          switch_occ, switch, hardware, dry_run):
    if (housing_occ.name!='Gripper_Housing:1' or housing.name!='Gripper_internal_mount_housing'
        or jaw_occ.name!='Gripper_Grooved_Jaw_Right:1'
        or switch_occ.name!='Gripper_Ender3_Home_Switch_Internal:1'
        or hardware.name!='Hardware:1'):
        raise ValueError('Requires the inspected native gripper housing, right rack and real switch')
    if any(b.name=='Gripper_service_minus_z_housing' for b in housing.parentComponent.bRepBodies):
        raise ValueError('Gripper home repair already exists; inspect before repeating')
    m=fusion.TemporaryBRepManager.get();union=fusion.BooleanTypes.UnionBooleanType
    diff=fusion.BooleanTypes.DifferenceBooleanType;common=fusion.BooleanTypes.IntersectionBooleanType
    case=cardinal_gripper_housing(m,housing);rack=m.copy(jaw)
    # Keep the locked -Z pocket. Rotate the lever into the lower right
    # rack's -X approach and open the rear face for installation/service.
    boolean(m,case,box(m,(-1.76,-2.85,70),(.96,-1.219,72.1)),diff)
    for lo,hi in (((.32,-3.68,71.21),(3.18,-1.54,71.52)),
                  ((.87,-2.55,70.35),(3.18,-1.54,71.52)),
                  ((.77,-2.55,70.10),(3.18,-1.54,70.66))):
        boolean(m,case,box(m,lo,hi),diff)
    boolean(m,case,cylinder(m,-1.8,70.68,.3,-3.68,-1.219),diff)
    # Sweep envelopes preserve >=2.5 mm of the continuous outer cylinder;
    # a single large rectangular cut would leave a thin lower corner.
    boolean(m,rack,box(m,(2.35,-3.67,71.24),(3.15,-2.7,71.49)),union)
    boolean(m,rack,box(m,(2.9,-3.67,71.24),(3.15,-2.18,71.49)),union)
    boolean(m,rack,box(m,(2.9,-2.52,70.38),(3.15,-2.18,71.49)),union)
    boolean(m,rack,box(m,(2.8,-2.52,70.13),(3.15,-2.18,70.63)),union)
    placed=m.copy(switch);shift=core.Matrix3D.create()
    shift.setToRotation(math.pi,core.Vector3D.create(0,1,0),core.Point3D.create(0,0,71.051))
    translation=shift.translation;translation.x-=.4;shift.translation=translation
    m.transform(placed,shift)
    if abs(placed.boundingBox.maxPoint.z-72.051)>.002:
        raise ValueError('Switch world-frame datum changed; requires occurrence-context body')
    # Removable printed keeper locates the two real 3.1 mm PCB holes.
    # Shoulders support the board; the flange captures the keeper axially.
    keeper=box(m,(-1.55,-1.62,70.072),(-.9,-1.24,72.08))
    for z in (70.301,71.801):
        boolean(m,keeper,cylinder(m,-1.2,z,.275,-1.83,-1.61),union)
        boolean(m,keeper,cylinder(m,-1.2,z,.145,-2.04,-1.82),union)
    boolean(m,keeper,cylinder(m,-1.8,70.68,.3,-1.63,-1.23),diff)
    parts=[('Gripper_service_minus_z_housing',case),('Gripper_minus_z_switch_keeper',keeper)]
    rows=install_parts(housing.parentComponent,housing,parts,None)
    rows+=install_parts(jaw.parentComponent,jaw,[('Gripper_right_rack_home_striker',rack)],None)
    # Replay the original failure: approach in the maintained -X closing
    # direction. The rigid switch lever is not artificially deformed.
    contacts=[]
    for travel in (0,10,18,19,20):
        moved=box(m,(2.8,-2.52,70.13),(3.15,-2.18,70.63));motion=core.Matrix3D.create()
        motion.translation=core.Vector3D.create(-travel/10,0,0);m.transform(moved,motion)
        overlap=m.copy(placed)
        if m.booleanOperation(overlap,moved,common) and overlap.isValid:
            vol=overlap.volume*1000
            if vol>1e-6:
                bb=overlap.boundingBox
                contacts.append({'travel_mm':travel,'overlap_mm3':vol,
                    'bounds_mm':[x*10 for x in list(bb.minPoint.asArray())+list(bb.maxPoint.asArray())]})
    if not contacts or contacts[0]['travel_mm']<18:
        raise RuntimeError('Striker must first meet the lever near the closed endpoint: '+str(contacts))
    result={'parts':rows,'dry_run':dry_run,'switch_translation_x_mm':-4,'switch_rotation_y_deg':180,
        'switch_location':'Internal -Z; original 700.51..720.51 mm vertical envelope preserved',
        'approach_contacts':contacts,'PCB_locating_pin_mm':2.9,'PCB_hole_mm':3.1,
        'access':'Rear pocket after front mounting bolts and gripper removal; keeper lifts out',
        'physical_switch_trip_verified':False,'saved':False}
    if dry_run:return result
    install_parts(housing.parentComponent,housing,parts,'Serviceable internal gripper home switch')
    install_parts(jaw.parentComponent,jaw,[('Gripper_right_rack_home_striker',rack)],'Printed lower rack home striker')
    child=hardware.component.occurrences.addNewComponent(core.Matrix3D.create())
    child.component.name='Gripper_Ender3_Home_Switch_MinusZ_Service'
    feature=child.component.features.baseFeatures.add();feature.startEdit()
    try:child.component.bRepBodies.add(placed,feature)
    finally:feature.finishEdit()
    located=child.createForAssemblyContext(hardware)
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    joint=design.rootComponent.asBuiltJoints.createInput(located,housing_occ,None)
    joint.setAsRigidJointMotion()
    design.rootComponent.asBuiltJoints.add(joint).name='Gripper service home switch fixed'
    switch_occ.isLightBulbOn=False
    result['switch_occurrence_token']=located.entityToken
    return result


def printable_cartridge_components(design, occurrence, bodies):
    """Give each reviewed printable solid its own native export component."""
    reviewed={
        'J1_Turret_and_J2_54T_Drum:1':'J2_service_',
        'J3_Stationary_60T_Drum:1':'J3_internal_',
        'J4_Stationary_54T_Drum:1':'J4_internal_',
        'J4_Rotating_and_J5_54T_Drum:1':'J5_internal_',
        'J5_Rotating_and_J6_Drum:1':'Wrist_internal_',
        'J6_Tool_Flange_Single_Body:1':'J6_service_',
        'Gripper_Housing:1':'Gripper_',
        'Gripper_Grooved_Jaw_Left:1':'Body1'}
    reviewed['Gripper_Grooved_Jaw_Right:1']='Gripper_right_rack_home_striker'
    if occurrence.name not in reviewed:raise ValueError('Outside reviewed cartridge assembly')
    comp=occurrence.component;prefix=reviewed[occurrence.name]
    if not bodies or len(bodies)>5:raise ValueError('Requires one bounded cartridge body set')
    for body in bodies:
        if (body.parentComponent!=comp or not body.name.startswith(prefix)
            or not body.isLightBulbOn or not body.isSolid or body.lumps.count!=1):
            raise ValueError('Requires the active reviewed printable solid')
        child_name='Gripper_left_rack_print' if occurrence.name=='Gripper_Grooved_Jaw_Left:1' else body.name
        if any(o.component.name==child_name for o in comp.occurrences):
            raise ValueError('Printable child exists; inspect before repeating')
    m=fusion.TemporaryBRepManager.get();members=core.ObjectCollection.create()
    members.add(occurrence);rows=[]
    for body in bodies:
        child=comp.occurrences.addNewComponent(core.Matrix3D.create());child.component.name=('Gripper_left_rack_print' if occurrence.name=='Gripper_Grooved_Jaw_Left:1' else body.name)
        feature=child.component.features.baseFeatures.add();feature.name='Single printable cartridge solid'
        feature.startEdit()
        try:child.component.bRepBodies.add(m.copy(body),feature)
        finally:feature.finishEdit()
        if child.component.bRepBodies.count!=1:raise RuntimeError('Printable component is not single-body')
        added=child.component.bRepBodies.item(0);added.name='Body1';added.appearance=body.appearance
        if abs(added.volume-body.volume)>1e-7:raise RuntimeError('Printable body copy changed volume')
        context=child.createForAssemblyContext(occurrence);members.add(context)
        rows.append({'source_body':body.name,'occurrence':context.fullPathName,'body':'Body1',
            'occurrence_token':context.entityToken,'body_token':added.entityToken})
        body.isLightBulbOn=False
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    design.rootComponent.rigidGroups.add(members,True).name=occurrence.name+' printable cartridge sections'
    return {'parts':rows,'existing_parent_joints_preserved':True,'single_body_components':True}


def inspect_gripper_drive_constraints(design, joint):
    if joint.name!='Gripper Pinion (24BYJ48)':raise ValueError('Wrong gripper drive')
    native=getattr(joint,'nativeObject',None) or joint
    rows=[]
    for comp in design.allComponents:
        for group in comp.rigidGroups:
            occurrences=list(group.occurrences)
            paths=[o.fullPathName for o in occurrences]
            if any('Grip' in p or 'Gripper' in p for p in paths):
                rows.append({'owner':comp.name,'name':group.name,'suppressed':group.isSuppressed,
                    'include_children':getattr(group,'isIncludeChildComponents',None),'members':paths})
    return {'joint':joint.name,'locked':getattr(native,'isLocked',None),
        'suppressed':native.isSuppressed,'native_angle_rad':native.jointMotion.rotationValue,
        'proxy_angle_rad':joint.jointMotion.rotationValue,
        'joint_owner':native.parentComponent.name,
        'occurrence_one':{'name':joint.occurrenceOne.fullPathName,'grounded':joint.occurrenceOne.isGrounded},
        'occurrence_two':{'name':joint.occurrenceTwo.fullPathName,'grounded':joint.occurrenceTwo.isGrounded},
        'rigid_groups':rows,'document_changed':False}


def wire_flange_geometry(m,source):
    """Enclosed circumferential cable space outside the 608 retainer.

    The continuous outer band closes the large radial bolt-entry slots.
    M3 bolt/nut enter through the open front before mounting the gripper;
    a straight hex key reaches the head through the 3.4 mm radial port.
    """
    union=fusion.BooleanTypes.UnionBooleanType;diff=fusion.BooleanTypes.DifferenceBooleanType
    solid=m.copy(source)
    band=cylinder(m,0,72.8,4.43,-1.2,-.4)
    boolean(m,band,cylinder(m,0,72.8,3.5,-1.21,-.39),diff)
    boolean(m,solid,band,union)
    # Fill the superseded corner insert pockets. The cardinal pattern
    # keeps every M4 shaft out of the lower rack striker's swept path.
    for x in (-2.6,2.6):
        for z in (70.2,75.4):boolean(m,solid,cylinder(m,x,z,.281,-1.2,-.4),union)
    for x,z in ((-3.68,72.8),(3.68,72.8),(0,69.12),(0,76.48)):
        boolean(m,solid,cylinder(m,x,z,.28,-1.21,-.39),diff)
    boolean(m,solid,cylinder_x(m,-.85,72.8,.17,-4.5,4.5),diff)
    groove=cylinder(m,0,72.8,3.13,-.95,-.39)
    boolean(m,groove,cylinder(m,0,72.8,2.4,-.96,-.38),diff)
    boolean(m,solid,groove,diff)
    boolean(m,solid,cylinder(m,-1.8,70.68,.3,-1.23,-.94),diff)
    return solid


def add_internal_gripper_wire_route(design, flange_occ, flange, cap_occ, cap, dry_run):
    if (flange_occ.name!='J6_Tool_Flange_Single_Body:1'
        or flange.name!='J6_service_keyed_tool_flange'
        or cap_occ.name!='J5_Rotating_and_J6_Drum:1'
        or cap.name!='Wrist_internal_J6_front_cap'):
        raise ValueError('Requires the inspected keyed J6 plate and stationary front cap')
    m=fusion.TemporaryBRepManager.get()
    plate=wire_flange_geometry(m,flange);front=m.copy(cap)
    boolean(m,front,cylinder(m,-1.8,70.68,.3,-.31,.75),fusion.BooleanTypes.DifferenceBooleanType)
    plate_parts=[('J6_service_keyed_tool_flange_wired',plate)]
    cap_parts=[('Wrist_internal_J6_front_cap_wired',front)]
    rows=install_parts(flange.parentComponent,flange,plate_parts,None)
    rows+=install_parts(cap.parentComponent,cap,cap_parts,None)
    if not dry_run:
        install_parts(flange.parentComponent,flange,plate_parts,'Internal gripper cable channel')
        install_parts(cap.parentComponent,cap,cap_parts,'Front sensing internal cable port')
    return {'parts':rows,'dry_run':dry_run,'port_diameter_mm':6,
        'annular_channel_radii_mm':[24,31.3],'annular_channel_axial_space_mm':6.5,
        'remaining_flange_web_mm':2.5,'insert_outer_diameter_mm':5.85,
        'minimum_radial_insert_ligament_mm':36.8-5.85/2-31.3,
        'routing':'Gripper -Z pocket to rotating plate port, internal annular slack space, fixed cap port, front J6 chamber',
        'physical_harness_sweep_verified':False,'saved':False}


def cardinal_gripper_housing(m,source):
    solid=m.copy(source);diff=fusion.BooleanTypes.DifferenceBooleanType
    union=fusion.BooleanTypes.UnionBooleanType
    for x in (-2.6,2.6):
        for z in (70.2,75.4):boolean(m,solid,cylinder(m,x,z,.401,-4.3,-1.22),union)
    for x,z in ((-3.68,72.8),(3.68,72.8),(0,69.12),(0,76.48)):
        boolean(m,solid,cylinder(m,x,z,.22,-4.31,-1.21),diff)
        boolean(m,solid,cylinder(m,x,z,.4,-4.31,-3.85),diff)
    # Reopen the -Z striker envelopes where the old lower corner hole was.
    for lo,hi in (((.32,-3.68,71.21),(3.18,-1.54,71.52)),
                  ((.87,-2.55,70.35),(3.18,-1.54,71.52)),
                  ((.77,-2.55,70.10),(3.18,-1.54,70.66))):
        boolean(m,solid,box(m,lo,hi),diff)
    return solid


def repattern_gripper_mount(design,housing_occ,housing,flange_occ,flange,jaw_occ,jaw,dry_run):
    if (housing_occ.name!='Gripper_Housing:1' or housing.name!='Gripper_service_minus_z_housing'
        or flange_occ.name!='J6_Tool_Flange_Single_Body:1'
        or flange.name!='J6_service_keyed_tool_flange_wired'
        or jaw_occ.name!='Gripper_Grooved_Jaw_Right:1'
        or jaw.name!='Gripper_right_rack_home_striker'):
        raise ValueError('Requires the current -Z gripper repair and wired J6 plate')
    m=fusion.TemporaryBRepManager.get();common=fusion.BooleanTypes.IntersectionBooleanType
    case=cardinal_gripper_housing(m,housing);plate=wire_flange_geometry(m,flange)
    old=[];new=[];tests=0
    for travel in (0,5,10,15,20):
        rack=m.copy(jaw);shift=core.Matrix3D.create()
        shift.translation=core.Vector3D.create(-travel/10,0,0);m.transform(rack,shift)
        for label,axes,findings in (('old',[(x,z) for x in (-2.6,2.6) for z in (70.2,75.4)],old),
            ('new',[(-3.68,72.8),(3.68,72.8),(0,69.12),(0,76.48)],new)):
            for x,z in axes:
                clearance=cylinder(m,x,z,.22,-3.85,-.4);tests+=1
                rb=rack.boundingBox;cb=clearance.boundingBox
                if any(a>b or c>d for a,b,c,d in zip(rb.minPoint.asArray(),cb.maxPoint.asArray(),cb.minPoint.asArray(),rb.maxPoint.asArray())):
                    continue
                overlap=m.copy(rack)
                if m.booleanOperation(overlap,clearance,common) and overlap.isValid and overlap.volume>1e-9:
                    findings.append({'travel_mm':travel,'axis_xz_mm':[x*10,z*10],
                        'overlap_mm3':overlap.volume*1000})
    if not old:raise RuntimeError('Original corner-bolt collision was not reproduced')
    if new:raise RuntimeError('Cardinal bolt pattern intersects moving rack: '+str(new))
    hp=[('Gripper_service_minus_z_housing_cardinal',case)]
    fp=[('J6_service_keyed_tool_flange_wired_cardinal',plate)]
    rows=install_parts(housing.parentComponent,housing,hp,None)
    rows+=install_parts(flange.parentComponent,flange,fp,None)
    if not dry_run:
        install_parts(housing.parentComponent,housing,hp,'Recessed M4 axes clear lower rack striker')
        install_parts(flange.parentComponent,flange,fp,'Matching internal cardinal M4 inserts')
    return {'parts':rows,'dry_run':dry_run,'bolt_circle_radius_mm':36.8,
        'old_corner_pattern_findings':old,'cardinal_pattern_findings':new,
        'clearance_envelope_diameter_mm':4.4,'compared_pairs':tests,
        'external_ears':False,'physical_fastener_fit_verified':False,'saved':False}


def annular_join_y(body,centers,outer,inner,start,end,name):
    """Native one-body join, preserving the print component's single solid."""
    comp=body.parentComponent
    if comp.bRepBodies.count!=1:raise ValueError('Internal reinforcement requires one printable body')
    normal=comp.xZConstructionPlane.geometry.normal.y
    inp=comp.constructionPlanes.createInput()
    inp.setByOffset(comp.xZConstructionPlane,core.ValueInput.createByReal(start if normal>0 else -start))
    plane=comp.constructionPlanes.add(inp);sketch=comp.sketches.add(plane)
    for x,z in centers:
        p=sketch.modelToSketchSpace(core.Point3D.create(x,start,z))
        for r in (outer,inner):sketch.sketchCurves.sketchCircles.addByCenterRadius(p,r)
    profiles=core.ObjectCollection.create();area=math.pi*(outer*outer-inner*inner)
    for profile in sketch.profiles:
        if abs(profile.areaProperties().area-area)<1e-6:profiles.add(profile)
    if profiles.count!=len(centers):raise RuntimeError('Annular support profiles did not resolve uniquely')
    join=comp.features.extrudeFeatures.createInput(profiles,fusion.FeatureOperations.JoinFeatureOperation)
    join.setDistanceExtent(False,core.ValueInput.createByReal((end-start)*(1 if normal>0 else -1)))
    feature=comp.features.extrudeFeatures.add(join);feature.name=name
    sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    if comp.bRepBodies.count!=1 or comp.bRepBodies.item(0).lumps.count!=1:
        raise RuntimeError('Internal supports did not preserve one connected solid')
    return feature


def reinforce_wrist_internal_fasteners(design,cap_occ,case_occ):
    expected={'Wrist_internal_J6_front_cap_wired','Wrist_internal_J6_main_case_rear_clearance'}
    if {cap_occ.component.name,case_occ.component.name}!=expected:
        raise ValueError('Requires the reviewed single-body wrist cap and main case components')
    if cap_occ.component.name!='Wrist_internal_J6_front_cap_wired':raise ValueError('Wrong front cap')
    for occurrence in (cap_occ,case_occ):
        if occurrence.component.bRepBodies.count!=1:raise ValueError('Expected one printable solid')
        if occurrence.component.attributes.itemByName('ArmothyAssemblyAccess','InsertLigaments'):
            raise ValueError('Supports already installed; inspect before repeating')
    centers=[(3.98*math.cos(math.radians(a)),72.8+3.98*math.sin(math.radians(a))) for a in (45,135,225,315)]
    cap=cap_occ.component.bRepBodies.item(0);case=case_occ.component.bRepBodies.item(0)
    annular_join_y(cap,centers,.65,.4,-.3,.4,'Internal cap counterbore side walls 2.5 mm')
    annular_join_y(case,centers,.55,.28,.76,1.81,'Internal M4 insert support for 5.85 mm OD')
    pads=[(1.8*math.cos(math.radians(a)),72.8+1.8*math.sin(math.radians(a))) for a in (75,195,315)]
    # Make these intentional through insert bores, eliminating the 1.5 mm
    # blind-end membranes without moving readers or the bearing shoulder.
    cut_y_circles(cap,pads,.28,-.23,.74,'Open bearing-retainer insert bores')
    for occurrence in (cap_occ,case_occ):
        occurrence.component.attributes.add('ArmothyAssemblyAccess','InsertLigaments',
            '8 mm M4 inserts, OD 5.85 mm; radial plastic >=2.575 mm; cap counterbore walls >=2.5 mm')
    return {'cap_counterbore_radial_wall_mm':2.5,'insert_radial_wall_mm':2.575,
        'bearing_retainer_insert_pockets':'Through; no thin rear membranes',
        'outside_diameter_mm':93,'external_ears':False,'physical_insert_fit_verified':False}


def fix_gripper_keeper_and_bridge(design,keeper_occ,rack_occ):
    if (keeper_occ.component.name!='Gripper_minus_z_switch_keeper'
        or rack_occ.component.name!='Gripper_right_rack_home_striker'):
        raise ValueError('Requires the current individual keeper and lower rack components')
    for occ in (keeper_occ,rack_occ):
        if occ.component.bRepBodies.count!=1:raise ValueError('Requires single-body print components')
        if occ.component.attributes.itemByName('ArmothyAssemblyAccess','LeverBodyClearance'):
            raise ValueError('Correction exists; inspect before repeating')
    comp=keeper_occ.component;keeper=comp.bRepBodies.item(0)
    entities=core.ObjectCollection.create();entities.add(keeper)
    move=core.Matrix3D.create();move.translation=core.Vector3D.create(-.4,0,0)
    comp.features.moveFeatures.add(comp.features.moveFeatures.createInput(entities,move)).name='Keeper pins on actual PCB hole axes'
    keeper=comp.bRepBodies.item(0)
    cut_y_circles(keeper,[(-1.8,70.68)],.3,-1.63,-1.23,'Clear internal gripper wire port')
    comp=rack_occ.component;rack=comp.bRepBodies.item(0)
    normal=comp.xZConstructionPlane.geometry.normal.y
    inp=comp.constructionPlanes.createInput();start=-2.7;end=-2.17
    inp.setByOffset(comp.xZConstructionPlane,core.ValueInput.createByReal(start if normal>0 else -start))
    plane=comp.constructionPlanes.add(inp);sketch=comp.sketches.add(plane)
    sketch.sketchCurves.sketchLines.addTwoPointRectangle(
        sketch.modelToSketchSpace(core.Point3D.create(2.34,start,71.239)),
        sketch.modelToSketchSpace(core.Point3D.create(2.9,start,71.491)))
    cut=comp.features.extrudeFeatures.createInput(sketch.profiles.item(0),fusion.FeatureOperations.CutFeatureOperation)
    cut.participantBodies=[rack]
    cut.setDistanceExtent(False,core.ValueInput.createByReal((end-start)*(1 if normal>0 else -1)))
    comp.features.extrudeFeatures.add(cut).name='Striker bridge clears microswitch body'
    sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    for occ in (keeper_occ,rack_occ):
        if occ.component.bRepBodies.count!=1 or occ.component.bRepBodies.item(0).lumps.count!=1:
            raise RuntimeError('Correction did not preserve one connected printable solid')
        occ.component.attributes.add('ArmothyAssemblyAccess','LeverBodyClearance','Actual PCB holes x=-12 mm; bridge stops at y=-27 mm')
    return {'keeper_hole_x_mm':-12,'keeper_pin_diameter_mm':2.9,'PCB_hole_diameter_mm':3.1,
        'bridge_front_y_mm':-27,'microswitch_front_y_mm':-26.5,
        'retained_axial_bridge_width_mm':2.5,'physical_fit_verified':False}


def close_unused_wrist_void(design,occurrence):
    comp=occurrence.component
    if comp.name!='Wrist_internal_J6_main_case_rear_clearance' or comp.bRepBodies.count!=1:
        raise ValueError('Requires the reviewed single-body main wrist case')
    if comp.attributes.itemByName('ArmothyAssemblyAccess','J5CeilingClosed'):
        raise ValueError('Upper void already closed; inspect before repeating')
    body=comp.bRepBodies.item(0)
    inside=body.pointContainment(core.Point3D.create(4.5,5.2,72.8))
    outside=body.pointContainment(core.Point3D.create(0,5.2,72.8))
    if inside==outside:raise RuntimeError('Native solid/void controls did not resolve')
    def probes():
        return [{'z_mm':z*10,'inside_case':body.pointContainment(core.Point3D.create(0,5.2,z))==inside}
                for z in (69.05,69.2,69.5,69.675,69.8)]
    def wall_distance(plane_z):
        planes=[];cylinders=[]
        for face in body.faces:
            g=face.geometry
            if g.objectType=='adsk::core::Plane' and abs(g.normal.z)>.99 and abs(g.origin.z-plane_z)<1e-6:
                planes.append(face)
            if (g.objectType=='adsk::core::Cylinder' and abs(g.axis.y)>.99 and
                abs(g.radius-3.1)<1e-6 and abs(g.origin.z-72.8)<1e-6 and face.boundingBox.minPoint.y>3.29):
                cylinders.append(face)
        if not planes or not cylinders:raise RuntimeError('Native separating-wall faces not found')
        results=[core.Application.get().measureManager.measureMinimumDistance(
            a.createForAssemblyContext(occurrence),b.createForAssemblyContext(occurrence))
            for a in planes for b in cylinders]
        result=min(results,key=lambda r:r.value)
        return {'distance_mm':result.value*10,
            'witness_one_mm':[v*10 for v in result.positionOne.asArray()],
            'witness_two_mm':[v*10 for v in result.positionTwo.asArray()]}
    before=probes()
    if [p['inside_case'] for p in before]!=[False,True,False,True,False]:
        raise ValueError('Upper wrist cavity differs from reviewed geometry: '+str(before))
    before_wall=wall_distance(69.65)
    if before_wall['distance_mm']>2.5:raise ValueError('Thin separator not reproduced; do not edit')
    inp=comp.constructionPlanes.createInput();inp.setByOffset(comp.xYConstructionPlane,core.ValueInput.createByReal(69.34))
    plane=comp.constructionPlanes.add(inp);sketch=comp.sketches.add(plane)
    p=sketch.modelToSketchSpace(core.Point3D.create(0,4.5,69.34))
    for r in (3.1,.55):sketch.sketchCurves.sketchCircles.addByCenterRadius(p,r)
    profiles=core.ObjectCollection.create();area=math.pi*(3.1**2-.55**2)
    for profile in sketch.profiles:
        if abs(profile.areaProperties().area-area)<1e-5:profiles.add(profile)
    if profiles.count!=1:raise RuntimeError('Upper void closure profile is not unique')
    join=comp.features.extrudeFeatures.createInput(profiles,fusion.FeatureOperations.JoinFeatureOperation)
    join.setDistanceExtent(False,core.ValueInput.createByReal(.31))
    comp.features.extrudeFeatures.add(join).name='Close abandoned J5 upper void and thicken motor floor'
    sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    body=comp.bRepBodies.item(0)
    after=probes();after_wall=wall_distance(69.1)
    if [p['inside_case'] for p in after]!=[False,True,True,True,False] or after_wall['distance_mm']<2.5:
        raise RuntimeError('Native wall closure verification failed')
    if comp.bRepBodies.count!=1 or body.lumps.count!=1:raise RuntimeError('Wrist case is no longer one printable solid')
    comp.attributes.add('ArmothyAssemblyAccess','J5CeilingClosed','Native point containment and separating-face distance verified')
    return {'before_native_probes':before,'after_native_probes':after,
        'before_separator':before_wall,'after_separator':after_wall,'single_solid':True,
        'outside_diameter_mm':93,'physical_fit_verified':False}


def j5_cartridge(design, occurrence, body, dry_run):
    if occurrence.name!='J4_Rotating_and_J5_54T_Drum:1' or occurrence.component!=body.parentComponent:
        raise ValueError('Wrong resolved J5 stationary housing')
    comp=body.parentComponent
    if any(b.name.startswith('J5_internal_') for b in comp.bRepBodies):
        raise ValueError('J5 cartridge exists; inspect before repeating')
    if abs(body.boundingBox.maxPoint.z-66.3)>.002:
        raise ValueError('J5 bulkhead datum changed')
    m=fusion.TemporaryBRepManager.get();diff=fusion.BooleanTypes.DifferenceBooleanType
    common=fusion.BooleanTypes.IntersectionBooleanType;union=fusion.BooleanTypes.UnionBooleanType
    stock=m.copy(body)
    shell=cylinder_z(m,0,4.5,4.3,59.5,66.3)
    boolean(m,shell,cylinder_z(m,0,4.5,3.3,59.49,66.31),diff)
    boolean(m,stock,shell,union)
    motor=boolean(m,m.copy(stock),box(m,(-6,-5,63.59),(6,12,80)),diff)
    barrel=boolean(m,m.copy(stock),box(m,(-6,-5,63.61),(6,12,65.53)),common)
    cap=boolean(m,m.copy(stock),box(m,(-6,-5,65.55),(6,12,80)),common)
    # Tie bolts are wholly within the continuous 86 mm cylindrical wall.
    tie=[(3.65*math.cos(math.radians(a)),4.5+3.65*math.sin(math.radians(a))) for a in (45,135,225,315)]
    for x,y in tie:
        for solid in (barrel,cap):boolean(m,solid,cylinder_z(m,x,y,.22,63.58,66.31),diff)
        boolean(m,motor,cylinder_z(m,x,y,.22,62.65,63.60),diff)
        boolean(m,motor,cylinder_z(m,x,y,.28,62.79,63.60),diff)
        boolean(m,cap,cylinder_z(m,x,y,.4,65.85,66.31),diff)
    # Split through BOTH the can cavity and pilot bulkhead. A side cover
    # ending below the bulkhead would still trap the intact pressed pulley.
    cover=boolean(m,m.copy(motor),box(m,(.01,-5,59.5),(6,12,63.60)),common)
    boolean(m,motor,box(m,(-.01,-5,59.5),(6,12,63.60)),diff)
    for y in (1.1,7.9):
        for z in (60.5,62.1):
            boolean(m,motor,cylinder_x(m,y,z,.22,-1.5,.01),diff)
            boolean(m,motor,cylinder_x(m,y,z,.28,-.81,-.01),diff)
            boolean(m,cover,cylinder_x(m,y,z,.22,0,4.31),diff)
            boolean(m,cover,cylinder_x(m,y,z,.4,.45,4.31),diff)
    parts=[('J5_internal_motor_housing',motor),('J5_internal_motor_side_cover',cover),
        ('J5_internal_ring_barrel',barrel),('J5_internal_bearing_cap',cap)]
    rows=install_parts(comp,body,parts,None if dry_run else 'J5 smooth cylindrical service cartridge')
    return {'parts':rows,'dry_run':dry_run,'insert_od_mm':5.85,'insert_length_mm':8,
        'insert_bore_mm':5.6,'assembly_direction':'Motor enters from +X with side cover removed; M3 screws from +Z with ring barrel removed; planets from +Z with bearing cap removed',
        'outside_diameter_mm':86,'external_flanges_or_bolt_ears':False,
        'physical_fit_verified':False,'saved':False}


def j2_cartridge(design, occurrence, body, bore_mm, insert_length_mm, dry_run):
    if occurrence.component!=body.parentComponent:
        raise ValueError('Body does not belong to the resolved occurrence')
    if occurrence.name!='J1_Turret_and_J2_54T_Drum:1':
        raise ValueError('Resolved occurrence is not the inspected J2 housing')
    if not (4.8<=bore_mm<=6.2 and 4<=insert_length_mm<=8):
        raise ValueError('Insert outside the reviewed J2 boss envelope')
    comp=occurrence.component
    if any(b.name.startswith('J2_service_') for b in comp.bRepBodies):
        raise ValueError('Cartridge already exists; inspect instead of replaying')
    if not body.isSolid or body.lumps.count!=1:
        raise ValueError('Repair requires one solid source lump')
    bb=body.boundingBox
    expected=(-5.2,-5.2,10.95,5.2,5.2,22.7)
    actual=list(bb.minPoint.asArray())+list(bb.maxPoint.asArray())
    if max(abs(a-b) for a,b in zip(actual,expected))>.002:
        raise ValueError('J2 source bounds changed; inspect split datums again')
    manager=fusion.TemporaryBRepManager.get()
    diff=fusion.BooleanTypes.DifferenceBooleanType
    common=fusion.BooleanTypes.IntersectionBooleanType
    # Local 0.2 mm seams stop above the J1 turret. No split traverses the
    # turret or its encoder chamber. The motor case retains the load-bearing
    # rear neck; the barrel/cap can withdraw along +Y above the turret top.
    motor=boolean(manager,manager.copy(body),
        box(manager,(-6,.15,13.61),(6,6,24)),diff)
    barrel=boolean(manager,manager.copy(body),
        box(manager,(-6,.17,13.61),(6,2.01,24)),common)
    cap=boolean(manager,manager.copy(body),
        box(manager,(-6,2.03,13.61),(6,6,24)),common)
    centers=[(4*math.cos(math.radians(a)),18.2+4*math.sin(math.radians(a)))
             for a in (45,135,225,315)]
    # Four axial M4 tie bolts are inserted from the output side BEFORE the
    # rotating output drum. Barrel and cap use 4.4 mm clearance; inserts are
    # installed from the exposed motor-case mating face before assembly.
    for x,z in centers:
        for target in (barrel,cap):
            boolean(manager,target,cylinder(manager,x,z,.22,.14,2.81),diff)
        boolean(manager,motor,cylinder(manager,x,z,.22,-.9,.16),diff)
        boolean(manager,motor,cylinder(manager,x,z,bore_mm/20,
            .15-insert_length_mm/10,.16),diff)
        boolean(manager,cap,cylinder(manager,x,z,.4,2.35,2.81),diff)
    parts=[('J2_service_motor_housing',motor),
           ('J2_service_ring_barrel',barrel),('J2_service_bearing_cap',cap)]
    records=[]
    for name,solid in parts:
        if not solid.isSolid or solid.lumps.count!=1:
            raise RuntimeError(name+' is not one connected solid')
        bounds=solid.boundingBox
        records.append({'name':name,'volume_mm3':solid.volume*1000,
            'bounds_mm':[v*10 for v in list(bounds.minPoint.asArray())+list(bounds.maxPoint.asArray())],
            'lumps':solid.lumps.count})
    result={'parts':records,'dry_run':dry_run,'insert_bore_mm':bore_mm,
        'insert_length_mm':insert_length_mm,'bolt_clearance_mm':4.4,
        'bolt_centers_local_mm':[[10*x,10*z] for x,z in centers],
        'assembly_direction':'+Y; motor M3 screws first, sun/planet stacks next, bearing cap last',
        'physical_fit_verified':False,'saved':False}
    if dry_run:return result
    feature=comp.features.baseFeatures.add()
    feature.name='J2 serviceable three-piece cartridge'
    feature.startEdit()
    try:
        for name,solid in parts:
            added=comp.bRepBodies.add(solid,feature)
            added.name=name
            added.appearance=body.appearance
    finally:
        feature.finishEdit()
    body.isLightBulbOn=False
    comp.attributes.add('ArmothyAssemblyAccess','J2Insert',
        'bore %.3f mm; length %.3f mm; physical hardware match required'%(bore_mm,insert_length_mm))
    return result


def j2_cap_counterbores(design, occurrence, body):
    """Recess M4 socket heads so they cannot foul the rotating J2 drum."""
    if occurrence.name!='J1_Turret_and_J2_54T_Drum:1' or body.name!='J2_service_bearing_cap':
        raise ValueError('Counterbores require the inspected J2 cartridge cap')
    if occurrence.component!=body.parentComponent:
        raise ValueError('Cap does not belong to the resolved occurrence')
    comp=body.parentComponent
    if any(f.name=='J2 recessed M4 tie-bolt heads' for f in comp.features.extrudeFeatures):
        raise ValueError('Counterbores already present; inspect before repeating')
    inp=comp.constructionPlanes.createInput()
    normal=comp.xZConstructionPlane.geometry.normal.y
    inp.setByOffset(comp.xZConstructionPlane,core.ValueInput.createByReal(2.8 if normal>0 else -2.8))
    plane=comp.constructionPlanes.add(inp)
    sketch=comp.sketches.add(plane)
    for a in (45,135,225,315):
        angle=math.radians(a)
        p=core.Point3D.create(4*math.cos(angle),2.8,18.2+4*math.sin(angle))
        sketch.sketchCurves.sketchCircles.addByCenterRadius(sketch.modelToSketchSpace(p),.4)
    profiles=core.ObjectCollection.create()
    for profile in sketch.profiles:profiles.add(profile)
    cut=comp.features.extrudeFeatures.createInput(profiles,fusion.FeatureOperations.CutFeatureOperation)
    cut.participantBodies=[body]
    cut.setDistanceExtent(False,core.ValueInput.createByReal(-.45 if normal>0 else .45))
    feature=comp.features.extrudeFeatures.add(cut)
    feature.name='J2 recessed M4 tie-bolt heads'
    sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    return {'counterbore_diameter_mm':8,'depth_mm':4.5,
        'remaining_cap_floor_mm':3.2,'head_access':'+Y before rotating drum installation',
        'physical_hardware_match_verified':False}


def stationary_cartridge(design, occurrence, body, target, bore_mm, insert_length_mm, dry_run):
    """J3/J4 cartridges with continuous thicker walls and internal bolts."""
    config={
        'J3':dict(name='J3_Stationary_60T_Drum:1',z=36.2,r=3.9,
            split_motor=4.26,split_cap=2.52,motor_sign=1,
            y0=1.7,y1=8.8,z_floor=-100,bolt_r=3.66,outer_r=4.35),
        'J4':dict(name='J4_Stationary_54T_Drum:1',z=54.2,r=3.4,
            split_motor=.4,split_cap=1.44,motor_sign=-1,
            y0=-3.8,y1=2,z_floor=-100,bolt_r=3.43,outer_r=4.1)}[target]
    if occurrence.name!=config['name'] or occurrence.component!=body.parentComponent:
        raise ValueError('Wrong resolved stationary cartridge target')
    if not (4.8<=bore_mm<=6.2 and 4<=insert_length_mm<=8):
        raise ValueError('Insert outside reviewed boss envelope')
    comp=body.parentComponent
    if any(b.name.startswith(target+'_internal_') for b in comp.bRepBodies):
        raise ValueError('Cartridge exists; inspect before repeating')
    bb=body.boundingBox
    if abs(bb.maxPoint.z-(config['z']+config['r']))>.002:
        raise ValueError('Stationary drum datum changed')
    m=fusion.TemporaryBRepManager.get()
    common=fusion.BooleanTypes.IntersectionBooleanType
    diff=fusion.BooleanTypes.DifferenceBooleanType
    union=fusion.BooleanTypes.UnionBooleanType
    stock=m.copy(body)
    shell=cylinder(m,0,config['z'],config['outer_r'],config['y0'],config['y1'])
    boolean(m,shell,cylinder(m,0,config['z'],config['r'],config['y0']-.01,config['y1']+.01),diff)
    boolean(m,stock,shell,union)
    sm,sc=config['split_motor'],config['split_cap']
    lower,upper=sorted((sm,sc));floor=config['z_floor']
    if config['motor_sign']<0:
        motor=boolean(m,m.copy(stock),box(m,(-6,sm-.01,floor),(6,12,70)),diff)
        cap=boolean(m,m.copy(stock),box(m,(-6,sc+.01,floor),(6,12,70)),common)
    else:
        motor=boolean(m,m.copy(stock),box(m,(-6,-12,floor),(6,sm+.01,70)),diff)
        cap=boolean(m,m.copy(stock),box(m,(-6,-12,floor),(6,sc-.01,70)),common)
    barrel=boolean(m,m.copy(stock),box(m,(-6,lower+.01,floor),(6,upper-.01,70)),common)
    centers=[(config['bolt_r']*math.cos(math.radians(a)),
              config['z']+config['bolt_r']*math.sin(math.radians(a)))
             for a in (45,135,225,315)]
    # All fastener features remain inside the continuous cylindrical shell.
    for x,z in centers:
        # J4's short cap gets a deeper screw boss extending into a relieved
        # pocket in the barrel, keeping a 3.5 mm floor under the socket head.
        if target=='J4':
            boolean(m,cap,cylinder(m,x,z,.55,1.15,2),union)
            boolean(m,barrel,cylinder(m,x,z,.56,1.14,1.45),diff)
        for solid in (barrel,cap):
            boolean(m,solid,cylinder(m,x,z,.22,config['y0']-.01,config['y1']+.01),diff)
        face=sm-.01 if config['motor_sign']<0 else sm+.01
        end=face+config['motor_sign']*.9
        boolean(m,motor,cylinder(m,x,z,.22,min(face,end)-.01,max(face,end)+.01),diff)
        end=face+config['motor_sign']*insert_length_mm/10
        boolean(m,motor,cylinder(m,x,z,bore_mm/20,min(face,end),max(face,end)),diff)
        if config['motor_sign']<0:
            boolean(m,cap,cylinder(m,x,z,.4,config['y1']-.45,config['y1']+.01),diff)
        else:
            boolean(m,cap,cylinder(m,x,z,.4,config['y0']-.01,config['y0']+.45),diff)
    parts=[(target+'_internal_motor_housing',motor),(target+'_internal_ring_barrel',barrel),
           (target+'_internal_bearing_cap',cap)]
    rows=install_parts(comp,body,parts,None if dry_run else target+' smooth cylindrical service cartridge')
    result={'parts':rows,'dry_run':dry_run,'insert_bore_mm':bore_mm,
        'insert_length_mm':insert_length_mm,'bolt_clearance_mm':4.4,
        'head_counterbore_mm':[8,4.5],'outside_diameter_mm':config['outer_r']*20,
        'external_flanges_or_bolt_ears':False,'physical_fit_verified':False,'saved':False}
    return result
