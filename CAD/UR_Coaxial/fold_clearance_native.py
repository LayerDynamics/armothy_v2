"""Native measurements for resolving the reviewed J3/J4 folded-pose collision."""
import adsk.core as core
import adsk.fusion as fusion


def compact_wired_stocks(housing, barrel, cap, rear):
    """Native temporary OD94 cartridge, original socket and internal harness.

    All coordinates are root-space cm at the original mechanical zero. The
    rear cover grows 3 mm; other axial interfaces and the J4 axis stay fixed.
    These are candidate solids until native fit/wall/motion checks qualify them.
    """
    import math, sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import assembly_access_native as access
    expected=('J4_internal_motor_housing:1','J4_internal_ring_barrel:1','J4_internal_bearing_cap:1','J4_Left_Yellow_Cap:1')
    if tuple(o.name for o in (housing,barrel,cap,rear))!=expected:raise ValueError('Wrong compact cartridge inputs')
    m=fusion.TemporaryBRepManager.get();union=fusion.BooleanTypes.UnionBooleanType;diff=fusion.BooleanTypes.DifferenceBooleanType;common=fusion.BooleanTypes.IntersectionBooleanType
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,54.2))
    original=[]
    for occurrence in (housing,barrel,cap,rear):
        # Use exact native analytic geometry at mechanical zero, rather than
        # introducing solver-scale rotations into coincident boolean faces.
        values=list(occurrence.transform2.asArray())
        identity=list(core.Matrix3D.create().asArray())
        if max(abs(a-b) for a,b in zip(values,identity))>1e-7:raise ValueError('Stock construction requires original mechanical zero')
        original.append(m.copy(occurrence.component.bRepBodies.item(0)))
    stocks=[m.copy(b) for b in original[:3]]
    for b in stocks:
        if not m.transform(b,turn):raise RuntimeError('Compact stock rotation failed')
    access.boolean(m,stocks[0],access.cylinder(m,0,54.2,4.1,-6,6),common)
    foot=access.boolean(m,m.copy(original[0]),access.cylinder_z(m,0,-.58,2.15,49.8,51.1),common)
    access.boolean(m,stocks[0],foot,union)
    for stock,(y0,y1) in zip(stocks,((-.39,3.8),(-1.43,-.41),(-2,-1.45))):
        sleeve=access.cylinder(m,0,54.2,4.7,y0,y1)
        access.boolean(m,sleeve,access.cylinder(m,0,54.2,4.099,y0-.01,y1+.01),diff)
        access.boolean(m,stock,sleeve,union)
        # The enlarged cylinder wraps the unchanged tube, without occupying it.
        access.boolean(m,stock,access.cylinder_z(m,0,-.58,2.02,49.4,49.799),diff)
    for stock in stocks[1:]:
        access.boolean(m,stock,access.cylinder_z(m,0,-.58,2.17,49.4,51.12),diff)
    # Native trial19 located the sole housing overlap at the rear upper socket
    # corner: Y[-27.3,-22], Z[508,511] mm. Retain the complete lower socket and
    # its original central cable bore; relieve this corner with 0.3 mm clearance.
    access.boolean(m,stocks[0],access.box(m,(-10,-10,50.75),(10,-2.17,52)),diff)
    # Relocate only the rear-cover insert pattern to cardinal R35.7. The
    # original forward cartridge tie-bolt pattern remains unchanged.
    for angle in (45,135,225,315):
        x=3.45*math.cos(math.radians(angle));z=54.2+3.45*math.sin(math.radians(angle))
        access.boolean(m,stocks[0],access.cylinder(m,x,z,.28,3.0,3.8),union)
    rear_stock=access.cylinder(m,0,54.2,4.7,3.82,4.92)
    access.boolean(m,rear_stock,access.cylinder(m,0,54.2,2.92,3.819,4.67),diff)
    for angle in (0,90,180,270):
        x=3.57*math.cos(math.radians(angle));z=54.2+3.57*math.sin(math.radians(angle))
        access.boolean(m,stocks[0],access.cylinder(m,x,z,.28,3.0,3.801),diff)
        access.boolean(m,rear_stock,access.cylinder(m,x,z,.22,3.819,4.921),diff)
        access.boolean(m,rear_stock,access.cylinder(m,x,z,.4,4.47,4.921),diff)
    stocks.append(rear_stock)
    def halfspace(angle,positive):
        shape=access.box(m,(-20,-20,0 if positive else -20),(20,20,20 if positive else 0))
        rotation=core.Matrix3D.create();rotation.setToRotation(math.radians(angle),core.Vector3D.create(0,1,0),core.Point3D.create(0,0,0))
        rotation.translation=core.Vector3D.create(0,0,54.2);m.transform(shape,rotation)
        return shape
    def arc(y,start,end):
        shape=access.cylinder(m,0,54.2,4.4,y-.3,y+.3)
        access.boolean(m,shape,access.cylinder(m,0,54.2,3.8,y-.31,y+.31),diff)
        access.boolean(m,shape,halfspace((90-start)%360,True),common)
        access.boolean(m,shape,halfspace((90-end)%360,False),common)
        return shape
    def point(angle,y):return core.Point3D.create(4.1*math.cos(math.radians(angle)),y,54.2+4.1*math.sin(math.radians(angle)))
    entry=core.Point3D.create(0,-.58,50.4);start=point(292,.9);exit_=point(330,.9)
    back=point(330,4.32);radial=point(315,4.32)
    inward=core.Point3D.create(2.7*math.cos(math.radians(315)),4.32,54.2+2.7*math.sin(math.radians(315)))
    elbow=core.Point3D.create(start.x,-.58,50.4)
    raised_start=core.Point3D.create(start.x,.9,50.4)
    ducts=[access.cylinder_z(m,0,-.58,.3,49.4,50.4),
           m.createCylinderOrCone(entry,.3,elbow,.3),
           m.createCylinderOrCone(elbow,.3,raised_start,.3),arc(.9,292,330),
           m.createCylinderOrCone(exit_,.3,back,.3),arc(4.32,315,330),
           m.createCylinderOrCone(radial,.3,inward,.3)]
    # A 0.02 mm overlap at junctions avoids coincident cylinder/sphere seams.
    ducts.extend(m.createSphere(p,.302) for p in (entry,elbow,raised_start,start,exit_,back,radial,inward))
    import geometry
    for stock_index,stock in enumerate(stocks):
        for duct_index,duct in enumerate(ducts):
            if not geometry.boxes_overlap(geometry.box_mm(stock),geometry.box_mm(duct)):continue
            try:access.boolean(m,stock,m.copy(duct),diff)
            except Exception as error:raise RuntimeError('Harness difference stock %d duct %d failed: %s'%(stock_index,duct_index,error)) from error
    if any(not b.isSolid or b.lumps.count!=1 for b in stocks):raise RuntimeError('Wired cartridge must have four connected solids')
    return stocks,ducts,{'outside_diameter_mm':94,'rear_cover_added_length_mm':3,
        'harness_passage_mm':6,'forearm_inner_diameter_source_mm':20,
        'rear_insert_radius_mm':35.7,'rear_bolt_under_head_mm':12,'rear_insert_engagement_mm':5.3,
        'rear_counterbore_inner_wall_nominal_mm':2.5,'rear_pocket_floor_nominal_mm':2.5,
        'duct_outer_wall_nominal_mm':3.0,'wall_and_fit_qualification':'pending native trimmed-face witnesses and hardware intersections'}


def place_compact_native(design, occurrences):
    """Reorient the wrist without suppressing joints or restoring descendants.

    Call only in a Fusion preview transaction (automatic cancel), or as an
    intentional installed edit. Transform overrides use root-context proxies;
    verification re-enumerates the live root assembly after regeneration.
    """
    import math, adsk
    root=design.rootComponent
    if any(o.fullPathName.count('+')!=1 or not o.name.startswith(('J4_','J5_','J6_','Gripper_')) for o in occurrences):raise ValueError('Requires top-level wrist occurrences')
    if len({o.fullPathName for o in occurrences})!=len(occurrences):raise ValueError('Duplicate wrist paths')
    selected=[o.fullPathName for o in occurrences]
    if 'Segment:1+J4_Stationary_54T_Drum:1' not in selected:raise ValueError('Missing stationary J4')
    before={o.fullPathName:list(o.transform2.asArray()) for o in root.allOccurrences}
    flags={j.name:j.isSuppressed for j in root.allAsBuiltJoints}
    if sum(not v for v in flags.values())<40:raise ValueError('Source constraints are not the saved active mechanism')
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,54.2))
    targets=[]
    for o in occurrences:
        desired=o.transform2.copy();desired.transformBy(turn)
        targets.append((o.entityToken,desired))
    matches=[g for c in design.allComponents for g in c.rigidGroups if g.name=='Forearm_and_J4_Stationary_Group' and not g.isSuppressed]
    if len(matches)!=1:raise ValueError('Expected one active forearm rigid group')
    group=matches[0];members=[o.entityToken for o in group.occurrences]
    # Only the implicit gripper parent lock is released. All native joints and
    # every other rigid group retain their original enabled/suppressed state.
    for o in occurrences:
        if o.name=='Gripper_Housing:1' and o.isGroundToParent:o.isGroundToParent=False
    if not group.deleteMe():raise RuntimeError('Forearm group replacement failed')
    for token_,desired in targets:
        resolved=design.findEntityByToken(token_)
        if len(resolved)!=1:raise RuntimeError('Wrist occurrence locator no longer unique')
        # This Fusion build explicitly requires a root-context proxy for
        # transform overrides; native occurrence writes are rejected.
        resolved[0].transform2=desired
    design.snapshots.add()
    collection=core.ObjectCollection.create()
    for token_ in members:
        resolved=design.findEntityByToken(token_)
        if len(resolved)!=1:raise RuntimeError('Forearm member locator no longer unique')
        collection.add(resolved[0])
    new=root.rigidGroups.add(collection,False);new.name='Forearm_and_J4_Stationary_Group'
    if not design.computeAll():raise RuntimeError('Compact mechanism recompute failed')
    adsk.doEvents()
    fresh={o.fullPathName:o for o in root.allOccurrences};errors=[]
    for path,old in before.items():
        expected=core.Matrix3D.create();expected.setWithArray(old)
        if any(path==p or path.startswith(p+'+') for p in selected):expected.transformBy(turn)
        delta=max(abs(a-b) for a,b in zip(expected.asArray(),fresh[path].transform2.asArray()))
        if delta>1e-6:errors.append({'occurrence':path,'matrix_delta':delta})
    after_flags={j.name:j.isSuppressed for j in root.allAsBuiltJoints}
    if errors or flags!=after_flags:raise RuntimeError('Fresh compact assembly readback failed: '+str({'placement_errors':errors[:12],'constraint_flags_equal':flags==after_flags}))
    frames=[{'name':j.name,'origin_cm':list(j.geometry.origin.asArray()),'axis':list(j.jointMotion.rotationAxisVector.asArray())}
            for j in root.allAsBuiltJoints if j.name.startswith(('J4 Wrist','J5 Wrist','J6 Wrist'))]
    return {'selected_top_occurrences':len(occurrences),'all_occurrences_checked':len(fresh),
            'placement_errors':errors,'constraint_flags_equal':True,'joint_frames':frames,
            'forearm_group_members':len(members),'joint_limits_changed':False,'axial_offset_mm':0}


def replace_compact_print_bodies(design, occurrences, stocks):
    """Replace only the four unjointed printable child/body definitions."""
    m=fusion.TemporaryBRepManager.get();rows=[]
    for occurrence,stock in zip(occurrences,stocks):
        comp=occurrence.component
        if comp.bRepBodies.count!=1:raise ValueError('Requires one current printable body')
        old=comp.bRepBodies.item(0);name=old.name;appearance=old.appearance
        local=m.copy(stock);inverse=occurrence.transform2.copy();inverse.invert()
        if not m.transform(local,inverse):raise RuntimeError('Native stock-to-component conversion failed')
        if not comp.features.removeFeatures.add(old):raise RuntimeError('Old printable body removal failed')
        feature=comp.features.baseFeatures.add();feature.name='Compact smooth cartridge and internal harness'
        feature.startEdit()
        try:
            body=comp.bRepBodies.add(local,feature);body.name=name;body.appearance=appearance
        finally:feature.finishEdit()
        if comp.bRepBodies.count!=1:raise RuntimeError('Printable replacement is not one body')
        body=comp.bRepBodies.item(0);body.name=name;body.appearance=appearance
        if not body.isSolid or body.lumps.count!=1:raise RuntimeError('Printable replacement is not one connected solid')
        rows.append({'component':comp.name,'body':body.name,'lumps':body.lumps.count,'volume_mm3':body.volume*1000})
    return rows


def add_j1_planetary_motion(design):
    return _add_base_planetary_motion(design,'J1')


def add_j2_planetary_motion(design):
    return _add_base_planetary_motion(design,'J2')


def _add_base_planetary_motion(design,target):
    """Add only J1 or J2 internal gear constraints, retaining the initial pose."""
    import math
    root=design.rootComponent
    def occ(name):
        found=[o for o in root.allOccurrences if o.name==name and o.fullPathName.count('+')==1]
        if len(found)!=1:raise ValueError('Expected unique native gear occurrence: '+name)
        return found[0]
    names={'J1':'J1 Base Yaw (6 to 1)','J2':'J2 Shoulder Pitch (16 to 1)'}
    outputs=[j for j in root.allAsBuiltJoints if j.name==names[target] and not j.isSuppressed]
    if len(outputs)!=1:raise ValueError('Expected unique active output joint')
    driver=outputs[0]
    turret=occ('J1_Turret_and_J2_54T_Drum:1')
    if target=='J1':
        fixed=occ('Base_Plinth_and_J1_60T_Housing:1')
        definitions=[(occ('J1_12T_Sun_Gear:1'),fixed,6.0,True)]
        definitions += [(occ('J1_24T_Planet_%d:1'%i),turret,-2.5,False) for i in range(1,4)]
        groups=('Base_Stationary_Group','J1_Turret_and_J2_Stationary_Group')
    else:
        intermediate=occ('J2_S1_Carrier_and_S2_Sun:1');carrier=occ('J2_S2_Output_Carrier:1')
        definitions=[(occ('J2_S1_18T_Sun:1'),turret,16.0,True),(intermediate,turret,4.0,True)]
        definitions += [(occ('J2_S1_18T_Planet_%d:1'%i),intermediate,-12.0,False) for i in range(1,4)]
        definitions += [(occ('J2_S2_18T_Planet_%d:1'%i),carrier,-3.0,False) for i in range(1,4)]
        groups=('J1_Turret_and_J2_Stationary_Group','J2_Rotating_Shoulder_Group')
    excluded={one.fullPathName for one,two,ratio,central in definitions}
    joint_names={'Planetary '+one.name.rsplit(':',1)[0] for one,two,ratio,central in definitions}
    if any(j.name in joint_names for j in root.allAsBuiltJoints):raise ValueError('Target planetary joints already exist')
    # Resolve every group, preserved member and actual gear axis before mutation.
    replacements=[];membership=[]
    for name in groups:
        found=[g for c in design.allComponents for g in c.rigidGroups if g.name==name and not g.isSuppressed]
        if len(found)!=1:raise ValueError('Expected unique active rigid group: '+name)
        group=found[0];members=list(group.occurrences)
        membership += [o.fullPathName for o in members if o.fullPathName in excluded]
        retained=[o.entityToken for o in members if o.fullPathName not in excluded]
        if len(retained)<2:raise ValueError('Planetary repair would empty support group')
        for token_ in retained:
            if len(design.findEntityByToken(token_))!=1:raise ValueError('Support member is not unique')
        replacements.append((group,name,retained))
    if sorted(membership)!=sorted(excluded):raise ValueError('Gear rigid-group membership differs from expected mapping')
    axis=driver.jointMotion.rotationAxisVector;axis.normalize();origin=driver.geometry.origin
    planned=[]
    for one,two,ratio,central in definitions:
        faces=[]
        for body in one.bRepBodies:
            for face in body.faces:
                g=face.geometry
                if g.objectType!='adsk::core::Cylinder' or abs(g.axis.dotProduct(axis))<.999:continue
                delta=origin.vectorTo(g.origin);along=delta.dotProduct(axis)
                radial=max(0,delta.length**2-along**2)**.5
                faces.append((radial if central else g.radius,face))
        if not faces:raise ValueError('No actual coaxial gear face: '+one.name)
        planned.append((one.entityToken,two.entityToken,ratio,min(faces,key=lambda row:row[0])[1].entityToken))
    before={o.entityToken:list(o.transform2.asArray()) for o in root.allOccurrences}
    limit_fields=('isMinimumValueEnabled','minimumValue','isMaximumValueEnabled','maximumValue','isRestValueEnabled','restValue')
    limits={j.entityToken:tuple(getattr(j.jointMotion.rotationLimits,k) for k in limit_fields) for j in root.allAsBuiltJoints if j.name.startswith(('J1 ','J2 ','J3 ','J4 ','J5 ','J6 ')) and j.jointMotion.jointType==fusion.JointTypes.RevoluteJointType}
    if len(limits)!=6:raise ValueError('Requires exactly six physical output limit records')
    def link_signature(link):
        return (link.name,link.jointOne.entityToken,link.jointTwo.entityToken,
                link.valueOne.expression,link.valueTwo.expression,link.isReversed,link.isSuppressed)
    links={link.entityToken:link_signature(link) for link in root.motionLinks}
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    for group,name,retained in replacements:group.deleteMe()
    for group,name,retained in replacements:
        collection=core.ObjectCollection.create()
        for token_ in retained:collection.add(design.findEntityByToken(token_)[0])
        replacement=root.rigidGroups.add(collection,False);replacement.name=name
    rows=[]
    for one_token,two_token,ratio,face_token in planned:
        one=design.findEntityByToken(one_token)[0];two=design.findEntityByToken(two_token)[0];face=design.findEntityByToken(face_token)[0]
        if design.snapshots.hasPendingSnapshot:design.snapshots.add()
        geometry=fusion.JointGeometry.createByNonPlanarFace(face,fusion.JointKeyPointTypes.MiddleKeyPoint)
        definition=root.asBuiltJoints.createInput(one,two,geometry);definition.setAsRevoluteJointMotion(fusion.JointDirections.ZAxisJointDirection)
        joint=root.asBuiltJoints.add(definition);joint.name='Planetary '+one.name.rsplit(':',1)[0]
        actual=joint.jointMotion.rotationAxisVector;actual.normalize();dot=actual.dotProduct(axis)
        if abs(dot)<.999:raise RuntimeError('Gear axis does not match physical output axis')
        signed=ratio*(1 if dot>0 else -1)
        link_input=root.motionLinks.createInput(driver,joint)
        link_input.motionOne=fusion.JointMotionTypes.RevoluteJointRotateMotionType;link_input.motionTwo=fusion.JointMotionTypes.RevoluteJointRotateMotionType
        link_input.valueOne=core.ValueInput.createByString('1 deg');link_input.valueTwo=core.ValueInput.createByString(str(abs(signed))+' deg');link_input.isReversed=signed<0
        link=root.motionLinks.add(link_input);link.name=joint.name+' exact fixed-ring ratio'
        rows.append({'joint':joint.name,'driver':driver.name,'relative_output_ratio':signed,'physical_relative_carrier_ratio':ratio,'axis_dot':dot,'link':link.name})
    if not design.computeAll():raise RuntimeError('Planetary constraint repair recompute failed')
    for token_,matrix in before.items():
        fresh=design.findEntityByToken(token_)
        if len(fresh)!=1 or max(abs(a-b) for a,b in zip(matrix,fresh[0].transform2.asArray()))>1e-7:
            raise RuntimeError('Planetary repair changed initial world pose')
    for token_,values in limits.items():
        joint=design.findEntityByToken(token_)[0]
        if values!=tuple(getattr(joint.jointMotion.rotationLimits,k) for k in limit_fields):raise RuntimeError('Physical output limits changed')
    for token_,signature in links.items():
        matches=design.findEntityByToken(token_)
        if len(matches)!=1 or link_signature(matches[0])!=signature:raise RuntimeError('Existing motion link changed')
    return {'target':target,'joints_and_links_added':len(rows),'rows':rows,'initial_world_poses_preserved':True,'output_limits_changed':False,'existing_motion_links_preserved':True,'geometry_changed':False}


def add_j3_j4_planetary_motion(design):
    """Give the real printed gears their fixed-ring planetary motions.

    With a fixed ring, carrier = sun/(1+R/S), and a planet's rotation
    relative to its carrier is -(R/P)*carrier. Existing output coordinates,
    limits and gripper links are retained. No gear contact is exempted.
    """
    import math
    root=design.rootComponent
    if any(j.name.startswith('Planetary ') for j in root.allAsBuiltJoints):raise ValueError('Planetary joints already exist')
    def occ(name):
        matches=[o for o in root.allOccurrences if o.name==name and o.fullPathName.count('+')==1]
        if len(matches)!=1:raise ValueError('Gear occurrence not unique: '+name)
        return matches[0]
    def output(name):
        found=[j for j in root.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(found)!=1:raise ValueError('Output joint is not unique and active')
        return found[0]
    j3=output('J3 Elbow Pitch (12 to 1)');j4=output('J4 Wrist 1 Pitch (4 to 1)')
    c1=occ('J3_S1_Carrier_and_S2_30T_Sun:1');c2=occ('J3_S2_Output_Carrier:1');c4=occ('J4_Output_Carrier:1')
    fixed3=occ('J3_Stationary_60T_Drum:1');fixed4=occ('J4_Stationary_54T_Drum:1')
    definitions=[(occ('J3_S1_20T_Sun:1'),fixed3,j3,12.0,True), (c1,fixed3,j3,3.0,True)]
    definitions += [(occ('J3_S1_20T_Planet_%d:1'%i),c1,j3,-9.0,False) for i in range(1,5)]
    definitions += [(occ('J3_S2_15T_Planet_%d:1'%i),c2,j3,-4.0,False) for i in range(1,4)]
    definitions += [(occ('J4_18T_Sun:1'),fixed4,j4,4.0,True)]
    definitions += [(occ('J4_18T_Planet_%d:1'%i),c4,j4,-3.0,False) for i in range(1,4)]
    excluded={one.fullPathName for one,two,driver,ratio,central in definitions}
    names=('Upper_Arm_and_J3_Stationary_Group','J3_Rotating_Elbow_Group',
           'Forearm_and_J4_Stationary_Group','J4_Rotating_and_J5_Stationary_Group')
    replacements=[]
    for name in names:
        matches=[g for c in design.allComponents for g in c.rigidGroups if g.name==name and not g.isSuppressed]
        if len(matches)!=1:raise ValueError('Expected one active gear carrier group: '+name)
        group=matches[0];members=[o.entityToken for o in group.occurrences if o.fullPathName not in excluded]
        if len(members)<2:raise ValueError('Carrier support group would be empty')
        replacements.append((name,members));group.deleteMe()
    for name,members in replacements:
        collection=core.ObjectCollection.create()
        for token_ in members:
            found=design.findEntityByToken(token_)
            if len(found)!=1:raise RuntimeError('Gear support occurrence no longer unique')
            collection.add(found[0])
        group=root.rigidGroups.add(collection,False);group.name=name
    rows=[]
    for one,two,driver,ratio,central in definitions:
        one=occ(one.name);two=occ(two.name)
        axis=driver.jointMotion.rotationAxisVector;axis.normalize();origin=driver.geometry.origin
        faces=[]
        for body in one.bRepBodies:
            for face in body.faces:
                g=face.geometry
                if g.objectType!='adsk::core::Cylinder' or abs(g.axis.dotProduct(axis))<.999:continue
                displacement=origin.vectorTo(g.origin);along=displacement.dotProduct(axis)
                radial=max(0,displacement.length**2-along**2)**.5
                faces.append((radial if central else g.radius,face))
        if not faces:raise ValueError('No actual coaxial gear bore/shaft face: '+one.name)
        face=min(faces,key=lambda row:row[0])[1]
        geom=fusion.JointGeometry.createByNonPlanarFace(face,fusion.JointKeyPointTypes.MiddleKeyPoint)
        definition=root.asBuiltJoints.createInput(one,two,geom)
        definition.setAsRevoluteJointMotion(fusion.JointDirections.ZAxisJointDirection)
        joint=root.asBuiltJoints.add(definition);joint.name='Planetary '+one.name.rsplit(':',1)[0]
        new_axis=joint.jointMotion.rotationAxisVector;new_axis.normalize()
        sign=new_axis.dotProduct(axis)
        if abs(sign)<.999:raise RuntimeError('Internal gear axis is not parallel to its output')
        signed_ratio=ratio*(1 if sign>0 else -1)
        link_input=root.motionLinks.createInput(driver,joint)
        link_input.motionOne=fusion.JointMotionTypes.RevoluteJointRotateMotionType
        link_input.motionTwo=fusion.JointMotionTypes.RevoluteJointRotateMotionType
        link_input.valueOne=core.ValueInput.createByString('1 deg')
        link_input.valueTwo=core.ValueInput.createByString(str(abs(signed_ratio))+' deg')
        link_input.isReversed=signed_ratio<0
        link=root.motionLinks.add(link_input);link.name=joint.name+' exact fixed-ring ratio'
        rows.append({'joint':joint.name,'driver':driver.name,'relative_output_ratio':signed_ratio,
                     'physical_relative_carrier_ratio':ratio,'axis_dot':sign,'link':link.name})
    if not design.computeAll():raise RuntimeError('Planetary mechanism recompute failed')
    return {'joints_and_links_added':len(rows),'rows':rows,'output_limits_changed':False,
            'formulas':'carrier=sun/(1+R/S); planet-relative-to-carrier=-(R/P)*carrier',
            'scope':'Native J3 60T/20T/20T and60T/30T/15T; J4 54T/18T/18T. No contact exclusions.'}


def preview_compact_wrist(design, args, out):
    """Full native candidate inside a caller-owned cancelled preview."""
    import geometry,hashlib
    def resolved(token_):
        found=design.findEntityByToken(token_)
        if len(found)!=1:raise ValueError('Native candidate locator not unique')
        return found[0]
    parts=[resolved(args[k]) for k in ('housing_occurrence_token','barrel_occurrence_token','cap_occurrence_token','rear_occurrence_token')]
    stocks,ducts,dimensions=compact_wired_stocks(*parts)
    # Persist the exact native solids that this preview will exercise. Install
    # uses these verified BReps, rather than comparing unlike API volume estimates.
    stock_dir=out/'qualified-native-stock';stock_dir.mkdir()
    files=[];loaded=[];manager=fusion.TemporaryBRepManager.get()
    for index,(part,stock) in enumerate(zip(parts,stocks)):
        path=stock_dir/('%02d-%s.smt'%(index,part.component.name))
        if not manager.exportToFile([stock],str(path)):raise RuntimeError('Qualified native stock export failed')
        imported=manager.createFromFile(str(path))
        if not imported or imported.count!=1 or not imported.item(0).isSolid or imported.item(0).lumps.count!=1:raise RuntimeError('Qualified native stock readback failed')
        loaded.append(imported.item(0))
        files.append({'component':part.component.name,'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                      'temporary_volume_mm3':stock.volume*1000,'readback_volume_mm3':imported.item(0).volume*1000})
    stocks=loaded
    placement=place_compact_native(design,[resolved(t) for t in args['occurrence_tokens']])
    # Re-resolve after the native placement/regeneration; no cached transforms.
    parts=[resolved(args[k]) for k in ('housing_occurrence_token','barrel_occurrence_token','cap_occurrence_token','rear_occurrence_token')]
    installed=replace_compact_print_bodies(design,parts,stocks)
    gearing=add_j3_j4_planetary_motion(design)
    if not design.computeAll():raise RuntimeError('Candidate print bodies did not recompute')
    paths=[o.fullPathName for o in parts]
    fit=geometry.interference(design,geometry.scoped_bodies(design,{'root_component':True},False),
        {'scope':{'root_component':True},'max_candidates':100000},
        changed=lambda a,b:any(getattr(getattr(x,'assemblyContext',None),'fullPathName',None) in paths for x in (a,b)))
    selectors={}
    for name in ('J3 Elbow Pitch (12 to 1)','J4 Wrist 1 Pitch (4 to 1)'):
        matches=[j for j in design.rootComponent.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(matches)!=1:raise ValueError('Native candidate joint is not active and unique')
        j=matches[0];selector={'entity_token':j.entityToken}
        if j.assemblyContext:selector['occurrence_token']=j.assemblyContext.entityToken
        selectors[name]=selector
    j3=selectors['J3 Elbow Pitch (12 to 1)'];j4=selectors['J4 Wrist 1 Pitch (4 to 1)']
    motion_args=dict(lineage=args['lineage'],expected_state=args['expected_state'],scope=args['scope'],
        poses=[[{'joint':j3,'angle_deg':0},{'joint':j4,'angle_deg':0}],
               [{'joint':j3,'angle_deg':135},{'joint':j4,'angle_deg':110}]],
        drive_native_definition=True,interference=True,include_hidden=False,max_candidates=100000,
        width=1600,height=1200,captures=[
          {'sample_index':0,'views':[{'name':'compact-neutral-isometric','orientation':'iso'},{'name':'compact-neutral-reverse','orientation':'iso','azimuth_deg':225}]},
          {'sample_index':1,'views':[{'name':'compact-135-110-isometric','orientation':'iso'},{'name':'compact-135-110-side','orientation':'right'}]}])
    motion_out=out/'motion';motion_out.mkdir()
    motion=geometry.check_motion(design,motion_args,motion_out)
    return {'placement':placement,'parts':installed,'native_stock_files':files,'gearing':gearing,'dimensions':dimensions,'neutral_changed_parts_fit':fit,'motion':motion,
            'installed_in_production':False,'source_restoration':'verified by cancelled-preview owner',
            'wall_qualification':'pending exact trimmed-face witnesses','physical_fit_verified':False}


def install_compact_wrist(design, parts, occurrences, qualified_parts, qualified_files, dimensions):
    """Install only the exact stock/placement already exercised in preview."""
    import inspect, hashlib
    root=design.rootComponent
    if root.attributes.itemByName('ArmothyCompact','WristHand'):raise ValueError('Compact wrist already installed')
    manager=fusion.TemporaryBRepManager.get();stocks=[]
    if len(qualified_files)!=4 or len(qualified_parts)!=4:raise ValueError('Four qualified native stocks required')
    for part,record in zip(parts,qualified_files):
        if part.component.name!=record['component']:raise ValueError('Qualified native stock component differs')
        bodies=manager.createFromFile(record['path'])
        if not bodies or bodies.count!=1 or not bodies.item(0).isSolid or bodies.item(0).lumps.count!=1:raise ValueError('Qualified native stock did not read back as one solid')
        stocks.append(bodies.item(0))
    part_tokens=[o.entityToken for o in parts]
    placement=place_compact_native(design,occurrences)
    fresh=[]
    for token_ in part_tokens:
        found=design.findEntityByToken(token_)
        if len(found)!=1:raise RuntimeError('Printable occurrence no longer unique')
        fresh.append(found[0])
    installed=replace_compact_print_bodies(design,fresh,stocks)
    if any(abs(actual['volume_mm3']-expected['volume_mm3'])>.01 for actual,expected in zip(installed,qualified_parts)):
        raise RuntimeError('Persisted native body readback differs from the same qualified native input')
    gearing=add_j3_j4_planetary_motion(design)
    if not design.computeAll():raise RuntimeError('Installed compact wrist recompute failed')
    source_hash=hashlib.sha256(inspect.getsource(compact_wired_stocks).encode()).hexdigest()
    root.attributes.add('ArmothyCompact','WristHand','J4 and downstream Rz180; no190mm offset; smooth OD94; rear cap +3mm')
    root.attributes.add('ArmothyCompact','ConstructorSHA256',source_hash)
    fresh[0].component.attributes.add('ArmothyCompact','RearInsertPattern','Cardinal R35.7mm; bore5.6mm for on-hand OD5.85x8 M4 inserts; M4x12 rear bolts')
    return {'placement':placement,'parts':installed,'gearing':gearing,'dimensions':dimensions,'constructor_sha256':source_hash,
            'installed_in_production':True,'saved':False,'wall_and_extended_motion_verification':'required before release'}


def compact_mount_stocks(housing, barrel, cap):
    """Temporary compact J4 socket partition in root-space centimeters.

    Retain the original forearm socket, reverse only the cylindrical cartridge,
    and recess the barrel/cap around the socket with a 0.2 mm assembly gap.
    Wiring and wall qualification remain separate from this shape trial.
    """
    import math, sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import assembly_access_native as access
    expected=('J4_internal_motor_housing:1','J4_internal_ring_barrel:1','J4_internal_bearing_cap:1')
    if tuple(o.name for o in (housing,barrel,cap))!=expected:raise ValueError('Requires current J4 cartridge sections')
    m=fusion.TemporaryBRepManager.get();turn=core.Matrix3D.create()
    turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,54.2))
    originals=[m.copy(o.bRepBodies.item(0)) for o in (housing,barrel,cap)]
    stocks=[m.copy(b) for b in originals]
    for b in stocks:
        if not m.transform(b,turn):raise RuntimeError('Native stock reorientation failed')
    common=fusion.BooleanTypes.IntersectionBooleanType;union=fusion.BooleanTypes.UnionBooleanType;diff=fusion.BooleanTypes.DifferenceBooleanType
    access.boolean(m,stocks[0],access.cylinder(m,0,54.2,4.1,-6,6),common)
    foot=access.boolean(m,m.copy(originals[0]),access.box(m,(-2,-2.58,49.8),(2,1.42,51.1)),common)
    access.boolean(m,stocks[0],foot,union)
    for b in stocks[1:]:
        access.boolean(m,b,access.box(m,(-2.02,-2.6,49.78),(2.02,1.44,51.12)),diff)
    if any(not b.isSolid or b.lumps.count!=1 for b in stocks):raise RuntimeError('Compact socket stock must be connected')
    return stocks


def trial_compact_mount(design, housing, barrel, cap, scope):
    import math, adsk, geometry
    stocks=compact_mount_stocks(housing,barrel,cap)
    replacements={o.fullPathName:b for o,b in zip((housing,barrel,cap),stocks)}
    root=design.rootComponent;m=fusion.TemporaryBRepManager.get();joints=[]
    parent=housing.assemblyContext
    if parent.name!='J4_Stationary_54T_Drum:1':raise ValueError('Wrong socket parent')
    before=[(o,list(o.transform2.asArray())) for o in root.allOccurrences]
    for name,deg in (('J3 Elbow Pitch (12 to 1)',135),('J4 Wrist 1 Pitch (4 to 1)',110)):
        hits=[j for j in root.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(hits)!=1:raise ValueError('Native joint not unique')
        j=hits[0].nativeObject or hits[0]
        if abs(j.jointMotion.rotationValue)>1e-7:raise ValueError('Requires zero pose')
        joints.append((j,deg))
    def moved(path):return path.startswith('Grip:1') or '+Gripper_' in path or any(('+'+p) in path for p in ('J4_','J5_','J6_','Wrist_internal_'))
    findings=[];candidates=0
    try:
        for j,deg in joints:j.jointMotion.rotationValue=math.radians(deg)
        adsk.doEvents();posed=parent.transform2.copy();undo=posed.copy();undo.invert()
        turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,54.2))
        change=undo.copy();change.transformBy(turn);change.transformBy(posed)
        rows=[]
        for body in geometry.scoped_bodies(design,scope,False):
            if not body.isSolid:continue
            path=body.assemblyContext.fullPathName
            if path in replacements:
                copy=m.copy(replacements[path]);m.transform(copy,posed)
            else:
                copy=m.copy(body)
                if moved(path):m.transform(copy,change)
            rows.append((path,copy))
        for i,(pa,a) in enumerate(rows):
            for pb,b in rows[i+1:]:
                if moved(pa)==moved(pb) and pa not in replacements and pb not in replacements:continue
                if not geometry.boxes_overlap(geometry.box_mm(a),geometry.box_mm(b)):continue
                candidates+=1;overlap=m.copy(a)
                if not m.booleanOperation(overlap,b,fusion.BooleanTypes.IntersectionBooleanType):raise RuntimeError('Native candidate intersection failed')
                if overlap.isSolid and overlap.volume*1000>1e-5:findings.append({'one':pa,'two':pb,'volume_mm3':overlap.volume*1000})
    finally:
        for j,deg in reversed(joints):j.jointMotion.rotationValue=0
        design.computeAll();adsk.doEvents()
    delta=max(max(abs(a-b) for a,b in zip(t,o.transform2.asArray())) for o,t in before)
    if delta>1e-7:raise RuntimeError('Source restoration failed')
    return {'candidate':'Reversed compact J4 cartridge with retained original forearm socket',
            'findings':findings,'native_candidates':candidates,'stock_metrics':[{'bounds_mm':geometry.box_mm(b),'volume_mm3':b.volume*1000,'lumps':b.lumps.count} for b in stocks],
            'restoration_delta_cm':delta,'installed':False,'wiring_and_wall_qualification':'pending'}


def trial_compact_native_placement(design, occurrences):
    """Check whether native as-built joints preserve a compact reorientation.

    All occurrence positions and original constraint suppression are restored.
    No shape edits, no exports, no cloud save.
    """
    import math, adsk
    root=design.rootComponent
    if any(o.fullPathName.count('+')!=1 or not (o.name.startswith(('J4_','J5_','J6_','Gripper_'))) for o in occurrences):
        raise ValueError('Only top-level wrist and gripper occurrences are permitted')
    if not any(o.name=='J4_Stationary_54T_Drum:1' for o in occurrences):raise ValueError('Stationary J4 required')
    before=[(o,o.transform2.copy()) for o in root.allOccurrences]
    parent_ground=[(o,o.isGroundToParent) for o in occurrences if o.isGroundToParent]
    joints=[(j.nativeObject or j,j.isSuppressed) for j in root.allAsBuiltJoints]
    groups=[(g,g.isSuppressed) for c in design.allComponents for g in c.rigidGroups]
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,54.2))
    targets=[];temporary_groups=[];replaced=[]
    for o in occurrences:
        t=o.transform2.copy();t.transformBy(turn);targets.append((o,t))
    try:
        for o,on in parent_ground:o.isGroundToParent=False
        for j,on in joints:
            if not on:j.isSuppressed=True
        for g,on in groups:
            if not on:g.isSuppressed=True
        for o,t in targets:o.transform2=t
        design.snapshots.add()
        # Only the forearm group crosses the changed mounting interface.
        # Internal wrist groups retain exactly the same relative transforms.
        for g,on in groups:
            if on:continue
            members=list(g.occurrences)
            if g.name=='Forearm_and_J4_Stationary_Group':
                name=g.name;replaced.append((name,members,on));g.deleteMe()
                collection=core.ObjectCollection.create()
                for m in members:collection.add(m)
                new=root.rigidGroups.add(collection,False);new.name='Temporary compact placement '+name
                temporary_groups.append(new)
            else:g.isSuppressed=False
        for j,on in joints:
            if not on:j.isSuppressed=False
        design.computeAll();adsk.doEvents()
        errors=[{'occurrence':o.fullPathName,'max_matrix_delta':max(abs(a-b) for a,b in zip(t.asArray(),o.transform2.asArray())),
                 'target':list(t.asArray()),'observed':list(o.transform2.asArray())} for o,t in targets]
        observations=[{'name':j.name,'origin_cm':list(j.geometry.origin.asArray()),'axis':list(j.jointMotion.rotationAxisVector.asArray())}
                      for j,on in joints if j.name.startswith(('J4 Wrist','J5 Wrist','J6 Wrist'))]
    finally:
        for j,on in joints:
            if j.isValid:j.isSuppressed=True
        for g in temporary_groups:
            if g.isValid:g.deleteMe()
        for g,on in groups:
            if g.isValid:g.isSuppressed=True
        # Restore parents before descendants; constraints are still disabled.
        for o,t in sorted(before,key=lambda row:row[0].fullPathName.count('+')):o.transform2=t
        design.snapshots.add()
        for name,members,on in replaced:
            collection=core.ObjectCollection.create()
            for m in members:collection.add(m)
            restored=root.rigidGroups.add(collection,False);restored.name=name;restored.isSuppressed=on
        for g,on in groups:
            if g.isValid:g.isSuppressed=on
        for j,on in joints:j.isSuppressed=on
        for o,on in parent_ground:o.isGroundToParent=on
        design.computeAll();adsk.doEvents()
    delta=max(max(abs(a-b) for a,b in zip(t.asArray(),o.transform2.asArray())) for o,t in before)
    if delta>1e-7:raise RuntimeError('Native placement restoration failed: '+str(delta))
    return {'placement_errors':errors,'joint_frames':observations,'restoration_delta_cm':delta,'installed':False}


def trial_compact_wrist_hand(design, stationary, scope):
    """Reversible native BRep trial of a 180-degree wrist handedness change.

    The J4 axis center and all link lengths stay fixed. This is an orientation
    candidate, not an installed housing or an acceptance claim.
    """
    import math, adsk, geometry
    root=design.rootComponent; manager=fusion.TemporaryBRepManager.get()
    if stationary.name!='J4_Stationary_54T_Drum:1':raise ValueError('Requires J4 stationary cartridge')
    joints=[]
    for name,deg in (('J3 Elbow Pitch (12 to 1)',135),('J4 Wrist 1 Pitch (4 to 1)',110)):
        hits=[j for j in root.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(hits)!=1:raise ValueError('Expected one native joint')
        j=hits[0].nativeObject or hits[0]
        if abs(j.jointMotion.rotationValue)>1e-7:raise ValueError('Requires zero pose')
        joints.append((j,deg))
    before=[(o,list(o.transform2.asArray())) for o in root.allOccurrences]
    neutral=stationary.transform2.copy(); inverse=neutral.copy();inverse.invert()
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,54.2))
    def moved(path):
        return (path.startswith('Grip:1') or '+Gripper_' in path or
                any(('+'+p) in path for p in ('J4_','J5_','J6_','Wrist_internal_')))
    findings=[]; candidates=0
    try:
        for j,deg in joints:j.jointMotion.rotationValue=math.radians(deg)
        adsk.doEvents()
        # Root-space conjugation by the actual posed stationary occurrence.
        posed=stationary.transform2.copy()
        undo=posed.copy();undo.invert()
        placed_turn=turn.copy();placed_turn.transformBy(posed)
        # Matrix3D.transformBy pre-multiplies: posed * turn * inverse(posed).
        change=undo.copy();change.transformBy(turn);change.transformBy(posed)
        rows=[]
        for body in geometry.scoped_bodies(design,scope,False):
            if not body.isSolid:continue
            path=body.assemblyContext.fullPathName;copy=manager.copy(body)
            if moved(path) and not manager.transform(copy,change):raise RuntimeError('Native trial transform failed')
            rows.append((path,copy))
        for i,(pa,a) in enumerate(rows):
            for pb,b in rows[i+1:]:
                if moved(pa)==moved(pb):continue
                if not geometry.boxes_overlap(geometry.box_mm(a),geometry.box_mm(b)):continue
                candidates+=1;overlap=manager.copy(a)
                if not manager.booleanOperation(overlap,b,fusion.BooleanTypes.IntersectionBooleanType):raise RuntimeError('Trial intersection failed')
                if overlap.isSolid and overlap.volume*1000>1e-5:
                    findings.append({'one':pa,'two':pb,'volume_mm3':overlap.volume*1000,'bounds_mm':geometry.box_mm(overlap)})
    finally:
        for j,deg in reversed(joints):j.jointMotion.rotationValue=0
        if not design.computeAll():raise RuntimeError('Restoration failed')
        adsk.doEvents()
    delta=max(max(abs(a-b) for a,b in zip(t,o.transform2.asArray())) for o,t in before)
    if delta>1e-7:raise RuntimeError('Source pose did not restore')
    return {'candidate':'J4 wrist handedness reversed about Z; no axial offset','findings':findings,
            'native_candidates':candidates,'solid_count':len(rows),'pose_restoration_delta_cm':delta,
            'installed':False,'socket_redesign_still_required':True,'joint_limits_changed':False}

def inspect_interfaces(design, document):
    root=design.rootComponent
    def prop(obj,name):
        try:
            value=getattr(obj,name)
            if hasattr(value,'asArray'):return list(value.asArray())
            if hasattr(value,'objectType'):return {'type':value.objectType,'token':getattr(value,'entityToken',None)}
            return value
        except Exception as e:return {'unavailable':str(e)}
    joints=[]
    for j in root.allAsBuiltJoints:
        if j.name.startswith(('J4 ','J5 ','J6 ','Gripper Pinion')):
            g=j.geometry
            joints.append({'name':j.name,'token':j.entityToken,'transform':prop(j,'transform'),
              'geometry':None if not g else {k:prop(g,k) for k in ('geometryType','entityOne','entityTwo','origin','primaryAxisVector','secondaryAxisVector','thirdAxisVector')},
              'axis':prop(j.jointMotion,'rotationAxisVector'),'rotation':prop(j.jointMotion,'rotationValue')})
    data=document.dataFile
    latest=data.latestVersion
    for row in joints:
        one=row["geometry"]["entityOne"] if row.get("geometry") else None
        if one and one.get("token"):
            face=design.findEntityByToken(one["token"])[0]
            row["geometry_body"]={"body":face.body.name,"component":face.body.parentComponent.name,"occurrence":getattr(getattr(face,"assemblyContext",None),"fullPathName",None)}
    return {'joints':joints,'occurrence_constraints':[{'path':o.fullPathName,'grounded':prop(o,'isGrounded'),'ground_to_parent':prop(o,'isGroundToParent'),'transform':prop(o,'transform2')} for o in root.allOccurrences if o.fullPathName.count('+')==1 and o.name.startswith(('J4_','Gripper_'))], 'cloud':{'opened_version':data.versionNumber,'is_latest':prop(data,'isLatestVersion'),'latest_version_number':data.latestVersion.versionNumber},
      'rigid_groups':[{'name':g.name,'suppressed':g.isSuppressed,'members':[o.fullPathName for o in g.occurrences]} for c in design.allComponents for g in c.rigidGroups], 'scope':'Read-only native joint-frame and cloud-version observations'}

def _cartridge_stock(design, housing, offset_mm):
    # All construction is native temporary BRep in component-local centimeters.
    import assembly_access_native as access
    m=fusion.TemporaryBRepManager.get()
    source=housing.component.bRepBodies.item(0)
    if housing.name!='J5_internal_motor_housing:1' or housing.component.bRepBodies.count!=1:
        raise ValueError('Requires the reviewed single-body J5 motor housing')
    original=m.copy(source);shift=core.Matrix3D.create()
    shift.translation=core.Vector3D.create(0,offset_mm/10,0)
    moved=m.copy(source)
    if not m.transform(moved,shift):raise RuntimeError('Native stock translation failed')
    retained=m.copy(original)
    access.boolean(m,retained,access.box(m,(-8,-8,45),(8,2.8,57.6)),fusion.BooleanTypes.IntersectionBooleanType)
    tube=access.cylinder(m,0,54.2,3.4,2.7,2.8+offset_mm/10)
    access.boolean(m,tube,access.cylinder(m,0,54.2,2.5,2.69,2.81+offset_mm/10),fusion.BooleanTypes.DifferenceBooleanType)
    access.boolean(m,moved,tube,fusion.BooleanTypes.UnionBooleanType)
    access.boolean(m,moved,retained,fusion.BooleanTypes.UnionBooleanType)
    if not moved.isSolid or moved.lumps.count!=1:raise RuntimeError('Offset cartridge is not one connected native solid')
    return moved

def trial_offset(design,housing,scope,offset_mm):
    import math,adsk,geometry
    if offset_mm!=150:raise ValueError('Only reviewed 150 mm axial offset is permitted')
    # Source-module access stays within the fixed maintained CAD directory.
    import sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    stock=_cartridge_stock(design,housing,offset_mm)
    root=design.rootComponent;m=fusion.TemporaryBRepManager.get()
    joints=[]
    for name,deg in (('J3 Elbow Pitch (12 to 1)',135),('J4 Wrist 1 Pitch (4 to 1)',110)):
        hits=[j for j in root.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(hits)!=1:raise ValueError('Native fold axis is not unique')
        native=hits[0].nativeObject or hits[0]
        if abs(native.jointMotion.rotationValue)>1e-7:raise ValueError('Start from mechanical zero')
        joints.append((native,deg))
    def moved(path):
        return ('+J4_Rotating_and_J5_54T_Drum:1+J5_internal_' in path or
          path.startswith('Grip:1') or '+Gripper_' in path or
          any(('+'+prefix) in path for prefix in ('J5_','J6_','Wrist_internal_')))
    rows=[];findings=[];candidates=0
    try:
        for j,deg in joints:j.jointMotion.rotationValue=math.radians(deg)
        adsk.doEvents()
        bodies=geometry.scoped_bodies(design,scope,False)
        for b in bodies:
            if not b.isSolid:continue
            path=b.assemblyContext.fullPathName
            if path==housing.fullPathName:
                copy=m.copy(stock)
                if not m.transform(copy,housing.transform2):raise RuntimeError('Stock placement failed')
            else:
                copy=m.copy(b)
                if moved(path):
                    t=core.Matrix3D.create();t.translation=core.Vector3D.create(0,offset_mm/10,0)
                    if not m.transform(copy,t):raise RuntimeError('Trial native placement failed')
            rows.append((path,b.name,copy))
        for i,(pa,na,a) in enumerate(rows):
            for pb,nb,b in rows[i+1:]:
                # Only pairs changed by the offset need a new native check.
                if not (moved(pa) or moved(pb) or pa==housing.fullPathName or pb==housing.fullPathName):continue
                if not geometry.boxes_overlap(geometry.box_mm(a),geometry.box_mm(b)):continue
                candidates+=1;overlap=m.copy(a)
                if not m.booleanOperation(overlap,b,fusion.BooleanTypes.IntersectionBooleanType):
                    raise RuntimeError('Native trial intersection failed')
                if overlap.isSolid and overlap.volume*1000>1e-5:
                    findings.append({'one':pa,'two':pb,'volume_mm3':overlap.volume*1000})
    finally:
        for j,deg in reversed(joints):j.jointMotion.rotationValue=0
        if not design.computeAll():raise RuntimeError('Trial pose restoration failed')
        adsk.doEvents()
    bb=stock.boundingBox
    return {'offset_mm':offset_mm,'trial_pose_deg':{'J3':135,'J4':110},
      'housing_single_solid':True,'housing_dimensions_mm':[(b-a)*10 for a,b in zip(bb.minPoint.asArray(),bb.maxPoint.asArray())],
      'solid_count':len(rows),'native_candidates':candidates,'findings':findings,
      'method':'Native temporary BRep union and exact intersections; no persisted geometry changes',
      'joint_limits_changed':False,'outside_connector_diameter_mm':68,'connector_wall_mm':9,
      'restored':True,'physical_fit_verified':False}

def _elbow_stock(design,housing,offset_mm):
    import assembly_access_native as access
    if housing.name!='J3_Rotating_Elbow_Drum:1' or housing.component.bRepBodies.count!=1:
        raise ValueError('Requires reviewed original J3 rotating drum')
    m=fusion.TemporaryBRepManager.get();source=housing.component.bRepBodies.item(0)
    original=m.copy(source);moved=m.copy(source)
    t=core.Matrix3D.create();t.translation=core.Vector3D.create(0,-offset_mm/10,0)
    if not m.transform(moved,t):raise RuntimeError('Elbow native translation failed')
    retained=m.copy(original)
    # Retain only the original cylindrical bearing interface; the abandoned
    # forearm socket belongs at the translated end, not at both ends.
    access.boolean(m,retained,access.cylinder(m,0,36.2,3.9,-8,8),fusion.BooleanTypes.IntersectionBooleanType)
    # Open the abandoned rear wall into the internal axial conduit, retaining
    # the original central hub and its screw/bearing interfaces.
    # Four wire windows leave continuous spokes from the bearing hub to
    # the outer drum. A full annular cut would disconnect that load path.
    for x,z in ((2,36.2),(-2,36.2),(0,38.2),(0,34.2)):
        access.boolean(m,retained,access.cylinder(m,x,z,.4,-2.81,-.78),fusion.BooleanTypes.DifferenceBooleanType)
    tube=access.cylinder(m,0,36.2,3.9,-offset_mm/10,-2.7)
    access.boolean(m,tube,access.cylinder(m,0,36.2,2.6,-offset_mm/10-.01,-2.69),fusion.BooleanTypes.DifferenceBooleanType)
    access.boolean(m,moved,tube,fusion.BooleanTypes.UnionBooleanType)
    access.boolean(m,moved,retained,fusion.BooleanTypes.UnionBooleanType)
    if not moved.isSolid or moved.lumps.count!=1:raise RuntimeError('Extended elbow is not one connected native solid')
    return moved

def trial_elbow_offset(design,housing,scope,offset_mm):
    import math,adsk,geometry,sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    if offset_mm!=190:raise ValueError('Only reviewed 190 mm elbow candidate')
    stock=_elbow_stock(design,housing,offset_mm)
    root=design.rootComponent;m=fusion.TemporaryBRepManager.get()
    before=[(o,list(o.transform2.asArray())) for o in root.allOccurrences]
    joints=[]
    for name,deg in (('J3 Elbow Pitch (12 to 1)',135),('J4 Wrist 1 Pitch (4 to 1)',110)):
        hits=[j for j in root.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(hits)!=1:raise ValueError('Native fold axis is not unique')
        native=hits[0].nativeObject or hits[0]
        if abs(native.jointMotion.rotationValue)>1e-7:raise ValueError('Start from mechanical zero')
        joints.append((native,deg))
    def moved(path):
        return (path.startswith('Grip:1') or '+Gripper_' in path or '+Forearm_Hollow_Tube:' in path or
          any(('+'+prefix) in path for prefix in ('J4_','J5_','J6_','Wrist_internal_')))
    rows=[];findings=[];candidates=0
    try:
        for j,deg in joints:j.jointMotion.rotationValue=math.radians(deg)
        adsk.doEvents()
        bodies=geometry.scoped_bodies(design,scope,False)
        for b in bodies:
            if not b.isSolid:continue
            path=b.assemblyContext.fullPathName
            if path==housing.fullPathName:
                copy=m.copy(stock)
                if not m.transform(copy,housing.transform2):raise RuntimeError('Elbow placement failed')
            else:
                copy=m.copy(b)
                if moved(path):
                    t=core.Matrix3D.create();t.translation=core.Vector3D.create(0,-offset_mm/10,0)
                    if not m.transform(copy,t):raise RuntimeError('Trial placement failed')
            rows.append((path,b.name,copy))
        for i,(pa,na,a) in enumerate(rows):
            for pb,nb,b in rows[i+1:]:
                if not (moved(pa) or moved(pb) or pa==housing.fullPathName or pb==housing.fullPathName):continue
                if not geometry.boxes_overlap(geometry.box_mm(a),geometry.box_mm(b)):continue
                candidates+=1;overlap=m.copy(a)
                if not m.booleanOperation(overlap,b,fusion.BooleanTypes.IntersectionBooleanType):
                    raise RuntimeError('Native trial intersection failed')
                if overlap.isSolid and overlap.volume*1000>1e-5:
                    findings.append({'one':pa,'two':pb,'volume_mm3':overlap.volume*1000,
                      'bounds_mm':geometry.box_mm(overlap)})
    finally:
        for j,deg in reversed(joints):j.jointMotion.rotationValue=0
        if not design.computeAll():raise RuntimeError('Trial pose restoration failed')
        adsk.doEvents()
    delta=max(max(abs(a-b) for a,b in zip(t,o.transform2.asArray())) for o,t in before)
    if delta>1e-7:raise RuntimeError('Trial source placement did not restore: '+str(delta))
    bb=stock.boundingBox
    return {'elbow_offset_mm':-offset_mm,'trial_pose_deg':{'J3':135,'J4':110},
      'housing_single_solid':True,'housing_dimensions_mm':[(b-a)*10 for a,b in zip(bb.minPoint.asArray(),bb.maxPoint.asArray())],
      'solid_count':len(rows),'native_candidates':candidates,'findings':findings,
      'method':'Native temporary BRep union/intersections; no persisted shape changes',
      'joint_limits_changed':False,'outside_connector_diameter_mm':78,'connector_wall_mm':13,
      'pose_restoration_max_delta_cm':delta,'physical_fit_verified':False}

def render_elbow_candidate(design,housing,scope,preview_id):
    """Display only native transient BReps; preserve production bodies and pose."""
    import adsk,geometry,sys,math,hashlib
    from pathlib import Path
    from policy import diagnostic_path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    stock=_elbow_stock(design,housing,190)
    m=fusion.TemporaryBRepManager.get();root=design.rootComponent
    out=diagnostic_path('fold-candidate-renders/'+preview_id)
    out.mkdir(parents=True,exist_ok=False)
    bodies=geometry.scoped_bodies(design,scope,False)
    rows=[]
    for body in bodies:
        if not body.isSolid:continue
        path=body.assemblyContext.fullPathName
        if path==housing.fullPathName:placed=m.copy(stock)
        else:
            placed=m.copy(body)
            if (path.startswith('Grip:1') or '+Gripper_' in path or '+Forearm_Hollow_Tube:' in path or
                any(('+'+prefix) in path for prefix in ('J4_','J5_','J6_','Wrist_internal_'))):
                t=core.Matrix3D.create();t.translation=core.Vector3D.create(0,-19,0)
                if not m.transform(placed,t):raise RuntimeError('Preview body placement failed')
        yellow=any(n in path for n in ('Hollow_Tube','rack_','Jaw_','J6_service_'))
        rows.append((path,placed,yellow,path==housing.fullPathName))
    viewport=adsk.core.Application.get().activeViewport
    camera=geometry.copy_camera(viewport.camera);style=viewport.visualStyle
    visible=[(o,o.isLightBulbOn) for o in root.occurrences]
    groups=[];images=[]
    try:
        for o,on in visible:o.isLightBulbOn=False
        viewport.visualStyle=core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
        group=root.customGraphicsGroups.add();groups.append(group)
        graphic=[]
        for path,body,yellow,is_stock in rows:
            item=group.addBRepBody(body)
            if not item:raise RuntimeError('Native custom BRep graphics failed')
            item.isSelectable=False
            rgb=(225,178,36) if yellow else (70,77,87)
            item.color=fusion.CustomGraphicsAppearanceColorEffect.create(housing.component.bRepBodies.item(0).appearance)
            graphic.append((item,body,is_stock))
        views=[
          ('01-elbow-bearing-end-three-quarter',(1,1,.65),True),
          ('02-elbow-opposite-end-three-quarter',(-1,-1,.65),True),
          ('03-elbow-side-profile',(1,0,0),True),
          ('04-arm-with-offset-elbow',(1,-1,.75),False)]
        for name,direction,isolated in views:
            for item,body,is_stock in graphic:item.isVisible=(is_stock if isolated else True)
            selected=[b for _,b,s in graphic if s or not isolated]
            boxes=[geometry.box_mm(b) for b in selected]
            lo=[min(b[i] for b in boxes)/10 for i in range(3)]
            hi=[max(b[i+3] for b in boxes)/10 for i in range(3)]
            center=[(a+b)/2 for a,b in zip(lo,hi)]
            diagonal=math.sqrt(sum((b-a)**2 for a,b in zip(lo,hi)))
            c=core.Camera.create();c.cameraType=core.CameraTypes.OrthographicCameraType
            c.target=core.Point3D.create(*center)
            dv=core.Vector3D.create(*direction);dv.normalize();dv.scaleBy(diagonal*3)
            eye=c.target.copy();eye.translateBy(dv);c.eye=eye
            c.upVector=core.Vector3D.create(0,0,1)
            c.isSmoothTransition=False;c.isFitView=False
            c.setExtents(diagonal*1.10*1600/1200,diagonal*1.10)
            viewport.camera=c;adsk.doEvents();viewport.refresh()
            c=viewport.camera;c.setExtents(diagonal*1.10*1600/1200,diagonal*1.10)
            c.isSmoothTransition=False;c.isFitView=False;viewport.camera=c
            adsk.doEvents();viewport.refresh()
            path=out/(name+'.png')
            if not viewport.saveAsImageFile(str(path),1600,1200):raise RuntimeError('Native viewport capture failed')
            images.append({'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
              'view':name,'isolated_part':isolated,'visual_review':'Caller must open and examine image'})
    finally:
        for group in reversed(groups):
            if group.isValid:group.deleteMe()
        for o,on in visible:
            if o.isValid:o.isLightBulbOn=on
        viewport.visualStyle=style;geometry.restore_camera(viewport,camera)
    return {'images':images,'source':'Native Fusion temporary BRep candidate displayed by CustomGraphicsBRepBody',
      'production_geometry_changed':False,'pose_changed':False,'preview_only':True,
      'offset_mm':-190,'part_dimensions_mm':[78,246.1,85]}
