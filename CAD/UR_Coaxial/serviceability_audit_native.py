"""Native witnesses and narrowly guarded repairs for W1 serviceability.

Audit functions preserve the document. Explicit correction/install functions
change only their named targets. Native units are converted in each result.
"""
import math
import adsk.core as core
import adsk.fusion as fusion

WRIST_PARTS = {
    'Wrist_internal_J6_motor_cover',
    'Wrist_internal_J6_bearing_retainer',
    'Wrist_internal_J5_service_base_rear_clearance',
    'Wrist_internal_J6_main_case_rear_clearance',
    'Wrist_internal_J6_front_cap_wired',
}

MOTOR_ROUTES = {
    'J2': ('J2_17HE15_1504S_Motor:1', 'J2_service_motor_housing:1', (0,-1,0)),
    'J3': ('J3_17HE15_1504S_Motor:1', 'J3_internal_motor_housing:1', (0,1,0)),
    'J4': ('J4_17HE15_1504S_Motor:1', 'J4_internal_motor_housing:1', (0,-1,0)),
    'J5': ('J5_Creality_42_34_Motor:1', 'J5_internal_motor_housing:1', (1,0,0)),
    'J6': ('J6_Creality_42_34_Motor_Service:1', 'Wrist_internal_J6_main_case_rear_clearance:1', (0,1,0)),
}


def segmented_route(body, obstacle, direction, manager, access):
    """Conservative continuous cover split at the actual hardware's planes.

    Every occupied cell is clipped from the real BRep. Its enclosing prism or
    a verified containing coaxial cylinder must be clear for the entire path.
    Unresolved conservative cells remain unresolved, never a sampled pass.
    """
    axis=next(i for i,v in enumerate(direction) if v)
    bb=body.boundingBox;lo=list(bb.minPoint.asArray());hi=list(bb.maxPoint.asArray())
    cuts=[[lo[k],hi[k]] for k in range(3)]
    cylinders=[]
    for face in body.faces:
        g=face.geometry
        if g.objectType=='adsk::core::Plane':
            for k in range(3):
                v=g.origin.asArray()[k]
                if abs(g.normal.asArray()[k])>.999999 and lo[k]+1e-6<v<hi[k]-1e-6:
                    cuts[k].append(v)
        elif g.objectType=='adsk::core::Cylinder' and abs(g.axis.asArray()[axis])>.999999:
            cylinders.append((g.radius,list(g.origin.asArray())))
    cuts=[sorted(set(round(x,9) for x in row)) for row in cuts]
    rows=[]
    def certificate(piece):
        bounds=piece.boundingBox;a=list(bounds.minPoint.asArray());b=list(bounds.maxPoint.asArray())
        sweep_a=a.copy();sweep_b=b.copy()
        sweep_a[axis]=min(a[axis],a[axis]+direction[axis]*10)
        sweep_b[axis]=max(b[axis],b[axis]+direction[axis]*10)
        test=access.box(manager,sweep_a,sweep_b)
        access.boolean(manager,test,manager.copy(obstacle),fusion.BooleanTypes.IntersectionBooleanType)
        if not test.isSolid or test.volume*1000<=1e-5:return 'bounding_prism'
        for radius,origin in cylinders:
            p=origin.copy();q=origin.copy();p[axis]=sweep_a[axis]-.001;q[axis]=sweep_b[axis]+.001
            cyl=manager.createCylinderOrCone(core.Point3D.create(*p),radius,core.Point3D.create(*q),radius)
            excess=manager.copy(piece)
            access.boolean(manager,excess,manager.copy(cyl),fusion.BooleanTypes.DifferenceBooleanType)
            if excess.isSolid and excess.volume*1000>1e-5:continue
            access.boolean(manager,cyl,manager.copy(obstacle),fusion.BooleanTypes.IntersectionBooleanType)
            if not cyl.isSolid or cyl.volume*1000<=1e-5:return 'containing_coaxial_cylinder'
        return None
    other=[k for k in range(3) if k!=axis]
    for start,end in zip(cuts[axis],cuts[axis][1:]):
        a=lo.copy();b=hi.copy();a[axis]=start;b[axis]=end
        piece=manager.copy(body)
        access.boolean(manager,piece,access.box(manager,a,b),fusion.BooleanTypes.IntersectionBooleanType)
        if not piece.isSolid or piece.volume*1000<1e-8:continue
        method=certificate(piece)
        if method:
            rows.append({'bounds_cm':a+b,'continuous_clear':True,'method':method});continue
        cells=(len(cuts[other[0]])-1)*(len(cuts[other[1]])-1)
        if cells>128:
            rows.append({'bounds_cm':a+b,'continuous_clear':False,'reason':'transverse subdivision bound exceeded'});continue
        for u0,u1 in zip(cuts[other[0]],cuts[other[0]][1:]):
            for v0,v1 in zip(cuts[other[1]],cuts[other[1]][1:]):
                aa=a.copy();bb=b.copy();aa[other[0]]=u0;bb[other[0]]=u1;aa[other[1]]=v0;bb[other[1]]=v1
                chunk=manager.copy(piece)
                access.boolean(manager,chunk,access.box(manager,aa,bb),fusion.BooleanTypes.IntersectionBooleanType)
                if not chunk.isSolid or chunk.volume*1000<1e-8:continue
                method=certificate(chunk)
                rows.append({'bounds_cm':aa+bb,'continuous_clear':method is not None,'method':method})
    return {'axis_plane_cuts_cm':cuts,'occupied_cells':rows,
        'continuous_clear':bool(rows) and all(r['continuous_clear'] for r in rows),
        'method':'Actual BRep clipped at hardware planar boundaries; conservative enclosing swept volumes for each occupied cell'}


def gear_barrel_route(design, barrel, target, gears):
    """Certify axial passage against a native translation-invariant envelope.

    A thin barrel section is stretched axially, never radially. Require its
    lateral faces to be translation invariant and prove it contains ALL
    barrel material in each gear's swept radial/axial region. If the gear is disjoint from this
    envelope and stays within its long axial span, its whole100mm withdrawal
    is clear. Unsupported surfaces/transforms remain inconclusive.
    """
    import sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import geometry
    import assembly_access_native as access
    expected={'J2':'J2_service_ring_barrel:1','J3':'J3_internal_ring_barrel:1',
        'J4':'J4_internal_ring_barrel:1','J5':'J5_internal_ring_barrel:1'}[target]
    if barrel.name!=expected or barrel.component.bRepBodies.count!=1:
        raise ValueError('Wrong current ring barrel')
    for o in gears:
        if not o.fullPathName.startswith('Segment:1+'+target+'_') or not any(s in o.name for s in ('Sun','Planet','Carrier')):
            raise ValueError('Unreviewed planetary stack')
    axis=2 if target=='J5' else 1;sign=-1 if target=='J3' else 1
    center=[0,4.5,0] if axis==2 else [0,0,{'J2':18.2,'J3':36.2,'J4':54.2}[target]]
    radial=[i for i in range(3) if i!=axis]
    m=fusion.TemporaryBRepManager.get();body=barrel.bRepBodies.item(0);rows=[]
    for gear in geometry.scoped_bodies(design,{'entity_tokens':[o.entityToken for o in gears]},False):
        if not gear.isSolid:continue
        gb=gear.boundingBox;glo=list(gb.minPoint.asArray());ghi=list(gb.maxPoint.asArray())
        radius=max((math.hypot(*(v.geometry.asArray()[i]-center[i] for i in radial)) for v in gear.vertices),default=0)
        for face in gear.faces:
            g=face.geometry
            if g.objectType.endswith('Cylinder') and abs(abs(g.axis.asArray()[axis])-1)<1e-7:
                radius=max(radius,math.hypot(*(g.origin.asArray()[i]-center[i] for i in radial))+g.radius)
            elif not g.objectType.endswith('Plane'):
                radius=max(radius,math.hypot(*(max(abs(glo[i]-center[i]),abs(ghi[i]-center[i])) for i in radial)))
        radius+=.005 # Conservative0.05mm radial margin; axial motion preserves radius.
        relevant=m.copy(body)
        tube=access.cylinder_z(m,0,4.5,radius,-100,100) if axis==2 else access.cylinder(m,0,center[2],radius,-100,100)
        access.boolean(m,relevant,tube,fusion.BooleanTypes.IntersectionBooleanType)
        lo=[-1000,-1000,-1000];hi=[1000,1000,1000]
        if sign>0:lo[axis]=glo[axis]
        else:hi[axis]=ghi[axis]
        if relevant.isSolid:access.boolean(m,relevant,access.box(m,lo,hi),fusion.BooleanTypes.IntersectionBooleanType)
        row={'body':geometry.identity(gear),'radial_bound_mm':radius*10,'continuous_clear':False}
        if not relevant.isSolid:
            rows.append(dict(row,continuous_clear=True,reason='No barrel material in this gear swept radial/axial region'));continue
        bb=relevant.boundingBox;mid=(bb.minPoint.asArray()[axis]+bb.maxPoint.asArray()[axis])/2
        lo=[-1000,-1000,-1000];hi=[1000,1000,1000];lo[axis]=mid-.0005;hi[axis]=mid+.0005
        slab=m.copy(relevant);access.boolean(m,slab,access.box(m,lo,hi),fusion.BooleanTypes.IntersectionBooleanType)
        if not slab.isSolid:rows.append(dict(row,inconclusive='No solid midpoint section'));continue
        transform=core.Matrix3D.create();scale=200000
        transform.setCell(axis,axis,scale);transform.setCell(axis,3,mid*(1-scale))
        try:transformed=m.transform(slab,transform)
        except RuntimeError as exc:rows.append(dict(row,inconclusive='Native axial scaling refused: '+str(exc)));continue
        if not transformed:rows.append(dict(row,inconclusive='Native axial scaling unsupported'));continue
        eb=slab.boundingBox;emin=eb.minPoint.asArray()[axis];emax=eb.maxPoint.asArray()[axis]
        unsupported=[]
        for face in slab.faces:
            g=face.geometry;kind=g.objectType
            if kind.endswith('Plane'):
                value=abs(g.normal.asArray()[axis]);valid=value<1e-7
                if abs(value-1)<1e-7:
                    position=face.boundingBox.minPoint.asArray()[axis]
                    valid=min(abs(position-emin),abs(position-emax))<1e-5
            elif kind.endswith(('Cylinder','EllipticalCylinder')):
                vector=getattr(g,'axis',None)
                valid=vector is not None and abs(abs(vector.asArray()[axis])-1)<1e-7
            else:valid=False
            if not valid:unsupported.append({'type':kind,'bounds_cm':list(face.boundingBox.minPoint.asArray())+list(face.boundingBox.maxPoint.asArray())})
        if unsupported:rows.append(dict(row,inconclusive='Unsupported section surfaces',surfaces=unsupported));continue
        outside=m.copy(relevant);access.boolean(m,outside,m.copy(slab),fusion.BooleanTypes.DifferenceBooleanType)
        omitted=outside.volume*1000 if outside.isSolid else 0
        covered=gb.minPoint.asArray()[axis]-10>=emin and gb.maxPoint.asArray()[axis]+10<=emax
        test=m.copy(gear);access.boolean(m,test,m.copy(slab),fusion.BooleanTypes.IntersectionBooleanType)
        overlap=test.volume*1000 if test.isSolid else 0
        rows.append(dict(row,envelope_intersection_mm3=overlap,relevant_barrel_outside_envelope_mm3=omitted,
            entire_travel_inside_axial_span=covered,continuous_clear=omitted<=1e-5 and overlap<=1e-5 and covered))
    return {'target':target,'barrel':barrel.fullPathName,'read_only':True,'withdrawal_mm':100,
        'continuous_clear':bool(rows) and all(r['continuous_clear'] for r in rows),'rows':rows,
        'method':'Per-gear translation-invariant native material superset; actual relevant barrel material containment and exact gear disjointness required'}


def j4_socket_mount_trial(design, housing, motor, rear_cap, sun, scope):
    """Read-only trial of a 1.5mm rearward motor seat for 3mm M3 heads."""
    import sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import geometry
    import assembly_access_native as access
    expected=['J4_internal_motor_housing:1','J4_17HE15_1504S_Motor:1','J4_Left_Yellow_Cap:1','J4_18T_Sun:1']
    if [o.name for o in (housing,motor,rear_cap,sun)]!=expected:
        raise ValueError('Wrong J4 socket-mount trial entities')
    if housing.component.bRepBodies.count!=1 or rear_cap.component.bRepBodies.count!=1:
        raise ValueError('Requires current single-body print components')
    m=fusion.TemporaryBRepManager.get();diff=fusion.BooleanTypes.DifferenceBooleanType
    union=fusion.BooleanTypes.UnionBooleanType;inter=fusion.BooleanTypes.IntersectionBooleanType
    h=m.copy(housing.bRepBodies.item(0));cap=m.copy(rear_cap.bRepBodies.item(0))
    for a in (-1.55,1.55):
        for b in (-1.55,1.55):
            pad=access.cylinder(m,a,54.2+b,.56,-.15,0)
            access.boolean(m,pad,access.cylinder(m,a,54.2+b,.17,-.151,.001),diff)
            access.boolean(m,h,pad,union)
            access.boolean(m,h,access.cylinder(m,a,54.2+b,.31,.10,.251),diff)
    # Match the existing OD82 housing, with all four rear fasteners inside
    # that cylinder. A8mm cap provides3.5mm stock under4.5mm counterbores.
    cap=access.cylinder(m,0,54.2,4.1,-4.62,-3.82)
    access.boolean(m,cap,access.cylinder(m,0,54.2,2.92,-3.97,-3.819),diff)
    rear_axes=[(3.45*math.cos(math.radians(a)),54.2+3.45*math.sin(math.radians(a))) for a in (45,135,225,315)]
    for x,z in rear_axes:
        access.boolean(m,h,access.cylinder(m,x,z,.28,-3.801,-3.0),diff)
        access.boolean(m,cap,access.cylinder(m,x,z,.22,-4.621,-3.819),diff)
        access.boolean(m,cap,access.cylinder(m,x,z,.4,-4.621,-4.17),diff)
    if not h.isSolid or h.lumps.count!=1 or not cap.isSolid or cap.lumps.count!=1:
        raise RuntimeError('J4 trial split a print part')
    shifted=[];transform=core.Matrix3D.create();transform.translation=core.Vector3D.create(0,-.15,0)
    original=geometry.scoped_bodies(design,{'entity_tokens':[motor.entityToken]},False)
    for body in original:
        if body.isSolid:
            cp=m.copy(body)
            if not m.transform(cp,transform):raise RuntimeError('Motor trial translation failed')
            shifted.append(cp)
    if len(shifted)!=2:raise ValueError('Expected inspected motor can and shaft solids')
    obstacles=[('trial housing',h),('trial rear cap',cap)]
    for other in geometry.scoped_bodies(design,{'entity_tokens':scope},False):
        ident=geometry.identity(other)
        if ident.get('occurrence') in (housing.fullPathName,motor.fullPathName,rear_cap.fullPathName):continue
        if other.isSolid:obstacles.append((ident,other))
    findings=[]
    def volume_overlap(a,b):
        test=m.copy(a);access.boolean(m,test,m.copy(b),inter)
        return test.volume*1000 if test.isSolid else 0
    for index,body in enumerate(shifted):
        for name,obstacle in obstacles:
            if not geometry.boxes_overlap(geometry.box_mm(body),geometry.box_mm(obstacle)):continue
            volume=volume_overlap(body,obstacle)
            if volume>1e-5:findings.append({'motor_solid':index,'obstacle':name,'volume_mm3':volume})
    rear_screws=[]
    for x,z in rear_axes:
        screw=access.cylinder(m,x,z,.2,-4.17,-3.17)
        head=access.cylinder(m,x,z,.35,-4.57,-4.17)
        overlaps=[volume_overlap(screw,body)+volume_overlap(head,body) for body in shifted]
        rear_screws.append({'axis_xz_mm':[10*x,10*z],'motor_overlap_mm3':overlaps,
            'housing_shaft_overlap_mm3':volume_overlap(screw,h),'cap_shaft_overlap_mm3':volume_overlap(screw,cap),
            'cap_head_overlap_mm3':volume_overlap(head,cap),'under_head_length_mm':10,'insert_engagement_mm':6.3})
    shaft=shifted[1].boundingBox;gear=sun.boundingBox
    engaged=max(0,min(shaft.maxPoint.y,gear.maxPoint.y)-max(shaft.minPoint.y,gear.minPoint.y))*10
    width=(gear.maxPoint.y-gear.minPoint.y)*10
    return {'dry_run':True,'motor_translation_mm':[0,-1.5,0],
        'motor_intersections':findings,'rear_cap_screw_envelopes':rear_screws,
        'shaft_sun_axial_engagement_mm':engaged,'sun_axial_width_mm':width,
        'printed_screw_seat_floor_mm':2.5,'rear_cap_backing_mm':6.5,
        'rear_cap_counterbore_floor_mm':3.5,'rear_cap_od_mm':82,'rear_cap_thickness_mm':8,
        'rear_insert_radial_stock_mm':2.7,'rear_cap_counterbore_radial_wall_mm':2.5,
        'rear_fastener_layout':'R34.5 inside existing housing OD82',
        'housing_single_solid':True,'rear_cap_single_solid':True,
        'housing_volume_mm3':h.volume*1000,'rear_cap_volume_mm3':cap.volume*1000,
        'trial_clear':not findings and not any(any(v>1e-5 for v in r['motor_overlap_mm3']) or any(r[k]>1e-5 for k in ('housing_shaft_overlap_mm3','cap_shaft_overlap_mm3','cap_head_overlap_mm3')) for r in rear_screws) and engaged>=width-1e-5,
        'scope':'Trial motor, proposed internal housing pads and rear relief; unchanged joint frames. No production geometry changed.'}


def install_j4_socket_mount(design, housing, motor, rear_cap, sun, scope, hardware, fixed_to):
    """Install only the checked internal J4 motor-seat/rear-fastener layout."""
    import sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import assembly_access_native as access
    import importlib
    access=importlib.reload(access)
    if hardware.name!='Hardware:1' or fixed_to.name!='J4_Stationary_54T_Drum:1':
        raise ValueError('Wrong hardware owner or J4 rigid attachment')
    comp=housing.component
    if comp.attributes.itemByName('ArmothyW1','J4SocketMount'):
        raise ValueError('Socket mount already exists; inspect instead of replaying')
    trial=j4_socket_mount_trial(design,housing,motor,rear_cap,sun,scope)
    if not trial['trial_clear']:raise RuntimeError('J4 native preflight failed: '+str(trial))
    access.relocate_wrist_reference(design,motor,hardware,fixed_to,True)
    body=comp.bRepBodies.item(0);cap_comp=rear_cap.component;cap=cap_comp.bRepBodies.item(0)
    centers=[(a,54.2+b) for a in (-1.55,1.55) for b in (-1.55,1.55)]
    access.annular_join_y(body,centers,.56,.17,-.15,0,'W1 J4 internal motor seats retain 2.5 mm floor')
    access.cut_y_circles(body,centers,.31,.251,.10,'W1 J4 3 mm socket-head recesses')
    axes=[(3.45*math.cos(math.radians(a)),54.2+3.45*math.sin(math.radians(a))) for a in (45,135,225,315)]
    access.cut_y_circles(body,axes,.28,-3.801,-3.0,'W1 J4 internal rear M4 8 mm inserts')
    # Fill the previous lid entirely with a same-axis cylinder before the
    # new holes are cut. This preserves its occurrence and one native body.
    normal=cap_comp.xZConstructionPlane.geometry.normal.y
    pi=cap_comp.constructionPlanes.createInput()
    pi.setByOffset(cap_comp.xZConstructionPlane,core.ValueInput.createByReal(-4.62 if normal>0 else 4.62))
    plane=cap_comp.constructionPlanes.add(pi);sketch=cap_comp.sketches.add(plane)
    sketch.sketchCurves.sketchCircles.addByCenterRadius(sketch.modelToSketchSpace(core.Point3D.create(0,-4.62,54.2)),4.1)
    join=cap_comp.features.extrudeFeatures.createInput(sketch.profiles.item(0),fusion.FeatureOperations.JoinFeatureOperation)
    join.setDistanceExtent(False,core.ValueInput.createByReal(.8 if normal>0 else -.8))
    cap_comp.features.extrudeFeatures.add(join).name='W1 J4 rear cap matches smooth OD82 housing'
    sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    cap=cap_comp.bRepBodies.item(0)
    access.cut_y_circles(cap,[(0,54.2)],2.92,-3.97,-3.819,'W1 J4 rearward motor clearance pocket')
    access.cut_y_circles(cap,axes,.22,-4.621,-3.819,'W1 J4 internal rear M4 through holes')
    access.cut_y_circles(cap,axes,.4,-4.621,-4.17,'W1 J4 recessed rear M4 socket heads')
    for owner,expected in ((comp,trial['housing_volume_mm3']),(cap_comp,trial['rear_cap_volume_mm3'])):
        if owner.bRepBodies.count!=1 or owner.bRepBodies.item(0).lumps.count!=1 or abs(owner.bRepBodies.item(0).volume*1000-expected)>1e-3:
            raise RuntimeError('J4 persisted print differs from checked native trial')
    for key,value in (('MotorHeadRecessDepthMm','2.9'),('MotorHeadMaximumHeightMm','3.0'),('MotorFaceOffsetMm','-1.5')):
        old=comp.attributes.itemByName('ArmothyW1',key)
        if old:old.deleteMe()
        comp.attributes.add('ArmothyW1',key,value)
    moved=access.relocate_wrist_reference(design,motor,hardware,fixed_to,False)
    comp.attributes.add('ArmothyW1','J4SocketMount','3mm M3 heads;2.5mm seats;motor-1.5mmY;R34.5 rear M4 inserts')
    cap_comp.attributes.add('ArmothyW1','J4SocketMount','OD82 smooth rear cap;8mm thickness;M4x10 nominal;6.3mm insert engagement')
    return {'installed':True,'preflight':trial,'motor':moved,'physical_fit_verified':False}


def j5_sensor_routes(design, base, case, sensors):
    """Check actual J5 sensor withdrawal through the opened split chamber."""
    import sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import geometry
    import assembly_access_native as access
    if base.name!='Wrist_internal_J5_service_base_rear_clearance:1' or case.name!='Wrist_internal_J6_main_case_rear_clearance:1':
        raise ValueError('Requires current split J5 chamber')
    required={'J5_H2010_Internal_A_Service:1','J5_H2010_Internal_B_Service:1','J5_Ender3_Home_Switch_Internal_Service:1'}
    if {o.name for o in sensors}!=required or len(sensors)!=3:
        raise ValueError('Requires the three current service sensors')
    m=fusion.TemporaryBRepManager.get();rows=[];corridor_rows=[]
    for sensor in sensors:
        solids=[b for b in geometry.scoped_bodies(design,{'entity_tokens':[sensor.entityToken]},False) if b.isSolid]
        if not solids:raise ValueError('No real sensor solids')
        for housing,sign in ((base,1),(case,-1)):
            obstacles=[b for b in geometry.scoped_bodies(design,{'entity_tokens':[housing.entityToken]},False) if b.isSolid]
            if len(obstacles)!=1:raise ValueError('Requires one connected housing solid')
            # Annular J5 pocket is invariant in XY during axial withdrawal.
            # Use a finite corridor containing the entire 100mm route. The
            # current hardware's exact Z bounds set the closed end, avoiding
            # a claim that the floor/ceiling themselves are open.
            low=min(b.boundingBox.minPoint.z for b in solids)
            high=max(b.boundingBox.maxPoint.z for b in solids)
            z0,z1=(low,high+10) if sign>0 else (low-10,high)
            corridor=access.cylinder_z(m,0,4.5,3.1,z0,z1)
            access.boolean(m,corridor,access.cylinder_z(m,0,4.5,.55,z0-.001,z1+.001),fusion.BooleanTypes.DifferenceBooleanType)
            test=m.copy(corridor)
            access.boolean(m,test,m.copy(obstacles[0]),fusion.BooleanTypes.IntersectionBooleanType)
            occupied=test.volume*1000 if test.isSolid else 0
            outside=[]
            for body in solids:
                test=m.copy(body)
                access.boolean(m,test,m.copy(corridor),fusion.BooleanTypes.DifferenceBooleanType)
                outside.append(test.volume*1000 if test.isSolid else 0)
            corridor_rows.append({'sensor':sensor.fullPathName,'housing':housing.fullPathName,
                'annulus_radii_mm':[5.5,31],'z_range_mm':[z0*10,z1*10],
                'housing_intersection_mm3':occupied,'hardware_outside_mm3':outside,
                'continuous_clear':occupied<=1e-5 and all(v<=1e-5 for v in outside)})
            for body in solids:
                bb=body.boundingBox;lo=list(bb.minPoint.asArray());hi=list(bb.maxPoint.asArray())
                lo[2]+=min(0,sign*10);hi[2]+=max(0,sign*10)
                envelope=access.box(m,lo,hi)
                access.boolean(m,envelope,m.copy(obstacles[0]),fusion.BooleanTypes.IntersectionBooleanType)
                overlap=envelope.volume*1000 if envelope.isSolid else 0
                rows.append({'sensor':sensor.fullPathName,'body':geometry.identity(body),'housing':housing.fullPathName,
                    'withdrawal_axis':'+Z' if sign>0 else '-Z','travel_mm':100,
                    'enclosing_sweep_intersection_mm3':overlap,'continuous_clear':overlap<=1e-5})
    return {'rows':rows,'corridor_rows':corridor_rows,
        'continuous_clear':all(r['continuous_clear'] for r in corridor_rows),'read_only':True,
        'assembly_order':'Install sensors in the exposed base from +Z, then lower the main case over them. Reverse for service.',
        'scope':'Actual sensor BRep enclosing sweeps against each opened housing separately; wires, connectors, mounting screws and human hand clearance are not certified.'}


def motor_fasteners(design, housing, target, stack_occurrences, head_style='conservative'):
    """Native straight-key access and installed M3 socket-head envelopes.

    The 5.8x3 mm head is an explicit design envelope, not a measurement of the
    user's screws. Report that assumption instead of silently assuming a head
    can have zero height. Gears/barrel/cap are absent while driving the screws,
    then included for the installed-head collision check.
    """
    import sys
    from pathlib import Path
    folder = str(Path(__file__).parent)
    if folder not in sys.path:
        sys.path.insert(0,folder)
    import geometry
    import assembly_access_native as access
    if housing.name != MOTOR_ROUTES[target][1]:
        raise ValueError('Wrong resolved motor housing')
    configs = {'J2':(18.2,.15,1),'J3':(36.2,4.27,-1),
        'J4':(54.2,.39,1),'J5':(4.5,63.59,1),'J6':(72.8,2.9,-1)}
    diameter,height={'conservative':(5.8,3.0),'socket_cap':(5.5,3.0),'button':(5.8,1.7)}[head_style]
    center,seat,sign = configs[target]
    recess=housing.component.attributes.itemByName('ArmothyW1','MotorHeadRecessDepthMm')
    if recess:
        seat-=sign*float(recess.value)/10
    m = fusion.TemporaryBRepManager.get()
    obstacles = geometry.scoped_bodies(design,{'entity_tokens':[housing.entityToken]},False)
    stack = geometry.scoped_bodies(design,{'entity_tokens':[o.entityToken for o in stack_occurrences]},False)
    rows=[]
    for a in (-1.55,1.55):
        for b in (-1.55,1.55):
            if target=='J5':
                axis=2;start=[a,center+b,seat]
            else:
                axis=1;start=[a,seat,center+b]
            head_end=start.copy();head_end[axis]+=sign*height/10
            key_start=start.copy();key_start[axis]+=sign*height/10
            key_end=start.copy();key_end[axis]+=sign*10
            def cyl(p,q,r):return m.createCylinderOrCone(core.Point3D.create(*p),r,core.Point3D.create(*q),r)
            head=cyl(start,head_end,diameter/20);key=cyl(key_start,key_end,.15)
            key_findings=[];head_findings=[]
            for body in obstacles:
                if not body.isSolid:continue
                test=m.copy(key)
                access.boolean(m,test,m.copy(body),fusion.BooleanTypes.IntersectionBooleanType)
                if test.isSolid and test.volume*1000>1e-5:
                    key_findings.append({'body':geometry.identity(body),'volume_mm3':test.volume*1000})
            for body in stack+obstacles:
                if not body.isSolid or not geometry.boxes_overlap(geometry.box_mm(head),geometry.box_mm(body)):continue
                test=m.copy(head)
                access.boolean(m,test,m.copy(body),fusion.BooleanTypes.IntersectionBooleanType)
                if test.isSolid and test.volume*1000>1e-5:
                    head_findings.append({'body':geometry.identity(body),'volume_mm3':test.volume*1000})
            rows.append({'seat_local_mm':[v*10 for v in start],
                'key_intersections':key_findings,'installed_head_intersections':head_findings})
    return {'target':target,'housing':housing.fullPathName,'head_style':head_style,'head_design_envelope_mm':{'diameter':diameter,'height':height},
        'key_cylindrical_envelope_mm':{'diameter':3,'length':100-height},'rows':rows,
        'key_access_clear':not any(r['key_intersections'] for r in rows),
        'installed_heads_clear':not any(r['installed_head_intersections'] for r in rows),
        'physical_screw_head_measured':False,'read_only':True,
        'assembly_order':'Mount motor and drive four screws before barrel/planetary stack/cap. Then install the checked downstream stack.',
        'scope':'Only the submitted current native housing/stack; source positions are untouched.'}


def correct_internal_clearance(design, occurrence, target, comparison_scope, dry_run):
    """Bounded internal repairs to the measured W1 defects; no external ears."""
    import sys
    from pathlib import Path
    folder=str(Path(__file__).parent)
    if folder not in sys.path:sys.path.insert(0,folder)
    import assembly_access_native as access
    import geometry
    config={
        'J2_M3':('J2_service_motor_housing',.15,-.15,18.2),
        'J4_M3':('J4_internal_motor_housing',.39,.10,54.2),
        'J4_LOW_HEAD_SEAT':('J4_internal_motor_housing',.10,.25,54.2),
        'J5_M3':('J5_internal_ring_barrel',63.61,63.91,4.5),
        'J6_M3':('Wrist_internal_J6_main_case_rear_clearance',2.9,3.0,72.8),
        'J6_NECK':('Wrist_internal_J6_front_cap_wired',.5,.73,72.8),
    }[target]
    comp=occurrence.component
    if comp.name!=config[0] or comp.bRepBodies.count!=1:
        raise ValueError('Wrong resolved W1 correction body')
    if comp.attributes.itemByName('ArmothyW1',target):
        raise ValueError('W1 correction exists; inspect instead of replaying')
    body=comp.bRepBodies.item(0);m=fusion.TemporaryBRepManager.get();trial=m.copy(body)
    if target=='J6_NECK':
        growth=access.cylinder(m,0,72.8,1.2,.5,.73)
        access.boolean(m,growth,access.cylinder(m,0,72.8,1.15,.499,.731),fusion.BooleanTypes.DifferenceBooleanType)
        access.boolean(m,trial,m.copy(growth),fusion.BooleanTypes.UnionBooleanType)
        witnesses=[]
        for other in geometry.scoped_bodies(design,{'entity_tokens':comparison_scope},False):
            native=other.nativeObject or other
            if native==body or not other.isSolid:continue
            test=m.copy(growth)
            access.boolean(m,test,m.copy(other),fusion.BooleanTypes.IntersectionBooleanType)
            if test.isSolid and test.volume*1000>1e-5:
                witnesses.append({'body':geometry.identity(other),'added_overlap_mm3':test.volume*1000})
        if witnesses:raise ValueError('Inward neck reinforcement obstructs hardware: '+str(witnesses))
    elif target=='J4_LOW_HEAD_SEAT':
        if not comp.attributes.itemByName('ArmothyW1','J4_M3'):
            raise ValueError('Requires the inspected deep J4 recess')
        for a in (-1.55,1.55):
            for b in (-1.55,1.55):
                growth=access.cylinder(m,a,54.2+b,.31,.10,.25)
                access.boolean(m,growth,access.cylinder(m,a,54.2+b,.17,.099,.251),fusion.BooleanTypes.DifferenceBooleanType)
                access.boolean(m,trial,growth,fusion.BooleanTypes.UnionBooleanType)
    else:
        start,end,center=config[1:]
        for a in (-1.55,1.55):
            for b in (-1.55,1.55):
                tool=access.cylinder_z(m,a,center+b,.31,min(start,end),max(start,end)) if target=='J5_M3' else access.cylinder(m,a,center+b,.31,min(start,end),max(start,end))
                access.boolean(m,trial,tool,fusion.BooleanTypes.DifferenceBooleanType)
    if not trial.isSolid or trial.lumps.count!=1:
        raise RuntimeError('W1 correction did not retain one connected native solid')
    result={'target':target,'part':comp.name,'dry_run':dry_run,'before_volume_mm3':body.volume*1000,
        'after_volume_mm3':trial.volume*1000,'single_solid':True,'external_envelope_changed':False,
        'head_recess_diameter_mm':6.2 if target!='J6_NECK' else None,
        'minimum_neck_radial_wall_mm':2.5 if target=='J6_NECK' else None,
        'physical_fit_verified':False}
    if dry_run:return result
    if target=='J6_NECK':
        access.annular_join_y(body,[(0,72.8)],1.2,1.15,.5,.73,'W1 internal bearing-neck wall 2.5 mm')
    elif target=='J4_LOW_HEAD_SEAT':
        access.annular_join_y(body,[(a,54.2+b) for a in (-1.55,1.55) for b in (-1.55,1.55)],
            .31,.17,.10,.25,'W1 J4 2.5 mm floor for low M3 button heads')
        comp.attributes.itemByName('ArmothyW1','MotorHeadRecessDepthMm').deleteMe()
        comp.attributes.add('ArmothyW1','MotorHeadRecessDepthMm','1.4')
        comp.attributes.add('ArmothyW1','MotorHeadMaximumHeightMm','1.7')
    elif target in ('J2_M3','J4_M3','J6_M3'):
        access.cut_y_circles(body,[(a,config[3]+b) for a in (-1.55,1.55) for b in (-1.55,1.55)],
            .31,config[1],config[2],'W1 recessed M3 motor heads clear planetary stack')
        comp.attributes.add('ArmothyW1','MotorHeadRecessDepthMm',str(abs(config[2]-config[1])*10))
    else:
        plane_input=comp.constructionPlanes.createInput()
        plane_input.setByOffset(comp.xYConstructionPlane,core.ValueInput.createByReal(config[1]))
        plane=comp.constructionPlanes.add(plane_input);sketch=comp.sketches.add(plane)
        for a in (-1.55,1.55):
            for b in (-1.55,1.55):
                p=sketch.modelToSketchSpace(core.Point3D.create(a,config[3]+b,config[1]))
                sketch.sketchCurves.sketchCircles.addByCenterRadius(p,.31)
        profiles=core.ObjectCollection.create()
        for profile in sketch.profiles:profiles.add(profile)
        cut=comp.features.extrudeFeatures.createInput(profiles,fusion.FeatureOperations.CutFeatureOperation)
        cut.participantBodies=[body]
        cut.setDistanceExtent(False,core.ValueInput.createByReal(config[2]-config[1]))
        comp.features.extrudeFeatures.add(cut).name='W1 internal J5 barrel motor-head pockets'
        sketch.isLightBulbOn=False;plane.isLightBulbOn=False
    comp.attributes.add('ArmothyW1',target,'Native internal clearance correction; physical fit unverified')
    current=comp.bRepBodies.item(0)
    if comp.bRepBodies.count!=1 or current.lumps.count!=1 or abs(current.volume-trial.volume)>1e-6:
        raise RuntimeError('Persisted W1 correction differs from native trial')
    return result


def motor_route(design, motor, housing, target, pulley=None, gear_occurrences=None):
    """Prove a continuous straight route with enclosing per-solid prisms.

    A prism contains every translation of its actual solid along this segment.
    Zero intersection therefore establishes the whole route against the
    specified open housing. An intersecting prism is inconclusive, and is
    followed by actual-body native samples to distinguish a real obstruction.
    Removal is the exact reverse of insertion; no model position is changed.
    """
    import sys
    from pathlib import Path
    folder = str(Path(__file__).parent)
    if folder not in sys.path:
        sys.path.insert(0, folder)
    import geometry
    import assembly_access_native as access
    expected_motor, expected_housing, direction = MOTOR_ROUTES[target]
    shifted_j4=target=='J4' and housing.component.attributes.itemByName('ArmothyW1','MotorFaceOffsetMm')
    if shifted_j4:expected_motor='J4_17HE15_1504S_Motor_Service:1'
    if housing.name != expected_housing or (gear_occurrences is None and motor.name != expected_motor):
        raise ValueError('Wrong resolved W1 motor/housing route')
    m = fusion.TemporaryBRepManager.get()
    if gear_occurrences is not None:
        if target not in ('J2','J3','J4','J5') or not gear_occurrences:
            raise ValueError('Requires one of the four reviewed planetary stacks')
        for occurrence in gear_occurrences:
            if not occurrence.fullPathName.startswith('Segment:1+'+target+'_') or not any(s in occurrence.name for s in ('Sun','Planet','Carrier')):
                raise ValueError('Gear scope includes an unreviewed occurrence')
        direction = {'J2':(0,1,0),'J3':(0,-1,0),'J4':(0,1,0),'J5':(0,0,1)}[target]
        tokens = [o.entityToken for o in gear_occurrences]
    else:
        tokens = [motor.entityToken]
    if pulley is not None:
        if target not in ('J5','J6') or pulley.name != {'J5':'J5_2GT_Pulley_Intact:1','J6':'J6_2GT_Pulley_Intact_Service:1'}[target]:
            raise ValueError('Wrong intact factory pulley')
        tokens.append(pulley.entityToken)
    sources = geometry.scoped_bodies(design, {'entity_tokens':tokens}, False)
    obstacles = geometry.scoped_bodies(design, {'entity_tokens':[housing.entityToken]}, False)
    solids = [b for b in sources if b.isSolid]
    obstacles = [b for b in obstacles if b.isSolid]
    if not solids or len(obstacles) != 1:
        raise ValueError('Motor route needs real solid hardware and one open housing')
    # A 100 mm withdrawal is beyond each reviewed housing's end/open side.
    travel_mm = 100.0
    corridor_proof = None
    if target in ('J4','J5','J6') and gear_occurrences is None:
        # Nested coaxial free regions are monotone in the withdrawal direction:
        # shaft/pilot r<=11.2 up to y33, then motor bay r<=31. Any point that
        # starts within this corridor remains inside it throughout +Y travel.
        if target=='J6':
            corridor = access.cylinder(m,0,72.8,1.12,-10,3.3)
            access.boolean(m,corridor,access.cylinder(m,0,72.8,3.1,3.3,25),fusion.BooleanTypes.UnionBooleanType)
            corridor_dimensions={'axis':'+Y','pilot_radius_mm':11.2,'motor_radius_mm':31,'step_y_mm':33}
        elif target=='J4':
            step=float(shifted_j4.value)/10 if shifted_j4 else 0
            corridor=access.cylinder(m,0,54.2,2.9,-25,step)
            access.boolean(m,corridor,access.cylinder(m,0,54.2,1.12,step,15),fusion.BooleanTypes.UnionBooleanType)
            corridor_dimensions={'axis':'-Y','pilot_radius_mm':11.2,'motor_radius_mm':29,'step_y_mm':step*10}
        else:
            # The negative-X half of either centered cylindrical opening is
            # monotone toward the removed +X cover. Beyond x=-0.1 the entire
            # positive side is open, including the pilot bulkhead.
            corridor=access.cylinder_z(m,0,4.5,3.12,59.8,63.2)
            access.boolean(m,corridor,access.cylinder_z(m,0,4.5,1.12,63.2,80),fusion.BooleanTypes.UnionBooleanType)
            access.boolean(m,corridor,access.box(m,(-.01,-10,59.8),(20,20,80)),fusion.BooleanTypes.UnionBooleanType)
            corridor_dimensions={'axis':'+X','pilot_radius_mm':11.2,'motor_radius_mm':31.2,'step_z_mm':632,'open_halfspace_x_min_mm':-.1}
        housing_test = m.copy(corridor)
        access.boolean(m,housing_test,m.copy(obstacles[0]),fusion.BooleanTypes.IntersectionBooleanType)
        occupied = housing_test.volume*1000 if housing_test.isSolid else 0
        outside = []
        for body in solids:
            test = m.copy(body)
            access.boolean(m,test,m.copy(corridor),fusion.BooleanTypes.DifferenceBooleanType)
            outside.append(test.volume*1000 if test.isSolid else 0)
        corridor_proof = {'kind':'native monotone free-space corridor',**corridor_dimensions,
            'housing_intersection_mm3':occupied,'motor_outside_mm3':outside,
            'continuous_clear':occupied<=1e-5 and all(v<=1e-5 for v in outside)}
    rows = []
    for body in solids:
        bb = body.boundingBox
        lo, hi = list(bb.minPoint.asArray()), list(bb.maxPoint.asArray())
        shift = [x*travel_mm/10 for x in direction]
        end_lo, end_hi = [x+s for x,s in zip(lo,shift)], [x+s for x,s in zip(hi,shift)]
        sweep_lo = [min(a,b) for a,b in zip(lo,end_lo)]
        sweep_hi = [max(a,b) for a,b in zip(hi,end_hi)]
        envelope = access.box(m,sweep_lo,sweep_hi)
        overlap = m.copy(envelope)
        access.boolean(m,overlap,m.copy(obstacles[0]),fusion.BooleanTypes.IntersectionBooleanType)
        envelope_volume = overlap.volume*1000 if overlap.isSolid else 0
        actual_findings = []
        segmented = None
        if envelope_volume > 1e-5:
            for step in range(21):
                distance = travel_mm*step/20
                test = m.copy(body)
                transform = core.Matrix3D.create()
                transform.translation = core.Vector3D.create(*[x*distance/10 for x in direction])
                if not m.transform(test,transform):
                    raise RuntimeError('Temporary route placement failed')
                access.boolean(m,test,m.copy(obstacles[0]),fusion.BooleanTypes.IntersectionBooleanType)
                if test.isSolid and test.volume*1000 > 1e-5:
                    actual_findings.append({'withdrawal_mm':distance,'volume_mm3':test.volume*1000})
            if not actual_findings and not gear_occurrences and target!='J6':
                segmented=segmented_route(body,obstacles[0],direction,m,access)
        rows.append({'body':geometry.identity(body),'envelope_intersection_mm3':envelope_volume,
            'continuous_envelope_clear':envelope_volume<=1e-5 or bool(segmented and segmented['continuous_clear']),
            'segmented_certificate':segmented,'actual_sample_findings':actual_findings,
            'actual_sample_spacing_mm':5 if envelope_volume>1e-5 else None})
    return {'target':target,'motor':motor.fullPathName,'open_housing':housing.fullPathName,
        'gear_occurrences':[o.fullPathName for o in gear_occurrences] if gear_occurrences else [],
        'intact_pulley':pulley.fullPathName if pulley else None,
        'withdrawal_direction_world':list(direction),'withdrawal_mm':travel_mm,
        'solid_count':len(solids),'rows':rows,'read_only':True,
        'continuous_route_proven':all(x['continuous_envelope_clear'] for x in rows) or bool(corridor_proof and corridor_proof['continuous_clear']),
        'corridor_proof':corridor_proof,
        'actual_obstruction_observed':any(x['actual_sample_findings'] for x in rows),
        'scope':'Motor solids versus named open housing only; covers, gears and downstream parts removed per assembly order. Connectors/non-solid entities excluded and must be listed separately. The intact pulley is a separate occurrence and needs its own route witness.'}


def wall_pairs(design, occurrence, offset, limit):
    """Enumerate near, nonadjacent face pairs and exact native minima.

    A short minimum is evidence of a material ligament only if interior
    containment probes lie in this body. Adjacent faces meet at zero distance
    and are explicitly excluded, not called zero-thickness walls. This finite
    face-pair audit is not a certified global medial-axis thickness algorithm.
    """
    comp = occurrence.component
    if comp.name not in WRIST_PARTS or comp.bRepBodies.count != 1:
        raise ValueError('W1 requires one of the five current single-body wrist parts')
    if offset < 0 or not 1 <= limit <= 200:
        raise ValueError('Invalid bounded wall-audit page')
    body = comp.bRepBodies.item(0)
    if not body.isSolid or body.lumps.count != 1:
        raise ValueError('W1 requires a connected native solid')
    faces = [body.faces.item(i) for i in range(body.faces.count)]
    bounds = [f.boundingBox for f in faces]
    edge_ids = [{e.tempId for e in f.edges} for f in faces]
    candidates = []
    adjacent = distant = 0
    for i, a in enumerate(faces):
        for j in range(i + 1, len(faces)):
            if edge_ids[i] & edge_ids[j]:
                adjacent += 1
                continue
            aa, bb = bounds[i], bounds[j]
            gap = math.sqrt(sum(max(0, aa.minPoint.asArray()[k]-bb.maxPoint.asArray()[k],
                bb.minPoint.asArray()[k]-aa.maxPoint.asArray()[k])**2 for k in range(3)))
            if gap > 1.0:  # conservative rejection beyond a 10 mm audit window
                distant += 1
                continue
            candidates.append((i, j))
    rows = []
    manager = core.Application.get().measureManager
    inverse = occurrence.transform2.copy()
    if not inverse.invert():
        raise RuntimeError('Occurrence placement is not invertible')
    for i, j in candidates[offset:offset+limit]:
        a, b = faces[i], faces[j]
        # MeasureManager requires placed assembly-context faces for component
        # definitions in this Fusion build; containment remains component-local.
        result = manager.measureMinimumDistance(a.createForAssemblyContext(occurrence),
            b.createForAssemblyContext(occurrence))
        if not result:
            raise RuntimeError('Native face distance failed')
        distance = result.value * 10
        p, q = result.positionOne.copy(), result.positionTwo.copy()
        p.transformBy(inverse)
        q.transformBy(inverse)
        probes = []
        if distance > .0001:
            for t in (.1, .25, .5, .75, .9):
                point = core.Point3D.create(*[(1-t)*x+t*y for x,y in zip(p.asArray(),q.asArray())])
                probes.append(int(body.pointContainment(point)))
        def on_face(face, point):
            ok, param = face.evaluator.getParameterAtPoint(point)
            if not ok or not face.evaluator.isParameterOnFace(param):
                return False
            ok, projected = face.evaluator.getPointAtParameter(param)
            return bool(ok and projected.distanceTo(point)<1e-5)
        # Some analytic minimum-distance witnesses lie on extensions outside
        # trimmed faces. Retain those raw values, but never label them walls.
        ordered = on_face(a,p) and on_face(b,q)
        reversed_order = on_face(a,q) and on_face(b,p)
        valid_witnesses = ordered or reversed_order
        material = valid_witnesses and bool(probes) and all(x == int(fusion.PointContainment.PointInsidePointContainment) for x in probes)
        rows.append({'face_indices':[i,j], 'face_tokens':[a.entityToken,b.entityToken],
            'face_types':[a.geometry.objectType,b.geometry.objectType],
            'distance_mm':distance, 'witness_one_local_mm':[v*10 for v in p.asArray()],
            'witness_two_local_mm':[v*10 for v in q.asArray()],
            'interior_probe_states':probes, 'material_between_witnesses':material,
            'witnesses_on_trimmed_faces':valid_witnesses,
            'below_2_5_mm':distance < 2.5-1e-6 and distance > .0001 and material})
    return {'part':comp.name,'occurrence':occurrence.fullPathName,'body_revision':body.revisionId,
        'body_token':body.entityToken,'occurrence_token':occurrence.entityToken,
        'transform_cm':list(occurrence.transform2.asArray()),'face_count':len(faces),
        'total_face_pairs':len(faces)*(len(faces)-1)//2,'adjacent_pairs_excluded':adjacent,
        'pairs_beyond_10_mm_excluded':distant,'candidate_count':len(candidates),
        'offset':offset,'next_offset':offset+limit if offset+limit<len(candidates) else None,
        'rows':rows,'read_only':True,'units':'mm; witness coordinates component-local',
        'limitations':'Exact native face-pair minima with five interior probes. Adjacent/tangent edge transitions and same-face geometry need separate section/analytic region coverage; this is not a global thickness certificate.'}
