"""Native compact J5 steel-journal service cartridge. Dimensions are cm."""
import math
import adsk.core as core
import adsk.fusion as fusion
import assembly_access_native as access
import fold_clearance_native as fold

PART_KEYS=('carrier','cap','base','disk','case')
PART_NAMES=('J5_Output_Carrier:1','J5_internal_bearing_cap:1',
 'Wrist_internal_J5_service_base_rear_clearance:1','J5_96Slot_Encoder_Disk_Internal_Service:1',
 'Wrist_internal_J6_main_case_rear_clearance:1')

def stocks(parts,pockets=()):
    if tuple(o.name for o in parts)!=PART_NAMES:raise ValueError('Unexpected J5 cartridge parts')
    m=fusion.TemporaryBRepManager.get()
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    bodies=[]
    for o in parts:
        b=m.copy(o.bRepBodies.item(0));m.transform(b,turn);bodies.append(b)
    carrier,cap,base,disk,case=bodies
    U=fusion.BooleanTypes.UnionBooleanType;D=fusion.BooleanTypes.DifferenceBooleanType
    def cyl(r,z0,z1):return access.cylinder_z(m,0,4.5,r,z0,z1)
    def op(b,t,k):return access.boolean(m,b,t,k)
    # Carrier cup receives the bolt head from below; floor and inner-race boss
    # are compressed between the steel head and bearing stack.
    op(carrier,cyl(1.15,65.40,65.92),U)
    op(carrier,cyl(.71,65.919,66.17),U)
    op(carrier,cyl(.90,65.239,65.67),D)
    op(carrier,cyl(.41,65.669,66.201),D)
    # Short backed lands contact only the bearing inner races. The generous
    # under-head fillet relief retains 2.5mm radial backing in the boss.
    op(carrier,cyl(.59,66.169,66.20),U)
    op(carrier,cyl(.41,66.168,66.201),D)
    op(carrier,cyl(.46,65.669,65.72),D)
    # Both outer races now belong to the stationary support. The lower lip
    # has a 2.5mm axial section and 2.575mm radial retaining annulus.
    op(cap,cyl(1.36,65.55,67.85),U)
    op(cap,cyl(1.18,65.549,65.95),D)
    op(cap,cyl(.85,65.949,66.201),D)
    op(cap,cyl(1.1075,66.20,67.60),D)
    op(cap,cyl(.85,67.599,67.851),D)
    op(cap,cyl(1.55,67.60,68.28),U)
    op(cap,cyl(.85,67.599,67.85),D)
    op(cap,cyl(1.30,67.85,68.281),D)
    # Eliminate the original 1.6mm seat floor and 2.25mm printed journal wall.
    op(base,cyl(2.65,65.0,68.281),D)
    op(base,cyl(.56,67.85,68.392),D)
    op(base,cyl(.66,67.63,67.881),U)
    op(base,cyl(.59,67.60,67.631),U)
    op(base,cyl(1.27,67.88,68.13),U)
    well=cyl(1.27,68.129,68.56);op(well,cyl(1.02,68.128,68.561),D);op(base,well,U)
    for angle in (60,240,300):
        t=math.radians(angle)
        # Radial load webs are 2.5mm thick; vertical supports begin outside
        # the stationary bearing neck, with 0.3mm radial clearance.
        web=access.box(m,(1.25,-.125,68.31),(2.95,.125,68.56))
        leg=access.box(m,(2.65,-.125,66.99),(2.95,.125,68.56))
        rot=core.Matrix3D.create();rot.setToRotation(t,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
        for b in (web,leg):
            m.transform(b,rot)
            tr=core.Matrix3D.create();tr.translation=core.Vector3D.create(0,4.5,0);m.transform(b,tr)
            op(base,b,U)
    op(base,cyl(.41,67.59,68.131),D)
    # Fixed code disk; the moving readers are mechanically supported by
    # the rotating service housing. The four-millimeter code structure allows
    # three-wall keyed encoder joints without moving the clamp-nut seat.
    code=cyl(2.45,67.88,68.28);op(code,cyl(1.30,67.879,68.281),D)
    for index in range(96):
        slot=access.box(m,(2.08,-.025,67.879),(2.32,.025,68.281))
        rot=core.Matrix3D.create();rot.setToRotation(2*math.pi*index/96,
            core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
        m.transform(slot,rot)
        tr=core.Matrix3D.create();tr.translation=core.Vector3D.create(0,4.5,0);m.transform(slot,tr)
        op(code,slot,D)
    extras=[]
    op(cap,code,U)
    # Same exterior axis datums. Extra uniform cylindrical wall accommodates
    # the removable reader-cartridge insertion corridors.
    for stock,z0,z1 in ((base,66.32,68.39),(case,68.41,70.11)):
        sleeve=cyl(5.0,z0,z1);op(sleeve,cyl(4.299,z0-.001,z1+.001),D)
        op(sleeve,access.box(m,(-8,8.6,60),(8,15,82)),D)
        if stock==base:op(sleeve,access.box(m,(-8,-8,60),(8,-.3,82)),D)
        if stock==case:op(sleeve,access.box(m,(-8,-8,60),(8,.76,82)),D)
        op(stock,sleeve,U)
    for index,(lo,hi) in enumerate(pockets):
        tool=access.box(m,lo,hi)
        if index==2:op(tool,cyl(4.75,60,80),fusion.BooleanTypes.IntersectionBooleanType)
        for stock in (base,case):op(stock,m.copy(tool),D)
    op(case,cyl(1.09,68.389,69.101),D)
    # Fixed home striker lies in the optical gap, below the rotating webs.
    cam=access.box(m,(1.40,-.15,67.60),(2.515,.15,67.85))
    post=access.box(m,(1.39,-.15,67.849),(1.64,.15,68.28))
    cam_turn=core.Matrix3D.create();cam_turn.setToRotation(math.radians(160.7),
        core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    for tool in (cam,post):
        m.transform(tool,cam_turn)
        cam_shift=core.Matrix3D.create();cam_shift.translation=core.Vector3D.create(0,4.5,0);m.transform(tool,cam_shift)
        op(cap,tool,U)
    # Four former stationary tie bores become bottom-up case-bolt channels.
    # The cartridge ties move twenty degrees around the same internal circle.
    for angle in (45,135,225,315):
        t=math.radians(angle);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
        op(cap,access.cylinder_z(m,x,y,.38,59.49,66.31),D)
        seat=access.cylinder_z(m,x,y,.41,66.73,66.781)
        op(seat,access.cylinder_z(m,x,y,.22,66.729,66.782),D);op(base,seat,U)
        op(base,access.cylinder_z(m,x,y,.40,66.319,66.73),D)
        op(base,access.cylinder_z(m,x,y,.22,66.729,68.391),D)
        op(case,access.cylinder_z(m,x,y,.55,69.239,69.51),U)
        op(case,access.cylinder_z(m,x,y,.28,68.409,69.26),D)
    for angle in (25,155,205,335):
        t=math.radians(angle);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
        op(cap,access.cylinder_z(m,x,y,.22,63.58,66.31),D)
        op(cap,access.cylinder_z(m,x,y,.40,65.85,66.31),D)
    cap_left=m.copy(cap)
    op(cap,access.box(m,(.01,-10,60),(10,15,75)),fusion.BooleanTypes.IntersectionBooleanType)
    op(cap_left,access.box(m,(-10,-10,60),(-.01,15,75)),fusion.BooleanTypes.IntersectionBooleanType)
    for dy in (-3.45,3.45):
        peg=access.cylinder_x(m,4.5+dy,65.925,.10,-.30,.02)
        op(cap,peg,U)
        op(cap_left,access.cylinder_x(m,4.5+dy,65.925,.11,-.31,-.009),D)
    bodies=[carrier,cap,base,case,cap_left]
    for key,b in zip(('carrier','cap_right','base_with_disk','case','cap_left'),bodies):
        if not b.isSolid or b.lumps.count!=1:raise RuntimeError('J5 stock not connected: %s lumps=%s'%(key,b.lumps.count))
        m.transform(b,turn)
    for name,extra in extras:
        if not extra.isSolid or extra.lumps.count!=1:raise RuntimeError(name+' is disconnected')
        m.transform(extra,turn)
    return bodies,extras,dict(head_height_mm=4,bolt_underhead_z_mm=656.7,bolt_tip_z_mm=688.7,
        lower_bearing_z_mm=662,upper_bearing_z_mm=669,bearing_stack_top_mm=676,
        carrier_floor_mm=2.5,carrier_boss_radial_wall_mm=2.5,cap_lip_axial_mm=2.5,
        cap_lip_radial_mm=2.575,base_post_radial_wall_mm=2.5,web_thickness_mm=2.5,encoder_lift_mm=.3,
        encoder_active_radial_window_mm=[20.8,23.2],socket_well_diameter_mm=20.4,
        nut_seat_z_mm=681.3,nut_envelope_height_mm=6.5,thread_protrusion_mm=.9,
        outside_envelope_changed=True,outside_cylinder_diameter_mm=100,physical_preload_and_fit_verified=False)

ACCESS_NAMES=('J5_internal_motor_housing:1','J5_internal_motor_side_cover:1',
 'J5_internal_ring_barrel:1','J5_GT2_Slip_18T_Sun:1')

def access_stocks(parts):
    if tuple(o.name for o in parts)!=ACCESS_NAMES:raise ValueError('Unexpected J5 access parts')
    m=fusion.TemporaryBRepManager.get();D=fusion.BooleanTypes.DifferenceBooleanType;U=fusion.BooleanTypes.UnionBooleanType
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    bodies=[]
    for source in parts:
        b=m.copy(source.bRepBodies.item(0));m.transform(b,turn)
        if 'Sun' in source.name:
            access.boolean(m,b,access.cylinder_z(m,0,4.5,.40,60,66),D)
        else:
            for angle in (45,135,225,315):
                t=math.radians(angle);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
                access.boolean(m,b,access.cylinder_z(m,x,y,.38,59.49,66.31),D)
            barrel='ring_barrel' in source.name
            # The bearing cap is preassembled to the barrel, independently of
            # the motor housing. Both interfaces have backed axial seats.
            if barrel:
                for angle in (25,155,205,335):
                    t=math.radians(angle);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
                    access.boolean(m,b,access.cylinder_z(m,x,y,.55,65.529,65.55),U)
                    access.boolean(m,b,access.cylinder_z(m,x,y,.28,64.73,65.551),D)
            for angle in (20,160,200,340):
                t=math.radians(angle);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
                if barrel:
                    access.boolean(m,b,access.cylinder_z(m,x,y,.28,63.609,64.48),D)
                else:
                    # Opposite halves own two seats each; clipping prevents
                    # adding a detached pad to the other clamshell half.
                    pad=access.cylinder_z(m,x,y,.55,63.589,63.61)
                    if (source.name=='J5_internal_motor_side_cover:1' and x>0) or (source.name=='J5_internal_motor_housing:1' and x<0):
                        access.boolean(m,b,pad,U)
                    access.boolean(m,b,access.cylinder_z(m,x,y,.22,63.249,63.611),D)
                    access.boolean(m,b,access.cylinder_z(m,x,y,.38,59.499,63.25),D)
                    slot=access.box(m,(3.30,-.40,59.8),(4.31,.40,62.05))
                    r=core.Matrix3D.create();r.setToRotation(t,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0));m.transform(slot,r)
                    r=core.Matrix3D.create();r.translation=core.Vector3D.create(0,4.5,0);m.transform(slot,r)
                    access.boolean(m,b,slot,D)
            access.boolean(m,b,access.cylinder_z(m,3.6,4.5,.32,63.2,65.661),D)
        if not b.isSolid or b.lumps.count!=1:raise RuntimeError(source.name+' access edit disconnected')
        m.transform(b,turn);bodies.append(b)
    return bodies

REFERENCE_NAMES=('J5_608ZZ_Inner:1','J5_608ZZ_Outer:1',
 'J5_H2010_Internal_A_Service:1','J5_H2010_Internal_B_Service:1',
 'J5_Ender3_Home_Switch_Internal_Service:1')

def reference_stocks(design,args,radial_shift=.38,vertical_shift=.03):
    import geometry
    m=fusion.TemporaryBRepManager.get()
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    result=[];pockets=[]
    for token_,name in zip(args['reference_occurrence_tokens'],REFERENCE_NAMES):
        source=geometry.resolve(design,{'entity_token':token_})
        if source.name!=name:raise ValueError('Unexpected steel-journal hardware reference')
        placed=[]
        for body in source.bRepBodies:
            copy=m.copy(body);m.transform(copy,turn);placed.append((body,copy))
        if '608' in name:
            shift=(.6 if 'Inner' in name else .4)
            change=core.Matrix3D.create();change.translation=core.Vector3D.create(0,0,shift)
            for original,copy in placed:m.transform(copy,change)
        elif 'Home_Switch' in name:
            bb=placed[0][1].boundingBox
            z=(bb.minPoint.z+bb.maxPoint.z)/2
            change=core.Matrix3D.create();change.setToRotation(math.pi,
                core.Vector3D.create(1,0,0),core.Point3D.create(0,4.5,z))
            for original,copy in placed:m.transform(copy,change)
            lift_home=core.Matrix3D.create();lift_home.translation=core.Vector3D.create(0,0,.63)
            for original,copy in placed:m.transform(copy,lift_home)
            home_clock=core.Matrix3D.create();home_clock.setToRotation(math.radians(-42),core.Vector3D.create(0,0,1),core.Point3D.create(-2.1,4.5,68.721))
            home_shift=core.Matrix3D.create();home_shift.translation=core.Vector3D.create(-1.405,0,0)
            for original,copy in placed:m.transform(copy,home_clock);m.transform(copy,home_shift)
            escape=core.Matrix3D.create();escape.translation=core.Vector3D.create(-.72*math.cos(math.radians(42)),.72*math.sin(math.radians(42)),0)
            moved=[m.copy(copy) for original,copy in placed]
            for copy in moved:m.transform(copy,escape)
            bounds=[copy.boundingBox for original,copy in placed]+[copy.boundingBox for copy in moved]
            pockets.append(([min(getattr(bb.minPoint,a) for bb in bounds)-.03 for a in ('x','y','z')],
                            [max(getattr(bb.maxPoint,a) for bb in bounds)+.03 for a in ('x','y','z')]))
        else:
            # Preserve the source clocking; radial displacement aligns the fork
            # windows with the fixed code band.
            change=core.Matrix3D.create();change.setToRotation(0,
                core.Vector3D.create(0,0,1),core.Point3D.create(0,4.5,0))
            for original,copy in placed:m.transform(copy,change)
            gate=next(copy for original,copy in placed if original.name=='Body72')
            bb=gate.boundingBox;x=(bb.minPoint.x+bb.maxPoint.x)/2;y=(bb.minPoint.y+bb.maxPoint.y)/2-4.5
            length=math.hypot(x,y)
            shift=core.Matrix3D.create();shift.translation=core.Vector3D.create(radial_shift*x/length,radial_shift*y/length,vertical_shift)
            for original,copy in placed:m.transform(copy,shift)
            bounds=[copy.boundingBox for original,copy in placed]
            lo=[min(getattr(bb.minPoint,axis) for bb in bounds)-.03 for axis in ('x','y','z')]
            hi=[max(getattr(bb.maxPoint,axis) for bb in bounds)+.03 for axis in ('x','y','z')]
            pockets.append((lo,hi))
        for original,copy in placed:m.transform(copy,turn)
        result.append((source,placed))
    return result,pockets

def reader_mount_stocks(refs,base,case):
    """Actual PCB cylinder axes define two removable internally bolted mounts."""
    m=fusion.TemporaryBRepManager.get();U=fusion.BooleanTypes.UnionBooleanType;D=fusion.BooleanTypes.DifferenceBooleanType
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    m.transform(base,turn);m.transform(case,turn);mounts=[];records=[]
    for source,placed in refs[2:4]:
        board=m.copy(next(b for old,b in placed if old.name=='Body71'));m.transform(board,turn)
        cylinders=[core.Cylinder.cast(f.geometry) for f in board.faces]
        holes=[c for c in cylinders if c and abs(c.radius-.155)<.0001 and abs(c.axis.z)<.01]
        if not holes:raise RuntimeError('Actual PCB mounting holes missing')
        n=holes[0].axis.copy();n.normalize();center=core.Point3D.create(*[(a+b)/2 for a,b in zip(board.boundingBox.minPoint.asArray(),board.boundingBox.maxPoint.asArray())])
        if n.x*center.x+n.y*(center.y-4.5)<0:n.scaleBy(-1)
        v=core.Vector3D.create(-n.y,n.x,0)
        def uv(p):return (p.x*n.x+(p.y-4.5)*n.y,p.x*v.x+(p.y-4.5)*v.y,p.z)
        vertices=[uv(x.geometry) for x in board.vertices]
        outer=max(x[0] for x in vertices);axes=sorted(set((round(uv(c.origin)[1],7),round(c.origin.z,7)) for c in holes))
        if len(axes)!=2:raise RuntimeError('Expected two PCB mounting axes')
        hv=sum(x[0] for x in axes)/2;bottom=min(x[1] for x in axes);top=max(x[1] for x in axes)
        angle=math.atan2(n.y,n.x)
        def place(b):
            r=core.Matrix3D.create();r.setToRotation(angle,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0));m.transform(b,r)
            r=core.Matrix3D.create();r.translation=core.Vector3D.create(0,4.5,0);m.transform(b,r);return b
        # One common vertical M4 foot bolt retains both registered keepers.
        # The untouched PCB and rear keeper are indexed by two printed pins.
        vc=hv+.714;fv=(3.712 if n.y>.9 else 2.77);uc=(1.856 if n.y>.9 else 3.1)
        plate=access.box(m,(outer+.01,vc-.25,bottom-.55),(outer+.26,vc+.25,top+.55))
        front=access.box(m,(outer-.41,vc-.25,bottom-.55),(outer-.16,vc+.25,top+.55))
        for vv,zz in axes:
            access.boolean(m,plate,access.cylinder_x(m,vv,zz,.40,outer+.01,outer+.26),U)
            access.boolean(m,front,access.cylinder_x(m,vv,zz,.39,outer-.41,outer-.16),U)
            for target,x0,x1 in ((plate,outer+.01,outer+.26),(front,outer-.41,outer-.16)):
                access.boolean(m,target,access.box(m,(x0,vv,zz-.125),(x1,vc,zz+.125)),U)
            access.boolean(m,front,access.cylinder_x(m,vv,zz,.14,outer-.161,outer+.23),U)
            access.boolean(m,plate,access.cylinder_x(m,vv,zz,.15,outer+.009,outer+.261),D)
        # The two feet share one M4x12 into the confirmed 8mm insert.
        rear_foot=access.cylinder_z(m,uc,fv,.55,67.66,67.91)
        front_foot=access.cylinder_z(m,uc,fv,.55,67.91,68.16)
        for solid,foot,z0,z1 in ((plate,rear_foot,67.66,67.91),(front,front_foot,67.91,68.16)):
            access.boolean(m,solid,foot,U)
            x0=outer+.01 if solid==plate else outer-.41
            x1=outer+.26 if solid==plate else outer-.16
            elbow=(2.0 if n.y>.9 else fv)
            bridge=access.box(m,(x0,vc-.10,z0),(x1,elbow+.25,z1));access.boolean(m,solid,bridge,U)
            cross=access.box(m,(min(uc,x0),elbow-.25,z0),(max(uc,x1),elbow+.25,z1));access.boolean(m,solid,cross,U)
            if n.y>.9:
                stem=access.box(m,(uc-.125,elbow,z0),(uc+.125,fv,z1));access.boolean(m,solid,stem,U)
            access.boolean(m,solid,access.cylinder_z(m,uc,fv,.22,z0-.001,z1+.001),D)
        # Backed tangential lobes provide positive foot yaw registration.
        radius=math.hypot(uc,fv);tu=-fv/radius;tv=uc/radius
        for sign in (-1,1):
            ku=uc+sign*.57*tu;kv=fv+sign*.57*tv
            for target,z0,z1 in ((plate,67.66,67.91),(front,67.91,68.16)):
                access.boolean(m,target,access.cylinder_z(m,ku,kv,.345,z0,z1),U)
            access.boolean(m,plate,access.cylinder_z(m,ku,kv,.08,67.909,68.03),U)
            access.boolean(m,front,access.cylinder_z(m,ku,kv,.095,67.909,68.161),D)
        # Explicit pockets for removable supports; leave the base boss seat
        # intact, and permit only the intended mating faces to touch.
        for solid in (plate,front):
            for z0,z1 in ((60,67.66),(67.66,68.16),(68.16,75)):
                piece=m.copy(solid)
                access.boolean(m,piece,access.box(m,(-10,-10,z0),(10,10,z1)),fusion.BooleanTypes.IntersectionBooleanType)
                if piece.volume<1e-9:continue
                bb=piece.boundingBox
                lo=[x-.02 for x in bb.minPoint.asArray()];hi=[x+.02 for x in bb.maxPoint.asArray()]
                pocket=place(access.box(m,lo,hi))
                access.boolean(m,pocket,access.cylinder_z(m,0,4.5,4.75,60,75),fusion.BooleanTypes.IntersectionBooleanType)
                access.boolean(m,pocket,access.box(m,(-10,8.35,60),(10,15,80)),D)
                for target in (base,case):access.boolean(m,target,m.copy(pocket),D)
        boss=place(access.cylinder_z(m,uc,fv,.55,66.59,67.66));access.boolean(m,base,boss,U)
        bore=place(access.cylinder_z(m,uc,fv,.28,66.86,67.661));access.boolean(m,base,bore,D)
        head_space=place(access.cylinder_z(m,uc,fv,.37,68.159,68.581))
        for target in (base,case):access.boolean(m,target,m.copy(head_space),D)
        for suffix,solid in (('_Rear_Support',plate),('_Front_Keeper',front)):
            solid=place(solid)
            if solid.lumps.count!=1:raise RuntimeError('Reader mount disconnected: '+suffix)
            m.transform(solid,turn);mounts.append((source.name.replace(':1','')+suffix,solid))
        records.append({'source':source.name,'pcb_normal_xy':[n.x,n.y],'pcb_hole_vz_cm':axes,'m4_underhead_mm':681.6,'m4_length_mm':12,'insert_entry_mm':676.6,'insert_length_mm':8,'m3_hardware_required':False,'normal_clamp_bolts_required':False,'foot_registration_key_diameter_mm':1.6,'foot_registration_key_engagement_mm':1.2,'pcb_pin_rear_engagement_mm':2.2})
    m.transform(base,turn);m.transform(case,turn)
    return mounts,records

def home_support_stocks(base,case):
    """Two native-source PCB lands and a case-captured upper back stop."""
    m=fusion.TemporaryBRepManager.get();U=fusion.BooleanTypes.UnionBooleanType;D=fusion.BooleanTypes.DifferenceBooleanType
    turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    for stock in (base,case):m.transform(stock,turn)
    clock=core.Matrix3D.create();clock.setToRotation(math.radians(-42),core.Vector3D.create(0,0,1),core.Point3D.create(-2.1,4.5,68.721))
    shift=core.Matrix3D.create();shift.translation=core.Vector3D.create(-1.405,0,0)
    def placed(b):m.transform(b,clock);m.transform(b,shift);return b
    post=access.box(m,(-2.09,2.92,67.40),(-1.84,3.17,69.601))
    for z0,z1,zz in ((67.761,68.101,67.931),(69.261,69.601,69.431)):
        access.boolean(m,post,access.box(m,(-2.24,3.12,z0),(-1.84,3.87,z1)),U)
        access.boolean(m,post,access.cylinder_x(m,3.7,zz,.14,-2.36,-2.239),U)
    post=placed(post)
    for lo,hi in (((-2.26,3.10,66.7),(-1.82,3.89,68.121)),
                  ((-2.26,3.10,66.7),(-1.82,3.89,69.621)),
                  ((-2.11,2.90,66.7),(-1.82,3.19,69.621))):
        access.boolean(m,case,placed(access.box(m,lo,hi)),D)
    access.boolean(m,base,post,U)
    stop=access.box(m,(-2.71,3.53,69.261),(-2.46,3.87,69.961))
    bridge=access.box(m,(-2.71,2.92,69.711),(-1.84,3.87,69.961))
    access.boolean(m,stop,bridge,U)
    access.boolean(m,case,placed(stop),U)
    for name,stock in (('base',base),('case',case)):
        if stock.lumps.count!=1:raise RuntimeError('Home support disconnected '+name)
        m.transform(stock,turn)
    return {'pcb_locator_pin_diameter_mm':2.8,'pcb_locator_pin_length_mm':1.2,
        'main_bridge_section_mm':[2.5,2.5],'case_removal_frees_pcb_outward_mm':7.2,
        'physical_fit_verified':False}


def install_reference(design,hardware,fixed,source,placed):
    if hardware.name!='Hardware:1' or fixed.name not in ('J4_Rotating_and_J5_54T_Drum:1','J5_Rotating_and_J6_Drum:1'):
        raise ValueError('Unexpected J5 reference attachment')
    m=fusion.TemporaryBRepManager.get()
    child=hardware.component.occurrences.addNewComponent(core.Matrix3D.create())
    logical={'J5_H2010_Internal_A_Service:1':'B','J5_H2010_Internal_B_Service:1':'A'}.get(source.name)
    child.component.name=('J5_H2010_Logical_'+logical+'_Moving_Reader') if logical else source.component.name+'_M8_Cartridge'
    if logical:
        child.component.attributes.add('ArmothySensing','J5LogicalChannel',logical)
        child.component.attributes.add('ArmothySensing','PhysicalSource',source.name)

    feature=child.component.features.baseFeatures.add();feature.name='Relocated original native hardware'
    feature.startEdit()
    try:
        for original,body in placed:
            added=child.component.bRepBodies.add(body,feature);added.name=original.name;added.appearance=original.appearance
    finally:feature.finishEdit()
    proxy=child.createForAssemblyContext(hardware)
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    joint=design.rootComponent.asBuiltJoints.createInput(proxy,fixed,None);joint.setAsRigidJointMotion()
    design.rootComponent.asBuiltJoints.add(joint).name=child.component.name+' rigid attachment'
    source.isLightBulbOn=False
    return proxy

def add_hardware_envelopes(design,hardware,moving,refs,fixed):
    if moving.name!='J5_Rotating_and_J6_Drum:1':raise ValueError('Steel journal must follow J5 output')
    m=fusion.TemporaryBRepManager.get();U=fusion.BooleanTypes.UnionBooleanType;D=fusion.BooleanTypes.DifferenceBooleanType
    def cyl(r,z0,z1):return access.cylinder_z(m,0,-4.5,r,z0,z1)
    bolt=cyl(.85,65.27,65.67)
    access.boolean(m,bolt,cyl(.40,65.669,68.87),U)
    fillet=m.createCylinderOrCone(core.Point3D.create(0,-4.5,65.67),.46,
        core.Point3D.create(0,-4.5,65.72),.40)
    access.boolean(m,bolt,fillet,U)
    nut=cyl(1.35/math.sqrt(3),68.13,68.78)
    access.boolean(m,nut,cyl(.41,68.129,68.781),D)
    envelopes=[('J5_M8x32_Button_Head_Envelope',bolt),('J5_M8_Nut_Envelope',nut)]
    import j5_service_routes_native as routes
    for source,placed in refs[2:4]:
        n,local,world=routes.reader_frame(placed)
        uc,fv=(1.856,3.712) if n.y>.9 else (3.1,2.77)
        screw=access.cylinder_z(m,uc,fv,.35,68.16,68.56)
        access.boolean(m,screw,access.cylinder_z(m,uc,fv,.20,66.96,68.161),U)
        m.transform(screw,world);m.transform(screw,routes.turn_matrix())
        envelopes.append((source.name.replace(':1','')+'_M4x12_Retainer_Envelope',screw))
    def screw(x,y,z_under,length,upward):
        if upward:
            b=access.cylinder_z(m,x,y,.35,z_under-.4,z_under)
            access.boolean(m,b,access.cylinder_z(m,x,y,.2,z_under-.001,z_under+length),U)
        else:
            b=access.cylinder_z(m,x,y,.35,z_under,z_under+.4)
            access.boolean(m,b,access.cylinder_z(m,x,y,.2,z_under-length,z_under+.001),U)
        m.transform(b,routes.turn_matrix());return b
    for index,a in enumerate((25,155,205,335),1):
        t=math.radians(a);envelopes.append(('J5_Stationary_Cap_M4x10_'+str(index),screw(3.65*math.cos(t),4.5+3.65*math.sin(t),65.85,1.0,False)))
    for index,a in enumerate((20,160,200,340),1):
        t=math.radians(a);envelopes.append(('J5_Stationary_Motor_Barrel_M4x12_'+str(index),screw(3.65*math.cos(t),4.5+3.65*math.sin(t),63.25,1.2,True)))
    for index,a in enumerate((45,135,225,315),1):
        t=math.radians(a);envelopes.append(('J5_Upper_Case_M4x25_'+str(index),screw(3.65*math.cos(t),4.5+3.65*math.sin(t),66.73,2.5,True)))
    rows=[]
    for name,body in envelopes:


        child=hardware.component.occurrences.addNewComponent(core.Matrix3D.create());child.component.name=name
        feature=child.component.features.baseFeatures.add();feature.name='Conservative specified hardware envelope'
        feature.startEdit()
        try:child.component.bRepBodies.add(body,feature)
        finally:feature.finishEdit()
        child.component.attributes.add('ArmothyHardware','Qualification','Conservative nominal screw envelopes; M8 button head17x4 and13.5AFx6.5 nut, M4 socket heads7x4. Lengths encoded in names; actual thread, fit and preload unverified.')
        proxy=child.createForAssemblyContext(hardware)
        if design.snapshots.hasPendingSnapshot:design.snapshots.add()
        owner=fixed if name.startswith('J5_Stationary_') else moving
        definition=design.rootComponent.asBuiltJoints.createInput(proxy,owner,None);definition.setAsRigidJointMotion()
        design.rootComponent.asBuiltJoints.add(definition).name=name+' retained attachment'
        rows.append(proxy)
    return rows

def add_j5_planetary_motion(design):
    """Give the real printed gears their fixed-ring planetary motions.

    With a fixed ring, carrier = sun/(1+R/S), and a planet's rotation
    relative to its carrier is -(R/P)*carrier. Existing output coordinates,
    limits and gripper links are retained. No gear contact is exempted.
    """
    import math
    root=design.rootComponent
    if any(j.name.startswith('Planetary J5_') for j in root.allAsBuiltJoints):raise ValueError('J5 planetary joints already exist')
    def occ(name):
        matches=[o for o in root.allOccurrences if o.name==name and o.fullPathName.count('+')==1]
        if len(matches)!=1:raise ValueError('Gear occurrence not unique: '+name)
        return matches[0]
    def output(name):
        found=[j for j in root.allAsBuiltJoints if j.name==name and not j.isSuppressed]
        if len(found)!=1:raise ValueError('Output joint is not unique and active')
        return found[0]
    j5=output('J5 Wrist 2 Yaw (4 to 1)')
    c5=occ('J5_Output_Carrier:1');fixed5=occ('J4_Rotating_and_J5_54T_Drum:1')
    sun=occ('J5_GT2_Slip_18T_Sun:1');pulley=occ('J5_2GT_Pulley_Intact:1')
    definitions=[(sun,fixed5,j5,4.0,True)]
    definitions += [(occ('J5_18T_Planet_%d:1'%i),c5,j5,-3.0,False) for i in range(1,4)]
    excluded={one.fullPathName for one,two,driver,ratio,central in definitions}|{pulley.fullPathName}
    names=('J4_Rotating_and_J5_Stationary_Group','J5_Rotating_and_J6_Stationary_Group')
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
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    definition=root.asBuiltJoints.createInput(occ('J5_2GT_Pulley_Intact:1'),occ('J5_GT2_Slip_18T_Sun:1'),None)
    definition.setAsRigidJointMotion();root.asBuiltJoints.add(definition).name='J5 intact GT2 follows sun'
    old=[j for j in root.allAsBuiltJoints if j.name=='J6_2GT_Pulley_Intact_Service rigid attachment' and not j.isSuppressed]
    if len(old)!=1:raise ValueError('Expected unique J6 pulley attachment')
    old[0].deleteMe()
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    definition=root.asBuiltJoints.createInput(occ('J6_2GT_Pulley_Intact_Service:1'),occ('J6_Tool_Flange_Single_Body:1'),None)
    definition.setAsRigidJointMotion();root.asBuiltJoints.add(definition).name='J6 intact GT2 follows output'
    if not design.computeAll():raise RuntimeError('Planetary mechanism recompute failed')
    return {'joints_and_links_added':len(rows),'rows':rows,'output_limits_changed':False,
            'formulas':'carrier=sun/(1+R/S); planet-relative-to-carrier=-(R/P)*carrier',
            'scope':'Native J5 54T/18T/18T and intact J5/J6 pulley relationships. No gear-contact exclusions.'}


def construction_source_hash():
    import inspect,hashlib,j5_service_routes_native as routes
    functions=(stocks,access_stocks,reference_stocks,reader_mount_stocks,
               home_support_stocks,install_reference,add_hardware_envelopes,
               add_j5_planetary_motion,preview,fold.replace_compact_print_bodies)
    source='\n'.join(inspect.getsource(f) for f in functions)+inspect.getsource(routes)
    return hashlib.sha256(source.encode()).hexdigest()


def preview(design,args,out):
    import geometry,json,time
    def stage(name):(out/'stage.json').write_text(json.dumps({'stage':name,'time':time.time()}))
    import importlib,j5_service_routes_native as routes
    importlib.reload(routes)
    stage('constructing real reference placements')
    if args.get('cam_envelope_only'):
        m=fusion.TemporaryBRepManager.get();refs,_=reference_stocks(design,args)
        D=fusion.BooleanTypes.DifferenceBooleanType;I=fusion.BooleanTypes.IntersectionBooleanType
        def intersection(a,b):
            q=m.copy(a);access.boolean(m,q,m.copy(b),I)
            return {'volume_mm3':q.volume*1000,'bounds_mm':geometry.box_mm(q) if q.volume>1e-9 else None}
        annuli=[]
        for radius in (2.48,2.50,2.52,2.54,2.56,2.58,2.60,2.62):
            ring=access.cylinder_z(m,0,-4.5,radius,67.60,67.85)
            access.boolean(m,ring,access.cylinder_z(m,0,-4.5,1.39,67.599,67.851),D)
            hits=[]
            for source,placed in refs[2:4]:
                for old,body in placed:
                    bb=body.boundingBox
                    if bb.maxPoint.z<=67.60 or bb.minPoint.z>=67.85:continue
                    nearx=max(bb.minPoint.x,min(0,bb.maxPoint.x));neary=max(bb.minPoint.y,min(-4.5,bb.maxPoint.y))
                    if nearx*nearx+(neary+4.5)**2>=radius*radius:continue
                    hit=intersection(body,ring)
                    if hit['volume_mm3']>1e-6:hits.append(dict(source=source.name,body=old.name,**hit))
            annuli.append({'outer_radius_mm':radius*10,'z_mm':[676,678.5],'full_reader_body_count':sum(len(p) for _,p in refs[2:4]),'intersections':hits})
        code=access.cylinder_z(m,0,-4.5,2.45,67.88,68.28)
        access.boolean(m,code,access.cylinder_z(m,0,-4.5,1.30,67.879,68.281),D)
        original=m.copy(refs[-1][1][0][1])
        axes=[core.Cylinder.cast(f.geometry) for f in original.faces if f.area>.15]
        n=next(c.axis.copy() for c in axes if c and abs(c.radius-.155)<.0001)
        bb=original.boundingBox;cx=(bb.minPoint.x+bb.maxPoint.x)/2;cy=(bb.minPoint.y+bb.maxPoint.y)/2+4.5
        if n.x*cx+n.y*cy<0:n.scaleBy(-1)
        n.normalize();contacts=[]
        for radius in (2.50,2.515,2.53,2.54,2.55):
            cam=access.box(m,(1.40,-.15,67.60),(radius,.15,67.85))
            r=core.Matrix3D.create();r.setToRotation(math.radians(160.7),core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0));m.transform(cam,r)
            r=core.Matrix3D.create();r.translation=core.Vector3D.create(0,4.5,0);m.transform(cam,r);m.transform(cam,routes.turn_matrix())
            for inward in (0,.02,.04,.06,.08,.10):
                home=m.copy(original);r=core.Matrix3D.create();r.translation=core.Vector3D.create(-n.x*inward,-n.y*inward,0);m.transform(home,r)
                contacts.append({'cam_radial_end_mm':radius*10,'cam_outer_corner_radius_mm':math.hypot(radius,.15)*10,'home_inward_mm':inward*10,'cam_contact':intersection(home,cam),'fixed_ring_contact':intersection(home,code)})
        return {'reader_swept_annulus':annuli,'old_home_restored_up_mm':0,'home_contact_options':contacts,'read_only':True}
    if args.get('motor_stack_only'):
        m=fusion.TemporaryBRepManager.get()
        pulley=geometry.resolve(design,{'entity_token':args['motor_pulley_occurrence_token']})
        sun=geometry.resolve(design,{'entity_token':args['access_occurrence_tokens'][-1]})
        if pulley.name!='J5_2GT_Pulley_Intact:1' or sun.name!='J5_GT2_Slip_18T_Sun:1':raise ValueError('Unexpected actual pulley/sun pair')
        gear=m.copy(sun.bRepBodies.item(0));turn=routes.turn_matrix();m.transform(gear,turn)
        access.boolean(m,gear,access.cylinder_z(m,0,4.5,.40,60,66),fusion.BooleanTypes.DifferenceBooleanType);m.transform(gear,turn)
        obstacles=[m.copy(b) for b in pulley.bRepBodies if b.isSolid];hits=[]
        for index in range(81):
            distance=index*.025;q=m.copy(gear);tr=core.Matrix3D.create();tr.translation=core.Vector3D.create(0,0,distance);m.transform(q,tr)
            for b in obstacles:
                a=q.boundingBox;c=b.boundingBox
                if any(getattr(a.maxPoint,x)<=getattr(c.minPoint,x)+1e-8 or getattr(c.maxPoint,x)<=getattr(a.minPoint,x)+1e-8 for x in ('x','y','z')):continue
                hit=m.copy(q);access.boolean(m,hit,m.copy(b),fusion.BooleanTypes.IntersectionBooleanType)
                if hit.volume>1e-9:hits.append({'withdrawal_mm':distance*10,'volume_mm3':hit.volume*1000,'bounds_mm':geometry.box_mm(hit)})
        return {'actual_pulley':pulley.name,'actual_sun':sun.name,'sample_count':81,'step_mm':.25,'route_mm':[0,20],'intersections':hits,'read_only':True}
    if args.get('fork_only'):
        source=geometry.resolve(design,{'entity_token':args['reference_occurrence_tokens'][2]})
        if source.name!='J5_H2010_Internal_A_Service:1':raise ValueError('Expected actual A reader')
        turn=core.Matrix3D.create();turn.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
        m=fusion.TemporaryBRepManager.get();rows=[]
        for body in source.bRepBodies:
            if body.name not in ('Body71','Body72'):continue
            placed=m.copy(body);m.transform(placed,turn)
            rows.append({'name':body.name,'bounds_mm':geometry.box_mm(placed),
                'volume_mm3':placed.volume*1000,
                'vertices_mm':[geometry.point_mm(v.geometry) for v in placed.vertices],
                'faces':[{'area_mm2':f.area*100,'bounds_mm':geometry.box_mm(f),'geometry':geometry.analytic(f)} for f in placed.faces]})
        return {'actual_reader_details':rows,'frame':'Original native mechanical-zero CAD millimeters','read_only':True}
    if args.get('escape_only'):
        m=fusion.TemporaryBRepManager.get();refs,pockets=reference_stocks(design,args);rows=[]
        envelope=access.cylinder_z(m,0,-4.5,4.75,60,75)
        ring=access.cylinder_z(m,0,-4.5,2.45,67.88,68.28)
        for source,placed in refs[2:4]:
            board=next(b for old,b in placed if old.name=='Body71')
            holes=[core.Cylinder.cast(f.geometry) for f in board.faces]
            axis=next(c.axis.copy() for c in holes if c and abs(c.radius-.155)<.0001 and abs(c.axis.z)<.01)
            center=core.Point3D.create(*[(a+b)/2 for a,b in zip(board.boundingBox.minPoint.asArray(),board.boundingBox.maxPoint.asArray())])
            if axis.x*center.x+axis.y*(center.y+4.5)<0:axis.scaleBy(-1)
            axis.normalize();outside=[];ring_hits=[]
            for old,body in placed:
                b=m.copy(body);tr=core.Matrix3D.create();tr.translation=core.Vector3D.create(axis.x*1.40,axis.y*1.40,0);m.transform(b,tr)
                q=m.copy(b);access.boolean(m,q,m.copy(envelope),fusion.BooleanTypes.DifferenceBooleanType)
                if q.volume>1e-9:outside.append({'body':old.name,'volume_mm3':q.volume*1000})
                q=m.copy(b);access.boolean(m,q,m.copy(ring),fusion.BooleanTypes.IntersectionBooleanType)
                if q.volume>1e-9:ring_hits.append({'body':old.name,'volume_mm3':q.volume*1000})
            rows.append({'source':source.name,'outward_axis_xy':[axis.x,axis.y],'stroke_mm':14,'outside_R47_5_mm':outside,'ring_hits_at_escape':ring_hits})
        return {'actual_module_escape_bounds':rows,'read_only':True}
    if args.get('layout_only'):
        m=fusion.TemporaryBRepManager.get();records=[]
        for radial,lift in ((.38,.28),(.40,.28),(.42,.28)):
            refs,pockets=reference_stocks(design,args,radial,lift)
            rows=[]
            envelope=access.cylinder_z(m,0,-4.5,3.45,60,75)
            neck=access.cylinder_z(m,0,-4.5,1.39,60,67.88)
            for source,placed in refs[2:4]:
                outside=[];neck_hits=[]
                for original,body in placed:
                    test=m.copy(body)
                    access.boolean(m,test,m.copy(envelope),fusion.BooleanTypes.DifferenceBooleanType)
                    volume=test.volume*1000 if test.isSolid else 0
                    if volume>1e-6:outside.append({'body':original.name,'volume_mm3':volume})
                    test=m.copy(body);access.boolean(m,test,m.copy(neck),fusion.BooleanTypes.IntersectionBooleanType)
                    volume=test.volume*1000 if test.isSolid else 0
                    if volume>1e-6:neck_hits.append({'body':original.name,'volume_mm3':volume})
                rows.append({'source':source.name,'outside_r34_5_mm':outside,'inside_neck_r13_9_mm':neck_hits})
            records.append({'radial_shift_mm':radial*10,'lift_mm':lift*10,'pockets_cm':pockets,'rows':rows})
        return {'reference_layouts':records,'read_only':True}
    parts=[geometry.resolve(design,{'entity_token':args[k+'_occurrence_token']}) for k in PART_KEYS]
    refs,pockets=reference_stocks(design,args)
    stage('constructing native solids')
    bodies,extras,dimensions=stocks(parts,pockets)
    mounts,mount_records=reader_mount_stocks(refs,bodies[2],bodies[3]);extras+=mounts
    home_support=home_support_stocks(bodies[2],bodies[3])
    import j5_service_routes_native as routes
    service_access,service_stop=routes.service_stocks(refs,bodies[2],bodies[3],mounts)
    extras.append(('J5_Case_Clamp_Service_Spacer',service_stop))
    harness=routes.wire_stocks(bodies[2],(bodies[1],bodies[4]))
    access_parts=[geometry.resolve(design,{'entity_token':t}) for t in args.get('access_occurrence_tokens',[])]
    access_bodies=access_stocks(access_parts) if access_parts else []
    carrier,cap,base,disk,case=parts
    witness=fusion.TemporaryBRepManager.get().copy(bodies[4])
    access.boolean(fusion.TemporaryBRepManager.get(),witness,fusion.TemporaryBRepManager.get().copy(refs[-1][1][0][1]),fusion.BooleanTypes.IntersectionBooleanType)
    home_witness={'volume_mm3':witness.volume*1000,'bounds_mm':geometry.box_mm(witness) if witness.volume>1e-9 else None}
    assembly_routes=None
    if args.get('assembly_routes'):
        upper=[]
        for token_ in args['upper_occurrence_tokens']:
            for b in geometry.scoped_bodies(design,{'entity_tokens':[token_]},False):
                if b.isSolid:upper.append((b.assemblyContext.fullPathName+':'+b.name,fusion.TemporaryBRepManager.get().copy(b)))
        stage('checking actual assembly and service routes')
        assembly_routes=routes.check_routes(refs,bodies,mounts,service_stop,upper)
    if args.get('construct_only'):
        metrics=[]
        for name,b in zip(('carrier','cap_right','base','case','cap_left'),bodies):
            lumps=[]
            for lump in b.lumps:
                points=[v.geometry for shell in lump.shells for face in shell.faces for v in face.vertices]
                lumps.append({'minimum_mm':[min(getattr(p,a) for p in points)*10 for a in ('x','y','z')],'maximum_mm':[max(getattr(p,a) for p in points)*10 for a in ('x','y','z')]})
            metrics.append({'name':name,'solid':b.isSolid,'lumps':b.lumps.count,'lump_bounds':lumps})
        return {'construction_metrics':metrics,'reader_mounts':mount_records,'home_witness':home_witness,'assembly_routes':assembly_routes,'read_only':True}
    # Round-trip the exact stocks exercised by qualification. Production installs
    # these serialized BReps, rather than rebuilding a later source revision.
    import hashlib
    stock_rows=[('main',i,b) for i,b in enumerate(bodies)]
    stock_rows += [('access',i,b) for i,b in enumerate(access_bodies)]
    stock_rows += [('extra',i,b) for i,(_,b) in enumerate(extras)]
    files=[];manager=fusion.TemporaryBRepManager.get()
    if args.get('_qualified'):
        files=args['_qualified']['native_stock_files']
        if len(files)!=len(stock_rows):raise ValueError('Qualified stock inventory changed')
    else:
        directory=out/'qualified-native-stock';directory.mkdir(exist_ok=True)
        for group,index,body in stock_rows:
            path=directory/('%s-%02d.smt'%(group,index))
            if not manager.exportToFile([body],str(path)):raise RuntimeError('J5 stock serialization failed')
            files.append({'group':group,'index':index,'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
    for record in files:
        loaded=manager.createFromFile(record['path'])
        if not loaded or loaded.count!=1 or not loaded.item(0).isSolid or loaded.item(0).lumps.count!=1:
            raise RuntimeError('J5 qualified stock must be one solid')
        body=loaded.item(0);index=record['index']
        if record['group']=='main':bodies[index]=body
        elif record['group']=='access':access_bodies[index]=body
        elif record['group']=='extra':extras[index]=(extras[index][0],body)
        else:raise ValueError('Unknown J5 stock group')
    stage('persisting preview solids')
    installed=fold.replace_compact_print_bodies(design,[carrier,cap,base,case],bodies[:4])
    if access_parts:installed+=fold.replace_compact_print_bodies(design,access_parts,access_bodies)
    parent=cap.assemblyContext
    child=parent.component.occurrences.addNewComponent(core.Matrix3D.create())
    child.component.name='J5_internal_bearing_cap_split_left'
    proxy=child.createForAssemblyContext(parent)
    local=fusion.TemporaryBRepManager.get().copy(bodies[4])
    inverse=proxy.transform2.copy();inverse.invert()
    fusion.TemporaryBRepManager.get().transform(local,inverse)
    feature=child.component.features.baseFeatures.add();feature.name='Internal split bearing support'
    feature.startEdit()
    try:child.component.bRepBodies.add(local,feature)
    finally:feature.finishEdit()
    disk.isLightBulbOn=False
    hardware=geometry.resolve(design,{'entity_token':args['hardware_occurrence_token']})
    fixed=geometry.resolve(design,{'entity_token':args['fixed_occurrence_token']})
    moving=geometry.resolve(design,{'entity_token':args['moving_occurrence_token']})
    if design.snapshots.hasPendingSnapshot:design.snapshots.add()
    cap_joint=design.rootComponent.asBuiltJoints.createInput(proxy,fixed,None);cap_joint.setAsRigidJointMotion()
    design.rootComponent.asBuiltJoints.add(cap_joint).name='J5 split bearing cap follows stationary drum'
    relocated=[install_reference(design,hardware,fixed if '608' in source.name else moving,source,placed) for source,placed in refs]
    extra_occurrences=[]
    for name,body in extras:
        child=moving.component.occurrences.addNewComponent(core.Matrix3D.create());child.component.name=name
        extra_proxy=child.createForAssemblyContext(moving)
        local=fusion.TemporaryBRepManager.get().copy(body)
        inverse=extra_proxy.transform2.copy();inverse.invert();fusion.TemporaryBRepManager.get().transform(local,inverse)
        feature=child.component.features.baseFeatures.add();feature.name='Removable keyed encoder element';feature.startEdit()
        try:child.component.bRepBodies.add(local,feature)
        finally:feature.finishEdit()
        if design.snapshots.hasPendingSnapshot:design.snapshots.add()
        definition=design.rootComponent.asBuiltJoints.createInput(extra_proxy,moving,None);definition.setAsRigidJointMotion()
        design.rootComponent.asBuiltJoints.add(definition).name=name+' follows J5 output'
        extra_occurrences.append(extra_proxy)
    hardware_envelopes=add_hardware_envelopes(design,hardware,moving,refs,fixed)
    if args.get('_qualified'):
        gearing=add_j5_planetary_motion(design)
        return {'parts':installed,'new_print_occurrences':[geometry.identity(o) for o in [proxy]+extra_occurrences],
                'references':[geometry.identity(o) for o in relocated], 'gearing':gearing,
                'qualification_installed':True,'native_stock_files':files}
    stage('checking native interfaces')
    paths=[o.fullPathName for o in (carrier,cap,base,case,proxy)]+[o.fullPathName for o in access_parts]+[o.fullPathName for o in relocated+hardware_envelopes+extra_occurrences]
    visible=geometry.scoped_bodies(design,{'root_component':True},False)
    # Cache occurrence identity once, rather than issuing hundreds of thousands
    # of identical native context lookups during conservative broad phase.
    contexts={id(b):getattr(getattr(b,'assemblyContext',None),'fullPathName',None) for b in visible}
    home=relocated[-1]
    contact={'one':geometry.identity(proxy.bRepBodies.item(0)),
        'two':geometry.identity(home.bRepBodies.item(0)),
        'reason':'Single printed J5 home striker reaches only the compliant lever; unactuated reference geometry. Physical switch stroke remains unverified.',
        'allowed_overlap_region':{'frame':geometry.identity(home.bRepBodies.item(0)),
            'minimum_mm':[23.5,-53.5,677.70],'maximum_mm':[25.1,-51.9,678.60],
            'local_transform_mm':[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}}
    fit=geometry.interference(design,visible,
        {'scope':{'root_component':True},'max_candidates':100000,'intended_contacts':[contact]},
        changed=lambda a,b:contexts[id(a)] in paths or contexts[id(b)] in paths)
    capture_args=dict(args,scope={'entity_tokens':[o.entityToken for o in (carrier,cap,proxy,base)]+[o.entityToken for o in relocated+hardware_envelopes+extra_occurrences]},
        isolate=True,width=1600,height=1200,
        views=[{'name':'j5-service-section','orientation':'right','section':{'axis':'x','offset_mm':0}},
               {'name':'j5-compact-internal','orientation':'iso'}])
    stage('capturing native sections')
    views=geometry.capture(design,capture_args,out)
    motion=None;gearing=None
    if args.get('motion_poses') and fit['unresolved_count']==0 and (assembly_routes is None or assembly_routes['clear']):
        stage('wiring actual J5 planetary and pulley motion')
        gearing=add_j5_planetary_motion(design)
        tokens=args['motion_scope_tokens']+[o.entityToken for o in [proxy]+relocated+hardware_envelopes+extra_occurrences]
        motion_args=dict(lineage=args['lineage'],expected_state=args['expected_state'],scope={'entity_tokens':tokens},poses=args['motion_poses'],drive_native_definition=True,interference=True,include_hidden=False,max_candidates=100000,width=1600,height=1200,intended_contacts=[contact],captures=[{'sample_index':0,'views':[{'name':'j5-motion-negative-limit','orientation':'iso'}]},{'sample_index':len(args['motion_poses'])-1,'views':[{'name':'j5-motion-positive-limit','orientation':'iso'}]}])
        stage('checking actual native J5 motion')
        motion=geometry.check_motion(design,motion_args,out)
    stage('completed')
    return dict(construction_source_sha256=construction_source_hash(),qualification_tokens={k:args[k] for k in [x+'_occurrence_token' for x in ('carrier','cap','base','disk','case','hardware','fixed','moving')]+['reference_occurrence_tokens','access_occurrence_tokens']},native_stock_files=files,motion=motion,gearing=gearing,parts=installed,dimensions=dimensions,pockets_cm=pockets,fit=fit,home_contact=contact,views=views,installed_in_production=False,reader_mounts=mount_records,home_witness=home_witness,home_support=home_support,service_access=service_access,harness=harness,assembly_routes=assembly_routes)


def install_qualified(design,op,qualified):
    """Called only after the managed owner validates immutable qualification."""
    from pathlib import Path
    if construction_source_hash()!=qualified['construction_source_sha256']:
        raise ValueError('J5 constructor changed after native qualification')
    if design.rootComponent.attributes.itemByName('ArmothyJ5','ServiceCartridge'):
        raise ValueError('J5 service cartridge already installed')
    args=dict(op,_qualified=qualified)
    result=preview(design,args,Path(qualified['native_stock_files'][0]['path']).parent.parent)
    if not design.computeAll():raise RuntimeError('J5 installed recompute failed')
    design.rootComponent.attributes.add('ArmothyJ5','ServiceCartridge',qualified['construction_source_sha256'])
    return result
