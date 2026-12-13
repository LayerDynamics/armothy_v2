"""Native J5 service skirt, removal corridors and internal harness passage.

All construction dimensions are centimeters in the original mechanical-zero
frame. These are production CAD constructors; route evidence is sampled B-Rep
intersection evidence, not a claim about physical cable travel or print fit.
"""
import math
import adsk.core as core
import adsk.fusion as fusion
import assembly_access_native as access


def turn_matrix():
    t=core.Matrix3D.create()
    t.setToRotation(math.pi,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0))
    return t


def reader_frame(placed):
    """Recover the real PCB mounting-hole normal, rather than a box diagonal."""
    m=fusion.TemporaryBRepManager.get()
    board=m.copy(next(b for old,b in placed if old.name=='Body71'))
    m.transform(board,turn_matrix())
    cylinders=[core.Cylinder.cast(f.geometry) for f in board.faces]
    n=next(c.axis.copy() for c in cylinders if c and abs(c.radius-.155)<.0001 and abs(c.axis.z)<.01)
    bb=board.boundingBox
    x=(bb.minPoint.x+bb.maxPoint.x)/2
    y=(bb.minPoint.y+bb.maxPoint.y)/2-4.5
    if n.x*x+n.y*y<0:n.scaleBy(-1)
    n.normalize()
    v=core.Vector3D.create(-n.y,n.x,0)
    local=core.Matrix3D.create()
    local.setWithArray([n.x,n.y,0,-4.5*n.y,v.x,v.y,0,-4.5*v.y,0,0,1,0,0,0,0,1])
    world=local.copy();world.invert()
    return n,local,world


def service_stocks(refs,base,case,mounts):
    """An upper case skirt closes windows that are open during assembly."""
    m=fusion.TemporaryBRepManager.get()
    U=fusion.BooleanTypes.UnionBooleanType;D=fusion.BooleanTypes.DifferenceBooleanType
    C=fusion.BooleanTypes.IntersectionBooleanType
    turn=turn_matrix()
    for b in (base,case):m.transform(b,turn)
    def cyl(r,z0,z1):return access.cylinder_z(m,0,4.5,r,z0,z1)

    # Retain a 3.85mm bottom foot and a clearance spigot, without bolt ears.
    tool=cyl(10,66.705,70.2)
    access.boolean(m,tool,cyl(4.72,66.704,70.201),D)
    access.boolean(m,base,tool,D)
    access.boolean(m,base,access.box(m,(-10,-10,66.705),(10,-.02,70.2)),D)
    skirt=cyl(5.0,66.725,68.411)
    access.boolean(m,skirt,cyl(4.75,66.724,68.412),D)
    access.boolean(m,skirt,access.box(m,(-10,-10,60),(10,-.3,80)),D)
    flat=access.box(m,(-10,-.3,66.725),(10,-.05,68.411))
    access.boolean(m,flat,cyl(5.0,66.724,68.412),C)
    access.boolean(m,skirt,flat,U)
    # The existing front and rear covers accompany the upper wrist module.
    access.boolean(m,skirt,access.box(m,(-10,8.6,68.14),(10,15,80)),D)
    access.boolean(m,skirt,access.box(m,(-10,-10,68.408),(10,.76,80)),D)
    access.boolean(m,case,skirt,U)

    corridor_count=0
    for source,placed in refs[2:4]:
        n,local,world=reader_frame(placed)
        def cut_box(lo,hi):
            nonlocal corridor_count
            tool=access.box(m,lo,hi);m.transform(tool,world)
            access.boolean(m,base,tool,D);corridor_count+=1

        electronics=[]
        for old,b in placed:
            q=m.copy(b);m.transform(q,turn);m.transform(q,local)
            if old.name!='Body72':electronics.append(q.boundingBox)
            else:
                # Preserve the fork's empty gap and the load webs within it.
                for z0,z1 in ((60,67.57),(67.57,68.59),(68.59,75)):
                    piece=m.copy(q)
                    access.boolean(m,piece,access.box(m,(-10,-10,z0),(10,10,z1)),C)
                    if piece.volume<1e-9:continue
                    bb=piece.boundingBox
                    cut_box([bb.minPoint.x-.02,bb.minPoint.y-.02,bb.minPoint.z-.02],
                            [bb.maxPoint.x+1.42,bb.maxPoint.y+.02,bb.maxPoint.z+.05])
                    cut_box([bb.minPoint.x+1.38,bb.minPoint.y-.02,bb.minPoint.z-.02],
                            [bb.maxPoint.x+1.42,bb.maxPoint.y+.02,82])
        cut_box([min(b.minPoint.x for b in electronics)-.02,
                 min(b.minPoint.y for b in electronics)-.02,
                 min(b.minPoint.z for b in electronics)-.02],
                [max(b.maxPoint.x for b in electronics)+1.42,
                 max(b.maxPoint.y for b in electronics)+.02,max(b.maxPoint.z for b in electronics)+.05])
        cut_box([min(b.minPoint.x for b in electronics)+1.38,min(b.minPoint.y for b in electronics)-.02,min(b.minPoint.z for b in electronics)-.02],
                [max(b.maxPoint.x for b in electronics)+1.42,max(b.maxPoint.y for b in electronics)+.02,82])

        # Keep separated normal ranges of the offset feet and PCB pads. A
        # whole-part box would erase material that no removable part traverses.
        for name,b in mounts:
            if not name.startswith(source.name.replace(':1','')):continue
            q=m.copy(b);m.transform(q,turn);m.transform(q,local)
            front=name.endswith('Front_Keeper')
            for v0,v1 in ((-10,2.2),(2.2,10)):
                piece=m.copy(q)
                access.boolean(m,piece,access.box(m,(-10,v0,60),(10,v1,80)),C)
                if piece.volume<1e-9:continue
                bb=piece.boundingBox
                cut_box([bb.minPoint.x-.02,bb.minPoint.y-.02,bb.minPoint.z-.02],
                        [bb.maxPoint.x+1.42,bb.maxPoint.y+.02,bb.maxPoint.z+.05])
                cut_box([bb.minPoint.x+1.38,bb.minPoint.y-.02,bb.minPoint.z-.02],
                        [bb.maxPoint.x+1.42,bb.maxPoint.y+.02,82])


        # Preserve the actual seated height after corridor relief. The fastener
        # is removed before the foot slides along this bearing face.
        uc,fv=(1.856,3.712) if n.y>.9 else (3.1,2.77)
        boss=access.cylinder_z(m,uc,fv,.55,66.59,67.66);m.transform(boss,world)
        access.boolean(m,base,boss,U)
        bore=access.cylinder_z(m,uc,fv,.28,66.86,67.661);m.transform(bore,world)
        access.boolean(m,base,bore,D)

    # Restore the explicitly dimensioned load members after conservative
    # removal-envelope cuts; route checks must then clear these real members.
    for angle in (60,240,300):
        t=math.radians(angle)
        for lo,hi in (((1.25,-.125,68.31),(2.95,.125,68.56)),((2.65,-.125,66.99),(2.95,.125,68.56))):
            member=access.box(m,lo,hi)
            r=core.Matrix3D.create();r.setToRotation(t,core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0));m.transform(member,r)
            r=core.Matrix3D.create();r.translation=core.Vector3D.create(0,4.5,0);m.transform(member,r)
            access.boolean(m,base,member,U)

    # Backed axial stops establish the modeled clamped pose. The 0.2mm skirt
    # running clearance is not used as a screw-preload bearing surface.
    for a in (45,225,315):
        t=math.radians(a);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
        pad=access.cylinder_z(m,x,y,.47,66.6,68.41)
        access.boolean(m,pad,access.cylinder_z(m,x,y,.22,66.599,68.411),D)
        access.boolean(m,base,pad,U)
    # Bottom-access socket heads must clear the added integral stop stock.
    # Seat at667.3 leaves2.5mm backing to the spacer/socket floor669.8.
    for a in (45,135,225,315):
        t=math.radians(a);x=3.65*math.cos(t);y=4.5+3.65*math.sin(t)
        access.boolean(m,base,access.cylinder_z(m,x,y,.38,60,66.73),D)
    # The fourth backed stop is removable before the reader cartridge. Its
    # open half-ring clears the keeper bridge and lifts without unthreading
    # another fastener. The base retains 2.5mm above the screw head seat.
    a=math.radians(135)
    x=3.65*math.cos(a);y=4.5+3.65*math.sin(a)
    access.boolean(m,base,access.cylinder_z(m,x,y,.50,66.98,68.411),D)
    spacer=access.cylinder_z(m,x,y,.47,66.98,68.41)
    access.boolean(m,spacer,access.cylinder_z(m,x,y,.22,66.979,68.411),D)
    n,local,world=reader_frame(refs[3][1])
    p=core.Point3D.create(x,y,0);p.transformBy(local)
    half=access.box(m,(-10,p.y,60),(10,10,80));m.transform(half,world)
    access.boolean(m,spacer,half,C)
    if not spacer.isSolid or spacer.lumps.count!=1:raise RuntimeError('Service spacer disconnected')
    for name,b in (('base',base),('case',case)):
        if not b.isSolid or b.lumps.count!=1:
            import json
            witnesses=[]
            for lump in b.lumps:
                pts=[v.geometry for sh in lump.shells for f in sh.faces for v in f.vertices]
                witnesses.append({'min_vertex_mm':[min(getattr(p,a) for p in pts)*10 for a in ('x','y','z')],'max_vertex_mm':[max(getattr(p,a) for p in pts)*10 for a in ('x','y','z')]})
            raise RuntimeError('Service access disconnected '+name+' '+json.dumps(witnesses))
        m.transform(b,turn)
    m.transform(spacer,turn)
    return dict(outside_diameter_mm=100,case_wall_mm=2.5,spigot_radial_gap_mm=.3,
                skirt_to_foot_gap_mm=.2,base_foot_mm=3.85,
                axial_clamp_stop_z_mm=684.1,integral_stop_count=3,
                removable_stop_count=1,spacer_wall_mm=2.5,
                spacer_floor_above_head_seat_mm=2.5,corridors=corridor_count),spacer


def wire_stocks(base,caps):
    """Provide a real open passage; wire slack and bend life remain untested."""
    m=fusion.TemporaryBRepManager.get();D=fusion.BooleanTypes.DifferenceBooleanType
    U=fusion.BooleanTypes.UnionBooleanType;turn=turn_matrix()
    for b in [base]+list(caps):m.transform(b,turn)
    channel=access.cylinder_z(m,0,4.5,3.00,65.8,66.301)
    access.boolean(m,channel,access.cylinder_z(m,0,4.5,1.63,65.799,66.302),D)
    for cap in caps:
        access.boolean(m,cap,m.copy(channel),D)
        access.boolean(m,cap,access.cylinder_x(m,4.5,65.66,.32,2.36,3.601),D)
        access.boolean(m,cap,access.cylinder_z(m,2.68,4.5,.32,65.66,66.301),D)
        access.boolean(m,cap,access.cylinder_z(m,3.6,4.5,.32,63.2,65.661),D)
    groove=access.cylinder_z(m,0,4.5,3.00,66.319,66.44)
    access.boolean(m,groove,access.cylinder_z(m,0,4.5,1.63,66.318,66.441),D)
    access.boolean(m,base,groove,D)
    a=math.radians(200)
    def point(r,z):return core.Point3D.create(r*math.cos(a),4.5+r*math.sin(a),z)
    pts=[point(2.68,66.319),point(2.68,67.0),point(3.1,67.45),point(3.1,68.1)]
    outer=None;inner=None
    for p,q in zip(pts,pts[1:]):
        shell=m.createCylinderOrCone(p,.57,q,.57)
        bore=m.createCylinderOrCone(p,.32,q,.32)
        if outer is None:outer=shell;inner=bore
        else:access.boolean(m,outer,shell,U);access.boolean(m,inner,bore,U)
    for p in pts[1:3]:
        access.boolean(m,outer,m.createSphere(p,.57),U)
        access.boolean(m,inner,m.createSphere(p,.32),U)
    # An open U-guide preserves the R26.5 axial service opening. A closed
    # lower tube here would trap the base underneath the fixed code ring.
    access.boolean(m,outer,access.cylinder_z(m,0,4.5,2.65,60,75),D)
    access.boolean(m,base,outer,U)
    access.boolean(m,base,inner,D)
    # Open the two terminal faces instead of leaving an artificial end skin.
    for p,z0,z1 in ((pts[0],66.318,66.34),(pts[-1],68.09,68.102)):
        access.boolean(m,base,access.cylinder_z(m,p.x,p.y,.32,z0,z1),D)
    for name,b in [('base',base)]+[('cap',b) for b in caps]:
        if not b.isSolid or b.lumps.count!=1:raise RuntimeError('Harness passage disconnected '+name)
        m.transform(b,turn)
    return dict(wire_passage_diameter_mm=6.4,race_radial_range_mm=[16.3,30.0],
                race_floor_mm=2.5,race_assembled_height_mm=6.4,
                printed_chute_wall_mm=2.5,physical_harness_travel_verified=False)


def check_routes(refs,bodies,mounts,spacer,upper_parts):
    """Replay the specified unpowered service order using the actual solids."""
    import geometry
    m=fusion.TemporaryBRepManager.get();I=fusion.BooleanTypes.IntersectionBooleanType
    D=fusion.BooleanTypes.DifferenceBooleanType
    carrier,cap,base,case,left=bodies
    fixed=[('right cap',cap),('left cap',left),('carrier',carrier)]
    bearings=[(s.name+':'+old.name,b) for s,parts in refs[:2] for old,b in parts if b.isSolid]
    sensors=[[(s.name+':'+old.name,b) for old,b in parts if b.isSolid] for s,parts in refs[2:]]
    carts=[]
    for index,(source,placed) in enumerate(refs[2:4]):
        carts.append(sensors[index]+[(name,b) for name,b in mounts if name.startswith(source.name.replace(':1',''))])
    def bounds(b):
        bb=b.boundingBox
        return bb.minPoint.asArray(),bb.maxPoint.asArray()
    rows=[]
    def run(label,moving,obstacles,positions,allow_lever=False):
        moving=[(name,b,*bounds(b)) for name,b in moving]
        obstacles=[(name,b,*bounds(b)) for name,b in obstacles]
        hits=[];accepted=0;candidates=0;errors=[]
        for index,delta in enumerate(positions):
            for name,b,lo,hi in moving:
                possible=[(other,ob) for other,ob,olo,ohi in obstacles
                          if all(hi[a]+delta[a]>olo[a]+1e-8 and ohi[a]>lo[a]+delta[a]+1e-8 for a in range(3))]
                if not possible:continue
                placed=m.copy(b);t=core.Matrix3D.create();t.translation=core.Vector3D.create(*delta);m.transform(placed,t)
                for other,ob in possible:
                    candidates+=1
                    try:
                        q=m.copy(placed);access.boolean(m,q,m.copy(ob),I)
                        volume=q.volume*1000
                        if volume<1e-5:continue
                        if allow_lever and other in ('right cap','left cap'):
                            outside=m.copy(q)
                            region=access.box(m,(2.0,-5.6,67.59),(2.7,-4.9,67.86))
                            access.boolean(m,outside,region,D)
                            if outside.volume*1000<1e-5:accepted+=1;continue
                        hits.append(dict(sample=index,translation_mm=[x*10 for x in delta],
                                         moving=name,obstacle=other,volume_mm3=volume,bounds_mm=geometry.box_mm(q)))
                    except Exception as exc:
                        errors.append(dict(sample=index,moving=name,obstacle=other,error=str(exc)))
            if len(hits)>100 or len(errors)>10:break
        row=dict(route=label,sample_count=len(positions),native_candidates=candidates,
                 intersections=hits,native_errors=errors,intended_lever_contacts=accepted,
                 clear=not hits and not errors)
        rows.append(row)
    def lift(distance,step=.05):
        return [(0,0,min(index*step,distance)) for index in range(math.ceil(distance/step)+1)]
    all_sensor_parts=sensors[0]+sensors[1]+sensors[2]+list(mounts)
    run('Upper wrist module +Z, four case bolts removed',
        [('upper case',case)]+upper_parts,
        [('base',base),('removable clamp stop',spacer)]+fixed+bearings+all_sensor_parts,lift(4.0))
    run('Lift removable fourth clamp stop before reader cartridges',
        [('removable clamp stop',spacer)],[('base',base)]+fixed+bearings+all_sensor_parts,lift(3.0))
    for index,(source,placed) in enumerate(refs[2:4]):
        n,local,world=reader_frame(placed)
        # Current root orientation is Rz180 relative to the construction frame.
        nx,ny=-n.x,-n.y
        positions=[(0,0,k*.01) for k in range(4)]
        positions += [(nx*k*.05,ny*k*.05,.03) for k in range(1,29)]
        positions += [(nx*1.4,ny*1.4,.03+k*.05) for k in range(1,71)]
        run(source.name+' complete registered cartridge: +Z0.3, outward14, +Z35',
            carts[index],[('base',base)]+fixed+bearings+sensors[2]+carts[1-index],positions)
    # PCB-hole cylinders identify the real home board normal. The upper case
    # has already been removed, freeing its backing pad.
    home=refs[-1][1][0][1]
    axes=[core.Cylinder.cast(f.geometry) for f in home.faces if f.area>.15]
    n=next(c.axis.copy() for c in axes if c and abs(c.radius-.155)<.0001)
    bb=home.boundingBox
    cx=(bb.minPoint.x+bb.maxPoint.x)/2;cy=(bb.minPoint.y+bb.maxPoint.y)/2+4.5
    if n.x*cx+n.y*cy<0:n.scaleBy(-1)
    n.normalize()
    positions=[(n.x*k*.01,n.y*k*.01,0) for k in range(73)]
    positions += [(n.x*.72,n.y*.72,k*.05) for k in range(1,71)]
    run('Home PCB outward7.2 past pins and switch-body lands, then +Z35',sensors[2],
        [('base',base)]+fixed+bearings,positions,True)
    run('Base +Z35 after sensors, clamp stop and M8 nut are removed',
        [('base',base)],fixed+bearings,lift(3.5))

    # Do not infer load-web preservation from a single-lump result.
    required=[];turn=turn_matrix()
    for angle in (60,240,300):
        for kind,lo,hi in (
            ('web',(1.25,-.125,68.31),(2.95,.125,68.56)),
            ('leg',(2.65,-.125,66.99),(2.95,.125,68.56))):
            b=access.box(m,lo,hi)
            r=core.Matrix3D.create();r.setToRotation(math.radians(angle),core.Vector3D.create(0,0,1),core.Point3D.create(0,0,0));m.transform(b,r)
            r=core.Matrix3D.create();r.translation=core.Vector3D.create(0,4.5,0);m.transform(b,r);m.transform(b,turn)
            access.boolean(m,b,m.copy(base),D)
            required.append(dict(feature=kind,angle_deg=angle,missing_volume_mm3=b.volume*1000))
    return dict(routes=rows,protected_load_members=required,
                clear=all(r['clear'] for r in rows) and all(r['missing_volume_mm3']<1e-5 for r in required),
                continuous_collision_proof=False,physical_assembly_verified=False,
                state='Mechanical zero; upper module, then clamp spacer, then readers, home, M8 nut and base')
