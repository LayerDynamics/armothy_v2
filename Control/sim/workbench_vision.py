"""Offline MuJoCo workbench -> simulated AVIS -> Pi host reconstruction -> policy inputs.

All exposures derive from the same scene state. No device access, firmware timing claims or
motion output. Temperatures and a textured work surface are scene assumptions.
"""
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Hardware/Electronics/PCB/cam_in_hand/host"))
from stream import Record, encode, HAND_IMAGE, THERMAL, RANGE_L9, OH4_RGB
from reconstruct import reconstruct
from snapshot import H4
from wrist_relief import tool_surfaces
from surface_history import SurfaceHistory
from wrist_v22 import frames_mm, PIVOTS_MM, AXES
from h3_optics import Fold, Lens, Exposure
from dataclasses import replace
from run_sil import MuJoCoPlant
from vision_inputs import CAMERAS, features
from eval_policy import vision_feed


class WristInertia:
    """Causal trial IMU estimates in ring axes, with gravity still included."""
    def __init__(self, model, *, h4=False):
        site = model.site('wrist_imu_candidate')
        self.offsets = {}
        for name in ('wrist_cam', 'hand_tof') + (() if h4 else ('hand_thermal',)):
            camera = model.cam(name)
            if camera.bodyid[0] != site.bodyid[0] or camera.mode[0] != mj.mjtCamLight.mjCAMLIGHT_FIXED:
                raise ValueError('Optics and IMU must be rigidly attached to the ring')
            self.offsets[name] = camera.pos - site.pos
        self.previous = None

    def sample(self, us, hw):
        w = np.asarray(hw['trial_wrist_gyro'], dtype=float)
        f = np.asarray(hw['trial_wrist_accel'], dtype=float)
        old = self.previous
        self.previous = None
        if (w.shape != (3,) or f.shape != (3,) or not np.isfinite([w, f]).all()
                or not isinstance(us, (int, np.integer)) or us < 0):
            return {}
        if old is not None and us <= old[0]:
            return {}
        self.previous = (int(us), w.copy())
        if old is None or us - old[0] not in (2403, 2404):
            return {}
        dt = us - old[0]
        alpha = (w - old[1]) * (1e6 / dt)
        out = {'trial_wrist_imu_us': us, 'trial_wrist_gyro_interval_us': dt}
        for name, r in self.offsets.items():
            estimate = f + np.cross(alpha, r) + np.cross(w, np.cross(w, r))
            out['trial_wrist_' + name + '_specific_force_m_s2'] = estimate
        return out


def transform(item, camera=False):
    T = np.eye(4)
    T[:3, :3] = item.xmat.reshape(3, 3)
    if camera:
        T[:3, 1:3] *= -1
    T[:3, 3] = item.xpos * 1000
    return T


WRIST_PROFILES = {
    # Simulation-only calibration IDs. The VGA trials assume a central
    # 4:3 crop followed by resampling. The actual sensor mode is unqualified.
    'standard': (9, 640, None),
    'portrait-140-vga': (10, 640, 1.4),
    'portrait-105-vga': (11, 640, 1.05),
    'portrait-140-full': (12, 1280, 1.4),
    'portrait-105-full': (13, 1280, 1.05),
}
FOLDED = 'h3-36-folded'
OBLIQUE = 'h3-36-folded-oh3-oblique'


MIRROR20 = 'h3-36-m20-oh3-oblique'
RECESSED = 'h3-36-m20-r2-oh3-oblique'
FORWARD39 = 'h3-39-m20-r2-oh3-oblique'
FOLDS = {FOLDED: Fold(), OBLIQUE: Fold(),
         MIRROR20: Fold(15, 38, 10, 20, .25),
         RECESSED: Fold(16, 38, 10, 20, .25, 2),
         FORWARD39: Fold(17, 38, 10, 20, .25, 2, station_mm=39)}
OBLIQUE_PROFILES = (OBLIQUE, MIRROR20, RECESSED, FORWARD39)


# Focus changes receive distinct simulated hand revisions. Retention trials
# keep their separate explicit lens settings and original geometric profiles.
CLOSE_FOCUS = {
    f'{base}-focus{focus}': (base, focus, revision)
    for base, focus, revision in ((RECESSED, 50, 18), (RECESSED, 65, 19),
                                  (FORWARD39, 50, 20), (FORWARD39, 65, 21))
}
H4_MACRO = 'h4-36-m20-r2-oh3-oblique-focus50'
CLOSE_FOCUS[H4_MACRO] = (RECESSED, 50, 0x48040001)
FOLDS.update({key: replace(FOLDS[base], revision=revision)
              for key, (base, _, revision) in CLOSE_FOCUS.items()})


def oblique(profile):
    return profile in OBLIQUE_PROFILES or profile in CLOSE_FOCUS


def vision_plant(profile, *, rgb_oh4=False, shape_target=None, box_mm=None, neighbor_shape=None):
    """Apply the experimental mount only to a fresh simulation instance."""
    p = MuJoCoPlant(0, 0, model_name='workbench', oblique_oh3=oblique(profile), rgb_oh4=rgb_oh4,
                    h4_geometry=profile == H4_MACRO,
                    shape_target=shape_target, box_mm=box_mm, neighbor_shape=neighbor_shape)
    if profile in FOLDS:
        ring = p.model.body('h3_ring_trial')
        ring.pos[1] = -FOLDS[profile].station_mm/1000
        ring.quat[:] = [np.cos(np.radians(-4)), 0, np.sin(np.radians(-4)), 0]
        mj.mj_forward(p.model, p.data)
    return p


def folded_optics(camera, fold=Fold()):
    """Virtual pinhole behind the mirror. Flip the portrait scan horizontally
    after reflection so host extrinsics retain a right-handed rotation.
    """
    angle = np.radians(fold.degrees / 2)
    n = np.array([0., -np.cos(angle), np.sin(angle)])
    reflect = np.eye(3) - 2*np.outer(n, n)
    virtual = fold.origin(n)
    rotation = reflect @ np.array([[0.,-1.,0.],[-1.,0.,0.],[0.,0.,1.]])
    pose = camera['wrist_from_sensor']
    pose[:3,3] += pose[:3,:3] @ virtual
    pose[:3,:3] = pose[:3,:3] @ rotation
    f = 2.1/.003
    camera.update(K=[[f,0,639.5],[0,f,399.5],[0,0,1]],
                  mirror_mm=dict(crossing=fold.crossing,clear=[11.5,fold.length],offset=fold.offset),
                  pupil_recess_mm=fold.recess, fold_deg=fold.degrees, horizontal_flip=True)
    v,u = np.indices((800,1280))
    x,y = (u-639.5)/f,(v-399.5)/f
    den = n[2]-x*n[1]
    depth = fold.distance*n[2]/np.maximum(den,1e-12)
    support = (den>0) & (abs(depth*y)<=5.75) & (abs(-depth*x/n[2]-fold.offset)<=fold.length/2)
    length = np.sqrt(1+x*x+y*y)
    directions = np.stack((x/length,y/length,1/length),axis=-1)
    rays = np.einsum('ij,hwj->hwi',rotation,directions)
    return virtual, rays, support, depth*length/1000


FORK_STATE = 'f702a8c3dfcc69558bd84231f48633f9ea8db1244943d43065d8ad806db693bf'


def feedback_frames_mm(hw):
    """Validate the workbench controller against the independent vision chain."""
    if hw.get('fusion_source_state') != FORK_STATE:
        raise ValueError('Missing or incompatible controller geometry')
    frames = np.array([hw['controller_wrist_m'], hw['controller_tcp_m']], dtype=float)
    if frames.shape != (2,4,4):
        raise ValueError('Invalid controller transform shape')
    frames[:,:3,3] *= 1000
    if not np.allclose(frames, frames_mm(hw['q'])[-2:], atol=1e-8, rtol=0):
        raise ValueError('Controller and camera kinematics disagree')
    return frames


def table_bias_screen(stereo, ranges, origin):
    """Offline diagnostic on the static, level, textured workbench only.

    Estimate height and a common additive radial error together. Compare
    the fitted height to stereo independently. Never alter raw distances,
    authorize motion, or mark an incomplete snapshot complete.
    """
    def patch(points):
        xyz = np.asarray(points, float).reshape(-1, 3)
        return xyz[np.isfinite(xyz).all(1) & (abs(xyz[:,0]+100)<45)
                   & (abs(xyz[:,1]+350)<95)]

    cloud, points = patch(stereo), patch(ranges)
    if len(cloud)<200 or len(points)<100 or not np.isfinite(origin).all():
        return
    height = np.median(cloud[:,2])
    if np.percentile(abs(cloud[:,2]-height),75)>12:
        return
    direction = points-origin
    length = np.linalg.norm(direction, axis=1)
    if np.any(length<50):
        return
    cosine = direction[:,2]/length
    # z_measured = z_surface + bias * cos(angle to world +Z).
    A = np.column_stack([np.ones(len(points)),cosine])
    keep = abs(points[:,2]-height)<10
    for _ in range(3):
        if keep.sum()<max(100,.75*len(points)) or np.ptp(np.percentile(cosine[keep],[5,95]))<.2:
            return
        plane, bias = np.linalg.lstsq(A[keep],points[keep,2],rcond=None)[0]
        residual = abs(points[:,2]-plane-bias*cosine)
        keep = residual<1.
    if keep.sum()<max(100,.75*len(points)) or abs(plane-height)>5:
        return
    return dict(table_bias_mm=float(bias), table_height_mm=float(plane),
                table_stereo_height_mm=float(height), table_inliers=int(keep.sum()),
                table_bias_suspect=bool(abs(bias)>2))


def verify_fork(model):
    """Bind FK to the saved CAD pivots and the actual compiled chain before calibration."""
    import json
    manifest = ROOT/'Control/ros2/armothy_bringup/meshes/fusion_fork_v22/manifest.json'
    source = json.loads(manifest.read_text())
    if (source['source_state'] != FORK_STATE or source['version'] != 22 or
            source['lineage'] != 'urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA' or
            source['units'] != 'mm' or
            not np.allclose(source['pivots_mm'][1:8], PIVOTS_MM, atol=1e-6, rtol=0)):
        raise ValueError('Fusion v22 export and observation frame mismatch')
    scratch = mj.MjData(model)
    joints = [model.joint(name) for name in MuJoCoPlant.ARM_JOINTS]
    for q in (np.zeros(7), np.array([.4,-.5,.25,.6,-.3,.7,-.8])):
        for joint, angle in zip(joints, q):
            scratch.qpos[joint.qposadr[0]] = angle
        mj.mj_forward(model, scratch)
        expected = frames_mm(q)
        for i, joint in enumerate(joints):
            body = scratch.body(joint.bodyid[0])
            if (joint.type[0] != mj.mjtJoint.mjJNT_HINGE or
                    not np.allclose(joint.axis, AXES[i], atol=1e-9, rtol=0) or
                    not np.allclose(scratch.xanchor[joint.id]*1000, expected[i,:3,3], atol=1e-6, rtol=0) or
                    not np.allclose(transform(body), expected[i], atol=1e-6, rtol=0)):
                raise ValueError(f'Fusion v22 J{i+1} frame mismatch before calibration')
        if not np.allclose(transform(scratch.site('tcp_site')), expected[-1], atol=1e-6, rtol=0):
            raise ValueError('Fusion v22 TCP frame mismatch before calibration')


class Workbench:
    def __init__(self, plant, width=640, texture=True, residual_mm_s=500, *, wrist_profile=None,
                 conditions=None):
        if wrist_profile is None:
            wrist_profile = H4_MACRO if getattr(plant, 'h4_geometry', False) else 'standard'
        self.conditions = conditions
        self.plant = plant
        m, d = plant.model, plant.data
        verify_fork(m)
        mj.mj_forward(m, d)
        self.h, self.rate, self.flags = {640:(480,60,3), 1280:(800,15,7)}[width]
        self.texture = texture
        self.rays = {}
        self.visibility = {}
        self.temp = np.full(m.ngeom, 2200, dtype='<i2')
        for name, value in [('red',3800), ('green',2500), ('blue',1500)]:
            self.temp[m.geom('vial_'+name+'_geom').id] = value
        color = m.geom_rgba.copy()
        use = m.geom_matid >= 0
        color[use] = m.mat_rgba[m.geom_matid[use]]
        self.gray = np.sum(color[:,:3]*[76,150,29],axis=1)
        self.rgb = np.rint(255*color[:,:3]).astype(np.uint8)
        self.table = m.geom('workbench_top').id
        self.vial = m.geom('vial_red_geom').id

        def optics(name, w, h, hfov=None):
            fy = h/2/np.tan(np.deg2rad(m.cam(name).fovy[0])/2)
            fx = fy if hfov is None else w/2/np.tan(np.deg2rad(hfov)/2)
            x, y = (w-1)/2, (h-1)/2
            v, u = np.indices((h,w))
            rays = np.stack(((u-x)/fx,(v-y)/fy,np.ones_like(v)),axis=-1)
            self.rays[name] = rays/np.linalg.norm(rays,axis=-1,keepdims=True)
            return [[fx,0,x],[0,fy,y],[0,0,1]]

        def mount(name, *params):
            return dict(wrist_from_sensor=np.linalg.inv(transform(d.body('j7_tool'))) @
                        transform(d.cam(name),True), K=optics(name,*params),
                        max_gap_us=5000,max_age_us=130000,min_support=2,max_spread_mm=20)

        left, right = [transform(d.cam(n),True) for n in ('overhead_cam','overhead_right_cam')]
        clocks = {'7/1':dict(valid_us=[5000,2**50],overhead_start_us=0,hand_device=43,
                           overhead_device=42,hand_epoch=7,overhead_epoch=1,uncertainty_us=1,scale=1)}
        folded = wrist_profile in FOLDS
        if plant.oblique_oh3 != oblique(wrist_profile):
            raise ValueError('OH3 profile and plant disagree')
        self.fold = FOLDS.get(wrist_profile)
        revision, cols, focal = (self.fold.revision,1280,None) if folded else WRIST_PROFILES[wrist_profile]
        rows = 480 if cols == 640 else 800
        camera = dict(mount('wrist_cam',cols,rows),size=[cols,rows],projection='pinhole',D=[0]*5)
        self.wrist_support = np.ones((rows,cols),bool)
        self.virtual_mm = None
        if folded:
            ring = m.body('h3_ring_trial')
            if not (np.allclose(ring.pos,[0,-self.fold.station_mm/1000,0]) and
                    np.allclose(ring.quat,[np.cos(np.radians(-4)),0,np.sin(np.radians(-4)),0])):
                raise ValueError('Folded optics disagree with the simulated ring mount')
            self.virtual_mm, self.rays['wrist_cam'], self.wrist_support, self.mirror_m = folded_optics(camera, self.fold)
        elif focal is not None:
            # Keep native sensor scan order. Rotate its optical frame and
            # scene rays together so the host can project into raw pixels.
            rotation = np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
            pose = camera['wrist_from_sensor']
            pose[:3,:3] = pose[:3,:3] @ rotation
            f = focal*rows/2.4
            x,y = (cols-1)/2,(rows-1)/2
            camera.update(K=[[f,0,x],[0,f,y],[0,0,1]],D=[0]*4,projection='fisheye')
            v,u = np.indices((rows,cols))
            theta = np.hypot(u-x,v-y)/f
            scale = np.sinc(theta/np.pi)/f
            self.wrist_support = theta < np.pi/2
            rays = np.stack((-(v-y)*scale,(u-x)*scale,np.cos(theta)),axis=-1)
            rays[~self.wrist_support] = [0,0,1]
            self.rays['wrist_cam'] = rays
        self.wrist_lens = None
        if wrist_profile in CLOSE_FOCUS:
            self.wrist_lens = Lens(CLOSE_FOCUS[wrist_profile][1])
            camera['simulated_lens'] = dict(**vars(self.wrist_lens), focal_mm=2.1,
                                            timestamp='midpoint', motion='constant_velocity')
        self.cal = dict(device=42,revision=4 if plant.oblique_oh3 else 3,size=[width,self.h],
            K_left=optics('overhead_cam',width,self.h),
            K_right=optics('overhead_right_cam',width,self.h),
            D_left=[0]*5,D_right=[0]*5,right_from_left=np.linalg.inv(right) @ left,
            base_from_left=left,scene_history_us=150000,
            hand=dict(device=43,revision=revision,clocks=clocks,camera=camera),
            timing=dict(uncertainty_us=dict(left=5,right=5,range=5,thermal=5,hand_camera=5),
                        residual_mm_s=residual_mm_s,budget_mm=1),
            snapshot=dict(max_sigma_mm=2,max_residual_mm=8,min_range_zones=30,
                          min_thermal_cells_per_half=4,max_subpage_gap_us=63000,min_hand_pixels=1000),
            range=dict(mount('hand_tof',54,42,55),grid=[54,42],distance_model='rectified_radial_mm'),
            thermal=dict(mount('hand_thermal',32,24,55),ray_model='rectified_pinhole'))

        if getattr(plant, 'rgb_oh4', False):
            self.cal['revision'] = 5
            self.cal['timing']['uncertainty_us']['rgb'] = 5
            self.cal['rgb_max_window_us'] = 2000
            self.cal['rgb'] = dict(K=optics('oh4_rgb',640,480), size=[640,480],
                                   D=[0]*5,
                                   base_from_rgb=transform(d.cam('oh4_rgb'),True))
        self.h4 = wrist_profile == H4_MACRO
        if self.h4:
            if 'rgb' in self.cal:
                self.cal['surface_model'] = 'dominant-bench-v1'
            if (mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, 'h3_thermal') != -1
                    or mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, 'H4_pcb') < 0):
                raise ValueError('H4 requires the revised optical body set')
            del self.rays['hand_thermal']
            self.cal['sensor_profile'] = H4
            del self.cal['thermal'], self.cal['timing']['uncertainty_us']['thermal']
            del self.cal['snapshot']['min_thermal_cells_per_half'], self.cal['snapshot']['max_subpage_gap_us']
        elif self.wrist_lens:
            # Simulated tabletop hypothesis only, in robot-base vertical mm.
            self.cal['thermal']['vertical_clearance_mm'] = 60

    def cast(self, name, *, target_mask=None):
        m, d = self.plant.model, self.plant.data
        c = d.cam(name)
        shape = self.rays[name].shape[:2]
        rays = np.einsum('ij,hwj->hwi',transform(c,True)[:3,:3],self.rays[name]).reshape(-1,3)
        ids = np.empty(len(rays),np.int32)
        dist = np.empty(len(rays))
        # Single-precision STL rounding puts the nominal camera pupil on
        # the H3 barrel cap. Start 1 um ahead of that face for image rays
        # only. Keep the receiver range datum and extrinsics unchanged.
        origin = c.xpos
        if name == 'wrist_cam':
            if self.virtual_mm is None:
                origin = origin - 1e-6*c.xmat.reshape(3, 3)[:, 2]
            else:
                origin = origin + transform(c,True)[:3,:3] @ self.virtual_mm / 1000
        for start in range(0,len(ids),8192):
            s = slice(start,start+8192)
            mj.mj_multiRay(m,d,origin,rays[s].ravel(),np.array([1,1,1,0,0,0],np.uint8),
                           True,-1,ids[s],dist[s],None,len(ids[s]),3.)
        if name == 'wrist_cam':
            ids[~self.wrist_support.ravel()] = -1
            if self.virtual_mm is not None:
                ids[dist<self.mirror_m.ravel()] = -1
        self.visibility[name] = int(np.count_nonzero(ids==self.vial))
        if target_mask is not None:
            # Diagnostic geometry only. Exclude privileged IDs from observations.
            if target_mask.dtype != bool or target_mask.shape != shape:
                raise ValueError('Target mask must match ray grid')
            target_mask[:] = (ids == self.vial).reshape(shape)
        mask = (ids<0) | (m.geom_group[ids]!=0)
        if name == 'hand_tof':
            zones = np.zeros(len(ids),dtype=[('mm','<u2'),('sigma','<u2'),('count','u1'),('status','u1')])
            # DS14879 Rev 9 table 22. Precision profile only. Check the
            # outbound path independently of the receiver's first hit.
            ok = ~mask & np.isfinite(dist) & (dist >= .050)
            if ok.any():
                tx = d.site('hand_tof_tx').xpos
                outgoing = c.xpos - tx + rays[ok]*dist[ok, None]
                lengths = np.linalg.norm(outgoing, axis=1)
                first = np.full(len(lengths), -1., dtype=float)
                blockers = np.full(len(lengths), -1, dtype=np.int32)
                mj.mj_multiRay(m, d, tx, (outgoing/lengths[:, None]).ravel(),
                               np.array([1,1,1,0,0,0],np.uint8), True, -1,
                               blockers, first, None, len(lengths), 3.01)
                ok[ok] = ((blockers == ids[ok]) & np.isfinite(first)
                          & (np.abs(first-lengths) <= 1e-6))
            zones['mm'][ok] = np.rint(1000*dist[ok])
            zones['sigma'][ok], zones['count'][ok], zones['status'][ok] = 1,1,5
            return zones.reshape(shape)
        if name == 'hand_thermal':
            return np.where(mask,-32768,self.temp[ids]).reshape(shape).astype('<i2')
        def optical(image):
            if self.conditions is not None:
                world = origin + rays*np.maximum(dist,0)[:,None]
                image = self.conditions.render(image, name, d.time, world, rays)
            return image, mask.reshape(shape)

        if name == 'oh4_rgb':
            # Ideal diffuse scene colors, without sensor noise or lighting model.
            rgb = self.rgb[ids]
            rgb[ids<0] = 0
            if self.texture:
                table = ids == self.table
                xy = origin[:2]+rays[table,:2]*dist[table,None]
                x,y = np.floor(xy/.004).astype(np.int64).T
                rgb[table] = (45+((x*73856093 ^ y*19349663)%170))[:,None]
            return optical(rgb.reshape(*shape,3))
        gray = self.gray[ids]
        gray[ids<0] = 0
        if self.texture:
            table = ids==self.table
            xy = origin[:2]+rays[table,:2]*dist[table,None]
            x,y = np.floor(xy/.004).astype(np.int64).T
            gray[table] = 45+((x*73856093 ^ y*19349663)%170)
        return optical(gray.reshape(shape).astype('u1'))

    def run(self, duration_us, advance, consume, *, dynamic_imu=False):
        """advance(plant, elapsed_us) updates one shared scene. consume runs synchronously."""
        p = self.plant
        inertia = WristInertia(p.model, h4=self.h4) if dynamic_imu else None
        poses, masks, states = [], {}, {}
        surfaces = SurfaceHistory() if self.h4 else None
        self.events = []
        # H4 keeps the same settling period for matched physics comparisons.
        # Two real subpage periods in the physics plant. Recorded feedback
        # has no prehistory, so never synthesize pages for replay.
        self.preroll_us = 125000 if dynamic_imu and self.wrist_lens else 0
        self.raw = {}
        hand_masks = []
        exposure = Exposure(self, self.wrist_lens) if self.wrist_lens else None
        wrist_us = round(self.wrist_lens.exposure_ms * 1000) if exposure else 50
        def chunks():
            events = {}
            end = duration_us + self.preroll_us
            for kind,hz in [(HAND_IMAGE,30),(THERMAL,16),(RANGE_L9,15),('pair',self.rate)]:
                if self.h4 and kind == THERMAL:
                    continue
                offset = 0 if kind == THERMAL else self.preroll_us
                if self.preroll_us and kind == THERMAL:
                    # Phase the second chess page to the first stereo midpoint.
                    # Subsequent pages still free-run at 16 Hz.
                    offset = 1000000//self.rate
                # Start local visual and range samples on the first stereo
                # trigger, preserving their independent 30 and 15 Hz periods.
                if self.preroll_us and kind in (HAND_IMAGE, RANGE_L9):
                    for j in range(duration_us*hz//1000000 + 1):
                        ready = offset + (hz + j*self.rate)*1000000//(self.rate*hz)
                        if ready <= end:
                            events.setdefault(ready-600,[]).append((kind,j))
                else:
                    for j in range((end-offset)*hz//1000000):
                        ready = offset + (j+1)*1000000//hz
                        events.setdefault(ready-600,[]).append((kind,j))
            wire = []
            seq = 0
            overhead_seq = 0
            delivery = {t+600 for t,kinds in events.items() if any(k=='pair' for k,_ in kinds)}
            # Independent nominal 416 Hz clock. Never sample an extra gyro
            # reading just because a camera frame arrived or USB delivered it.
            ticks = ({j*1000000//416 for j in range(end*416//1000000+1)}
                     if inertia is not None else set())
            latest, history = {}, []
            for t in sorted(set(range(0,end+1,4000)) | events.keys() | delivery | ticks):
                action = advance(p,t)
                mj.mj_forward(p.model,p.data)
                now = 200000+t
                hw = p.read_sensors()
                if t in ticks:
                    latest = inertia.sample(now, hw)
                    history.append((now, *hw['trial_wrist_accel_sensor'],
                                    *hw['trial_wrist_gyro_sensor']))
                    if latest:
                        latest.update({k:v for k,v in hw.items() if k.startswith('trial_wrist_')})
                hw = {k:v for k,v in hw.items() if not k.startswith('trial_wrist_')}
                if latest and 0 <= now-latest['trial_wrist_imu_us'] < 2404:
                    hw.update(latest)
                    hw['trial_wrist_imu_age_us'] = now-latest['trial_wrist_imu_us']
                # Use sampled joint positions. Simulator ground truth is an
                # independent consistency check, never the fallback estimate.
                wrist, tcp = feedback_frames_mm(hw)
                if (not np.allclose(wrist, transform(p.data.body('j7_tool')), atol=1e-6, rtol=0)
                        or not np.allclose(tcp, transform(p.data.site('tcp_site')), atol=1e-6, rtol=0)
                        or not np.allclose(tcp[:3, 3], np.asarray(hw['tcp_pos'])*1000,
                                           atol=1e-6, rtol=0)):
                    raise ValueError('Fusion v22 wrist or TCP frame mismatch')
                poses.append((now,wrist))
                if t in delivery:
                    yield b''.join(wire)
                    self.raw = {}
                    wire.clear()
                    poses[:] = [row for row in poses if row[0] >= now-160000]
                for kind,j in events.get(t,[]):
                    self.events.append((now,kind))
                    if kind=='pair':
                        key = f'42-1-{j+1}'
                        # Align color with the 15 Hz ToF opportunity in physics.
                        if 'rgb' in self.cal and j % (self.rate // 15) == 0:
                            image, _ = self.cast('oh4_rgb')
                            overhead_seq += 1
                            self.events.append((now,OH4_RGB))
                            wire.append(encode(Record(OH4_RGB,3,42,1,overhead_seq,0,now,50,
                                                      self.cal['revision'],image[120:360,160:480].tobytes())))
                        for eye,name in enumerate(('overhead_cam','overhead_right_cam'),1):
                            img, mask = self.cast(name)
                            if eye==1:
                                masks[key] = mask
                            overhead_seq += 1
                            wire.append(encode(Record(eye,self.flags,42,1,overhead_seq,j+1,now,50,self.cal['revision'],img.tobytes())))
                        if inertia is not None:
                            hw['trial_wrist_samples_us_accel_gyro'] = np.asarray(history).reshape(-1,7)
                            history.clear()
                        states[key] = (now,hw,np.array(action,copy=True))
                    else:
                        seq += 1
                        if kind==HAND_IMAGE:
                            hand_masks.append(f'hand-43-7-{seq}')
                            img,masks[hand_masks[-1]] = (exposure.capture(midpoint=True) if exposure
                                                         else self.cast('wrist_cam'))
                            if 'wrist_us' in self.raw:
                                for key in list(self.raw):
                                    if key.startswith('wrist_'):
                                        self.raw['previous_'+key] = self.raw.pop(key)
                            self.raw['wrist_mono8'] = img
                            self.raw['wrist_mask'] = masks[f'hand-43-7-{seq}']
                            payload = img.tobytes()
                        elif kind==THERMAL:
                            heat = self.cast('hand_thermal')
                            page = heat[np.indices(heat.shape).sum(axis=0)%2==j%2]
                            self.raw['thermal_'+str(j%2)+'_centiC'] = page
                            payload = bytes([j%2])+page.tobytes()
                        else:
                            zones = self.cast('hand_tof')
                            for field in zones.dtype.names:
                                self.raw['tof_'+field] = zones[field]
                            payload = zones.tobytes()
                        source = {HAND_IMAGE:'wrist',THERMAL:'thermal_'+str(j%2),RANGE_L9:'tof'}[kind]
                        self.raw[source+'_us'] = now
                        if 'trial_wrist_imu_us' in hw:
                            self.raw[source+'_imu_us'] = hw['trial_wrist_imu_us']
                            self.raw[source+'_imu_age_us'] = hw['trial_wrist_imu_age_us']
                            optic = {HAND_IMAGE:'wrist_cam', RANGE_L9:'hand_tof',
                                     THERMAL:'hand_thermal'}[kind]
                            self.raw[source+'_specific_force_ring_m_s2'] = hw[
                                'trial_wrist_'+optic+'_specific_force_m_s2']
                            self.raw[source+'_gyro_ring_rad_s'] = hw['trial_wrist_gyro']
                            self.raw[source+'_gyro_interval_us'] = hw['trial_wrist_gyro_interval_us']
                        self.raw[source+'_base_from_wrist_mm'] = poses[-1][1]
                        self.raw[source+'_sequence'] = seq
                        self.raw[source+'_exposure_us'] = wrist_us if kind==HAND_IMAGE else 1000
                        flags = 7 if kind==HAND_IMAGE and img.shape==(800,1280) else 3
                        wire.append(encode(Record(kind,flags,43,7,seq,0,now+5000,
                                                  wrist_us if kind==HAND_IMAGE else 1000,self.cal["hand"]["revision"],payload)))
        def output(key,record):
            now,hw,action = states.pop(key)
            feed = None
            if 'hand_rejection' in record:
                raise ValueError(record['hand_rejection'])
            required = ('hand_mono8','range_observed_base_mm')
            if 'rgb' in self.cal:
                record['rgb_required'] = True
                required += ('overhead_rgb8',)
            if not self.h4:
                required += ('thermal_0_raw_C','thermal_1_raw_C')
            if all(k in record for k in required) and (not self.h4 or (
                    record.get('hand_feedback_available') and not record['scene_hand_veto']
                    and (record['snapshot_complete'] or record['policy_local_only']))):
                state = np.array([[*np.rad2deg(hw['q']),hw['grip_opening_mm']]],np.float32)
                names = ['observation.state',*('observation.images.'+n for n in CAMERAS),*features(record)]
                if 'rgb' in self.cal:
                    names.append('observation.images.oh4_rgb')
                feed = vision_feed(record,state,names)
            record.update({'raw_event_'+k:v for k,v in self.raw.items()})
            if (wrist_tof := self.raw.get('tof_base_from_wrist_mm')) is not None and (
                    self.raw['tof_us'] == record.get('range_observed_us') == now):
                sensor = wrist_tof @ self.cal['range']['wrist_from_sensor']
                valid = ((self.raw['tof_count']==1) & (self.raw['tof_status']==5)
                         & (self.raw['tof_sigma']<=2))
                screen = table_bias_screen(record['base_mm'],
                                           record['range_observed_base_mm'][valid],sensor[:3,3])
                record.update(screen or {})
            if self.h4:
                tool = np.array(hw['controller_tcp_m'], dtype=float, copy=True)
                tool[:3,3] *= 1000
                record['scene_tool_surfaces'] = tool_surfaces(record, tool, now)
                record.update(surfaces.from_snapshot(record, tool[:3, 3], now))
            record['workbench_calibration_sha256'] = calibration_hash(self.cal)
            consume(now,hw,action,record,feed)
            masks.pop(key)
            # 30 Hz hand images and a 150 ms scene history.
            while len(hand_masks)>6:
                del masks[hand_masks.pop(0)]
        return reconstruct(chunks(),self.cal,lambda epoch: list(poses) if epoch=='1' else [],masks,output)


def replay(frames, consume, width=640, *, wrist_profile='standard', rgb_oh4=False):
    """Interpolate recorded feedback. Action targets are labels only."""
    if not frames or any(f.get('fusion_source_state', FORK_STATE) != FORK_STATE for f in frames):
        raise ValueError('Expected nonempty Fusion v22 feedback')
    p = vision_plant(wrist_profile, rgb_oh4=rgb_oh4)
    # Kinematic playback holds the workpieces fixed and masks the moving robot.
    bench = Workbench(p,width,residual_mm_s=0,wrist_profile=wrist_profile)
    times = np.rint(np.array([f['ts'] for f in frames])*1e6)
    times -= times[0]
    obs = np.asarray([f['obs_state'] for f in frames],float)
    if (len(times)<2 or not np.isfinite(times).all() or np.any(np.diff(times)<=0)
            or obs.shape!=(len(times),8) or not np.isfinite(obs).all()
            or np.any((obs[:,7]<0)|(obs[:,7]>40))):
        raise ValueError('Need monotonic timed seven-axis and jaw feedback')
    def advance(p,t):
        i = min(len(times)-2,np.searchsorted(times,t,side='right')-1)
        slope = (obs[i+1]-obs[i])/(times[i+1]-times[i])
        q = obs[i]+slope*(t-times[i])
        p.data.time = t/1e6
        p.data.qpos[p._qpos_adr] = np.deg2rad(q[:7])
        p.data.qvel[p._dof_adr] = np.deg2rad(slope[:7]*1e6)
        p.data.qpos[[p._grip_l_qadr,p._grip_r_qadr]] = (40-q[7])/2000
        if bench.wrist_lens:
            p.data.qvel[p.model.jnt_dofadr[[p._grip_l_jnt, p._grip_r_jnt]]] = -slope[7]*500
        p.data.ctrl[:7] = np.deg2rad(q[:7])
        p.data.ctrl[p._grip_l_act] = (40-q[7])/2000
        f = frames[i+int(t==times[-1])]
        return [*f['action_deg'],f['action_grip_mm']]
    bench.run(int(times[-1]),advance,consume)
    return bench


def physics(consume, duration_us=150000, width=640, *, wrist_profile='standard', rgb_oh4=False):
    """Drive the existing eight actuators and let MuJoCo solve contacts and gravity."""
    from teleop_record import compute_workbench_pick_place_waypoints
    p = vision_plant(wrist_profile, rgb_oh4=rgb_oh4)
    (start,opening),(goal,_) = compute_workbench_pick_place_waypoints()[1:3]
    p.data.qpos[p._qpos_adr] = np.deg2rad(start)
    bench = Workbench(p,width,wrist_profile=wrist_profile)
    base_dt = p.model.opt.timestep
    def advance(p,t):
        # Integrate to the actual sampling instant, including fractional steps.
        target = np.asarray(start)+(np.asarray(goal)-start)*(max(0, t-bench.preroll_us)/1e6)
        p.data.ctrl[:7] = np.deg2rad(target)
        p.data.ctrl[p._grip_l_act] = .0005*(40-opening)
        try:
            while t/1e6-p.data.time>1e-10:
                p.model.opt.timestep = min(base_dt,t/1e6-p.data.time)
                mj.mj_step(p.model,p.data)
        finally:
            p.model.opt.timestep = base_dt
        return [*target,opening]
    bench.run(duration_us,advance,consume,dynamic_imu=True)
    return bench


def calibration_hash(cal):
    payload = json.dumps(cal, sort_keys=True, allow_nan=False, separators=(',', ':'),
                         default=lambda value: value.tolist())
    return hashlib.sha256(payload.encode()).hexdigest()


def export_episode(directory, frames=None, *, wrist_profile='standard', rgb_oh4=False):
    """One time-indexed file per stereo pair. Never authorize robot actions."""
    directory.mkdir(parents=True,exist_ok=False)
    mode = 'physics' if frames is None else 'fixed_objects_feedback_replay'
    def save(t,hw,action,r,feed):
        values = {'observation.'+k:np.asarray(v) for k,v in hw.items()
                  if frames is None or not k.startswith(('actuator_effort', 'actuator_target',
                                                         'imu_upper_arm_accel', 'trial_wrist_'))}
        values['observation.state'] = np.array([*np.rad2deg(hw['q']),hw['grip_opening_mm']],np.float32)
        values['action'] = action.astype(np.float32)
        values['simulation'] = mode
        values['fusion_source_state'] = FORK_STATE
        values['time_us'] = t
        values['has_all_tensors'] = feed is not None
        for k,v in r.items():
            if np.asarray(v).dtype.kind in 'biufUS':
                values['sensor.'+k] = v
        if feed:
            for k,v in feed.items():
                if k.startswith('observation.vision.'):
                    values[k] = v[0]
        np.savez_compressed(directory/f'{t}.npz',**values)
        print(t,'points',int(np.isfinite(r['base_mm'][...,2]).sum()),
              'inputs',len(feed or {}),'snapshot',r['snapshot_complete'])
    bench = (physics(save,wrist_profile=wrist_profile,rgb_oh4=rgb_oh4) if frames is None
             else replay(frames,save,wrist_profile=wrist_profile,rgb_oh4=rgb_oh4))
    manifest = dict(simulation=mode, calibration=bench.cal, events=bench.events,
                    thermal_preroll_us=0 if bench.h4 else bench.preroll_us,
                    settling_us=bench.preroll_us,
                    fusion_source_state=FORK_STATE,
                    feedback_origin=('simulated' if frames is None else
                                     'declared_v22' if all('fusion_source_state' in f for f in frames)
                                     else 'unverified_joint_reprojection'),
                    wrist_profile=wrist_profile, sensor_physics=bench.plant.sensor_physics,
                    hardware_qualified=False, motion_authorized=False)
    (directory/'episode.json').write_text(json.dumps(manifest,default=lambda a:a.tolist(),indent=2))


def learning_samples(directory):
    """Yield simulated observations and action labels. Preserve partial observations."""
    from vision_inputs import images
    manifest = json.loads((directory/'episode.json').read_text())
    cal = manifest['calibration']
    identity = calibration_hash(cal)
    profile = manifest['wrist_profile']
    expected = FOLDS[profile].revision if profile in FOLDS else WRIST_PROFILES[profile][0]
    overhead = 5 if 'rgb' in cal and oblique(profile) else (4 if oblique(profile) else 3)
    if (cal['hand']['revision'] != expected or cal['revision'] != overhead):
        raise ValueError('Simulation profile and calibration disagree')
    lens = cal['hand'].get('camera', {}).get('simulated_lens')
    if profile in CLOSE_FOCUS:
        if lens != dict(**vars(Lens(CLOSE_FOCUS[profile][1])), focal_mm=2.1,
                        timestamp='midpoint', motion='constant_velocity'):
            raise ValueError('Simulation profile and lens disagree')
    elif lens is not None:
        raise ValueError('Unexpected simulated lens')
    for path in sorted(directory.glob('*.npz'),key=lambda f:int(f.stem)):
        with np.load(path,allow_pickle=False) as data:
            if ('sensor.workbench_calibration_sha256' not in data or
                    data['sensor.workbench_calibration_sha256'].item() != identity):
                raise ValueError(f'Missing or mismatched simulation calibration in {path.name}')
            sample = {k:data[k] for k in data.files if k.startswith('observation.') or
                      k in ('time_us','action','has_all_tensors','simulation','sensor.snapshot_json','sensor.timing_json',
                            'sensor.snapshot_complete','sensor.aux_sources_json','sensor.overhead_identity')}
            sample.update(calibration_sha256=identity, wrist_profile=profile,
                          hand_revision=expected, overhead_revision=cal['revision'])
            for name,src in CAMERAS.items():
                if 'sensor.'+src in data:
                    sample.update(images({src:data['sensor.'+src]},['observation.images.'+name]))
            if overhead == 5 and 'sensor.overhead_rgb8' in data:
                sample.update(images({'overhead_rgb8':data['sensor.overhead_rgb8']},
                                     ['observation.images.oh4_rgb']))
            elif overhead == 5 and sample['has_all_tensors']:
                raise ValueError('Missing OH4 image in complete sample')
            for key in data.files:
                if key.startswith('sensor.raw_event_'):
                    sample['observation.event.'+key.removeprefix('sensor.raw_event_')] = data[key]
                if key.startswith('sensor.scene_'):
                    # Keep acquisition ages, sequence, conflict map and motion bounds
                    # with the historical geometry, outside policy inputs.
                    sample['observation.history.'+key.removeprefix('sensor.scene_')] = data[key]
                if key.startswith('sensor.async_thermal_'):
                    sample['observation.history.'+key.removeprefix('sensor.async_')] = data[key]
            for k in ('overhead_rgb8','rgb_source','rgb_window_us','rgb_nearest_stereo_index',
                      'range_raw_residual_mm','range_raw_support_base_mm','range_reciprocal',
                      'range_plane_used','range_plane_count','stereo_plane_coefficients','stereo_plane_interior',
                      'base_mm','confidence','range_observed_base_mm','range_status','range_sigma_mm',
                      'range_target_count','thermal_0_raw_C','thermal_1_raw_C','scene_jaw_mask','hand_jaw_mask'):
                if 'sensor.'+k in data:
                    sample['observation.raw.'+k] = data['sensor.'+k]
            # Preserve the host's sparse associations even if a different
            # modality fails the synchronous snapshot gate. Never promote
            # these to policy tensors or reproject an old wrist image.
            if 'sensor.scene_hand_veto' in data and not data['sensor.scene_hand_veto'].item():
                for k in ('reference_us','hand_us','base_from_hand_camera',
                          'hand_stereo_index','hand_range_index','hand_range_z_mm',
                          'hand_feedback_available','hand_range_without_stereo',
                          'range_observed_us','range_usable','range_disagreement',
                          'range_residual_mm','range_support_base_mm'):
                    if 'sensor.'+k in data:
                        sample['observation.registration.'+k] = data['sensor.'+k]
            yield sample


if __name__ == '__main__':
    from teleop_record import compute_workbench_pick_place_waypoints
    a,b = compute_workbench_pick_place_waypoints()[1:3]
    def show(t,hw,action,r,feed):
        print(t, hw['encoder_counts'],np.isfinite(r['base_mm'][...,2]).sum(),
              'inputs',len(feed or {}),flush=True)
    print(replay([dict(ts=i*.15,obs_state=[*q,g],action_deg=b[0],action_grip_mm=b[1])
                  for i,(q,g) in enumerate((a,b))],show).visibility)
