"""Offline geometric screening of H3 optics. Does not simulate focus or authorize motion."""
import argparse
import csv
from pathlib import Path

import cv2
import numpy as np

from teleop_record import compute_workbench_pick_place_waypoints
from workbench_vision import MuJoCoPlant, Workbench, WRIST_PROFILES, transform


def silhouette_margin(plant, camera):
    """Minimum frame margin as fraction of height/width over sampled cylinder rims."""
    geom = plant.model.geom("vial_red_geom")
    radius, half = geom.size[:2]
    phase = np.arange(360)*np.pi/180
    rim = np.column_stack([radius*np.cos(phase),radius*np.sin(phase),np.full(360,half)])
    local = np.vstack([rim, rim*[1,1,-1]])
    obj = plant.data.geom(geom.id)
    points = 1000*(obj.xpos + np.einsum('ij,nj->ni',obj.xmat.reshape(3,3),local))
    pose = transform(plant.data.body("j7_tool")) @ camera["wrist_from_sensor"]
    xyz = np.einsum('ni,ij->nj',points-pose[:3,3],pose[:3,:3])
    if not np.isfinite(xyz).all():
        raise ValueError('Nonfinite cylinder projection')
    if np.any(xyz[:,2] <= 0):
        return -np.inf
    project = cv2.fisheye.projectPoints if camera["projection"] == 'fisheye' else cv2.projectPoints
    uv = project(xyz[:,None,:].copy(),np.zeros(3),np.zeros(3),
                 np.array(camera['K'],float),np.array(camera['D'],float))[0].reshape(-1,2)
    unit = (uv + .5)/camera["size"]
    return min(unit.min(),1-unit.max())


def screen(dest):
    dest.mkdir(parents=True,exist_ok=False)
    p = MuJoCoPlant(0,0,model_name="workbench", oblique_oh3=False, rgb_oh4=False, h4_geometry=False)
    trials = {}
    for profile in WRIST_PROFILES:
        w = Workbench(p,wrist_profile=profile)
        # Sample equal numbers of horizontal rays for each native mode.
        step = w.rays['wrist_cam'].shape[1]//320
        w.rays['wrist_cam'] = w.rays['wrist_cam'][::step,::step].copy()
        w.wrist_support = w.wrist_support[::step,::step].copy()
        trials[profile] = w
    a,b = [np.array(q) for q,_ in compute_workbench_pick_place_waypoints()[1:3]]
    joint = p.data.joint('vial_red_free')
    start = joint.qpos[:3].copy()
    with (dest/'coverage.csv').open('w',newline='') as file:
        log = csv.writer(file)
        log.writerow(['x_offset_mm','y_offset_mm','step','gap_mm','profile','hits','rays','rim_margin_fraction'])
        for run,(dx,dy) in enumerate([(0,0),(-5,0),(5,0),(0,-10),(0,10)]):
            joint.qpos[:3] = start + np.array([dx,dy,0])/1000
            for i in range(41):
                q = a+(b-a)*min(i/30,1)
                gap = 40-max(0,i-30)*1.2
                p.set_preview_feedback([*q,gap])
                canvas = np.full((452,1240,3),(32,24,17),np.uint8)
                def label(x,y,msg,color=(238,236,225)):
                    cv2.putText(canvas,msg,(x,y),0,.53,color,1,cv2.LINE_AA)
                label(16,27,f'H3   /   MuJoCo v22   /   vial offset ({dx:+}, {dy:+}) mm   /   jaw gap {gap:.1f} mm   /   fixed target, geometric trial')
                for j,(name,w) in enumerate(trials.items()):
                    hits = np.empty(w.wrist_support.shape,bool)
                    image,_ = w.cast('wrist_cam',target_mask=hits)
                    margin = silhouette_margin(p,w.cal['hand']['camera'])
                    log.writerow([dx,dy,i,gap,name,hits.sum(),hits.size,margin])
                    rgb = cv2.cvtColor(image,cv2.COLOR_GRAY2BGR)
                    rgb[hits] = (67,187,250)
                    if j:
                        rgb = np.rot90(rgb,-1)
                    h,wd = rgb.shape[:2]
                    x = j*248
                    scale = min(240/wd,308/h)
                    dw,dh = round(wd*scale),round(h*scale)
                    left = x+(248-dw)//2
                    top = 58+(308-dh)//2
                    canvas[top:top+dh,left:left+dw] = cv2.resize(rgb,(dw,dh))
                    label(x+12,52,name)
                    label(x+12,390,f'{100*hits.mean():.2f}% target pixels')
                    caption = f'Rim margin {100*margin:+.1f}%' if np.isfinite(margin) else 'Rim behind camera'
                    label(x+12,416,caption,(100,210,135) if margin>=0 else (100,140,255))
                label(16,442,'Orange = first ray hit on vial. Negative rim margin = target clipped. Positive margin does not rule out occlusion.')
                cv2.imwrite(str(dest/f'{run*41+i:03}.png'),canvas)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('directory',type=Path)
    screen(parser.parse_args().directory)
