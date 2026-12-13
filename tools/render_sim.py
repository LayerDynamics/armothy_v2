#!/usr/bin/env python3
"""Render the maintained MuJoCo scene for visual regression inspection."""
import argparse
from pathlib import Path
import mujoco
from PIL import Image

parser = argparse.ArgumentParser()
parser.add_argument('--model', type=Path, default=Path(__file__).resolve().parents[1] / 'Control/ros2/armothy_bringup/sim/armothy_ur_coaxial_6dof.xml')
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--joints-deg', type=float, nargs=6, default=[0] * 6)
args = parser.parse_args()
model = mujoco.MjModel.from_xml_path(str(args.model))
data = mujoco.MjData(model)
import math
for name, angle in zip(('j1_yaw', 'j2_pitch', 'j3_pitch', 'j4_pitch', 'j5_yaw', 'j6_roll'), args.joints_deg):
    data.qpos[model.joint(name).qposadr[0]] = math.radians(angle)
model.vis.headlight.ambient[:] = [0.55, 0.55, 0.55]
model.vis.headlight.diffuse[:] = [0.8, 0.8, 0.8]
mujoco.mj_forward(model, data)
camera = mujoco.MjvCamera()
camera.lookat[:] = [0, 0, 0.4]
camera.distance = 1.35
camera.azimuth = 135
camera.elevation = -15
with mujoco.Renderer(model, height=480, width=640) as renderer:
    renderer.update_scene(data, camera=camera)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(renderer.render()).save(args.output)
print(f'Rendered {model.nmesh} meshes, {model.njnt} joints to {args.output}')
