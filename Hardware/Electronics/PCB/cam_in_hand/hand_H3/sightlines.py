"""H3 / saved Fusion fork v22. Geometric occlusion and FOV bounds, millimetres.
Run via the project Python with an output directory outside the checkout.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[5]
MESH = ROOT / 'Control/ros2/armothy_bringup/meshes/fusion_fork_v22'
# J7 local coordinates (X, -Y forward, Z). STEP rear face is station zero.
# DS14879 Rev 9 Fig 23. Package +X points up after the 90 degree PCB rotation.
PORTS = {'camera': (0, 15.09, 43.514), 'thermal': (-30.759145, 13.095, -30.759145),
         'tof_tx': (30.759145, 6.235, -30.759145 + 2.950),
         'tof_rx': (30.759145, 6.235, -30.759145 - 4.216)}


def meshes():
    manifest = json.loads((MESH / 'manifest.json').read_text())
    if (manifest['lineage'] != 'urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'
            or manifest['version'] != 22 or manifest['units'] != 'mm'):
        raise ValueError('Expected canonical v22 in mm')
    out = {}
    for key in ('Jaw_Left', 'Jaw_Right', 'Faceplate', 'Gripper_Housing'):
        entry, = [m for m in manifest['meshes'] if m['occurrence'].startswith('Grip:1+')
                  and key in m['occurrence']]
        triangles = np.fromfile(MESH / (entry['key']+'.stl'), offset=84,
                                dtype='3f4,(3,3)f4,u2')['f1'].astype(float)
        triangles[:, :, 1] *= -1
        out[key] = triangles
    return out


def pose(parts, opening):
    if not 0 <= opening <= 40:
        raise ValueError('Jaw command outside nominal stroke')
    shift = 20 - opening/2
    return {**parts, 'Jaw_Left': parts['Jaw_Left'] + [shift, 0, 0],
            'Jaw_Right': parts['Jaw_Right'] - [shift, 0, 0]}


def blocked(origin, targets, triangles):
    """Two-sided segment hits, excluding triangles behind either endpoint."""
    low, high = sorted((origin[1], targets[0, 1]))
    tri = triangles[(triangles[:, :, 1].max(1) >= low) &
                    (triangles[:, :, 1].min(1) <= high)]
    a, b, c = tri.transpose(1, 0, 2)
    ab, ac, offset = b-a, c-a, origin-a
    direction = targets-origin
    normal = np.cross(ab, ac)
    det = np.einsum('ij,kj->ik', direction, normal)
    parallel = abs(det) < 1e-10
    det[parallel] = 1
    u = np.einsum('ij,kj->ik', direction, np.cross(offset, ac)) / det
    v = np.einsum('ij,kj->ik', direction, np.cross(ab, offset)) / det
    t = -np.sum(normal*offset, axis=1) / det
    return np.any(~parallel & (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
                  & (t > 0) & (t < 1), axis=1)


def patch(depth):
    # A fixed 20 x 20 mm diagnostic patch. Points inside fingers are occluded.
    return np.array([(x, depth, z) for z in range(10, -11, -2)
                     for x in range(-10, 11, 2)])


def envelope(station, depth, thermal=(55, 35)):
    """Optimistic outer cones through nominal rectangular FOV corners.

    Melexis MLX90640 table 15, ST VL53L9CX table 3. Normal axes only.
    The receiver is the collector. No camera FOV assumed.
    """
    def cone(name, angles):
        rays = patch(depth) - np.array(PORTS[name]) - [0, station, 0]
        slope = np.linalg.norm(np.tan(np.deg2rad(angles)/2))
        return np.linalg.norm(rays[:, [0, 2]], axis=1) <= rays[:, 1]*slope
    return cone('thermal', thermal) & cone('tof_rx', (55, 42))


def evaluate(parts, station, opening, depth):
    targets = patch(depth)
    obstacles = np.concatenate(list(pose(parts, opening).values()))
    masks = {name: ~blocked(np.array(port)+[0, station, 0], targets, obstacles)
             for name, port in PORTS.items()}
    masks['common'] = np.logical_and.reduce(list(masks.values()))
    return masks


def trial_aim(station, depth, degrees, thermal_half=17.5):
    """Ideal inward chief rays at fixed port locations, no mechanical tilt model.
    Inscribed cones avoid relying on detector roll. Report required lens half-angle.
    Applying the same cone to both ToF samples is a sensitivity test only.
    """
    masks = []
    for name, port in PORTS.items():
        x, _, z = port
        a = np.deg2rad(degrees)
        axis = np.array([-x, 0, -z])*np.sin(a)/np.hypot(x, z) + [0, np.cos(a), 0]
        rays = patch(depth) - np.array(port) - [0, station, 0]
        cos = np.sum(rays*axis, axis=1)/np.linalg.norm(rays, axis=1)
        angles = np.rad2deg(np.arccos(np.clip(cos, -1, 1)))
        if name == 'camera':
            required = angles.max()
        else:
            masks.append(angles <= (thermal_half if name == 'thermal' else 21))
    return np.logical_and.reduce(masks), required


def flat_screen(parts, station, depth):
    """Open jaws, package axes and nominal rectangular fields. No distortion calibration.

    The alternate L7 uses DS13865 Fig 21 top view with the same package center,
    board rotation and assumed solder standoff. Only geometry, no range guarantee.
    """
    targets = patch(depth)
    obstacles = np.concatenate(list(parts.values()))

    def rays(port):
        return targets - np.array(port) - [0, station, 0]

    def clear(port):
        return ~blocked(np.array(port)+[0, station, 0], targets, obstacles)

    def rect(port, angles, roll):
        x, y, z = rays(port).T
        a = np.deg2rad(roll)
        h, v = np.tan(np.deg2rad(angles)/2)
        return ((np.abs(x*np.cos(a)+z*np.sin(a)) <= h*y)
                & (np.abs(z*np.cos(a)-x*np.sin(a)) <= v*y))

    cam, thermal = PORTS['camera'], PORTS['thermal']
    x, y, z = rays(cam).T
    r = np.hypot(x, z)
    # CIL914 nominal equidistant projection on 1280 x 800 at 3 um.
    # This is a different lens trial from the 65 degree workbench pinhole.
    scale = 1.4*np.arctan2(r, y)/r
    image = clear(cam) & (np.abs(scale*x) <= 1.92) & (np.abs(scale*z) <= 1.2)
    rx, tx = PORTS['tof_rx'], PORTS['tof_tx']
    l9 = (clear(rx) & clear(tx) & rect(rx, (55, 42), 90)
          & (np.linalg.norm(rays(rx), axis=1) >= 50))
    # Fig 21: right port 1.250 - 0.330 from right edge, 4 mm spacing.
    # Test square coverage from both centers, using the 0.100 mm offset.
    port_a = (30.759145+0.1, 1.595+1.6, -30.759145-1.72)
    port_b = (30.759145+0.1, 1.595+1.6, -30.759145+2.28)
    l7 = (clear(port_a) & clear(port_b) & rect(port_a, (60, 60), 90)
          & rect(port_b, (60, 60), 90))
    bab = clear(thermal) & rect(thermal, (55, 35), 45)
    baa = clear(thermal) & rect(thermal, (110, 75), 45)
    return [image, bab, baa, l9, l7, image & bab & l9, image & baa & l9, image & baa & l7]


def main(out):
    parts = meshes()
    out.mkdir(exist_ok=True, parents=True)
    tri = np.array([[[-1, 2, -1], [1, 2, -1], [0, 2, 1]]], float)
    for face in (tri, tri[:, ::-1]):
        assert blocked(np.zeros(3), np.array([[0, 4, 0], [4, 4, 0]]), face).tolist() == [True, False]
        assert not blocked(np.zeros(3), np.array([[0, 1, 0]]), face).any()
    for key, p in parts.items():
        radius = max(np.linalg.norm(pose(parts, gap)[key][:, :, [0, 2]], axis=2).max()
                     for gap in (0, 40))
        print(key, 'maximum swept radius', round(radius, 4), 'forward', p[:,:,1].min(), p[:,:,1].max())
    with (out/'flat.csv').open('w', newline='') as flat:
        writer = csv.writer(flat)
        writer.writerow(['station', 'target', 'CIL914', 'BAB', 'BAA', 'L9', 'L7',
                         'camera_BAB_L9', 'camera_BAA_L9', 'camera_BAA_L7'])
        for station in range(32, 65):
            for depth in (100, 115, 150, station+215.09):
                writer.writerow([station, depth, *[v.sum() for v in flat_screen(parts, station, depth)]])
    with (out/'aim.csv').open('w', newline='') as aim:
        writer = csv.writer(aim)
        writer.writerow(['station', 'tilt_deg', 'depth', 'clear_and_in_cones_BAB',
                         'clear_and_in_cones_BAA', 'camera_full_angle_required_deg'])
        for station in (38, 45, 50, 55, 60, 64):
            for depth in (100, 115, 150, station+215.09):
                clear = evaluate(parts, station, 40, depth)['common']
                for tilt in range(46):
                    fov, half = trial_aim(station, depth, tilt)
                    wide, _ = trial_aim(station, depth, tilt, 37.5)
                    writer.writerow([station, tilt, depth, (clear & fov).sum(),
                                     (clear & wide).sum(), round(2*half, 3)])
    with (out/'visibility.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['rear_station_mm', 'jaw_command_mm', 'target_station_mm',
                         *PORTS, 'common', 'common_center', 'upper_bound_BAB',
                         'upper_bound_BAA', 'center_possible_BAB'])
        for station in (32, 35, 38, 45, 50, 55, 64):
            for depth in (100, 115, 150, station+215.09):
                nominal = envelope(station, depth)
                wide = envelope(station, depth, (110, 75))
                for opening in range(41):
                    masks = evaluate(parts, station, opening, depth)
                    writer.writerow([station, opening, depth, *[v.sum() for v in masks.values()],
                                     int(masks['common'][60]), (masks['common'] & nominal).sum(),
                                     (masks['common'] & wide).sum(), int(masks['common'][60] and nominal[60])])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    main(parser.parse_args().output)
