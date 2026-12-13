"""FreeCAD Python: export the populated KiCad H3 STEP as J7-relative visual groups."""
import FreeCAD
import Part
import hashlib
from pathlib import Path
import struct
import sys

def export(step):
    root = Path(__file__).resolve().parents[1]
    dest = root/'Control/ros2/armothy_bringup/meshes/vision'
    board = root/'Hardware/Electronics/PCB/cam_in_hand/hand_H3/Armothy_Hand.kicad_pcb'
    # Solid order is specific to this export. Reinspect before changing either hash.
    if (hashlib.sha256(step.read_bytes()).hexdigest() !=
            '7768992c97c0fcf5a3b9a8766c9760077945692e697d8f860d60cb0ca52fa9c2'
            or hashlib.sha256(board.read_bytes()).hexdigest() !=
            '7ccde897f3017e71122e7f5cd63c6dcaf6af81779ac96a1b4ecbe64efb7529fa'):
        raise ValueError('Reverify H3 STEP correspondence and optical datums')
    solids = Part.read(str(step)).Solids
    assert len(solids) == 325
    groups = {'ring': [324], 'lens': [39, 40], 'tof': [36], 'thermal': list(range(50, 62))}
    groups['parts'] = sorted(set(range(len(solids))).difference(*groups.values()))
    for group, indexes in groups.items():
        faces = []
        for index in indexes:
            points, triangles = solids[index].tessellate(.055)
            vertices = [FreeCAD.Vector(p.x-145, -p.z, p.y+105) for p in points]
            for i, j, k in triangles:
                a, b, c = vertices[i], vertices[j], vertices[k]
                n = (b-a).cross(c-a)
                if n.Length > 1e-10:
                    n.normalize()
                    faces.append(struct.pack('<12fH', *n, *a, *b, *c, 0))
        with (dest/f'h3_{group}.stl').open('wb') as stream:
            stream.write(b'Armothy H3 KiCad STEP, rear datum, mm'.ljust(80, b'\0'))
            stream.write(struct.pack('<I', len(faces)))
            stream.writelines(faces)
        print(group, len(indexes), len(faces))


if __name__ == '__main__':
    export(Path(sys.argv[1]))
