"""Tessellate current populated KiCad STEP exports with FreeCAD's native kernel.

Run with FreeCAD's Python and its Resources/lib on PYTHONPATH. Product assets
and their source hashes live together; diagnostic output belongs outside the repo.
"""
import hashlib
import json
from pathlib import Path
import struct

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'Control/ros2/armothy_bringup/meshes/vision'
PCB = ROOT / 'Hardware/Electronics/PCB/cam_in_hand'


def sha(path):
    import hashlib
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export():
    # Validate before importing FreeCAD or writing any mesh. Re-running this
    # command cannot certify an old STEP after the PCB source has changed.
    import sys
    sys.path.insert(0, str(ROOT / 'Control/sim'))
    from pcb_provenance import verify_export, receipt_path
    for folder, stem, step in (
        ('hand_H4', 'Armothy_Hand_H4', 'Armothy_Hand_H4_assembly'),
        ('overhead_OH4', 'Armothy_Overhead', 'Armothy_Overhead_OH4_assembly'),
    ):
        verify_export(PCB / folder / (stem + '.kicad_pcb'), PCB / folder / (step + '.step'))
    import FreeCAD
    import Part
    import struct
    import json
    sources = {}
    for name, folder, stem, step, center in (
        ('H4', 'hand_H4', 'Armothy_Hand_H4', 'Armothy_Hand_H4_assembly', (145., -105.)),
        ('OH4', 'overhead_OH4', 'Armothy_Overhead', 'Armothy_Overhead_OH4_assembly', (136., -92.3)),
    ):
        board = PCB / folder / (stem + '.kicad_pcb')
        path = PCB / folder / (step + '.step')
        solids = Part.read(str(path)).Solids
        # The board is the thin solid spanning the complete board outline.
        planar = [s for s in solids if 1.0 < s.BoundBox.ZLength < 2.0
                  and s.BoundBox.XLength > 65 and s.BoundBox.YLength > 50]
        if len(planar) != 1:
            raise ValueError(f'{name}: expected exactly one PCB substrate')
        substrate = planar[0]
        assets = {}
        for group in ('pcb', 'assembly'):
            selected = [s for s in solids if s.isSame(substrate) == (group == 'pcb')]
            faces = []
            for solid in selected:
                points, triangles = solid.tessellate(.1)
                # KiCad STEP uses negative board Y. H4 faces robot -Y;
                # overhead faces down, with its stereo midpoint at origin.
                if name == 'H4':
                    vertices = [FreeCAD.Vector(p.x-center[0], -p.z, p.y-center[1]) for p in points]
                else:
                    # The maintained overhead origin is the 16 mm pupil plane,
                    # not the PCB surface (historical OH3 uses the same datum).
                    vertices = [FreeCAD.Vector(p.x-center[0], -(p.y-center[1]), 16-p.z) for p in points]
                for i, j, k in triangles:
                    a, b, c = vertices[i], vertices[j], vertices[k]
                    normal = (b-a).cross(c-a)
                    if normal.Length > 1e-10:
                        normal.normalize()
                        faces.append(struct.pack('<12fH', *normal, *a, *b, *c, 0))
            target = DEST / f'{name}_{group}.stl'
            if not 0 < len(faces) <= 200000:
                raise ValueError(f'{name}/{group}: exceeds MuJoCo STL triangle limit')
            with target.open('wb') as stream:
                stream.write(f'Armothy {name} current KiCad STEP; mm'.encode().ljust(80, b'\0'))
                stream.write(struct.pack('<I', len(faces)))
                stream.writelines(faces)
            assets[target.name] = dict(sha256=sha(target), solids=len(selected), triangles=len(faces))
        sources[name] = dict(board=str(board.relative_to(ROOT)), board_sha256=sha(board),
                             step=str(path.relative_to(ROOT)), step_sha256=sha(path),
                             export_receipt=str(receipt_path(path).relative_to(ROOT)),
                             export_receipt_sha256=sha(receipt_path(path)),
                             solid_count=len(solids), units='mm', tessellation_mm=.1,
                             pupil_height_step_mm=16 if name == 'OH4' else None,
                             datum_step_mm=list(center), assets=assets)
        print(name, len(solids), assets)
    (DEST / 'current_pcbs.json').write_text(json.dumps(sources, indent=2) + '\n')


if __name__ == '__main__':
    export()
