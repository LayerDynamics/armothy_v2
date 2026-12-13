"""Run with KiCad's Python. Checks saved design identity and CAD, never hardware."""
import csv
import json
from pathlib import Path
import subprocess
import tempfile
import pcbnew as pcb


def check():
    root = Path(__file__).resolve().parent
    board = root / 'Armothy_Hand.kicad_pcb'
    project = json.loads(board.with_suffix('.kicad_pro').read_text())
    rules = project['board']['design_settings']
    assert not rules['drc_exclusions'] and not project['erc']['erc_exclusions']
    for section in [rules, project['erc']]:
        assert 'ignore' not in section['rule_severities'].values()
    b = pcb.LoadBoard(str(board))
    assert b.GetCopperLayerCount() == 6
    edges = [e for e in b.GetDrawings() if e.GetLayer() == pcb.Edge_Cuts]
    assert len(edges) == 2 and all(e.GetShape() == pcb.SHAPE_T_CIRCLE for e in edges)
    assert {pcb.ToMM(e.GetCenter()) for e in edges} == {(145, 105)}
    assert sorted(e.GetRadius() for e in edges) == [33000000, 54000000]
    footprints = {f.GetReference(): f for f in b.GetFootprints()}
    with (root / 'COMPONENTS.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 136 and len(footprints) == len(list(b.GetFootprints())) == 132
    assert {r['Reference'] for r in rows} == set(footprints) | {'OPT1','OPT2','OPT3','OPT4'}
    assert 'J4' not in footprints and len(list(footprints['U11'].Pads())) == 64
    assert footprints['U11'].GetValue() == 'OV09281-H64A'
    assert footprints['U1'].GetValue() == 'ESP32-P4NRW32X'
    for ref, xy in {'U11': (144.7525,61.45), 'H7': (135,61.486), 'H8': (155,61.486),
                    'U30': (114.240855,135.759145), 'U40': (175.759145,135.759145)}.items():
        assert pcb.ToMM(footprints[ref].GetPosition()) == xy and not footprints[ref].IsFlipped()
    assert all(footprints[r].IsFlipped() for r in ['J1','J2'])
    with tempfile.TemporaryDirectory() as tmp:
        for mode, test, flags, source in [
            ('sch','erc',[],board.with_suffix('.kicad_sch')),
            ('pcb','drc',['--schematic-parity'],board),
            ('pcb','drc',['--schematic-parity','--refill-zones'],board)
        ]:
            subprocess.run(['kicad-cli',mode,test,*flags,'--exit-code-violations',
                            '-o',str(Path(tmp)/'cad.rpt'),str(source)],check=True)
    print('H3 ring geometry, population, side, ERC and both DRC checks passed')


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions are required')
    check()
