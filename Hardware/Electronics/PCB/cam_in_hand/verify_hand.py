"""Recheck the hand design with KiCad's bundled Python and kicad-cli on PATH."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess

import wx
import pcbnew as pcb


def check(project, output):
    board = project / 'Armothy_Hand.kicad_pcb'
    output.mkdir(parents=True, exist_ok=False)
    config = json.loads(board.with_suffix('.kicad_pro').read_text())
    for section in (config['board']['design_settings'], config['erc']):
        if any(section.get(key) for key in ('drc_exclusions', 'erc_exclusions')):
            raise ValueError('Excluded checks')
        if 'ignore' in section['rule_severities'].values():
            raise ValueError('Ignored checks')
    for kind, mode in [('sch', 'erc'), ('pcb', 'saved'), ('pcb', 'fresh')]:
        args = ['kicad-cli', kind, 'erc' if kind == 'sch' else 'drc',
                '--severity-all', '--exit-code-violations', '-o', str(output / (mode + '.rpt'))]
        if kind == 'pcb':
            args.extend(['--schematic-parity', '--all-track-errors'])
        if mode == 'fresh':
            args.append('--refill-zones')
        subprocess.run(args + [str(board.with_suffix('.kicad_' + kind))], check=True)

    app = wx.GetApp() or wx.App(False)
    b = pcb.LoadBoard(str(board))
    refs = {f.GetReference(): f for f in b.GetFootprints()}
    with (project / 'COMPONENTS.csv').open() as schedule:
        items = list(csv.DictReader(schedule))
    if (len(refs) != 119 or len(items) != 120 or
            {x['Reference'] for x in items} != set(refs) | {'Mate-J4'}):
        raise ValueError('Hand component schedule changed')
    for item in items:
        if item['Reference'] in refs:
            fp = refs[item['Reference']]
            if fp.GetValue() != item['Value'] or fp.GetFPIDAsString() != item['Footprint']:
                raise ValueError(item['Reference'])
    print('SHA256', hashlib.sha256(board.read_bytes()).hexdigest())
    signal_lengths = {}
    for pair in ['USB_D', 'CSI_D0', 'CSI_D1', 'CSI_CK', 'XTAL']:
        for side in 'PN':
            name = '/' + pair + '_' + side
            tracks = [t for t in b.GetTracks() if t.GetNetname() == name]
            vias = [t for t in tracks if t.GetClass() == 'PCB_VIA']
            length = sum(t.GetLength() for t in tracks if t.GetClass() == 'PCB_TRACK') / 1e6
            if length == 0 or len(vias) != {'XTAL': 0, 'USB_D': 1}.get(pair, 2):
                raise ValueError(name)
            signal_lengths[name] = length
            print(name, round(length, 4), 'mm planar', len(vias), 'vias')
    for pair in ['USB_D', 'CSI']:
        lengths = [v for k, v in signal_lengths.items() if k.startswith('/' + pair)]
        print(pair, 'spread mm', round(max(lengths)-min(lengths), 5))
        # Regression envelope for drawn lengths on H2, not a fabrication specification.
        if max(lengths)-min(lengths) > (0.005 if pair == 'USB_D' else 0.04):
            raise ValueError(pair + ' length spread exceeds H2 regression envelope')
    if b.GetCopperLayerCount() != 6 or b.GetAreaCount() != 2:
        raise ValueError('Review layer and plane changes')
    if {(b.GetArea(i).GetNetname(), b.GetLayerName(b.GetArea(i).GetLayer())) for i in range(2)} != {
            ('/GND', 'In1.Cu'), ('/GND', 'In4.Cu')}:
        raise ValueError('Review ground plane assignment')
    for pin, cap, limit in [(41,'C38',2), (41,'C37',3), (51,'C40',2), (51,'C43',3),
                            (75,'C29',3), (77,'C44',3)]:
        a = refs['U1'].FindPadByNumber(str(pin))
        c = refs[cap].FindPadByNumber('1')
        d = math.dist(list(a.GetPosition()),list(c.GetPosition())) / 1e6
        print('U1', pin, cap, round(d, 4), 'mm pad centers')
        if a.GetNetname() != c.GetNetname() or d > limit:
            raise ValueError(cap + ' supply net or distance')
    print('CAD regression only. Impedance, loop inductance and hardware behavior require separate verification.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('project', type=Path)
    parser.add_argument('new_output_directory', type=Path)
    args = parser.parse_args()
    check(args.project, args.new_output_directory)

