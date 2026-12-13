"""Check the provisional OH3 KiCad X2 sensor flashes. This is not a CAM parser."""
from pathlib import Path
from collections import Counter
from decimal import Decimal
import hashlib
import re
import subprocess
import sys


def inspect(path, layer):
    lines = path.read_text().splitlines()
    if '%MOMM*%' not in lines or '%FSLAX46Y46*%' not in lines:
        raise ValueError('Expected millimetre coordinates with six decimals')
    apertures = {}
    flashes = Counter()
    active = part = pin = net = None
    connections = {}
    for line in lines:
        if match := re.fullmatch(r'%ADD(\d+)C,([\d.]+)\*%', line):
            apertures[match[1]] = Decimal(match[2])
        elif match := re.fullmatch(r'D(\d+)\*', line):
            active = match[1]
        elif line.startswith(('%TO.C,','%TO.P,')):
            fields = line[1:-2].split(',')
            part = fields[1]
            pin = fields[2] if fields[0]=='TO.P' else None
            net = None
        elif line.startswith('%TO.N,'):
            net = line[6:-2]
        elif line == '%TD*%':
            part = pin = net = None
        elif match := re.fullmatch(r'X(-?\d+)Y(-?\d+)D03\*',line):
            x,y = map(int,match.groups())
            if layer == 'Cu' and pin:
                connections[part,pin] = net
            if part in ('U10','U11'):
                flashes[part,pin,x,y,apertures[active]] += 1
    expected = Counter()
    diameter = Decimal('0.30' if layer=='Mask' else '0.20')
    for eye,origin in [('U10',112512500),('U11',154512500)]:
        for row,letter in enumerate('ABCDEFGH'):
            for col in range(8):
                pad = letter+str(col+1) if layer=='Cu' else None
                expected[eye,pad,origin+640000*col,-90514000-500000*row,diameter] += 1
    if expected != flashes:
        raise ValueError(f'{layer} missing {list(expected-flashes)[:2]}, extra {list(flashes-expected)[:2]}')
    print(layer, sum(flashes.values()), 'diameter mm',diameter,hashlib.sha256(path.read_bytes()).hexdigest())
    if layer == 'Cu':
        for signal, pads in {'VSYNC_L':'U10.B5 R17.1','FRAME':'R17.2 U1.55 TP5.1 R18.1',
                             'FSIN_R':'R18.2 U11.B5','V1V8':'U11.E1','GND':'U10.E1'}.items():
            for pad in pads.split():
                if connections.get(tuple(pad.split('.'))) != '/'+signal:
                    raise ValueError(f'Unexpected X2 net on {pad}')
            print(signal,pads)


def main(folder):
    board = Path(__file__).with_name('Armothy_Overhead.kicad_pcb').resolve()
    folder = folder.resolve()
    folder.mkdir(exist_ok=False)
    print(board,hashlib.sha256(board.read_bytes()).hexdigest())
    subprocess.run(['kicad-cli','pcb','export','gerbers','--layers','F.Cu,F.Mask,F.Paste',
                    '--no-protel-ext','-o',str(folder)+'/',str(board)],check=True)
    for layer in ('Cu','Mask','Paste'):
        inspect(folder/f'{board.stem}-F_{layer}.gbr',layer)
    for foil in (60,75,80,100,120):
        print('Foil um',foil,'nominal circular aperture area ratio',round(200/(4*foil),4))


if __name__ == '__main__':
    main(Path(sys.argv[1]))
