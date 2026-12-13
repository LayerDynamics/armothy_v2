"""Check OH3 via pad flashes and nets against each exported X2 copper layer."""
from collections import Counter
from pathlib import Path
import json
import re
import sys


def flashes(path):
    lines = path.read_text().splitlines()
    if '%MOMM*%' not in lines or '%FSLAX46Y46*%' not in lines:
        raise ValueError('Expected KiCad metric X2 with 6 decimals')
    tools = set()
    active = net = None
    pads = Counter()
    for i,line in enumerate(lines):
        if line=='%TA.AperFunction,ViaPad*%':
            m = re.fullmatch(r'%ADD(\d+)C,0\.400000\*%',lines[i+1])
            if not m:
                raise ValueError('Update via model for a different via pad')
            tools.add(m[1])
        elif m:=re.fullmatch(r'D(\d+)\*',line):
            active = m[1]
        elif line.startswith('%TO.N,'):
            net = line[6:-2]
        elif line=='%TD*%':
            net = None
        elif active in tools and line.endswith('D03*'):
            m = re.fullmatch(r'X(-?\d+)Y(-?\d+)D03\*',line)
            if not m or not net:
                raise ValueError(f'Unsupported via flash at {path}:{i+1}')
            pads[net,int(m[1]),-int(m[2])] += 1
    return pads


def verify(geometry,folder):
    expected = Counter()
    for kind,net,drill,layer,xy,end,radius,_ in geometry['geom']:
        if (kind,drill,layer,radius)!=('via',.2,'*',.2) or xy!=end:
            raise ValueError('Unsupported plated geometry')
        expected[net,round(xy[0]*1e6),round(xy[1]*1e6)] += 1
    if not expected or max(expected.values())!=1:
        raise ValueError('Missing or duplicated via sites')
    for layer in ('F','In1','In2','In3','In4','B'):
        actual = flashes(folder/f'Armothy_Overhead-{layer}_Cu.gbr')
        if actual!=expected:
            raise ValueError(f'{layer} missing {list(expected-actual)[:2]}, extra {list(actual-expected)[:2]}')
        print(layer,len(actual),'matched Ø0.400 mm via lands')


if __name__=='__main__':
    verify(json.loads(Path(sys.argv[1]).read_text()),Path(sys.argv[2]))
