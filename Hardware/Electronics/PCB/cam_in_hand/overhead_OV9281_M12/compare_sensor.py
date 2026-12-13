"""Read-only comparison with the EasyEDA C5182169 catalog record. No CAD import."""
import hashlib
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parent
EXPECTED = {f'{r}{c}' for r in 'ABCDEFGH' for c in range(1,9)}


def check(condition,message):
    if not condition:
        raise ValueError(message)


def compare(raw):
    record = json.loads(raw)['result']
    pkg = record['packageDetail']
    check(record['title']=='OV09281-H64A' and pkg['uuid']=='21989feb7b8d4381809fa808cd8f3698','Catalog changed')
    print('Catalog digest',hashlib.sha256(raw).hexdigest())
    pads = [s.split('~') for s in pkg['dataStr']['shape'] if s.startswith('PAD~')]
    check(len(pads)==64 and {p[8] for p in pads}==EXPECTED,'Missing or duplicate supplier lands')
    check(all(p[1]=='ELLIPSE' and p[6]=='1' for p in pads),'Expected front elliptical lands')
    # Normalize rotation by 90 degrees clockwise about the array centroid.
    x,y = [sum(float(p[i]) for p in pads)/64 for i in (2,3)]
    ref = {p[8]:tuple(.254*v for v in (y-float(p[3]),float(p[2])-x,float(p[4]),float(p[5]))) for p in pads}
    board = (ROOT/'Armothy_Overhead.kicad_pcb').read_text()
    cameras = board.split('(footprint "ArmothyVision:OV09281-H64A_64CSP"')[1:]
    check(len(cameras)==2,'Unexpected OH3 population')
    found = set()
    for section in cameras:
        block = section.split('\n\t)')[0]
        name = re.search(r'\(property "Reference" "(U1[01])"',block)[1]
        found.add(name)
        check('(layer "F.Cu")' in block,'Camera layer')
        rows = re.findall(r'\(pad "(\w+)" smd circle\s+\(at ([-.\d]+) ([-.\d]+)\)\s+\(size ([.\d]+) ([.\d]+)\)',block)
        check(len(rows)==64 and {r[0] for r in rows}==EXPECTED,'Unexpected lands '+name)
        error = max(abs(float(r[i+1])-ref[r[0]][i]) for r in rows for i in range(4))
        print(name,'max local coordinate or size discrepancy um',error*1000)
        check(error<.0003,'Outside catalog coordinate rounding')
    check(found=={'U10','U11'},'Incorrect component identities')
    pins = [s for s in record['dataStr']['shape'] if s.startswith('P~')]
    names = {s.split('~')[3]:s.split('^^')[3].split('~')[4] for s in pins}
    symbol = (ROOT/'ArmothyVision.kicad_sym').read_text().split('(symbol "OV09281-H64A_0_1"')[1].split('\n  )')[0]
    labels = re.findall(r'\(name "([^"]+)"[^\n]*\n\s*\(number "([A-H][1-8])"',symbol)
    check(len(labels)==len(pins)==64 and set(names)=={p for _,p in labels}==EXPECTED,'Pin numbering')
    for label,p in labels:
        if names[p].replace('/','_')!=label:
            print('Label difference',p,names[p],label)
        check(names[p].split('/')[0]==label.split('_')[0],f'Primary pin name mismatch {p}')
    print('Catalog geometry and primary labels only. Alternate functions and fabrication approval remain open.')


if __name__=='__main__':
    compare(Path(sys.argv[1]).read_bytes())
