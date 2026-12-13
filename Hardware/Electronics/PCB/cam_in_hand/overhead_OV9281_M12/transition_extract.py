"""KiCad Python. Extract all six OH3 pairs of via sites and adjacent GND pours."""
import hashlib
import json
from math import dist
from pathlib import Path
import sys
import wx
import pcbnew as k

app = wx.App(False)

path = Path(__file__).with_name('Armothy_Overhead.kicad_pcb')
trial = len(sys.argv)==3 and sys.argv[2]=='--stitch'
if len(sys.argv)!=2 and not trial:
    raise SystemExit('transition_extract.py OUTPUT [--stitch]')
digest = hashlib.sha256(path.read_bytes()).hexdigest()
board = k.LoadBoard(str(path))
if digest not in ('d799bf4e64b1187102a91511c3c0c3e4d59df14277fa4c668979e70e52800a31','2024d88553faed7ae1ce08549fb9d26ba73d2cb912ad45d5d4a523f3191ac8c0','a185e4dbf86205be7a4f3a384e80c68065fd39eb34621167183bd6d59b51aa36'):
    raise ValueError('Recheck stack, layers, drills and launches for changed copper')
source_hash = digest
if trial:
    # Construct the control variant in memory. Never save over the project.
    if digest!='a185e4dbf86205be7a4f3a384e80c68065fd39eb34621167183bd6d59b51aa36':
        raise ValueError('Stitch study is specific to a185e4db')
    test = k.PCB_VIA(board)
    test.SetPosition(k.VECTOR2I(156500000,96014000))
    test.SetWidth(400000)
    test.SetDrill(200000)
    test.SetViaType(k.VIATYPE_THROUGH)
    test.SetLayerPair(k.F_Cu,k.B_Cu)
    test.SetNet(board.FindNet('/GND'))
    board.Add(test)
    k.ZONE_FILLER(board).Fill(board.Zones())
    for lid in (k.In1_Cu,k.In2_Cu,k.In4_Cu):
        if not any(z.GetNetname()=='/GND' and z.GetLayer()==lid and
                   z.GetFilledPolysList(lid).Contains(test.GetPosition()) for z in board.Zones()):
            raise ValueError('Stitch center outside ground pour')
vias = []
for track in board.GetTracks():
    if track.GetClass() == 'PCB_VIA':
        p = track.GetStart()
        xy = [p.x/1e6,p.y/1e6]
        vias.append(['via',track.GetNetname(),track.GetDrillValue()/1e6,'*',xy,xy,
                     track.GetWidth(k.F_Cu)/2e6,''])
planes = {name:[z.GetFilledPolysList(lid) for z in board.Zones()
                if z.GetLayer()==lid and z.GetNetname()=='/GND']
          for name,lid in [('In1',k.In1_Cu),('In2',k.In2_Cu),('In4',k.In4_Cu)]}
assert all(planes.values())
patches = {}
grounds = [v[4] for v in vias if v[1]=='/GND']
for net in ('/CSI_CK','/CSI_D0','/CSI_D1'):
    eyes = [sorted(v[4] for v in vias if v[1]==net+s) for s in ('_P','_N')]
    assert all(len(v)==2 for v in eyes)
    for i,(pos,neg) in enumerate(zip(*eyes)):
        if trial and i==0:
            continue
        key = f'{net}_{i}'
        center = [(a+b)/2 for a,b in zip(pos,neg)]
        patch = patches[key] = dict(center=center,pitch=.01,radius=3.)
        print(key,center,'pitch',dist(pos,neg),'nearest ground mm',
              [min(dist(p,g) for g in grounds) for p in (pos,neg)],flush=True)
        x,y = [round(v*1e6) for v in center]
        for name,polys in planes.items():
            mask = []
            for a in range(x-3000000,x+3000001,10000):
                row = []
                for b in range(y-3000000,y+3000001,10000):
                    point = k.VECTOR2I(a,b)
                    row.append('1' if any(poly.Contains(point) for poly in polys) else '0')
                mask.append(''.join(row))
            patch[name] = mask
if hashlib.sha256(path.read_bytes()).hexdigest()!=source_hash:
    raise ValueError('Board changed during extraction')
with open(sys.argv[1],'x') as out:
    json.dump(dict(sha=digest,stitch=int(trial),geom=vias,patches=patches),out)
