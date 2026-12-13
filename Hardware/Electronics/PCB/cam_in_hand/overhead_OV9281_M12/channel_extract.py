"""Read actual OH3 copper in KiCad Python. Coordinates and lengths in mm."""
from collections import defaultdict
from pathlib import Path
import hashlib
import json
import math
import sys

import pcbnew as k
import wx

app = wx.App(False)
path = Path(__file__).resolve().with_name('Armothy_Overhead.kicad_pcb')
digest = hashlib.sha256(path.read_bytes()).hexdigest()
board = k.LoadBoard(str(path))
ends = dict(D0_N=('H3','42'),D0_P=('G3','43'),CK_P=('G4','44'),
            CK_N=('H4','45'),D1_N=('F5','46'),D1_P=('G5','47'))


def node(p,layer):
    return (p.x/1e6,p.y/1e6,layer)


def extract(name):
    net = '/CSI_'+name
    adj = defaultdict(list)
    records = {}
    for t in board.GetTracks():
        if t.GetNetname()!=net:
            continue
        uid = t.m_Uuid.AsString()
        if t.GetClass()=='PCB_VIA':
            if (t.GetDrillValue(),t.GetWidth(k.F_Cu),t.GetViaType())!=(200000,400000,k.VIATYPE_THROUGH):
                raise ValueError('Unexpected via '+uid)
            a,b = (node(t.GetStart(),layer) for layer in ('F.Cu','In3.Cu'))
            width = None
        elif t.GetClass()=='PCB_TRACK':
            layer = t.GetLayerName()
            a,b = node(t.GetStart(),layer),node(t.GetEnd(),layer)
            width = t.GetWidth()/1e6
        else:
            raise ValueError('Unmodeled copper '+uid)
        adj[a].append((b,uid))
        adj[b].append((a,uid))
        records[uid] = width
    tips = [n for n in adj if len(adj[n])==1]
    if len(tips)!=2 or any(len(edges)>2 for edges in adj.values()):
        raise ValueError('Branch or open '+net)
    terminals = []
    for ref,pin in zip(('U11','U1'),ends[name]):
        pad = board.FindFootprintByReference(ref).FindPadByNumber(pin)
        if pad.GetNetname()!=net or not pad.IsOnLayer(k.F_Cu):
            raise ValueError('Pad mismatch '+net)
        tip, = [n for n in tips if n[2]=='F.Cu' and
                pad.HitTest(k.VECTOR2I(round(n[0]*1e6),round(n[1]*1e6)))]
        terminals.append(tip)
    here,last = terminals
    runs = [[]]
    seen = set()
    while here!=last:
        (there,uid), = [(n,u) for n,u in adj[here] if u not in seen]
        seen.add(uid)
        if records[uid] is None:
            runs.append([])
        else:
            if here[2]!=('F.Cu','In3.Cu','F.Cu')[len(runs)-1]:
                raise ValueError('Unexpected stack '+net)
            runs[-1].append([here[:2],there[:2],records[uid]])
        here = there
    if seen!=set(records) or len(runs)!=3 or not all(runs):
        raise ValueError('Incomplete route '+net)
    lengths = [sum(math.dist(a,b) for a,b,_ in run) for run in runs]
    print(net,ends[name], 'camera, trunk, processor mm',*(round(x,6) for x in lengths),
          'total',round(sum(lengths),6))
    return runs


routes = {name:extract(name) for name in ends}
if digest!=hashlib.sha256(path.read_bytes()).hexdigest():
    raise ValueError('Board changed during extraction')
with open(sys.argv[1],'x') as f:
    json.dump(dict(sha=digest,routes=routes),f)
