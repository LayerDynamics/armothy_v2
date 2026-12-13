"""OH3 engineering check for KiCad 10. Run with KiCad Python and kicad-cli on PATH."""
from collections import Counter
import csv
import hashlib
from math import dist
from pathlib import Path
import re
import subprocess
import sys
import wx
import pcbnew as k
import audit_sensor_plot

def xy(p):
    return p.x/1e6,p.y/1e6

def clearance(point,segment):
    a,b,r,_ = segment
    dx,dy = b[0]-a[0],b[1]-a[1]
    length2 = dx*dx+dy*dy
    t = ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length2 if length2 else 0
    t = min(1,max(0,t))
    return dist(point,(a[0]+t*dx,a[1]+t*dy))-r

def check_drills(path,vias):
    lines = path.read_text().splitlines()
    if not {'METRIC','G90','M30'} <= set(lines):
        raise ValueError('Expected absolute metric Excellon')
    via_tools = {}
    selected = None
    holes = []
    for i,line in enumerate(lines):
        if line.endswith(',ViaDrill'):
            m = re.fullmatch(r'(T\d+)C([\d.]+)',lines[i+1])
            if not m:
                raise ValueError('Unrecognized via tool')
            via_tools[m[1]] = float(m[2])
        elif re.fullmatch(r'T\d+',line):
            selected = line
        elif selected in via_tools and line not in ('M30',):
            m = re.fullmatch(r'X(-?[\d.]+)Y(-?[\d.]+)',line)
            if not m:
                raise ValueError('Unsupported via hit '+line)
            holes.append((float(m[1]),-float(m[2]),via_tools[selected]))
    # KiCad decimal Excellon uses 1 um resolution. Require a unique one-to-one match.
    remaining = holes.copy()
    for center,_,drill,_ in vias:
        hits = [h for h in remaining if max(abs(h[j]-center[j]) for j in (0,1))<=.000501
                and abs(h[2]-drill)<1e-7]
        if len(hits)!=1:
            raise ValueError(f'Drill mismatch at {center} diameter {drill}')
        remaining.remove(hits[0])
    if remaining or not holes:
        raise ValueError('Unexpected plated via population')
    print('Matched via drills mm', Counter(h[2] for h in holes),hashlib.sha256(path.read_bytes()).hexdigest())

def main(folder):
    path = Path(__file__).resolve().with_name('Armothy_Overhead.kicad_pcb')
    digest = hashlib.sha256(path.read_bytes()).digest()
    audit_sensor_plot.main(folder)
    subprocess.run(['kicad-cli','pcb','export','drill','--excellon-separate-th',
                    '-o',str(folder)+'/',str(path)],check=True)
    board = k.LoadBoard(str(path))
    vias,tracks = [],[]
    for item in board.GetTracks():
        a = xy(item.GetStart())
        if item.GetClass()=='PCB_VIA':
            vias.append((a,item.GetWidth(k.F_Cu)/2e6,item.GetDrillValue()/1e6,item.GetNetname()))
        elif item.GetLayer()==k.F_Cu:
            if item.GetClass()!='PCB_TRACK':
                raise ValueError('Unsupported front geometry '+item.GetClass())
            tracks.append((a,xy(item.GetEnd()),item.GetWidth()/2e6,item.GetNetname()))
    check_drills(folder/(path.stem+'-PTH.drl'),vias)
    rows = []
    for ref in ('U10','U11'):
        pads = list(board.FindFootprintByReference(ref).Pads())
        if len(pads)!=64:
            raise ValueError(ref)
        for pad in pads:
            p = xy(pad.GetPosition())
            net = pad.GetNetname()
            # Diameters proven by audit_sensor_plot for both arrays.
            edge,track = min((clearance(p,t),t) for t in tracks if not net or t[3]!=net)
            annulus,v = min((dist(p,v[0])-v[1],v) for v in vias)
            hole,d = min((dist(p,v[0])-v[2]/2,v) for v in vias)
            pitch = min(dist(p,xy(q.GetPosition())) for q in pads if q.GetNumber()!=pad.GetNumber())
            rows.append(dict(pad=ref+'.'+pad.GetNumber(),net=net,track=track[3],
                             via=v[3],via_xy=v[0],drill_xy=d[0],
                             copper_track=edge-.100,mask_track=edge-.150,
                             copper_via=annulus-.100,mask_via=annulus-.150,
                             copper_drill=hole-.100,mask_drill=hole-.150,mask_web=pitch-.300))
    if hashlib.sha256(path.read_bytes()).digest()!=digest:
        raise ValueError('OH3 changed during export')
    with (folder/'spacing_mm.csv').open('x',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        for row in rows:
            writer.writerow({k:round(v,6) if isinstance(v,float) else v for k,v in row.items()})
    for key in list(rows[0])[6:]:
        low = min(row[key] for row in rows)
        worst = [row['pad'] for row in rows if row[key]<low+1e-7]
        print(key,round(low,6),'mm',len(worst),'sites',worst[:5])
    for key,limit in dict(copper_track=.1,mask_track=.05,mask_via=.0125,mask_drill=.1125,mask_web=.1).items():
        if any(row[key]<limit-1e-7 for row in rows):
            raise ValueError('OH3 nominal geometry outside screen '+key)

if __name__=='__main__':
    app = wx.App(False)
    main(Path(sys.argv[1]).resolve())
