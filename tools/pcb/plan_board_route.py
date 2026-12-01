"""Read-only three-layer route planner over GenCAD and IPC-2581 exports.

Uses conservative pad envelopes and a restricted interior routing rectangle.
Does not read or write KiCad source. Native DRC remains the acceptance check.
"""
import heapq
import json
import math
import shlex
import sys
import xml.etree.ElementTree as ET


def ipc_pads(path, layer):
    """Conservative copper pad envelopes from KiCad's IPC-2581 export."""
    root = ET.parse(path).getroot()
    ns = {'i': 'http://webstds.ipc.org/2581'}
    dictionaries = root.findall('.//i:DictionaryStandard', ns)
    assert dictionaries and all(d.get('units') == 'MILLIMETER' for d in dictionaries)
    shapes = {e.get('id'): e[0] for e in root.findall('.//i:EntryStandard', ns)}
    obstacles, positions = [], {}
    for feature in root.findall('.//i:LayerFeature', ns):
        if feature.get('layerRef') != layer:
            continue
        for group in feature:
            net = group.get('net', '')
            for pad in group.findall('i:Pad', ns):
                primitive = pad.find('i:StandardPrimitiveRef', ns)
                if primitive is None:
                    raise ValueError('Unsupported IPC-2581 pad primitive')
                shape = shapes[primitive.get('id')]
                loc = pad.find('i:Location', ns)
                x, y = float(loc.get('x')), -float(loc.get('y'))
                pin = pad.find('i:PinRef', ns)
                if pin is not None:
                    positions.setdefault((pin.get('componentRef'), pin.get('pin')), []).append((x, y, net))
                kind = shape.tag.rsplit('}', 1)[-1]
                if kind == 'Circle':
                    obstacles.append(('circle', net, [x, y, float(shape.get('diameter')) / 2]))
                elif kind in ('RectCenter', 'RectRound', 'RectCham'):
                    w, h = float(shape.get('width')), float(shape.get('height'))
                    xf = pad.find('i:Xform', ns)
                    a = math.radians(float(xf.get('rotation', '0'))) if xf is not None else 0
                    dx = (abs(w * math.cos(a)) + abs(h * math.sin(a))) / 2
                    dy = (abs(w * math.sin(a)) + abs(h * math.cos(a))) / 2
                    obstacles.append(('rect', net, [x-dx, y-dy, x+dx, y+dy]))
                else:
                    raise ValueError('Unsupported IPC-2581 pad: ' + kind)
    assert obstacles, 'IPC-2581 export has no pads for ' + layer
    return obstacles, positions


def parse(path, layer, ipc_path=None):
    sections = {}
    section = None
    with open(path) as f:
        for line in f:
            if line.startswith('$END'):
                section = None
            elif line.startswith('$'):
                section = line.strip()[1:]
                sections[section] = []
            elif section and line.strip():
                sections[section].append(shlex.split(line))
    assert ['UNITS', 'INCH'] in sections['HEADER']
    pads, stacks, shapes, components, nets, widths = {}, {}, {}, {}, {}, {}
    for t in sections['PADS']:
        if t[0] == 'PAD':
            cur = t[1]; pads[cur] = []
        elif t[0] == 'CIRCLE':
            x,y,r = map(float,t[1:]); pads[cur] += [(x-r,y-r),(x+r,y+r)]
        elif t[0] == 'RECTANGLE':
            x,y,w,h = map(float,t[1:]); pads[cur] += [(x,y),(x+w,y+h)]
        elif t[0] in ('LINE','ARC'):
            n=list(map(float,t[1:])); pads[cur] += list(zip(n[::2],n[1::2]))
        else:
            raise ValueError(t)
    for t in sections['PADSTACKS']:
        if t[0]=='PADSTACK':
            cur=t[1]; stacks[cur]={'drill':float(t[2]),'layers':{}}
        elif t[0]=='PAD':
            stacks[cur]['layers'][t[2]]=t[1]
    # KiCad's GenCAD exporter can emit a PIN whose PADSTACK has no PAD
    # entries (observed for U6's exposed ground pad). Such a pin is not an
    # empty routing area. Refuse the snapshot rather than silently omitting
    # a real copper obstacle, including when planning a layer-change via.
    incomplete = sorted(name for name, stack in stacks.items()
                        if not stack['layers'])
    if incomplete and ipc_path is None:
        raise ValueError('Incomplete GenCAD pad geometry; routing refused: '
                         + ', '.join(incomplete))
    for t in sections['SHAPES']:
        if t[0]=='SHAPE': cur=t[1]; shapes[cur]=[]
        elif t[0]=='PIN': shapes[cur].append(t)
    for t in sections['COMPONENTS']:
        if t[0]=='COMPONENT': cur=t[1]; components[cur]={}
        elif t[0] in ('PLACE','LAYER','ROTATION','SHAPE'): components[cur][t[0]]=t[1:]
    for t in sections['SIGNALS']:
        if t[0]=='SIGNAL': cur=t[1]
        elif t[0]=='NODE': nets[(t[1],t[2])]=cur
    for t in sections['TRACKS']:
        if t[0]=='TRACK': widths[t[1]]=float(t[2])*25.4
    obstacles=[]
    pin_positions={}
    ipc_positions = {}
    if ipc_path:
        layer_names = {'TOP': 'F.Cu', 'BOTTOM': 'B.Cu', 'INNER-1': 'In1.Cu', 'INNER-3': 'In2.Cu'}
        obstacles, _ = ipc_pads(ipc_path, layer_names[layer])
        for side in ('F.Cu', 'B.Cu'):
            _, pp = ipc_pads(ipc_path, side)
            for key, values in pp.items():
                ipc_positions.setdefault(key, []).extend(values)
    for ref,c in components.items():
        if c['LAYER']!=['TOP']:
            assert ref in ('JF1','JF2'), 'Unexpected back-side component'
            assert -float(c['PLACE'][1])*25.4>115
            # The entire host-connector strip is reserved below, avoiding
            # reliance on unimplemented mirrored pad transforms.
            continue
        cx,cy=map(float,c['PLACE']); ang=math.radians(float(c['ROTATION'][0]))
        def transform(x,y):
            return ((cx+x*math.cos(ang)-y*math.sin(ang))*25.4,
                    -(cy+x*math.sin(ang)+y*math.cos(ang))*25.4)
        for t in shapes[c['SHAPE'][0]]:
            _,pin,stack,x,y,side,rot,*_=t
            x,y=float(x),float(y)
            px,py=transform(x,y); pin_positions[ref+':'+pin]=[px,py]
            if ipc_path:
                if pin != 'none':
                    matches = [v for v in ipc_positions.get((ref, pin), [])
                               if math.dist((px, py), v[:2]) <= 0.02]
                    if not matches:
                        raise ValueError('GenCAD/IPC-2581 pin position mismatch: ' + ref + ':' + pin)
                    if not any(v[2] == nets.get((ref, pin), '') for v in matches):
                        raise ValueError('GenCAD/IPC-2581 pin net mismatch: ' + ref + ':' + pin)
                continue
            st=stacks[stack]
            if layer not in st['layers'] and st['drill']==0: continue
            if layer in st['layers']:
                ps=pads[st['layers'][layer]]
                xa,xb=min(p[0] for p in ps),max(p[0] for p in ps)
                ya,yb=min(p[1] for p in ps),max(p[1] for p in ps)
            else:
                xa=ya=-st['drill']/2; xb=yb=st['drill']/2
            pa=math.radians(float(rot)); coords=[]
            for a,b in [(xa,ya),(xa,yb),(xb,ya),(xb,yb)]:
                coords.append(transform(x+a*math.cos(pa)-b*math.sin(pa),y+a*math.sin(pa)+b*math.cos(pa)))
            obstacles.append(('rect',nets.get((ref,pin),''),[min(p[0] for p in coords),min(p[1] for p in coords),max(p[0] for p in coords),max(p[1] for p in coords)]))
    cur_layer='TOP'; width=0
    for t in sections['ROUTES']:
        if t[0]=='ROUTE': net=t[1]
        elif t[0]=='LAYER': cur_layer=t[1]
        elif t[0]=='TRACK': width=widths.get(t[1],int(t[1][5:])/1e6)
        elif t[0]=='VIA':
            st=stacks[t[1]]; ps=pads[st['layers'][layer]]
            r=max(abs(v) for p in ps for v in p)*25.4
            obstacles.append(('circle',net,[float(t[2])*25.4,-float(t[3])*25.4,r]))
        elif t[0]=='LINE' and cur_layer==layer:
            a,b,c,d=map(float,t[1:]); obstacles.append(('line',net,[a*25.4,-b*25.4,c*25.4,-d*25.4,width/2]))
        elif t[0] not in ('LINE','VIA','LAYER','TRACK','ROUTE'): raise ValueError(t)
    return obstacles,pin_positions


def mask(obstacles, net, margin=.33, max_y=114, step=.1, digital_taps=False):
    xmin,xmax,ymin,ymax=101,166,76,116
    nx,ny=round((xmax-xmin)/step)+1,round((ymax-ymin)/step)+1
    blocked=bytearray(nx*ny)
    def point(i,j): return xmin+i*step,ymin+j*step
    for kind,n,v in obstacles:
        if n==net: continue
        if kind=='circle':
            x,y,r=v;r+=margin; box=(x-r,y-r,x+r,y+r)
            def hit(a,b): return (a-x)**2+(b-y)**2<=r*r
        elif kind=='rect':
            x,y,X,Y=v;box=(x-margin,y-margin,X+margin,Y+margin)
            def hit(a,b): return max(x-a,0,a-X)**2+max(y-b,0,b-Y)**2<=margin**2
        else:
            x,y,X,Y,r=v;r+=margin;box=(min(x,X)-r,min(y,Y)-r,max(x,X)+r,max(y,Y)+r)
            def hit(a,b):
                den=(X-x)**2+(Y-y)**2
                t=max(0,min(1,((a-x)*(X-x)+(b-y)*(Y-y))/den)) if den else 0
                return (a-x-t*(X-x))**2+(b-y-t*(Y-y))**2<=r*r
        for j in range(max(0,math.floor((box[1]-ymin)/step)),min(ny,math.ceil((box[3]-ymin)/step)+1)):
            for i in range(max(0,math.floor((box[0]-xmin)/step)),min(nx,math.ceil((box[2]-xmin)/step)+1)):
                if hit(*point(i,j)): blocked[j*nx+i]=1
    # Keep these digital routes south of the RF core, not across its return area.
    for j in range(ny):
        for i in range(nx):
            x,y=point(i,j)
            rf_guard = 122<=x<=142 and y<=105
            # Exported U1 digital fanout: SCLK at 128.5/103.1, MISO at
            # 129.3/103.8, MOSI at 127.7/104.3. This optional approach stays
            # below U1's pads. The southern 104.5..105 strip also stays
            # below the exported crystal/load geometry (maximum y=102.4).
            # It changes only
            # the search envelope, never copper clearances or native rules.
            if digital_taps and ((122<=x<=132 and 102.2<y<=105) or (122<=x<=142 and 104.5<y<=105)):
                rf_guard = False
            if rf_guard or y>=max_y: blocked[j*nx+i]=1
    return blocked,nx,ny


def plan(obstacles, net, start, end, via_obstacles, start_layers=None, end_layers=None, max_y=114, step=.1, digital_taps=False):
    xmin,ymin=101,76
    masks=[mask(obs,net,max_y=max_y,step=step,digital_taps=digital_taps)[0] for obs in obstacles]
    # Same-net copper may be joined, but a new drill must still clear
    # existing same-net holes. Use all pad/via envelopes for new transitions.
    via,nx,ny=mask(via_obstacles,None,.53,max_y=max_y,step=step,digital_taps=digital_taps)
    def point(i,j): return xmin+i*step,ymin+j*step
    def index(p): return round((p[0]-xmin)/step),round((p[1]-ymin)/step),0
    s,e=index(start),index(end)
    start_layers = list(range(len(masks))) if start_layers is None else start_layers
    end_layers = list(range(len(masks))) if end_layers is None else end_layers
    starts = [(s[0], s[1], z) for z in start_layers if not masks[z][s[1]*nx+s[0]]]
    assert starts, ('blocked start', start)
    assert any(not masks[z][e[1]*nx+e[0]] for z in end_layers), ('blocked end', end)
    q=[(math.dist(p[:2],e[:2]),0,p) for p in starts];heapq.heapify(q)
    cost={p:0 for p in starts}; parent={}
    dirs=[(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(1,-1),(-1,1),(1,1)]
    while q:
        _,g,p=heapq.heappop(q)
        if g!=cost[p]:continue
        if p[:2]==e[:2] and p[2] in end_layers:e=p;break
        for dx,dy in dirs:
            a,b=p[0]+dx,p[1]+dy
            blocked=masks[p[2]]
            if not(0<=a<nx and 0<=b<ny) or blocked[b*nx+a]:continue
            if dx and dy and (blocked[p[1]*nx+a] or blocked[b*nx+p[0]]):continue
            turn=0
            if p in parent and parent[p][2]==p[2]:
                prev=parent[p]
                turn=.15 if (p[0]-prev[0],p[1]-prev[1])!=(dx,dy) else 0
            ng=g+math.hypot(dx,dy)+turn;t=(a,b,p[2])
            if ng<cost.get(t,float('inf')):
                cost[t]=ng;parent[t]=p;heapq.heappush(q,(ng+math.dist(t,e),ng,t))
        if not via[p[1]*nx+p[0]]:
            for z in range(len(masks)):
                if z == p[2] or masks[z][p[1]*nx+p[0]]: continue
                t=(p[0],p[1],z);ng=g+50
                if ng<cost.get(t,float('inf')):
                    cost[t]=ng;parent[t]=p;heapq.heappush(q,(ng+math.dist(t[:2],e[:2]),ng,t))
    else:raise RuntimeError(('No route in selected layer and corridor',len(cost),
                             [min(p[0] for p in cost),max(p[0] for p in cost),
                              min(p[1] for p in cost),max(p[1] for p in cost)],s,e))
    path=[e]
    while path[-1] in parent:path.append(parent[path[-1]])
    path.reverse(); keep=[path[0]]
    for i in range(1,len(path)-1):
        if tuple(path[i][d]-path[i-1][d] for d in range(3)) != tuple(path[i+1][d]-path[i][d] for d in range(3)):keep.append(path[i])
    keep.append(path[-1]); result=[list(point(*p[:2]))+[p[2]] for p in keep]
    result[0]=start+[result[0][2]];result[-1]=end+[result[-1][2]]
    return [[round(v,5) for v in p] for p in result]


if __name__=='__main__':
    layer=sys.argv[2];assert layer=='BOTTOM'
    ipc_path = sys.argv[6] if len(sys.argv) > 6 else None
    obs,pins=parse(sys.argv[1],layer,ipc_path);net=sys.argv[3]
    inner,_=parse(sys.argv[1],'INNER-3',ipc_path)
    top,_=parse(sys.argv[1],'TOP',ipc_path)
    start=json.loads(sys.argv[4]);end=pins[sys.argv[5]]
    path=plan([obs,inner],net,start,end,obs+inner+top)
    print(json.dumps({'net':net,'layer':sys.argv[2],'start':start,'end':end,'points':path,'obstacles':len(obs)}))
