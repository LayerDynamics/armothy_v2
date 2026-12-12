"""Extract the routed board and sample the saved GND pours with KiCad Python."""

import sys, hashlib, wx

app = wx.App(False)
import pcbnew as p, json

b = p.LoadBoard(sys.argv[1])
b.BuildConnectivity()
c = b.GetConnectivity()
geom = []


def xy(v):
    return [v.x / 1e6, v.y / 1e6]


def layer(t):
    return b.GetLayerName(t.GetLayer()).split(".")[0]


for f in b.GetFootprints():
    for a in f.Pads():
        box = a.GetBoundingBox()
        geom.append(
            [
                "pad",
                a.GetNetname(),
                "",
                layer(f) if a.GetAttribute() == p.PAD_ATTRIB_SMD else "*",
                xy(box.GetOrigin()),
                xy(box.GetEnd()),
                0,
                f.GetReference() + "-" + a.GetNumber(),
            ]
        )
for t in b.GetTracks():
    v = t.GetClass() == "PCB_VIA"
    geom.append(
        [
            "via" if v else "trace",
            t.GetNetname(),
            t.GetDrillValue() / 1e6 if v else 0,
            "*" if v else layer(t),
            xy(t.GetStart()),
            xy(t.GetEnd()),
            (t.GetWidth(p.F_Cu) if v else t.GetWidth()) / 2e6,
            "",
        ]
    )

planes = {}
for z in b.Zones():
    assert z.GetNetname() == "/GND"
    l = z.GetLayer()
    poly = z.GetFilledPolysList(l)
    planes[b.GetLayerName(l).split(".")[0]] = [
        "".join(
            "1" if poly.Contains(p.VECTOR2I(x, y)) else "0"
            for y in range(80000000, 132000001, 200000)
        )
        for x in range(100000000, 156000001, 200000)
    ]
assert set(planes) == {"In1", "In4"}
with open(sys.argv[2], "x") as out:
    json.dump(
        dict(
            geom=geom,
            planes=planes,
            sha=hashlib.sha256(open(sys.argv[1], "rb").read()).hexdigest(),
        ),
        out,
    )
