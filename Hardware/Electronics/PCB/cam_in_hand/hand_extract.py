"""Extract the routed board and sample the saved GND pours with KiCad Python."""

import sys
import hashlib
import wx

import pcbnew as p
import json

app = wx.App(False)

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

# Optional high-resolution ground masks for local 3D via extraction.
patches = {}
if sys.argv[3:] and sys.argv[3:] != ["--patches"]:
    raise ValueError("expected optional --patches")
if len(sys.argv) > 3:
    for net in ("/CSI_CK", "/CSI_D0", "/CSI_D1", "/USB_D"):
        points = [t[4] for t in geom if t[0] == "via" and t[1] == net + "_P"]
        for i, pos in enumerate(sorted(points)):
            mate = min(
                (t[4] for t in geom if t[0] == "via" and t[1] == net + "_N"),
                key=lambda q: sum((a - b) ** 2 for a, b in zip(pos, q)),
            )
            center = [(a + b) / 2 for a, b in zip(pos, mate)]
            patches[net + "_" + str(i)] = dict(center=center, pitch=0.01, radius=1.5)
planes = {}
for z in b.Zones():
    assert z.GetNetname() == "/GND"
    plane_id = z.GetLayer()
    poly = z.GetFilledPolysList(plane_id)
    for patch in patches.values():
        x0, y0 = (round(a * 1e6) for a in patch["center"])
        patch[b.GetLayerName(plane_id).split(".")[0]] = [
            "".join(
                "1"
                if poly.Contains(p.VECTOR2I(x0 + i * 10000, y0 + j * 10000))
                else "0"
                for j in range(-150, 151)
            )
            for i in range(-150, 151)
        ]
    planes[b.GetLayerName(plane_id).split(".")[0]] = [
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
            patches=patches,
            geom=geom,
            planes=planes,
            sha=hashlib.sha256(open(sys.argv[1], "rb").read()).hexdigest(),
        ),
        out,
    )
