"""Local electrostatic differential energy, not a transmission-line or eye model."""

import sys
import json
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import cg, LinearOperator


def energy(data, name, patch, step):
    # mm. Copper sheets at layer centers, stack candidate JLC06161H-2116A.
    xy = np.arange(-150, 151, step)
    x, y = np.meshgrid(*(c + xy * 0.01 for c in patch["center"]), indexing="ij")
    layers = dict(F=0.0175, In1=0.159, In2=0.3042, In3=1.2522, In4=1.3974, B=1.5389)
    bounds = [-0.3, *layers.values(), 1.9]
    z = np.r_[
        np.concatenate(
            [
                np.linspace(a, b, int(np.ceil((b - a) / (0.01 * step))), endpoint=False)
                for a, b in zip(bounds, bounds[1:])
            ]
        ),
        1.9,
    ]
    dz = np.diff(z)
    er = np.select(
        [z[:-1] < layers[k] - 1e-8 for k in layers], [1, 4.16, 4.6, 4.16, 4.6, 4.16], 1
    )
    # In2 to In3 includes two bond layers and a central 700 um core.
    mid = (z[1:] + z[:-1]) / 2
    er[(mid >= 0.4282) & (mid < 1.1282)] = 4.6
    metal = np.full((*x.shape, len(z)), np.nan)
    pair = name.rsplit("_", 1)[0]
    for layer, depth in layers.items():
        plane = metal[:, :, np.argmin(abs(z - depth))]
        if layer in ("In1", "In4"):
            plane[
                np.array([list(row) for row in patch[layer]])[::step, ::step] == "1"
            ] = 0
        for kind, net, drill, side, (a, b), (c, d), r, ref in data["geom"]:
            if (
                side not in ("*", layer)
                or max(
                    min(a, c) - x[-1, 0],
                    x[0, 0] - max(a, c),
                    min(b, d) - y[0, -1],
                    y[0, 0] - max(b, d),
                )
                > r
            ):
                continue
            voltage = {pair + "_P": 0.5, pair + "_N": -0.5}.get(net, 0)
            if kind == "pad":
                mask = (x >= a) & (x <= c) & (y >= b) & (y <= d)
            else:
                u, v = c - a, d - b
                t = (
                    np.clip(((x - a) * u + (y - b) * v) / (u * u + v * v), 0, 1)
                    if u or v
                    else 0
                )
                dist = (x - a - u * t) ** 2 + (y - b - v * t) ** 2
                mask = dist <= r * r
                if kind == "via" and layer == "F":
                    metal[
                        dist <= (drill / 2 + 0.02) ** 2,
                        np.searchsorted(z, layers["F"]) : np.searchsorted(
                            z, layers["B"]
                        )
                        + 1,
                    ] = voltage
            plane[mask] = voltage
    assert np.nanmax(metal) == 0.5 and np.nanmin(metal) == -0.5
    ids = np.arange(metal.size).reshape(metal.shape)
    edges = []
    for axis in range(3):
        m = np.moveaxis(ids, axis, 0)
        i, j = [np.moveaxis(a, 0, axis) for a in (m[:-1], m[1:])]
        weight = (
            (step * 0.01) ** 2 * er / dz
            if axis == 2
            else (np.r_[dz * er, 0] + np.r_[0, dz * er]) / 2
        )
        edges.append((i.ravel(), j.ravel(), np.broadcast_to(weight, i.shape).ravel()))
    i, j, g = (np.concatenate(col) for col in zip(*edges))
    L = coo_matrix(
        (np.r_[g, g, -g, -g], (np.r_[i, j, i, j], np.r_[i, j, j, i]))
    ).tocsr()
    f = np.isnan(metal.ravel())
    v = np.nan_to_num(metal.ravel())
    A = L[f][:, f]
    diag = A.diagonal()
    v[f], info = cg(
        A,
        -(L @ v)[f],
        M=LinearOperator(A.shape, lambda u: u / diag),
        rtol=1e-7,
        maxiter=1200,
    )
    if info:
        raise RuntimeError((name, step, info))
    return 8.8541878 * np.dot(g, (v[i] - v[j]) ** 2)  # fF at 1 V differential


if __name__ == "__main__":
    data = json.load(open(sys.argv[1]))
    assert len(data["patches"]) == 7
    print(data["sha"], "local differential fF, 60/50/30 um, final change %")
    for name, p in data["patches"].items():
        vals = [energy(data, name, p, h) for h in (6, 5, 3)]
        print(
            name,
            p["center"],
            *[round(v, 2) for v in vals],
            round(100 * (vals[-1] / vals[-2] - 1), 2),
            flush=True,
        )
