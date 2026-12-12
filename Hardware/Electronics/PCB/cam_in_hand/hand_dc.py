"""Finite-difference DC screening of extracted hand copper. Units mm, A, mV.
Run with Python, NumPy and SciPy. Copper only. Loads are design scenarios.
"""

import numpy as np
import sys
import json
import math
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.sparse.linalg import splu
from collections import defaultdict


def solve(data, net, src, loads, pitch):
    rho = 0.01724  # milliohm mm at 20 C
    z = {
        "F": 0.0175,
        "In1": 0.159,
        "In2": 0.3042,
        "In3": 1.2522,
        "In4": 1.3974,
        "B": 1.5389,
    }
    rows = [t for t in data["geom"] if t[1] == net]
    contacts = defaultdict(list)
    barrels = defaultdict(list)
    edges = []
    count = 0
    for layer, depth in z.items():
        plane = layer in ("In1", "In4")
        if plane and net != "/GND":
            continue
        h = 0.2 if plane else pitch

        def grid(x, y):
            return round((x - 100) / h), round((y - 80) / h)

        mask = np.zeros(tuple(i + 1 for i in grid(156, 132)), bool)
        if plane:
            mask[:] = np.array([list(line) for line in data["planes"][layer]]) == "1"
        pads = []
        vias = []
        for k, n, dr, side, (a, b), (c, d), r, ref in rows:
            if side not in (layer, "*"):
                continue
            pt = grid((a + c) / 2, (b + d) / 2)
            if k == "via":
                vias.append((pt, dr))
            if k == "pad":
                pads.append((pt, ref))
                if side == "*":
                    vias.append((pt, 0.2))
            if plane:
                mask[pt] = True
                continue
            i, j = grid(min(a, c) - r, min(b, d) - r)
            ii, jj = grid(max(a, c) + r, max(b, d) + r)
            assert min(i, j) >= 0
            sub = mask[i : ii + 1, j : jj + 1]
            if k == "pad":
                sub[:] = True
                continue
            x, y = np.ogrid[i : ii + 1, j : jj + 1]
            x = x * h + 100 - a
            y = y * h + 80 - b
            u, v = c - a, d - b
            t = np.clip((x * u + y * v) / (u * u + v * v), 0, 1) if u or v else 0
            sub |= (x - u * t) ** 2 + (y - v * t) ** 2 <= r * r
        ids = np.full(mask.shape, -1, np.int32)
        ids[mask] = np.arange(count, count + mask.sum())
        count += mask.sum()
        for pt, ref in pads:
            contacts[ref].append(ids[pt])
        for k, (pt, dr) in enumerate(vias):
            barrels[k].append((ids[pt], depth, dr))
        for a, b in [(ids[:-1, :], ids[1:, :]), (ids[:, :-1], ids[:, 1:])]:
            both = (a >= 0) & (b >= 0)
            edges.append(
                (
                    a[both],
                    b[both],
                    np.full(
                        both.sum(), (0.035 if layer in ("F", "B") else 0.0152) / rho
                    ),
                )
            )
    for points in barrels.values():
        for (i, d, dr), (j, e, _) in zip(points, points[1:]):
            edges.append(([i], [j], [math.pi * dr * 0.020 / (rho * (e - d))]))
    a, b, g = [np.concatenate(col) for col in zip(*edges)]
    assert min(a.min(), b.min()) >= 0
    L = coo_matrix(
        (np.r_[g, g, -g, -g], (np.r_[a, b, a, b], np.r_[a, b, b, a])),
        shape=(count, count),
    ).tocsc()
    _, groups = connected_components(L, directed=False)
    assert contacts[src]
    idx = groups == groups[contacts[src][0]]
    for ref in loads:
        assert contacts[ref] and idx[contacts[ref]].all(), (net, ref)
    idx[contacts[src]] = False
    rhs = np.zeros((count, len(loads)))
    for j, ref in enumerate(loads):
        rhs[contacts[ref], j] = 1 / len(contacts[ref])
    A = L[idx][:, idx]
    V = splu(A).solve(rhs[idx])
    assert np.max(abs(A @ V - rhs[idx])) < 1e-6
    R = rhs[idx].T @ V
    assert np.allclose(R, R.T)
    currents = np.array(list(loads.values()))
    drops = R @ currents
    print(net, "from", src, "pitch", pitch, "mOhm self, mV combined, A")
    for pin, res, v, amps in zip(loads, R.diagonal(), drops, currents):
        print(pin, round(res, 3), round(v, 3), amps)
    print("loss mW", round(currents @ drops, 3))
    return R


if __name__ == "__main__":
    data = json.load(open(sys.argv[1]))
    pitch = float(sys.argv[2])
    print(data["sha"])
    if len(sys.argv) < 4:
        solve(
            data,
            "/HP_CORE",
            "L1-2",
            dict.fromkeys(["U1-26", "U1-54", "U1-76", "U1-91"], 0.25),
            pitch,
        )
        solve(
            data,
            "/V1V8",
            "U5-5",
            {"U1-21": 0.05, "U1-62": 0.05, "J4-7": 0.05, "J4-18": 0.05, "U40-E8": 0.05},
            pitch,
        )
        solve(
            data,
            "/V3V3",
            "L2-2",
            {
                "U2-4": 0.45,
                "U1-75": 0.1,
                "U1-77": 0.1,
                "U1-9": 0.03,
                "U1-51": 0.03,
                "U1-85": 0.03,
                "U1-96": 0.03,
                "U1-101": 0.03,
                "U1-102": 0.03,
                "U5-1": 0.25,
                "U40-B1": 0.15,
                "U40-D1": 0.15,
                "U30-2": 0.03,
                "U6-1": 0.08,
                "U7-1": 0.10,
                "U8-1": 0.04,
                "U40-E6": 0.02,
                "U40-E7": 0.02,
                "U41-5": 0.005,
            },
            pitch,
        )
    else:
        # DC equivalent of conversion at U2. U3 ground is reference, excluding harness.
        # Camera and ranging device currents split over their assigned return pads.
        sinks = {
            "U1-105": 1.48,
            "U2-2": -0.55,
            "U5-2": 0,
            "U30-3": 0.03,
            "U41-3": 0.005,
        }
        for prefix, total in [("J4-", 0.28), ("U40-", 0.43)]:
            pins = sorted(
                set(
                    t[7]
                    for t in data["geom"]
                    if t[1] == "/GND" and t[7].startswith(prefix)
                )
            )
            sinks.update(dict.fromkeys(pins, total / len(pins)))
        assert abs(sum(sinks.values()) - 1.675) < 1e-6
        solve(data, "/GND", "U3-2", sinks, pitch)
