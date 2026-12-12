"""H2.2 differential camera-to-P4 channel sensitivity, SI units except where indicated."""

import argparse
import hashlib
import itertools
import json
import math
import re
from hand_sections import solve
from pathlib import Path
import numpy as np

F = np.arange(1, 401) * 1e7
W = 2j * np.pi * F
REF = 100.0
PINS = {"CK": (14, 16, 44, 45), "D1": (20, 22, 47, 46)}
# hand_sections.section(width, representative pitch, inner, step=6)
Z = {
    "F": {140: 100.55, 150: 100.31},
    "In2": {105: 97.07, 115: 97.76, 125: 98.30, 140: 98.17, 155: 96.55, 165: 98.17},
}


def cascade(*parts):
    result = parts[0]
    for part in parts[1:]:
        result = result @ part
    return result


def abcd(a, b, c, d):
    return np.stack(np.broadcast_arrays(a, b, c, d), axis=-1).reshape(-1, 2, 2)


def shunt(pf):
    return abcd(1, 0, W * pf * 1e-12, 1)


def line(mm, z, er, db_per_cm=0):
    # Loss envelope proportional to frequency. No roughness/dispersion fit.
    g = mm * (W * np.sqrt(er) / 299792458000 + db_per_cm * F / 1e10 * np.log(10) / 20)
    return abcd(np.cosh(g), z * np.sinh(g), np.sinh(g) / z, np.cosh(g))


def from_s(a, b, c, d):
    # S11, S12, S21, S22 referenced to 100 ohms
    if np.min(abs(c)) < 1e-6:
        raise ValueError("vanishing forward transmission")
    return abcd(
        (1 + a) * (1 - d) + b * c,
        REF * ((1 + a) * (1 + d) - b * c),
        ((1 - a) * (1 - d) - b * c) / REF,
        (1 - a) * (1 + d) + b * c,
    ) / (2 * c[:, None, None])


def responses(m, rs=100, rl=100):
    a, b, c, d = m[:, 0, 0], m[:, 0, 1], m[:, 1, 0], m[:, 1, 1]
    x, y = a * rl + b, c * rl + d
    return (x - REF * y) / (x + REF * y), (rl + rs) / (x + rs * y)


def route(geom, pair, i):
    net = "/CSI_" + pair + ("_P", "_N")[i]
    pads, edges, vias = {}, [], {}
    for kind, n, _, layer, a, b, r, p in geom:
        if n != net:
            continue
        if kind == "pad":
            pads[p] = tuple(round((x + y) / 2, 6) for x, y in zip(a, b))
        elif kind == "trace":
            edges.append((layer, tuple(a), tuple(b), round(2000 * r)))
        elif kind == "via":
            vias[tuple(a)] = True
    j, u = "J4-" + str(PINS[pair][i]), "U1-" + str(PINS[pair][2 + i])
    if set(pads) != {j, u} or len(vias) != 2:
        raise ValueError(net)
    pos = pads[j]
    groups = [[]]
    while edges:
        matches = [e for e in edges if pos in e[1:3]]
        if len(matches) != 1:
            raise ValueError((net, pos, matches))
        edge = matches[0]
        edges.remove(edge)
        layer, a, b, w = edge
        if layer != ("F", "In2", "F")[len(groups) - 1]:
            raise ValueError(layer)
        groups[-1].append((math.dist(a, b), Z[layer][w], 3.25 if layer == "F" else 4.4))
        pos = b if a == pos else a
        if pos in vias:
            if (pos[0] > 123) != (len(groups) == 1):
                raise ValueError("launch order")
            del vias[pos]
            groups.append([])
    if pos != pads[u] or vias or not all(groups):
        raise ValueError(net)
    return groups


def pcb_sections(pair, geom, scale):
    # Preserve section boundaries on both legs by normalized distance within each run.
    sections = []
    routes = [route(geom, pair, i) for i in range(2)]
    for run in zip(*routes):
        lengths = [np.cumsum(np.array(v)[:, 0]) for v in run]
        frac = [v / v[-1] for v in lengths]
        cuts = np.unique(np.r_[0.0, *frac])
        parts = []
        for a, b in zip(cuts, cuts[1:]):
            z = np.mean(
                [
                    v[min(len(v) - 1, np.searchsorted(f, (a + b) / 2))][1]
                    for f, v in zip(frac, run)
                ]
            )
            parts.append(
                line(
                    (b - a) * np.mean([v[-1] for v in lengths]),
                    z * scale,
                    run[0][0][2],
                    0.035,
                )
            )
        sections.append(cascade(*parts))
    return sections


def via(root, key, mesh, mode, sha, reverse=False):
    waves = []
    for port in (1, 2):
        path = root / f"{key}-{mesh}-{mode}-{port}"
        log = (path / "solver.log").read_text().lower()
        result = (path / "result.log").read_text()
        decay = re.findall(r"energy:.*?\(\s*(-?[0-9.]+)db\)", log)
        if not decay or float(decay[-1]) > -50 or "time for " not in log:
            raise ValueError(("unconfirmed decay", path, decay[-1:]))
        if (
            not result.startswith(f"{sha} {key} ")
            or "warning" in log
            or "error:" in log
            or "speed:" not in log
            or "error:" in result.lower()
        ):
            raise ValueError(path)
        f, r, i, t, q = np.loadtxt(path / "waves.txt").T
        if not np.array_equal(f, F):
            raise ValueError(path)
        waves.append((r + 1j * i, t + 1j * q))
    if reverse:
        waves.reverse()
    (a, c), (d, b) = waves
    s = abcd(a, b, c, d)
    err = max(abs(b - c))
    gain = np.linalg.svd(s, compute_uv=False).max()
    print(key, mesh, mode, "reciprocity", round(err, 6), "max singular", round(gain, 6))
    if not (np.isfinite(s).all() and err < 0.01 and gain < 1.01):
        raise ValueError(key)
    return from_s(a, b, c, d)


def assembly(zflex, extra, contact, offset=0):
    # KLT p6 center distances, not copper lengths. Extra path includes breakout and bends.
    neck = 35 - 8 - 5.2
    flex = line(neck + 4 + 2.6 + extra + offset, zflex, 3.2, 0.065)
    # Both halves of DF30. 0.9 mm board separation plus assumed contact detour.
    path, z, pad = contact
    return cascade(flex, shunt(pad), line(0.9 + path, z, 3.1, 0.08), shunt(pad))


def measured(path):
    # 100 ohm differential reference, camera package land to J4 PCB land.
    a = np.loadtxt(path, delimiter=",")
    if a.shape != (400, 9) or not np.array_equal(a[:, 0], F):
        raise ValueError(path)
    s = a[:, 1::2] + 1j * a[:, 2::2]
    if (
        not np.isfinite(s).all()
        or np.linalg.svd(s.reshape(-1, 2, 2), compute_uv=False).max() > 1.01
    ):
        raise ValueError(path)
    return from_s(*s.T)


def db(x):
    return 20 * np.log10(abs(x))


def opening(ck, data, rate):
    # Differential NRZ, clock edges at bit boundaries. Gaussian 350 ps 10-90%.
    # Square-wave zero crossing from odd harmonics, followed by half-UI sampling.
    ui = 1 / rate
    smooth = np.exp(-0.5 * (2 * np.pi * F * 350e-12 / 2.5631) ** 2)
    k = round(rate / 2 / 1e7)
    odd = np.arange(1, 401 // k + 1, 2)
    odd = odd[odd * k <= 400]
    idx = k * odd - 1
    spectrum = ck[idx] * smooth[idx] / odd
    t = -np.angle(ck[k - 1]) / (np.pi * rate)
    for _ in range(4):
        phasors = spectrum * np.exp(W[idx] * t)
        t -= phasors.imag.sum() / (phasors * W[idx]).imag.sum()
    if abs(phasors.imag.sum()) > 1e-7 or abs(t) > ui:
        raise ValueError("clock crossing")
    # Response to one bit starting at t=0. Include DC by unity extrapolation.
    fft_n = 16384
    resp = (
        np.fft.irfft(
            np.r_[1.0, data * smooth * np.sinc(F * ui) * np.exp(-W * ui / 2)], fft_n
        )
        * fft_n
        * 1e7
        * ui
    )
    # First 50% crossing on either side of the clock-referenced sample.
    phase = np.linspace(-0.55, 0.55, 111)
    times = t + (0.5 + np.arange(-16, 17)[:, None] + phase) * ui
    ix = (times * 1e7 * fft_n) % fft_n
    base = ix.astype(int)
    taps = resp[base] + (ix - base) * (resp[(base + 1) % fft_n] - resp[base])
    aperture = 2 * taps[16] - abs(taps).sum(axis=0)
    center = len(phase) // 2
    if aperture[center] <= 0.5:
        return aperture[center] * 100, t * 1e12, 0.0

    def margin(values):
        hits = np.flatnonzero(values <= 0.5)
        if not len(hits):
            return 0.55
        i = hits[0]
        return 0.01 * (i - 1 + (values[i - 1] - 0.5) / (values[i - 1] - values[i]))

    half = min(margin(aperture[center:]), margin(aperture[center::-1]))
    return aperture[center] * 100, t * 1e12, half * ui * 1e12


def run(d, root, mesh, meas):
    contacts = [(0.3, 80, 0.14), (0.9, 100, 0.075), (1.5, 120, 0.035)]
    # Order of each product starts at the reference scenario.
    if meas:
        modules = [("measured", *[measured(meas / (k + ".csv")) for k in PINS])]
    else:
        # Geometric stress cases alongside the three assumed impedance values.
        sections = [(75, 90), (40, 120), (30, 150)]
        zs = [
            solve(w, 75, (span - 12) / 2, 12, step=2, er=3.2, shielded=True)
            for w, span in sections
        ]
        print("shielded flex scenarios", list(zip(sections, map(float, zs))))
        modules = []
        for z, x, c, skew in itertools.product(
            (100, 85, 115, *zs), (1.6, 0, 4), (1, 0, 2), (0, -1, 1)
        ):
            modules.append(
                (
                    f"{z}/{x}/{c}/{skew}",
                    assembly(z, x, contacts[c]),
                    assembly(z, x, contacts[c], skew),
                )
            )
    boards = {}
    for pair in PINS:
        key = "CSI_" + pair
        cpu = via(root, key + "_0", mesh, "filled", d["sha"], True)
        cam = [
            via(root, key + "_1", mesh, m, d["sha"])
            for m in ("filled", "no_inner_lands")
        ]
        for scale in (1, 0.94, 1.06):
            a, b, c = pcb_sections(pair, d["geom"], scale)
            boards[pair, scale] = [cascade(a, v, b, cpu, c) for v in cam]
    rates = [480e6, 800e6, 1e9]
    rows = []
    for (name, clock, data), scale, (rs, rl) in itertools.product(
        modules, (1, 0.94, 1.06), ((100, 100), (85, 110), (115, 90))
    ):
        links = []
        for pair, module in zip(PINS, (clock, data)):
            links.append(
                [
                    responses(cascade(shunt(0.25), module, board, shunt(0.35)), rs, rl)
                    for board in boards[pair, scale]
                ]
            )
        metrics = []
        for j, k in ((0, 0), (1, 1), (1, 0), (0, 1)):
            (rc, hc), (rd, hd) = links[0][j], links[1][k]
            eyes = [opening(hc, hd, r) for r in rates]
            metrics.append(
                [
                    db(max(abs(rc))),
                    db(max(abs(rd))),
                    db(hc[23]),
                    db(hd[23]),
                    *[e[0] for e in eyes],
                    *[e[1] for e in eyes],
                    *[e[2] for e in eyes],
                ]
            )
        rows.append((name, scale, rs, rl, *metrics))
    names = [
        "CK peak reflection dB",
        "D1 peak reflection dB",
        "CK transfer 240MHz dB",
        "D1 transfer 240MHz dB",
        "480 opening %",
        "800 opening %",
        "1000 opening %",
        "480 clock ps",
        "800 clock ps",
        "1000 clock ps",
        "480 half margin ps",
        "800 half margin ps",
        "1000 half margin ps",
    ]
    a, b, ck_only, d1_only = np.array([r[-4:] for r in rows]).transpose(1, 0, 2)
    for v in (ck_only, d1_only):
        assert np.isfinite(v).all()
        print(
            "single change",
            "CK" if v is ck_only else "D1",
            "max absolute changes",
            np.round(abs(v - a).max(axis=0), 5),
        )
    if not np.isfinite([a, b]).all():
        raise ValueError("invalid result")
    print(
        "mesh",
        mesh,
        "cases",
        len(rows),
        "reference, alternative, baseline bounds, delta min/max, delta positive count",
    )
    for label, u, v in zip(names, a.T, b.T):
        delta = v - u
        print(
            label,
            *np.round([u[0], v[0], u.min(), u.max(), delta.min(), delta.max()], 5),
            sum(delta > 0),
        )
    for j in range(4, 7):
        delta = b[:, j] - a[:, j]
        print(
            names[j],
            "min/max delta cases",
            rows[delta.argmin()][:4],
            rows[delta.argmax()][:4],
        )
    return rows


def test():
    t = line(28.4, 100, 3.2)
    r, h = responses(t)
    np.testing.assert_allclose(r, 0, atol=1e-14)
    np.testing.assert_allclose(h, np.exp(-W * 28.4 * np.sqrt(3.2) / 299792458000))
    np.testing.assert_allclose(from_s(r, h, h, r), t, atol=1e-12)
    for rate in (480e6, 800e6, 1e9):
        eye, delay, margin_ps = opening(h, h, rate)
        assert (
            abs(margin_ps - (1e12 / (2 * rate) - 0.67449 * 350 / 2.5631)) < 0.5
            and 99 < eye < 100.1
            and abs(delay - 28.4 * np.sqrt(3.2) / 0.299792458) < 0.01
        )
    # Unequal-port reflections expose port order mistakes.
    q = cascade(shunt(0.25), line(10, 80, 3))
    rev = cascade(line(10, 80, 3), shunt(0.25))
    x, y = responses(q)
    z, w = responses(rev)
    np.testing.assert_allclose(from_s(x, w, y, z), q, atol=1e-12)


if __name__ == "__main__":
    test()
    parser = argparse.ArgumentParser()
    parser.add_argument("field", type=Path)
    parser.add_argument("root", type=Path)
    parser.add_argument("mesh", type=int, nargs="+")
    parser.add_argument("--measured", type=Path)
    args = parser.parse_args()
    d = json.loads(args.field.read_text())
    board = Path(__file__).parent / "hand_H2_2/Armothy_Hand.kicad_pcb"
    if hashlib.sha256(board.read_bytes()).hexdigest() != d["sha"]:
        raise ValueError("stale extraction")
    print(d["sha"])
    for key in PINS:
        for i in range(2):
            print(
                key,
                i,
                [round(sum(t[0] for t in r), 6) for r in route(d["geom"], key, i)],
            )
    for mesh in args.mesh:
        rows = run(d, args.root, mesh, args.measured)
        with (
            args.root
            / f"channel-{mesh}-{'measured' if args.measured else 'screen'}.json"
        ).open("x") as out:
            json.dump(rows, out, allow_nan=False)
