"""H2.2 incremental current-step sensitivity, units A, uF, us, ohms, V.
Prescribe converter output current, not feedback dynamics. No absolute rail claim.
"""

import json
import math
import sys

import numpy as np
from scipy.integrate import solve_ivp
from hand_dc import solve


def transient(R, share, scale, edge, delay, ramp, rise=True):
    # Four U1 power contacts then C4, C45 and C20..23.
    caps = np.array([22.0, 10.0, 0.1, 0.1, 0.1, 0.1]) * scale
    esr = np.array([0.005, 0.008, 0.02, 0.02, 0.02, 0.02])
    esl = np.array([1.0, 1.0, 2.0, 2.0, 2.0, 2.0]) * 0.001  # microhenry
    amp = 0.8 if rise else -0.8

    def rates(t, state):
        v, i = state[:6], state[6:]
        load = amp * min(t / edge, 1.0)
        slope = amp * (
            (1 / ramp if delay <= t < delay + ramp else 0.0)
            - (1 / edge if t < edge else 0.0)
        )
        drops = R @ np.r_[share * load, i]
        h = v + esr * i + drops[4:]
        source = (slope + (h / esl).sum()) / (1 / esl).sum()
        return np.r_[i / caps, (source - h) / esl], source - drops[:4]

    end = delay + ramp + 0.15
    sol = solve_ivp(
        lambda t, x: rates(t, x)[0],
        (0, end),
        np.zeros(12),
        rtol=1e-7,
        atol=1e-10,
        max_step=min(0.002, edge / 5),
    )
    assert sol.success
    observed = np.array([rates(t, x)[1] for t, x in zip(sol.t, sol.y.T)])
    target = amp * (np.clip((sol.t - delay) / ramp, 0, 1) - np.minimum(sol.t / edge, 1))
    assert max(abs(sol.y[6:].sum(axis=0) - target)) < 1e-5
    return observed


def check_c20(data):
    """Differential resistance between C20 and U1, including exposed pad."""
    for pitch in (0.04, 0.03, 0.02):
        supply = solve(data, "/HP_CORE", "L1-2", {"U1-26": 0, "C20-1": 0}, pitch)
        ground = solve(data, "/GND", "U2-2", {"U1-105": 0, "C20-2": 0}, pitch)
        delta = np.array([1.0, -1.0])
        values = [delta @ r @ delta for r in (supply, ground)]
        print(
            "C20 pitch",
            pitch,
            "supply return loop mOhm",
            np.round([*values, sum(values)], 4),
        )


def main(data):
    pins = ["U1-26", "U1-54", "U1-76", "U1-91"]
    caps = ["C4", "C45", "C20", "C21", "C22", "C23"]
    print(data["sha"])
    check_c20(data)
    rp = solve(
        data,
        "/HP_CORE",
        "L1-2",
        dict.fromkeys(pins + [c + "-1" for c in caps], 0.0),
        0.03,
    )
    rg = solve(
        data,
        "/GND",
        "U2-2",
        dict.fromkeys(["U1-105"] + [c + "-2" for c in caps], 0.0),
        0.04,
    )
    idx = [0] * 4 + list(range(1, 7))
    R = (rp + rg[np.ix_(idx, idx)]) * 0.001
    assert np.linalg.eigvalsh(R).min() > 0
    for name, share in (
        ("equal", np.ones(4) / 4),
        ("skew", np.array([0.55, 0.15, 0.15, 0.15])),
    ):
        print(name, "1A loop mV", np.round(1000 * R[:4, :4] @ share, 3))
        for scale, edge, delay, ramp in [
            (1, 0.1, 0.1, 0.5),
            (0.5, 0.01, 0.1, 0.5),
            (0.5, 0.01, 1.0, 1.0),
        ]:
            up = transient(R, share, scale, edge, delay, ramp)
            down = transient(R, share, scale, edge, delay, ramp, False)
            assert np.allclose(up, -down)
            print(
                name,
                scale,
                edge,
                delay,
                ramp,
                "worst incremental mV each pin",
                np.round(1000 * up.min(axis=0), 2),
            )
    for pin in pins:
        pad = next(t for t in data["geom"] if t[7] == pin)
        center = np.mean(pad[4:6], axis=0)
        exits = [
            t
            for t in data["geom"]
            if t[1] == "/HP_CORE"
            and t[0] == "trace"
            and t[6] < 0.254
            and max(math.dist(p, center) for p in t[4:6]) < 1
        ]
        length = sum(math.dist(*t[4:6]) for t in exits)
        # Uniform isolated copper estimate, includes segments inside pads.
        r = sum(0.01724 * math.dist(*t[4:6]) / (2 * t[6] * 0.035) for t in exits)
        print(
            pin,
            "mm, mOhm 20C, mW 85C at .55A",
            round(length, 4),
            round(r, 4),
            round(0.55**2 * r * (1 + 0.00393 * 65), 4),
        )


if __name__ == "__main__":
    main(json.load(open(sys.argv[1])))
