"""Odd-mode cross section estimates in micrometres and ohms. Requires SciPy and NumPy.
Ideal return planes, rectangular copper, fixed center pitch, no vias or neighboring traces.
Use for sensitivity only. The two inner signal layers are treated as empty except for
the modeled pair. The opposite reference spans the central gap and the far inner layer.
"""

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve


def solve(w, g, h, t=35, side=0, step=10, er=4.2, inner=False, other=1078.0, coat=12):
    def axis(keys):
        out = []
        keys = sorted(set(keys))
        for a, b in zip(keys, keys[1:]):
            out.extend(
                np.linspace(
                    a,
                    b,
                    int(
                        np.ceil(
                            (b - a)
                            / min(
                                step * max(1, abs(a) / 600), step * max(1, abs(b) / 600)
                            )
                        )
                    )
                    + 1,
                )[:-1]
            )
        return np.array(out + [keys[-1]])

    x = axis([0, g / 2, g / 2 + w, g / 2 + w + side, 1100, 2200, 7000])
    y = axis([-h, 0, t, t + coat, other + t if inner else 3500])
    a, b = np.meshgrid(x, y)
    idx = np.arange(a.size).reshape(a.shape)
    metal = (a >= g / 2) & (a <= g / 2 + w) & (b >= 0) & (b <= t)
    ground = (a == 0) | (b == -h) | (a == 7000) | (b == (other + t if inner else 3500))
    if side:
        ground |= (a >= g / 2 + w + side) & (b >= 0) & (b <= t)

    def cap(e):
        dx, dy = np.diff(x), np.diff(y)
        ey = np.where(
            (y[1:] <= 0) | inner,
            e,
            np.where(y[1:] <= t + coat, 3.5 if e != 1 else 1, 1),
        )
        wx = ((np.r_[0, dy * ey] + np.r_[dy * ey, 0]) / 2)[:, None] / dx
        wy = ((np.r_[0, dx] + np.r_[dx, 0]) / 2)[None, :] * (ey / dy)[:, None]
        u = np.r_[idx[:, :-1].ravel(), idx[:-1, :].ravel()]
        v = np.r_[idx[:, 1:].ravel(), idx[1:, :].ravel()]
        k = np.r_[wx.ravel(), wy.ravel()]
        M = coo_matrix(
            (np.r_[k, k, -k, -k], (np.r_[u, v, u, v], np.r_[u, v, v, u]))
        ).tocsr()
        unk = (~(ground | metal)).ravel()
        V = metal.astype(float).ravel()
        V[unk] = spsolve(M[unk][:, unk], -(M @ V)[unk])
        return ((M @ V)[metal.ravel()]).sum() * 8.8541878e-12

    return round(2 / (299792458 * np.sqrt(cap(1) * cap(er))), 2)


if __name__ == "__main__":
    print("Section, mesh um, nominal ohms, low scenario, high scenario")
    for label, w, c, h, t, inner in [
        ("fan", 140, 450, 130, 15.2, True),
        ("open", 165, 1200, 130, 15.2, True),
        ("open2", 155, 560, 130, 15.2, True),
        ("USB", 160, 350, 116.4, 35, False),
        ("CK", 105, 255, 130, 15.2, True),
        ("D0", 105, 262, 130, 15.2, True),
        ("previous wide gap", 125, 1200, 130, 15.2, True),
        ("F escape", 125, 350, 116.4, 35, False),
    ]:
        for step in [5]:
            print(
                label,
                step,
                *[
                    solve(w + d, c - w - d, h * f, t, step=step, inner=inner, er=e)
                    for d, f, e in [(0, 1, 4.2), (5, 0.95, 4.4), (-5, 1.05, 4)]
                ],
            )
