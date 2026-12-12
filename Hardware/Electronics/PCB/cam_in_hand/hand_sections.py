"""Odd-mode cross section estimates in micrometres and ohms. Requires SciPy and NumPy.
Ideal return planes, rectangular copper, fixed center pitch, no vias or neighboring traces.
Use for sensitivity only. The two inner signal layers are treated as empty except for
the modeled pair. The opposite reference spans the central gap and the far inner layer.
"""

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve


def solve(
    w,
    g,
    h,
    t=35,
    side=0,
    step=10,
    er=4.16,
    inner=False,
    other=1078.0,
    coat=15.24,
    shielded=False,
):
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

    if shielded:
        # Hypothetical symmetric flex. h is copper edge to each shield.
        # Boundary at 1.1 mm is far from the local pair relative to the gap.
        if inner or side or h <= 0 or g <= 0 or g / 2 + w >= 1100:
            raise ValueError("invalid shielded section")
        x = axis([0, g / 2, g / 2 + w, 1100])
        y = axis([-h, 0, t, t + h])
    else:
        x = axis([0, g / 2, g / 2 + w, g / 2 + w + side, 1100, 2200, 7000])
        y = axis(
            [-h, 0, t, t + 116.4, t + 816.4, t + 932.8, other + t]
            if inner
            else [-h, 0, 30.48, t, t + coat, 3500]
        )
    a, b = np.meshgrid(x, y)
    idx = np.arange(a.size).reshape(a.shape)
    metal = (a >= g / 2) & (a <= g / 2 + w) & (b >= 0) & (b <= t)
    ground = (a == 0) | (b == -h) | (a == 7000) | (b == (other + t if inner else 3500))
    if shielded:
        ground |= (a == 1100) | (b == t + h)
    if side:
        ground |= (a >= g / 2 + w + side) & (b >= 0) & (b <= t)

    def cap(e):
        dx, dy = np.diff(x), np.diff(y)
        xc = (x[1:] + x[:-1])[None, :] / 2
        yc = (y[1:] + y[:-1])[:, None] / 2
        if shielded:
            mat = np.full((len(dy), len(dx)), float(e))
        elif inner:
            # Core, near prepreg, blank core, far prepreg and opposing core.
            pp = ((yc > 0) & (yc < t + 116.4)) | ((yc > t + 816.4) & (yc < t + 932.8))
            mat = np.where(pp, e - 0.44, e) + 0 * xc
        else:
            cover = np.where((xc >= g / 2) & (xc <= g / 2 + w), t + coat, 30.48)
            mat = np.where(yc < 0, e, np.where(yc < cover, 3.8, 1.0))
        if e == 1:
            mat[:] = 1.0
        e1 = dy[:, None] * mat
        e2 = dx[None, :] * mat
        wx = (np.pad(e1, ((1, 0), (0, 0))) + np.pad(e1, ((0, 1), (0, 0)))) / 2 / dx
        wy = (
            (np.pad(e2, ((0, 0), (1, 0))) + np.pad(e2, ((0, 0), (0, 1))))
            / 2
            / dy[:, None]
        )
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


def section(w, p, inner, step=8, d=0):
    return solve(
        w - 5 * d,
        p - w + 5 * d,
        (130 if inner else 116.4) * (1 + 0.05 * d),
        15.2 if inner else 35,
        inner=inner,
        step=step,
        er=(4.6 if inner else 4.16) - 0.2 * d,
    )


if __name__ == "__main__":
    for inner, w, p in [
        (False, 170, 350),
        (False, 140, 350),
        (False, 150, 400),
        (False, 210, 650),
        (False, 210, 1000),
        (False, 150, 450),
        (True, 105, 255),
        (True, 105, 262),
        (True, 115, 297),
        (True, 125, 350),
        (True, 140, 450),
        (True, 155, 560),
        (True, 165, 1200),
    ]:
        print(
            inner, w, p, *[section(w, p, inner, 6, d) for d in (0, -1, 1)], flush=True
        )
