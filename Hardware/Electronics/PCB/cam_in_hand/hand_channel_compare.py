"""Compare paired H2.2 camera sweeps. Input is the external RUN directory."""

import json
from pathlib import Path
import sys
import numpy as np


def compare(root, meshes):
    factors = ("flex Z", "extra path", "connector", "D1 offset", "board Z", "endpoints")
    first = None
    for mesh in meshes:
        rows = json.loads((root / f"channel-{mesh}-screen.json").read_text())
        ids = [r[:4] for r in rows]
        if first is None:
            first = ids
        if ids != first or len(set(map(str, ids))) != 1458:
            raise ValueError("mismatched scenario grid")
        all_cases = np.array([r[4:] for r in rows])
        if not np.isfinite(all_cases).all() or all_cases.shape != (1458, 4, 13):
            raise ValueError("unexpected data")
        base = all_cases[:, 0, :]
        diff = all_cases[:, 1:, :] - base[:, None, :]
        # Same order as itertools.product in hand_channel. Hold all other factors fixed.
        grid = base.reshape(6, 3, 3, 3, 3, 3, 13)
        print("mesh", mesh, "max swing at 480/800/1000, percentage points then ps")
        for i, name in enumerate(factors):
            spread = np.ptp(grid, axis=i).reshape(-1, 13).max(axis=0)
            print(name, np.round(spread[[4, 5, 6, 10, 11, 12]], 4))
        core = grid[:3]
        spread = np.ptp(core, axis=0).reshape(-1, 13).max(axis=0)
        print("flex 85/100/115 only", np.round(spread[[4, 5, 6, 10, 11, 12]], 4))
        print(
            "pessimistic change at the three rates, percentage points",
            np.min(diff[:, 0, 4:7], axis=0),
        )
        print("cases with lower opening", np.sum(diff[:, 0, 4:7] < 0, axis=0))
        for j, name in enumerate(("both", "CK only", "D1 only")):
            print(name, np.round(abs(diff[:, j, [4, 5, 6, 10, 11, 12]]).max(axis=0), 4))
        if mesh == meshes[0]:
            ref = base
            delta = diff
        else:
            for label, v in (
                ("base", base - ref),
                ("both delta", diff[:, 0] - delta[:, 0]),
            ):
                print(
                    "mesh difference",
                    label,
                    np.round(abs(v).max(axis=0)[[4, 5, 6, 10, 11, 12]], 5),
                )


if __name__ == "__main__":
    compare(Path(sys.argv[1]), [int(x) for x in sys.argv[2:]] or [50, 40])
