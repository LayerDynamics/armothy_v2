"""Nominal envelope and design sensitivity in mm. No measured tolerances implied."""

import math
import itertools


def fit():
    # Supplier preliminary package, fig 10-1 and table 9-1. Nominal center offset.
    corners = ((5.267 / 2 + 0.2475), (4.493 / 2 + 0.036))
    # Proposed design allocations only, inclusive of hole size, fixture and placement.
    for misalign, well_error in itertools.product((0, 0.10, 0.20), (0, -0.025)):
        gap = 4.05 + well_error - math.hypot(*corners) - misalign
        print(
            f"radial error {misalign:.3f}, well radius error {well_error:.3f}, clearance {gap:.4f}"
        )
        assert gap > 0
    # Assumes the full-diameter thread begins at the rearmost mechanical face.
    for image_z in (0.190, 0.265, 0.340):
        low = 3.8 + 0.30 - image_z
        high = 9.1 - 3 - image_z
        print(
            f"image z {image_z:.3f} candidate rear-face distance [{low:.3f}, {high:.3f}]"
        )
    for error in (0.025, 0.05, 0.10):
        for distance in (200, 500, 1000):
            print(
                f"pitch error {error:.3f}, range {distance}, scale error {error * distance / 42:.3f}"
            )


if __name__ == "__main__":
    fit()
