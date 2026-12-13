"""Offline finite-aperture sensitivity study for H3's folded camera."""

import copy
from dataclasses import dataclass
import mujoco as mj
import numpy as np


@dataclass(frozen=True)
class Fold:
    revision: int = 14
    degrees: float = 37.5
    crossing: float = 7.0  # mm from cap, fixed when pupil moves
    length: float = 16.5
    offset: float = 2.1
    recess: float = 0.0
    station_mm: float = 36.0

    @property
    def distance(self):
        return self.crossing + self.recess

    def origin(self, normal):
        return 2 * self.distance * normal[2] * normal - [0, 0, self.recess]


@dataclass(frozen=True)
class Lens:
    focus_mm: float
    f_number: float = 2.4
    exposure_ms: float = 1.0
    pupil_samples: int = 8

    def __post_init__(self):
        if not np.isfinite(
            [self.focus_mm, self.f_number, self.exposure_ms]
        ).all() or not (
            self.focus_mm > 20
            and self.f_number >= 1
            and 0 < self.exposure_ms <= 2
            and isinstance(self.pupil_samples, int)
            and self.pupil_samples >= 4
            and self.pupil_samples % 2 == 0
        ):
            raise ValueError("Invalid folded lens trial")

    def points(self):
        # Opposite pairs cancel centroid shifts. Equal-area radial strata.
        count = self.pupil_samples // 2
        for i in range(count):
            phi = i * np.pi * (3 - np.sqrt(5))
            point = (
                2.1
                / (2 * self.f_number)
                * np.sqrt((i + 0.5) / count)
                * np.array([np.cos(phi), np.sin(phi), 0.0])
            )
            yield point
            yield -point


def bundle(chief, lens, pupil, fold=Fold()):
    """Return virtual origin, unit directions, mirror acceptance and path in m.
    Hold calibrated chief-ray mapping fixed to isolate focus from breathing.
    All local geometry is expressed in mm before conversion to MuJoCo.
    """
    theta = np.radians(fold.degrees / 2)
    n = np.array([0.0, -np.cos(theta), np.sin(theta)])
    along = np.array([0.0, np.sin(theta), np.cos(theta)])
    reflection = np.eye(3) - 2 * np.outer(n, n)
    unfolded = np.einsum("...i,ij->...j", chief, reflection)
    focus = unfolded * (lens.focus_mm / unfolded[..., 2, None])
    delta = focus - pupil
    frac = (fold.distance * n[2] - pupil.dot(n)) / np.maximum(
        1e-12, np.einsum("...i,i->...", delta, n)
    )
    hit = pupil + frac[..., None] * delta
    offset = np.einsum("...i,i->...", hit - [0, 0, fold.distance], along)
    support = (
        (frac > 0)
        & (frac < 1)
        & (abs(hit[..., 0]) <= 5.75)
        & (abs(offset - fold.offset) <= fold.length / 2)
    )
    length = np.linalg.norm(delta, axis=-1)
    rays = np.einsum("...i,ij->...j", delta / length[..., None], reflection)
    return fold.origin(n) + reflection @ pupil, rays, support, frac * length / 1000


class Exposure:
    """Sample the last integration step ending at frame time, in scratch data."""

    def __init__(self, view, lens):
        self.source = view.plant
        self.view = copy.copy(view)
        self.view.plant = copy.copy(view.plant)
        self.view.plant.data = mj.MjData(view.plant.model)
        self.view.visibility = {}
        self.view.rays = dict(view.rays)
        self.seconds = lens.exposure_ms / 1000
        if self.seconds > view.plant.model.opt.timestep or view.virtual_mm is None:
            raise ValueError("Expected folded camera and exposure within one step")
        self.samples = [bundle(view.rays["wrist_cam"], lens, p, view.fold) for p in lens.points()]

    def capture(self, *, midpoint=False):
        """Use centered integration for timestamped packets, trailing for retention."""
        m, d = self.source.model, self.source.data
        v = self.view
        state = v.plant.data
        total = np.zeros(self.samples[0][2].shape, float)
        masked = np.zeros_like(total, bool)
        # Two-point Gauss integration. Approximate intra-step motion by
        # constant terminal velocity, including quaternion joints.
        for node in (-1 / np.sqrt(3), 1 / np.sqrt(3)):
            state.qpos[:] = d.qpos
            mj.mj_integratePos(m, state.qpos, d.qvel, -self.seconds * ((0 if midpoint else 1) + node) / 2)
            mj.mj_fwdPosition(m, state)
            for v.virtual_mm, v.rays[
                "wrist_cam"
            ], v.wrist_support, v.mirror_m in self.samples:
                image, mask = v.cast("wrist_cam")
                total += image
                masked |= mask
        return np.rint(total / (2 * len(self.samples))).astype(np.uint8), masked
