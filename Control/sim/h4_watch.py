"""Simulated in-hand visual retention checks, no access to contact scores."""
from h3_grasp import tracking_views, retention_observation
from h3_optics import Exposure
from vial_retention import Retention


class Watch:
    def __init__(self, bench, record=None, *, interior_px=3):
        view = tracking_views(bench)
        roi = (slice(40, 160), slice(112, 272))
        view.rays["wrist_cam"] = view.rays["wrist_cam"][roi]
        view.mirror_m = view.mirror_m[roi]
        view.wrist_support = view.wrist_support[roi]
        view.cal["hand"]["camera"]["K"][:2, 2] -= [112, 40]
        self.view = view
        self.exposure = Exposure(view, bench.wrist_lens)
        self.monitor = Retention(30, interior_px=interior_px)
        self.events = []
        self.interrupted = False
        self.record = record

    def __call__(self, t, phase, range_due):
        if not range_due or phase == "closing":
            return
        image, mask = self.exposure.capture()
        event, zones = retention_observation(self.view, self.monitor, t, image, mask, phase)
        self.events.append(event)
        if self.record:
            self.record(event, image, zones)
        if phase == 'lift' and event['state'] != 'consistent' and not self.interrupted:
            self.interrupted = True
            raise UncertainGrip(event['state'])


class UncertainGrip(Exception):
    """Suspend the simulated task on the first inconsistent observation."""
