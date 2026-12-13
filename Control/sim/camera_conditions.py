"""Repeatable photometric stress cases, not calibrated camera response."""
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass(frozen=True)
class CameraConditions:
    seed: int = 71
    exposure: float = .82
    shadow: float = .15
    blur_px: float = .32
    noise_dn: float = .65
    gloss: float = .04
    grain: float = .012
    obstruction_s: float = 0.

    def render(self, image, name, time_s, world, rays):
        """Shared world-space illumination and grain, view-dependent highlight.

        A moving soft shadow approximates a passing occluder. The surface
        response is procedural, with no privileged identities sent to vision.
        """
        key = ('overhead_cam','overhead_right_cam','oh4_rgb','wrist_cam').index(name)
        rng = np.random.default_rng([self.seed, key, round(time_s*1e6)])
        x,y,z = world.T
        shade = .5+.5*np.tanh((x+.25*y-.18*np.sin(time_s*1.4))/.04)
        grain = np.sin(x*460+z*70)*np.cos(y*310-z*60)
        scale = self.exposure*(1+.05*np.sin(2*time_s))*(1-self.shadow*shade)*(1+self.grain*grain)
        reflection = 255*self.gloss*np.exp(-((rays[:,0]-.16)**2+(rays[:,1]-.32)**2)/.013)
        out = image.reshape(len(x),-1)*scale[:,None]+reflection[:,None]
        if key == 1 and time_s < self.obstruction_s:
            # A foreground strip crossing the right optical path. Do not
            # give the detector a segmentation mask or time of clearance.
            out[(rays[:,0] > -.25) & (rays[:,0] < -.07)] = 27.
        out = out.reshape(image.shape).astype(np.float32)
        if self.blur_px:
            out = cv2.GaussianBlur(out,(0,0),self.blur_px)
        out += rng.normal(0,self.noise_dn,out.shape)
        return np.clip(np.rint(out),0,255).astype(np.uint8)
