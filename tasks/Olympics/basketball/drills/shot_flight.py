"""Propagate the private ball model through empty space to the rim plane.
These are pre-contact estimates used in candidate selection.  The full model
with a moving robot, board, rim and cords determines the actual score.
"""

from xml.etree import ElementTree as ET
import mujoco as mj
from mujoco.rollout import rollout
import numpy as np


class Flight:
    def __init__(self, scene):
        xml = ET.parse(scene)
        doc = ET.Element("mujoco")
        doc.append(xml.find("option"))
        world = ET.SubElement(doc, "worldbody")
        world.append(xml.find('worldbody/body[@name="basketball"]'))
        self.m = mj.MjModel.from_xml_string(ET.tostring(doc, encoding="unicode"))
        if self.m.nv != 6 or self.m.opt.timestep != 0.00025:
            raise ValueError("Incompatible ball model")
        self.d = mj.MjData(self.m)

    def __call__(self, y):
        # Reset orientation to identity and express angular rate in the world
        # frame. The spherical ball is isotropic, including its inertia.
        y = np.atleast_2d(y)
        if not np.isfinite(y).all() or y.shape[1] != 9:
            raise ValueError("Expected centre and two velocities")
        x = np.c_[np.zeros(len(y)), y[:, :3], np.ones(len(y)), np.zeros((len(y), 3)), y[:, 3:9]]
        r, _ = rollout(self.m, self.d, x, nstep=3650)
        p = r[:, :, 1:4]
        z = p[:, :, 2]
        lower = (z[:, :-1] >= 3.041) & (z[:, 1:] < 3.041)
        valid = lower.any(1)
        idx = lower.argmax(1)
        n = np.arange(len(y))
        a, b = p[n, idx], p[n, idx + 1]
        f = ((3.041 - a[:, 2]) / np.where(valid, b[:, 2] - a[:, 2], 1.0))[:, None]
        delta = (a + f * (b - a))[:, :2] - [2.4, 0.0]
        t = self.m.opt.timestep * (idx + 1 + f.ravel())
        xs = p[:, :, 0] - 2.4
        dx = np.hypot(xs, p[:, :, 1]) - 0.234
        gap = np.hypot(dx, z - 3.041) - 0.129
        near = np.where(xs < 0, gap, 1.0).min(1)
        far = np.where(xs >= 0, gap, 1.0).min(1)
        out = np.c_[delta, near, far, t]
        out[~valid] = [9.0, 9.0, -1.0, -1.0, 0.0]
        return out
