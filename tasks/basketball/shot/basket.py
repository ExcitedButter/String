"""Free passive hoop net from O01. A single home key initializes the shot."""

import math
from xml.etree import ElementTree as ET
import numpy as np

RIM_CENTRE, HOOP_X, RIM_RADIUS, BALL = 3.041, 2.4, 0.234, 2


def numbers(a):
    return " ".join(f"{v:.10g}" for v in np.ravel(a))


def tag(parent, element, **kwargs):
    return ET.SubElement(
        parent,
        element,
        {key: val if isinstance(val, str) else numbers(val) for key, val in kwargs.items()},
    )


LOOPS = 12
SECTIONS = ((0.066, 0.130), (0.052, 0.135), (0.012, 0.132))
MASS = 0.0055
STIFFNESS = (0.133, 0.058, 0.019)
DAMPING = (0.045, 0.019, 0.009)
NET = 1 << 10


def attach(root):
    """Insert passive net DOFs after the actuated robot and before the free basketball."""
    world = root.find("worldbody")
    ball = world.find('body[@name="basketball"]')
    world.remove(ball)
    tendon = root.find("tendon")
    if tendon is None:
        tendon = tag(root, "tendon")
    for i in range(LOOPS):
        theta = math.tau * (i + 0.5) / LOOPS
        e, f = math.cos(theta), math.sin(theta)
        anchor = [HOOP_X + RIM_RADIUS * e, RIM_RADIUS * f, RIM_CENTRE - 0.015]
        parent = world
        r = RIM_RADIUS
        for j, (rad, height) in enumerate(SECTIONS):
            end = [-e * rad, -f * rad, -height]
            key = f"net_{i:02d}_{j}"
            body = tag(parent, "body", name=key, pos=anchor)
            # Balance the moment of weight at the neutral fabric angle.
            gravity = (
                9.81
                * MASS
                * sum((len(SECTIONS) - k - 0.5) * SECTIONS[k][0] for k in range(j, len(SECTIONS)))
            )
            tag(
                body,
                "joint",
                type="hinge",
                name=key + "_bend",
                axis=[-f, e, 0],
                stiffness=STIFFNESS[j],
                damping=DAMPING[j],
                springref=gravity / STIFFNESS[j],
                armature=1.4e-5,
                limited="false",
            )
            tag(
                body,
                "joint",
                type="hinge",
                name=key + "_swing",
                axis=[e, f, 0],
                stiffness=0.62 * STIFFNESS[j],
                damping=DAMPING[j],
                springref=0.0,
                armature=1.4e-5,
                limited="false",
            )
            tag(
                body,
                "geom",
                name=key,
                type="capsule",
                size=0.0035,
                fromto=[0.0, 0.0, 0.0, *end],
                mass=MASS,
                contype=NET,
                conaffinity=BALL | NET,
                priority=4,
                condim=3,
                solref=[0.004, 0.85],
                solimp=[0.65, 0.88, 0.008],
                friction=[0.145, 0.001, 0.0001],
                rgba=[0.98, 0.98, 0.96, 1.0],
            )
            tag(body, "site", name=key + "_tie", pos=end, size=0.002)
            r -= rad
            tie = tag(
                tendon,
                "spatial",
                name=key + "_weave",
                width=0.0014,
                stiffness=[66, 51, 37][j],
                damping=0.35,
                springlength=[
                    1.76 * r * math.sin(math.pi / LOOPS),
                    2 * r * math.sin(math.pi / LOOPS) + 0.00004,
                ],
            )
            tag(tie, "site", site=key + "_tie")
            tag(tie, "site", site=f"net_{(i + 1) % LOOPS:02d}_{j}_tie")
            parent, anchor = body, end
    world.append(ball)
    return 2 * LOOPS * len(SECTIONS)


def scene_with_home(xml, q0, u0):
    tree = ET.fromstring(xml)
    count = attach(tree)
    position = np.insert(q0, 78, np.zeros(count))

    def full(values):
        return " ".join(format(v, ".17g") for v in values)

    tag(tag(tree, "keyframe"), "key", name="home", qpos=full(position), ctrl=full(u0))
    return ET.tostring(tree, encoding="unicode")
