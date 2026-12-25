"""The two-storey building of the footsteps scene, shared by step_sound.py and render_walk.py.

The robot stands on the ground floor at ROBOT facing +y. The ground-floor room is ROOM (x, y, height) with the robot at LISTENER inside
it; its ceiling (z = CEIL) is the underside of the upper floor, whose walking surface is at z = UPPER.
A path is where the simulated walk (gen_walk.py: along +x of its own frame from x = 0) is laid on the upper floor: a start point (x, y on
the floor plan, relative to the robot) and a heading (degrees: 0 = to the robot's right, 90 = straight ahead, 180 = to its left)."""
import numpy as np
ROBOT = [0.0, 0.0, 0.0]
ROOM, LISTENER = (10.0, 8.0, 2.6), (5.0, 3.0)                                  # the room, and where the robot stands in it (m from the room's left and back walls)
CEIL, UPPER = 2.6, 2.75
PATHS = {"left": dict(start=(1.3, 1.3), heading=180.0, answer="they ran off to the robot's left"),
         "right": dict(start=(-1.3, 1.3), heading=0.0, answer="they ran off to the robot's right"),
         "ahead": dict(start=(0.0, -0.9), heading=90.0, answer="they ran straight ahead, away from the robot")}
FLOOR = dict(material="wood", h=0.022, damp=40.0, size=(3.6, 2.4))             # assumed: one bay of a timber floor (22 mm boards) between its bearing walls


def path(direction, seed):
    """Start (x, y) and heading (rad) of the walk for a condition and seed (a little scatter per seed)."""
    p = PATHS[direction]; rng = np.random.default_rng(100 * seed + {"left": 1, "right": 2, "ahead": 3}[direction])
    return np.array(p["start"]) + rng.uniform(-0.3, 0.3, 2), np.deg2rad(p["heading"] + rng.uniform(-8, 8))


def to_world(P, start, heading, z=UPPER):
    """Points of the walk frame (x along the walk, y to its left, z above its floor) on the upper floor."""
    P = np.asarray(P, float); c, s = np.cos(heading), np.sin(heading); out = np.empty_like(P)
    out[..., 0] = start[0] + c * P[..., 0] - s * P[..., 1]; out[..., 1] = start[1] + s * P[..., 0] + c * P[..., 1]; out[..., 2] = P[..., 2] + z; return out
