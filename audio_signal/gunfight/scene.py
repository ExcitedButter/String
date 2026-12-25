"""The room of the gunfight scene, shared by gen_casings.py, shot_sound.py and render_fight.py.

The robot stands on the ground floor of the footsteps building (footsteps/scene.py: the same room, robot at the origin facing +y).
Shooters stand at POS (x, y relative to the robot, m), all outside the head camera's picture, and fire toward AIM. A clip is a list of
shots (who, when): CLIPS. Bearings are clockwise from straight ahead of the robot (90 = right, 180 = behind, 270 = left)."""
import numpy as np
ROOM, LISTENER, CEIL = (10.0, 8.0, 2.6), (5.0, 3.0), 2.6
MUZZLE_Z = 1.40
POS = {"right": (3.2, 0.3), "back_right": (2.3, -1.7), "behind": (0.0, -2.0), "back_left": (-2.3, -1.7), "left": (-3.2, 0.3)}
SAY = {"right": "to the robot's right", "back_right": "behind the robot, to its right", "behind": "directly behind the robot", "back_left": "behind the robot, to its left", "left": "to the robot's left"}
AIM = (0.0, 4.6)                                                                # what a lone shooter fires at: the far wall, past the robot
T0 = 0.40
# clip -> list of (shooter place, time s). Single shooters fire a burst of three; in a duel two shooters fire at each other in turn.
CLIPS = {f"shots_{k}": [(k, T0 + 0.27 * i) for i in range(3)] for k in POS}
CLIPS["duel_right_backleft"] = [("right", T0), ("back_left", T0 + 0.33), ("right", T0 + 0.61), ("back_left", T0 + 0.98), ("back_left", T0 + 1.22)]
CLIPS["duel_left_behind"] = [("left", T0), ("behind", T0 + 0.36), ("left", T0 + 0.70), ("left", T0 + 0.93), ("behind", T0 + 1.30)]
DURATION = 3.0


def aim_of(clip, who):
    """Unit vector (x, y) a shooter fires along: at the other shooter in a duel, else at AIM."""
    others = [w for w, _ in CLIPS[clip] if w != who]; tgt = np.array(POS[others[0]] if others else AIM); d = tgt - np.array(POS[who]); return d / np.linalg.norm(d)


def bearing(p, head=(0.0, 0.0)):
    return float(np.rad2deg(np.arctan2(p[0] - head[0], p[1] - head[1])) % 360)
