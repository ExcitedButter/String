"""Points and profiles of the Sharpa hand used by the IK generators (the card shuffle's are in gen_shuffle_motion.py with its own
profile timing): the index pad's contact point, the fingertip's direction and pad normal in the distal link's frame, the cap
and back points of a distal phalanx, the thumb's cap, the palm's points (cm, link frames), the finger names, the DIP ties, and
the min-jerk and cruise profiles."""
import numpy as np


# contact points in the distal-phalanx frames (x toward the tip, y out of the pad), measured on the link meshes
FINGER_TIP = (2.3, 0.5, 0.0)
THUMB_TIP = (3.1, -0.2, 0.0)
THUMB_PAD = (1.2, 0.69, 0.0)
THUMB_GRIP = (2.3, 0.5, 0.0)        # the thumb's pad surface near its tip: the object pinch uses it (the pad apex is 2 cm shorter in reach)
INDEX_MP_PAD = (1.8, 0.85, 0.0)     # the pad side of the index finger's middle phalanx (the link spans x 0..3.65, pad side +y to 0.88)
PAD_N = (0.0, 1.0, 0.0)
TIP_DIR = (1.0, 0.0, 0.0)
CAP = ((2.76, 0.0, 0.0), (2.71, -0.58, 0.0), (2.71, 0.2, 0.0), (2.45, 0.45, 0.0), (2.45, -0.75, 0.0), (2.5, 0.0, 0.7), (2.5, 0.0, -0.7))
BACK = ((0.5, -0.85, 0.0), (1.5, -0.85, 0.0))                 # the back of a distal phalanx (the hand's thickness when palm up)
FINGER_BACK = 1.35                                           # pad surface to finger back (cm): the pushing surface of --place push
TCAP = ((3.24, 0.0, 0.0), (3.0, -1.0, 0.0), (3.0, 0.6, 0.0), (2.5, 0.0, 0.9), (2.5, 0.0, -0.9))
PALM = ((-2.4, -4.0, 5.0), (-2.4, 4.0, 5.0), (-2.4, 0.0, 10.0), (2.5, -4.0, 5.0), (2.5, 4.0, 5.0), (2.5, 0.0, 10.0), (0.0, -4.3, 8.0), (0.0, 4.1, 8.0))
FINGERS = ("index", "middle", "ring", "pinky")
DIP_TIES = [(f"{f}_DIP", f"{f}_PIP", 0.0, 0.6) for f in FINGERS]
# lateral spacing of the fingertips across the hand (cm), index first, in the direction thumb -> pinky
FINGER_SPREAD = {"index": -3.05, "middle": -1.0, "ring": 1.0, "pinky": 3.05}
W_THUMB_AA = 2.0
HANDOVER = 15


def minjerk(a):
    a = np.clip(a, 0.0, 1.0)
    return a * a * a * (10.0 - 15.0 * a + 6.0 * a * a)


def cruise(a, ramp=0.15):
    a = float(np.clip(a, 0.0, 1.0)); v = 1.0 / (1.0 - ramp)
    if a < ramp: return 0.5 * v * a * a / ramp
    if a > 1.0 - ramp: return 1.0 - 0.5 * v * (1.0 - a) ** 2 / ramp
    return v * (a - 0.5 * ramp)
