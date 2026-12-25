#!/usr/bin/env python
"""Snowball motion planning: two Sharpa hands gather a powder mound between
their palms, squeeze it twice, and lift the ball -- solved with yam_kin's
analytic-Jacobian IK (ArmKin), not the finite-difference tracker the bread
demo uses.

The plan is a per-hand sequence of palm targets (where the palm *surface*
should be, which way it should face, and roughly where the fingers point),
mirrored in x for the two arms, smoothstep-interpolated at 30 Hz. Every
frame is one bounded least-squares solve over the 6 arm joints:

    Point   palm-surface point -> target (hard)
    Axis    palm normal        -> inward (toward the other hand), weighted
    Axis    finger direction   -> forward (+y, away from the robots), soft
    Above   every extremal mesh vertex of every hand link stays >= margin
            above the table (hinge terms: free when satisfied)
    Posture continuity with the previous frame

The first contact pose is found by multi-start (the palm-inward basin is
not the home basin); the rest warm-start from the previous frame. Hand
joints are posed by (fingers, thumb) curl fractions, like the bread demo.

Several gestures are kept (--gesture); the shipped demo is hold_plan with
--pat on the mound drift, default_plan/rollclasp_plan (the interlock, DOME)
are the earlier designs.

    uv run python snow_plan.py                   # plan + kinematic checks
    uv run python snow_plan.py --out outputs/snowball/motion.npz
"""
from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass, field

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from hand_boundary import HandBoundary  # noqa: E402
from yam_kin import Above, ArmKin, Axis, N_ARM, Point, Posture  # noqa: E402

FPS = 30.0
# the first design's snow: one natural drift (run_mpm.lattice_drift_parts,
# outline and slope noise-modulated), a dome ~2 litres and 12 cm high, deep
# enough for the hands to go INTO it: they plunge 6 cm into its cap with the
# fingers straight and spread, curl the fingers through the snow until the
# two hands' fingers interlock, and lift what the closed room holds -- a
# palmful. (Squeezing snow that rests on deep loose snow with an open cage
# packs it into the snow below and lifts nothing, measured four ways; the
# interlocked fingers are the cage's floor.)
PILE_C = np.array([0.0, 0.36])    # rig x, y of the pick: the hands' cup points
DOME = dict(center=(0.0, 0.38), axes=(0.16, 0.13), peak=0.12, angle_deg=20.0, power=1.3)
DRIFT_PARTS = [DOME]
# A wind-blown drift of irregular outline for the cup gesture: the same
# 12 cm cap where the hands pick (part 0 keeps the dome's centre, size and
# noise seed, so the handful is cut from the same deep snow), with a long
# ridge trailing away from the robots to the right, a lower hummock on the
# left, a back mound and a thin apron joining them. Every part lies ahead
# of the pick, so the place spot (PLACE_DY toward the robots) stays bare
# and the hands meet no snow outside the pick (measured offline by a
# one-off check not in the repo; see DESIGN.md).
WIND_DRIFT = [
    DOME,
    dict(center=(0.13, 0.50), axes=(0.17, 0.06), peak=0.085, angle_deg=35.0, power=1.1),   # ridge
    dict(center=(-0.15, 0.45), axes=(0.08, 0.07), peak=0.07, angle_deg=-25.0, power=1.6),  # hummock
    dict(center=(-0.03, 0.56), axes=(0.11, 0.08), peak=0.06, angle_deg=10.0, power=1.0),   # back mound
    dict(center=(0.0, 0.48), axes=(0.25, 0.13), peak=0.02, angle_deg=15.0, power=0.5),     # apron
]
# The drift for the hold pick: the palms go down 11 cm apart and turn up under
# the snow, so the snow must stand BETWEEN them. In the wind drift the hand
# bodies (4.5 cm thick) plunge into the 12 cm cap and their turn sweeps
# ~700 cm^3 of it against the table: at 96^3 49 % of the drift hardened and
# 2.1 L came up wrapped round the hands (measured). Here the pick is a
# palmful mound 9 x 16 cm, 11 cm tall, standing on a 1.2 cm apron, with the
# ridge, hummock and back mound moved off the hands' path: the plunge sweeps
# ~0 cm^3, the turn ~210 cm^3 (the mound's base), and ~250 cm^3 lies in the
# cup untouched (kinematic; measured offline, one-off check not in the repo).
MOUND_DRIFT = [
    dict(center=(0.0, 0.38), axes=(0.045, 0.08), peak=0.11, angle_deg=0.0, power=0.5, base=0.012),  # the palmful
    dict(WIND_DRIFT[1], center=(0.19, 0.50)),                                                      # ridge
    dict(WIND_DRIFT[2], center=(-0.20, 0.44)),                                                     # hummock
    dict(WIND_DRIFT[3], center=(-0.02, 0.60)),                                                     # back mound
    dict(center=(0.0, 0.44), axes=(0.27, 0.17), peak=0.012, angle_deg=10.0, power=0.5),            # apron
]
DRIFTS = {"dome": DRIFT_PARTS, "wind": WIND_DRIFT, "mound": MOUND_DRIFT}
DRIFT_NOISE = 0.25                # relative outline noise
DRIFT_TOP = DOME["peak"]          # the dome's peak (m): the 'lifted' threshold sits above it
PLUNGE = 0.06                     # how deep the palms' lower edges go into the cap (m); at 8 cm the clasp bonds to most of the drift and the hands take it all up (measured: 66 % of the snow)
HAND_Y_OFF = -0.03                # the hands' cup points (knuckle line) sit this far
                                  # behind the dome's cap: the room's floor (the
                                  # curled pinky) and front (the interlock) are then
                                  # in the deepest snow and the lump forms ahead of
                                  # the knuckles, held by the finger bases. With the
                                  # knuckles 3 cm ahead of the cap the fingers close
                                  # in the far flank's thin snow and nothing lifts
                                  # (measured; 0 with a rounder dome also lifts nothing)
PLACE_DX = 0.0                    # the ball is formed in the air over the drift and
PLACE_DY = -0.17                  # released this far toward the robots, over bare table
BALL_GAP = 0.09                   # palm-plane gap of the formed ball (m); see CUP_*
TABLE_MARGIN_CM = 0.6             # every hand vertex stays this high (cm)
MIDLINE_MARGIN_CM = 1.0           # ... and this far on its own side of x = 0
# The hand's inner surface is a shallow cup (measured, 95th-pct inward
# extent vs forward distance from the palm point): palm -0.4 cm, knuckle /
# proximal-finger region -1.0 cm at 4-10 cm forward, then the curled
# fingers rise past the palm plane: fingertips at +1.6 cm (curl 0.2),
# +2.7 (0.3), +3.9 (0.4), +4.9 (0.5), 14-17 cm forward. The ball is held
# at the knuckle recess, so the palms and knuckles close its sides and the
# bent fingers cage its front. For the two hands' fingertips to clear each
# other by ~1 cm at curl 0.4 the palm planes must be ~9 cm apart: the
# snowball is a 7-9 cm one.
CUP_FWD_CM = 8.0                  # the cup's reference point: palm plane, 8 cm forward
CUP_INSET_CM = 0.0                # (on the palm plane; the knuckle recess is 1 cm behind)


# ------------------------------------------------------------ hand geometry
@dataclass
class HandFrame:
    """Where the palm is, measured from the model (wrist-link frame, cm)."""
    palm_point: np.ndarray    # a point ON the palm surface
    cup_point: np.ndarray     # the contact point of the knuckle cup (see CUP_FWD_CM)
    normal: np.ndarray        # out of the palm (the way fingers flex)
    fingers: np.ndarray       # wrist -> fingertips
    thumb_side: np.ndarray    # pinky -> index
    extremal: list = field(default_factory=list)  # (body, local) table hinges


def measure_hand(kin: ArmKin, hb: HandBoundary) -> HandFrame:
    ax = kin.hand_axes()
    f, n, lat = ax["fingers"], ax["palm"], ax["thumb_side"]
    fk = kin.fk(kin.home())
    w = kin.b("hand_wrist")
    Rw, pw = fk.R[w], fk.p[w]
    mcp = np.mean([fk.p[kin.b(f"{nm}_PP")] for nm in
                   ("index", "middle", "ring", "pinky")], axis=0)
    mcp_l = Rw.T @ (mcp - pw)
    # palm centre: 45 % of the way from the wrist origin to the knuckle line
    pc = 0.45 * mcp_l
    # palm surface: the mesh extent along +n of the palm links, measured in
    # a lateral window around the centre (ignoring the finger bodies)
    first_pp = min(kin.b(f"{nm}_PP") for nm in ("index", "middle", "ring", "pinky"))
    pts = []
    for b, mesh in hb.meshes.items():
        if b >= first_pp or "thumb" in kin.names[b]:
            continue
        v = np.asarray(mesh.vertices) @ fk.R[b].T + fk.p[b]
        pts.append(Rw.T @ (v - pw).T)
    pts = np.hstack(pts).T
    rel = pts - pc
    lateral = rel - np.outer(rel @ n, n)
    near = np.linalg.norm(lateral, axis=1) < 2.0
    t = float(np.percentile((rel[near] @ n), 97)) if near.any() else 1.2
    palm_point = pc + n * t
    # extremal vertices per link: the 6 axis-extreme points in the link
    # frame; enough to keep the whole hand above the table
    extremal = []
    for b, mesh in hb.meshes.items():
        v = np.asarray(mesh.vertices)
        for k in range(3):
            extremal.append((b, tuple(v[np.argmin(v[:, k])])))
            extremal.append((b, tuple(v[np.argmax(v[:, k])])))
    cup_point = palm_point + f * CUP_FWD_CM + n * CUP_INSET_CM
    return HandFrame(palm_point, cup_point, n, f, lat, extremal)


FINGERS = ("index", "middle", "ring", "pinky")
FLEX_JOINTS = ("mcp_fe", "pip", "dip")
CLOSE_FLEX = (54.0, 60.0, 48.0)   # MCP / PIP / DIP at the hand's closed posture (deg): a
                                  # fist, 54-60 % of the joint ranges (90 / 100 / 80)


def flex_from_curl(c: float):
    """MCP / PIP / DIP (deg) of the closed-posture path at curl fraction `c`."""
    return tuple(c * a for a in CLOSE_FLEX)


def hand_q(kin: ArmKin, fingers: float, thumb: float, lower: float = -1.0,
           curls=None, spread=None, flex=None) -> np.ndarray:
    """Hand joint values (22). `fingers` / `thumb` are curl fractions
    between the open and the closed posture (as set_hand_groups does);
    `lower` >= 0 curls the ring and pinky by that fraction instead;
    `curls` (index, middle, ring, pinky) overrides both per finger;
    `flex` (4 triples, MCP / PIP / DIP in degrees) sets each finger's
    flexion joints directly, overriding the curl path -- the closed
    posture only uses 54-60 % of the joint ranges, and a hook (MCP 90,
    PIP 25, DIP 12) reaches 7.8 cm past the palm plane against 4.9 at
    curl 0.5; and `spread` (4, rad) sets each finger's MCP abduction --
    positive moves the fingertip toward the pinky side (down, with the
    palms facing each other and the thumbs up), 0.35 rad is the limit
    and moves a straight tip 2.7 cm. Spread and flexion together are
    what let the two hands' fingers interlock."""
    arm = kin.arm
    fo, fc = np.asarray(arm.finger_open_q), np.asarray(arm.finger_close_q)
    names = [n.lower() for n in arm.finger_joint_names]
    is_thumb = np.array(["thumb" in n for n in names])
    is_low = np.array([("ring" in n) or ("pinky" in n) for n in names])
    frac = np.where(is_thumb, thumb, fingers)
    if lower >= 0.0:
        frac = np.where(is_low & ~is_thumb, lower, frac)
    if curls is not None:
        for f, c in zip(FINGERS, curls):
            sel = np.array([(f in n) and ("aa" not in n) for n in names])
            frac = np.where(sel, c, frac)
    q = fo + frac * (fc - fo)
    if flex is not None:
        for f, tri in zip(FINGERS, flex):
            for jn, a in zip(FLEX_JOINTS, tri):
                j = names.index(f"{kin.side}_{f}_{jn}")
                q[j] = float(np.clip(np.radians(a), kin.lo[N_ARM + j], kin.hi[N_ARM + j]))
    if spread is not None:
        for f, a in zip(FINGERS, spread):
            j = names.index(f"{kin.side}_{f}_mcp_aa")
            q[j] = float(np.clip(a, kin.lo[N_ARM + j], kin.hi[N_ARM + j]))
    return q


# ----------------------------------------------------------------- the plan
@dataclass
class Phase:
    name: str
    dur: float
    x_abs: float | None   # |x| of the palm surface from the midline (m); None = hold
    z: float | None       # palm-surface height (m)
    fingers: float
    thumb: float
    tilt_deg: float = 0.0  # palm normal tilted up from horizontal (V shape)
    dz: float = 0.0        # vertical stagger (m): left palm at z + dz, right at z - dz
    mid_cm: float = MIDLINE_MARGIN_CM  # midline hinge margin (negative lets fingers cross)
    dy: float = 0.0        # both hands shifted along y (m): carrying the ball elsewhere
    dys: float = 0.0       # y stagger (m): left hand at dy + dys, right at dy - dys (rolling)
    thumb_r: float = -1.0  # the right thumb's curl when it differs from `thumb` (-1: same)
    dx: float = 0.0        # both hands shifted along x (m): carrying the ball sideways
    low: float = -1.0      # curl of the ring and pinky fingers when it differs (-1: same)
    tilt_r: float | None = None  # the right palm's tilt when it differs (rolling the ball)
    curls: tuple | None = None    # left hand's per-finger curls (index, middle, ring, pinky);
                                  # None: `fingers` (and `low` for ring and pinky)
    spread: tuple | None = None   # left hand's per-finger MCP abduction (rad); None: 0
    curls_r: tuple | None = None  # the right hand's, when they differ from the left's
    spread_r: tuple | None = None
    pitch_deg: float = 30.0       # finger-direction target above level (the mount
                                  # droops ~20 deg below it); steeper in the air
                                  # slides the ball back onto the palm plates
    flex: tuple | None = None     # left hand's per-finger (MCP, PIP, DIP) flexion in
                                  # degrees; None: from `curls` along the closed-posture path
    flex_r: tuple | None = None   # the right hand's, when they differ from the left's
    yaw_deg: float = 0.0          # left hand's finger direction turned about the vertical,
                                  # deg (0: forward, +: toward +x)
    yaw_r: float | None = None    # the right hand's (None: mirrored, i.e. -yaw_deg)
    x_r: float | None = None      # the right hand's |x| when it differs from x_abs (m)
    strict: bool = False          # build the palm normal from the finger direction and the
                                  # tilt as a proper frame (needed whenever pitch != 0: the
                                  # legacy formula tilts the normal about y regardless of
                                  # the pitch, so normal and fingers are not perpendicular
                                  # and the solver compromises -- a palm-down hand cannot
                                  # point its fingers down that way, measured)
    pitch_r: float | None = None  # the right hand's finger pitch when it differs (row col 58): a
                                  # 10 deg steeper right hand lets the two wrist housings pass each
                                  # other in the pinched cup (measured 2026-10-28)


INTERLOCK = 0.35                  # MCP abduction (rad) that spreads the fingers for the interlock


CLOSED_STRAIGHT = 0.35                     # curl of the four non-gripping fingers when all close
CLOSED_SPREAD = (0.0, 0.35, -0.175, 0.0)   # their spreads: left middle, left pinky, right index, right ring


def interlock(curl=0.5, straight=0.1, a=INTERLOCK, spread_straight=(0.0, 0.0, 0.0, 0.0)):
    """Per-finger curls and spreads of an interlocked clasp: the left hand
    curls its index (spread up) and ring (a little down), the right its
    middle (a little up) and pinky (spread down, half way); the other
    fingers stay nearly straight along their own palm. The curled tips
    then cross the midline at four heights ~3 cm apart (planned: closest
    links >= 1.2 cm at palm gaps of 7-9 cm). The right pinky is the floor
    of the room: without it the snow flows out of the bottom during the
    close and the lift takes nothing (measured); with it spread fully
    down it sat under the ball, 60-75 particles rode inside it and the
    release dragged the ball along -- hence the half spread and the
    two-step release (straighten first, then part the palms).

    `straight` / `spread_straight` pose the other four fingers (left
    middle, left pinky, right index, right ring). Closing them too, so
    no finger sticks out of the hold, is a clearance problem: eight
    fingers 1.5-2.2 cm wide in a 12 cm span. Re-posed on the solved roll
    plan, curl 0.3 with no spread keeps the hand-hand gap unchanged
    (0.44 cm at the presses), 0.4 touches (0.02 cm) and 0.45 collides;
    with spreads, the one pattern that keeps the hand-hand gap at 0.45
    puts same-hand phalanges 0.03 cm apart. CLOSED_STRAIGHT /
    CLOSED_SPREAD is the best of 625 spread patterns at curl 0.35:
    hand-hand gap 0.36 cm, same-hand middle/distal phalanges 0.34 cm
    (the old pattern's right index and middle were 0.04 cm apart). All
    measured offline by re-posing the solved plan (a one-off check not in
    the repo), not by the planner."""
    s0, s1, s2, s3 = spread_straight
    st = (straight,) * 4 if np.isscalar(straight) else tuple(straight)   # left middle, left pinky, right index, right ring
    cl, sl = (curl, st[0], curl, st[1]), (-a, s0, +0.5 * a, s1)
    cr, sr = (st[2], curl, st[3], curl), (s2, -0.5 * a, s3, +0.5 * a)
    return cl, sl, cr, sr


def clasp_tail(r, z_form, z_drop, n_press, press, place_dy, place_dx, fx_clasp, fx_open, common,
               dy_clasp=0.0, dys_clasp=0.0, fx_upper=None, dy_lower=None, turn_squeeze=0.0,
               fx_turn=None, yaw_base=-90.0, x_r_clasp=None):
    """The clasp's presses and release (shared by clasp_plan and
    transfer_plan): `n_press` presses of the upper hand (`press` each, a
    little twist each time), LOWER toward the robots, straighten the
    fingers, turn the upper hand's fingers forward, ROTATE the pair
    90 deg about the ball's axis so the palms face left and right, PART,
    withdraw. `dy_clasp` / `dys_clasp` shift the hands along y during the
    clasp (the right hand ahead of the left when the ball sits ahead of
    the left's knuckles)."""
    g = r
    fx_up = fx_clasp if fx_upper is None else fx_upper
    dy_low = place_dy + dy_clasp if dy_lower is None else dy_lower     # the pair lowers (and lets go) here
    plan = []
    for k in range(1, n_press + 1):
        yaw_r = yaw_base + (15.0 if k % 2 else -15.0)   # a little twist of the upper hand each time
        plan += [
            Phase(f"press{k}", 1.0, 0.0, z_form, thumb=0.0, tilt_deg=90.0, dz=-(g - press / 2.0), dy=dy_clasp, dys=dys_clasp,
                  thumb_r=0.0, tilt_r=-90.0, pitch_deg=0.0, flex=fx_clasp, flex_r=fx_up, yaw_r=yaw_r, x_r=x_r_clasp, **common),
            Phase(f"relax{k}", 0.8, 0.0, z_form, thumb=0.0, tilt_deg=90.0, dz=-(g - press / 2.0), dy=dy_clasp, dys=dys_clasp,
                  thumb_r=0.0, tilt_r=-90.0, pitch_deg=0.0, flex=fx_clasp, flex_r=fx_up, yaw_r=yaw_r, x_r=x_r_clasp, **common),
        ]
        g -= press / 2.0
    fx_t = fx_open if fx_turn is None else fx_turn   # the lower hand keeps this (its cup) until the pair parts
    plan += [
        Phase("lower",     2.0, 0.0, z_drop, thumb=0.0, tilt_deg=90.0, dz=-g, dy=dy_low, dys=dys_clasp, thumb_r=0.0,
              dx=place_dx, tilt_r=-90.0, pitch_deg=0.0, flex=fx_clasp, flex_r=fx_up, yaw_r=yaw_base, x_r=x_r_clasp, **common),
        Phase("straighten", 1.2, 0.0, z_drop, thumb=0.0, tilt_deg=90.0, dz=-g, dy=dy_low, dys=dys_clasp, thumb_r=0.0,
              dx=place_dx, tilt_r=-90.0, pitch_deg=0.0, flex=fx_t, flex_r=fx_open, yaw_r=yaw_base, x_r=x_r_clasp, **common),
        Phase("unyaw",     1.5, 0.0, z_drop, thumb=0.0, tilt_deg=90.0, dz=-g, dy=dy_low, dys=dys_clasp, thumb_r=0.0,
              dx=place_dx, tilt_r=-90.0, pitch_deg=0.0, flex=fx_t, flex_r=fx_open, yaw_r=0.0, x_r=x_r_clasp, **common),
    ]
    xr0 = 0.0 if x_r_clasp is None else x_r_clasp
    for a in (30.0, 60.0, 90.0):
        ca, sa = np.cos(np.radians(a)), np.sin(np.radians(a))
        g -= turn_squeeze / 2.0                         # a compacted ball needs the squeeze kept up while it turns
        plan.append(Phase(f"turn{int(a)}", 1.0, g * sa, z_drop, thumb=0.0, tilt_deg=90.0 - a, dz=-g * ca,
                          dy=dy_low, dys=dys_clasp * ca, thumb_r=0.0, dx=place_dx, tilt_r=-(90.0 - a),
                          pitch_deg=0.0, flex=fx_t, flex_r=fx_open, yaw_r=0.0, x_r=g * sa + xr0 * ca, **common))
    plan += [
        Phase("part",      1.2, g + 0.06, z_drop, thumb=0.0, tilt_deg=0.0, dy=dy_low, thumb_r=0.0, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, **dict(common, mid_cm=1.0)),
        Phase("withdraw",  1.5, g + 0.12, z_form, thumb=0.0, tilt_deg=0.0, dy=dy_low, thumb_r=0.0, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, **dict(common, mid_cm=1.0)),
        Phase("end",       0.8, g + 0.12, z_form, thumb=0.0, tilt_deg=0.0, dy=dy_low, thumb_r=0.0, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, **dict(common, mid_cm=1.0)),
    ]
    return plan


def transfer_plan(palm_gap=0.075, bend=35.0, bend_upper=15.0, n_press=3, press=0.006,
                  place_dy=PLACE_DY, place_dx=PLACE_DX, z_drop=0.16, z_hold=0.30, ball_ahead=0.05,
                  claw_flex=(90.0, 20.0, 10.0), fist_flex=(90.0, 100.0, 70.0), grasp_z=0.085,
                  away_x=0.16, **kw):
    """The two-hand pick handed over to the user's clasp. Both hands plunge
    into the dome, interlock, lift a palmful, press it four times between
    them, carry it to the bare table and set it down (default_plan,
    unchanged up to its release). Then the LEFT hand alone comes over the
    ball as a claw -- palm down, fingers hanging straight down from the
    knuckles (`claw_flex`; the knuckle joints sit ~4.5 cm ahead of the cup
    point, so the cup point goes `ball_ahead` + 0.5 cm ahead of the pick
    line and the fingers come down just inside the ball's far edge) --
    descends until the palm rests on the ball, closes to a fist
    (`fist_flex`, the thumb closing on its inner side) and LIFTS the ball
    (compacted now, Jp ~0.75: a cohesive lump one hand can hold; a loose
    handful it cannot, six variants measured), FLIPS its wrist palm up so
    the ball rests on its palm, relaxes its fingers to the clasp's bend;
    the RIGHT hand comes OVER palm down with its fingers across; and the
    clasp's presses, lowering, rotation and release follow (clasp_tail).
    Handing the ball over in the air failed twice: with the left palm
    sideways the ball fell when the right let go, and turning the pair
    about the ball dropped it because the ball hangs 6 cm below the
    knuckle line, at the fingers, not between the palms (measured)."""
    base = default_plan(place_dy=place_dy, place_dx=place_dx, **kw)
    names = [ph.name for ph in base]
    plan = base[:names.index("withdraw")]                # settle .. release: the pick, the presses, the set-down
    rel = plan[-1]
    r = palm_gap / 2.0
    st = (0.1,) * 4
    fx_open = ((5.0, 5.0, 2.0),) * 4
    fx_claw = (tuple(claw_flex),) * 4
    fx_fist = (tuple(fist_flex),) * 4
    fx_clasp = ((bend, 15.0, 5.0),) * 4
    fx_upper = ((bend_upper, 10.0, 5.0),) * 4
    common = dict(fingers=0.1, mid_cm=-30.0, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4, strict=True)
    dy_ball = place_dy + ball_ahead                      # the ball lands this far ahead of the pick spot's cup line
    dy_k = dy_ball + 0.005                               # cup point just past the ball's centre: the hanging fingers
                                                         # (4.5 cm ahead of it) come down inside the ball's far edge
    plan += [
        # both rise and open; the right moves out to its side, palm in
        Phase("clear",     1.5, rel.x_abs + 0.04, z_hold, thumb=0.1, tilt_deg=0.0, dy=place_dy, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, x_r=away_x, **dict(common, mid_cm=1.0)),
        # the left comes over the ball as a claw, palm down, hooks beyond its far side
        Phase("approach2", 2.0, 0.0, z_hold, thumb=0.2, tilt_deg=-90.0, dy=dy_k, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_claw, flex_r=fx_open, x_r=away_x, **common),
        Phase("descend2",  2.0, 0.0, grasp_z, thumb=0.2, tilt_deg=-90.0, dy=dy_k, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_claw, flex_r=fx_open, x_r=away_x, **common),
        # close the fist around the ball, lift it, flip the wrist palm up
        Phase("grasp2",    1.5, 0.0, grasp_z, thumb=0.9, tilt_deg=-90.0, dy=dy_k, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_fist, flex_r=fx_open, x_r=away_x, **common),
        Phase("lift2",     1.5, 0.0, z_hold, thumb=0.9, tilt_deg=-90.0, dy=dy_k, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_fist, flex_r=fx_open, x_r=away_x, **common),
        Phase("flip2",     2.5, 0.0, z_hold, thumb=0.9, tilt_deg=90.0, dy=dy_k, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_fist, flex_r=fx_open, x_r=away_x, **common),
        Phase("relax2",    1.0, 0.0, z_hold, thumb=0.0, tilt_deg=90.0, dy=dy_k, thumb_r=0.1, dx=place_dx, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_clasp, flex_r=fx_open, x_r=away_x, **common),
        # the right comes over: palm down, fingers across, palm_gap above the left palm
        Phase("over",      2.5, 0.0, z_hold + r, thumb=0.0, tilt_deg=90.0, dz=-r, dy=dy_k, thumb_r=0.0, dx=place_dx,
              tilt_r=-90.0, pitch_deg=0.0, flex=fx_clasp, flex_r=fx_upper, yaw_r=-90.0, **common),
    ]
    plan += clasp_tail(r, z_hold + r, z_drop, n_press, press, place_dy, place_dx, fx_clasp, fx_open, common,
                       dy_clasp=dy_k, dys_clasp=0.0, fx_upper=fx_upper, dy_lower=dy_k)
    return plan


def shovel_plan(enter_y=-0.10, slide=0.13, scoop_z=0.055, dip_deg=-20.0, tip_deg=15.0, z_hold=0.30, palm_gap=0.06,
                lip_flex=(25.0, 15.0, 5.0), cup_flex=(45.0, 30.0, 15.0), bend_upper=30.0, n_press=3,
                press=0.006, turn_squeeze=0.002, place_dy=PLACE_DY, place_dx=PLACE_DX, z_drop=0.16,
                wait_x=0.26, over_x=0.03):
    """The palm-up scoop (the user's revised sequence): snow is held on the
    palm by gravity, so no enclosure and no wrist flip are needed. The
    LEFT hand, palm up and level with its fingertips curled up as a lip
    (`lip_flex`) and the thumb raised as a side wall, SLIDES `slide`
    forward into the drift's near flank at `scoop_z` with the blade
    pitched `dip_deg` nose-down and its fingers STRAIGHT (a flat ramp:
    the snow rides up it onto the palm; with the lip curled during the
    cut, the lip was a bulldozer blade and the drift piled up ahead of
    it, measured twice), curls the lip (`lip_flex`) at the end of the
    cut, TIPS its blade `tip_deg` nose-up to hold the load, LIFTS, and
    CUPS its fingers (`cup_flex`) to gather it. The RIGHT hand
    comes OVER palm down `palm_gap` above the left palm, `over_x` toward
    its own side so that its fingers, turned to point that way and bent
    (`bend_upper`), hang over the left's open little-finger edge and
    close it, and PRESSES down `n_press` times
    (`press` each, a little twist each time), so the load is compacted
    between the two cups. Then the pair LOWERS, turns 90 deg about the
    ball to palms facing -- squeezing `turn_squeeze` more at each step so
    the compacted ball stays clamped -- PARTS and the ball drops. The
    lower hand keeps its cup through the turn."""
    st = (0.1,) * 4
    fx_open = ((5.0, 5.0, 2.0),) * 4
    fx_lip = (tuple(lip_flex),) * 4
    fx_cup = (tuple(cup_flex),) * 4
    fx_upper = ((bend_upper, 15.0, 5.0),) * 4
    r = palm_gap / 2.0
    y1 = enter_y + slide
    common = dict(fingers=0.1, mid_cm=-30.0, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4, strict=True)
    plan = [
        Phase("settle",    1.0, None, None, 0.0, 0.0),
        # the left shovel high over the near flank, palm up, lip raised; the right waits out to its side
        Phase("approach",  2.0, 0.0, z_hold, thumb=0.5, tilt_deg=90.0, dy=enter_y, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=dip_deg, flex=fx_lip, flex_r=fx_open, x_r=wait_x, **common),
        # (the right stays at z_hold: z is shared, dz splits it -- left z + dz, right z - dz)
        Phase("descend",   2.0, 0.0, 0.5 * (scoop_z + z_hold), thumb=0.5, tilt_deg=90.0, dz=0.5 * (scoop_z - z_hold),
              dy=enter_y, thumb_r=0.2, tilt_r=0.0, pitch_deg=dip_deg, flex=fx_open, flex_r=fx_open, x_r=wait_x, **common),
        # forward through the drift, fingers straight: the snow rides up the ramp onto the palm
        Phase("slide",     3.0, 0.0, 0.5 * (scoop_z + z_hold), thumb=0.5, tilt_deg=90.0, dz=0.5 * (scoop_z - z_hold),
              dy=y1, thumb_r=0.2, tilt_r=0.0, pitch_deg=dip_deg, flex=fx_open, flex_r=fx_open, x_r=wait_x, **common),
        # curl the lip at the end of the cut
        Phase("lip",       0.8, 0.0, 0.5 * (scoop_z + z_hold), thumb=0.5, tilt_deg=90.0, dz=0.5 * (scoop_z - z_hold),
              dy=y1, thumb_r=0.2, tilt_r=0.0, pitch_deg=dip_deg, flex=fx_lip, flex_r=fx_open, x_r=wait_x, **common),
        # raise the blade clear of the table (its heel drops when it tips), tip it
        # nose-up so the load stays, then lift
        Phase("raise",     1.0, 0.0, 0.5 * (scoop_z + 0.04 + z_hold), thumb=0.5, tilt_deg=90.0, dz=0.5 * (scoop_z + 0.04 - z_hold),
              dy=y1, thumb_r=0.2, tilt_r=0.0, pitch_deg=-10.0, flex=fx_lip, flex_r=fx_open, x_r=wait_x, **common),
        Phase("tip",       0.8, 0.0, 0.5 * (scoop_z + 0.04 + z_hold), thumb=0.5, tilt_deg=90.0, dz=0.5 * (scoop_z + 0.04 - z_hold),
              dy=y1, thumb_r=0.2, tilt_r=0.0, pitch_deg=tip_deg, flex=fx_lip, flex_r=fx_open, x_r=wait_x, **common),
        Phase("lift",      2.0, 0.0, z_hold, thumb=0.5, tilt_deg=90.0, dy=y1, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=tip_deg, flex=fx_lip, flex_r=fx_open, x_r=wait_x, **common),
        # gather: the fingers cup up, the thumb closes on its side, the blade levels
        Phase("cup",       1.2, 0.0, z_hold, thumb=0.7, tilt_deg=90.0, dy=y1, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_cup, flex_r=fx_open, x_r=wait_x, **common),
        # the right comes over: palm down, palm_gap above the left palm, its fingers hanging
        # over the left's little-finger edge
        Phase("over",      2.5, 0.0, z_hold + r, thumb=0.7, tilt_deg=90.0, dz=-r, dy=y1, thumb_r=0.0, tilt_r=-90.0,
              pitch_deg=0.0, flex=fx_cup, flex_r=fx_upper, yaw_r=90.0, x_r=over_x, **common),
    ]
    plan += clasp_tail(r, z_hold + r, z_drop, n_press, press, place_dy, place_dx, fx_cup, fx_open, common,
                       dy_clasp=y1, dys_clasp=0.0, fx_upper=fx_upper, dy_lower=y1, turn_squeeze=turn_squeeze,
                       fx_turn=fx_cup, yaw_base=90.0, x_r_clasp=over_x)
    return plan


def rollclasp_plan(pick_tilt=0.0, roll_deg=90.0, h_ball=0.05, n_press=3, press=0.003, twist_deg=15.0,
                   place_dy=PLACE_DY, place_dx=PLACE_DX, z_release=0.07, rise=0.08, **kw):
    """The interlock pick rolled into the user's clasp. Both hands plunge
    into the dome with the palms vertical (`pick_tilt`), interlock and
    lift a palmful (default_plan's pick); then the PAIR ROLLS `roll_deg`
    about the ball's own axis -- the ball hangs `h_ball` below the knuckle
    line in the finger cage, so the pivot is there -- as one rigid cage,
    the left hand coming under (palm up) and the right over (palm down);
    PRESSES `n_press` times by closing the two hands `press` each, the
    pair rolled `twist_deg` to one side and then the other so each press
    comes from a different direction; rolls BACK, carries the ball toward
    the robots, lowers it until it rests on the table (the ball hangs
    `h_ball` below the cup points; at z_release 0.11 its bottom was still
    3.8 cm up and it never left the hands, measured), and lets go by
    straightening the fingers in place, raising both hands `rise` with
    the fingers straight, and only then parting the palms. The floor
    fingers -- the right pinky and the left ring -- end 1-2 cm inside the
    ball after the presses, lying along the fingers' axis in its lower
    sides; the left ring comes free as it straightens, the right pinky
    does not. Measured exits for the right pinky: parting the palms at
    table height plows it sideways through the ball and drags the ball
    along (5-7 cm); pulling it back 8 cm along its own axis slides it
    only ~3 cm through the hardened snow and the ball follows the rest
    (5 cm); raising the hand plows it up through the thin cover above it
    while the table holds the ball (0.4 cm). (Rolling about
    a point 2 cm above the knuckle line, as if the ball sat between the
    palms, pushed it out of the cage, measured; and a 30 deg V cannot roll
    into a flat palm-up / palm-down pair, so the pick is made with the
    palms vertical.)"""
    base = default_plan(cradle_tilt=pick_tilt, place_dy=place_dy, place_dx=place_dx, **kw)
    names = [ph.name for ph in base]
    plan = base[:names.index("lift") + 1]               # settle .. lift
    last = plan[-1]
    g = last.x_abs                                      # the interlock's half gap (cup points at +-g)
    zl = last.z
    st = (0.1,) * 4
    fx_open = ((5.0, 5.0, 2.0),) * 4
    common = dict(fingers=0.1, mid_cm=-30.0, strict=True)
    cage = dict(common, curls=last.curls, spread=last.spread, curls_r=last.curls_r, spread_r=last.spread_r,
                thumb=last.thumb, thumb_r=last.thumb_r)

    def rolled(name, dur, a_deg, gg, dy=0.0, dx=0.0, z_pivot=None):
        """Both hands at roll angle `a_deg` about the pivot (the ball), half gap `gg`."""
        a = np.radians(a_deg); ca, sa = np.cos(a), np.sin(a)
        zp = zl - h_ball if z_pivot is None else z_pivot
        lx, lz = -gg * ca - h_ball * sa, -gg * sa + h_ball * ca
        rx, rz = gg * ca - h_ball * sa, gg * sa + h_ball * ca
        return Phase(name, dur, -lx, zp + 0.5 * (lz + rz), tilt_deg=pick_tilt + a_deg, dz=0.5 * (lz - rz),
                     dy=dy, dx=dx, tilt_r=pick_tilt - a_deg, pitch_deg=0.0, x_r=rx, **cage)

    for a in (30.0, 60.0, roll_deg):
        plan.append(rolled(f"roll{int(a)}", 1.2, a, g))
    for k in range(1, n_press + 1):
        a = roll_deg + (twist_deg if k % 2 else -twist_deg)
        plan.append(rolled(f"twist{k}", 0.8, a, g))
        g -= press / 2.0
        plan.append(rolled(f"press{k}", 1.0, a, g))
    for a in (roll_deg, 60.0, 30.0, 0.0):
        plan.append(rolled(f"unroll{int(a)}", 1.2, a, g))
    # carry toward the robots, lower, uncurl with the palms still closed, open, withdraw
    plan += [
        rolled("carry",   2.0, 0.0, g, dy=place_dy, dx=place_dx),
        rolled("lower",   1.5, 0.0, g, dy=place_dy, dx=place_dx, z_pivot=z_release - h_ball),
        # let go: straighten the fingers (spreads to zero) with the ball on the table, raise the
        # hands so the embedded floor fingers plow up out of the ball, then part the palms
        Phase("uncurl",   1.5, g, z_release, thumb=0.1, tilt_deg=pick_tilt, dy=place_dy, thumb_r=0.1, dx=place_dx,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4, **common),
        Phase("unhook",   1.0, g, z_release + rise, thumb=0.1, tilt_deg=pick_tilt, dy=place_dy, thumb_r=0.1, dx=place_dx,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4, **common),
        Phase("release",  1.0, g + 0.07, z_release + rise, thumb=0.1, tilt_deg=pick_tilt, dy=place_dy, thumb_r=0.1, dx=place_dx,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4,
              **dict(common, mid_cm=1.0)),
        Phase("withdraw", 1.5, g + 0.10, zl + 0.03, thumb=0.1, tilt_deg=pick_tilt, dy=place_dy, thumb_r=0.1, dx=place_dx,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4,
              **dict(common, mid_cm=1.0)),
        Phase("end",      0.8, g + 0.14, zl + 0.03, thumb=0.1, tilt_deg=0.0, dy=place_dy, thumb_r=0.1, dx=place_dx,
              pitch_deg=0.0, flex=fx_open, flex_r=fx_open, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4,
              **dict(common, mid_cm=1.0)),
    ]
    return plan


CUP_FLEX = ((40.0, 15.0, 5.0), (40.0, 15.0, 5.0), (35.0, 15.0, 5.0), (25.0, 10.0, 5.0))
CUP_SPREAD = (0.0, 0.0, -0.10, -0.25)     # ring and pinky held in against the middle finger
SQUEEZE_FLEX = ((60.0, 25.0, 10.0), (60.0, 25.0, 10.0), (50.0, 20.0, 8.0), (35.0, 15.0, 5.0))
CUP_FLEX_R_OPEN = ((40.0, 15.0, 5.0), (40.0, 15.0, 5.0), (28.0, 12.0, 4.0), (20.0, 8.0, 4.0))   # the staggered right hand's ring/pinky, a little opener: at CUP_FLEX its ring tip and the left's overlap low in the drift


def ball_frame(t_deg, pitch_deg, key, yaw_deg=0.0):
    """(normal, pinky->index, fingers) of one hand at tilt `t_deg` with the
    fingers pitched `pitch_deg` up and turned `yaw_deg` about the vertical
    (the strict frame of SnowPlanner.targets)."""
    t, p, y = np.radians(t_deg), np.radians(pitch_deg), np.radians(yaw_deg)
    f = np.array([np.cos(p) * np.sin(y), np.cos(p) * np.cos(y), np.sin(p)])
    side = np.cross(f, [0.0, 0.0, 1.0])
    side = side / np.linalg.norm(side)
    up = np.cross(side, f)
    if key == "l":
        return np.cos(t) * side + np.sin(t) * up, -np.sin(t) * side + np.cos(t) * up, f
    return -np.cos(t) * side + np.sin(t) * up, np.sin(t) * side + np.cos(t) * up, f


def about_ball(name, dur, C, tl, tr, dl, dr, pitch=0.0, flex=CUP_FLEX, flex_r=None, spread=CUP_SPREAD,
               spread_r=None, thumb=0.2, thumb_r=None, mid=-30.0, yaw=0.0, yaw_r=0.0, pitch_r=None):
    """A phase placing both hands relative to the ball centre `C` (m): hand k
    at tilt t_k with the ball at (d_n, d_u, d_f) cm in its own frame (along
    the palm normal, pinky->index, fingers). Tilts as in targets(): +90 is the
    left palm up, -90 the right palm down, equal tilts a mirrored V."""
    C = np.asarray(C, dtype=float)
    cups = {}
    for k, t, d, yw in (("l", tl, dl, yaw), ("r", tr, dr, yaw_r)):
        n, u, f = ball_frame(t, pitch if k == "l" or pitch_r is None else pitch_r, k, yw)
        d = np.asarray(d, dtype=float) / 100.0                  # offsets are given in cm
        cups[k] = C - d[0] * n - d[1] * u - d[2] * f
    L, R = cups["l"], cups["r"]
    base_y = PILE_C[1] + HAND_Y_OFF
    return Phase(name, dur, -L[0], 0.5 * (L[2] + R[2]), fingers=0.1, thumb=thumb, tilt_deg=tl,
                 dz=0.5 * (L[2] - R[2]), mid_cm=mid, dy=0.5 * (L[1] + R[1]) - base_y, dys=0.5 * (L[1] - R[1]),
                 thumb_r=thumb if thumb_r is None else thumb_r, tilt_r=tr, curls=(0.1,) * 4, spread=spread,
                 curls_r=(0.1,) * 4, spread_r=spread if spread_r is None else spread_r, pitch_deg=pitch,
                 flex=flex, flex_r=flex if flex_r is None else flex_r, yaw_deg=yaw, yaw_r=yaw_r, x_r=R[0],
                 strict=True, pitch_r=pitch_r)


FOLD_FLEX = ((90.0, 60.0, 30.0),) * 4     # the left fingers folded over the palm (carriers ~5 cm along it)


def _cup_fold_rest(C, cy, dcup, n_press, press, twist_deg, place_dx, place_dy, rise):
    """cup_plan(fold=True) after the squeezes. The left hand FOLDS its fingers over its palm -- the
    lump rides on the fingers it hardened around, so the fold carries it onto the palm (both hands
    folding at once collide at every spacing tried; the left alone clears 1.8 cm with the right
    hand eased 0.8 cm off, measured). The left fingers then stay folded: the book turn, the clasp
    with the right hand flat on top (its bent fingers would meet the folded ones), the presses,
    the carry, the lowering and the roll back to vertical; they open only with the ball on the
    table, and the hands leave upward."""
    open_fx = ((5.0, 5.0, 2.0),) * 4
    flat_fx = ((15.0, 5.0, 3.0),) * 4
    part_fx = ((55.0, 35.0, 15.0),) * 4
    zero = (0.0,) * 4
    plan = [about_ball("foldL", 1.5, C, 45.0, 45.0, dcup, (4.6, dcup[1], -1.5), pitch=10.0,
                       flex=FOLD_FLEX, flex_r=CUP_FLEX, yaw=-cy, yaw_r=cy)]
    # where the lump is after the fold: over the left palm, 3 cm behind the cup point, 3.5 cm off it
    n, u, f = ball_frame(45.0, 10.0, "l", -cy)
    d = np.asarray(dcup, dtype=float) / 100.0
    cup_l = C - d[0] * n - d[1] * u - d[2] * f
    dl = (3.5, -1.0, -3.0)
    Cf = cup_l + 0.035 * n + d[1] * u - 0.030 * f
    gap = 8.2
    Cb = Cf + np.array([0.0, 0.0, 0.035])
    Ch = Cf + np.array([0.0, 0.0, 0.065])
    L = dict(flex=FOLD_FLEX)
    top = dict(flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0)
    plan += [
        about_ball("book60", 1.2, Cb, 60.0, 0.0, dl, (4.6, -3.5, -1.0), pitch=6.0, flex_r=flat_fx,
                   yaw=-0.5 * cy, yaw_r=-20.0, **L),
        about_ball("book75", 1.2, Ch, 75.0, -45.0, dl, (6.2, -1.5, -0.5), pitch=3.0, flex_r=flat_fx,
                   yaw_r=-60.0, **L),
        about_ball("clasped", 1.2, Ch, 90.0, -90.0, dl, (gap - dl[0], 0.0, 0.0), **L, **top),
    ]
    for k in range(1, n_press + 1):
        a = twist_deg if k % 2 else -twist_deg
        plan.append(about_ball(f"twist{k}", 0.8, Ch, 90.0 + a, -90.0 - a, dl, (gap - dl[0], 0.0, 0.0), **L, **top))
        gap -= press * 100.0
        plan.append(about_ball(f"press{k}", 1.0, Ch, 90.0 + a, -90.0 - a, dl, (gap - dl[0], 0.0, 0.0), **L, **top))
    dr = (gap - dl[0], 0.0, 0.0)
    Cc = Ch + np.array([place_dx, place_dy, 0.0])
    Cl = Cc.copy(); Cl[2] = 0.105
    Ct = Cc.copy(); Ct[2] = 0.040
    plan += [
        about_ball("settle2", 0.6, Ch, 90.0, -90.0, dl, dr, **L, **top),
        about_ball("carry", 2.0, Cc, 90.0, -90.0, dl, dr, **L, **top),
        about_ball("lower", 1.5, Cl, 90.0, -90.0, dl, dr, **L, **top),
        about_ball("unturn60", 1.2, Cl + np.array([0, 0, -0.025]), 60.0, -60.0, (3.5, -1.7, -3.0),
                   (4.8, -1.2, -0.6), flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-60.0, **L),
        about_ball("unturn30", 1.2, Cl + np.array([0, 0, -0.05]), 30.0, -30.0, (3.6, -2.3, -3.0),
                   (4.8, -2.2, -1.1), flex_r=((10.0, 5.0, 2.0),) * 4, spread_r=zero, thumb=0.1, thumb_r=0.1,
                   yaw_r=-30.0, **L),
        about_ball("upright", 1.2, Ct, 0.0, 0.0, (3.8, -3.0, -3.0), (4.0, -3.0, -1.5), flex=part_fx,
                   flex_r=open_fx, spread_r=zero, thumb=0.1, thumb_r=0.1),
        about_ball("uncurl", 1.2, Ct, 0.0, 0.0, (3.8, -3.0, -2.0), (3.8, -3.0, -1.5), flex=open_fx,
                   spread=zero, thumb=0.1),
        about_ball("unhook", 1.0, Ct + np.array([0, 0, rise]), 0.0, 0.0, (3.8, -3.0, -1.5), (3.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
        about_ball("release", 1.0, Ct + np.array([0, 0, rise]), 0.0, 0.0, (10.8, -3.0, -1.5), (10.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
        about_ball("withdraw", 1.5, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (13.8, -3.0, -1.5),
                   (13.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
        about_ball("end", 0.8, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (17.8, -3.0, -1.5), (17.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
    ]
    return plan


def cup_plan(n_squeeze=2, n_press=3, press=0.003, twist_deg=15.0, place_dy=PLACE_DY, place_dx=PLACE_DX,
             rise=0.08, cup_yaw=None, fold=True, lift=0.17, **kw):
    """The user's photo hold. Both hands take a handful with the interlock
    (default_plan's pick, palms vertical -- picking straight into a palm-up
    bowl hardens a column down to the table and the lift tears the lump
    out, measured), lift it, and then reshape the hold in the air into a
    CUP: both palms up-inward at 45 deg with the pinky edges together under
    the ball, the four fingers of each hand held together and bent ~40 deg
    around the ball's front, thumbs open along its sides; the hands move
    forward while the fingers close so the fingers push the ball back off
    the finger bases onto the palms. In the cup the fingers SQUEEZE the
    ball onto the palms `n_squeeze` times. Then the hands turn into the
    clasp like a book closing -- the left palm flattens under the ball, the
    right hand comes over the top palm down -- and the right hand PRESSES
    `n_press` times with the pair rolled `twist_deg` to one side and then
    the other. The clasp carries the ball toward the robots and lowers it;
    the pair rolls back to vertical palms as the ball reaches the table,
    the fingers straighten, the hands rise (the upward exit, for fingers
    the handful hardened around) and part. Ball offsets are measured: at
    the interlock's lift the ball centre is 4.0 cm off each palm, 3.8 cm
    below and 4.9 cm ahead of the cup points (on the finger bases)."""
    # fold=False is the first cup plan as approved (lift 13 cm). Simulated at 96^3 it lifts ~335 cm^3
    # but the lump rides on the two fingers it hardened around (left ring, right pinky) out to the
    # fingertips; no snow ever touches a palm, the squeezes hand it to the left fingers, and it drops
    # when they open for the clasp. fold=True lifts 4 cm higher (the handful still hung from the
    # drift at the 13 cm lift's end) and, once the lump is on the left fingers, folds them over the
    # left palm -- the lump goes where its fingers go -- and keeps them folded through the clasp.
    base = default_plan(cradle_tilt=0.0, place_dy=place_dy, place_dx=place_dx,
                        lift=lift if fold else 0.13, **kw)
    names = [ph.name for ph in base]
    plan = base[:names.index("lift") + 1]
    last = plan[-1]
    zl = last.z
    base_y = PILE_C[1] + HAND_Y_OFF
    C = np.array([0.0, base_y + 0.049, zl - 0.038])            # the ball after the interlock lift
    half_fx = ((25.0, 12.0, 5.0),) * 4
    sp_half = tuple(0.5 * v for v in CUP_SPREAD)
    # the cup: palms 45 deg up-inward; the hands turned out `cup_yaw` so the little-finger edges run
    # side by side along the palms (straight, the hands touch only at the fingertips and splay apart
    # toward the wrists); slid together until the wrist mounts are 0.5 cm apart (measured)
    dcup = (3.8, -1.0, -1.5)                                    # ball in each hand's frame in the cup (cm)
    cy = cup_yaw if cup_yaw is not None else 12.0
    if fold:
        # the cup 4 cm higher brings the wrist mounts together (0.02 cm at the 12 deg turn-out);
        # turned out 8 deg with the ball 1.5 cm toward the little fingers: 1.6 cm in the cup,
        # 1.35 squeezing, 2.2 folding (measured)
        dcup = (3.8, -1.5, -1.5)
        cy = cup_yaw if cup_yaw is not None else 8.0
    plan += [
        # out of the interlock: the palms start to turn up under the ball, the crossed fingers half open
        about_ball("tocup15", 1.2, C, 15.0, 15.0, (4.0, -3.7, 4.0), (4.0, -3.7, 4.0), pitch=3.0,
                   flex=half_fx, spread=sp_half, thumb=0.2, thumb_r=0.6, yaw=-0.3 * cy, yaw_r=0.3 * cy),
        about_ball("tocup30", 1.2, C, 30.0, 30.0, (3.9, -2.5, 1.8), (3.9, -2.5, 1.8), pitch=6.0,
                   flex=half_fx, spread=sp_half, thumb=0.2, thumb_r=0.3, yaw=-0.7 * cy, yaw_r=0.7 * cy),
        about_ball("cupped", 1.4, C, 45.0, 45.0, dcup, dcup, pitch=10.0, yaw=-cy, yaw_r=cy),
    ]
    return plan + _cup_rest(C, cy, dcup, n_squeeze, n_press, press, twist_deg, place_dx, place_dy, rise, fold)


def _cup_squeezes(C, cy, dcup, n_squeeze, press_dn, dcup_r=None, pitch_r=None, sides="LR", flex_r=None,
                  tilt=45.0):
    """In the cup, one hand at a time closes its fingers onto the ball (SQUEEZE_FLEX) and moves `press_dn`
    cm in (both at once, the fingertips meet over the ball: 0.00 cm, measured)."""
    plan = []
    press_in = (dcup[0] - press_dn, dcup[1], -1.5)
    dr = dcup if dcup_r is None else dcup_r
    press_in_r = (dr[0] - press_dn, dr[1], dr[2])
    fr = CUP_FLEX if flex_r is None else flex_r                     # the right hand at rest between squeezes
    for k in range(1, n_squeeze + 1):
        if "L" in sides:
            plan += [
                about_ball(f"squeezeL{k}", 0.9, C, tilt, tilt, press_in, dr, pitch=10.0, flex=SQUEEZE_FLEX,
                           flex_r=fr, yaw=-cy, yaw_r=cy, pitch_r=pitch_r),
                about_ball(f"easeL{k}", 0.6, C, tilt, tilt, dcup, dr, pitch=10.0, flex_r=fr, yaw=-cy, yaw_r=cy,
                           pitch_r=pitch_r),
            ]
        if "R" in sides:
            plan += [
                about_ball(f"squeezeR{k}", 0.9, C, tilt, tilt, dcup, press_in_r, pitch=10.0, flex=CUP_FLEX,
                           flex_r=SQUEEZE_FLEX, yaw=-cy, yaw_r=cy, pitch_r=pitch_r),
                about_ball(f"easeR{k}", 0.6, C, tilt, tilt, dcup, dr, pitch=10.0, flex_r=fr, yaw=-cy, yaw_r=cy,
                           pitch_r=pitch_r),
            ]
    return plan


SLIDE_LUMP_XY = (0.015, -0.020)  # where the lump lies after the slide-out release, from the clasp centre (m):
# the clasped lump's centroid (2.2, -2.2) less a little drag by the plate (estimate)
PAT_LUMP_XY = (-0.042, -0.025)   # where the released lump lies, from the clasp centre (m): v22, the
# 192^3 run (-3.1, -1.5) and the 128^3 one (-6.5, -3.8) at the end, (-4.2, -2.5) after 'part'


def _pat_phases(Lg, clamp_dn=3.75, open_dn=6.0, far_dn=9.0, tilt=10.0, flex=((25.0, 10.0, 5.0),) * 4,
                thumb=0.1, stagger=1.5, order=("y", "x", "c", "y", "x", "c"), y_df=5.5, y_pitch_r=-80.0, y_high=13.0,
                cap_dn=2.5, cap_dn2=1.5, z=0.065, left_off=(12.0, -6.0, 0.0), twist_dn=4.0, twist_s=4.0,
                twist_tilt=0.0, twist_flex=((12.0, 5.0, 3.0),) * 4, twist_dur=1.5, clamp_dn2=3.0, stagger2=2.5,
                clamp_dn3=2.75, stagger3=3.0, cap_dn3=-0.3, x_dn=None, y_dn=None, lift_place=None, lift_z=0.10,
                set_z=0.055):
    """PAT the released lump round on the snow bed, with clamps in `order`:
      "x": the pair comes down on either side of it, palms upright (`tilt` from vertical, facing in,
           fingers forward, staggered `stagger` cm along the fingers so the little fingers pass each
           other), `far_dn` cm from its centre, and clamps to `clamp_dn` a side;
      "y": across the wrist axis -- the LEFT hand at the +y side, palm facing -y, fingers toward +x,
           and the RIGHT at the -y side with its fingers hanging DOWN as a band (pitch `y_pitch_r`, its
           knuckles `y_df` cm above the lump centre; the pair yawed 90 with the fingers forward points
           one hand's fingers at its own base, and fingers up puts the forearm under the table: static
           searches and the design panel, 2026-10-29). The right hand gets there high at the -y side,
           palm down, turns fingers-down, then descends;
      "c": the cap -- the right palm flat over the lump `cap_dn` cm above its centre (`cap_dn2` the
           second time), the left hand `left_off` away;
      "t": a twist -- the x palms, just touching, shear along y in opposite directions (flat fingers,
           tilt `twist_tilt`) to spin the lump a quarter turn on the bed.
    Each clamp recentres the lump along its axis, so the release only needs to put it within ~3 cm;
    `z` is the lump centre height for the clamps (m above the table). Flat (lip) fingers, thumbs out:
    cupped fingers meet inside a 7.5 cm clamp.

    The second time an axis is clamped it closes to `clamp_dn2` a side (the x palms staggered
    `stagger2`) and the second cap to `cap_dn2`: the hardened snow compacts under a kinematic hand
    rather than flowing, so a 7.5 cm clamp on two axes left the thin axis at 5.7 cm (v5, 128^3:
    9.5 x 9.7 x 5.7 after y, x, cap) -- the lump only rounds when every axis is closed to about
    the thin one. `x_dn` / `y_dn` (per-round tuples, cm a side) override the spacings per axis:
    the clamps bite harder at a finer grid (v6 at 192^3: x 3.0 a side left a 4 cm slab where
    128^3 left 6.2; the finger band across y is less effective than a palm), so a run at 192^3
    wants x (4.25, 3.75), y (3.0, 2.5) and the second cap at the lump centre.

    `lift_place` = (dx, dy) m: after the LAST x clamp the palms keep their grip, LIFT the ball
    `lift_z` up out of the bed (its sintered base tears off), CARRY it by (dx, dy) -- toward the
    robots, onto bare table -- SET it down with its centre `set_z` above the table (the upright
    palms' lower edges cannot go lower; the ball drops the last ~2 cm) and open. On the bed the
    rounded lump sat half-buried in the shed snow (v8, 192^3)."""
    Lg = np.array(Lg, float); Lg[2] = z
    zero = (0.0,) * 4
    open_fx = ((5.0, 5.0, 2.0),) * 4
    base = dict(flex=flex, flex_r=flex, spread=zero, spread_r=zero, thumb=thumb, thumb_r=thumb)
    xpose = dict(pitch=0.0, yaw=0.0, yaw_r=0.0, **base)
    ypose = dict(pitch=0.0, pitch_r=y_pitch_r, yaw=90.0, yaw_r=90.0, flex=flex, flex_r=open_fx, spread=zero,
                 spread_r=zero, thumb=thumb, thumb_r=thumb)
    y_up = dict(pitch=0.0, pitch_r=0.0, yaw=90.0, yaw_r=-90.0, **base)      # the right palm down, fingers across
    cap = dict(pitch=0.0, yaw=0.0, yaw_r=-90.0, **base)
    plan = []
    prev = None
    n_cap = 0
    for k, ax in enumerate(order):
        n_same = order[:k].count(ax)
        tag = ax if n_same == 0 else f"{ax}{n_same + 1}"
        if ax == "t":
            tw = dict(pitch=0.0, yaw=0.0, yaw_r=0.0, flex=twist_flex, flex_r=twist_flex, spread=zero, spread_r=zero,
                      thumb=thumb, thumb_r=thumb)
            if prev == "y":
                plan.append(about_ball(f"corner_{tag}", 1.0, Lg, 0.0, 0.0, (far_dn, 0.0, 0.0), (far_dn, 0.0, 0.0),
                                       pitch=0.0, pitch_r=0.5 * y_pitch_r, yaw=45.0, yaw_r=45.0, **base))
            plan += [
                about_ball(f"twist_in_{tag}", 0.8, Lg, twist_tilt, twist_tilt, (open_dn, 0.0, twist_s), (open_dn, 0.0, -twist_s), **tw),
                about_ball(f"twist_on_{tag}", 0.6, Lg, twist_tilt, twist_tilt, (twist_dn, 0.0, twist_s), (twist_dn, 0.0, -twist_s), **tw),
                about_ball(f"twist_{tag}", twist_dur, Lg, twist_tilt, twist_tilt, (twist_dn, 0.0, -twist_s), (twist_dn, 0.0, twist_s), **tw),
                about_ball(f"twist_off_{tag}", 0.6, Lg, twist_tilt, twist_tilt, (open_dn, 0.0, -twist_s), (open_dn, 0.0, twist_s), **tw),
            ]
            prev = "x"
            continue
        if ax == "c":
            dn = (cap_dn, cap_dn2, cap_dn3)[min(n_cap, 2)]
            n_cap += 1
            # the left hand clears to the -x side (via the +y side if it was there), the right rises and
            # rolls palm-down over the lump with its fingers across, then presses
            if prev == "y":
                plan.append(about_ball(f"cap_in_{tag}", 1.0, Lg, 0.0, -90.0, (far_dn, 0.0, 0.0), (far_dn, -far_dn, 0.0), **y_up))
            plan += [
                about_ball(f"over_{tag}", 1.0, Lg, tilt, -90.0, left_off, (dn + 4.0, 0.0, 0.0), **cap),
                about_ball(f"cap_{tag}", 0.8, Lg, tilt, -90.0, left_off, (dn, 0.0, 0.0), **cap),
                about_ball(f"hold_{tag}", 0.3, Lg, tilt, -90.0, left_off, (dn, 0.0, 0.0), **cap),
                about_ball(f"up_{tag}", 0.6, Lg, tilt, -90.0, left_off, (dn + 4.0, 0.0, 0.0), **cap),
            ]
            prev = "c"
            continue
        c_dn = (clamp_dn, clamp_dn2, clamp_dn3)[min(n_same, 2)]
        per_axis = x_dn if ax == "x" else (y_dn if ax == "y" else None)
        if per_axis is not None:
            c_dn = per_axis[min(n_same, len(per_axis) - 1)]
        st = (stagger, stagger2, stagger3)[min(n_same, 2)]
        if ax == "x":
            if prev == "y":
                # the left swings round the (-x,+y) corner, the right rises off the band pose and comes
                # round the (+x,-y) corner, both `far_dn` out
                plan.append(about_ball(f"corner_{tag}", 1.0, Lg, 0.0, 0.0, (far_dn, 0.0, 0.0), (far_dn, 0.0, 0.0),
                                       pitch=0.0, pitch_r=0.5 * y_pitch_r, yaw=45.0, yaw_r=45.0, **base))
            dl_, dr_ = lambda d: (d, 0.0, st), lambda d: (d, 0.0, -st)
            tl, tr, pose = tilt, tilt, xpose
        else:
            # the right hand comes to the -y side high, palm down, turns its fingers down, then descends
            # with the left already at the +y side; from an x clamp the left swings round the corner first
            if prev == "x":
                plan.append(about_ball(f"corner_{tag}", 1.0, Lg, 0.0, 0.0, (far_dn, 0.0, 0.0), (far_dn, 0.0, 0.0),
                                       pitch=0.0, pitch_r=0.0, yaw=45.0, yaw_r=45.0, **base))
            # (the turn 10 cm up with the left 9 out put the right forearm 3 vertices into the left upper
            # arm: planner v5; 13 up with the left 12 out)
            plan += [
                about_ball(f"high_{tag}", 1.0, Lg, 0.0, -90.0, (far_dn + 3.0, 0.0, 0.0), (y_high, -far_dn, 0.0), **y_up),
                about_ball(f"turn_{tag}", 0.8, Lg, 0.0, 0.0, (far_dn + 3.0, 0.0, 0.0), (far_dn, 0.0, y_df + y_high - 5.5), **ypose),
            ]
            dl_, dr_ = lambda d: (d, 0.0, 0.0), lambda d: (d, 0.0, y_df)
            tl, tr, pose = 0.0, 0.0, ypose
        last_x = ax == "x" and lift_place is not None and order[k + 1:].count("x") == 0
        for name, dn, dur in (("near", far_dn, 1.2 if prev is None else 0.8), ("clamp", c_dn, 1.0), ("hold", c_dn, 0.3),
                              ("open", open_dn, 0.6)):
            if name == "open" and last_x:
                break
            plan.append(about_ball(f"{name}_{tag}", dur, Lg, tl, tr, dl_(dn), dr_(dn), **pose))
        if last_x:
            Lp = Lg + np.array([lift_place[0], lift_place[1], 0.0])
            Lu = Lg + np.array([0.0, 0.0, lift_z]); Lpu = Lp + np.array([0.0, 0.0, lift_z])
            Ls = Lp.copy(); Ls[2] = set_z
            # (phase names distinct from the pick's 'lift' / the clasp's 'carry': the run logs by name)
            plan += [
                about_ball("lift_p", 1.0, Lu, tl, tr, dl_(c_dn), dr_(c_dn), **pose),
                about_ball("carry_p", 2.0, Lpu, tl, tr, dl_(c_dn), dr_(c_dn), **pose),
                about_ball("set_p", 1.0, Ls, tl, tr, dl_(c_dn), dr_(c_dn), **pose),
                about_ball("open_p", 0.6, Ls, tl, tr, dl_(open_dn), dr_(open_dn), **pose),
                about_ball("up_p", 0.8, Ls + np.array([0.0, 0.0, 0.08]), tl, tr, dl_(far_dn), dr_(far_dn), **pose),
            ]
        if ax == "y":
            # the band rises straight up before anything else moves
            plan.append(about_ball(f"rise_{tag}", 0.6, Lg, 0.0, 0.0, (far_dn, 0.0, 0.0), (far_dn, 0.0, y_df + y_high - 5.5), **ypose))
        prev = ax
    return plan


KNEAD_LUMP_OFF = (0.022, -0.021, -0.030)   # the clasped lump's centroid from the clasp ball centre (m):
# past the left plate's little-finger edge, toward the wrists, straddling the palm plane (v22, 192^3,
# the end of 'clasped': box x -2.6..+7.0, y -7.4..+2.6, z -6.6..+0.7 cm; measured offline, one-off
# check not in the repo)


DRAG_PATH = ((0.8, 1.0, 2.0, "flat", 0.6, -8.0), (1.0, -1.0, 3.5, "flat", 0.8, -8.0), (1.5, -2.5, 5.0, "flat", 0.8, -8.0),
             (2.5, -2.5, 5.0, "cup", 0.6, 0.0))   # (d_n above Ch, palm x, palm y (cm), right fingers, s, twist deg)
# the pair rolled -8 deg (as the presses were) while the right palm is under 1.5 cm above the clasp centre:
# level, its heel meets the left thumb once the gap is under 4.9 cm (static search 2026-10-29)


def _knead_tail(Ch, dl, dr0, rise, lump_off=KNEAD_LUMP_OFF, gaps=(6.0, 6.0, 5.8, 5.8), orbit_r=2.5,
                orbit_s=2.0, orbit_dy=-1.0, thumb=0.5, flex=CUP_FLEX, flex_r=CUP_FLEX, turn_s=0.6,
                gather="turn", drag_path=DRAG_PATH, orbit_cx=0.0):
    """The clasp phase as a KNEAD: the lump is rounded between the palms instead of pressed flat.

    After the roll-over cover the lump is a 10 x 10 x 6 cm slab leaning on the left plate's
    little-finger edge, most of it hanging past the hand (measured, v22): the presses can only
    thin it. So first the left hand TURNS UNDER it -- palm up, yaw 0 -> 90 (fingers toward +x,
    where the slab hangs), its centre moving to under the slab's centroid 3 cm lower -- so the
    slab lands flat on the palm with the left fingers curled up past its +x end and the left
    thumb at +y; the right palm comes down over it with its fingers across (-x) curled down and
    its thumb at -y: a shallow two-hand cage (deeper finger curls put the two hands' fingers
    through each other, static search 2026-10-29). Then the right palm ORBITS over the lump
    (`orbit_r` cm radius, `orbit_s` s per turn, one turn per entry of `gaps`, the palm gap set
    by `gaps`): the lump is rolled between the palms and crushed wherever it stands taller than
    the gap, as a ball is rolled round between two hands. Then settle, lower, open, tip toward
    -y, part, withdraw.

    gather="turn" is the turn-under above. At 128^3 it dropped the slab: as the palm sank and
    turned, the slab -- which sits toward the wrists -- slid off the little-finger edge before
    the palm was under it (v1, 2026-10-29). gather="drag" keeps the left plate where it is and
    has the RIGHT palm, pressing the slab's top from the clasp, drag it over the left palm toward
    the index side (-x) and the fingers (+y) along `drag_path`, rising as the slab levels; the
    orbits then run over the left palm's centre with the left hand unturned (fingers +y as the
    far wall, thumb at -x, the right fingers across at -x, its thumb at -y), and the release is
    the clasp's (tip toward +x, the little-finger edge)."""
    Ch = np.asarray(Ch, float)
    Lc = Ch + np.asarray(lump_off, float)
    lip_fx = ((25.0, 10.0, 5.0),) * 4
    flat_fx = ((12.0, 5.0, 3.0),) * 4
    open_fx = ((5.0, 5.0, 2.0),) * 4
    zero = (0.0,) * 4
    knead = dict(yaw=90.0, yaw_r=-90.0, flex=flex, flex_r=flex_r, spread_r=zero, thumb=thumb, thumb_r=thumb)
    dl1 = (dl[0], 0.0, 0.0)                                       # the left palm centred under the lump
    # the right palm's place: from its clasp offsets about Ch to over the lump at the first gap
    def r_off(C_about, P):
        d = (P - C_about) * 100.0                                 # the palm at Ch + (d2, d1, d0) for n=-z, u=-y, f=-x
        return (d[2], d[1], d[0])
    Pr0 = Ch + np.array([dr0[2], dr0[1], dr0[0]]) / 100.0
    Pr1 = Lc + np.array([0.0, 0.0, gaps[0] - dl[0]]) / 100.0
    plan = []
    yaw_l = 90.0
    if gather == "drag":
        yaw_l = 0.0
        fxs = {"flat": flat_fx, "lip": lip_fx, "cup": CUP_FLEX}
        for k, (dn, px, py, fxn, dur, a) in enumerate(drag_path, 1):
            plan.append(about_ball(f"drag{k}", dur, Ch, 90.0 + a, -90.0 - a, dl, (dn, py, px), yaw=0.0, yaw_r=-90.0,
                                   flex=lip_fx, flex_r=fxs[fxn], spread_r=zero, thumb=0.1, thumb_r=thumb))
        # the orbits run over the left palm's centre: dl puts the clasp centre 1 cm toward the pinky
        # (+x) and 1.5 cm toward the wrist (-y) of it
        Lc = Ch + np.array([dl[1], -dl[2], 0.0]) / 100.0
        # the left fingers at the lip, the right ones flat: cupped, the two hands' curled fingers
        # meet over the left's knuckles at the orbit's +y side (1083 vertices inside, planner)
        knead = dict(knead, yaw=0.0, flex=lip_fx, flex_r=flat_fx)
        # the orbit sits toward +x / +y of the palm centre: at its -x end the right little finger
        # (pointing across) swept into the left thumb (1037 vertices inside, planner 2026-10-29)
        orbit_cx, orbit_dy = 1.5, 1.0
    else:
        for k, s in enumerate((1.0 / 3.0, 2.0 / 3.0, 1.0), 1):
            Ck = Ch + s * (Lc - Ch)
            dlk = (dl[0], dl[1] * (1.0 - s), dl[2] * (1.0 - s))
            plan.append(about_ball(f"turn{k}", turn_s, Ck, 90.0, -90.0, dlk, r_off(Ck, Pr0 + s * (Pr1 - Pr0)),
                                   yaw=90.0 * s, yaw_r=-90.0, flex=flex, flex_r=flex_r if s == 1.0 else flat_fx,
                                   spread_r=zero, thumb=0.2 + s * (thumb - 0.2), thumb_r=0.1 + s * (thumb - 0.1)))
    n_wp = 8
    for j, g in enumerate(gaps, 1):
        for i in range(1, n_wp + 1):
            th = 2.0 * np.pi * i / n_wp
            # the right palm at (+sx, +sy) from over the lump: with n = -z, u = -y, f = -x its
            # offsets are (d_n, d_u, d_f) = (gap - d_l, sy, sx); the orbit is an ellipse, 0.8 as
            # wide across (y) as along (x), centred `orbit_dy` toward the right thumb: the palm
            # shifted 2 cm the other way brings that thumb onto the left ring finger (0.15 cm)
            sx, sy = orbit_r * np.cos(th) + orbit_cx, 0.8 * orbit_r * np.sin(th) + orbit_dy
            plan.append(about_ball(f"orbit{j}_{i}", orbit_s / n_wp, Lc, 90.0, -90.0, dl1, (g - dl[0], sy, sx), **knead))
    g = gaps[-1]
    plan.append(about_ball("settle2", 0.3, Lc, 90.0, -90.0, dl1, (g - dl[0], orbit_dy, orbit_cx), **knead))
    Cl = Lc.copy(); Cl[2] = 0.100
    Ct = Lc.copy(); Ct[2] = 0.052
    rel = dict(yaw=yaw_l, yaw_r=-90.0, flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1)
    plan += [
        about_ball("lower", 1.0, Cl, 90.0, -90.0, dl1, (g - dl[0], orbit_dy, orbit_cx), **knead),
        about_ball("open", 1.0, Cl, 90.0, -90.0, dl1, (9.0, 0.0, 0.0), flex=lip_fx, **rel),
        # tilt about the fingers: the little-finger edge (-y turned, +x unturned) drops and the lump slides off
        about_ball("tip60", 0.8, Cl, 60.0, -90.0, (3.6, -1.7, 0.0), (9.0, 0.0, 0.0), flex=lip_fx, **rel),
        about_ball("tip45", 0.6, Cl, 45.0, -90.0, (3.6, -2.5, 0.0), (9.0, 0.0, 0.0), flex=lip_fx, **rel),
        about_ball("part", 1.0, Cl, 60.0, -90.0, (4.0, -7.0, 0.0), (12.0, 0.0, 0.0), flex=open_fx, spread=zero, **rel),
        about_ball("withdraw", 1.5, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (13.8, -3.0, -1.5),
                   (13.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
        about_ball("end", 0.8, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (17.8, -3.0, -1.5),
                   (17.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
    ]
    return plan


def _hold_tail(C, cy, dcup, n_press, press, twist_deg, place_dx, place_dy, rise, gap0=6.0, du_r=2.0, df_r=1.0,
               thumb_r=0.5, lift_c=0.0, dcup_r=None, pitch_r=None, roll_pitch=7.0, roll_pitch_r=None,
               roll_dn=3.2, roll_yaw_r=-10.0, wall_pitch=7.0, cover_pitch=2.0, tray=False, cover="rollover",
               release="open", knead=None, pat=None):
    """hold_plan after the squeezes. In the approved book turn the right hand swung away and came back
    over the left palm's middle: at 128^3 ~55 % of the snow (the half that sat on the right palm in the
    cup) hung past the left palm's little-finger edge, and the right palm, 8.2 -> 7.3 cm above the left
    one, never reached the snow (at most 5.2 cm thick): nothing was pressed (median Jp 1.0). Here:
    ROLL the cup as one piece 45 deg toward the left -- the left palm flat, the right one upright as a
    wall on its little-finger edge, so the snow slides onto the left palm against the right hand; then
    the right hand CLOSES over it like a book cover, its index edge sweeping the top of the pile in,
    and stops palm down `gap0` cm over the left palm (fingers forward, flat; the left fingers ease to a
    lip so the two hands clear); three PRESSES of `press` m each with the pair rolled +-`twist_deg`;
    carry, lower, roll back to vertical palms onto the table, straighten, PART the palms and only then
    rise (rising first, the two upright palms clamped the ball and lifted it: friction 1.2).

    The covering hand's fingers lie ACROSS the ball (yaw -90) with its thumb curled (`thumb_r`): with
    the fingers forward its wrist housing sat inside the left forearm (link4) for the whole clasp, and
    with the thumb open the thumb hung through that forearm during the presses -- a sampled-surface
    gap read 0.1-0.2 cm either way. Across + thumb 0.5, 2 cm toward its little finger and 1 cm forward
    of the ball: 1.7 cm clearance, nothing inside (all-link search, 54 poses, 2026-10-28)."""
    lip_fx = ((25.0, 10.0, 5.0),) * 4
    flat_fx = ((12.0, 5.0, 3.0),) * 4
    open_fx = ((5.0, 5.0, 2.0),) * 4
    zero = (0.0,) * 4
    Ch = C + np.array([0.0, 0.0, lift_c])
    dl = dcup
    dw = dcup if dcup_r is None else dcup_r                      # the right hand as the wall
    dr = (gap0 - dl[0], du_r, df_r)                              # palm down over the snow, fingers across
    up = dict(spread_r=zero, thumb=0.1, thumb_r=thumb_r)
    clasp = dict(flex=lip_fx, flex_r=flat_fx, yaw_r=-90.0, **up)
    # every waypoint below is a measured all-link clean pose (0 vertices inside; measured offline
    # 2026-10-28, one-off check not in the repo): the roll with the right hand eased to 4.5 cm; the
    # wall turned -30 deg and 4.5 cm forward; the cover 6.5 cm off the ball (at 5.5 the swing from
    # the wall brushed the left pinky tip, 6 vertices, v7); presses rolled to the -twist side only
    # (rolled the other way the curled thumb enters the left palm's edge once the gap is under 4.8
    # cm); the carry kept rolled; the unroll with the approved book tail's offsets and open fingers
    wall = (3.2, -1.0, 4.5)
    # In the 160^3 run of v8 the 500 cm3 handful -- a sintered slab by then -- fell out during the
    # roll: that roll eased the right palm from 3.2 to 4.5 cm off the ball for the arm clearance,
    # which widened the V by 1.3 cm, and the freed slab tipped into the gap and slid out of the
    # wrist corner (the palm seam stayed shut, 0.2 cm; measured). A rigid roll cannot keep the
    # palm pressing (3.2 cm at 70/20: 77 vertices of the left forearm inside the right flange;
    # static search), nor be nose-down (64 poses), nor can the left palm unfold alone (48 poses:
    # little-finger edges). What clears is turning the right hand to yaw -10 and moving it forward
    # while the pair rolls: 55/35 at 2.5 cm forward (0.27 cm clear), 65/25, 75/15 at 4.5 (0.9), 85/5
    # at 4.5 turned -30 (1.0), into the wall -- the right palm stays 3.2 cm from the ball throughout
    # (v9 check, 128^3: 97 % of the handful kept through the four steps). The wall keeps the roll's
    # pitches: v9 nodded both palms to -6 there (the right from +20) and the twist levered the
    # whole slab out of the finger end in one second; the left fingers stay at CUP_FLEX.
    pr = pitch_r if roll_pitch_r is None else roll_pitch_r
    roll = dict(pitch=roll_pitch, yaw=-cy, pitch_r=pr, flex=CUP_FLEX, flex_r=CUP_FLEX)
    if tray:
        # from the shallow tray (70/70, the ball 3.5 cm toward each pinky edge): the pair tips to an L
        # with the right hand still in its tray place, then the right hand turns and steps forward as
        # it rises to the wall (tip 90/50 and 90/40 in the tray place collide: 17 / 59 inside; turned
        # -10 at (3.2, -2, 2.5) 1.6 cm clear, -30 at the wall offsets 2.2; static search 2026-10-28)
        roll["pitch"] = 10.0
        hand_over = [
            about_ball("tip80", 0.8, Ch, 80.0, 60.0, dl, dw, yaw_r=cy, **roll),
            about_ball("tip45", 0.8, Ch, 90.0, 45.0, dl, (roll_dn, -2.7, 1.5), yaw_r=0.0, **roll),
            about_ball("tip30", 0.8, Ch, 90.0, 30.0, dl, (roll_dn, -2.0, 2.5), yaw_r=roll_yaw_r, **roll),
            about_ball("tip15", 0.8, Ch, 90.0, 15.0, dl, wall, yaw_r=-30.0, **roll),
        ]
        wall_pitch = 10.0
    else:
        hand_over = [
            about_ball("turn", 0.8, Ch, 55.0, 35.0, dl, (roll_dn, dw[1], 2.5), yaw_r=roll_yaw_r, **roll),
            about_ball("roll65", 0.8, Ch, 65.0, 25.0, dl, (roll_dn, dw[1], 4.5), yaw_r=roll_yaw_r, **roll),
            about_ball("roll75", 0.8, Ch, 75.0, 15.0, dl, (roll_dn, dw[1], 4.5), yaw_r=roll_yaw_r, **roll),
            about_ball("roll85", 0.8, Ch, 85.0, 5.0, dl, (roll_dn, dw[1], 4.5), yaw_r=-30.0, **roll),
        ]
    plan = hand_over + [
        about_ball("wall", 1.0, Ch, 90.0, 0.0, dl, wall, pitch=wall_pitch, pitch_r=pr, yaw=-0.5 * cy, yaw_r=-30.0,
                   flex=CUP_FLEX, flex_r=CUP_FLEX),
        about_ball("settle_wall", 0.6, Ch, 90.0, 0.0, dl, wall, pitch=wall_pitch, pitch_r=pr, yaw=-0.5 * cy,
                   yaw_r=-30.0, flex=CUP_FLEX, flex_r=CUP_FLEX),
    ]
    if cover == "rollover":
        # the right palm never lets go: from the wall it rolls over the top of the lump 3.2-4 cm from
        # the ball centre, fingers curled (flat fingers across sweep into the left's curled tips:
        # 133-800 inside), thumb curled from -45 on, the left fingers eased to the lip; every waypoint
        # a measured clean pose (0.5-2.5 cm; the -60 step 0.16; static search 2026-10-28). v10 backed
        # the right hand off to 6.5 cm at cover45 and the wedge in the corner dropped (100 % in 1.2 s).
        ov = dict(flex=lip_fx, flex_r=CUP_FLEX, spread_r=zero, thumb=0.1, thumb_r=thumb_r)
        plan += [
            about_ball("over15", 0.6, Ch, 90.0, -15.0, dl, wall, pitch=wall_pitch, pitch_r=10.0, yaw=-0.5 * cy,
                       yaw_r=-30.0, flex=CUP_FLEX, flex_r=CUP_FLEX),
            about_ball("over30", 0.6, Ch, 90.0, -30.0, dl, wall, pitch=wall_pitch, pitch_r=10.0, yaw=-0.5 * cy,
                       yaw_r=-45.0, flex=CUP_FLEX, flex_r=CUP_FLEX),
            about_ball("over45", 0.6, Ch, 90.0, -45.0, dl, (4.0, -1.0, 4.0), pitch=4.0, pitch_r=0.0,
                       yaw=-0.25 * cy, yaw_r=-60.0, **ov),
            about_ball("over60", 0.6, Ch, 90.0, -60.0, dl, (4.0, 1.0, 2.0), pitch=cover_pitch, pitch_r=0.0,
                       yaw=-0.25 * cy, yaw_r=-75.0, **ov),
            about_ball("over75", 0.6, Ch, 90.0, -75.0, dl, (4.0, 2.0, 1.0), pitch=cover_pitch, pitch_r=0.0,
                       yaw_r=-90.0, **ov),
            about_ball("cover90", 0.8, Ch, 90.0, -90.0, dl, (3.5, dr[1], dr[2]), yaw_r=-90.0, **ov),
            about_ball("clasped", 1.2, Ch, 90.0, -90.0, dl, dr, **clasp),
        ]
    else:
        plan += [
            about_ball("cover45", 1.2, Ch, 90.0, -45.0, dl, (6.5, 2.0, 2.5), pitch=cover_pitch,
                       yaw=-0.25 * cy, yaw_r=-45.0, flex=lip_fx, flex_r=flat_fx, spread_r=zero, thumb_r=thumb_r),
            # finish turning palm-down with the fingers across while still 5.5 cm off the pile, THEN descend:
            # turning and descending at once swept the right pinky tip through the left one (68 inside, v5)
            about_ball("cover90", 1.0, Ch, 90.0, -90.0, dl, (5.5, dr[1], dr[2]), **clasp),
            about_ball("clasped", 1.2, Ch, 90.0, -90.0, dl, dr, **clasp),
        ]
    if knead is not None:
        if pat is not None or release != "open":
            raise ValueError("knead= has its own release (_knead_tail); it takes neither pat= nor release='slide'")
        return plan + _knead_tail(Ch, dl, dr, rise, **knead)
    g = gap0
    for k in range(1, n_press + 1):
        a = -twist_deg if k % 2 else 0.0
        plan.append(about_ball(f"twist{k}", 0.8, Ch, 90.0 + a, -90.0 - a, dl, (g - dl[0], du_r, df_r), **clasp))
        g -= press * 100.0
        plan.append(about_ball(f"press{k}", 1.0, Ch, 90.0 + a, -90.0 - a, dl, (g - dl[0], du_r, df_r), **clasp))
    dr = (g - dl[0], du_r, df_r)
    Cc = Ch + np.array([place_dx, place_dy, 0.0])
    # The clasped lump is a 10 cm wedge standing on its tip at the left plate's pinky edge under the
    # right palm -- held by edge friction, it slips out in ~2 s of static hold (v13/v17: lost during
    # settle2 + carry, even with zero carry displacement). So no dwell: straight from the last press
    # down to where its bottom is ~0.5 cm off the table (it hangs 9.5 cm below the ball centre), in
    # 1 s; a slip then only sets it down. The carry exists only when the ball is placed elsewhere.
    Cl = Cc.copy(); Cl[2] = 0.100
    Ct = Cc.copy(); Ct[2] = 0.052                               # (0.040: a hand 0.14 cm into the table)
    t = twist_deg
    plan += [about_ball("settle2", 0.2, Ch, 90.0 - t, -90.0 + t, dl, dr, **clasp)]
    if abs(place_dx) + abs(place_dy) > 1e-6:
        plan += [about_ball("carry", 2.0, Cc, 90.0 - t, -90.0 + t, dl, dr, **clasp)]
    plan += [about_ball("lower", 1.0, Cl, 90.0 - t, -90.0 + t, dl, dr, **clasp)]
    if release == "slide":
        # the lump is set down FLAT: the covering palm stays on its top (gap as pressed) while the lower
        # plate slides out from under it toward the left base, in two steps, then rises; the lump stays
        # on the bed under the right palm, thin axis up (the open release below tips the plate and the
        # slab pivots off the little-finger edge to stand on an edge, which the on-snow clamps cannot
        # round: pat v3, 128^3). Then the pat clamps and the withdrawal.
        pat_phases = _pat_phases(Ct + np.array([*SLIDE_LUMP_XY, 0.0]), **pat) if pat is not None else []
        sl = dict(flex=flat_fx, flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0)
        plan += [
            about_ball("slide1", 1.0, Cl, 90.0, -90.0, (dl[0], -5.0, dl[2]), dr, **sl),
            about_ball("slide2", 1.0, Cl, 90.0, -90.0, (dl[0], -11.0, dl[2]), dr, **sl),
            about_ball("slide3", 0.8, Cl, 90.0, -90.0, (dl[0] - 3.0, -14.0, dl[2]), (dr[0] + 5.0, dr[1], dr[2]), **sl),
        ] + pat_phases + [
            about_ball("withdraw", 1.5, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (13.8, -3.0, -1.5),
                       (13.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
            about_ball("end", 0.8, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (17.8, -3.0, -1.5),
                       (17.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
        ]
        return plan
    if release == "open":
        # the lump is on the snow: the covering hand lifts straight off, the lower hand slides out
        # sideways (away from the lump, which sits at its pinky edge), then both withdraw. Rolling
        # the pair back to upright palms on the snow (below) squashed the 14 x 14 x 10 cm lump into
        # a 17 x 17 x 7 pancake (v20, 128^3).
        pat_phases = _pat_phases(Ct + np.array([*PAT_LUMP_XY, 0.0]), **pat) if pat is not None else []
        plan += [
            about_ball("open", 1.0, Cl, 90.0, -90.0, dl, (9.0, du_r, df_r), flex=lip_fx, flex_r=flat_fx,
                       spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0),
            # the lump sits hooked over the lower hand's pinky edge: sliding that hand away dragged it
            # 5 cm and the withdrawal lifted it 7 cm before it fell (v21, 128^3). So first TIP the plate
            # (tilt 60: the pinky edge drops ~2 cm and the lump slides off onto the snow), then slide.
            about_ball("tip", 0.8, Cl, 60.0, -90.0, (3.6, -1.7, -1.5), (9.0, du_r, df_r), flex=lip_fx,
                       flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0),
            about_ball("part", 1.0, Cl, 60.0, -90.0, (4.0, -7.0, -1.5), (12.0, du_r, df_r), flex=open_fx,
                       flex_r=flat_fx, spread=zero, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0),
        ] + pat_phases + [
            about_ball("withdraw", 1.5, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (13.8, -3.0, -1.5),
                       (13.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
            about_ball("end", 0.8, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (17.8, -3.0, -1.5),
                       (17.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
        ]
        return plan
    plan += [
        # roll back as one piece (left 90 -> 0, right -90 -> 0) as the ball reaches the table, the
        # right hand backing off to the approved book tail's offsets (measured clean there)
        about_ball("unroll60", 1.2, Cl + np.array([0, 0, -0.015]), 60.0, -60.0, (3.6, -1.7, -1.5), (4.8, -1.2, -0.6),
                   flex=lip_fx, flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-60.0),
        about_ball("unroll30", 1.2, Cl + np.array([0, 0, -0.035]), 30.0, -30.0, (3.7, -2.3, -1.5), (4.8, -2.2, -1.1),
                   flex=flat_fx, flex_r=((10.0, 5.0, 2.0),) * 4, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-30.0),
        about_ball("upright", 1.2, Ct, 0.0, 0.0, (4.0, -3.0, -1.5), (4.0, -3.0, -1.5), flex=open_fx,
                   flex_r=open_fx, spread=zero, spread_r=zero, thumb=0.1, thumb_r=0.1),
        about_ball("uncurl", 1.2, Ct, 0.0, 0.0, (3.8, -3.0, -1.5), (3.8, -3.0, -1.5), flex=open_fx,
                   spread=zero, thumb=0.1),
        about_ball("release", 1.0, Ct, 0.0, 0.0, (8.8, -3.0, -1.5), (8.8, -3.0, -1.5), flex=open_fx,
                   spread=zero, thumb=0.1),
        about_ball("unhook", 1.0, Ct + np.array([0, 0, rise]), 0.0, 0.0, (10.8, -3.0, -1.5), (10.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
        about_ball("withdraw", 1.5, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (13.8, -3.0, -1.5),
                   (13.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
        about_ball("end", 0.8, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (17.8, -3.0, -1.5), (17.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
    ]
    return plan


def _cup_rest(C, cy, dcup, n_squeeze, n_press, press, twist_deg, place_dx, place_dy, rise, fold, press_dn=0.2):
    """cup_plan after the cup is formed around the ball centre `C` (hands turned out `cy` deg, the ball
    at `dcup` cm in each hand's frame): the alternating squeezes (the squeezing hand closes its
    fingers and moves `press_dn` cm in), then the fold (fold=True) or the approved book turn, clasp,
    presses, carry, lowering and release."""
    plan = []
    open_fx = ((5.0, 5.0, 2.0),) * 4
    lip_fx = ((25.0, 10.0, 5.0),) * 4
    flat_fx = ((15.0, 5.0, 3.0),) * 4
    clasp_fx = ((35.0, 15.0, 5.0),) * 4                       # the clasp the user approved
    press_fx = ((30.0, 12.0, 5.0),) * 4
    zero = (0.0,) * 4
    plan += _cup_squeezes(C, cy, dcup, n_squeeze, press_dn)
    if fold:
        return plan + _cup_fold_rest(C, cy, dcup, n_press, press, twist_deg, place_dx, place_dy, rise)
    # close the book, higher up: the left palm flattens under the ball, the right hand comes over palm
    # down and turns its fingers across the ball (both hands' fingers forward, the bent tips meet at the
    # ball's front: 0.00 cm; turned, 1.8 cm at an 8.2 cm palm gap -- measured)
    gap = 8.2
    Cb = C + np.array([0.0, 0.0, 0.035])
    Ch = C + np.array([0.0, 0.0, 0.065])                        # the clasp: palms 23 and 31 cm high
    plan += [
        # the right hand swings wide with its fingers nearly straight, then closes to the clasp
        about_ball("book60", 1.2, Cb, 60.0, 0.0, (3.7, -1.5, -1.5), (4.6, -3.5, -1.0), pitch=6.0,
                   flex_r=flat_fx, yaw=-0.5 * cy, yaw_r=-20.0),
        about_ball("book75", 1.2, Ch, 75.0, -45.0, (3.6, -1.5, -1.5), (6.2, -1.5, -0.5), pitch=3.0,
                   flex=lip_fx, flex_r=flat_fx, yaw_r=-60.0),
        about_ball("clasped", 1.2, Ch, 90.0, -90.0, (3.6, -1.0, -1.5), (gap - 3.6, 0.0, 0.0),
                   flex=clasp_fx, flex_r=clasp_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0),
    ]
    # press from above, the pair rolled to one side, then the other
    for k in range(1, n_press + 1):
        a = twist_deg if k % 2 else -twist_deg
        plan.append(about_ball(f"twist{k}", 0.8, Ch, 90.0 + a, -90.0 - a, (3.6, -1.0, -1.5), (gap - 3.6, 0.0, 0.0),
                               flex=press_fx, flex_r=press_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0))
        gap -= press * 100.0
        plan.append(about_ball(f"press{k}", 1.0, Ch, 90.0 + a, -90.0 - a, (3.6, -1.0, -1.5), (gap - 3.6, 0.0, 0.0),
                               flex=press_fx, flex_r=press_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0))
    dr = gap - 3.6
    # carry the clasp toward the robots and down, then roll it back to vertical palms (the right hand
    # turning its fingers forward again) as the ball reaches the table; straighten, rise, part
    Cc = Ch + np.array([place_dx, place_dy, 0.0])
    Cl = Cc.copy(); Cl[2] = 0.105                               # the left hand's back ~2 cm above the table
    Ct = Cc.copy(); Ct[2] = 0.040                               # the ball on the table
    hold = dict(flex=clasp_fx, flex_r=clasp_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-90.0)
    plan += [
        about_ball("settle2", 0.6, Ch, 90.0, -90.0, (3.6, -1.0, -1.5), (dr, 0.0, 0.0), **hold),
        about_ball("carry", 2.0, Cc, 90.0, -90.0, (3.6, -1.0, -1.5), (dr, 0.0, 0.0), **hold),
        about_ball("lower", 1.5, Cl, 90.0, -90.0, (3.6, -1.0, -1.5), (dr, 0.0, 0.0), **hold),
        # the left palm carries the ball down as it turns; the right hand stays a little off it,
        # both opening their fingers so the bent tips do not meet across the gap
        about_ball("unturn60", 1.2, Cl + np.array([0, 0, -0.025]), 60.0, -60.0, (3.6, -1.7, -1.5), (4.8, -1.2, -0.6),
                   flex=lip_fx, flex_r=flat_fx, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-60.0),
        about_ball("unturn30", 1.2, Cl + np.array([0, 0, -0.05]), 30.0, -30.0, (3.7, -2.3, -1.5), (4.8, -2.2, -1.1),
                   flex=flat_fx, flex_r=((10.0, 5.0, 2.0),) * 4, spread_r=zero, thumb=0.1, thumb_r=0.1, yaw_r=-30.0),
        about_ball("upright", 1.2, Ct, 0.0, 0.0, (4.0, -3.0, -1.5), (4.0, -3.0, -1.5),
                   flex=open_fx, flex_r=open_fx, spread=zero, spread_r=zero, thumb=0.1, thumb_r=0.1),
        about_ball("uncurl", 1.2, Ct, 0.0, 0.0, (3.8, -3.0, -1.5), (3.8, -3.0, -1.5), flex=open_fx,
                   spread=zero, thumb=0.1),
        about_ball("unhook", 1.0, Ct + np.array([0, 0, rise]), 0.0, 0.0, (3.8, -3.0, -1.5), (3.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
        about_ball("release", 1.0, Ct + np.array([0, 0, rise]), 0.0, 0.0, (10.8, -3.0, -1.5), (10.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
        about_ball("withdraw", 1.5, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (13.8, -3.0, -1.5),
                   (13.8, -3.0, -1.5), flex=open_fx, spread=zero, thumb=0.1),
        about_ball("end", 0.8, Ct + np.array([0, 0, rise + 0.04]), 0.0, 0.0, (17.8, -3.0, -1.5), (17.8, -3.0, -1.5),
                   flex=open_fx, spread=zero, thumb=0.1),
    ]
    return plan



def hold_plan(n_squeeze=2, n_press=3, press=0.006, twist_deg=8.0, place_dy=PLACE_DY, place_dx=PLACE_DX,
              rise=0.08, scoop_z=0.085, cup_yaw=12.0, pinch=True, pinch_dn=3.2, stagger_f=2.0, pitch_r=20.0,
              tail="roll", squeeze_sides="R", tray=False, knead=None, pat=None, release="open"):
    """The user's 'hold + lift' pick, no interlock: the snow is lifted ON the
    palms instead of hanging from fingers it hardened around. Both hands go
    down into the drift's cap palms facing, fingers straight and together
    (thin plates going down squeeze nothing); then HOLD: each palm turns up
    to 45 deg about its own length while its little-finger edge slides in
    under the snow to meet the other one and the fingers bend round the
    front -- the two cupped hands are a bowl under the snow -- and LIFT it
    straight up with the snow resting on the palms. From the cup on it is
    cup_plan's approved sequence (no fold): two alternating squeezes, the
    book turn into the clasp, three presses, carry, lower, release. The
    turn starts with the hands 3.5 cm lower than the cup so their lowest
    vertices keep the same height (~2 cm) while the backs swing under the
    palms; `scoop_z` (the cup's ball centre in the drift) sets the V's floor
    5.3 cm below it and how much snow lies in the bowl (measured offline,
    one-off check not in the repo: ~240 cm^3 at 9 cm, ~170 at 10, ~110 at 11).

    pinch=True closes the cup until the two little-finger edges touch, so the
    snow on the palms is pinched off the snow under them: in the first cup
    (ball 3.8 cm off each palm, hands turned out 12 deg) the palm edges stay
    1.75 cm apart -- more than a 96^3 grid cell -- and at 96^3 the snow on the
    palms stayed joined through that slot to a column packed under the hands
    down to the table. With the ball 3.0 cm off each palm and the hands turned
    out 14 deg the palm edges are the closest links, 0.15 cm (at 12 deg the
    ring tips meet first, at 15 the wrist flanges; measured offline, one-off
    check not in the repo). The squeezes then keep the pinch and only close the
    fingers. Closing the edges brings the two wrist housings (link5 / flange)
    INTO each other at every depth tried (3.0-3.8 cm, 12-14 deg); the right
    hand pitched `pitch_r` (20 vs 10 deg) and set `stagger_f` cm forward along
    its fingers lets them pass: edges 0.30 cm apart, plates 0.95, nothing
    inside (all-link search, 2026-10-28). tail="roll" ends with _hold_tail (the
    cup rolled into the clasp, the right hand closing over the snow and
    pressing it); tail="book" with cup_plan's book turn."""
    base = default_plan(cradle_tilt=0.0, place_dy=place_dy, place_dx=place_dx)
    zl = base[[ph.name for ph in base].index("lift")].z
    C = np.array([0.0, PILE_C[1] + HAND_Y_OFF + 0.049, zl - 0.038])   # the cup in the air, as in cup_plan
    C1 = np.array([C[0], C[1], scoop_z])                              # ... and in the drift
    C0 = C1 + np.array([0.0, 0.0, -0.035])                            # where the facing palms go in
    cy = cup_yaw if pinch else 12.0
    # tray: the plates only 20 deg from flat (tilt 70) and the ball 3.5 cm toward each pinky edge, so
    # the pinky edges meet under it (0.34 cm, nothing inside, right hand pitched 10) and the snow lies
    # ON the plates. In the 90-deg V (ball 1 cm along the plates) 765 cm3 'held' had 26 cm3 on the
    # left plate and 361 under both palm planes -- a slab pinched at the seam plus a wedge between
    # the undersides, which no roll puts under the clasp (v9 check, 128^3, 2026-10-28).
    ct = 70.0 if tray else 45.0
    du = -3.5 if tray else -1.0
    dcup = (pinch_dn, du, -1.5) if pinch else (3.8, -1.0, -1.5)
    dcup_r = (dcup[0], dcup[1], dcup[2] + stagger_f) if pinch else dcup  # the right hand forward, pitched steeper
    pr = pitch_r if pinch else None
    d0 = (5.5, -1.5, -1.5)                                            # palms 11 cm apart, vertical
    d0_r = (5.5, -1.5, dcup_r[2]) if pinch else d0                    # staggered from the plunge on: the turn is a pure roll
    straight = dict(flex=((5.0, 5.0, 2.0),) * 4, spread=(0.0,) * 4, thumb=0.2)
    # in the drift the right hand is pitched 15 (20 there brings its ring tip onto the left's, 0.09 cm) and
    # rises to 20 during the lift (15 at the cup height puts the wrist housings into each other); its
    # ring/pinky a little opener throughout (all-link checks at z 0.085, 0.145, 0.205, 2026-10-28)
    fr_open = CUP_FLEX_R_OPEN if pinch and not tray else None
    cup = dict(pitch=10.0, yaw=-cy, yaw_r=cy, pitch_r=pr, flex_r=fr_open)
    plan = base[:2] + [                                               # settle, via
        about_ball("stage", 1.2, C0 + np.array([0.0, 0.0, 0.12]), 0.0, 0.0, d0, d0_r, **straight),
        about_ball("plunge", 1.5, C0, 0.0, 0.0, d0, d0_r, **straight),
        about_ball("scoop", 2.0, C1, ct, ct, dcup, dcup_r, **dict(cup, pitch_r=None if pr is None else pr - 5.0)),
        about_ball("lift", 2.0, C, ct, ct, dcup, dcup_r, **cup),
        about_ball("cupped", 1.0, C, ct, ct, dcup, dcup_r, **cup),
    ]
    # with the right hand staggered forward the LEFT hand's closing fingers run into the right's
    # (measured at both staggers); the right hand's squeeze clears, so by default only it squeezes
    plan += _cup_squeezes(C, cy, dcup, n_squeeze * (2 if squeeze_sides == "R" else 1), 0.0 if pinch else 0.2,
                          dcup_r=dcup_r, pitch_r=pr, sides=squeeze_sides, flex_r=fr_open, tilt=ct)
    if tail == "book":                                          # the approved book turn and clasp
        return plan + _cup_rest(C, cy, dcup, 0, n_press, press, twist_deg, place_dx, place_dy, rise, False)
    return plan + _hold_tail(C, cy, dcup, n_press, press, twist_deg, place_dx, place_dy, rise, dcup_r=dcup_r,
                             pitch_r=pr, tray=tray, knead=knead, pat=pat, release=release)

def clasp_plan(enter_y=-0.08, slide=0.11, scoop_z=DRIFT_TOP - 0.007, z_form=0.32, palm_gap=0.09,
               bend=35.0, claw_flex=(90.0, 45.0, 25.0), squeeze_flex=(90.0, 100.0, 70.0),
               n_press=3, press=0.006, place_dy=PLACE_DY, place_dx=PLACE_DX, z_drop=0.16,
               wait_x=0.26):
    """The one-hand-scoop clasp gesture (the user's sequence). The LEFT hand
    is a claw -- palm level and facing down, the four fingers hooked
    (`claw_flex`: the tips 7 cm below and 3 cm ahead of the knuckles) --
    that comes down at the drift's near flank (`enter_y` behind the pick
    spot, `scoop_z`: the knuckle line just under the cap's height) and
    SLIDES `slide` forward through the drift, the hooked fingers cutting
    under the snow at mid-height and the palm skimming the surface; then
    it closes into a FIST in the snow (`squeeze_flex`: the tips hook up
    to ~4 cm under the palm, the thumb closes over the index side), so
    the snow between the fingers and the palm is compacted inside a
    cavity that the fingers separate from the drift below, and LIFTS.
    (Compacting with the palm pressed into the cap, or with angled
    fingers, bonded the handful to a compacted column underneath and the
    lift left it there; lifting the loose lump uncompacted on the four
    hooked fingers lost it over the floor's edges -- both measured.)
    Then it FLIPS its
    wrist 180 deg so the palm faces up with the snow on it; relaxes the
    fingers to the clasp's bend. The RIGHT hand, waiting out at `wait_x`,
    comes over palm down, fingers across, to `palm_gap` above the left
    palm and PRESSES down `n_press` times (`press` each, the upper hand
    twisted a little differently each time). Then the pair LOWERS (and
    moves toward the robots, over bare table), both hands straighten
    their fingers and the upper hand turns its fingers forward, the pair
    ROTATES 90 deg about the ball's axis so the palms face left and
    right, PARTS and the ball drops. Tilts: +90 is palm up for the left
    hand, -90 palm down; the right hand's tilt is mirrored (-90 palm
    down). `yaw_r` -90 turns the right hand's fingers across the ball.
    Every phase uses the strict frame."""
    st = (0.1,) * 4
    fx_open = ((5.0, 5.0, 2.0),) * 4                     # fingers straight
    fx_claw = (tuple(claw_flex),) * 4
    fx_squeeze = (tuple(squeeze_flex),) * 4
    fx_clasp = ((bend, 15.0, 5.0),) * 4
    r = palm_gap / 2.0
    common = dict(fingers=0.1, mid_cm=-30.0, curls=st, spread=(0,) * 4, curls_r=st, spread_r=(0,) * 4, strict=True)
    plan = [
        Phase("settle",    1.0, None, None, 0.0, 0.0),
        # the left claw high over the drift's near flank, palm down and level;
        # the right waits high and out to its side, palm facing in
        Phase("approach",  2.0, 0.04, z_form, thumb=0.2, tilt_deg=-90.0, dy=enter_y, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_claw, flex_r=fx_open, x_r=wait_x, **common),
        # down at the flank's edge, then forward through the drift: the hooked
        # fingers cut under the snow, the palm skims the cap
        Phase("descend",   2.0, 0.04, scoop_z, thumb=0.2, tilt_deg=-90.0, dy=enter_y, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_claw, flex_r=fx_open, x_r=wait_x, **common),
        Phase("slide",     2.5, 0.04, scoop_z, thumb=0.2, tilt_deg=-90.0, dy=enter_y + slide, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_claw, flex_r=fx_open, x_r=wait_x, **common),
        # close the fist in the snow: the fingers hook up against the palm,
        # the thumb closes over the index side; then lift the lump
        Phase("grasp",     1.5, 0.04, scoop_z, thumb=0.9, tilt_deg=-90.0, dy=enter_y + slide, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_squeeze, flex_r=fx_open, x_r=wait_x, **common),
        Phase("hold",      0.5, 0.04, scoop_z, thumb=0.9, tilt_deg=-90.0, dy=enter_y + slide, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_squeeze, flex_r=fx_open, x_r=wait_x, **common),
        Phase("lift",      1.5, 0.04, z_form, thumb=0.9, tilt_deg=-90.0, dy=enter_y + slide, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_squeeze, flex_r=fx_open, x_r=wait_x, **common),
        # flip the left wrist: palm down -> palm up, the snow ends on the palm
        Phase("flip",      2.5, 0.04, z_form, thumb=0.9, tilt_deg=90.0, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_squeeze, flex_r=fx_open, x_r=wait_x, **common),
        Phase("relax",     1.0, 0.04, z_form, thumb=0.0, tilt_deg=90.0, thumb_r=0.2, tilt_r=0.0,
              pitch_deg=0.0, flex=fx_clasp, flex_r=fx_open, x_r=wait_x, **common),
        # the right hand comes over: stacked on the midline, palm down, fingers across, palm_gap above
        Phase("over",      2.5, 0.0, z_form, thumb=0.0, tilt_deg=90.0, dz=-r, thumb_r=0.0, tilt_r=-90.0,
              pitch_deg=0.0, flex=fx_clasp, flex_r=fx_clasp, yaw_r=-90.0, **common),
    ]
    plan += clasp_tail(r, z_form, z_drop, n_press, press, place_dy, place_dx, fx_clasp, fx_open, common)
    return plan


def default_plan(gap=0.09, clasp_gap=0.08, curl=0.45, cradle_tilt=30.0, roll_tilt=10.0,
                 squeeze=0.002, n_press=4, lift=0.13, plunge=PLUNGE, stage_gap=0.15,
                 place_dy=PLACE_DY, place_dx=PLACE_DX, release_z=0.10, mid=-4.0,
                 thumb_over=1.0, form_pitch=30.0, closed=False, closed_curl=CLOSED_STRAIGHT,
                 closed_spread=CLOSED_SPREAD):
    """The snowball gesture, after the way hands do it. PLUNGE both hands
    into the dome's cap, palms facing, fingers straight and spread; CLOSE
    them: the fingers curl through the snow until the two hands' fingers
    interlock and the palms are `gap` apart -- a closed room of palms,
    interlocked fingers (front and bottom) and the cradle's V; CLASP with
    one thumb folded over the top; LIFT. FORM the ball between the palms:
    `n_press` presses, each from a different direction -- the wrists roll
    (one palm `roll_tilt` flatter, the other steeper, alternating) and
    the thumbs take turns over the top -- and the palms close `squeeze`
    each time (bounded: the interlocked tips reach the other palm at
    ~6 cm). CARRY toward the robots, LOWER, let go by uncurling slowly
    while the palms part, withdraw. Every phase that changes the fingers
    lasts >= 0.8 s (no sudden motion). x targets are distances of the
    hands' cup reference points (palm plane at the knuckles, CUP_FWD_CM)
    from the midline; z their heights above the table."""
    half, ch, sh = gap / 2.0, clasp_gap / 2.0, stage_gap / 2.0
    z0 = DRIFT_TOP - plunge + 0.053     # the palms' lower edges `plunge` into the cap
    zl = z0 + lift
    b = cradle_tilt
    t, T_OVER = 0.15, thumb_over        # a thumb folded over the top: at curl 0.55
                                        # its tip is 6.8 cm above the knuckle line,
                                        # above the ball; at 0.85, 4 cm; at 1.0,
                                        # 2.6 cm (measured)
    st = 0.1                            # straight fingers
    cl, sl, cr, sr = interlock(curl, closed_curl, spread_straight=tuple(closed_spread)) if closed \
        else interlock(curl, st)
    op = (st, st, st, st)               # all straight
    plan = [
        Phase("settle",   1.0, None, None, 0.0, 0.0),
        Phase("via",      1.5, 0.22, zl + 0.08, st, 0.2, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, -1.0, None, op, sl, op, sr),
        Phase("stage",    1.2, sh, z0 + 0.12, st, 0.2, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, -1.0, None, op, sl, op, sr),
        Phase("plunge",   1.5, sh, z0, st, t, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, -1.0, None, op, sl, op, sr),
        Phase("close",    1.5, half, z0, st, t, b, 0.0, mid, 0.0, 0.0, -1.0, 0.0, -1.0, None, cl, sl, cr, sr),
        Phase("clasp",    1.0, ch, z0, st, t, b, 0.0, mid, 0.0, 0.0, T_OVER, 0.0, -1.0, None, cl, sl, cr, sr),
        Phase("lift",     1.5, ch, zl, st, t, b, 0.0, mid, 0.0, 0.0, T_OVER, 0.0, -1.0, None, cl, sl, cr, sr),
        # `form_pitch` would pitch the hands nose-up so the ball slides back
        # onto the palm plates; the wrist mount saturates ~50 deg below the
        # target and a 60 deg target moved the ball 0 cm (measured), so it
        # stays at 30 and the ball is held at the finger bases
        Phase("tip",      1.0, ch, zl, st, t, b, 0.0, mid, 0.0, 0.0, T_OVER, 0.0, -1.0, None, cl, sl, cr, sr, form_pitch),
    ]
    g = ch
    for k in range(1, n_press + 1):
        a = roll_tilt if k % 2 == 1 else -roll_tilt
        tl, tr = b + a, b - a
        thl, thr = (t, T_OVER) if k % 2 == 1 else (T_OVER, t)
        plan += [
            Phase(f"roll{k}",   0.8, g, zl, st, thl, tl, 0.0, mid, 0.0, 0.0, thr, 0.0, -1.0, tr, cl, sl, cr, sr, form_pitch),
            Phase(f"press{k}",  0.8, g - squeeze / 2.0, zl, st, thl, tl, 0.0, mid, 0.0, 0.0, thr, 0.0, -1.0, tr, cl, sl, cr, sr, form_pitch),
        ]
        g -= squeeze / 2.0
    plan += [
        Phase("settle2",  0.8, g, zl, st, t, b, 0.0, mid, 0.0, 0.0, T_OVER, 0.0, -1.0, None, cl, sl, cr, sr, form_pitch),
        Phase("carry",    2.0, g, zl, st, t, b, 0.0, mid, place_dy, 0.0, T_OVER, place_dx, -1.0, None, cl, sl, cr, sr, form_pitch),
        Phase("lower",    1.5, g, release_z, st, t, b, 0.0, mid, place_dy, 0.0, T_OVER, place_dx, -1.0, None, cl, sl, cr, sr),
        # let go in two steps: the fingers and thumbs straighten over 1.2 s
        # with the palms still closed (the V holds the ball while the
        # pinky slides out from under it), then the palms part over 1.0 s
        # with the cradle kept and the ball drops the last ~2 cm; rise and
        # level the palms only up there
        Phase("uncurl",   1.2, g, release_z, st, 0.1, b, 0.0, mid, place_dy, 0.0, -1.0, place_dx, -1.0, None, op, sl, op, sr),
        Phase("release",  1.0, g + 0.07, release_z, st, 0.1, b, 0.0, 1.0, place_dy, 0.0, -1.0, place_dx, -1.0, None, op, sl, op, sr),
        Phase("withdraw", 1.5, g + 0.10, zl + 0.03, st, 0.1, b, 0.0, 1.0, place_dy, 0.0, -1.0, place_dx, -1.0, None, op, sl, op, sr),
        Phase("end",      1.0, g + 0.14, zl + 0.03, st, 0.1, 0.0, 0.0, 1.0, place_dy, 0.0, -1.0, place_dx),
    ]
    return plan


def interpolate(plan, fps=FPS):
    """Per-frame (phase, x_abs, z, fingers, thumb, tilt); `None` targets
    hold the previous value (the settle phase keeps the home pose)."""
    rows = []
    prev = None
    for ph in plan:
        n = max(1, int(round(ph.dur * fps)))
        lo = ph.fingers if ph.low < 0 else ph.low
        cl = tuple(ph.curls) if ph.curls is not None else (ph.fingers, ph.fingers, lo, lo)
        sl = tuple(ph.spread) if ph.spread is not None else (0.0, 0.0, 0.0, 0.0)
        cr = tuple(ph.curls_r) if ph.curls_r is not None else cl
        sr = tuple(ph.spread_r) if ph.spread_r is not None else sl
        fl = ph.flex if ph.flex is not None else tuple(flex_from_curl(c) for c in cl)
        fr = ph.flex_r if ph.flex_r is not None else (
            ph.flex if ph.flex is not None and ph.curls_r is None else tuple(flex_from_curl(c) for c in cr))
        tgt = np.array([ph.x_abs if ph.x_abs is not None else np.nan,
                        ph.z if ph.z is not None else np.nan,
                        ph.fingers, ph.thumb, ph.tilt_deg, ph.dz, ph.mid_cm, ph.dy,
                        ph.dys, ph.thumb if ph.thumb_r < 0 else ph.thumb_r, ph.dx,
                        ph.low, ph.tilt_deg if ph.tilt_r is None else ph.tilt_r,
                        *cl, *sl, *cr, *sr, ph.pitch_deg,
                        *np.ravel(fl), *np.ravel(fr),
                        ph.yaw_deg, -ph.yaw_deg if ph.yaw_r is None else ph.yaw_r,
                        (ph.x_abs if ph.x_abs is not None else np.nan) if ph.x_r is None else ph.x_r,
                        1.0 if ph.strict else 0.0,
                        ph.pitch_deg if ph.pitch_r is None else ph.pitch_r], dtype=float)
        if prev is None:
            for _ in range(n):
                rows.append((ph.name, tgt.copy()))
            prev = tgt
            continue
        for i in range(n):
            a = (i + 1) / n
            a = a * a * (3.0 - 2.0 * a)
            cur = np.where(np.isnan(tgt), prev, prev + a * (tgt - prev)) \
                if not np.isnan(prev).any() else tgt
            rows.append((ph.name, cur.copy()))
        prev = np.where(np.isnan(tgt), prev, tgt)
    return rows


def row_hand_q(kin: ArmKin, key: str, r) -> np.ndarray:
    """Hand joints for one hand from an interpolated row (columns: 13-20
    left curls + spread, 21-28 right, 29 pitch, 30-41 left flexion,
    42-53 right flexion, 54-55 finger yaw left / right, 56 the right
    hand's |x|, 57 the strict-frame flag)."""
    o = 13 if key == "l" else 21
    fo_ = 30 if key == "l" else 42
    return hand_q(kin, r[2], r[3 if key == "l" else 9], r[11],
                  curls=r[o:o + 4], spread=r[o + 4:o + 8],
                  flex=np.asarray(r[fo_:fo_ + 12]).reshape(4, 3))


# ----------------------------------------------------------------- solving
class SnowPlanner:
    def __init__(self, bench, spacing_cm=0.9, pile_c=PILE_C,
                 table_margin_cm=TABLE_MARGIN_CM, seed=0, verbose=True):
        self.bench = bench
        self.kin = {"l": ArmKin(bench, "left"), "r": ArmKin(bench, "right")}
        self.hb = {k: HandBoundary(bench, self.kin[k], spacing_cm=spacing_cm)
                   for k in ("l", "r")}
        # every link from the forearm out, for the clearance checks: with hand-only
        # meshes the clasp read a 0.005 cm hand gap while the right wrist sat inside
        # the left forearm (link4) and, in the book clasp, the right thumb hung
        # through it -- a sampled-surface distance cannot see two bodies overlapping
        # (measured 2026-10-28), hence `penetration` below
        from hand_boundary import _link_meshes
        self.link_meshes = {k: _link_meshes(bench, self.kin[k], "link3") for k in ("l", "r")}
        self.frame = {k: measure_hand(self.kin[k], self.hb[k]) for k in ("l", "r")}
        self.pile_c = np.asarray(pile_c, dtype=float)
        self.margin = table_margin_cm
        self.seed = seed
        self.verbose = verbose

    def targets(self, key, x_abs, z, tilt_deg, dz=0.0, dy=0.0, dys=0.0, dx=0.0, pitch_deg=30.0,
                yaw_deg=0.0, strict=False):
        """World cup point (cm), palm normal and finger direction for one
        hand. Left hand works at x < 0 facing +x; a vertical stagger `dz`
        raises the left palm and lowers the right one; `dy` / `dx` shift
        both and `dys` staggers them along y (rolling the ball)."""
        s = -1.0 if key == "l" else 1.0
        p = np.array([dx + s * x_abs, self.pile_c[1] + HAND_Y_OFF + dy - s * dys,
                      z - s * dz]) * 100.0
        t = np.radians(tilt_deg)
        n = np.array([-s * np.cos(t), 0.0, np.sin(t)])
        # fingers forward and up: the finger term is soft and the mount
        # saturates ~15-30 deg below the target, so aim high (the hands
        # must run just above the table with the lump between them, not
        # skim the heap with drooping fingers -- measured)
        cp, sp = np.cos(np.radians(pitch_deg)), np.sin(np.radians(pitch_deg))
        cy, sy = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
        f = np.array([cp * sy, cp * cy, sp])   # fingers forward, turned `yaw_deg` about the vertical
        if strict:
            # a proper frame: the normal lies in the plane perpendicular to the
            # fingers, rotated by the tilt from "toward the other hand" to "up"
            side = np.cross(f, [0.0, 0.0, 1.0])
            side = side / np.linalg.norm(side) if np.linalg.norm(side) > 1e-6 else np.array([1.0, 0.0, 0.0])
            up = np.cross(side, f)
            n = -s * np.cos(t) * side + np.sin(t) * up
        return p, n, f

    def terms(self, key, p, n, f, q_prev=None, w_axis=4.0, w_fing=2.0,
              w_post=0.03, mid_cm=MIDLINE_MARGIN_CM, dx_cm=0.0):
        kin, hf = self.kin[key], self.frame[key]
        w = kin.b("hand_wrist")
        T = [Point(w, tuple(hf.cup_point), tuple(p), w=1.0),
             Axis(w, tuple(hf.normal), tuple(n), w=w_axis),
             Axis(w, tuple(hf.fingers), tuple(f), w=w_fing)]
        T += [Above(b, loc, (0.0, 0.0, 1.0), self.margin, w=3.0)
              for b, loc in hf.extremal]
        # the two hands are mirrored about x = 0: keeping every extremal
        # vertex on its own side of the midline keeps the hands apart
        # (leaning palms otherwise bring the thumbs together at the top).
        # A negative margin (cup phases: the hands are staggered in height,
        # their finger bands do not meet) lets the curled fingers reach
        # across; the per-frame mesh gap check (P4) still guards it.
        # (the plane moves with the hands when they carry the ball sideways)
        sx = 1.0 if key == "l" else -1.0
        T += [Above(b, loc, (-sx, 0.0, 0.0), mid_cm - sx * dx_cm, w=3.0)
              for b, loc in hf.extremal]
        if q_prev is not None:
            T.append(Posture(q_prev, w=w_post))
        return T

    def solve_first(self, key, p, n, f, q_hand, n_starts=32):
        kin = self.kin[key]
        q0 = kin.home()
        q0[N_ARM:] = q_hand
        sols = kin.solve_multi(q0, kin.ARM, self.terms(key, p, n, f),
                               n_starts=n_starts, seed=self.seed)
        ok = [s for s in sols if s.pos_err < 0.5 and s.hinge < 0.05]
        best = (ok or sols)[0]
        if self.verbose:
            print(f"[plan] {key} contact basin: {len(ok)}/{len(sols)} starts "
                  f"feasible; best pos {best.pos_err:.2f} cm, palm axis "
                  f"{best.terms.get('axis1:' + str(kin.b('hand_wrist')), 0):.1f} deg, "
                  f"fingers {best.terms.get('axis2:' + str(kin.b('hand_wrist')), 0):.1f} deg, "
                  f"hinge {best.hinge:.2f} cm")
        return best

    def plan(self, plan=None, q_home=None, prefix=None):
        """Returns a dict with per-frame joint vectors for the whole bench
        (`joint_q`, [F, n_dof]), the phase names and per-hand diagnostics.

        `prefix` (an earlier motion.npz, loaded): its joint rows are reused for every leading
        frame whose interpolated targets equal that motion's, and the IK walks on from there
        (the walk is warm-started frame by frame, so the rows are what a full solve gives);
        those frames' pos/axis/fing/hinge diagnostics are 0.0 (they were gated when that motion was
        made), `low` is recomputed from the reused rows, and `n_prefix` says how many there are."""
        rows = interpolate(plan or default_plan())
        F = len(rows)
        nq = len(self.bench.joint_q)
        joint_q = np.zeros((F, nq))
        phases = []
        diag = {k: dict(pos=[], axis=[], fing=[], hinge=[], low=[]) for k in ("l", "r")}
        q_cur = {}
        for k in ("l", "r"):
            kin = self.kin[k]
            q = kin.home()
            if q_home is not None:
                q[:N_ARM] = q_home[k]
            q_cur[k] = q
        # the first frame with a target defines the contact basin: solve it
        # by multi-start, then walk the frames warm-started
        first = next(i for i, (_, r) in enumerate(rows) if not np.isnan(r[0]))
        n_prefix = 0
        if prefix is not None:
            pr, pq = prefix["rows"], prefix["joint_q"]
            while (n_prefix < min(len(pr), F) and pr[n_prefix].shape == rows[n_prefix][1].shape
                   and np.array_equal(np.nan_to_num(pr[n_prefix], nan=-1e9), np.nan_to_num(rows[n_prefix][1], nan=-1e9))):
                n_prefix += 1
            if n_prefix <= first:
                n_prefix = 0
            for i in range(n_prefix):
                phases.append(rows[i][0])
                for k in ("l", "r"):
                    kin = self.kin[k]
                    if i < first:
                        # the settle frames hold the home pose given now, not the prefix motion's
                        q = q_cur[k].copy()
                        q[N_ARM:] = row_hand_q(kin, k, rows[i][1])
                    else:
                        q = pq[i, kin.q0:kin.q0 + kin.n_q].copy()
                    q_cur[k] = q
                    joint_q[i, kin.q0:kin.q0 + kin.n_q] = q
                    if not np.isnan(rows[i][1][0]):
                        for key in ("pos", "axis", "fing", "hinge"):
                            diag[k][key].append(0.0)
                    diag[k]["low"].append(self.hb[k].lowest_point(kin.fk(q_cur[k])))
            if self.verbose and n_prefix:
                print(f"[plan] {n_prefix} leading frames (through '{rows[n_prefix - 1][0]}') reused from the earlier motion")
        basin = {}
        for k in ("l", "r"):
            _, r = rows[first]
            if n_prefix:
                break
            p, n, f = self.targets(k, r[0] if k == "l" else r[56], r[1], r[4] if k == "l" else r[12],
                                   r[5], r[7], r[8], r[10], r[29] if k == "l" else r[58], r[54 if k == "l" else 55], r[57] > 0.5)
            basin[k] = self.solve_first(k, p, n, f, row_hand_q(self.kin[k], k, r)).q
        for i, (name, r) in enumerate(rows):
            if i < n_prefix:
                continue
            phases.append(name)
            for k in ("l", "r"):
                kin = self.kin[k]
                qh = row_hand_q(kin, k, r)
                if np.isnan(r[0]):
                    q = q_cur[k].copy()
                    q[N_ARM:] = qh
                else:
                    p, n, f = self.targets(k, r[0] if k == "l" else r[56], r[1], r[4] if k == "l" else r[12],
                                           r[5], r[7], r[8], r[10], r[29] if k == "l" else r[58], r[54 if k == "l" else 55], r[57] > 0.5)
                    q_init = q_cur[k].copy()
                    q_init[N_ARM:] = qh
                    if i == first:
                        q_init[:N_ARM] = basin[k][:N_ARM]
                    sol = kin.solve(q_init, kin.ARM,
                                    self.terms(k, p, n, f, q_prev=q_init,
                                               mid_cm=r[6], dx_cm=r[10] * 100.0),
                                    max_nfev=60)
                    q = sol.q
                    w = kin.b("hand_wrist")
                    diag[k]["pos"].append(sol.pos_err)
                    diag[k]["axis"].append(sol.terms.get(f"axis1:{w}", 0.0))
                    diag[k]["fing"].append(sol.terms.get(f"axis2:{w}", 0.0))
                    diag[k]["hinge"].append(sol.hinge)
                q_cur[k] = q
                joint_q[i, kin.q0:kin.q0 + kin.n_q] = q
                diag[k]["low"].append(self.hb[k].lowest_point(kin.fk(q)))
        return dict(joint_q=joint_q, phase=np.array(phases), fps=FPS,
                    rows=np.array([r for _, r in rows]), diag=diag, n_prefix=n_prefix)

    # ------------------------------------------------------------- checks
    def _link_points(self, key, joint_q_row, stride=4):
        """{link index: world vertices (cm)} of every link from link3 out."""
        kin = self.kin[key]
        fk = kin.fk(joint_q_row[kin.q0:kin.q0 + kin.n_q])
        return {b: np.asarray(m.vertices)[::stride] @ fk.R[b].T + fk.p[b]
                for b, m in self.link_meshes[key].items()}

    def hand_gap(self, joint_q_row):
        """Closest sampled-surface distance between the two arms (cm), forearms
        included. Zero means touching OR overlapping: see `penetration`."""
        from scipy.spatial import cKDTree
        a = np.vstack(list(self._link_points("l", joint_q_row).values()))
        b = np.vstack(list(self._link_points("r", joint_q_row).values()))
        return float(cKDTree(a).query(b)[0].min())

    def closest_links(self, joint_q_row):
        """Which two links (left, right) come closest, and how close (cm)."""
        from scipy.spatial import cKDTree
        pts = {k: [(self.kin[k].names[b], v) for b, v in self._link_points(k, joint_q_row, stride=3).items()]
               for k in ("l", "r")}
        best = (np.inf, "", "")
        for nl, vl in pts["l"]:
            tree = cKDTree(vl)
            for nr, vr in pts["r"]:
                d = tree.query(vr)[0].min()
                if d < best[0]:
                    best = (d, nl, nr)
        return f"left {best[1]} / right {best[2]}, {best[0]:.2f} cm"

    def penetration(self, joint_q_row, stride=2):
        """Sampled vertices of one arm's links lying INSIDE the other arm's
        (watertight) link meshes, forearms included: (count, left link, right
        link) for the worst pair, 0 when the arms only touch."""
        import trimesh
        W = {k: self._link_points(k, joint_q_row, stride=1) for k in ("l", "r")}
        worst = (0, "", "")
        for bl, Vl in W["l"].items():
            lo_l, hi_l = Vl.min(0), Vl.max(0)
            for br, Vr in W["r"].items():
                lo_r, hi_r = Vr.min(0), Vr.max(0)
                if (hi_l < lo_r).any() or (hi_r < lo_l).any():
                    continue
                ml, mr = self.link_meshes["l"][bl], self.link_meshes["r"][br]
                n = 0
                if ml.is_watertight:
                    n = max(n, int(trimesh.Trimesh(Vl, ml.faces, process=False).contains(Vr[::stride]).sum()))
                if mr.is_watertight:
                    n = max(n, int(trimesh.Trimesh(Vr, mr.faces, process=False).contains(Vl[::stride]).sum()))
                if n > worst[0]:
                    worst = (n, self.kin["l"].names[bl], self.kin["r"].names[br])
        return worst

    def draw_poses(self, jq, phase, path, gap=BALL_GAP, frames=None):
        """Both hands' mesh points in three views at a few frames."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from scipy.spatial import cKDTree
        if frames is None:
            frames = [int(np.flatnonzero(phase == n)[-1])
                      for n in ("plunge", "scoop", "lift", "cupped", "clasped", "press1", "lower")
                      if (phase == n).any()]
        fig, axes = plt.subplots(len(frames), 3, figsize=(16, 5 * len(frames)), dpi=100)
        axes = np.atleast_2d(axes)
        for row, fr in enumerate(frames):
            pts = {k: self.hb[k].mesh_points(self.kin[k].fk(
                jq[fr, self.kin[k].q0:self.kin[k].q0 + self.kin[k].n_q]), stride=2)
                for k in ("l", "r")}
            d = cKDTree(pts["r"]).query(pts["l"])[0].min()
            for ax, (i, j), lab in zip(axes[row], ((0, 1), (0, 2), (1, 2)), ("xy", "xz", "yz")):
                for k, col in (("l", "#1f77b4"), ("r", "#d62728")):
                    ax.scatter(pts[k][:, i], pts[k][:, j], s=0.5, c=col, lw=0)
                if j == 2:
                    ax.axhline(0, color="#555")
                # the drift parts' nominal outlines (rig cm) for scale
                from matplotlib.patches import Ellipse
                for prt in DRIFT_PARTS:
                    cx, cy = prt["center"][0] * 100, prt["center"][1] * 100
                    a, b = prt["axes"][0] * 100, prt["axes"][1] * 100
                    top = (prt["peak"] + prt.get("base", 0.0)) * 100
                    if (i, j) == (0, 2):
                        ax.plot([cx - a, cx, cx + a], [0, top, 0], "k--", lw=0.8)
                    elif (i, j) == (1, 2):
                        ax.plot([cy - b, cy, cy + b], [0, top, 0], "k--", lw=0.8)
                    else:
                        ax.add_patch(Ellipse((cx, cy), 2 * a, 2 * b, angle=prt.get("angle_deg", 0.0),
                                             fill=False, ls="--", lw=0.8))
                ax.set_aspect("equal")
                ax.set_title(f"frame {fr} {phase[fr]} {lab}  (mesh gap {d:.2f} cm)")
        fig.tight_layout()
        fig.savefig(path)
        plt.close(fig)

    def spheres(self, key, joint_q_row):
        """Boundary sphere centers (cm) and radii (cm) of one hand."""
        kin = self.kin[key]
        fk = kin.fk(joint_q_row[kin.q0:kin.q0 + kin.n_q])
        return self.hb[key].world(fk), self.hb[key].radius_cm


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="outputs/snowball/motion.npz")
    ap.add_argument("--prefix-motion", default=None, metavar="NPZ",
                    help="an earlier motion.npz: its joint rows are reused for the leading frames whose "
                         "targets are the same (a tail-only change replans only the tail; the reused "
                         "frames' gates were judged when that motion was made)")
    ap.add_argument("--pose-png", default=None,
                    help="also draw both hands at the lift and the hold (mesh "
                         "points, three views) into this PNG")
    ap.add_argument("--spacing", type=float, default=0.9)
    ap.add_argument("--gap", type=float, default=0.09,
                    help="palm-plane gap when the fingers have closed (m)")
    ap.add_argument("--clasp-gap", type=float, default=0.08,
                    help="palm-plane gap of the clasp and the first press (m)")
    ap.add_argument("--curl", type=float, default=0.45,
                    help="curl of the interlocking fingers")
    ap.add_argument("--cradle-tilt", type=float, default=30.0,
                    help="palm tilt of the clasp, deg (palms facing up-inward)")
    ap.add_argument("--roll-tilt", type=float, default=10.0,
                    help="wrist roll at each press: one palm flatter, the other steeper (deg)")
    ap.add_argument("--squeeze", type=float, default=0.002,
                    help="each press closes the palms this much (m)")
    ap.add_argument("--n-press", type=int, default=4)
    ap.add_argument("--plunge", type=float, default=PLUNGE,
                    help="how deep the palms' lower edges go into the dome's cap (m)")
    ap.add_argument("--stage-gap", type=float, default=0.15,
                    help="palm-plane gap of the open hands as they plunge (m)")
    ap.add_argument("--place-dx", type=float, default=PLACE_DX,
                    help="the ball is released this far sideways (+x) from the pick (m)")
    ap.add_argument("--place-dy", type=float, default=PLACE_DY,
                    help="... and this far forward (+y; negative: toward the robots) (m)")
    ap.add_argument("--release-z", type=float, default=0.10,
                    help="cup-point height when the hands let go over the table (m)")
    ap.add_argument("--thumb-over", type=float, default=1.0,
                    help="curl of the thumb folded over the ball's top")
    ap.add_argument("--form-pitch", type=float, default=30.0,
                    help="finger-direction target above level while forming (deg)")
    ap.add_argument("--closed", action="store_true",
                    help="close the four non-gripping fingers too (curl %.2f with the measured spreads) "
                         "so no finger sticks out of the hold" % CLOSED_STRAIGHT)
    ap.add_argument("--closed-curl", type=float, nargs="+", default=[0.35],
                    help="--closed: curl of the non-gripping fingers (one value, or four: left middle, "
                         "left pinky, right index, right ring)")
    ap.add_argument("--closed-spread", type=float, nargs=4, default=(0.0, 0.35, -0.175, 0.0),
                    help="--closed: their MCP spreads (rad): left middle, left pinky, right index, right ring")
    ap.add_argument("--no-fold", action="store_true",
                    help="cup gesture: the first, approved cup plan (lift 13 cm, no left-hand fold; the lump drops at the clasp at 96^3)")
    ap.add_argument("--scoop-z", type=float, default=0.085,
                    help="hold gesture: the cup's ball centre in the drift (m). The V's seam sits "
                         "~5.1 cm below it and the hands' lowest point ~7 cm below it: at 0.085 the "
                         "seam is 3.4 cm up and the scoop squeezes the mound DOWN under the seam "
                         "(cross-sections, v10: the V above the seam stays empty); 0.070 puts the "
                         "seam at ~1.9 cm with the hands just off the table")
    ap.add_argument("--pinch-dn", type=float, default=3.2,
                    help="hold gesture: the ball's distance from each palm in the cup (cm). At the "
                         "0.070 scoop the forearms graze at 3.2 (1 vertex); 3.4 with the right hand "
                         "2.5 cm forward clears by 0.46 cm (static search)")
    ap.add_argument("--stagger-f", type=float, default=2.0,
                    help="hold gesture: the right hand's forward offset along its fingers (cm)")
    ap.add_argument("--tray", action="store_true",
                    help="hold gesture: the shallow tray cup (plates 20 deg from flat, the ball 3.5 cm "
                         "toward each pinky edge) and its tip-to-L hand-over instead of the 90 deg V")
    ap.add_argument("--knead", action="store_true",
                    help="(experimental, not used by the reference run) hold gesture: after the cover, "
                         "knead the lump round between the palms (the left "
                         "hand turns under it, the right palm orbits over it at --knead-gaps) instead of "
                         "the three flat presses; see _knead_tail")
    ap.add_argument("--knead-gaps", type=float, nargs="+", default=[6.0, 6.0, 5.8, 5.8],
                    help="palm gap (cm) of each orbit of the knead")
    ap.add_argument("--knead-r", type=float, default=2.5, help="the orbit's radius (cm)")
    ap.add_argument("--knead-s", type=float, default=2.0, help="seconds per orbit")
    ap.add_argument("--knead-gather", choices=("turn", "drag"), default="drag",
                    help="how the slab gets onto the left palm before the orbits (see _knead_tail)")
    ap.add_argument("--pat", action="store_true",
                    help="hold gesture: after the release, clamp the lump round on the snow along x and across the "
                         "wrist axis (y), cap its top and optionally twist it, in --pat-order (see _pat_phases)")
    ap.add_argument("--pat-dn", type=float, default=3.75, help="half the clamp's palm spacing (cm)")
    ap.add_argument("--pat-order", nargs="+", default=["y", "x", "c", "y", "x", "c"], choices=("x", "y", "c", "t"),
                    help="the clamps in order: x (palms facing +-x), y (left palm at +y, right finger band at -y), "
                         "c (the cap: right palm over the top), t (the twist: a quarter turn on the bed)")
    ap.add_argument("--pat-twist-dn", type=float, default=4.0, help="the twist's half palm spacing (cm)")
    ap.add_argument("--pat-twist-tilt", type=float, default=0.0, help="the twist palms' tilt from vertical (deg)")
    ap.add_argument("--pat-cap", type=float, nargs=2, default=[2.5, 1.5],
                    help="the cap's palm height above the lump centre (cm), first and second caps (--pat-cap3 the rest)")
    ap.add_argument("--pat-dn2", type=float, default=3.0, help="half the clamp spacing the second time an axis is clamped (cm)")
    ap.add_argument("--pat-dn3", type=float, default=2.75, help="... and the third time (cm)")
    ap.add_argument("--pat-place", type=float, nargs=2, default=None, metavar=("DX", "DY"),
                    help="after the last x clamp, lift the ball and set it down this far away (m), e.g. 0 -0.10 "
                         "(at -0.14 the two upper arms met at the set-down)")
    ap.add_argument("--pat-set-z", type=float, default=0.06, help="the ball centre height at the set-down (m)")
    ap.add_argument("--pat-xdn", type=float, nargs="+", default=None, help="x clamp half spacings per round (cm), overriding --pat-dn*")
    ap.add_argument("--pat-ydn", type=float, nargs="+", default=None, help="y clamp half spacings per round (cm), overriding --pat-dn*")
    ap.add_argument("--pat-cap3", type=float, default=-0.3, help="the third and later caps' palm height above the lump centre (cm)")
    ap.add_argument("--pat-z", type=float, default=0.065, help="the lump centre height for the clamps (m)")
    ap.add_argument("--pat-ypitch", type=float, default=-80.0, help="the right hand's finger pitch in the y clamp (deg, down)")
    ap.add_argument("--release", choices=("open", "slide"), default="open",
                    help="hold gesture: open (the covering hand lifts, the plate tips and slides out) or slide "
                         "(the covering palm holds the lump down while the plate slides out: the lump lies flat)")
    ap.add_argument("--gesture", choices=("interlock", "clasp", "transfer", "scoop", "roll", "cup", "hold"),
                    default="roll",
                    help="interlock: both hands plunge and interlock; clasp: the left hand scoops "
                         "palm down, flips palm up, the right hand presses from above; transfer: "
                         "the interlock pick and presses, then handed to the clasp; scoop: the left "
                         "hand shovels palm up, the right presses down, the pair turns and parts; "
                         "cup: the interlock pick reshaped into two cupped hands; hold: the palms "
                         "go into the drift facing, turn up into a cup under the snow and lift it "
                         "on the palms, then the cup sequence")
    args = ap.parse_args()

    from robot_scene import YamSharpaBench
    bench = YamSharpaBench(device="cpu", with_table=False)
    planner = SnowPlanner(bench, spacing_cm=args.spacing)
    for k in ("l", "r"):
        hf = planner.frame[k]
        print(f"[plan] {k} palm point (wrist cm) {np.round(hf.palm_point, 2)}, "
              f"normal {np.round(hf.normal, 2)}, fingers {np.round(hf.fingers, 2)}")
    repo = os.path.dirname(os.path.abspath(__file__))
    qcal = np.load(os.path.join(repo, "calib", "home_joint_q.npz"))
    plan = clasp_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "clasp" else \
        transfer_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "transfer" else \
        shovel_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "scoop" else \
        cup_plan(place_dx=args.place_dx, place_dy=args.place_dy, fold=not args.no_fold) if args.gesture == "cup" else \
        hold_plan(place_dx=args.place_dx, place_dy=args.place_dy, tray=args.tray, scoop_z=args.scoop_z,
                  pinch_dn=args.pinch_dn, stagger_f=args.stagger_f,
                  pitch_r=10.0 if args.tray else 20.0,
                  knead=dict(gaps=tuple(args.knead_gaps), orbit_r=args.knead_r, orbit_s=args.knead_s,
                             gather=args.knead_gather) if args.knead else None,
                  pat=dict(clamp_dn=args.pat_dn, order=tuple(args.pat_order), cap_dn=args.pat_cap[0],
                           cap_dn2=args.pat_cap[1], z=args.pat_z, y_pitch_r=args.pat_ypitch, twist_dn=args.pat_twist_dn,
                           twist_tilt=args.pat_twist_tilt, clamp_dn2=args.pat_dn2, clamp_dn3=args.pat_dn3,
                           cap_dn3=args.pat_cap3, x_dn=tuple(args.pat_xdn) if args.pat_xdn else None,
                           y_dn=tuple(args.pat_ydn) if args.pat_ydn else None,
                           lift_place=tuple(args.pat_place) if args.pat_place else None, set_z=args.pat_set_z)
                  if args.pat else None,
                  release=args.release) if args.gesture == "hold" else \
        rollclasp_plan(place_dx=args.place_dx, place_dy=args.place_dy, closed=args.closed,
                       closed_curl=args.closed_curl[0] if len(args.closed_curl) == 1 else tuple(args.closed_curl),
                       closed_spread=args.closed_spread) if args.gesture == "roll" else \
        default_plan(gap=args.gap, clasp_gap=args.clasp_gap, curl=args.curl,
                        cradle_tilt=args.cradle_tilt, roll_tilt=args.roll_tilt,
                        squeeze=args.squeeze, n_press=args.n_press, plunge=args.plunge,
                        stage_gap=args.stage_gap, place_dx=args.place_dx,
                        place_dy=args.place_dy, release_z=args.release_z,
                        thumb_over=args.thumb_over, form_pitch=args.form_pitch)
    prefix = np.load(args.prefix_motion, allow_pickle=True) if args.prefix_motion else None
    if prefix is not None and "rows" not in prefix.files:
        raise SystemExit(f"--prefix-motion {args.prefix_motion} carries no planner rows (an older run-written "
                         "motion.npz?): replan it with snow_plan.py first")
    res = planner.plan(plan, q_home={"l": qcal["left_q"], "r": qcal["right_q"]}, prefix=prefix)

    jq = res["joint_q"]
    # the reused frames were gated when their motion was made: the gap and overlap checks
    # (the slow ones) start a little before the first new frame
    i0 = max(0, res["n_prefix"] - 6)
    gaps = np.full(len(jq), np.inf)
    gaps[i0:] = [planner.hand_gap(jq[i]) for i in range(i0, len(jq))]
    # overlap (P5) every 3rd frame: a sampled-surface gap reads 0.1-0.2 cm while a
    # wrist sits inside a forearm, so the distance alone cannot gate it
    pens = [(i, planner.penetration(jq[i])) for i in range(i0, len(jq), 3)]
    i_pen, worst = max(pens, key=lambda t: t[1][0])
    print(f"[plan] worst overlap at frame {i_pen} ({res['phase'][i_pen]}): {worst[0]} sampled vertices inside"
          + (f", left {worst[1]} / right {worst[2]}" if worst[0] else ""))
    i_min = int(np.argmin(gaps))
    print(f"[plan] closest approach at frame {i_min} ({res['phase'][i_min]}): "
          + planner.closest_links(jq[i_min]))
    low = np.minimum(np.array(res["diag"]["l"]["low"]), np.array(res["diag"]["r"]["low"]))
    # per-phase table (targets exist from the first non-settle frame on)
    ph = res["phase"]
    first = int(np.argmax(~np.isnan(res["rows"][:, 0])))
    print("\nphase      frames   tilt  pos_l  pos_r  axis_l axis_r fing_l fing_r  low    gap")
    for name in dict.fromkeys(ph):
        idx = np.flatnonzero(ph == name)
        j = idx - first
        j = j[j >= 0]
        def mx(k, key):
            return max(res["diag"][k][key][i] for i in j) if len(j) else 0.0
        print(f"{name:9s} {idx[0]:4d}-{idx[-1]:4d} {res['rows'][idx[-1], 4]:5.0f}  "
              f"{mx('l', 'pos'):5.2f}  {mx('r', 'pos'):5.2f}  "
              f"{mx('l', 'axis'):5.1f}  {mx('r', 'axis'):5.1f}  {mx('l', 'fing'):5.1f}  "
              f"{mx('r', 'fing'):5.1f}  {low[idx].min():+5.2f} {gaps[idx].min():5.2f}")
    print("\n=== snowball plan: kinematic checks " + "=" * 24)
    checks = []
    for k in ("l", "r"):
        d = res["diag"][k]
        checks += [
            (f"P1{k} palm position error < 0.5 cm", float(np.max(d["pos"])), "< 0.5 cm",
             np.max(d["pos"]) < 0.5),
            (f"P2{k} palm normal error < 15 deg", float(np.max(d["axis"])), "< 15 deg",
             np.max(d["axis"]) < 15.0),
        ]
    checks += [
        ("P3 lowest hand vertex above table", float(low.min()), ">= 0 cm", low.min() >= 0.0),
        ("P4 arm-arm mesh gap > 0", float(gaps.min()), "> 0 cm", gaps.min() > 0.0),
        ("P5 arms never overlap (vertices inside)", float(worst[0]), "== 0", worst[0] == 0),
    ]
    ok = True
    for name, val, gate, passed in checks:
        ok &= bool(passed)
        print(f"  {'PASS' if passed else 'FAIL'}  {name:40s} {val:+.3f}  ({gate})")
    print("=" * 62)
    print("plan:", "PASS" if ok else "FAIL")
    for k in ("l", "r"):
        d = res["diag"][k]
        print(f"  {k}: finger-direction error max {np.max(d['fing']):.1f} deg, "
              f"table hinge max {np.max(d['hinge']):.2f} cm")

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    if args.pose_png:
        planner.draw_poses(jq, res["phase"], args.pose_png, gap=args.gap)
    np.savez(args.out, joint_q=jq, fps=res["fps"], phase=res["phase"],
             rows=res["rows"], scene=np.array(dict(
                 pile_c=PILE_C.tolist(), drift_parts=DRIFT_PARTS,
                 drift_noise=DRIFT_NOISE, place_dx=args.place_dx,
                 place_dy=args.place_dy, gap=args.gap, clasp_gap=args.clasp_gap,
                 curl=args.curl, cradle_tilt=args.cradle_tilt,
                 roll_tilt=args.roll_tilt, squeeze=args.squeeze,
                 n_press=args.n_press, plunge=args.plunge,
                 stage_gap=args.stage_gap, release_z=args.release_z,
                 gesture=args.gesture, args=vars(args)), dtype=object))
    print(f"wrote {args.out}: {len(jq)} frames")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
