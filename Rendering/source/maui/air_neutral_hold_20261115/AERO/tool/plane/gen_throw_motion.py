#!/usr/bin/env python
"""The IK throw of the teaser (S4 §2): the right YAM arm with the Sharpa hand pinches the paper plane's keel
between the thumb and the index fingertips, carries it from home to the hold pose on the dryer's jet axis,
holds it while the air ramps up, thrusts it 25 cm along +x over 0.25 s (minimum jerk, 1.5 m/s at the release, a
peak acceleration of 12.6 m/s^2, 5 deg nose-up), releases it at t_r = 0.95 s, follows through with the released
plane for 0.05 s while the thumb and index open by 3 cm, and retracts 20 cm back and down (S4 §2 and the plan's
Global Constraints, amended 2026-10-06; Task 4 fix round 3: the thrust was 15 cm over 0.15 s, whose 21 m/s^2 peak bent
the keel crease just ahead of the held strip 12-18 deg at any bending stiffness; the reach and the hold moved 0.1 s
earlier so that t_r stays 0.95 s).

    uv sync --project tool/plane --group robot
    uv run --project tool/plane python tool/plane/gen_throw_motion.py            # -> asset/aero/throw_motion.npz
                                                                               #    asset/aero/throw_motion_report.json
    uv run --project tool/plane python tool/plane/gen_throw_motion.py --throw glide    # S5 Task 3 -> throw_motion_glide.npz
                                                                               #    throw_motion_glide_report.json
    uv run --project tool/plane python tool/plane/gen_throw_motion.py --throw glide2   # S5 Task 4b -> throw_motion_glide2.npz
                                                                               #    throw_motion_glide2_report.json
    uv run --project tool/plane python tool/plane/gen_throw_motion.py --throw glide3   # S5 Task 4c -> throw_motion_glide3.npz
                                                                               #    throw_motion_glide3_report.json
    uv run --project tool/plane python tool/plane/gen_throw_motion.py --throw cross_h103   # S8 Task 7a -> throw_motion_cross_h103.npz
                                                                               #    throw_motion_cross_h103_report.json (and h100, h106, h109)
    uv run --project tool/plane python tool/plane/gen_throw_motion.py --throw rig_h093     # S8 Task 8a -> throw_motion_rig_h093.npz
                                                                               #    throw_motion_rig_h093_report.json (and h097, h100)

S5 Task 3 (doc/aero-s5-glide-plan.md Ruling 2): the same machinery makes the glide throw that releases the clip plane at
2.8 m/s: a 0.5 m thrust of 0.35 s (the same quintic, peak acceleration 12.0 m/s^2), 5 deg nose-up, the pinch frame
rising 10 cm over the thrust from the jet's axis (where the plane is held, as in S4) to 10 cm above it, the hold at
x = 0.85 m (the right hand and arm 0.1 m from the dryer), the arm's base at (1.25, 0.62, 0.4) on the table, S4's grip
reused (`reuse_grip`: only the arm is solved again, so the fingertips' clearances are S4's). A throw is a `Throw` (S4's
numbers are the module's constants above; GLIDE's, with the reasons, the comment above it); every function takes one,
S4 by default, and S4's motion and report are what they were, bit for bit. A throw that is not S4's records itself in
the motion (`throw_json`) and in the report (`throw`); the bake reads it from there.

S5 Task 4b (`--throw glide2`): the glide round's second staged run releases the plane ALONG ITS NOSE from 25 cm above the jet's axis
(the launch E4 glided from there; the first staged run's horizontal release at 5 deg of pitch dived). The throw is the glide throw's
whole motion 0.15 m higher (hold (0.85, 1.0, 1.15), release (1.35, 1.0, 1.25)) with the release velocity 2.8 m/s tilted up with the
plane's pitch, (2.7893, 0, 0.2440) m/s: the Schedule's z is then the quintic from rest to (the rise, the vertical end speed, zero
acceleration) (`Throw.end_elevation_deg`), and the arm's base, at (1.25, 0.62, 0.55), stands on a block 0.15 m high on the table
(`Throw.block_h`: the right arm falls short of that stroke from the table's height; the bake draws and collides the block). The
generator refuses a release whose velocity is more than RELEASE_CHORD_TOL_DEG = 2 deg off the plane's chord.

S5 Task 4c (`--throw glide3`): the glide round's third staged run is the glide2 throw 0.5 m to the side, on the +y side of the jet's axis
(the second staged run met the plume's top edge and dived): hold (0.85, 1.5, 1.15), release (1.35, 1.5, 1.25) with the glide2 throw's
velocity along the nose, (2.7893, 0, 0.2440) m/s, and the arm's base at (1.25, 1.12, 0.55) on the same block. The grip is reused and the
arm's targets are the glide2 throw's translated by 0.5 m in y, in front of the same base shifted by the same 0.5 m, so the IK, the joint
trajectory and the thrust's acceleration are the glide2 throw's; what is new is where the arm stands in the stage (the left arm and the dryer:
the bake measures the clearances) and the air the plane flies in, 0.5 m beside the jet.

S8 Task 7a (`--throw cross_h100` .. `cross_h109`; doc/aero-s8-jet-cross.md sec. 5, ruling R17): the staged scene at the four holds of
the crossing scan. A throw gains a HEADING, `Throw.heading_deg` (default 0: every committed throw, motion and report bit for bit): the
Schedule turns the thrust, the follow-through and the retract by R_z(psi) about the vertical through the hold point, p = H + R_z [x, 0, z],
R = R_z R_y(-theta), v and omega likewise; the reach and the hold keep their places (the home is straight below the hold) and carry the
plane at the heading from t = 0, as the hand-free crossing scenes do (gen_teaser_scene.cross_strip_keys rotates the unturned keys about
H's vertical). The four throws are the glide3 throw's record with the hold H = (1.00, 0.65, z_H), the heading 20 deg, the base
H + R_z(20 deg) (glide3.base - glide3.hold_p) in x and y, (1.506, 0.430), and z_H - 0.60 in z, the yaw 110 (glide3's 90 turned with the
throw), the block z_H - 1.00, the grip reused, the keep-out 0.10 m: the arm's problem is the glide3 throw's moved rigidly (translated and
turned), so the joints are glide3's; the tool solves anyway and its report says what it found.

The robot model is the hand demo's (tool/robot, asset/aero/robot; see tool/robot/README.md): `yam_kin.ArmKin`
over the Newton bench of `robot_scene.py`, evaluated on the CPU.

The pinch. Each fingertip is the union of its distal link and its elastomer pad. Its contact point is the
fingertip's closest point to its keel layer (the support point of the two meshes along the layer's normal);
the two contact points are the IK's `Point` targets, on either side of the keel's lower band at the strip's
centre x, PINCH_Z above the keel's bottom edge, CLEAR from the layers' mid-surfaces (so CLEAR - thickness/2
from the paper faces; the support point minimizes the distance to the layer's plane over the meshes' vertices, so
no point of the fingertip, convex or not, is closer to that plane than its contact point). The thumb is
on the robot's side of the keel, the index beyond it, both rising from under the keel. The pads facing the
layers, the hand under the keel with its palm up, the middle, ring and pinky curled below the keel, the arm
JET_KEEP_OUT from the jet's axis and the elbow above the shoulder-wrist line are soft or one-sided (`Axis`,
`Above`) terms; `Posture` regularizes. (This hand's pad-to-pad pinch needs the thumb at the end of its
opposition, so the pads are a preference, not a constraint: the clearance comes from the contact points.) The
grip is designed once, in the hold pose (multi-start, then outer iterations that re-evaluate the contact points
and the one-sided terms), and is rigid while the plane is held: every frame places the wrist at the pinch frame
times the grip, by the 6 arm joints alone, tracked outward from the hold so the arm stays on one branch. The
pinch frame is the midpoint of the two contact points, x along the keel (toward the nose), z up; the plane rides
it rigidly until t_r. After t_r (amended 2026-10-06, ruling R14: fingers opening over 0.15 s while the hand
decelerated caught the plane 15-45 ms after the release, Task 4) the hand follows through for FOLLOW_TIME = 0.05 s
on the released plane's own path (its release velocity under gravity: the hand is under the keel, palm up, so a
hand moving on at the release velocity alone would have the plane fall onto its curled fingers within 0.04 s)
while the thumb and index open by OPEN_M in joint space (minimum jerk over OPEN_TIME = 0.05 s); then it retracts:
x by the quintic from the follow-through's end state (the release speed) to rest RETRACT[0] back at T_END (1.0-1.4
s), z by the quintic from that state (falling with the plane) to rest RETRACT[2] lower in DROP_TIME (0.15 s: faster
than the freely falling plane, which never reaches the hand; reported).

Frames and units: the rig's (metres, seconds, Z up; the air's floor at z = 0.0625). The IK works in the
bench's centimetres; the arm's base is placed in the rig by --base (x y z, m; default (1.0, 0.55, 0.4): beside
the jet, on a pedestal; 0.9 m in x until Task 4 fix round 3) and --yaw (the direction the base's forward axis points, deg from +x; default 90, toward
the jet's axis). Output arrays are in the rig's frame, metres. The generator exits 1 if a requirement of S4 §2
fails (the report's `problems`) and then writes nothing to the default paths, so a failing run never replaces the
committed motion; the paths given explicitly by --out / --report are written either way (exploration).

Output `throw_motion.npz` (F = 71 frames at 50 Hz, t = f / 50 s; L = 43 links):
  t [F], fps, t_release, phase_names / phase_start_s / phase_end_s (the Global Constraints' phases),
  phase_first_frame / phase_last_frame (the frames whose time lies in [start, end), the last phase inclusive;
  -1 for the instantaneous release), attached [F] (t <= t_release)
  joint_names [28], joint_q [F, 28] (rad; 6 arm + 22 hand, the URDF's order), joint_lower / joint_upper [28]
  link_names [L] (the URDF's link names), link_R [F, L, 3, 3], link_p [F, L, 3]: world <- link
  pinch_R [F, 3, 3], pinch_p [F, 3]: the pinch frame (world <- pinch); while attached it carries the plane:
      x_world = pinch_R (x_plane - pinch_in_plane_m) + pinch_p for the plane's rest coordinates x_plane;
      after t_r it is the hand's (the frame the opening fingertips retract with)
  plane_R [F, 3, 3], plane_p [F, 3]: the same rigid motion as world <- plane rest frame (valid while attached)
  release_R, release_p, release_v, release_omega: the pinch frame's state at t_release exactly (t_r is not
      a multiple of 1/50 s: frames 47 and 48 straddle it)
  pinch_in_plane_m [3], contact_local_m [2, 3] (thumb, index: the contact points in their distal link frames),
  contact_link [2], contact_p [F, 2, 3] (the contact points, world), contact_target_p [F, 2, 3] (their IK
      targets; NaN after t_r, when the fingertips open)
  base_p [3], base_yaw_deg, base_T [4, 4] (world <- the arm's base link), home_p [3], hold_p [3]
  clear_m (the contact points' target distance from the layers' mid-surfaces), d_hat, xi
Report `throw_motion_report.json`: the base pose, the reach (IK residuals per phase), the fingertip-strip
distances per phase (meshes), the hand-plane minimum, the post-release clearances, the joint-limit margins,
the end speed, the arm-to-jet-axis minimum (to the arm's mesh faces), the joint speeds, and which IK path built
the motion.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
ROBOT_TOOLS = os.path.join(ROOT, "tool", "robot")
ASSET = os.path.join(ROOT, "asset", "aero")

# ------------------------------------------------------------------ the throw (S4 §2, the Global Constraints)
FPS = 50.0
PHASES = (("reach", 0.0, 0.5), ("hold", 0.5, 0.7), ("thrust", 0.7, 0.95),          # Task 4 fix round 3
          ("release", 0.95, 0.95), ("follow-through", 0.95, 1.0), ("retract", 1.0, 1.4))
T_RELEASE = 0.95
FOLLOW_TIME = 0.05                           # s after t_r: the hand on the released plane's path (ruling R14)
T_END = 1.4
HOLD_P = np.array([0.98, 1.0, 1.0])          # the pinch frame in the hold pose: on the jet's axis, 30.5 cm past the outlet
HOME_OFFSET = np.array([-0.10, 0.0, -0.20])  # home = hold + this: 20 cm under the jet's axis (out of its core), 10 cm upstream
THRUST_DX = 0.25                             # m along +x over the thrust (0.25 s: a peak of 12.6 m/s^2; fix round 3)
END_SPEED = 1.5                              # m/s at the release
PITCH_DEG = 5.0                              # nose-up over the thrust (about the pinch frame's y axis)
OPEN_M = 0.03                                # the thumb and index spread after the release
OPEN_TIME = 0.05                             # s, the opening, during the follow-through (joint space, minimum jerk)
RETRACT = np.array([-0.20, 0.0, -0.20])      # the hand's displacement over the retract, from the follow-through's end
DROP_TIME = 0.15                             # s, the retract's 20 cm drop (x takes the whole retract, to T_END)
D_HAT = 1e-4                                 # the teaser's contact d_hat (ruling R13; the card shuffle's 2e-4 before)
CLEAR_FACE_MIN = 1.2e-3                      # fingertips to the paper faces until t_r: d_hat + 1 mm at the card's
                                             # d_hat 2e-4 (S4 §2), kept when the teaser's d_hat went to 1e-4 (R14)
CLEAR_FACE_MAX = 3.2e-3                      # ... and no further (a pinch)
PINCH_Z = 0.004                              # the contact points' height above the keel's bottom edge
CLEAR = 1.8e-3                               # the contact points to the layers' mid-surfaces (1.75 mm to the faces)
W_PAD = 0.3                                  # weight of the pads-face-the-layers preference
HAND_TILT_DEG = 20.0                         # the hand's long axis rises this much toward the keel (the wrist below it)
JET_Y, JET_Z = 1.0, 1.0                      # the dryer's axis: y = 1, z = 1, along +x
OUTLET_X = 0.675                             # the dryer's outlet (centre 0.6, length 0.15)
JET_KEEP_OUT = 0.15                          # every arm link this far from the axis for x > OUTLET_X
DRYER = dict(center=(0.6, 1.0, 1.0), radius=0.02, length=0.15)
FLOOR_Z = 0.0625


def jet_cylinder(shift=0.0):
    """The jet's cylinder translated along its own axis by `shift` (m; S8 Task 8a, ruling R29): the centre (0.6 + shift, 1, 1), the
    outlet plane at OUTLET_X + shift, the radius, the length and the axis DRYER's. At 0 it is DRYER with its outlet (every throw
    before the rig's)."""
    c = DRYER["center"]
    return dict(center=(float(c[0] + shift), float(c[1]), float(c[2])), radius=DRYER["radius"], length=DRYER["length"],
                outlet_x=float(OUTLET_X + shift), shift=float(shift))
RELEASE_CHORD_TOL_DEG = 2.0                  # a release along the nose (S5 Task 4b): the velocity within this of the plane's chord
G = np.array([0.0, 0.0, -9.81])
BASE_DEFAULT = (1.0, 0.55, 0.4)              # m; beside the jet on a pedestal. Task 4 fix round 3: x 0.9 -> 1.0 with the
                                             # release (the 25 cm thrust ends at x = 1.23 m and the retract, going on before it
                                             # comes back, reaches x = 1.395 m at t = 1.10 s: from x = 0.9 the arm misses its
                                             # wrist targets at t = 1.02-1.08 s by up to 12.6 mm with the elbow 1 cm below the
                                             # shoulder-wrist line; from 0.95 every frame is exact with the elbow >= 7.5 cm
                                             # above it, from 1.0 >= 11.9 cm, the margins of the committed motion before).
                                             # (Task 2: with the base at z = 0.6 the wrist
                                             # pitch hits its limit at home and at the end of the retract; at 0.3 the
                                             # follow-through is out of reach; 0.4 reaches every frame)
YAW_DEFAULT = 90.0                           # deg: the base's forward axis toward the jet's axis (+y)
ARM_LINKS = ("base", "link1", "link2", "link3", "link4", "link5")
FINGERS3 = ("middle", "ring", "pinky")


# ------------------------------------------------------------------------------------------- the throws
OPTIONAL_FIELDS = ("end_elevation_deg", "block_h", "heading_deg")   # Throw's fields of S5 Task 4b and S8 Task 7a: left out of a
                                                                    # record at their default 0 (the earlier records are what they were)
RIG_FIELDS = ("jet_x_shift",)                                       # S8 Task 8a (R29): the same rule for the rig's field


@dataclasses.dataclass(frozen=True)
class Throw:
    """One throw of the right arm: the phases, the pinch frame's thrust and the retract after the release, the arm's base and
    the rules the motion is checked against. S4 is the module's constants above (the default: every function below takes a
    `throw` argument that defaults to it, and its numbers are bit for bit what they were); GLIDE is S5 Task 3's.

    `thrust_dx`, `end_speed`: the pinch frame's x over the thrust is the quintic (minimum jerk) from rest to
    (thrust_dx, end_speed cos(end_elevation_deg), zero acceleration); `thrust_dz`: its rise over the thrust, rest to rest (zero
    vertical speed at the release) for the default `end_elevation_deg` 0, else the quintic from rest to (thrust_dz,
    end_speed sin(end_elevation_deg), zero acceleration): the release velocity is `end_speed` at that elevation above the horizon
    (S5 Task 4b: 5 deg, along the nose the pitch has turned up); the pitch is rest to rest. `block_h`: the arm's base stands on a
    block of this height on the table (m; 0: on the table; the bake draws and collides it, `base` is the base on top of it).
    `retract`: the hand's displacement over the retract from the follow-through's
    end. `jet_keep_out`: every arm link this far from the jet's axis downstream of the outlet. `peak_acc_max`: a bound on the
    thrust's peak acceleration (None: not checked). `grip`: None designs the grip in the hold pose (S4); a motion file of
    asset/aero reuses that motion's (its hand joints, its fingertips' contact points and the wrist's pose in the pinch frame:
    the hand holds the keel exactly as it did there, only the arm is solved again). `free_fall_interp`: how `evaluate` places
    the hand between the 50 Hz frames when it follows the released plane's free fall: "joint" (S4: the joints interpolated
    linearly, whose arc sags a millimetre or more off the true path at S5's joint speeds) or "vertex" (the hand's vertices
    interpolated linearly, as the scene plays its keyframes). `heading_deg` (S8 Task 7a): the throw turned about the vertical
    through the hold point by this angle, from +x toward +y (the Schedule: R = R_z R_y(-theta), p = H + R_z [x, 0, z]); 0, the
    default, is the thrust along +x as every earlier throw has it. `jet_x_shift` (S8 Task 8a, ruling R29): the jet's cylinder
    translated along its axis by this much (the centre (0.6 + shift, 1, 1), the outlet at 0.675 + shift: `jet()`), which moves the
    keep-outs' downstream threshold and the dryer's cylinder the motion is measured against; 0, the default, is the record's jet."""
    name: str
    phases: tuple
    t_release: float
    follow_time: float
    t_end: float
    hold_p: tuple
    home_offset: tuple
    thrust_dx: float
    thrust_dz: float
    end_speed: float
    pitch_deg: float
    open_m: float
    open_time: float
    retract: tuple
    drop_time: float
    base: tuple
    yaw_deg: float
    jet_keep_out: float
    peak_acc_max: float | None
    grip: str | None
    motion_file: str
    report_file: str
    free_fall_interp: str = "joint"
    end_elevation_deg: float = 0.0
    block_h: float = 0.0
    heading_deg: float = 0.0
    jet_x_shift: float = 0.0

    def to_dict(self):
        """The throw as a dict (the motion's `throw_json`, the report's `throw.spec`). The two fields S5 Task 4b added and the heading
        of S8 Task 7a, at their defaults (0), are left out, so that S4's and the glide throws' records are what they were; the rig's
        jet shift (R29) likewise."""
        d = dataclasses.asdict(self)
        for k in OPTIONAL_FIELDS + RIG_FIELDS:
            if d[k] == 0.0:
                del d[k]
        return d

    def jet(self):
        """The jet's cylinder this throw is measured against: DRYER translated along its axis by jet_x_shift (jet_cylinder)."""
        return jet_cylinder(self.jet_x_shift)

    @staticmethod
    def from_dict(d):
        d = dict(d)
        d["phases"] = tuple((str(n), float(a), float(b)) for n, a, b in d["phases"])
        for k in ("hold_p", "home_offset", "retract", "base"):
            d[k] = tuple(float(x) for x in d[k])
        return Throw(**d)


S4 = Throw(
    name="s4", phases=PHASES, t_release=T_RELEASE, follow_time=FOLLOW_TIME, t_end=T_END,
    hold_p=tuple(float(x) for x in HOLD_P), home_offset=tuple(float(x) for x in HOME_OFFSET), thrust_dx=THRUST_DX,
    thrust_dz=0.0, end_speed=END_SPEED, pitch_deg=PITCH_DEG, open_m=OPEN_M, open_time=OPEN_TIME,
    retract=tuple(float(x) for x in RETRACT), drop_time=DROP_TIME, base=BASE_DEFAULT, yaw_deg=YAW_DEFAULT,
    jet_keep_out=JET_KEEP_OUT, peak_acc_max=None, grip=None, motion_file="throw_motion.npz",
    report_file="throw_motion_report.json")

# S5 Task 3 (doc/aero-s5-glide-plan.md Ruling 2 and the controller's rulings): the release at 2.8 m/s, 5 deg nose-up, the pinch
# frame on the jet's axis in y and 10 cm above it in z, after a 0.5 m thrust of 0.35 s. The numbers and why:
#  - thrust: x the quintic from rest to (0.5 m, 2.8 m/s, zero acceleration) in 0.35 s: its peak acceleration is 12.03 m/s^2 (the
#    plan's closed forms, 1.875 d/T and 5.77 d/T^2, are those of a rest-to-rest stroke, which ends at rest and so cannot release
#    at its end); the pinch frame also rises 0.10 m over the thrust (rest to rest), so it starts on the jet's axis, where S4 held
#    the plane, and is released 10 cm above it with a horizontal velocity.
#  - hold at x = 0.85: the right hand and arm stay 0.1 m from the dryer (the nozzle's tip is at x = 0.6715 and the hand reaches
#    0.059 m behind the pinch point) and the plane's tail 2.9 cm clear of the nozzle; the release is then at x = 1.35 m.
#  - the home pose is (0, 0, -0.10) from the hold, 10 cm straight under it (S4's (-0.10, 0, -0.20), 10 cm upstream and 20 cm lower,
#    would put the plane's tail inside the barrel), and the motion ends at 1.5 s (S4: 1.4 s): t_r moves from 0.95 to 1.05 s with the
#    0.4 s retract kept.
#  - the base at (1.25, 0.62) on the table: the stroke (the pinch frame from x = 0.85 to 1.68 at the retract's farthest, the hand's
#    farthest point 1.72) fits the arm's reach there, with every arm joint 27 deg or more from its limit (S4's (1.0, 0.55) reaches
#    x = 1.27 at this height: it tracks the thrust exactly to frame 51, t = 1.02 s, and fails from frame 52; the release is at 1.35).
#  - the grip is S4's (throw_motion.npz): the hand holds the keel as it did, so the fingertips' clearances are S4's.
#  - the arm's keep-out from the jet's axis is 0.10 m, not S4's 0.15: with the pinch 10 cm above the axis the wrist link (link5)
#    comes within 0.105 m of it at the release whatever the base (S4: 0.151 m at the pinch on the axis), see the report.
GLIDE = Throw(
    name="glide",
    phases=(("reach", 0.0, 0.5), ("hold", 0.5, 0.7), ("thrust", 0.7, 1.05), ("release", 1.05, 1.05),
            ("follow-through", 1.05, 1.10), ("retract", 1.10, 1.50)),
    t_release=1.05, follow_time=FOLLOW_TIME, t_end=1.5, hold_p=(0.85, 1.0, 1.0), home_offset=(0.0, 0.0, -0.10),
    thrust_dx=0.5, thrust_dz=0.10, end_speed=2.8, pitch_deg=5.0, open_m=OPEN_M, open_time=OPEN_TIME,
    retract=(-0.20, 0.0, -0.20), drop_time=DROP_TIME, base=(1.25, 0.62, 0.4), yaw_deg=90.0, jet_keep_out=0.10,
    peak_acc_max=25.0, grip="throw_motion.npz", motion_file="throw_motion_glide.npz",
    report_file="throw_motion_glide_report.json", free_fall_interp="vertex")

# S5 Task 4b (the glide round's second staged run; doc/aero-s5-glide-plan.md, the controller's notes of Task 4b and the IK feasibility
# study's variant C): the glide throw's whole motion 0.15 m higher with the release along the nose. The first staged run released the
# plane horizontally with the nose 5 deg up, 10 cm above the jet's axis, and it dived (an angle of attack of +5 deg and the plume's
# downstream end); the launch E4 (doc/aero-s4-teaser.md sec. 6.1.12) shows the same plane glides when launched ALONG ITS NOSE from 25 cm
# above the axis. This throw delivers that release from the arm. The numbers and why:
#  - the release at (1.35, 1.0, 1.25) m, 25 cm above the axis, with the velocity 2.8 m/s along the pitched nose, (2.7893, 0, 0.2440) m/s
#    (`end_elevation_deg` 5 = `pitch_deg`: the hand's velocity along the plane's chord): x the quintic from rest to (0.5 m, 2.7893 m/s,
#    zero acceleration) in 0.35 s as the glide throw's, z the quintic from rest to (0.10 m, 0.2440 m/s, zero acceleration); the peak
#    acceleration is 12.1 m/s^2 (3D);
#  - the hold (0.85, 1.0, 1.15) and the home 10 cm below it: the glide throw's, 0.15 m higher, the plane held 15 cm above the axis;
#  - the arm's base at (1.25, 0.62, 0.55) on a block 0.15 m high on the table: from the table (z 0.40) the right arm falls 27-34 mm short
#    of the hold-to-release stroke at z 1.15-1.25 (the study's best base: shoulder to wrist 0.60 m of the arm's 0.63 m, the elbow at
#    166 of 180 deg) and 109 mm short over the whole throw, the retract binding; on the block it reaches with every arm joint 27 deg or
#    more from its limit. The base's x and y are the glide throw's, the stroke is its stroke shifted up;
#  - the grip is S4's, as the glide throw's;
#  - the arm's keep-out from the jet's axis is 0.09 m: the wrist link (link5) passes the axis' height 0.0966 m from it at the reach and
#    from the hold on (0.14 m at the release), fixed by the grip and the height, not by the base; the arm is no solid of the air, and
#    the keep-out only guards the picture (the controller's ruling of Task 4b: accepted at 0.09 m).
GLIDE2 = dataclasses.replace(
    GLIDE, name="glide2", hold_p=(0.85, 1.0, 1.15), end_elevation_deg=5.0, base=(1.25, 0.62, 0.55), jet_keep_out=0.09,
    block_h=0.15, motion_file="throw_motion_glide2.npz", report_file="throw_motion_glide2_report.json")

# S5 Task 4c (the glide round's third staged run; the controller's notes of Task 4c): the glide2 throw shifted 0.5 m sideways, to the +y
# side of the jet's axis. The second staged run released the plane along its nose from 25 cm above the axis and it glided as the launch E4
# did for 0.4 s, then sank into the plume's top edge 2.2-2.8 m from the nozzle and dived: a glide through the dryer's jet was not obtained
# in the two staged runs that crossed it (in the second the air at the plane ran forward at 1.2-1.5 m/s, a tailwind that took the
# air-relative speed from 2.8 to 1.4-1.9 m/s), so this run puts the glide in still air, beside the plume. The numbers and why:
#  - the pinch frame, the base, the block and the arm all 0.5 m further in y: hold (0.85, 1.5, 1.15), release (1.35, 1.5, 1.25), base
#    (1.25, 1.12, 0.55) on the block (x 1.15-1.35, y 1.02-1.22, on the table, whose top spans y 0.3-1.7); the velocity is the glide2
#    throw's, (2.7893, 0, 0.2440) m/s along the nose, so the arm's problem is the glide2 throw's translated and its IK solution the same;
#  - the plume at x 2-3 m is about 0.25-0.3 m in radius by the controller's estimate (the second staged run's dumps on y = 1 show
#    u > 1 m/s up to 0.1-0.15 m from the axis there): at 0.5 m the wing tips (+-0.09 m) stay 0.1 m or more outside it; E2 drifted
#    +0.24 m in y over 0.935 s (a slow left turn), which is away from the plume on the +y side;
#  - the stage: the left arm stands at (0.45, 1.45, 0.4) and holds the dryer from the +y side, so the new path is on its side of the jet:
#    the bake measures the right arm's and hand's distance from the left arm and the dryer (0.1 m required); if that failed the release
#    would move to y 1.4 (the controller's ruling);
#  - the arm's keep-out from the jet's axis is 0.05 m: the glide2 throw's 0.09 m cannot hold. The arm's elbow (link3) stands on the
#    base's side of the shoulder-wrist line, and the base at y 1.12 is only 0.12 m from the axis in y (0.45 m below it in z), so link3 comes
#    within 0.0556 m of the axis downstream of the outlet in the thrust (frame 50, t = 1.0 s: the elbow joint is at (1.22, 1.08, 0.93) m and
#    the housing's nearest point to the axis at (1.22, 1.06, 1.00) m, level with the axis and 5.6 cm to its +y side) and within 0.057 m in
#    the retract (0.073 m in the follow-through); the reach and the hold are 0.18 m or more from it. Moving the base to y 1.17 or 1.22
#    gains only 6 and 19 mm (0.062 and 0.075 m) and loses the arm's joint margin (27.2 deg -> 15.8 and 2.5 deg), so the base stays where
#    the controller put it. The arm is no solid of the air and no collider (the hand is the only one, 0.37 m from the axis): the keep-out
#    only guards the picture, as in the glide2 throw (the controller's ruling of Task 4b), and the bound is the measured 0.0556 m rounded down.
GLIDE3 = dataclasses.replace(
    GLIDE2, name="glide3", hold_p=(0.85, 1.5, 1.15), base=(1.25, 1.12, 0.55), jet_keep_out=0.05,
    motion_file="throw_motion_glide3.npz", report_file="throw_motion_glide3_report.json")
# THROWS, the table of the throws by name, follows the profiles below (the crossing throws of S8 Task 7a turn the base by rot_z).


def throw_of_motion(motion):
    """The throw a motion file was generated for: its `throw_json` entry, else S4's (the committed S4 motion has none)."""
    if "throw_json" in motion:
        return Throw.from_dict(json.loads(str(motion["throw_json"])))
    return S4


# ------------------------------------------------------------------------------------------- profiles
def minjerk(s):
    s = np.clip(s, 0.0, 1.0)
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def quintic(x0, v0, a0, x1, v1, a1, T):
    """Coefficients c0..c5 of the quintic (the minimum-jerk path) between two position/velocity/acceleration
    states T apart."""
    A = np.array([[1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 2, 0, 0, 0],
                  [1, T, T ** 2, T ** 3, T ** 4, T ** 5], [0, 1, 2 * T, 3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [0, 0, 2, 6 * T, 12 * T ** 2, 20 * T ** 3]], dtype=float)
    return np.linalg.solve(A, np.array([x0, v0, a0, x1, v1, a1], dtype=float))


def poly(c, t, d=0):
    p = c[::-1]
    for _ in range(d):
        p = np.polyder(p)
    return np.polyval(p, t)


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

# S8 Task 7a (doc/aero-s8-jet-cross.md sec. 5, ruling R17; the crossing scan of sec. 1 measured the four holds hand-free): the staged
# crossing throws, the glide3 throw's record carried to the crossing geometry. The numbers and why:
#  - the hold H = (1.00, 0.65, z_H), the heading 20 deg about the vertical through H (from +x toward +y): the scan's throw (R6), on the
#    -y side of the jet's axis (y = 1), the plane crossing the axis plane at x about 1.96 m; z_H the depth knob, 1.00, 1.03, 1.06, 1.09 m
#    (the four 12 m/s holds the owner kept, R16); the home 0.10 m straight below H (glide3's home_offset), so the reach lies on the
#    turn's axis and keeps its place;
#  - the base: H + R_z(20 deg) (glide3.base - glide3.hold_p) in x and y, which is (1.506, 0.430), and z_H - 0.60 in z (glide3's base
#    stands 0.60 m under its hold: 0.55 under 1.15): the arm stands where it stood relative to the hold, turned with the throw; the yaw
#    110 is glide3's 90 turned the same way. So the arm's problem is glide3's moved rigidly (handoff/s5/ik-feasibility-report.md: it only
#    translates and turns) and the joints, the margins and the accelerations are glide3's (27 deg, 11.4 rad/s, 12.1 m/s^2); the tool
#    solves anyway and its report says what it found. The base's x and y are computed from the rule below, not typed; z and the block
#    are rounded to 1e-12 m only to clear the binary noise of the subtractions (0.43, not 0.43000000000000005);
#  - the block under the base: z_H - 1.00 (z_H 1.00 puts the base on the table at 0.40, as the glide throw's; the others on 3, 6, 9 cm);
#  - the grip reused (S4's, as the glide throws'); the keep-out from the jet's axis 0.10 m, the glide throw's: the hold is 0.35 m from
#    the axis plane and the base 0.57 m, both on the -y side (glide3's 0.05 m was the elbow 0.12 m from the axis); the measured minimum
#    over the whole motion is in the report and a miss is a hand-back concern, not a relaxation.
CROSS_HOLD_XY = (1.00, 0.65)                 # m: the hold point H's x and y (R6)
CROSS_HEADING_DEG = 20.0                     # deg: the throw's heading about H's vertical, from +x toward +y (R6)
CROSS_JET_KEEP_OUT = 0.10                    # m: the glide throw's keep-out (R17)


def cross_throw(tag, z_h):
    """The staged crossing throw `cross_<tag>` at the hold height z_h (m): the rule of ruling R17 on the glide3 throw's record (above)."""
    H = np.array([CROSS_HOLD_XY[0], CROSS_HOLD_XY[1], z_h], float)
    base = H + rot_z(np.radians(CROSS_HEADING_DEG)) @ (np.asarray(GLIDE3.base, float) - np.asarray(GLIDE3.hold_p, float))
    return dataclasses.replace(
        GLIDE3, name=f"cross_{tag}", hold_p=tuple(float(x) for x in H), heading_deg=CROSS_HEADING_DEG,
        base=(float(base[0]), float(base[1]), round(float(base[2]), 12)), yaw_deg=GLIDE3.yaw_deg + CROSS_HEADING_DEG,
        block_h=round(z_h - 1.00, 12), jet_keep_out=CROSS_JET_KEEP_OUT,
        motion_file=f"throw_motion_cross_{tag}.npz", report_file=f"throw_motion_cross_{tag}_report.json")


CROSS_H100 = cross_throw("h100", 1.00)
CROSS_H103 = cross_throw("h103", 1.03)
CROSS_H106 = cross_throw("h106", 1.06)
CROSS_H109 = cross_throw("h109", 1.09)


# S8 Task 8a (doc/aero-s8-jet-cross.md sec. 6, rulings R25-R27): the rig's throws. The throw's record is the crossing scan's, untouched
# (R25: the hold H = (1.00, 0.65, z_H), the heading 20 deg, the release at 2.8 m/s along the nose), at the three depths z_H 0.93 (the
# centre crossing on the jet's axis), 0.97 and 1.00 (the scan's h100). What changes is where the arm stands: both arms' bases side by
# side on one line 0.5334 m apart, both facing the same way (the hand demo's bench, tool/robot/robot_scene.py), the thrower's base
# found by the placement study (tool/plane/rig_placement_study.py, its record asset/aero/rig_placement_study.json; R26): the base
# RIG_BASE on the table (z 0.40: the table's top 0.4063 is the base mesh's underside, as the glide and cross_h100 throws stand) with
# the yaw RIG_YAW_DEG (the facing: perpendicular to the base line; the arm's first joint carries the difference from the cross throws'
# 110), no block but rig_h106's (RIG_BLOCK_H 0; R31). The grip is S4's as in every throw since; the keep-out from the jet's axis is the cross throws'
# 0.10 m until the release; after the release the hand's sweep toward the axis is recorded, not bounded (R23).
RIG_Z_H = {"h093": 0.93, "h097": 0.97, "h100": 1.00, "h106": 1.06}   # m: the hold heights (R25 (c); h106 R29 (e)); the tags rig_<tag>
RIG_BLOCK_H_OF = {"h093": 0.0, "h097": 0.0, "h100": 0.0, "h106": 0.06}  # m: the block under the thrower's base per depth: h106 stands
                                                                          # 0.06 m up, so its arm's problem is rig_h100's translated (the
                                                                          # cross throws' way: the block is the depth knob); the others on
                                                                          # the table (R31: the thrower unmoved at its own level)
# the thrower's base from the placement study (asset/aero/rig_placement_study.json, handoff/s8/rig-placement-study.md): of the 12
# bases on the table or a 0.05 m block from which all three throws solve with every rule (a window 6 x 8 cm wide around the cross
# throws' base region; the coarse grid's one point of it), the one with the largest smallest arm margin, 17.3 deg (h093; h097 25.1,
# h100 26.5), on the table: 0.6 / 3.0 cm from the crossing scan's own base (1.506, 0.430) at yaw 110 (the throw's record is the scan's,
# R27; the base the window's). The facing and the jet's shift are the controller's ruling R29
# (the study's section "The jet shifted"): the pair's base line turned by RIG_LINE_ANGLE_DEG from the x edge with the dryer's arm
# 0.5334 m along it upstream and toward the jet, both arms facing the line's normal toward the jet's axis (RIG_YAW_DEG), and the jet's
# cylinder translated along its axis by RIG_JET_SHIFT_M so that the dryer's arm reaches the x1.6 dryer's handle from the rig's slot.
# The facing is the line's normal with the positive y component (toward the jet's axis line, rig_facing_deg: the review of 517b692
# corrected the first version, which took the normal toward the outlet point and flipped on the 45 deg line below s 0.23); under it
# the R29 scan's smallest s is 0.20 m (0.16-0.19 fail, 0.20 solves at 45 deg with the dryer's arm's margin 10.3 deg). The margin scan
# (R30, the study's section "The margin scan": s 0.20-0.30, the line 30-60 deg, the R26 window's 12 bases at their level, the pair
# on a plate of 0.05/0.10 m, the dryer's arm on a block of 0.05/0.10 m) finds the smallest s at which both arms' margins reach 10 deg
# at 0.20 m too, with two pairs there: the window's base (1.48, 0.37) on its 0.05 m block with the line at 50 deg (the smallest margin
# 10.5 deg: the thrower's arm4 at rig_h093's hold; the dryer's arm's 11.7) and the R26 best (1.50, 0.40) on the table at 45 deg (10.3:
# the dryer's arm's; the thrower's 17.3). R30 (b)'s second key picked the first (the record's r30.chosen, the rule's pick); the controller's
# ruling R31 (the record's r30.ruling): on the scan's grid margins within 1 deg are a tie, and within family 1 the thrower unmoved at
# its own level stands before a moved one - the pair stands at the R26 best on the table, the line 45 deg, both arms yawed 45, s 0.20:
# the thrower stays at the R26 best, the window's best-margin base 0.6 / 3.0 cm from the crossing scan's own (1.506, 0.430) at yaw 110,
# with its margins 17.3 / 25.1 / 26.5 / 26.5 (the throw's record the scan's, R27; the base the window's), no block under it at three depths (h106's
# inherited 0.06 m block alone), and the R29 and R30 sections name one placement; the dryer's arm's 10.3 deg meets R30's bar as it is.
RIG_BASE = (1.50, 0.40, 0.40)                 # m: on the table (R31)
RIG_LINE_ANGLE_DEG = 45.0                     # deg: the base line from the +x edge (R29 (b); R31: the R29 scan's smallest s solves at 45)
RIG_YAW_DEG = 45.0                            # deg: both arms' facing (the line's +y normal, toward the jet's axis: 90 - the angle)
RIG_JET_SHIFT_M = 0.20                        # m: the jet's cylinder along its axis (R29 (a); the R29 scan: 0.16-0.19 fail, 0.20 solves; R31)
RIG_SPACING_M = 0.5334                        # m: the rig's base pitch (tool/robot/robot_scene.py)
RIG_PLATE_H = 0.0                             # m: a common plate under both bases (R30 family 2; 0: none)
RIG_LEFT_BLOCK_H = 0.0                        # m: a block under the dryer's arm's base alone (R30 family 3; 0: on the table)
RIG_BLOCK_H = RIG_BLOCK_H_OF["h100"]          # m: the thrower's base on the table at the scan's depths (R31: 0; h106 0.06)


def rig_left_base(base=RIG_BASE, angle_deg=RIG_LINE_ANGLE_DEG, spacing=RIG_SPACING_M, level=None):
    """The dryer's arm's base: `spacing` from the thrower's along the base line at `angle_deg` from the +x edge, upstream (-x) and toward
    the jet (+y), `level` above the table's level `base[2]` (R29 (b); R30: the plate and the left block, RIG_PLATE_H + RIG_LEFT_BLOCK_H
    by default)."""
    a = np.radians(angle_deg)
    level = RIG_PLATE_H + RIG_LEFT_BLOCK_H if level is None else level
    return (float(base[0] - spacing * np.cos(a)), float(base[1] + spacing * np.sin(a)), round(float(base[2]) + float(level), 12))


def rig_facing_deg(base=RIG_BASE, angle_deg=RIG_LINE_ANGLE_DEG, jet_shift=RIG_JET_SHIFT_M):
    """Both arms' yaw (R29 (b) as the controller reads it after the review of 517b692): the base line's normal with the positive y
    component, toward the jet's AXIS (the line y = 1, on the +y side of every candidate base line), never toward the outlet point:
    yaw 90 - angle for the line at `angle_deg` from the +x edge (the line's direction toward the dryer's arm (-cos, sin), its +y
    normal (sin, cos)); 90 at the angle 0, 45 at 45; for the line along y (the angle 90, both normals level) the ruling's 180, toward
    the dryer upstream. `base` and `jet_shift` are kept for the record (the rule no longer depends on them)."""
    a = np.radians(angle_deg)
    if abs(np.cos(a)) < 1e-9:                                             # the line along y: the ruling names 180 (upstream)
        return 180.0
    n = np.array([np.sin(a), np.cos(a)])                                  # the normal with the positive y component
    return round(float(np.degrees(np.arctan2(n[1], n[0]))) % 360.0, 9)    # 90 - angle


def rig_throw(tag, z_h, base=RIG_BASE, yaw_deg=RIG_YAW_DEG, block_h=None, jet_x_shift=RIG_JET_SHIFT_M):
    """The rig throw `rig_<tag>` at the hold height z_h from the base `base` (m, the table's level: a block raises it) with the yaw
    `yaw_deg` (the facing) on a block block_h high (None: RIG_BLOCK_H_OF's for the tag; 0: the table), the jet shifted by jet_x_shift:
    the crossing throw's record (cross_throw: the hold, the heading, the grip, the keep-out) with the base, the yaw, the block and
    the jet of the rig's placement (the study's and the ruling's by default)."""
    th = cross_throw(tag, z_h)
    block_h = RIG_BLOCK_H_OF.get(tag, 0.0) + RIG_PLATE_H if block_h is None else block_h     # R30 family 2: the block stands on the plate
    return dataclasses.replace(
        th, name=f"rig_{tag}", base=(float(base[0]), float(base[1]), round(float(base[2]) + float(block_h), 12)), yaw_deg=float(yaw_deg),
        block_h=round(float(block_h), 12), jet_x_shift=round(float(jet_x_shift), 12),
        motion_file=f"throw_motion_rig_{tag}.npz", report_file=f"throw_motion_rig_{tag}_report.json")


RIG_H093 = rig_throw("h093", RIG_Z_H["h093"])
RIG_H097 = rig_throw("h097", RIG_Z_H["h097"])
RIG_H100 = rig_throw("h100", RIG_Z_H["h100"])
RIG_H106 = rig_throw("h106", RIG_Z_H["h106"])
THROWS = {"s4": S4, "glide": GLIDE, "glide2": GLIDE2, "glide3": GLIDE3,
          "cross_h100": CROSS_H100, "cross_h103": CROSS_H103, "cross_h106": CROSS_H106, "cross_h109": CROSS_H109,
          "rig_h093": RIG_H093, "rig_h097": RIG_H097, "rig_h100": RIG_H100, "rig_h106": RIG_H106}
TASK_OF = {"glide": "S5 Task 3", "glide2": "S5 Task 4b", "glide3": "S5 Task 4c",
           "cross_h100": "S8 Task 7a", "cross_h103": "S8 Task 7a", "cross_h106": "S8 Task 7a", "cross_h109": "S8 Task 7a",
           "rig_h093": "S8 Task 8a", "rig_h097": "S8 Task 8a", "rig_h100": "S8 Task 8a", "rig_h106": "S8 Task 8a"}



class Schedule:
    """The pinch frame over time. Until t_r it carries the plane: home -> hold (minimum jerk), still, then the
    thrust: x by the quintic from rest to (thrust_dx, end_speed cos(end_elevation_deg), zero acceleration), z (S5: thrust_dz, 0
    for S4) and the pitch by rest-to-rest minimum jerks to thrust_dz higher and pitch_deg nose-up (so the plane leaves with no
    spin and, at the default end_elevation_deg 0, no vertical speed); with an end elevation (S5 Task 4b: the release along the
    nose) z is the quintic from rest to (thrust_dz, end_speed sin(end_elevation_deg), zero acceleration) instead. After t_r it
    is the hand's, in the release orientation: for follow_time on the released plane's path, p_r + v_r tau + g tau^2 / 2; then
    the retract from that state (position, velocity, acceleration g): x by the quintic to rest retract[0] further at t_end, z by
    the quintic to rest retract[2] further in drop_time. `throw` (default S4) holds the numbers; `hold_p` defaults to its hold
    pose. S8 Task 7a: a throw with a heading (`throw.heading_deg` psi, R_z = rot_z(psi)) is the same schedule turned about the
    vertical through the hold point: R = R_z R_y(-theta), p = H + R_z [x, 0, z], v = R_z [v, 0, vz], omega = R_z [0, -dtheta, 0]
    in the thrust, the retract p_f + R_z [dx, 0, dz], the reach and the hold at their places (on the turn's axis) with R = R_z,
    the follow-through unchanged (the released plane's path). At psi = 0 nothing is multiplied: every number is what it was."""

    def __init__(self, home_p, hold_p=None, throw=S4):
        self.throw = throw
        self.home = np.asarray(home_p, float)
        self.hold = np.asarray(throw.hold_p if hold_p is None else hold_p, float)
        ph = dict((n, (a, b)) for n, a, b in throw.phases)
        self.t_reach, self.t_hold, self.t_thrust = ph["reach"], ph["hold"], ph["thrust"]
        self.T_th = self.t_thrust[1] - self.t_thrust[0]
        el = np.radians(throw.end_elevation_deg)         # cos(0) = 1 exactly: S4's and the glide throw's x is what it was
        self.c_th = quintic(0.0, 0.0, 0.0, throw.thrust_dx, throw.end_speed * np.cos(el), 0.0, self.T_th)
        self.c_th_z = (quintic(0.0, 0.0, 0.0, throw.thrust_dz, throw.end_speed * np.sin(el), 0.0, self.T_th)
                       if throw.end_elevation_deg else None)     # None: the rise is a rest-to-rest minimum jerk
        self.Rz = rot_z(np.radians(throw.heading_deg)) if throw.heading_deg else None   # None: nothing turned (every earlier throw)
        self.R0 = np.eye(3) if self.Rz is None else self.Rz                             # the reach's and the hold's orientation
        R_r, p_r, v_r, _ = self.carry(throw.t_release)
        self.p_f = p_r + v_r * throw.follow_time + 0.5 * G * throw.follow_time ** 2      # the follow-through's end state
        self.v_f = v_r + G * throw.follow_time
        self.T_x = throw.t_end - throw.t_release - throw.follow_time
        retract = np.asarray(throw.retract, float)
        v_f = self.v_f if self.Rz is None else self.Rz.T @ self.v_f       # in the throw's own frame (x along the heading)
        self.c_rx = quintic(0.0, v_f[0], G[0], retract[0], 0.0, 0.0, self.T_x)
        self.c_rz = quintic(0.0, v_f[2], G[2], retract[2], 0.0, 0.0, throw.drop_time)

    def carry(self, t):
        """(R, p, v, omega) of the plane-carrying pinch frame at t <= t_r (extended past t_r with the thrust's
        polynomials, used only to interpolate across the release)."""
        if t <= self.t_reach[1]:
            s = t / (self.t_reach[1] - self.t_reach[0])
            w = minjerk(s)
            dw = 30.0 * s * s * (1 - s) ** 2 / (self.t_reach[1] - self.t_reach[0]) if 0 < s < 1 else 0.0
            return self.R0.copy(), self.home + w * (self.hold - self.home), dw * (self.hold - self.home), np.zeros(3)
        if t <= self.t_thrust[0]:
            return self.R0.copy(), self.hold.copy(), np.zeros(3), np.zeros(3)
        tau = t - self.t_thrust[0]
        x = poly(self.c_th, tau)
        v = poly(self.c_th, tau, 1)
        s = min(tau / self.T_th, 1.0)
        th = np.radians(self.throw.pitch_deg) * minjerk(s)
        dth = np.radians(self.throw.pitch_deg) * 30.0 * s * s * (1 - s) ** 2 / self.T_th if s < 1 else 0.0
        if self.c_th_z is None:
            z = self.throw.thrust_dz * minjerk(s)
            vz = self.throw.thrust_dz * 30.0 * s * s * (1 - s) ** 2 / self.T_th if s < 1 else 0.0
        else:
            z, vz = poly(self.c_th_z, tau), poly(self.c_th_z, tau, 1)
        R = rot_y(-th)                       # nose-up: +x turns toward +z
        if self.Rz is None:
            return R, self.hold + np.array([x, 0.0, z]), np.array([v, 0.0, vz]), np.array([0.0, -dth, 0.0])
        return (self.Rz @ R, self.hold + self.Rz @ np.array([x, 0.0, z]), self.Rz @ np.array([v, 0.0, vz]),
                self.Rz @ np.array([0.0, -dth, 0.0]))            # turned about the hold's vertical (S8 Task 7a)

    def hand(self, t):
        """The hand's frame: the carrier until t_r, the follow-through on the released plane's path, the retract."""
        th = self.throw
        if t <= th.t_release:
            return self.carry(t)[:2]
        R_r, p_r, v_r, _ = self.carry(th.t_release)
        tau = t - th.t_release
        if tau <= th.follow_time:
            return R_r, p_r + v_r * tau + 0.5 * G * tau * tau
        s = tau - th.follow_time
        dx = poly(self.c_rx, min(s, self.T_x))
        dz = poly(self.c_rz, min(s, th.drop_time))
        d = np.array([dx, 0.0, dz])
        return R_r, self.p_f + (d if self.Rz is None else self.Rz @ d)


def time_grid(throw=S4):
    n = int(round(throw.t_end * FPS))
    return np.arange(n + 1) / FPS


def phase_table(t, throw=S4):
    rows = []
    for k, (name, a, b) in enumerate(throw.phases):
        last_phase = k == len(throw.phases) - 1
        if b <= a:
            rows.append((name, a, b, -1, -1))
            continue
        sel = np.flatnonzero((t >= a - 1e-9) & ((t <= b + 1e-9) if last_phase else (t < b - 1e-9)))
        rows.append((name, a, b, int(sel[0]), int(sel[-1])))
    return rows


# --------------------------------------------------------------------------------------------- plane
def load_plane(asset_dir=ASSET):
    """The plane's rest mesh (metres, the plane's frame: x along the keel from the tail, y = 0 the symmetry
    plane, the keel's bottom edge on z = 0) and its record."""
    with open(os.path.join(asset_dir, "plane_a4.json")) as f:
        rec = json.load(f)
    V, F = [], []
    with open(os.path.join(asset_dir, rec["obj"])) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64), rec


class Keel:
    """The keel's two layers at the strip: planes through the bottom edge (z = 0) at y = +-tan(alpha) z, alpha the
    half opening (asin(layer_gap / (2 keel_depth)), Task 1's keel fold)."""

    def __init__(self, V, F, rec):
        self.V, self.F, self.rec = V, F, rec
        self.alpha = float(np.arcsin(rec["layer_gap_m"] / (2.0 * rec["keel_depth_m"])))
        self.tan = float(np.tan(self.alpha))
        strip = np.asarray(rec["held_strip"]["vertices"])
        S = V[strip]
        off = S[np.abs(S[:, 2]) > 1e-9]
        slope = np.abs(off[:, 1] / off[:, 2])
        if np.abs(slope - self.tan).max() > 1e-6:
            raise SystemExit(f"the strip's layers are not at y = +-{self.tan:.4f} z (got {slope.min():.4f}..{slope.max():.4f})")
        self.strip = strip
        self.x_c = float(rec["held_strip"]["centre_m"][0])
        self.xi = 0.5 * float(rec["contact"]["thickness"])
        s = set(strip.tolist())
        self.strip_faces = F[[k for k, f in enumerate(F) if s.intersection(f.tolist())]]
        self.pinch_in_plane = np.array([self.x_c, 0.0, PINCH_Z])

    def normal(self, side):
        """Outward unit normal (plane frame) of the layer on side +-1 (y > 0 or y < 0)."""
        return np.array([0.0, side * np.cos(self.alpha), -np.sin(self.alpha)])

    def contact_target(self, side, clear=CLEAR, spread=0.0):
        """The contact point on side +-1 relative to the pinch origin (plane frame): at the pinch's height, `clear`
        from the layer's mid-surface along its normal, then `spread` further out along y."""
        y = self.tan * PINCH_Z + clear / np.cos(self.alpha) + spread
        return np.array([0.0, side * y, 0.0])

    def to_world(self, X, R, p):
        return (np.asarray(X) - self.pinch_in_plane) @ R.T + p

    def to_plane(self, X, R, p):
        return (np.asarray(X) - p) @ R + self.pinch_in_plane


# ------------------------------------------------------------------------------------------ geometry
def closest_on_triangles(P, A, B, C):
    """Closest points on triangles (A, B, C) to the points P, all [n, 3] (Ericson, Real-Time Collision Detection,
    5.1.5)."""
    ab, ac, ap = B - A, C - A, P - A
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = P - B
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = P - C
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    out = np.empty_like(P)
    done = np.zeros(len(P), dtype=bool)

    def put(mask, val):
        m = mask & ~done
        out[m] = val[m]
        done[m] = True

    with np.errstate(divide="ignore", invalid="ignore"):
        put((d1 <= 0) & (d2 <= 0), A)
        put((d3 >= 0) & (d4 <= d3), B)
        put((d6 >= 0) & (d5 <= d6), C)
        put((vc <= 0) & (d1 >= 0) & (d3 <= 0), A + (d1 / (d1 - d3))[:, None] * ab)
        put((vb <= 0) & (d2 >= 0) & (d6 <= 0), A + (d2 / (d2 - d6))[:, None] * ac)
        put((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0), B + ((d4 - d3) / ((d4 - d3) + (d5 - d6)))[:, None] * (C - B))
        den = 1.0 / (va + vb + vc)
        put(np.ones(len(P), dtype=bool), A + (vb * den)[:, None] * ab + (vc * den)[:, None] * ac)
    return out


class MeshDistance:
    """Distances from points to a static triangle mesh, exact below a cutoff (candidates by centroid radius)."""

    def __init__(self, V, F):
        from scipy.spatial import cKDTree
        self.T = np.asarray(V, float)[np.asarray(F)]
        self.cen = self.T.mean(1)
        self.rmax = float(np.linalg.norm(self.T - self.cen[:, None], axis=2).max())
        self.tree = cKDTree(self.cen)
        self.vtree = cKDTree(np.asarray(V, float)[np.unique(np.asarray(F))])      # the mesh's vertices
        self.lmax = float(np.linalg.norm(self.T - np.roll(self.T, 1, axis=1), axis=2).max())  # the longest edge

    def min_dist(self, P, cutoff):
        P = np.asarray(P, float)
        d = np.full(len(P), float(cutoff))
        lists = self.tree.query_ball_point(P, r=cutoff + self.rmax)
        n = np.array([len(l) for l in lists])
        if n.sum() == 0:
            return d
        ii = np.repeat(np.arange(len(P)), n)
        tt = np.concatenate([np.asarray(l, dtype=np.int64) for l in lists if len(l)])
        T = self.T[tt]
        dist = np.linalg.norm(P[ii] - closest_on_triangles(P[ii], T[:, 0], T[:, 1], T[:, 2]), axis=1)
        np.minimum.at(d, ii, dist)
        return d

    def min_over(self, P):
        """The exact smallest distance from the points P to the mesh, uncapped. A point's nearest mesh vertex bounds
        its distance from above and, less the longest edge (no point of a triangle is farther than that from any of
        its corners), from below; so with best the smallest vertex distance, only the points whose lower bound is
        below best can be the closest, and they are measured exactly with best as the cutoff."""
        P = np.asarray(P, float)
        dv = self.vtree.query(P)[0]
        best = float(dv.min())
        return min(best, float(self.min_dist(P[dv - self.lmax <= best], best).min()))

    def min_dist_all(self, P, chunk=200000):
        """Exact distance of each point to the mesh, no cutoff (all pairs; for small meshes)."""
        P = np.asarray(P, float)
        d = np.full(len(P), np.inf)
        nt = len(self.T)
        step = max(1, chunk // nt)
        for i in range(0, len(P), step):
            Q = P[i:i + step]
            PP = np.repeat(Q, nt, axis=0)
            T = np.tile(self.T, (len(Q), 1, 1))
            dist = np.linalg.norm(PP - closest_on_triangles(PP, T[:, 0], T[:, 1], T[:, 2]), axis=1)
            d[i:i + step] = dist.reshape(len(Q), nt).min(1)
        return d


def jet_axis_distance(X, F, x0=OUTLET_X):
    """The distance from the jet's axis (y = JET_Y, z = JET_Z, along +x) to the faces of the mesh (X [n, 3], metres;
    F [m, 3]) over their part downstream of the outlet (x >= x0), exact: each face clipped to that half-space and
    projected along the axis, the distance in the (y, z) plane (0 where the axis pierces a face). Returns
    (distance, the index of the closest face); (inf, -1) when nothing reaches x0. The distance to the axis is
    1-Lipschitz, so the faces whose nearest vertex is farther than the nearest downstream vertex plus the face's
    longest edge cannot hold the minimum and are skipped."""
    T = np.asarray(X, float)[np.asarray(F)]
    down = T[:, :, 0] >= x0
    if not down.any():
        return np.inf, -1
    rv = np.hypot(T[:, :, 1] - JET_Y, T[:, :, 2] - JET_Z)
    L = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(1)
    cand = np.flatnonzero(down.any(1) & (rv.min(1) - L <= rv[down].min()))
    T, inside = T[cand], down[cand]
    n_in = inside.sum(1)
    # each face rolled so that its odd vertex (the only one inside, or the only one outside) comes first
    first = np.where(n_in == 1, np.argmax(inside, axis=1), np.argmin(inside, axis=1))
    T = np.take_along_axis(T, ((first[:, None] + np.arange(3)) % 3)[:, :, None], axis=1)

    def cut(P, Q):                                     # the point of each segment PQ on x = x0
        return P + ((x0 - P[:, 0]) / (Q[:, 0] - P[:, 0]))[:, None] * (Q - P)

    one, two = n_in == 1, n_in == 2
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    ab, ac = cut(A[two], B[two]), cut(A[two], C[two])
    P = np.concatenate([T[n_in == 3],                                                     # whole
                        np.stack([A[one], cut(A[one], B[one]), cut(A[one], C[one])], 1),  # A inside: a triangle
                        np.stack([B[two], C[two], ac], 1), np.stack([B[two], ac, ab], 1)])  # A outside: a quad
    own = np.concatenate([cand[n_in == 3], cand[one], cand[two], cand[two]])
    P[:, :, 0] = 0.0                                   # projected along the axis
    o = np.tile([0.0, JET_Y, JET_Z], (len(P), 1))
    d = np.linalg.norm(closest_on_triangles(o, P[:, 0], P[:, 1], P[:, 2]) - o, axis=1)
    # an edge-on face projects to a segment: its edges decide
    e = np.stack([P, np.roll(P, -1, axis=1)], 2)                                       # [k, 3 edges, 2, 3]
    u = e[:, :, 1] - e[:, :, 0]
    s = np.clip(np.einsum("kej,kej->ke", o[:, None] - e[:, :, 0], u) / np.maximum(np.einsum("kej,kej->ke", u, u), 1e-300),
                0.0, 1.0)
    d_edge = np.linalg.norm(e[:, :, 0] + s[:, :, None] * u - o[:, None], axis=2).min(1)
    flat = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1) <= 1e-12 * np.einsum(
        "kej,kej->k", u, u)
    d = np.where(flat | ~np.isfinite(d), d_edge, d)
    i = int(np.argmin(d))
    return float(d[i]), int(own[i])


def link_faces(bench, kin):
    """Per link, the triangles of its render meshes indexing `yam_kin.Proxies.verts` (the same shapes in the same
    order, a link's shapes stacked)."""
    m = bench.model
    sb = m.shape_body.numpy()
    mine = {gb: b for b, gb in kin.global_body.items()}
    faces, count = {}, {}
    for i, src in enumerate(m.shape_source):
        if src is None or not hasattr(src, "vertices") or int(sb[i]) not in mine:
            continue
        b = mine[int(sb[i])]
        f = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3) + count.get(b, 0)
        faces[b] = f if b not in faces else np.vstack([faces[b], f])
        count[b] = count.get(b, 0) + len(src.vertices)
    return faces, count


# --------------------------------------------------------------------------------------------- robot
class Robot:
    """One arm of the hand demo's bench (centimetres), the right one by default, placed in the rig (metres). S5 Task 1:
    `side` "left" is the arm that holds the dryer (tool/plane/pose_dryer_arm.py); the bench builds both arms, each
    with its own base link, so the right arm's numbers do not depend on the left one being there."""

    def __init__(self, base, yaw_deg, side="right"):
        sys.path.insert(0, ROBOT_TOOLS)
        import logging

        import warp as wp
        wp.config.log_level = logging.WARNING       # no banner, no module-load lines
        wp.set_device("cpu")                        # the IK is small: the model, the FK and the IK on the CPU
        from robot_scene import YamSharpaBench
        import yam_kin
        self.yk = yam_kin
        self.bench = YamSharpaBench(device="cpu", with_table=False)
        self.side = side
        self.kin = yam_kin.ArmKin(self.bench, side)
        self.px = yam_kin.Proxies(self.bench, self.kin)
        self.faces, n_verts = link_faces(self.bench, self.kin)
        if any(len(self.px.verts[b]) != n for b, n in n_verts.items()):
            raise SystemExit("the render meshes' faces do not match yam_kin.Proxies' vertices")
        k = self.kin
        fk0 = k.fk(k.home())
        self.base_bench = fk0.p[k.b("base")] / 100.0
        self.R_base_bench = fk0.R[k.b("base")]
        self.B = np.asarray(base, float)
        self.yaw = float(yaw_deg)
        self.R = rot_z(np.radians(self.yaw)) @ self.R_base_bench.T    # rig <- bench
        self.thumb_vars = list(k.THUMB)
        self.index_vars = [k.jidx[f"index_{j}"] for j in ("MCP_FE", "MCP_AA", "PIP", "DIP")]
        self.pinch_vars = list(k.ARM) + self.thumb_vars + self.index_vars
        self.hand_links = [b for b in range(k.n_body) if b >= k.b("hand_flange") and b in self.px.verts]
        self.arm_links = [k.b(n) for n in ARM_LINKS]
        self.tip_links = {d: [k.b(f"{d}_DP"), k.b(f"{d}_elastomer")] for d in ("thumb", "index")}
        self.tip_verts = {}
        for d in ("thumb", "index"):         # the fingertip (distal link + pad) in the distal link's frame, cm
            r = k.b(f"{d}_DP")
            vs = []
            for b in self.tip_links[d]:
                w = self.px.verts[b] @ fk0.R[b].T + fk0.p[b]
                vs.append((w - fk0.p[r]) @ fk0.R[r])
            self.tip_verts[d] = np.vstack(vs)
        # the pads' outward normals in the distal frames: the index pad is flat (5 deg off the link's +y over
        # 12 mm), the thumb pad convex (its middle faces 20 deg toward the tip); preferences only
        self.pad_normal = {"index": np.array([np.sin(np.radians(5.0)), np.cos(np.radians(5.0)), 0.0]),
                           "thumb": np.array([np.sin(np.radians(20.0)), np.cos(np.radians(20.0)), 0.0])}
        self.link_names = ["world" if n == "world" else f"{side}_{n}" for n in k.names]

    # rig <-> bench
    def to_b(self, x):
        return 100.0 * (self.R.T @ (np.asarray(x, float) - self.B) + self.base_bench)

    def dir_b(self, d):
        return self.R.T @ np.asarray(d, float)

    def to_r(self, Xc):
        return (np.asarray(Xc, float) / 100.0 - self.base_bench) @ self.R.T + self.B

    def link_poses(self, fk):
        """World (rig) rotations and origins of every link, metres."""
        R = np.einsum("ij,bjk->bik", self.R, fk.R)
        p = (fk.p / 100.0 - self.base_bench) @ self.R.T + self.B
        return R, p

    def base_T(self):
        T = np.eye(4)
        T[:3, :3] = self.R @ self.R_base_bench
        T[:3, 3] = self.B
        return T

    def posed(self, fk, links, stride=1):
        X, own = [], []
        for b in links:
            v = self.px.verts[b][::stride]
            X.append(self.to_r(v @ fk.R[b].T + fk.p[b]))
            own.append(np.full(len(v), b))
        return np.vstack(X), np.concatenate(own)

    def half_space(self, body, local, n_r, a_r, dist_m, w):
        """`Above` for the rig half-space n . (x - a) >= dist (n unit, metres) on a point of `body` (local, cm)."""
        n_b = self.dir_b(n_r)
        off = 100.0 * (dist_m + float(n_r @ (np.asarray(a_r, float) - self.B)) + float(n_b @ self.base_bench))
        return self.yk.Above(body, tuple(np.asarray(local, float)), tuple(n_b), off, w=w)


# ------------------------------------------------------------------------------------------ the grip
def curled_fingers(robot, q):
    """The middle, ring and pinky curled into the palm, out of the pinch's way."""
    k = robot.kin
    q = q.copy()
    for f in FINGERS3:
        q[k.jidx[f"{f}_MCP_FE"]] = 1.3
        q[k.jidx[f"{f}_PIP"]] = 1.5
        q[k.jidx[f"{f}_DIP"]] = 1.0
    q[k.jidx["pinky_CMC"]] = 0.2
    return q


def pinch_preshape(robot):
    k = robot.kin
    q = curled_fingers(robot, k.home())
    for n, v in (("thumb_CMC_FE", 1.0), ("thumb_MCP_FE", 0.4), ("thumb_IP", 0.3),
                 ("index_MCP_FE", 1.2), ("index_PIP", 0.3), ("index_DIP", 0.2)):
        q[k.jidx[n]] = v
    return q


SIDES = {"thumb": -1, "index": +1}         # the thumb on the robot's side of the keel (-y), the index beyond it


def contact_locals(robot, fk, R_pinch, keel):
    """Each fingertip's support point toward its layer (distal link frame, cm) for the pose fk."""
    k = robot.kin
    out = {}
    for d, side in SIDES.items():
        b = k.b(f"{d}_DP")
        toward = -robot.dir_b(R_pinch @ keel.normal(side))     # bench: from the finger toward its layer
        V = robot.tip_verts[d]
        out[d] = V[int(np.argmax(V @ (fk.R[b].T @ toward)))]
    return out


def grip_terms(robot, keel, R_p, p_p, locs, q_ref, fk, hand_tilt_deg=None, w_contact=1.0):
    """The hold pose's IK terms (see the module docstring)."""
    yk, k = robot.yk, robot.kin
    hand_tilt_deg = HAND_TILT_DEG if hand_tilt_deg is None else hand_tilt_deg
    T = []
    for d, side in SIDES.items():
        tgt = p_p + R_p @ keel.contact_target(side)
        T.append(yk.Point(f"{d}_DP", tuple(locs[d]), robot.to_b(tgt), w=w_contact))
        T.append(yk.Axis(f"{d}_DP", tuple(robot.pad_normal[d]), robot.dir_b(-(R_p @ keel.normal(side))), w=W_PAD))
    up = R_p[:, 2]
    # the hand under the keel, its long axis (wrist -> fingers) across the keel rising by HAND_TILT_DEG toward it,
    # the palm facing up and toward the robot (both preferences)
    g = np.radians(hand_tilt_deg)
    T.append(yk.Axis("hand_wrist", (0.0, 0.0, 1.0), robot.dir_b(R_p @ np.array([0.0, np.cos(g), np.sin(g)])), w=0.3))
    T.append(yk.Axis("hand_wrist", (1.0, 0.0, 0.0), robot.dir_b(R_p @ np.array([0.0, -np.sin(g), np.cos(g)])), w=0.5))
    bottom = p_p - up * PINCH_Z                                                        # on the keel's bottom edge
    for link, loc, mz in (("hand_C_MC", (0, 0, 0), 0.04), ("hand_C_MC", (0, 3, 6), 0.03), ("hand_C_MC", (0, -3, 6), 0.03),
                          ("middle_DP", (2.3, 0, 0), 0.015), ("ring_DP", (2.3, 0, 0), 0.015), ("pinky_DP", (2.3, 0, 0), 0.015),
                          ("middle_MP", (0, 0, 0), 0.02), ("ring_MP", (0, 0, 0), 0.02), ("pinky_MP", (0, 0, 0), 0.02),
                          ("middle_PP", (0, 0, 0), 0.02), ("ring_PP", (0, 0, 0), 0.02), ("pinky_PP", (0, 0, 0), 0.02)):
        T.append(robot.half_space(link, loc, -up, bottom, mz, w=2.0))
    T += jet_keep_out_terms(robot, fk)
    T.append(elbow_up_term(robot, fk))
    w = np.full(k.n_q, 0.03)
    w[:6] = 0.005
    T.append(yk.Posture(q_ref, w=w))
    return T


def jet_keep_out_terms(robot, fk, margin=0.003, per_link=4, outlet_x=OUTLET_X, keep_out=JET_KEEP_OUT):
    """One-sided terms keeping the arm's links (link3..link5: the ones that reach toward the hand) `keep_out` +
    margin from the jet's axis: on each link, the mesh vertices nearest the axis (x > outlet_x - 2 cm; the record's outlet by
    default, the rig's shifted one on request), the half-space tangent to the keep-out cylinder there (re-linearized at every
    outer iteration). `keep_out` is the radius (m; JET_KEEP_OUT, the throws' rule) or a callable of the vertex's x (S8 Task 8d,
    R32 (b): the dryer's arm keeps the plume's measured edge plus 0.05 m, pose_dryer_arm.PlumeEdge.keep_out)."""
    k = robot.kin
    T = []
    axis_pt = np.array([0.0, JET_Y, JET_Z])
    for name in ("link3", "link4", "link5"):
        b = k.b(name)
        v = robot.px.verts[b]
        X = robot.to_r(v @ fk.R[b].T + fk.p[b])
        r = np.hypot(X[:, 1] - JET_Y, X[:, 2] - JET_Z)
        r = np.where(X[:, 0] > outlet_x - 0.02, r, np.inf)
        for i in np.argsort(r)[:per_link]:
            ko = float(keep_out(X[i, 0])) if callable(keep_out) else float(keep_out)
            if not np.isfinite(r[i]) or r[i] > ko + 0.05:
                continue
            n = np.array([0.0, X[i, 1] - JET_Y, X[i, 2] - JET_Z]) / max(r[i], 1e-9)
            T.append(robot.half_space(b, v[i], n, axis_pt, ko + margin, w=2.0))
    return T


def elbow_up_term(robot, fk, rise=0.05):
    """The elbow (link3's origin) at least `rise` above the line from the shoulder (link2's origin) to the wrist,
    in the vertical plane through them (linearized at the current pose)."""
    k = robot.kin
    _, p = robot.link_poses(fk)
    sh, wr = p[k.b("link2")], p[k.b("hand_wrist")]
    d = wr - sh
    e = d / np.linalg.norm(d)
    n = np.array([0.0, 0.0, 1.0]) - e * e[2]          # up, made perpendicular to the shoulder -> wrist line
    n = n / np.linalg.norm(n)
    return robot.half_space("link3", (0.0, 0.0, 0.0), n, sh, rise, w=1.0)


def design_grip(robot, keel, R_p, p_p, starts, seed, log, hand_tilt_deg=None):
    """The hold pose: arm + thumb + index by multi-start least squares, then outer iterations that re-evaluate the
    contact points (the fingertips' closest points to their layers) and the one-sided terms' linearizations, the
    contacts weighted up so that they are met exactly; the middle, ring and pinky stay curled."""
    k = robot.kin
    q_ref = pinch_preshape(robot)
    q = q_ref.copy()
    for it in range(16):
        fk = k.fk(q)
        locs = contact_locals(robot, fk, R_p, keel)
        if it == 0:
            terms = grip_terms(robot, keel, R_p, p_p, locs, q_ref, fk, hand_tilt_deg)
            q = k.solve_multi(q, robot.pinch_vars, terms, n_starts=starts, seed=seed)[0].q
            continue
        terms = grip_terms(robot, keel, R_p, p_p, locs, q_ref, fk, hand_tilt_deg, w_contact=10.0)
        q_new = k.solve(q, robot.pinch_vars, terms).q
        step = float(np.abs(q_new - q).max())
        q = q_new
        if step < 1e-8 and all(np.array_equal(locs[d], v) for d, v in contact_locals(robot, k.fk(q), R_p, keel).items()):
            break
    fk = k.fk(q)
    locs = contact_locals(robot, fk, R_p, keel)
    sol = k.report(q, grip_terms(robot, keel, R_p, p_p, locs, q_ref, fk, hand_tilt_deg, w_contact=10.0), robot.pinch_vars)
    log(f"grip: {it + 1} outer iterations; contact error {sol.pos_err * 10:.4f} mm, pads/palm off by up to "
        f"{sol.axis_err:.1f} deg, one-sided violation {sol.hinge * 10:.3f} mm, joint margin {np.degrees(sol.limit_margin):.2f} deg")
    return q, locs, sol


# ----------------------------------------------------------------------------------------- tracking
def wrist_terms(robot, T_w, q_prev, w_post=1e-3):
    yk = robot.yk
    return [yk.Point("hand_wrist", (0.0, 0.0, 0.0), robot.to_b(T_w[:3, 3]), w=1.0),
            yk.Axis("hand_wrist", (1.0, 0.0, 0.0), robot.dir_b(T_w[:3, 0]), w=20.0),
            yk.Axis("hand_wrist", (0.0, 0.0, 1.0), robot.dir_b(T_w[:3, 2]), w=20.0),
            yk.Posture(q_prev, w=w_post)]


def solve_wrist(robot, q_prev, T_w):
    k = robot.kin
    sol = k.solve(q_prev, k.ARM, wrist_terms(robot, T_w, q_prev), max_nfev=400)
    return sol.q


def frame_T(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def open_hand(robot, keel, q_grip, T_p, locs, open_m=OPEN_M):
    """The thumb and index spread by open_m (each contact point open_m / 2 further from the keel), the arm fixed."""
    yk, k = robot.yk, robot.kin
    R_p, p_p = T_p[:3, :3], T_p[:3, 3]
    terms = []
    for d, side in SIDES.items():
        tgt = p_p + R_p @ keel.contact_target(side, spread=0.5 * open_m)
        terms.append(yk.Point(f"{d}_DP", tuple(locs[d]), robot.to_b(tgt), w=1.0))
    terms.append(yk.Posture(q_grip, w=0.01))
    return k.solve(q_grip, robot.thumb_vars + robot.index_vars, terms).q


def grip_of_motion(motion_path, side="right"):
    """The grip of an earlier motion at its hold (reuse_grip's reading of the file): (the joints at the hold, the wrist's pose in
    the pinch frame, the fingertips' contact points in the distal links' frames in cm, the hold's frame)."""
    with np.load(motion_path) as z:
        names = [str(n) for n in z["phase_names"]]
        f = int(z["phase_first_frame"][names.index("hold")])
        links = [str(n) for n in z["link_names"]]
        w_old = links.index(f"{side}_hand_wrist")
        q = np.array(z["joint_q"][f], float)
        T_grip = np.linalg.inv(frame_T(z["pinch_R"][f], z["pinch_p"][f])) @ frame_T(z["link_R"][f, w_old], z["link_p"][f, w_old])
        locs = {d: 100.0 * np.asarray(z["contact_local_m"][j], float) for j, d in enumerate(SIDES)}
    return q, T_grip, locs, f


def reuse_grip(robot, keel, R_p, p_p, motion_path, log, q_start=None):
    """The hold pose with the grip of an earlier motion (S5 Task 3 reuses S4's, asset/aero/throw_motion.npz): its hand joints,
    its fingertips' contact points and the wrist's pose in the pinch frame, taken at that motion's hold; only the 6 arm joints
    are solved for the new hold pose (from the old arm's joints, or from `q_start` when given: S8 Task 8a's placement study
    starts the arm with its first joint turned toward the hold from a base elsewhere), so the hand holds the keel exactly as it
    did there and the fingertips' clearances are the old ones. Returns what design_grip returns: (q, the contact points in the
    distal links' frames in cm, the solution's report of the hold pose's terms); SystemExit if the arm cannot put the wrist where
    the grip needs it (a wrist error above 1e-3 mm)."""
    k = robot.kin
    q, T_grip, locs, f = grip_of_motion(motion_path, robot.side)
    if q_start is not None:
        q = np.array(q_start, float)
    T_w = frame_T(R_p, p_p) @ T_grip
    q = solve_wrist(robot, q, T_w)
    Rw, pw = robot.link_poses(k.fk(q))
    w = k.b("hand_wrist")
    err = 1e3 * float(np.linalg.norm(pw[w] - T_w[:3, 3]))
    if err > 1e-3:
        raise SystemExit(f"the grip of {os.path.basename(motion_path)} cannot be held at the hold pose {p_p.tolist()} from the "
                         f"base {robot.B.tolist()}: the arm misses the wrist by {err:.3f} mm")
    sol = k.report(q, grip_terms(robot, keel, R_p, p_p, locs, pinch_preshape(robot), k.fk(q), None, w_contact=10.0),
                   robot.pinch_vars)
    log(f"grip: reused from {os.path.basename(motion_path)} (its hold frame {f}); the arm solved for the new hold pose, wrist "
        f"error {err:.2e} mm, joint margin {np.degrees(sol.limit_margin):.2f} deg")
    return q, locs, sol


def build_motion(robot, keel, sched, starts, seed, log, q_start=None):
    """Joint trajectory [F, 28]: the grip designed in the hold pose (S4) or reused from an earlier motion (the throw's
    `grip`; `q_start`, when given, is the arm's start for the hold's solve, reuse_grip), then every frame's arm by the wrist pose
    (pinch frame x grip), tracked outward from the hold (forward to the end, backward to home) so that the arm stays on the hold
    pose's branch; the hand rigid until t_r, then opening in joint space."""
    k = robot.kin
    th = sched.throw
    t = time_grid(th)
    F = len(t)
    R_hold, p_hold = sched.carry(sched.t_hold[0])[:2]
    if th.grip is None:
        q_hold, locs, grip_sol = design_grip(robot, keel, R_hold, p_hold, starts, seed, log)
    else:
        q_hold, locs, grip_sol = reuse_grip(robot, keel, R_hold, p_hold, os.path.join(ASSET, th.grip), log, q_start=q_start)
    Rw, pw = robot.link_poses(k.fk(q_hold))
    w = k.b("hand_wrist")
    T_grip = np.linalg.inv(frame_T(R_hold, p_hold)) @ frame_T(Rw[w], pw[w])     # the wrist in the pinch frame
    hand_grip = q_hold[6:].copy()
    R_r, p_r = sched.carry(th.t_release)[:2]
    hand_open = None

    def hand_at(tf, q_arm_like):
        nonlocal hand_open
        if tf <= th.t_release:
            return hand_grip
        if hand_open is None:
            q_rel = q_arm_like.copy()
            q_rel[6:] = hand_grip
            q_rel = solve_wrist(robot, q_rel, frame_T(R_r, p_r) @ T_grip)
            hand_open = open_hand(robot, keel, q_rel, frame_T(R_r, p_r), locs, th.open_m)[6:]
        a = minjerk((tf - th.t_release) / th.open_time)
        return (1.0 - a) * hand_grip + a * hand_open

    Q = np.zeros((F, k.n_q))
    f_hold = int(round(sched.t_hold[0] * FPS))
    Q[f_hold] = q_hold
    T_hold = frame_T(R_hold, p_hold) @ T_grip
    targets = {f_hold: T_hold}
    for f in list(range(f_hold + 1, F)) + list(range(f_hold - 1, -1, -1)):
        f_prev = f - 1 if f > f_hold else f + 1
        q = Q[f_prev].copy()
        q[6:] = hand_at(t[f], q)
        R_f, p_f = sched.hand(t[f])
        targets[f] = frame_T(R_f, p_f) @ T_grip
        if np.array_equal(targets[f], targets[f_prev]) and np.array_equal(q, Q[f_prev]):
            Q[f] = q                    # the same pose (the hold): still, not re-solved
        else:
            Q[f] = solve_wrist(robot, q, targets[f])
    return t, Q, T_grip, locs, grip_sol, hand_grip, hand_open


# ------------------------------------------------------------------------------------------ checks
def rot_err_deg(Ra, Rb):
    """Angle of Ra^T Rb (robust near zero)."""
    M = Ra.T @ Rb
    s = 0.5 * np.linalg.norm([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]])
    c = 0.5 * (np.trace(M) - 1.0)
    return float(np.degrees(np.arctan2(s, c)))


def dist_to_dryer(X, cyl=DRYER):
    """Distance from points to the dryer's solid cylinder (axis +x; `cyl` the record's by default, a throw's jet() on request)."""
    c = np.asarray(cyl["center"], float)
    h = 0.5 * cyl["length"]
    r = np.hypot(X[:, 1] - c[1], X[:, 2] - c[2]) - cyl["radius"]
    a = np.abs(X[:, 0] - c[0]) - h
    return np.where((r <= 0) & (a <= 0), np.maximum(r, a),
                    np.hypot(np.maximum(r, 0.0), np.maximum(a, 0.0)))


def evaluate(robot, keel, sched, t, Q, locs, T_grip):
    """Per-frame measurements of the motion on the meshes (the hand demo's visual meshes, as Task 3 bakes them)."""
    k = robot.kin
    F = len(t)
    t_release = sched.throw.t_release
    jet = sched.throw.jet()                      # the record's cylinder, or the rig's shifted one (R29): the keep-outs' threshold
    outlet_x = jet["outlet_x"]
    attached = t <= t_release + 1e-12
    plane = MeshDistance(keel.V, keel.F)
    strip = MeshDistance(keel.V, keel.strip_faces)
    lo_box, hi_box = keel.V.min(0) - 0.03, keel.V.max(0) + 0.03       # plane-frame prefilter
    w = k.b("hand_wrist")
    R_r, p_r, v_r, _ = sched.carry(t_release)
    out = dict(
        contact_p=np.zeros((F, 2, 3)), contact_target_p=np.full((F, 2, 3), np.nan),
        contact_err_mm=np.full((F, 2), np.nan), wrist_err_mm=np.zeros(F), wrist_err_deg=np.zeros(F),
        tip_strip_face_mm=np.full((F, 2), np.nan), hand_plane_face_mm=np.full(F, np.nan), hand_plane_link=[""] * F,
        tip_strip_frozen_mm=np.full((F, 2), np.nan), arm_axis_m=np.full(F, np.inf), arm_axis_link=[""] * F,
        hand_axis_m=np.full(F, np.inf), robot_min_z=np.zeros(F), dryer_m=np.zeros(F),
        arm_plane_face_mm=np.full(F, np.nan),
        margin=np.zeros(F), margin_joint=[""] * F, link_R=np.zeros((F, k.n_body, 3, 3)),
        link_p=np.zeros((F, k.n_body, 3)), pinch_R=np.zeros((F, 3, 3)), pinch_p=np.zeros((F, 3)))

    def plane_dist(X, R, p, mesh, cutoff):
        Xp = keel.to_plane(X, R, p)
        m = np.all((Xp > lo_box) & (Xp < hi_box), axis=1)
        d = np.full(len(X), float(cutoff))
        if m.any():
            d[m] = mesh.min_dist(Xp[m], cutoff)
        return d

    for f in range(F):
        fk = k.fk(Q[f])
        Rl, pl = robot.link_poses(fk)
        out["link_R"][f], out["link_p"][f] = Rl, pl
        R_f, p_f = sched.hand(t[f])
        out["pinch_R"][f], out["pinch_p"][f] = R_f, p_f
        Tw = frame_T(R_f, p_f) @ T_grip
        out["wrist_err_mm"][f] = 1e3 * np.linalg.norm(pl[w] - Tw[:3, 3])
        out["wrist_err_deg"][f] = rot_err_deg(Rl[w], Tw[:3, :3])
        for j, (d, side) in enumerate(SIDES.items()):
            b = k.b(f"{d}_DP")
            out["contact_p"][f, j] = Rl[b] @ (locs[d] / 100.0) + pl[b]
            if attached[f]:
                out["contact_target_p"][f, j] = p_f + R_f @ keel.contact_target(side)
                out["contact_err_mm"][f, j] = 1e3 * np.linalg.norm(out["contact_p"][f, j] - out["contact_target_p"][f, j])
        lim = np.minimum(Q[f] - k.lo, k.hi - Q[f])
        out["margin"][f] = lim.min()
        out["margin_joint"][f] = k.joint_names[int(np.argmin(lim))]
        Xa, _ = robot.posed(fk, robot.arm_links)
        for b in robot.arm_links:
            r, _ = jet_axis_distance(robot.to_r(robot.px.verts[b] @ fk.R[b].T + fk.p[b]), robot.faces[b], x0=outlet_x)
            if r < out["arm_axis_m"][f]:
                out["arm_axis_m"][f], out["arm_axis_link"][f] = r, k.names[b]
        Xh, own_h = robot.posed(fk, robot.hand_links)
        m = Xh[:, 0] > outlet_x
        if m.any():
            out["hand_axis_m"][f] = np.hypot(Xh[m, 1] - JET_Y, Xh[m, 2] - JET_Z).min()
        X_all = np.vstack([Xa, Xh])
        out["robot_min_z"][f] = X_all[:, 2].min()
        out["dryer_m"][f] = dist_to_dryer(X_all, jet).min()
        if attached[f]:
            for j, d in enumerate(("thumb", "index")):
                X, _ = robot.posed(fk, robot.tip_links[d])
                out["tip_strip_face_mm"][f, j] = 1e3 * (plane_dist(X, R_f, p_f, strip, 0.02).min() - keel.xi)
            dd = plane_dist(Xh, R_f, p_f, plane, 0.01) - keel.xi
            i = int(np.argmin(dd))
            out["hand_plane_face_mm"][f] = 1e3 * dd[i]
            out["hand_plane_link"][f] = k.names[own_h[i]]
            out["arm_plane_face_mm"][f] = 1e3 * (plane.min_over(keel.to_plane(Xa, R_f, p_f)) - keel.xi)
        else:
            for j, d in enumerate(("thumb", "index")):
                X, _ = robot.posed(fk, robot.tip_links[d])
                out["tip_strip_frozen_mm"][f, j] = 1e3 * (strip.min_dist_all(keel.to_plane(X, R_r, p_r)).min() - keel.xi)
    # the released plane in free fall (the shell-only validation's case, no air), the hand at 200 Hz between the
    # 50 Hz frames (linear interpolation of the joints, or of the hand's vertices as the scene plays them: the throw's
    # free_fall_interp)
    sub = []
    f_r = int(np.flatnonzero(attached)[-1])
    posed = {}

    def hand_vertices(f):
        if f not in posed:
            posed[f] = robot.posed(k.fk(Q[f]), robot.hand_links)
        return posed[f]

    for f in range(f_r, F - 1):
        for s in (0.0, 0.25, 0.5, 0.75):
            ts = t[f] + s / FPS
            if ts <= t_release:
                continue
            tau = ts - t_release
            p_plane = p_r + v_r * tau + 0.5 * G * tau * tau
            if sched.throw.free_fall_interp == "vertex":
                (X0, own_h), (X1, _) = hand_vertices(f), hand_vertices(f + 1)
                Xh = (1.0 - s) * X0 + s * X1
            else:
                q = (1.0 - s) * Q[f] + s * Q[f + 1]
                Xh, own_h = robot.posed(k.fk(q), robot.hand_links)
            dd = plane_dist(Xh, R_r, p_plane, plane, 0.02) - keel.xi
            i = int(np.argmin(dd))
            sub.append((float(ts), float(1e3 * dd[i]), k.names[own_h[i]]))
    out["free_fall"] = sub
    return out


def _version(dist):
    try:
        from importlib.metadata import version
        return version(dist)
    except Exception:
        return "?"


def thrust_acceleration(sched, n=2001):
    """The pinch frame's acceleration over the thrust, from the schedule's own polynomials: (tau [n], a [n, 3]) with x the
    quintic's second derivative and z the rise's: the rest-to-rest minimum jerk's (zero for S4), or the quintic's from rest to the
    release's vertical speed (a throw with an end elevation)."""
    T = sched.T_th
    tau = np.linspace(0.0, T, n)
    s = tau / T
    ax = poly(sched.c_th, tau, 2)
    if sched.c_th_z is None:
        az = sched.throw.thrust_dz * (60.0 * s - 180.0 * s * s + 120.0 * s ** 3) / T ** 2     # d2/dt2 of dz minjerk(tau / T)
    else:
        az = poly(sched.c_th_z, tau, 2)
    a = np.stack([ax, np.zeros(n), az], axis=1)
    return tau, (a if sched.Rz is None else a @ sched.Rz.T)       # turned with the throw's heading (S8 Task 7a)


def summarize(robot, keel, sched, t, Q, ev, grip_sol, hand_grip, hand_open, base, yaw):
    k = robot.kin
    th = sched.throw
    phases = phase_table(t, th)
    attached = t <= th.t_release + 1e-12

    def rng(a):
        a = np.asarray(a, float)
        a = a[np.isfinite(a)]
        return [float(a.min()), float(a.max())] if len(a) else None

    def arm_margin(sl):
        return float(np.degrees(np.minimum(Q[sl, :6] - k.lo[:6], k.hi[:6] - Q[sl, :6]).min()))

    per_phase = {}
    for name, a, b, f0, f1 in phases:
        if f0 < 0:
            continue
        sl = slice(f0, f1 + 1)
        row = dict(frames=[f0, f1], time_s=[a, b],
                   wrist_err_mm_max=float(ev["wrist_err_mm"][sl].max()),
                   wrist_err_deg_max=float(ev["wrist_err_deg"][sl].max()),
                   joint_margin_deg_min=float(np.degrees(ev["margin"][sl].min())),
                   joint_margin_joint=ev["margin_joint"][f0 + int(np.argmin(ev["margin"][sl]))],
                   arm_joint_margin_deg_min=arm_margin(sl),
                   arm_to_jet_axis_min_m=float(ev["arm_axis_m"][sl].min()),
                   hand_to_jet_axis_min_m=float(ev["hand_axis_m"][sl].min()))
        if attached[f1]:
            row.update(contact_err_mm_max=float(np.nanmax(ev["contact_err_mm"][sl])),
                       thumb_strip_face_mm=rng(ev["tip_strip_face_mm"][sl, 0]),
                       index_strip_face_mm=rng(ev["tip_strip_face_mm"][sl, 1]),
                       hand_plane_face_mm_min=float(np.nanmin(ev["hand_plane_face_mm"][sl])))
        else:
            row.update(thumb_strip_frozen_mm=rng(ev["tip_strip_frozen_mm"][sl, 0]),
                       index_strip_frozen_mm=rng(ev["tip_strip_frozen_mm"][sl, 1]))
        per_phase[name] = row
    vel = np.diff(Q, axis=0) * FPS
    acc = np.diff(Q, n=2, axis=0) * FPS * FPS
    late = t >= th.t_release + 0.2 - 1e-9
    ff = ev["free_fall"]
    i_ff = int(np.argmin([x[1] for x in ff]))
    f_last = int(np.flatnonzero(attached)[-1])
    v_fd = float(np.linalg.norm(ev["pinch_p"][f_last] - ev["pinch_p"][f_last - 1]) * FPS)
    i_axis = int(np.argmin(ev["arm_axis_m"]))
    i_hp = int(np.nanargmin(ev["hand_plane_face_mm"]))
    rep_ = dict(
        generator="tool/plane/gen_throw_motion.py",
        ik_path="yam_kin.ArmKin (tool/robot/yam_kin.py) over the Newton bench of tool/robot/robot_scene.py, on the "
                "CPU (newton %s, warp-lang %s)" % (_version("newton"), _version("warp-lang")),
        base=dict(position_m=[float(x) for x in base], yaw_deg=float(yaw), base_T=robot.base_T().tolist(),
                  pedestal_height_m=float(base[2] - FLOOR_Z), **({"block_h_m": float(th.block_h)} if th.block_h else {})),
        phases=[dict(name=n, start_s=a, end_s=b, first_frame=f0, last_frame=f1) for n, a, b, f0, f1 in phases],
        t_release=th.t_release, fps=FPS, frames=int(len(t)),
        hold_p=sched.hold.tolist(), home_p=sched.home.tolist(),
        thrust=dict(dx_m=th.thrust_dx, duration_s=sched.T_th, end_speed_m_s=th.end_speed, pitch_deg=th.pitch_deg,
                    peak_acceleration_m_s2=float(max(abs(poly(sched.c_th, tt, 2))
                                                     for tt in np.linspace(0.0, sched.T_th, 2001))),
                    profile="x: the quintic from rest to (dx, end speed, zero acceleration) over the thrust; "
                            "pitch: rest-to-rest minimum jerk (the plane leaves without spin)"),
        retract=dict(follow_time_s=th.follow_time, displacement_m=np.asarray(th.retract, float).tolist(),
                     drop_time_s=th.drop_time, x_time_s=sched.T_x, open_m=th.open_m, open_time_s=th.open_time,
                     profile="for %g s after t_r on the released plane's path (the release velocity under gravity) "
                             "while the thumb and index open (minimum jerk over %g s); then from that state x by the "
                             "quintic to rest %g m further in %g s (going on %.1f cm first), z by the quintic to rest "
                             "%g m further in %g s (ruling R14, Task 4 fix round 1)"
                             % (th.follow_time, th.open_time, th.retract[0], sched.T_x,
                                100 * max(poly(sched.c_rx, tt) for tt in np.linspace(0, sched.T_x, 400)),
                                th.retract[2], th.drop_time)),
        pinch=dict(pinch_z_m=PINCH_Z, clear_mid_surface_m=CLEAR, clear_face_m=CLEAR - keel.xi, xi_m=keel.xi,
                   d_hat_m=D_HAT, window_face_m=[CLEAR_FACE_MIN, CLEAR_FACE_MAX],
                   keel_half_opening_deg=float(np.degrees(keel.alpha)), pinch_in_plane_m=keel.pinch_in_plane.tolist(),
                   thumb_side="-y (the robot's side)", index_side="+y"),
        grip=dict(contact_err_mm=float(grip_sol.pos_err * 10.0),
                  axes_deg={kk: float(v) for kk, v in grip_sol.terms.items() if kk.startswith("axis")},
                  one_sided_violation_mm=float(grip_sol.hinge * 10.0),
                  hand_q=dict(zip(k.joint_names[6:], [float(x) for x in hand_grip])),
                  hand_q_open=dict(zip(k.joint_names[6:], [float(x) for x in hand_open]))),
        reach=dict(feasible=bool(ev["wrist_err_mm"].max() < 1e-2 and np.nanmax(ev["contact_err_mm"]) < 0.05),
                   wrist_err_mm_max=float(ev["wrist_err_mm"].max()), wrist_err_deg_max=float(ev["wrist_err_deg"].max()),
                   contact_err_mm_max=float(np.nanmax(ev["contact_err_mm"]))),
        per_phase=per_phase,
        fingertip_strip_face_mm_until_release=dict(thumb=rng(ev["tip_strip_face_mm"][:, 0]),
                                                   index=rng(ev["tip_strip_face_mm"][:, 1])),
        hand_plane_face_mm_min_until_release=float(ev["hand_plane_face_mm"][i_hp]),
        hand_plane_closest_link=ev["hand_plane_link"][i_hp],
        arm_plane_face_mm_min_until_release=float(np.nanmin(ev["arm_plane_face_mm"])),
        after_release=dict(
            fingertip_strip_frozen_mm_min_from_tr_plus_0p2=float(np.nanmin(ev["tip_strip_frozen_mm"][late])),
            free_fall_plane_hand_face_mm_min=float(ff[i_ff][1]), free_fall_min_at_s=float(ff[i_ff][0]),
            free_fall_min_link=ff[i_ff][2],
            note="frozen: the strip held at its release pose; free fall: the whole plane leaving with the release "
                 "velocity under gravity without air (the shell-only validation), the hand sampled at 200 Hz"),
        end_speed_m_s=dict(analytic=float(np.linalg.norm(sched.carry(th.t_release)[2])),
                           finite_difference_last_two_attached_frames=v_fd),
        joint_limits=dict(margin_deg_min=float(np.degrees(ev["margin"].min())),
                          joint=ev["margin_joint"][int(np.argmin(ev["margin"]))],
                          arm_margin_deg_min=arm_margin(slice(None)),
                          solver_margin_deg=float(np.degrees(0.02))),
        arm_to_jet_axis=dict(min_m=float(ev["arm_axis_m"][i_axis]), frame=i_axis, link=ev["arm_axis_link"][i_axis],
                             required_m=th.jet_keep_out, links=list(ARM_LINKS),
                             hand_min_m=float(ev["hand_axis_m"].min()),
                             note="min_m: the arm's mesh faces downstream of the outlet (x >= %g m, faces clipped "
                                  "there), exact; hand_min_m: the hand's mesh vertices" % th.jet()["outlet_x"]),
        joint_speed_max_rad_s=float(np.abs(vel).max()), arm_joint_speed_max_rad_s=float(np.abs(vel[:, :6]).max()),
        joint_acc_max_rad_s2=float(np.abs(acc).max()),
        robot_min_z_m=float(ev["robot_min_z"].min()), floor_z_m=FLOOR_Z,
        robot_dryer_min_m=float(ev["dryer_m"].min()))
    if th.name != "s4":              # S4's report stays what it was; another throw records its numbers
        tau, a3 = thrust_acceleration(sched)
        a_norm = np.linalg.norm(a3, axis=1)
        R_r, p_r, v_r, om_r = sched.carry(th.t_release)
        rep_["throw"] = dict(name=th.name, spec=th.to_dict(),
                             note="%s: the numbers this motion was generated with (gen_throw_motion.%s) and why "
                                  "(the comment above it)" % (TASK_OF.get(th.name, "S5 Task ?"), th.name.upper()))
        rep_["thrust"].update(
            dz_m=th.thrust_dz, peak_acceleration_3d_m_s2=float(a_norm.max()), peak_acceleration_3d_at_s=float(tau[int(np.argmax(a_norm))]),
            release_p_m=p_r.tolist(), release_v_m_s=v_r.tolist(), release_omega_rad_s=om_r.tolist(),
            profile=rep_["thrust"]["profile"] + (
                "; z: rest-to-rest minimum jerk over thrust_dz (the plane leaves with no vertical speed, horizontally)"
                if sched.c_th_z is None else
                "; z: the quintic from rest to (thrust_dz, end speed x sin(end elevation), zero acceleration) (the plane "
                "leaves along its nose)"))
        if sched.c_th_z is not None:             # a release along the nose: its direction against the plane's chord (the check's 2 deg)
            rep_["thrust"].update(                # the nose's elevation: the same at heading 0 (hypot(x, 0.0) is |x| exactly)
                release_pitch_deg=float(np.degrees(np.arctan2(R_r[2, 0], np.hypot(R_r[0, 0], R_r[1, 0])))),
                release_velocity_elevation_deg=float(np.degrees(np.arctan2(v_r[2], np.hypot(v_r[0], v_r[1])))),
                release_velocity_off_chord_deg=float(np.degrees(np.arccos(np.clip(v_r @ R_r[:, 0] / np.linalg.norm(v_r), -1.0, 1.0)))))
        if th.heading_deg:                        # S8 Task 7a: the throw turned about the hold's vertical; the heading as built
            rep_["thrust"].update(
                heading_deg=th.heading_deg,
                release_nose_heading_deg=float(np.degrees(np.arctan2(R_r[1, 0], R_r[0, 0]))),
                release_velocity_heading_deg=float(np.degrees(np.arctan2(v_r[1], v_r[0]))),
                heading_note="the throw's frame turned by heading_deg about the vertical through hold_p, from +x toward +y: the "
                             "nose and the release velocity point along that heading in the horizontal (gen_throw_motion.Schedule)")
        if th.jet_x_shift:                        # S8 Task 8a (R29): the jet shifted along its axis; the keep-outs measured against it
            jet = th.jet()
            rep_["jet"] = dict(shift_m=jet["shift"], center_m=list(jet["center"]), outlet_x_m=jet["outlet_x"], radius_m=jet["radius"],
                               length_m=jet["length"],
                               note="the jet's cylinder translated along its axis by shift_m (ruling R29 (a)); the arm's keep-out and "
                                    "the hand's sweep are measured downstream of this outlet, the dryer clearance against this "
                                    "cylinder; the throw's record itself is the scan's, unchanged")
    return rep_


def check(rep, throw=S4):
    """The requirements of S4 §2 and the Global Constraints, as refusals (`throw`: the numbers they are checked against)."""
    p = []
    if not rep["reach"]["feasible"]:
        p.append(f"the reach is not exact: wrist {rep['reach']['wrist_err_mm_max']:.3f} mm, contacts "
                 f"{rep['reach']['contact_err_mm_max']:.3f} mm")
    for d in ("thumb", "index"):
        lo, hi = rep["fingertip_strip_face_mm_until_release"][d]
        if lo < 1e3 * CLEAR_FACE_MIN or hi > 1e3 * CLEAR_FACE_MAX:
            p.append(f"{d} to the strip's faces {lo:.3f}..{hi:.3f} mm, outside "
                     f"[{1e3 * CLEAR_FACE_MIN:.1f}, {1e3 * CLEAR_FACE_MAX:.1f}]")
    if rep["hand_plane_face_mm_min_until_release"] < 1e3 * CLEAR_FACE_MIN:
        p.append(f"the hand comes within {rep['hand_plane_face_mm_min_until_release']:.3f} mm of the plane before t_r")
    if rep["after_release"]["fingertip_strip_frozen_mm_min_from_tr_plus_0p2"] <= 30.0:
        p.append("the fingertips are within 3 cm of the released strip after t_r + 0.2 s")
    if rep["after_release"]["free_fall_plane_hand_face_mm_min"] < 1e3 * CLEAR_FACE_MIN:
        p.append(f"the hand comes within {rep['after_release']['free_fall_plane_hand_face_mm_min']:.2f} mm of the "
                 f"free-falling plane")
    if abs(rep["end_speed_m_s"]["finite_difference_last_two_attached_frames"] - throw.end_speed) > 0.1 * throw.end_speed:
        p.append("the end speed is off by more than 10 %")
    if throw.peak_acc_max is not None:
        a = rep["thrust"].get("peak_acceleration_3d_m_s2", rep["thrust"]["peak_acceleration_m_s2"])
        if a > throw.peak_acc_max:
            p.append(f"the thrust's peak acceleration {a:.2f} m/s^2 is above {throw.peak_acc_max:g}")
    if throw.end_elevation_deg and rep["thrust"]["release_velocity_off_chord_deg"] > RELEASE_CHORD_TOL_DEG:
        p.append(f"the release velocity is {rep['thrust']['release_velocity_off_chord_deg']:.2f} deg off the plane's chord "
                 f"(the nose), more than {RELEASE_CHORD_TOL_DEG:g}")
    if rep["joint_limits"]["margin_deg_min"] < 0.0:
        p.append("a joint leaves its limits")
    if rep["arm_to_jet_axis"]["min_m"] < throw.jet_keep_out:
        p.append(f"the arm comes within {rep['arm_to_jet_axis']['min_m']:.3f} m of the jet's axis")
    if rep["robot_min_z_m"] < FLOOR_Z:
        p.append("the robot goes below the floor")
    if rep["robot_dryer_min_m"] < 0.01:
        p.append("the robot comes within 1 cm of the dryer")
    return p


def save(path_npz, path_json, robot, keel, sched, t, Q, ev, locs, base, yaw, rep):
    # the motion to path_npz, the report to path_json; a None path is skipped
    if path_json is not None:
        with open(path_json, "w") as f:
            json.dump(rep, f, indent=1)
            f.write("\n")
    if path_npz is None:
        return
    k = robot.kin
    th = sched.throw
    phases = phase_table(t, th)
    R_r, p_r, v_r, om_r = sched.carry(th.t_release)
    attached = t <= th.t_release + 1e-12
    plane_p = ev["pinch_p"] - np.einsum("fij,j->fi", ev["pinch_R"], keel.pinch_in_plane)
    extra = {} if th.name == "s4" else dict(throw_json=np.array(json.dumps(th.to_dict())))      # S4's file is what it was
    np.savez_compressed(
        path_npz,
        t=t, fps=np.float64(FPS), t_release=np.float64(th.t_release), attached=attached,
        phase_names=np.array([p[0] for p in phases]), phase_start_s=np.array([p[1] for p in phases]),
        phase_end_s=np.array([p[2] for p in phases]), phase_first_frame=np.array([p[3] for p in phases]),
        phase_last_frame=np.array([p[4] for p in phases]),
        joint_names=np.array(k.joint_names), joint_q=Q, joint_lower=k.lo, joint_upper=k.hi,
        link_names=np.array(robot.link_names), link_R=ev["link_R"], link_p=ev["link_p"],
        pinch_R=ev["pinch_R"], pinch_p=ev["pinch_p"], plane_R=ev["pinch_R"], plane_p=plane_p,
        release_R=R_r, release_p=p_r, release_v=v_r, release_omega=om_r,
        pinch_in_plane_m=keel.pinch_in_plane,
        contact_link=np.array([f"right_{d}_DP" for d in SIDES]),
        contact_local_m=np.array([locs[d] / 100.0 for d in SIDES]),
        contact_p=ev["contact_p"], contact_target_p=ev["contact_target_p"],
        base_p=np.asarray(base, float), base_yaw_deg=np.float64(yaw), base_T=robot.base_T(),
        home_p=sched.home, hold_p=sched.hold, clear_m=np.float64(CLEAR), d_hat=np.float64(D_HAT),
        xi=np.float64(keel.xi), **extra)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--throw", choices=sorted(THROWS), default="s4",
                    help="the throw: s4 (the default, asset/aero/throw_motion.npz), glide (S5 Task 3, the release at 2.8 m/s: "
                         "asset/aero/throw_motion_glide.npz) or glide2 (S5 Task 4b, the release along the nose from 25 cm above "
                         "the jet's axis, the arm on a block: asset/aero/throw_motion_glide2.npz) or glide3 (S5 Task 4c, the glide2 "
                         "throw 0.5 m to the +y side of the jet's axis: asset/aero/throw_motion_glide3.npz) or cross_h100 .. cross_h109 "
                         "(S8 Task 7a, the glide3 throw at the crossing scan's hold (1, 0.65, z_H) turned by a heading of 20 deg, the base "
                         "at (1.506, 0.430, z_H - 0.60) with the yaw 110: asset/aero/throw_motion_cross_<tag>.npz); the options below "
                         "default to its numbers")
    ap.add_argument("--base", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"),
                    help="the arm's base in the rig, m (default the throw's: S4 %s, glide %s, glide2 %s, glide3 %s)"
                    % (S4.base, GLIDE.base, GLIDE2.base, GLIDE3.base))
    ap.add_argument("--yaw", type=float, default=None,
                    help="the base's forward axis, deg from +x (default the throw's: 90, toward the jet's axis)")
    ap.add_argument("--home-offset", type=float, nargs=3, default=None, metavar=("DX", "DY", "DZ"),
                    help="home = the hold pose + this, m (default the throw's: S4 %s, glide %s, glide2 %s, glide3 %s)"
                    % (S4.home_offset, GLIDE.home_offset, GLIDE2.home_offset, GLIDE3.home_offset))
    ap.add_argument("--starts", type=int, default=16, help="multi-start count for the grip (default 16; unused when the throw "
                                                            "reuses a grip)")
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--out", default=None, help="the motion (default asset/aero/<the throw's file>, written only when "
                                                 "the checks pass; a path given here is written either way)")
    ap.add_argument("--report", default=None, help="the report (default asset/aero/<the throw's report>, written "
                                                    "only when the checks pass; a path given here is written either way)")
    a = ap.parse_args(argv)
    th = THROWS[a.throw]
    a.base = list(th.base) if a.base is None else a.base
    a.yaw = th.yaw_deg if a.yaw is None else a.yaw
    a.home_offset = list(th.home_offset) if a.home_offset is None else a.home_offset
    t0 = time.time()

    def log(msg):
        print(msg, flush=True)

    V, F, rec = load_plane()
    keel = Keel(V, F, rec)
    robot = Robot(a.base, a.yaw)
    sched = Schedule(np.asarray(th.hold_p, float) + np.asarray(a.home_offset, float), throw=th)
    t, Q, T_grip, locs, grip_sol, hand_grip, hand_open = build_motion(robot, keel, sched, a.starts, a.seed, log)
    ev = evaluate(robot, keel, sched, t, Q, locs, T_grip)
    rep = summarize(robot, keel, sched, t, Q, ev, grip_sol, hand_grip, hand_open, a.base, a.yaw)
    rep["problems"] = check(rep, th)
    ok = not rep["problems"]
    out = a.out if a.out is not None else (os.path.join(ASSET, th.motion_file) if ok else None)
    report = a.report if a.report is not None else (os.path.join(ASSET, th.report_file) if ok else None)
    save(out, report, robot, keel, sched, t, Q, ev, locs, a.base, a.yaw, rep)
    tips = rep["fingertip_strip_face_mm_until_release"]
    ar = rep["after_release"]
    log(f"{len(t)} frames at {FPS:g} Hz; reach: wrist error <= {rep['reach']['wrist_err_mm_max']:.1e} mm, contact "
        f"points <= {rep['reach']['contact_err_mm_max']:.4f} mm from their targets")
    log(f"fingertips to the strip's faces until t_r: thumb {tips['thumb'][0]:.3f}..{tips['thumb'][1]:.3f} mm, index "
        f"{tips['index'][0]:.3f}..{tips['index'][1]:.3f} mm; the hand to the plane >= "
        f"{rep['hand_plane_face_mm_min_until_release']:.2f} mm ({rep['hand_plane_closest_link']})")
    log(f"after the release: fingertips to the frozen strip >= {ar['fingertip_strip_frozen_mm_min_from_tr_plus_0p2']:.1f} "
        f"mm from t_r + 0.2 s; the hand to the free-falling plane >= {ar['free_fall_plane_hand_face_mm_min']:.2f} mm "
        f"(t = {ar['free_fall_min_at_s']:.3f} s, {ar['free_fall_min_link']})")
    log(f"end speed {rep['end_speed_m_s']['analytic']:.3f} m/s (finite difference "
        f"{rep['end_speed_m_s']['finite_difference_last_two_attached_frames']:.3f}); joint margin >= "
        f"{rep['joint_limits']['margin_deg_min']:.2f} deg ({rep['joint_limits']['joint']}), arm >= "
        f"{rep['joint_limits']['arm_margin_deg_min']:.1f} deg; the arm to the jet's axis >= "
        f"{rep['arm_to_jet_axis']['min_m']:.3f} m ({rep['arm_to_jet_axis']['link']}, frame {rep['arm_to_jet_axis']['frame']})")
    written = [p for p in (out, report) if p is not None]
    log(f"wrote {' and '.join(written) if written else 'nothing (the committed motion stays)'} in "
        f"{time.time() - t0:.0f} s")
    if not ok:
        log("PROBLEMS:\n  " + "\n  ".join(rep["problems"]))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
