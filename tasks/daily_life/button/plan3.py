"""VERSION 3 (two-finger friction pinch of the button, no scripted hold; MIRRORED pass: the RIGHT rim leads, the left hand pinches the
trailing LEFT part). VERSION 2 (a real one-piece button, sewn): the button task's geometry and the planned motion, shared by the scene generator (synthetic handles), the IK generator and the analysis.
Lengths in cm, rig frame (z up, table z = 0). Scale: a 40 mm disc button (about 2x a coat button), 6 mm thick.

Layout (psi = 0): the panels hang in planes y = const, facing the robot. N = +y is "far" (away from the robot).
  panel A (near, y = YA): x from -3.0 to +1.5, its LEFT edge is prescribed (it rides the stud's planned rigid motion while the stud is held,
  i.e. the garment follows the button; afterwards it is the edge the pull test pulls); a round hole at (0, ZC) carries the stud.
  panel B (far,  y = YB): x from -2.5 to +4.5, 14 cm tall, anchored along its TOP and BOTTOM edges; a vertical slit of length SLIT at x = 0.
  button: ONE piece: a flat disc, D 40 x 6 mm (chamfered rim), with a thread shank on its near face: a 4 x 4 x 3.9 mm pillar bonded to the
  disc (same tet body, shared vertices), as the wound thread of a sewn button. It is sewn to panel A, 0.6 mm in front of the pillar, by 4
  tension-only cables (springs, rest length 1.2 mm) from the pillar's bottom corners to the cloth. The pillar is what the slit's lips bear on
  (springs do not collide: a spring-only thread, and a separate shank body tied by springs, both let panel B's cloth slip through the thread).
Goal: the disc entirely on the far side of panel B, the threads in the slit."""
import os
import numpy as np

ZC = 22.0; YB = 41.0; YA = 35.5      # v3: panel A and the button start 55 mm in front of panel B, so the open left thumb (it reaches 37 mm beyond the disc centre) is clear of panel B
DISC_R, DISC_T, DISC_CHAMFER = 2.0, 0.6, 0.14
SHANK, COLLAR, GAPA, HANDLE = 0.8, 0.3, 0.25, 3.0
SHANK_HALF, COLLAR_HALF, HANDLE_HALF_W, HANDLE_HALF_T = 0.4, 0.8, 0.8, 0.4
GAP_A = 0.45                                                    # panel A's plane starts this far behind the disc's near face
A_PANEL = DISC_T / 2 + GAP_A                                    # ... i.e. this far behind the disc's centre plane: 0.43
THREAD = 0.12; THREAD_K = 3000.0; HOLE_OFF = 0.2; SHANK_W = 0.4; SHANK_L = 0.39; SHANK_GAP = 0.0   # the thread shank: a soft 4 x 4 x 3.4 mm tet pillar 0.5 mm behind the disc                 # thread rest length (cm), stiffness (N/m), the 4 holes' offset from the centre (cm)
A_HANDLE0 = DISC_T / 2 + SHANK + 2 * COLLAR + GAPA              # the handle starts this far behind the disc's centre plane: 1.95
SLIT = 5.0
HOLE_R = 0.62
H_MESH = 0.25
A_X = (-0.5, 0.5); A_Z = (ZC - 3.5, ZC + 0.5)   # v3: panel A is a 10 x 40 mm strip hanging down from the thread; its BOTTOM edge is prescribed
B_X = (-4.5, 4.5); B_Z = (ZC - 7.0, ZC + 9.5)     # v2: 25 mm taller at the top, so the right index (z up to ZC + 7.2) is clear of the clamped top edge
PATCH = np.array([3.0, YB, ZC + 5.5]); PATCH_R = 0.6            # the right hand's pinch centre on panel B and the radius of the held cloth
PHI = 55.0                                                      # deg: the tilt of the stud's axis toward +x (the disc's left rim leads, far)
FPS = 50.0


def minjerk(a):
    a = np.clip(a, 0.0, 1.0); return a * a * a * (10.0 - 15.0 * a + 6.0 * a * a)


def cruise(a, ramp=0.15):
    a = float(np.clip(a, 0.0, 1.0)); v = 1.0 / (1.0 - ramp)
    if a < ramp: return 0.5 * v * a * a / ramp
    if a > 1.0 - ramp: return 1.0 - 0.5 * v * (1.0 - a) ** 2 / ramp
    return v * (a - 0.5 * ramp)


def make_plan(phi=PHI, m0=0.4, m1=1.6, speed=2.0, frac=0.58, push=0.5, pull=0.4, pull_y=1.5, pull_z=3.5, entry_x=1.0, slack=0.4, back=5.0,
              t_settle=0.6, t_tilt=1.0, t_open=0.5, t_back=0.8, t_repos=0.8, t_withdraw=0.8, t_rest=0.8, t_pull1=1.5, t_hold1=1.0, t_pull2=2.0, t_hold2=1.0, stop_after=None):
    """Per 50 fps frame: the PLANNED pose of the disc (centre, tilt phi; the pose the pinching hand is commanded to carry it through, and
    after the thumb opens the pose the pushing fingertip assumes), the right hand's patch centre, panel A's prescribed edge (centre of
    the strip's bottom edge), the phases, f_open (the left thumb starts to open) and f_release (the right hand lets go).
    Mirrored pass: the axis turns toward -x (phi < 0), the RIGHT rim leads along e = (cos, sin, 0)."""
    ph = np.radians(phi); e = np.array([np.cos(ph), np.sin(ph), 0.0]); Nf = np.array([0, 1.0, 0])
    global PATCH
    PATCH = np.array([float(os.environ.get('BTN_PATCH_X', 3.0)), YB, ZC + 5.5])        # the cloth hold on panel B (default: right of the slit; -3: left, the entry side of the mirrored pass)
    S0 = np.array([0.0, YB, ZC]); c_rest = np.array([0.0, YA + A_PANEL, ZC]); EX = np.array([-entry_x, 0.0, 0.0])
    c0 = S0 + EX - (DISC_R + m0) * e; S = 2 * DISC_R + m0 + m1; s_stop = m0 + frac * 2 * DISC_R
    segs = [("settle", t_settle), ("tilt", t_tilt), ("pass", s_stop / speed), ("open", t_open), ("back", t_back), ("repos", t_repos), ("push", (S - s_stop) / speed),
            ("withdraw", t_withdraw), ("rest", t_rest), ("pull_1", t_pull1), ("hold_1", t_hold1), ("pull_2", t_pull2), ("hold_2", t_hold2)]
    if stop_after: segs = segs[:[n for n, _ in segs].index(stop_after) + 1]
    path = lambda s_: c0 + s_ * e - minjerk((s_ / S - 0.35) / 0.45) * EX
    C = [c_rest.copy()]; PHIs = [0.0]; P = [PATCH.copy()]; AO = [np.zeros(3)]; phases = []; f_open = f_release = None
    for nm, T in segs:
        n = int(round(T * FPS)); phases.append(dict(name=nm, start=len(C), end=len(C) + n - 1))
        if nm == "open": f_open = len(C)
        if nm == "withdraw": f_release = len(C)
        for i in range(n):
            u = (i + 1) / n; c, p_, pa, ao = C[-1].copy(), PHIs[-1], P[-1].copy(), AO[-1].copy()
            if nm == "tilt": c = c_rest + minjerk(u) * (c0 - c_rest); p_ = -phi * minjerk(u); pa = PATCH + push * minjerk(u) * Nf
            elif nm == "pass": c = path(cruise(u) * s_stop)
            elif nm == "push": c = path(s_stop + cruise(u) * (S - s_stop)); pa = PATCH + (push - (push + pull) * minjerk(u)) * Nf
            elif nm == "withdraw": pa = PATCH - pull * (1 - minjerk(u)) * Nf
            elif nm == "pull_1": ao = np.array([0, -pull_y * minjerk(u), 0])
            elif nm == "pull_2": ao = np.array([0, -pull_y, -pull_z * minjerk(u)])
            C.append(c); PHIs.append(p_); P.append(pa); AO.append(ao)
    phases[0]["start"] = 0; F = len(C)
    C = np.array(C); PHIs = np.array(PHIs)
    # panel A's prescribed edge: under the planned centre, never beyond 8 mm in front of panel B, `slack` above its rest height
    edge = np.c_[C[:, 0], np.minimum(C[:, 1] - A_PANEL, YB - 0.8), np.full(F, A_Z[0]) + slack * minjerk(np.arange(F) / 25.0)] + np.array(AO)
    if f_release is not None:                    # after the push the button is free: the edge goes back under the slit
        for f in range(f_release, F):
            u = minjerk((f - f_release + 1) / (phases[[p["name"] for p in phases].index("withdraw")]["end"] - f_release + 1))
            edge[f, 0] = C[f_release - 1, 0] * (1 - u)
    return dict(center=C, phi=PHIs, patch=np.array(P), a_edge=edge, phases=phases, f_open=f_open if f_open is not None else F, f_release=f_release if f_release is not None else F,
                f_fix_end=25, e=e, c0=c0, S=S, s_stop=s_stop,
                params=dict(phi=phi, m0=m0, m1=m1, speed=speed, frac=frac, push=push, pull=pull, pull_y=pull_y, pull_z=pull_z, entry_x=entry_x, slack=slack, back=back))


def Rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def stud_T(center, phi_deg):
    """4x4 world pose of the stud frame, columns W, A, T: the axis A is +y turned by phi toward +x; T = +z (the thumb on top)."""
    A = Rz(-phi_deg) @ np.array([0, 1.0, 0]); T = np.array([0, 0, 1.0]); W = np.cross(A, T)      # phi < 0 (v3): A turns toward -x and W = the leading direction e
    M = np.eye(4); M[:3, :3] = np.c_[W, A, T]; M[:3, 3] = center; return M


def patch_T(center):
    """4x4 world pose of the patch frame, columns right (+x), up (+z), toward the robot (-y)."""
    M = np.eye(4); M[:3, :3] = np.c_[[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]]; M[:3, 3] = center; return M
