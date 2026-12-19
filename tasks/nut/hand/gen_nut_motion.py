#!/usr/bin/env python
"""Screwing a nut down a bolt with the two Sharpa index fingers (IK only; new research script outside the repository, built on the
repository's tool/ik). The bolt stands on the table at (0, --bolt-y); the nut has four arms. The hands alternate: an index finger,
pointing down, drops into the gap behind an arm, pushes it clockwise (seen from above) through --stroke degrees about the bolt
axis, backs off, lifts and returns above the nut while the other hand's finger does the same on the opposite side.
Left hand: world angle 230 -> 130 deg (it pushes away from the robot); right hand: 50 -> -50 deg (it pulls toward the robot).
The fingertip follows the nut down by pitch x planned rotation. Nothing here moves the nut: it is a simulated body.

    python gen_nut_motion.py --out <dir> [--strokes 8]
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool"), os.path.dirname(HERE)]
import gen_harp_motion as G
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, hand_mirror_signs, exact_gap
from hand_points import minjerk, cruise
import nut_mesh as NM
import trimesh

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--fps", type=float, default=50.0)
ap.add_argument("--bolt-y", type=float, default=38.0); ap.add_argument("--z-nut", type=float, default=11.0, help="cm, bottom face of the nut at the start (rounded to a pitch)")
ap.add_argument("--strokes", type=int, default=8); ap.add_argument("--stroke", type=float, default=100.0, help="deg of fingertip travel per stroke")
ap.add_argument("--entry", type=float, default=230.0, help="world angle (deg) where the left finger drops in; the right hand's is this - 180")
ap.add_argument("--rho", type=float, default=4.1, help="cm from the bolt axis to the finger's centre line")
ap.add_argument("--tip-z", type=float, default=1.0, help="cm of the finger target above the nut's bottom face"); ap.add_argument("--lift", type=float, default=3.2)
ap.add_argument("--free", type=float, default=10.0, help="deg of free travel planned before the first contact")
ap.add_argument("--t-drop", type=float, default=0.3); ap.add_argument("--t-push", type=float, default=1.4); ap.add_argument("--t-back", type=float, default=0.12)
ap.add_argument("--back", type=float, default=6.0); ap.add_argument("--t-lift", type=float, default=0.3); ap.add_argument("--t-return", type=float, default=0.8)
ap.add_argument("--lead", type=float, default=0.6); ap.add_argument("--tail", type=float, default=1.0)
ap.add_argument("--tip-dir", type=float, nargs=3, default=[0.35, 0.0, -0.94]); ap.add_argument("--pad-dir", type=float, nargs=3, default=[0.0, -1.0, 0.0])
ap.add_argument("--entry-extra-left", type=float, default=6.0, help="deg the left finger drops in further back (its contact offset at the entry is larger), so both hands have about the same free travel")
ap.add_argument("--calib-cache", default=None, help="json of contact offsets from an earlier run with the same finger options (skips the slow mesh calibration)")
ap.add_argument("--centre", type=float, nargs=3, default=[2.0, -0.1, 0.0], help="the point of the index distal link that is steered (cm, link frame): its centre line near the tip")
a = ap.parse_args()
A = argparse.Namespace(w_tip=0.6, w_pad=0.6, w_shape=0.02, elbow_x=10.0, wrist_x=6.0, thumb_clear=0.0, table_gap=1.0, board_gap=0.0, curl_ready=0.1, curl_rest=1.5,
                       thumb=[1.3, 0.6, 0.6], starts=24, margin_deg=8.0, w_anchor=0.2, w_hold=0.2, tip_dir=a.tip_dir, pad_dir_vec=a.pad_dir)
G.FINGER_TIP = tuple(a.centre)                       # HarpHand steers this point of the playing finger's distal link
fps = a.fps; by = a.bolt_y; Pc = NM.P * 100
z_n0 = round(a.z_nut / Pc) * Pc
bench = YamSharpaBench(device="cpu", with_table=False)
signs = hand_mirror_signs(ArmKin(bench, "left"), ArmKin(bench, "right"))
hands = {"L": G.HarpHand(bench, "left", A, None), "R": G.HarpHand(bench, "right", A, None, signs)}
SG = {"L": -1.0, "R": +1.0}                           # the task-frame angle of the left hand decreases during a push, the right hand's increases
ENTRY = {"L": a.entry + a.entry_extra_left, "R": 360.0 - a.entry}
STROKE = {"L": a.stroke + a.entry_extra_left, "R": a.stroke}
CACHE = _sw.load_json(a.calib_cache) if a.calib_cache else None          # task frame of each hand (the right hand's is mirrored: world angle = 180 - task angle)
task_pt = lambda phi, z: np.array([a.rho * np.cos(np.radians(phi)), by + a.rho * np.sin(np.radians(phi)), z])
world_ang = lambda h, phi: phi if h == "L" else 180.0 - phi

# ---- nut and bolt geometry (cm) for the clearance checks and the contact calibration ------------------------------------------
Vn, Tn, _ = NM.nut_mesh(); Sn = NM.surface_tris(Tn)
nut0 = trimesh.Trimesh(Vn * 100, Sn, process=False)
RB_OUT = (NM.RB + NM.A) * 100; bolt_top = z_n0 + NM.NUT_H * 100 + 1.2


def nut_at(arm_deg, z_bottom):
    """The nut with an arm's centre line at world angle arm_deg (its mesh has arms at 0, 90, ...) and its bottom face at z_bottom."""
    c, s = np.cos(np.radians(arm_deg)), np.sin(np.radians(arm_deg)); Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return trimesh.Trimesh(nut0.vertices @ Rz.T + [0, by, z_bottom], nut0.faces, process=False)


HANDL = ("hand_C_MC", "thumb_", "index_", "middle_", "ring_", "pinky_")


def hand_points(hd, q, links=None, stride=1, arm=False):
    """World points (cm) of the hand links' meshes (the colliders of the simulation), or with arm=True of every OTHER link (the arm
    and the wrist, which are not colliders)."""
    k = hd.kin; fk = k.fk(q); out = []
    for b, v in hd.px.verts.items():
        n = k.names[b].split("/")[-1]
        if any(t in n for t in HANDL) == arm or (arm and b < k.b("link2")): continue
        if links is not None and not any(n.endswith(l) for l in links): continue
        out.append(v[::stride] @ fk.R[b].T + fk.p[b])
    return np.vstack(out)


TIPL = ("index_DP", "index_elastomer")


def contact_offset(hd, h, q, phi, z_bottom):
    """deg between the finger target's world angle and the centre of the arm ahead of it (clockwise) when the finger just touches it."""
    Pf = hand_points(hd, q, TIPL); w = world_ang(h, phi); lo, hi = 5.0, 45.0
    inside = lambda d: trimesh.proximity.signed_distance(nut_at(w - d, z_bottom), Pf).max() > 0.0
    if inside(hi) or not inside(lo): return np.nan
    for _ in range(12):
        mid = 0.5 * (lo + hi); lo, hi = (mid, hi) if inside(mid) else (lo, mid)
    return hi


# ---- key poses, calibration ---------------------------------------------------------------------------------------------------
q = {}; delta = {}
for h in "LR":
    hd = hands[h]
    if h == "R": hd.palm_axes = hands["L"].palm_axes
    mid = task_pt(180.0, z_n0 + a.tip_z)
    q[h] = hd.key_pose(mid, "%s hand, beside the nut" % h)
    P = hand_points(hd, q[h], TIPL); kk = hd.kin; fk = kk.fk(q[h]); b = kk.b("index_DP"); loc = (P - fk.p[b]) @ fk.R[b]
    sec = loc[np.abs(loc[:, 0] - a.centre[0]) < 0.4]
    print("  index distal link + pad, local frame: x %.2f..%.2f; section near the steered point: y %.2f..%.2f, z %.2f..%.2f cm; lowest point %.2f cm below the target" % (
        loc[:, 0].min(), loc[:, 0].max(), sec[:, 1].min(), sec[:, 1].max(), sec[:, 2].min(), sec[:, 2].max(), mid[2] - P[:, 2].min()))
    # contact offsets along the stroke
    ds = []; qq = q[h].copy(); phis = np.linspace(180.0, ENTRY[h], 6)
    for phi in phis:
        qq = hd.track(task_pt(phi, z_n0 + a.tip_z), qq.copy()); ds.append(np.interp(phi, *CACHE[h]) if CACHE else contact_offset(hd, h, qq, phi, z_n0))
    qe = qq.copy(); qq = q[h].copy(); phis2 = np.linspace(180.0, ENTRY[h] + SG[h] * STROKE[h], 6)[1:]
    for phi in phis2:
        qq = hd.track(task_pt(phi, z_n0 + a.tip_z), qq.copy()); ds.append(np.interp(phi, *CACHE[h]) if CACHE else contact_offset(hd, h, qq, phi, z_n0))
    order = np.argsort(np.r_[phis, phis2]); ds = np.array(ds)[order]; ph_ = np.r_[phis, phis2][order]; ok = np.isfinite(ds); ds = np.interp(ph_, ph_[ok], ds[ok]); delta[h] = (ph_, ds)
    print("  contact offset (deg) along the stroke, task angles %s: %s" % (np.round(delta[h][0]), np.round(delta[h][1], 1)))
    # go to the hover point above the entry
    for i in range(1, 41): qe = hd.track(task_pt(ENTRY[h], z_n0 + a.tip_z + a.lift * i / 40), qe.copy())
    q[h] = qe
dl = lambda h, phi: float(np.interp(phi, *delta[h]))

# ---- the plan: per frame and hand (task angle, height above the nut's bottom face, phase), and the nut's planned rotation --------
nd, npush, nb, nl, nr = (int(round(t * fps)) for t in (a.t_drop, a.t_push, a.t_back, a.t_lift, a.t_return))
n_lead = int(round(a.lead * fps)); F = n_lead + a.strokes * (nd + npush) + nb + nl + nr + int(round(a.tail * fps))
phi = {h: np.full(F, ENTRY[h]) for h in "LR"}; up = {h: np.full(F, a.lift) for h in "LR"}; phase = {h: ["hover"] * F for h in "LR"}; recs = []
for s in range(a.strokes):
    h = "LR"[s % 2]; f0 = n_lead + s * (nd + npush); e = ENTRY[h]; f = f0
    for i in range(1, nd + 1): up[h][f] = a.lift * (1 - minjerk(i / nd)); phase[h][f] = "drop_%d" % s; f += 1
    for i in range(1, npush + 1): phi[h][f] = e + SG[h] * STROKE[h] * cruise(i / npush); up[h][f] = 0.0; phase[h][f] = "push_%d" % s; f += 1
    for i in range(1, nb + 1): phi[h][f] = e + SG[h] * (STROKE[h] - a.back * minjerk(i / nb)); up[h][f] = 0.0; phase[h][f] = "back_%d" % s; f += 1
    for i in range(1, nl + 1): phi[h][f] = e + SG[h] * (STROKE[h] - a.back); up[h][f] = a.lift * minjerk(i / nl); phase[h][f] = "lift_%d" % s; f += 1
    for i in range(1, nr + 1): phi[h][f] = e + SG[h] * (STROKE[h] - a.back) * (1 - minjerk(i / nr)); phase[h][f] = "return_%d" % s; f += 1
    recs.append(dict(stroke=s, hand=h, f_drop=f0, f_push=f0 + nd, f_push_end=f0 + nd + npush, f_done=f))
# the arm ahead of the first stroke starts --free deg ahead of the first contact; the nut's planned clockwise rotation follows from the pushes
arm0 = ENTRY["L"] - a.free - dl("L", ENTRY["L"])          # world angle of the centre of the arm the first stroke pushes
rot = np.zeros(F); r = 0.0
for f in range(F):
    for h in "LR":
        if phase[h][f].startswith("push"):
            w = world_ang(h, phi[h][f]); arms = arm0 - r + 90.0 * np.arange(-8, 9); d = w - arms; ahead = d[d > 0].min()   # deg from the finger to the arm ahead (clockwise)
            if ahead < dl(h, phi[h][f]): r += dl(h, phi[h][f]) - ahead
    rot[f] = r
z_nut = z_n0 - Pc * rot / 360.0
psi0 = arm0 % 90.0; z_start = z_n0 + Pc * psi0 / 360.0   # the nut mesh turned by psi0 from the in-phase pose is psi0/360 pitches higher
z_nut_true0 = z_start                                  # (the plan measures the nut's height from its starting pose)
z_nut = z_start - Pc * rot / 360.0
print("plan: %d strokes, %d frames = %.1f s; planned nut rotation %.1f deg = %.2f turns, descent %.2f mm; nut starts turned %.1f deg, bottom at %.3f cm" % (
    a.strokes, F, F / fps, rot[-1], rot[-1] / 360, (z_nut[0] - z_nut[-1]) * 10, psi0, z_start))

# ---- tracking -----------------------------------------------------------------------------------------------------------------
Q = {"L": np.zeros((F, 28)), "R": np.zeros((F, 28))}; tgt = {h: np.zeros((F, 3)) for h in "LR"}; err = {h: np.zeros(F) for h in "LR"}
for h in "LR":
    hd = hands[h]; k = hd.kin; qq = q[h].copy()
    for f in range(F):
        T = task_pt(phi[h][f], z_nut[f] + a.tip_z + up[h][f]); qq = hd.track(T, qq.copy()); Q[h][f] = qq; tgt[h][f] = hd.world(T)
        err[h][f] = np.linalg.norm(k.fk(qq).point(k.b("index_DP"), G.FINGER_TIP) - hd.world(T))
    print("tracked", h, flush=True)
joint_q = np.zeros((F, 56)); joint_q[:, :28] = Q["L"]; joint_q[:, 28:] = Q["R"]

# ---- diagnostics: clearances by the meshes against the nut at its planned pose and the bolt --------------------------------------
kL, kR = hands["L"].kin, hands["R"].kin; pl, pr = hands["L"].px, hands["R"].px
table = np.full(F, np.nan); gap = np.full(F, np.nan); cl_tip = {h: np.full(F, np.nan) for h in "LR"}; cl_rest = {h: np.full(F, np.nan) for h in "LR"}; cl_bolt = {h: np.full(F, np.nan) for h in "LR"}
arm_axis = {h: np.full(F, np.nan) for h in "LR"}; arm_z = {h: np.full(F, np.nan) for h in "LR"}   # arm links: distance to the bolt axis segment, lowest point
seg_top = bolt_top
for f in range(0, F, 5):
    fl, fr = kL.fk(joint_q[f, :28]), kR.fk(joint_q[f, 28:]); table[f] = min(pl.exact_table(fl), pr.exact_table(fr))
    if f % 9 == 0:
        from scipy.spatial import cKDTree
        gap[f] = cKDTree(np.vstack([hand_points(hands["L"], Q["L"][f], None, 2), hand_points(hands["L"], Q["L"][f], None, 4, arm=True)])).query(
            np.vstack([hand_points(hands["R"], Q["R"][f], None, 2), hand_points(hands["R"], Q["R"][f], None, 4, arm=True)]))[0].min()
    nm = nut_at(arm0 - rot[f], z_nut[f])
    for h in "LR":
        Pt = hand_points(hands[h], Q[h][f], TIPL, 2); Pa = hand_points(hands[h], Q[h][f], None, 3)
        near = Pa[(np.hypot(Pa[:, 0], Pa[:, 1] - by) < 6.5) & (Pa[:, 2] < z_nut[f] + 4.5)]
        cl_tip[h][f] = -trimesh.proximity.signed_distance(nm, Pt).max()
        if len(near): cl_rest[h][f] = -trimesh.proximity.signed_distance(nm, near).max()
        Par = hand_points(hands[h], Q[h][f], None, 3, arm=True)
        dz_ = np.maximum(Par[:, 2] - seg_top, 0.0); arm_axis[h][f] = np.sqrt((Par[:, 0]) ** 2 + (Par[:, 1] - by) ** 2 + dz_ ** 2).min(); arm_z[h][f] = Par[:, 2].min()
        low = Pa[Pa[:, 2] < bolt_top]
        if len(low): cl_bolt[h][f] = (np.hypot(low[:, 0], low[:, 1] - by) - RB_OUT).min()
vel = np.abs(np.diff(joint_q, axis=0)) * fps
lo = np.concatenate([kL.lo, kR.lo]); hi = np.concatenate([kL.hi, kR.hi]); lim = np.minimum(joint_q - lo, hi - joint_q)
for h in "LR":
    cols = np.r_[0:6] if h == "L" else np.r_[28:34]; names = []
    for p in phase[h]:
        kd = p.split("_")[0]
        if kd not in names: names.append(kd)
    for kd in names:
        sel = np.array([p.split("_")[0] == kd for p in phase[h]]); sv = sel[1:]
        print("%s %-7s frames %4d  ik %.3f cm  table %5.1f cm  finger-nut %6.2f mm  hand-nut %6.2f mm  hand-bolt %6.2f mm  arm rate %.2f rad/s  arm margin %5.1f deg" % (
            h, kd, sel.sum(), err[h][sel].max(), np.nanmin(table[sel]), 10 * np.nanmin(cl_tip[h][sel]), 10 * np.nanmin(cl_rest[h][sel]) if np.isfinite(cl_rest[h][sel]).any() else np.nan,
            10 * np.nanmin(cl_bolt[h][sel]) if np.isfinite(cl_bolt[h][sel]).any() else np.nan, vel[sv][:, cols].max(), np.degrees(lim[sel][:, cols].min())))
for h in "LR":
    print("%s ARM links (not colliders: link meshes of the arm and wrist): closest to the bolt axis (0..bolt top) %.1f cm (nut arms reach %.1f cm, bolt %.1f cm); lowest arm point %.1f cm above the table" % (
        h, np.nanmin(arm_axis[h]), NM.R1 * 100, RB_OUT, np.nanmin(arm_z[h])))
print("lowest table clearance %.2f cm; smallest left-right gap (hands and arms from link2 on, mesh vertices) %.2f cm; peak joint rate %.2f rad/s" % (np.nanmin(table), np.nanmin(gap), vel.max()))

body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F):
    bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())


def runs(h):
    out = []; s0 = 0
    for f in range(1, F + 1):
        if f == F or phase[h][f] != phase[h][s0]: out.append(dict(name=phase[h][s0], start=s0, end=f - 1)); s0 = f
    return out


names = ["left_" + n for n in kL.joint_names] + ["right_" + n for n in kR.joint_names]; phL, phR = runs("L"), runs("R")
scene = dict(units="cm", nut=dict(bolt_xy=[0.0, by], z_nut_start=z_start, psi0_deg=psi0, bolt_top=bolt_top, pitch=Pc, strokes=recs, fps=fps, rho=a.rho,
                                  planned_rot_deg=rot.tolist(), planned_z_nut=z_nut.tolist(), arm0_deg=arm0),
             left_phases=phL, right_phases=phR, options=vars(a))
os.makedirs(a.out, exist_ok=True)
T7 = {h: np.c_[tgt[h], np.full((F, 3), np.nan), np.zeros(F)] for h in "LR"}
np.savez_compressed(os.path.join(a.out, "motion.npz"), joint_q=joint_q, fps=float(fps), phase_names=np.array([p["name"] for p in phL]),
                    phase_start=np.array([p["start"] for p in phL]), phase_end=np.array([p["end"] for p in phL]), joint_names=np.array(names),
                    body_q=body_q, body_names=np.array(bench.body_labels), target_left=T7["L"], target_right=T7["R"],
                    table_exact_cm=table, arm_gap_cm=gap, arm_gap_exact_cm=gap, thumb_finger_gap_cm=np.full(F, np.nan), scene=json.dumps(scene))
print("wrote", os.path.join(a.out, "motion.npz"))
