#!/usr/bin/env python
"""The rig's placement study (S8 Task 8a; doc/aero-s8-jet-cross.md sec. 6, ruling R26): where the thrower's base can stand so that
the three rig throws (gen_throw_motion.rig_throw: the crossing scan's throw, the hold H = (1.00, 0.65, z_H) turned by the heading
20 deg, at z_H 0.93, 0.97 and 1.00) all solve from it, and whether the dryer's arm, 0.5334 m away along a base line parallel to a
table edge with both bases facing the same way (the hand demo's bench, tool/robot/robot_scene.py), reaches the x1.6 dryer's
handle (asset/aero/dryer_rig.json) with S5's clearances. Nothing is relaxed: a placement either meets every rule or is a miss, and
the record says by how much.

    uv run --project tool/plane --group robot python tool/plane/rig_placement_study.py
        # -> asset/aero/rig_placement_study.json (the record), handoff/s8/rig-placement-study.md (the report)

The thrower (the right arm). The base is scanned over x 0.70-1.80 m and y 0.20-0.95 m in steps of 0.05 m (the table's region
and a margin beyond it: the table may move or grow, R26), at z 0.40 (on the table: the base mesh's underside is the table's top,
0.4063 m) and on blocks of 0.05 and 0.10 m, with the yaw of each facing (+y 90, -y -90, +x 0, -x 180: the facing is perpendicular
to the base line and the arm's first joint carries the rest). A candidate whose wrist targets (the pinch frame times S4's grip,
the same for every base) lie farther than REACH_M from the shoulder at any frame cannot be reached and is not solved. The others
are solved as gen_throw_motion builds a throw (reuse_grip and the frame-by-frame wrist tracking, the hold's start the cross_h100
motion's joints with the first joint turned toward the hold; random restarts if that start misses), and measured frame by frame:
the wrist error, the arm's joint margin, the elbow above the shoulder-wrist line, the arm links' distance from the jet's axis
downstream of the outlet until the release and after it, the hand's after it (recorded, R23), the arm and hand from the x1.6
dryer's mesh, the arm beyond link1 above the table. Feasible: the wrist within 1e-2 mm at every frame, the arm margin >= 10 deg,
the elbow up, the arm >= 0.10 m from the axis until t_r (the cross throws' keep-out), the arm and hand >= 0.10 m from the dryer's
mesh, the arm beyond link1 >= 0.02 m above the table; all three throws.

The dryer's arm (the left arm). For each feasible thrower candidate and each order of the pair (the left base SPACING before or
after the thrower along the base line) the left arm stands at that base with the same facing, on the table, and pose_dryer_arm's
scan (the rod-grasp template at ROD_RADIUS_RIG, the wrist frames of (ysign, roll, slide) with the slides of the longer handle, the
stout root scaled) looks for a grasp that reaches the wrist exactly (1 mm, 0.5 deg) with S5's clearances: the arm >= 8 mm from the
dryer's mesh, the links >= 0.16 m from the jet's axis downstream of the outlet, >= 0.11 m from the right arm's whole path (the
three throws' link meshes sampled, the frames interpolated), the links beyond link1 above the table. A left base whose every wrist
frame lies beyond REACH_M of the shoulder is a miss by that distance without a solve.

The choice (R26): among the placements that meet everything, the one with the largest smallest joint margin (the three throws' arm
margins and the left arm's). If none does, the record names the nearest miss (the left arm's smallest wrist miss over the
pairings, and which clearances fail at the thrower-feasible candidates) and measures the smallest change that would make it:
the spacing at which the pair first reaches (the left base moved outward along the line from the best thrower candidate), and
the block under the left base at the rig's spacing. The controller rules; nothing here is a scene.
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
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import bake_hand  # noqa: E402
import gen_throw_motion as gtm  # noqa: E402
import pose_dryer_arm as pda  # noqa: E402

ASSET = gtm.ASSET
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT_JSON = os.path.join(ASSET, "rig_placement_study.json")
OUT_MD = os.path.join(ROOT, "handoff", "s8", "rig-placement-study.md")
DRYER_RIG_OBJ = os.path.join(ASSET, "dryer_rig.obj")
DRYER_RIG_JSON = os.path.join(ASSET, "dryer_rig.json")
START_MOTION = os.path.join(ASSET, "throw_motion_cross_h100.npz")     # the hold's start: its joints, the first turned toward the hold

SPACING = 0.5334                   # m: the rig's base pitch (tool/robot/robot_scene.py RIG_BASE_X_CM x 2)
TABLE_BASE_Z = 0.40                # m: the base on the table (the base mesh's underside at 0.4063, the table's top)
TABLE_TOP_Z = pda.TABLE_TOP_Z      # 0.4063
GRID_X = tuple(round(x, 2) for x in np.arange(0.70, 1.80 + 1e-9, 0.05))
GRID_Y = tuple(round(y, 2) for y in np.arange(0.20, 0.95 + 1e-9, 0.05))
BLOCKS = (0.0, 0.05, 0.10)         # m: the thrower's base on the table or on a block (R26: at most 0.15)
FACINGS = {"+y": 90.0, "-y": -90.0, "+x": 0.0, "-x": 180.0}    # the facing -> the yaw; +-y: the base line along x, +-x: along y
SOLVE_YAW = 90.0                   # the throws are solved at this yaw; the other facings turn the first joint by the difference
                                   # (Thrower.at_facing: the same poses, the margin recomputed; a yaw and the first joint are one)
ORDERS = (-1, +1)                  # the left base SPACING before (-) or after (+) the thrower along the base line
REACH_M = pda.REACH_M              # 0.64 m: the wrist from the shoulder
MIN_ARM_MARGIN_DEG = 10.0          # R26
WRIST_EXACT_MM = 1e-2              # gen_throw_motion's reach.feasible
KEEP_OUT_AXIS = gtm.CROSS_JET_KEEP_OUT          # 0.10 m: the arm links from the jet's axis until the release
KEEP_OUT_DRYER = bake_hand.RIGHT_DRYER_KEEP_OUT  # 0.10 m: the right arm and hand from the dryer's mesh
ABOVE_TABLE = bake_hand.RIGHT_TABLE_MIN          # 0.02 m: the arm beyond link1 above the table's top
ELBOW_MIN = 0.0                    # m: the elbow above the shoulder-wrist line (the tool's own branch preference)
N_RANDOM_STARTS = 6
ARM_STRIDE, HAND_STRIDE = 4, 8     # the links' vertices subsampled for the scan's clearances (the hand has 121k vertices, link2 and
                                   # link3 15k each): the tool's evaluate measures the chosen base's faces exactly
DRYER_SAMPLE = 0.005               # m: the x1.6 dryer's surface sampled this finely for the scan's distance (within it of the exact one)
RIG_ROLLS = tuple(float(r) for r in np.arange(-60.0, 61.0, 10.0))   # deg: the hand rolled about the handle (the committed scan's -40..30)
ROD_RADIUS_RIG = 0.014             # m: the x1.6 handle's slim part is 10-14 mm in radius (the fitted dryer's 6.5-9: a 9 mm rod)
RIG_SLIDES = (0.015, 0.025, 0.035, 0.045, 0.055, 0.065)      # m: the longer handle (0.142 m; the fitted dryer's 0.089)
STOUT_RADIUS_RIG = pda.STOUT_RADIUS * 1.6                     # 0.0192 m: the stout root at the new size
LEFT_BLOCKS = (0.05, 0.10, 0.15)   # m: the "what would make it" variants: the left base raised
SPACINGS = tuple(round(s, 3) for s in np.arange(0.55, 1.101, 0.05))   # m: ... or the pair wider
REFINE_STEP, REFINE_SPAN = 0.02, 0.06   # m: the fine grid around the thrower's feasible coarse points (R26: the window is narrow)
FREE_X = tuple(round(x, 2) for x in np.arange(0.30, 1.30 + 1e-9, 0.05))   # m: the dryer's arm's base scanned freely (the "what would
FREE_Y = tuple(round(y, 2) for y in np.arange(0.30, 0.95 + 1e-9, 0.05))   # make it" of a pair off the rig's line: where it CAN stand)


def rz(deg):
    return gtm.rot_z(np.radians(deg))


# ----------------------------------------------------------------------------------------------- the thrower
class Thrower:
    """The right arm, moved over the candidates; the three throws' schedules and wrist targets (base-independent)."""

    def __init__(self, log):
        V, F, rec = gtm.load_plane()
        self.keel = gtm.Keel(V, F, rec)
        self.robot = gtm.Robot(gtm.CROSS_H100.base, gtm.CROSS_H100.yaw_deg)
        self.k = self.robot.kin
        q_ref, self.T_grip, _, _ = gtm.grip_of_motion(os.path.join(ASSET, gtm.CROSS_H100.grip))
        with np.load(START_MOTION) as z:
            names = [str(n) for n in z["phase_names"]]
            self.q_start = np.array(z["joint_q"][int(z["phase_first_frame"][names.index("hold")])], float)
        self.start_base, self.start_yaw = np.asarray(gtm.CROSS_H100.base, float), gtm.CROSS_H100.yaw_deg
        Vd, Fd = bake_hand.read_obj(DRYER_RIG_OBJ)
        with open(DRYER_RIG_JSON) as f:
            Vd = np.asarray(Vd, float) - np.array([float(json.load(f)["air_cylinder"].get("jet_shift_m", 0.0)), 0.0, 0.0])
        from scipy.spatial import cKDTree
        self.dryer_tree = cKDTree(bake_hand.sample_faces(Vd[Fd], DRYER_SAMPLE)[0])    # the mesh's surface sampled: the scan's distance
        self.throws = {}
        for tag, z_h in gtm.RIG_Z_H.items():
            th = gtm.rig_throw(tag, z_h, (0.0, 0.0, TABLE_BASE_Z), 90.0)
            sched = gtm.Schedule(np.asarray(th.hold_p) + np.asarray(th.home_offset), throw=th)
            t = gtm.time_grid(th)
            W = np.array([(gtm.frame_T(*sched.hand(float(tt))) @ self.T_grip)[:3, 3] for tt in t])
            self.throws[tag] = dict(z_h=z_h, sched=sched, t=t, wrist=W)
        self.shoulder_z = float(self.robot.link_poses(self.k.fk(self.k.home()))[1][self.k.b("link2")][2] - self.robot.B[2])
        log(f"the thrower: {len(self.throws)} throws, the shoulder {self.shoulder_z:.4f} m above the base, the grip of "
            f"{gtm.CROSS_H100.grip}, the start {os.path.basename(START_MOTION)}'s hold joints")

    def move(self, base, yaw_deg):
        r = self.robot
        r.B = np.asarray(base, float)
        r.yaw = float(yaw_deg)
        r.R = rz(r.yaw) @ r.R_base_bench.T

    def reach_margin(self, base):
        """How far inside REACH_M the farthest wrist target of the three throws is from the shoulder (negative: beyond reach)."""
        s = np.asarray(base, float) + [0.0, 0.0, self.shoulder_z]
        d = max(float(np.linalg.norm(th["wrist"] - s, axis=1).max()) for th in self.throws.values())
        return REACH_M - d

    def bearing(self, base, yaw_deg, hold):
        R = rz(yaw_deg) @ self.robot.R_base_bench.T
        d = R.T @ (np.asarray(hold, float) - np.asarray(base, float))
        return float(np.arctan2(d[1], d[0]))

    def starts(self, th, seed):
        """The hold's starts: the cross_h100 motion's hold joints with the first joint turned by the bearing's change, then random."""
        q = self.q_start.copy()
        q[0] += self.bearing(self.robot.B, self.robot.yaw, th.hold_p) - self.bearing(self.start_base, self.start_yaw, gtm.CROSS_H100.hold_p)
        q[0] = (q[0] + np.pi) % (2 * np.pi) - np.pi
        yield np.clip(q, self.k.lo + 0.03, self.k.hi - 0.03)
        rng = np.random.default_rng(seed)
        for _ in range(N_RANDOM_STARTS):
            q = self.q_start.copy()
            q[:6] = rng.uniform(self.k.lo[:6] + 0.05, self.k.hi[:6] - 0.05)
            yield q

    def measure_joints(self, th, sched, t, Q):
        """The motion's joint-space numbers, frame by frame: the wrist error, the arm's margin, the elbow's rise, the speeds, and the
        link poses (for the geometry and the left arm's clearance)."""
        k, r = self.k, self.robot
        w, sh, el = k.b("hand_wrist"), k.b("link2"), k.b("link3")
        F = len(t)
        wrist = np.zeros(F)
        margin = np.zeros(F)
        elbow = np.zeros(F)
        link_R = np.zeros((F, k.n_body, 3, 3))
        link_p = np.zeros((F, k.n_body, 3))
        fks = []
        for f in range(F):
            fk = k.fk(Q[f])
            fks.append(fk)
            Rl, pl = r.link_poses(fk)
            link_R[f], link_p[f] = Rl, pl
            Tw = gtm.frame_T(*sched.hand(float(t[f]))) @ self.T_grip
            wrist[f] = 1e3 * np.linalg.norm(pl[w] - Tw[:3, 3])
            margin[f] = np.degrees(np.minimum(Q[f, :6] - k.lo[:6], k.hi[:6] - Q[f, :6]).min())
            d = pl[w] - pl[sh]
            e = d / np.linalg.norm(d)
            n = np.array([0.0, 0.0, 1.0]) - e * e[2]
            elbow[f] = n / np.linalg.norm(n) @ (pl[el] - pl[sh])
        vel = np.abs(np.diff(Q[:, :6], axis=0) * gtm.FPS).max()
        i_m = int(np.argmin(margin))
        out = dict(
            wrist_err_mm_max=float(wrist.max()), arm_margin_deg_min=float(margin[i_m]), arm_margin_frame=i_m,
            arm_margin_joint=k.joint_names[int(np.argmin(np.minimum(Q[i_m, :6] - k.lo[:6], k.hi[:6] - Q[i_m, :6])))],
            arm_margin_per_joint_deg=[float(x) for x in np.degrees(np.minimum(Q[:, :6] - k.lo[:6], k.hi[:6] - Q[:, :6]).min(0))],
            first_joint_range_deg=[float(np.degrees(Q[:, 0].min())), float(np.degrees(Q[:, 0].max()))],
            elbow_rise_m_min=float(elbow.min()), arm_joint_speed_max_rad_s=float(vel))
        return out, fks, dict(link_names=self.robot.link_names, link_R=link_R, link_p=link_p)

    def at_facing(self, m, yaw_from, yaw_to):
        """The same motion with the base turned from yaw_from to yaw_to: the first joint turns by the difference (its axis is the
        base's vertical) and every other joint, the link poses and the clearances stay; the margin is recomputed (None when the
        first joint would leave its limits: that facing cannot reach the same poses)."""
        k = self.k
        out = dict(m)
        if m.get("arm_margin_deg_min") is None:
            out["yaw_deg"] = yaw_to
            return out
        shift = np.radians(((yaw_to - yaw_from + 180.0) % 360.0) - 180.0)       # the turn in (-180, 180]
        q1_0 = np.radians(np.asarray(m["first_joint_range_deg"]))
        # the first joint turned by -shift, or by that plus or minus a full turn: the one inside its limits with the most room
        q1, m1 = None, -np.inf
        for extra in (0.0, 2.0 * np.pi, -2.0 * np.pi):
            cand = q1_0 - shift + extra
            mm = float(np.degrees(min(cand[0] - k.lo[0], k.hi[0] - cand[1])))
            if mm > m1:
                q1, m1 = cand, mm
        per = list(m["arm_margin_per_joint_deg"])
        per[0] = m1
        out.update(yaw_deg=yaw_to, first_joint_range_deg=[float(np.degrees(q1[0])), float(np.degrees(q1[1]))],
                   arm_margin_per_joint_deg=per, arm_margin_deg_min=float(min(per)),
                   arm_margin_joint=k.joint_names[int(np.argmin(per))])
        if m1 < 0.0:
            out["note"] = "the first joint would be %.1f deg outside its limits at this facing" % -m1
        return self.judge(out)

    def measure_geometry(self, th, t, fks, out):
        """The motion's clearances on the links' vertices, subsampled (the scan's measure: the arm links' distance from the jet's
        axis downstream of the outlet until and after the release, the hand's, the arm and hand from the x1.6 dryer's mesh, the arm
        beyond link1 above the table). The vertices' distance from the axis bounds the faces' from above by at most a mesh edge
        (millimetres); the tool's evaluate measures the faces exactly for the chosen base."""
        k, r = self.k, self.robot
        F = len(t)
        att = t <= th.t_release + 1e-12
        arm_axis = np.full(F, np.inf)
        hand_axis = np.full(F, np.inf)
        dv = np.zeros(F)
        above = np.zeros(F)
        beyond = [b for b in r.arm_links if k.names[b] not in ("base", "link1")]
        pts = []
        frames = []
        for f in range(F):
            fk = fks[f]
            Xa, own = r.posed(fk, r.arm_links, stride=ARM_STRIDE)
            Xh, _ = r.posed(fk, r.hand_links, stride=HAND_STRIDE)
            frames.append((Xa[np.isin(own, beyond)], Xh, np.vstack([Xa, Xh])))
            for X, store in ((Xa[np.isin(own, beyond)], arm_axis), (Xh, hand_axis)):
                m = X[:, 0] > gtm.OUTLET_X
                if m.any():
                    store[f] = np.hypot(X[m, 1] - gtm.JET_Y, X[m, 2] - gtm.JET_Z).min()
            P = np.vstack([Xa, Xh])
            pts.append(P)
            dv[f] = float(self.dryer_tree.query(P)[0].min())                 # to the dryer's surface samples: within DRYER_SAMPLE
            above[f] = min(float(Xa[np.isin(own, beyond), 2].min()), float(Xh[:, 2].min())) - TABLE_TOP_Z
        out.update(
            arm_axis_until_release_m=float(arm_axis[att].min()) if np.isfinite(arm_axis[att]).any() else None,
            arm_axis_after_release_m=float(arm_axis[~att].min()) if np.isfinite(arm_axis[~att]).any() else None,
            hand_axis_until_release_m=float(hand_axis[att].min()) if np.isfinite(hand_axis[att]).any() else None,
            hand_axis_after_release_m=float(hand_axis[~att].min()) if np.isfinite(hand_axis[~att]).any() else None,
            dryer_mesh_m_min=float(dv.min()), dryer_sample_m=DRYER_SAMPLE, arm_above_table_m_min=float(above.min()))
        return frames

    @staticmethod
    def judge(out):
        fails = []
        if out["wrist_err_mm_max"] >= WRIST_EXACT_MM:
            fails.append("reach")
        if out["arm_margin_deg_min"] < MIN_ARM_MARGIN_DEG:
            fails.append("margin")
        if out["elbow_rise_m_min"] < ELBOW_MIN:
            fails.append("elbow")
        if "dryer_mesh_m_min" in out:
            if out["arm_axis_until_release_m"] is not None and out["arm_axis_until_release_m"] < KEEP_OUT_AXIS:
                fails.append("jet_keep_out")
            if out["dryer_mesh_m_min"] < KEEP_OUT_DRYER:
                fails.append("dryer")
            if out["arm_above_table_m_min"] < ABOVE_TABLE:
                fails.append("table")
        out["fails"] = fails
        out["feasible"] = not fails
        return out

    def solve(self, tag, base, yaw_deg, block_h, seed=0, keep_frames=False):
        """The throw `tag` from the base: (the numbers, the motion for the left arm's clearance) of the best start (an exact motion
        with the elbow up and the largest margin; else the one with the smallest wrist miss, then the largest margin). The joints
        are measured for every start, the geometry for the best one only."""
        self.move(base, yaw_deg)
        th = gtm.rig_throw(tag, gtm.RIG_Z_H[tag], base, yaw_deg, block_h)
        sched = gtm.Schedule(np.asarray(th.hold_p) + np.asarray(th.home_offset), throw=th)
        best = None

        def better(m, b):
            if b is None:
                return True
            if m["feasible"] != b["feasible"]:
                return m["feasible"]
            if m["fails"][:1] == ["reach"] or b["fails"][:1] == ["reach"]:
                return m["wrist_err_mm_max"] < b["wrist_err_mm_max"]
            return (m["arm_margin_deg_min"] or -1e9) > (b["arm_margin_deg_min"] or -1e9)

        for i, q0 in enumerate(self.starts(th, seed)):
            try:
                t, Q, _, _, _, _, _ = gtm.build_motion(self.robot, self.keel, sched, 1, seed, lambda *a: None, q_start=q0)
            except SystemExit as e:
                miss = float(str(e).split("misses the wrist by ")[1].split(" mm")[0]) if "misses the wrist by" in str(e) else 1e9
                m = dict(feasible=False, fails=["reach", "hold"], wrist_err_mm_max=miss, arm_margin_deg_min=None, start=i,
                         note="the hold itself is out of reach (reuse_grip's wrist miss)")
                if better(m, best[0] if best else None):
                    best = (m, None, None, None)
                continue
            m, fks, motion = self.measure_joints(th, sched, t, Q)
            m["start"] = i
            self.judge(m)
            if better(m, best[0] if best else None):
                best = (m, fks, motion, t)
            if m["feasible"]:
                break                       # exact with the elbow up and the margin: the first such start is kept
        m, fks, motion, t = best
        frames = None
        if fks is not None:
            frames = self.measure_geometry(th, t, fks, m)
            self.judge(m)
        return (m, motion, frames, t) if keep_frames else (m, motion)


# ---------------------------------------------------------------------------------------------- the dryer's arm
class DryerArm:
    """The left arm, moved over the candidates; the x1.6 dryer, its handle and the grasp template (once)."""

    def __init__(self, log):
        Vd, Fd, self.rec = pda.load_dryer(DRYER_RIG_OBJ, DRYER_RIG_JSON)
        self.rec_shift = float(self.rec["air_cylinder"].get("jet_shift_m", 0.0))     # the file may sit on a shifted jet (R29):
        Vd = np.asarray(Vd, float) - np.array([self.rec_shift, 0.0, 0.0])                # the study works in the record's frame
        self.dryer = pda.SignedMesh(Vd, Fd)
        self.handle = dict(self.rec["handle"])
        self.handle["axis_point_m"] = [self.handle["axis_point_m"][0] - self.rec_shift, self.handle["axis_point_m"][1], self.handle["axis_point_m"][2]]
        self.arm = pda.LeftArm((0.45, 1.45, TABLE_BASE_Z), -75.0)
        self.z_t, self.rod_axis, self.trec = self.arm.template(log, ROD_RADIUS_RIG)
        self.vis_right = bake_hand.load_visuals(pda.RIGHT_URDF)
        log(f"the dryer's arm: the template's rod {1e3 * ROD_RADIUS_RIG:g} mm, the handle {self.handle['t_max_m'] - self.handle['t_min_m']:.3f} m "
            f"long with its slim part beyond the stations wider than {1e3 * STOUT_RADIUS_RIG:.1f} mm")

    def reach_margin(self, base):
        """How far inside REACH_M the nearest wrist frame of the scan is from the shoulder (negative: every frame beyond reach)."""
        self.arm.move(base, 90.0)
        s = self.arm.shoulder()
        d = min(np.linalg.norm(self.arm.rod_frame(self.handle["axis_point_m"], self.handle["axis_dir"], self.rod_axis, ys, roll, sl)[1] - s)
                for ys in pda.YSIGNS for roll in RIG_ROLLS for sl in RIG_SLIDES)
        return float(REACH_M - d)

    def solve(self, base, yaw_deg, right_tree, log):
        """pose_dryer_arm's scan at the base with the facing's yaw: (the chosen row or None, the rows' summary)."""
        self.arm.move(base, yaw_deg)
        rows = pda.scan(self.arm, self.dryer, self.handle, self.z_t, self.rod_axis, right_tree, lambda *a: None,
                        slides=RIG_SLIDES, rolls=RIG_ROLLS, stout_radius=STOUT_RADIUS_RIG, reach_m=REACH_M, evaluate_misses=False)
        chosen = pda.choose(rows)
        solved = [r for r in rows if r["q"] is not None]
        reach = [r for r in solved if r["ev"] is not None]
        near = min(solved, key=lambda r: r["err"][0] + 2 * r["err"][1]) if solved else None
        summary = dict(candidates=len(rows), solved=len(solved), reach_the_wrist=len(reach), feasible=sum(r["ok"] for r in rows),
                       wrist_miss_mm_min=float(near["err"][0]) if near else None,
                       wrist_miss_deg=float(near["err"][1]) if near else None)
        if reach:                          # what fails at the grasps that reach the wrist
            fails = {}
            for r in reach:
                ev = r["ev"]
                for name, bad in (("arm_dryer", ev["arm_dryer_m"] < pda.CLEAR_ARM_DRYER), ("jet", ev["jet_m"] < pda.CLEAR_JET),
                                  ("right_arm", ev["right_m"] < pda.CLEAR_RIGHT), ("table", ev["zmin_m"] < pda.TABLE_TOP_Z + 0.002)):
                    if bad:
                        fails[name] = fails.get(name, 0) + 1
            summary["fails_at_the_reaching_grasps"] = fails
            summary["best_reaching"] = row_of(max(reach, key=lambda r: (r["on_handle"], r["ev"]["margin_deg"])))
        if chosen is not None:
            summary["chosen"] = row_of(chosen)
        return chosen, summary


def row_of(r):
    ev = r["ev"]
    return dict(ysign=int(r["ysign"]), roll_deg=float(r["roll_deg"]), slide_m=float(r["slide_m"]), on_handle=int(r["on_handle"]),
                wrist_error_mm=float(r["err"][0]), wrist_error_deg=float(r["err"][1]), joint_margin_deg=float(ev["margin_deg"]),
                margin_joint=ev["margin_joint"], arm_dryer_m=float(ev["arm_dryer_m"]), hand_dryer_m=float(ev["hand_dryer_m"]),
                jet_m=None if not np.isfinite(ev["jet_m"]) else float(ev["jet_m"]), right_arm_m=float(ev["right_m"]),
                above_table_m=float(ev["zmin_m"] - pda.TABLE_TOP_Z), elbow_rise_m=float(ev["elbow_rise_m"]), feasible=bool(r["ok"]))


# ---------------------------------------------------------------------------------------------------- the study
def left_base_of(base, facing, order, spacing=SPACING):
    """The dryer's arm's base: `spacing` before (order -1) or after (+1) the thrower's along the base line (along x for the facings
    +-y, along y for +-x), on the table."""
    b = np.asarray(base, float).copy()
    axis = 0 if facing in ("+y", "-y") else 1
    b[axis] += order * spacing
    b[2] = TABLE_BASE_Z
    return b


def study(args, log):
    t0 = time.time()
    thrower = Thrower(log)
    dryer_arm = DryerArm(log)
    grid_x = GRID_X if args.x is None else tuple(args.x)
    grid_y = GRID_Y if args.y is None else tuple(args.y)
    blocks = BLOCKS if args.blocks is None else tuple(args.blocks)
    facings = dict(FACINGS) if args.facings is None else {f: FACINGS[f] for f in args.facings}
    # 1. the thrower's candidates: the reach filter, then the solves
    cands = []
    n_reach = 0
    for block in blocks:
        z = TABLE_BASE_Z + block
        for x in grid_x:
            for y in grid_y:
                base = (x, y, z)
                rm = thrower.reach_margin(base)
                row = dict(base=[x, y, z], block_h=block, reach_margin_m=round(rm, 4), facings={})
                if rm < 0.0:
                    row["note"] = "a wrist target beyond the shoulder's reach: not solved"
                    cands.append(row)
                    continue
                n_reach += 1
                solved = {tag: thrower.solve(tag, base, SOLVE_YAW, block, seed=args.seed) for tag in gtm.RIG_Z_H}
                for facing, yaw in facings.items():
                    per = {}
                    motions = {}
                    for tag in gtm.RIG_Z_H:
                        m, motion = solved[tag]
                        per[tag] = thrower.at_facing(m, SOLVE_YAW, yaw)
                        motions[tag] = motion
                    ok = all(per[t]["feasible"] for t in per)
                    margins = [per[t].get("arm_margin_deg_min") for t in per if per[t].get("arm_margin_deg_min") is not None]
                    row["facings"][facing] = dict(yaw_deg=yaw, throws=per, feasible=ok,
                                                  arm_margin_deg_min=min(margins) if len(margins) == len(per) else None)
                    if ok:
                        row["facings"][facing]["_motions"] = motions
                cands.append(row)
                feas = [f for f in row["facings"] if row["facings"][f]["feasible"]]

                def fmt(m):
                    v = m.get("arm_margin_deg_min")
                    return ("%.1f" % v if v is not None else "miss") + ("" if m["feasible"] else "!" + "+".join(m["fails"]))

                log(f"thrower ({x:.2f}, {y:.2f}, {z:.2f}): reach +{rm:.3f} m; feasible facings {feas or 'none'}; "
                    f"{', '.join('%s: %s' % (f, '/'.join(fmt(row['facings'][f]['throws'][t]) for t in gtm.RIG_Z_H)) for f in row['facings'])} "
                    f"({time.time() - t0:.0f} s)")
    log(f"the thrower: {len(cands)} candidates, {n_reach} within reach, "
        f"{sum(any(f['feasible'] for f in c['facings'].values()) for c in cands)} feasible at some facing ({time.time() - t0:.0f} s)")
    # 1b. the fine grid (REFINE_STEP) around the thrower candidates feasible at some facing (the window is narrow: the coarse grid
    # found one point of it), or around the three best by margin when none is
    if args.refine:
        seeds = [c for c in cands if any(f["feasible"] for f in c["facings"].values())]
        if not seeds:
            ranked = sorted((c for c in cands if c["facings"]),
                            key=lambda c: -max((f["arm_margin_deg_min"] if f["arm_margin_deg_min"] is not None else -1e9)
                                               for f in c["facings"].values()))
            seeds = ranked[:3]
        done = {(round(c["base"][0], 3), round(c["base"][1], 3), round(c["block_h"], 3)) for c in cands}
        fine = []
        for s in seeds:
            for dx in np.arange(-REFINE_SPAN, REFINE_SPAN + 1e-9, REFINE_STEP):
                for dy in np.arange(-REFINE_SPAN, REFINE_SPAN + 1e-9, REFINE_STEP):
                    key = (round(s["base"][0] + dx, 3), round(s["base"][1] + dy, 3), round(s["block_h"], 3))
                    if key not in done:
                        done.add(key)
                        fine.append(key)
        log(f"the fine grid: {len(fine)} positions at {REFINE_STEP} m around {len(seeds)} seed(s) ({time.time() - t0:.0f} s)")
        for x, y, block in fine:
            base = (x, y, TABLE_BASE_Z + block)
            rm = thrower.reach_margin(base)
            row = dict(base=[x, y, TABLE_BASE_Z + block], block_h=block, reach_margin_m=round(rm, 4), facings={}, fine=True)
            if rm < 0.0:
                row["note"] = "a wrist target beyond the shoulder's reach: not solved"
                cands.append(row)
                continue
            n_reach += 1
            solved = {tag: thrower.solve(tag, base, SOLVE_YAW, block, seed=args.seed) for tag in gtm.RIG_Z_H}
            for facing, yaw in facings.items():
                per = {tag: thrower.at_facing(solved[tag][0], SOLVE_YAW, yaw) for tag in gtm.RIG_Z_H}
                ok = all(per[t]["feasible"] for t in per)
                margins = [per[t].get("arm_margin_deg_min") for t in per if per[t].get("arm_margin_deg_min") is not None]
                row["facings"][facing] = dict(yaw_deg=yaw, throws=per, feasible=ok,
                                              arm_margin_deg_min=min(margins) if len(margins) == len(per) else None)
                if ok:
                    row["facings"][facing]["_motions"] = {tag: solved[tag][1] for tag in gtm.RIG_Z_H}
            cands.append(row)
            feas = [f for f in row["facings"] if row["facings"][f]["feasible"]]
            log(f"thrower fine ({x:.2f}, {y:.2f}, {base[2]:.2f}): reach +{rm:.3f} m; feasible facings {feas or 'none'}; "
                + ", ".join("%s: %s" % (f, "/".join(("%.1f" % m["arm_margin_deg_min"] if m.get("arm_margin_deg_min") is not None else "miss")
                                                   + ("" if m["feasible"] else "!" + "+".join(m["fails"]))
                                                   for m in row["facings"][f]["throws"].values())) for f in row["facings"])
                + f" ({time.time() - t0:.0f} s)")
        log(f"the thrower with the fine grid: {len(cands)} candidates, "
            f"{sum(any(f['feasible'] for f in c['facings'].values()) for c in cands)} feasible at some facing ({time.time() - t0:.0f} s)")
    # 2. the pairings: the dryer's arm at SPACING from each feasible thrower candidate, both orders
    pairings = []
    for c in cands:
        for facing, fr in c["facings"].items():
            if not fr["feasible"]:
                continue
            tree = pda.right_path_tree_of(list(fr.pop("_motions").values()))
            for order in ORDERS:
                lb = left_base_of(c["base"], facing, order)
                rm = dryer_arm.reach_margin(lb)
                p = dict(thrower_base=c["base"], block_h=c["block_h"], facing=facing, yaw_deg=fr["yaw_deg"], order=order,
                         left_base=[float(v) for v in lb], spacing_m=SPACING, left_reach_margin_m=round(rm, 4),
                         thrower_arm_margin_deg_min=fr["arm_margin_deg_min"])
                if rm < 0.0:
                    p.update(feasible=False, note="every wrist frame of the grasp beyond the shoulder's reach: not solved")
                else:
                    chosen, summary = dryer_arm.solve(lb, fr["yaw_deg"], tree, log)
                    p.update(left=summary, feasible=chosen is not None)
                    if chosen is not None:
                        p["smallest_margin_deg"] = min(fr["arm_margin_deg_min"], chosen["ev"]["margin_deg"])
                pairings.append(p)
                log(f"pairing thrower ({c['base'][0]:.2f}, {c['base'][1]:.2f}) {facing} order {order:+d}: the left base "
                    f"({lb[0]:.2f}, {lb[1]:.2f}), reach {rm:+.3f} m, {'FEASIBLE' if p['feasible'] else 'no'}"
                    + (f", the wrist missed by {p['left']['wrist_miss_mm_min']:.1f} mm" if p.get("left") and p["left"].get("wrist_miss_mm_min") is not None else "")
                    + f" ({time.time() - t0:.0f} s)")
            fr.pop("_motions", None)
    feasible = [p for p in pairings if p["feasible"]]
    chosen = max(feasible, key=lambda p: p["smallest_margin_deg"]) if feasible else None
    # 3. the nearest miss and the smallest change, when nothing reaches
    nearest = None
    change = None
    thrower_nearest = None
    best_c = best_f = None
    if chosen is None and pairings:
        solved = [p for p in pairings if p.get("left") and p["left"].get("wrist_miss_mm_min") is not None]
        if solved:
            nearest = min(solved, key=lambda p: p["left"]["wrist_miss_mm_min"])
        else:
            nearest = max(pairings, key=lambda p: p["left_reach_margin_m"])
    if chosen is None:
        # the thrower candidate to measure the change from: the feasible one with the largest margin, else (no thrower candidate
        # reaches all three throws at any facing: the thrower's own nearest miss) the one whose smallest margin is the largest
        def margin_of(c, f):
            fr = c["facings"][f]
            return fr["arm_margin_deg_min"] if fr["arm_margin_deg_min"] is not None else -1e9

        feasible_c = [c for c in cands if any(f["feasible"] for f in c["facings"].values())]
        if feasible_c:
            best_c = max(feasible_c, key=lambda c: max(margin_of(c, f) for f in c["facings"] if c["facings"][f]["feasible"]))
            best_f = max((f for f in best_c["facings"] if best_c["facings"][f]["feasible"]), key=lambda f: margin_of(best_c, f))
        else:
            solved_c = [c for c in cands if c["facings"]]
            if not solved_c:
                best_c = None
            else:
                best_c = max(solved_c, key=lambda c: max(margin_of(c, f) for f in c["facings"]))
                best_f = max(best_c["facings"], key=lambda f: margin_of(best_c, f))
                thrower_nearest = dict(thrower_base=best_c["base"], block_h=best_c["block_h"], facing=best_f,
                                       throws=best_c["facings"][best_f]["throws"],
                                       note="no thrower candidate reaches all three throws with every rule at any facing: this is the "
                                            "one whose smallest arm margin is the largest, with what fails per throw")
    if chosen is None and best_c is not None:
        fr = best_c["facings"][best_f]
        motions = {}
        for tag in gtm.RIG_Z_H:
            motions[tag] = thrower.solve(tag, best_c["base"], SOLVE_YAW, best_c["block_h"], seed=args.seed)[1]
        tree = pda.right_path_tree_of(list(motions.values()))
        change = dict(thrower_base=best_c["base"], facing=best_f, yaw_deg=fr["yaw_deg"], spacing_scan=[], left_block_scan=[])
        for order in ORDERS:
            for s in SPACINGS:
                lb = left_base_of(best_c["base"], best_f, order, s)
                rm = dryer_arm.reach_margin(lb)
                row = dict(order=order, spacing_m=s, left_base=[float(v) for v in lb], left_reach_margin_m=round(rm, 4))
                if rm >= 0.0:
                    ch, summary = dryer_arm.solve(lb, fr["yaw_deg"], tree, log)
                    row.update(left=summary, feasible=ch is not None)
                else:
                    row.update(feasible=False)
                change["spacing_scan"].append(row)
                log(f"spacing {s:.3f} m order {order:+d}: the left base ({lb[0]:.2f}, {lb[1]:.2f}), reach {rm:+.3f}, "
                    f"{'FEASIBLE' if row['feasible'] else 'no'} ({time.time() - t0:.0f} s)")
                if row["feasible"]:
                    break
            for bh in LEFT_BLOCKS:
                lb = left_base_of(best_c["base"], best_f, order)
                lb[2] = TABLE_BASE_Z + bh
                rm = dryer_arm.reach_margin(lb)
                row = dict(order=order, left_block_h=bh, left_base=[float(v) for v in lb], left_reach_margin_m=round(rm, 4))
                if rm >= 0.0:
                    saved = pda.TABLE_TOP_Z
                    pda.TABLE_TOP_Z = TABLE_TOP_Z + bh            # the arm above its block's top
                    try:
                        ch, summary = dryer_arm.solve(lb, fr["yaw_deg"], tree, log)
                    finally:
                        pda.TABLE_TOP_Z = saved
                    row.update(left=summary, feasible=ch is not None)
                else:
                    row.update(feasible=False)
                change["left_block_scan"].append(row)
                log(f"left block {bh:.2f} m order {order:+d}: the left base ({lb[0]:.2f}, {lb[1]:.2f}, {lb[2]:.2f}), reach {rm:+.3f}, "
                    f"{'FEASIBLE' if row['feasible'] else 'no'} ({time.time() - t0:.0f} s)")
        # the dryer's arm's base scanned freely over the table (the same facing, on the table): where it can hold the handle with
        # every clearance against this thrower's three throws, and the nearest such base to the rig's slot (SPACING along the line)
        free = []
        slots = [left_base_of(best_c["base"], best_f, o) for o in ORDERS]
        for x in FREE_X:
            for y in FREE_Y:
                lb = np.array([x, y, TABLE_BASE_Z])
                rm = dryer_arm.reach_margin(lb)
                row = dict(left_base=[x, y, TABLE_BASE_Z], left_reach_margin_m=round(rm, 4))
                if rm >= 0.0:
                    ch, summary = dryer_arm.solve(lb, fr["yaw_deg"], tree, log)
                    row.update(left=summary, feasible=ch is not None)
                else:
                    row.update(feasible=False)
                free.append(row)
        ok_free = [r for r in free if r["feasible"]]
        for r in ok_free:
            d = [float(np.linalg.norm(np.asarray(r["left_base"][:2]) - s[:2])) for s in slots]
            r["from_the_rig_slot_m"] = min(d)
            v = np.asarray(r["left_base"][:2]) - np.asarray(best_c["base"][:2])
            r["gap_m"] = float(np.linalg.norm(v))
            r["line_angle_from_x_edge_deg"] = float(np.degrees(np.arctan2(abs(v[1]), abs(v[0]))))
        nearest_free = min(ok_free, key=lambda r: r["from_the_rig_slot_m"]) if ok_free else None
        change.update(left_free_scan=free, left_free_feasible=len(ok_free), nearest_free_left_base=nearest_free,
                      free_scan_note="the dryer's arm's base over x %g-%g, y %g-%g m (steps of 0.05) with the facing %s on the table, "
                                     "holding the x1.6 dryer's handle with S5's clearances against this thrower's three throws; "
                                     "from_the_rig_slot_m: the distance from the rig's left slot (SPACING along the base line, either "
                                     "order); gap_m and line_angle_from_x_edge_deg: the pair that base would make"
                                     % (FREE_X[0], FREE_X[-1], FREE_Y[0], FREE_Y[-1], best_f))
        log(f"the free scan of the dryer's arm: {len(free)} bases, {len(ok_free)} feasible"
            + (f", the nearest to the rig's slot ({nearest_free['left_base'][0]:.2f}, {nearest_free['left_base'][1]:.2f}) at "
               f"{nearest_free['from_the_rig_slot_m']:.3f} m, the gap {nearest_free['gap_m']:.3f} m at {nearest_free['line_angle_from_x_edge_deg']:.1f} deg"
               if nearest_free else "") + f" ({time.time() - t0:.0f} s)")
    rec = dict(
        generator="tool/plane/rig_placement_study.py", ruling="doc/aero-s8-jet-cross.md sec. 6, R26",
        rules=dict(spacing_m=SPACING, table_base_z_m=TABLE_BASE_Z, table_top_z_m=TABLE_TOP_Z, grid_x_m=list(grid_x), grid_y_m=list(grid_y),
                   blocks_m=list(blocks), facings=facings, orders=list(ORDERS), reach_m=REACH_M,
                   thrower=dict(wrist_exact_mm=WRIST_EXACT_MM, arm_margin_deg_min=MIN_ARM_MARGIN_DEG, elbow_rise_m_min=ELBOW_MIN,
                                jet_keep_out_until_release_m=KEEP_OUT_AXIS, dryer_mesh_m=KEEP_OUT_DRYER, above_table_m=ABOVE_TABLE,
                                throws={t: dict(hold_p=[1.0, 0.65, z], heading_deg=gtm.CROSS_HEADING_DEG) for t, z in gtm.RIG_Z_H.items()},
                                start=os.path.basename(START_MOTION), random_starts=N_RANDOM_STARTS),
                   left=dict(rod_radius_m=ROD_RADIUS_RIG, slides_m=list(RIG_SLIDES), rolls_deg=list(RIG_ROLLS), ysigns=list(pda.YSIGNS),
                             stout_radius_m=STOUT_RADIUS_RIG, wrist_tol_mm=pda.WRIST_TOL_MM, wrist_tol_deg=pda.WRIST_TOL_DEG,
                             arm_dryer_m=pda.CLEAR_ARM_DRYER, jet_m=pda.CLEAR_JET, right_arm_m=pda.CLEAR_RIGHT, dryer=os.path.basename(DRYER_RIG_JSON)),
                   choice="among the placements meeting every rule, the largest smallest joint margin (the three throws' arm margins and "
                          "the left arm's); none: the nearest miss and the smallest change (the spacing, the left base's block)"),
        dryer=dict(scale=dryer_arm.rec["placement"]["scale"], handle=dryer_arm.handle, template=dryer_arm.trec),
        thrower_candidates=cands, pairings=pairings, chosen=chosen, nearest_miss=nearest, thrower_nearest_miss=thrower_nearest,
        what_would_make_it=change,
        counts=dict(candidates=len(cands), within_reach=n_reach,
                    thrower_feasible=sum(any(f["feasible"] for f in c["facings"].values()) for c in cands),
                    pairings=len(pairings), feasible=len(feasible)),
        seconds=round(time.time() - t0, 1))
    return rec


def write_md(rec, path):
    L = []
    L.append("# S8 Task 8a: the rig's placement study (R26)\n")
    L.append("Written by `tool/plane/rig_placement_study.py`; the record `asset/aero/rig_placement_study.json`. The rules and the grid are "
             "the module docstring's; the numbers below are the record's.\n")
    r = rec["rules"]
    L.append(f"The thrower's base scanned over x {r['grid_x_m'][0]:.2f}-{r['grid_x_m'][-1]:.2f}, y {r['grid_y_m'][0]:.2f}-{r['grid_y_m'][-1]:.2f} m "
             f"(steps of 0.05), blocks {r['blocks_m']} m, facings {', '.join(r['facings'])}; the pair {r['spacing_m']} m apart, both orders. "
             f"{rec['counts']['candidates']} candidates, {rec['counts']['within_reach']} within the shoulder's reach {r['reach_m']} m, "
             f"{rec['counts']['thrower_feasible']} from which all three throws solve at some facing, {rec['counts']['pairings']} pairings, "
             f"{rec['counts']['feasible']} meeting every rule. {rec['seconds']:.0f} s on the CPU.\n")
    if rec["chosen"]:
        c = rec["chosen"]
        L.append(f"**Chosen:** the thrower at ({c['thrower_base'][0]:.2f}, {c['thrower_base'][1]:.2f}, {c['thrower_base'][2]:.2f}) m facing "
                 f"{c['facing']} (yaw {c['yaw_deg']:g}), the dryer's arm at ({c['left_base'][0]:.4f}, {c['left_base'][1]:.4f}, {c['left_base'][2]:.2f}) m "
                 f"(order {c['order']:+d}), the smallest joint margin {c['smallest_margin_deg']:.1f} deg.\n")
    else:
        L.append("**No placement meets every rule.** The nearest miss and the smallest change that would make it follow the tables.\n")
    L.append("## The thrower's candidates within reach\n")
    L.append("| base x, y, z (m) | facing (yaw) | h093: margin, axis until/after t_r, hand after, dryer, elbow | h097 | h100 | all three |")
    L.append("| --- | --- | --- | --- | --- | --- |")

    def cell(m):
        if m.get("arm_margin_deg_min") is None:
            return "the hold out of reach (%.1f mm)" % m["wrist_err_mm_max"]
        ax = lambda v: "-" if v is None else "%.3f" % v
        return ("%.1f deg (%s)%s, %s/%s, %s, %s, %.3f%s" % (
            m["arm_margin_deg_min"], m["arm_margin_joint"],
            "" if m["wrist_err_mm_max"] < WRIST_EXACT_MM else " (wrist %.2f mm)" % m["wrist_err_mm_max"],
            ax(m.get("arm_axis_until_release_m")), ax(m.get("arm_axis_after_release_m")), ax(m.get("hand_axis_after_release_m")),
            ax(m.get("dryer_mesh_m_min")), m["elbow_rise_m_min"], "" if m["feasible"] else " FAILS " + "+".join(m["fails"])))

    for c in rec["thrower_candidates"]:
        if not c["facings"]:
            continue
        for f, fr in c["facings"].items():
            th = fr["throws"]
            L.append("| %.2f, %.2f, %.2f | %s (%g) | %s | %s | %s | %s |" % (
                *c["base"], f, fr["yaw_deg"], cell(th["h093"]), cell(th["h097"]), cell(th["h100"]), "yes" if fr["feasible"] else "no"))
    L.append("")
    L.append("## The pairings (the dryer's arm %.4f m from a feasible thrower base along the base line)\n" % rec["rules"]["spacing_m"])
    L.append("| thrower (m), facing | order | left base (m) | reach margin (m) | grasps solved / reaching / feasible | wrist miss (mm) | what fails at the reaching grasps | feasible |")
    L.append("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for p in rec["pairings"]:
        lf = p.get("left") or {}
        L.append("| (%.2f, %.2f, %.2f) %s | %+d | (%.4f, %.4f, %.2f) | %+.3f | %s | %s | %s | %s |" % (
            *p["thrower_base"], p["facing"], p["order"], *p["left_base"], p["left_reach_margin_m"],
            ("%d / %d / %d" % (lf["solved"], lf["reach_the_wrist"], lf["feasible"])) if lf else "not solved (beyond reach)",
            ("%.1f" % lf["wrist_miss_mm_min"]) if lf.get("wrist_miss_mm_min") is not None else "-",
            ", ".join("%s x%d" % kv for kv in lf.get("fails_at_the_reaching_grasps", {}).items()) or "-", "YES" if p["feasible"] else "no"))
    L.append("")
    if rec.get("thrower_nearest_miss"):
        n = rec["thrower_nearest_miss"]
        L.append("## The thrower's nearest miss\n")
        L.append(f"No thrower base reaches all three throws with every rule at any facing. The best: ({n['thrower_base'][0]:.2f}, "
                 f"{n['thrower_base'][1]:.2f}, {n['thrower_base'][2]:.2f}) facing {n['facing']}: "
                 + "; ".join("%s %s" % (t, cell(m)) for t, m in n["throws"].items()) + "\n")
    if rec["nearest_miss"]:
        n = rec["nearest_miss"]
        lf = n.get("left") or {}
        L.append("## The nearest miss\n")
        L.append(f"The thrower at ({n['thrower_base'][0]:.2f}, {n['thrower_base'][1]:.2f}, {n['thrower_base'][2]:.2f}) facing {n['facing']}, the dryer's "
                 f"arm at ({n['left_base'][0]:.4f}, {n['left_base'][1]:.4f}, {n['left_base'][2]:.2f}) (order {n['order']:+d}): "
                 + (f"the left wrist missed by {lf['wrist_miss_mm_min']:.1f} mm at the nearest grasp ({lf['reach_the_wrist']} grasps reach the wrist; "
                    f"what fails there: {lf.get('fails_at_the_reaching_grasps') or 'nothing'})." if lf.get("wrist_miss_mm_min") is not None else
                    f"every wrist frame beyond the shoulder's reach by {-n['left_reach_margin_m']:.3f} m."))
        L.append("")
    if rec["what_would_make_it"]:
        w = rec["what_would_make_it"]
        L.append("## The smallest change that would make it\n")
        L.append(f"From the best thrower candidate ({w['thrower_base'][0]:.2f}, {w['thrower_base'][1]:.2f}, {w['thrower_base'][2]:.2f}) facing {w['facing']}"
                 + (" (itself short of the thrower's rules, see above)" if rec.get("thrower_nearest_miss") else "") + ":\n")
        L.append("| change | order | left base (m) | reach margin (m) | result |")
        L.append("| --- | --- | --- | --- | --- |")
        for row in w["spacing_scan"]:
            lf = row.get("left") or {}
            L.append("| spacing %.3f m | %+d | (%.4f, %.4f, %.2f) | %+.3f | %s |" % (
                row["spacing_m"], row["order"], *row["left_base"], row["left_reach_margin_m"],
                "FEASIBLE: " + json.dumps(lf["chosen"]) if row["feasible"] else
                ("wrist miss %.1f mm, fails %s" % (lf["wrist_miss_mm_min"], lf.get("fails_at_the_reaching_grasps") or "-")) if lf.get("wrist_miss_mm_min") is not None else "beyond reach"))
        for row in w["left_block_scan"]:
            lf = row.get("left") or {}
            L.append("| left block %.2f m at the rig's spacing | %+d | (%.4f, %.4f, %.2f) | %+.3f | %s |" % (
                row["left_block_h"], row["order"], *row["left_base"], row["left_reach_margin_m"],
                "FEASIBLE: " + json.dumps(lf["chosen"]) if row["feasible"] else
                ("wrist miss %.1f mm, fails %s" % (lf["wrist_miss_mm_min"], lf.get("fails_at_the_reaching_grasps") or "-")) if lf.get("wrist_miss_mm_min") is not None else "beyond reach"))
        L.append("")
        if "left_free_scan" in w:
            L.append("### Where the dryer's arm can stand (the free scan)\n")
            L.append(w["free_scan_note"] + ".\n")
            ok = [r for r in w["left_free_scan"] if r["feasible"]]
            if not ok:
                L.append("No base of the scan holds the handle with every clearance.\n")
            else:
                L.append("| left base (m) | from the rig's slot (m) | gap to the thrower (m) | line angle from the x edge (deg) | the grasp (ysign, roll, slide), joint margin, right arm, dryer, table |")
                L.append("| --- | --- | --- | --- | --- |")
                for r in sorted(ok, key=lambda r: r["from_the_rig_slot_m"]):
                    c = r["left"]["chosen"]
                    L.append("| (%.2f, %.2f, %.2f) | %.3f | %.3f | %.1f | (%+d, %g, %.3f), %.1f deg, %.3f, %.4f, %.3f |" % (
                        *r["left_base"], r["from_the_rig_slot_m"], r["gap_m"], r["line_angle_from_x_edge_deg"], c["ysign"], c["roll_deg"],
                        c["slide_m"], c["joint_margin_deg"], c["right_arm_m"], c["hand_dryer_m"], c["above_table_m"]))
                L.append("")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L) + "\n")



# =============================================================================================== the jet shifted (R29)
# The controller's ruling after the study (doc/aero-s8-jet-cross.md sec. 6, R29): the gap stands at 0.5334 m and the jet moves. The
# jet's cylinder is translated along its axis by s (the outlet at 0.675 + s; the x1.6 dryer's mouth on it); the base line's angle from
# the x edge is free with the dryer's arm 0.5334 m along it upstream and toward the jet (the other order, the dryer's arm downstream of
# the thrower, cannot hold a dryer upstream of the crossing: not tried), both arms facing the line's normal toward the jet's axis
# (gen_throw_motion.rig_facing_deg: the base line's normal with the positive y component, toward the jet's axis line y = 1 - never toward
# the outlet point, which the first version did and which flipped the facing on the 45 deg line between s 0.22 and 0.23: the review of
# 517b692; the rows re-evaluated under the corrected rule); s is scanned from 0.10 to 0.60 m in 0.05 m and the angle from 0 to 90 deg in 5 deg, the thrower's
# base first at the study's best, the window's other bases if it fails; the placement is the smallest s at which some pair meets every
# rule of R26 (the four throws, h106 on its 0.06 m block, with the arm margins >= 10 deg at the pair's facing and the keep-outs against
# the shifted outlet and dryer; the dryer's arm's grasp with S5's clearances, the links >= 0.16 m from the axis downstream of the new
# outlet and >= 0.11 m from the four throws' paths), s refined to 0.01 m between the last failing and the first solving value, and
# at that s the pair with the largest smallest joint margin.
R29_SHIFTS = tuple(round(s, 3) for s in np.arange(0.10, 0.60 + 1e-9, 0.05))
R29_ANGLES = tuple(float(a) for a in np.arange(0.0, 90.0 + 1e-9, 5.0))
R29_REFINE = 0.01
R29_TAGS = ("h093", "h097", "h100", "h106")


class ShiftedMesh:
    """A SignedMesh translated along x by `shift`: the queries move the other way."""

    def __init__(self, mesh, shift):
        self.mesh, self.d = mesh, np.array([shift, 0.0, 0.0])

    def sdist(self, P, cutoff=pda.POLISH_CUTOFF):
        return self.mesh.sdist(np.asarray(P, float) - self.d, cutoff)


def thrower_at_shift(thrower, th, t, frames, m, shift, dryer_bound=None):
    """The throw's clearances against the jet shifted by `shift`: the arm links' and the hand's distance from the axis downstream of
    the shifted outlet (until and after the release), the arm and hand from the shifted x1.6 dryer's surface samples."""
    out = dict(m)
    outlet_x = gtm.OUTLET_X + shift
    att = t <= th.t_release + 1e-12
    F = len(t)
    arm_axis = np.full(F, np.inf)
    hand_axis = np.full(F, np.inf)
    dv = np.zeros(F)
    for f, (Xa, Xh, P) in enumerate(frames):
        for X, store in ((Xa, arm_axis), (Xh, hand_axis)):
            msk = X[:, 0] > outlet_x
            if msk.any():
                store[f] = np.hypot(X[msk, 1] - gtm.JET_Y, X[msk, 2] - gtm.JET_Z).min()
        if dryer_bound is None:
            dv[f] = float(thrower.dryer_tree.query(P - [shift, 0.0, 0.0])[0].min())
    if dryer_bound is not None:                       # exact at dryer_bound[0], a lower bound here (R30: the shift's difference)
        dv[:] = dryer_bound[1] - abs(shift - dryer_bound[0])
    out.update(
        jet_shift_m=shift, outlet_x_m=outlet_x, dryer_mesh_bound=dryer_bound is not None,
        arm_axis_until_release_m=float(arm_axis[att].min()) if np.isfinite(arm_axis[att]).any() else None,
        arm_axis_after_release_m=float(arm_axis[~att].min()) if np.isfinite(arm_axis[~att]).any() else None,
        hand_axis_until_release_m=float(hand_axis[att].min()) if np.isfinite(hand_axis[att]).any() else None,
        hand_axis_after_release_m=float(hand_axis[~att].min()) if np.isfinite(hand_axis[~att]).any() else None,
        dryer_mesh_m_min=float(dv.min()))
    return Thrower.judge(out)


def left_summary(rows):
    chosen = pda.choose(rows)
    solved = [r for r in rows if r["q"] is not None]
    reach = [r for r in solved if r["ev"] is not None]
    near = min(solved, key=lambda r: r["err"][0] + 2 * r["err"][1]) if solved else None
    summary = dict(candidates=len(rows), solved=len(solved), reach_the_wrist=len(reach), feasible=sum(r["ok"] for r in rows),
                   wrist_miss_mm_min=float(near["err"][0]) if near else None, wrist_miss_deg=float(near["err"][1]) if near else None)
    if reach:
        fails = {}
        for r in reach:
            ev = r["ev"]
            for name, bad in (("arm_dryer", ev["arm_dryer_m"] < pda.CLEAR_ARM_DRYER), ("jet", ev["jet_m"] < pda.CLEAR_JET),
                              ("right_arm", ev["right_m"] < pda.CLEAR_RIGHT), ("table", ev["zmin_m"] < pda.TABLE_TOP_Z + 0.002)):
                if bad:
                    fails[name] = fails.get(name, 0) + 1
        summary["fails_at_the_reaching_grasps"] = fails
        summary["best_reaching"] = row_of(max(reach, key=lambda r: (r["on_handle"], r["ev"]["margin_deg"])))
    if chosen is not None:
        summary["chosen"] = row_of(chosen)
    return chosen, summary


def study_r29(args, log, rec):
    """The R29 scan over (s, the line's angle) at the thrower's base; the record's "r29" section (see the module comment above)."""
    t0 = time.time()
    thrower = Thrower(log)
    dryer_arm = DryerArm(log)
    # the thrower's bases: the study's best first, then the window's other feasible ones by their margin
    ok = [(c, c["facings"]["+y"]) for c in rec["thrower_candidates"] if c["facings"] and c["facings"]["+y"]["feasible"]]
    ok.sort(key=lambda cf: -cf[1]["arm_margin_deg_min"])
    bases = [tuple(c["base"]) for c, _ in ok if c["block_h"] == 0.0]
    bases = [tuple(gtm.RIG_BASE)] + [b for b in bases if b != tuple(gtm.RIG_BASE)]
    if args.bases is not None:
        bases = bases[:args.bases]
    shifts = R29_SHIFTS if args.shifts is None else tuple(args.shifts)
    angles = R29_ANGLES if args.angles is None else tuple(args.angles)
    r29 = dict(rules=dict(shifts_m=list(shifts), angles_deg=list(angles), refine_m=R29_REFINE, spacing_m=SPACING, tags=list(R29_TAGS),
                          blocks_m={t: gtm.RIG_BLOCK_H_OF[t] for t in R29_TAGS}, order="the dryer's arm upstream of the thrower and "
                          "toward the jet (the other order, downstream, cannot hold a dryer upstream of the crossing: not tried)",
                          facing="both arms face the base line's normal with the positive y component, toward the jet's axis line y = 1 "
                                 "(gen_throw_motion.rig_facing_deg: the yaw 90 - the angle; 180 for the line along y): the corrected rule after "
                                 "the review of 517b692 (the first version took the normal toward the outlet point, which flipped on the 45 deg "
                                 "line between s 0.22 and 0.23; every row here is evaluated under the corrected rule)",
                          choice="the smallest s at which some pair meets every rule, refined to 0.01 m; at that s the largest smallest "
                                 "joint margin over the four throws' arm margins and the left arm's"),
               bases_tried=[], chosen=None, nearest_miss=None)
    for base in bases:
        log(f"R29: the thrower at ({base[0]:.2f}, {base[1]:.2f}, {base[2]:.2f}) ({time.time() - t0:.0f} s)")
        solved = {}
        for tag in R29_TAGS:
            bh = gtm.RIG_BLOCK_H_OF[tag]
            m, motion, frames, t = thrower.solve(tag, (base[0], base[1], base[2] + bh), SOLVE_YAW, bh, seed=args.seed, keep_frames=True)
            solved[tag] = (m, motion, frames, t, gtm.rig_throw(tag, gtm.RIG_Z_H[tag], base, SOLVE_YAW, bh))
            log(f"  {tag}: margin {m.get('arm_margin_deg_min')}, fails {m['fails']} ({time.time() - t0:.0f} s)")
        if any(solved[tag][1] is None for tag in R29_TAGS):
            r29["bases_tried"].append(dict(base=list(base), note="a throw's hold is out of reach from this base: skipped",
                                           throws={tag: solved[tag][0] for tag in R29_TAGS}))
            continue
        tree = pda.right_path_tree_of([solved[tag][1] for tag in R29_TAGS])
        rows = []
        feasible_s = []

        def scan_shift(s):
            geo = {tag: thrower_at_shift(thrower, solved[tag][4], solved[tag][3], solved[tag][2], solved[tag][0], s) for tag in R29_TAGS}
            found = []
            for ang in angles:
                yaw = gtm.rig_facing_deg(base, ang, s)
                lb = np.asarray(gtm.rig_left_base(base, ang, SPACING, level=0.0))
                per = {tag: thrower.at_facing(geo[tag], SOLVE_YAW, yaw) for tag in R29_TAGS}
                ok_t = all(per[tag]["feasible"] for tag in R29_TAGS)
                margins = [per[tag]["arm_margin_deg_min"] for tag in R29_TAGS if per[tag].get("arm_margin_deg_min") is not None]
                row = dict(shift_m=s, angle_deg=ang, yaw_deg=yaw, thrower_base=list(base), left_base=[float(v) for v in lb],
                           throws=per, thrower_feasible=ok_t, thrower_arm_margin_deg_min=min(margins) if len(margins) == len(per) else None,
                           outlet_x_m=gtm.OUTLET_X + s, plume_to_crossing_m=1.29 - s)
                if ok_t:
                    handle = dict(dryer_arm.handle)
                    handle["axis_point_m"] = [handle["axis_point_m"][0] + s, handle["axis_point_m"][1], handle["axis_point_m"][2]]
                    dryer_arm.arm.move(lb, yaw)
                    sh = dryer_arm.arm.shoulder()
                    reach = REACH_M - min(np.linalg.norm(dryer_arm.arm.rod_frame(handle["axis_point_m"], handle["axis_dir"], dryer_arm.rod_axis,
                                                                                  ys, roll, sl)[1] - sh)
                                          for ys in pda.YSIGNS for roll in RIG_ROLLS for sl in RIG_SLIDES)
                    row["left_reach_margin_m"] = round(float(reach), 4)
                    if reach >= 0.0:
                        lrows = pda.scan(dryer_arm.arm, ShiftedMesh(dryer_arm.dryer, s), handle, dryer_arm.z_t, dryer_arm.rod_axis, tree,
                                         lambda *a: None, slides=RIG_SLIDES, rolls=RIG_ROLLS, stout_radius=STOUT_RADIUS_RIG, reach_m=REACH_M,
                                         evaluate_misses=False, outlet_x=gtm.OUTLET_X + s)
                        chosen, summary = left_summary(lrows)
                        row.update(left=summary, feasible=chosen is not None)
                        if chosen is not None:
                            row["smallest_margin_deg"] = float(min(row["thrower_arm_margin_deg_min"], chosen["ev"]["margin_deg"]))
                            found.append(row)
                    else:
                        row.update(feasible=False, note="every wrist frame of the grasp beyond the shoulder's reach: not solved")
                else:
                    row.update(feasible=False, note="the thrower fails at this facing: " + "; ".join(
                        "%s %s" % (tag, "+".join(per[tag]["fails"])) for tag in R29_TAGS if not per[tag]["feasible"]))
                rows.append(row)
                log(f"  s {s:.2f} angle {ang:4.1f} yaw {yaw:6.1f}: thrower {'ok' if ok_t else 'no'} (margin {row['thrower_arm_margin_deg_min']}), "
                    f"left ({lb[0]:.3f}, {lb[1]:.3f}) " + ("FEASIBLE margin %.1f" % row["smallest_margin_deg"] if row.get("feasible") else
                                                            ("reach %+.3f, wrist miss %s, fails %s" % (row.get("left_reach_margin_m", float('nan')),
                                                             row["left"].get("wrist_miss_mm_min") if row.get("left") else "-",
                                                             row["left"].get("fails_at_the_reaching_grasps") if row.get("left") else "-")
                                                             if ok_t else "thrower fails")) + f" ({time.time() - t0:.0f} s)")
            return found

        first_s = None
        for s in shifts:
            if scan_shift(s) and first_s is None:
                first_s = s
                if not args.all_shifts:
                    break
        s_star = first_s
        if first_s is not None and not args.all_shifts:
            prev = max([x for x in shifts if x < first_s], default=None)
            if prev is not None:
                for s in [round(prev + k * R29_REFINE, 3) for k in range(1, int(round((first_s - prev) / R29_REFINE)))]:
                    if scan_shift(s):
                        s_star = s
                        break
        entry = dict(base=list(base), rows=rows, first_solving_shift_m=first_s, solving_shift_m=s_star)
        r29["bases_tried"].append(entry)
        if s_star is not None:
            at = [r for r in rows if r.get("feasible") and abs(r["shift_m"] - s_star) < 1e-9]
            best = max(at, key=lambda r: r["smallest_margin_deg"])
            r29["chosen"] = dict(thrower_base=list(base), shift_m=s_star, angle_deg=best["angle_deg"], yaw_deg=best["yaw_deg"],
                                 left_base=best["left_base"], smallest_margin_deg=best["smallest_margin_deg"],
                                 thrower_arm_margin_deg_min=best["thrower_arm_margin_deg_min"], throws=best["throws"], left=best["left"],
                                 outlet_x_m=best["outlet_x_m"], plume_to_crossing_m=best["plume_to_crossing_m"],
                                 feasible_at_this_shift=[dict(angle_deg=r["angle_deg"], yaw_deg=r["yaw_deg"], smallest_margin_deg=r["smallest_margin_deg"])
                                                         for r in at])
            log(f"R29 CHOSEN: s {s_star:.2f} m, the angle {best['angle_deg']:g} deg (yaw {best['yaw_deg']:.1f}), the left base "
                f"({best['left_base'][0]:.4f}, {best['left_base'][1]:.4f}), the smallest margin {best['smallest_margin_deg']:.1f} deg")
            break
        # no s solves from this base: the nearest miss
        solved_rows = [r for r in rows if r.get("left") and r["left"].get("wrist_miss_mm_min") is not None]
        ok_rows = [r for r in rows if r["thrower_feasible"]]
        r29["nearest_miss"] = (min(solved_rows, key=lambda r: r["left"]["wrist_miss_mm_min"]) if solved_rows else
                               (max(ok_rows, key=lambda r: r.get("left_reach_margin_m", -9)) if ok_rows else
                                max(rows, key=lambda r: r["thrower_arm_margin_deg_min"] or -1e9)))
    r29["seconds"] = round(time.time() - t0, 1)
    return r29


def facing_before_review(base, angle_deg, jet_shift):
    """The facing of this scan's first version (517b692), kept only to report what the review's correction changed: the base line's
    normal toward the outlet POINT (0.675 + s, 1), which is the -y normal (the arms turned away from the jet) whenever the outlet point
    lies on the thrower's side of the line - on the 45 deg line for s below 0.225 m."""
    a = np.radians(angle_deg)
    d = np.array([-np.cos(a), np.sin(a)])
    ax = np.array([gtm.OUTLET_X + jet_shift, gtm.JET_Y])
    side = d[0] * (ax[1] - base[1]) - d[1] * (ax[0] - base[0])
    n = np.array([-d[1], d[0]]) if side > 0 else np.array([d[1], -d[0]])
    return round(float(np.degrees(np.arctan2(n[1], n[0]))) % 360.0, 9)


def facing_correction_text(entries):
    """The report's paragraph on the corrected facing: which rows of a scan the correction turned, and how many of them solve now."""
    turned = {}
    for entry in entries:
        for row in entry.get("rows", []):
            before = facing_before_review(tuple(entry["base"]), row["angle_deg"], row["shift_m"])
            if abs(before - row["yaw_deg"]) > 1e-6:
                turned.setdefault((tuple(entry["base"]), row["angle_deg"], row["yaw_deg"], before), []).append(row)
    if not turned:
        parts, solving = "none (every row's facing is the same under both rules)", []
    else:
        parts = "; ".join("the line %g deg at s %s (the yaw %.0f, the first version's %.0f)%s" % (
            ang, "%.2f-%.2f (%d rows)" % (min(r["shift_m"] for r in rows), max(r["shift_m"] for r in rows), len(rows)) if len(rows) > 1
            else "%.2f" % rows[0]["shift_m"],
            yaw, before, "" if len(turned) == 1 or len({k[0] for k in turned}) == 1 else " at the thrower (%.2f, %.2f)" % base[:2])
            for (base, ang, yaw, before), rows in sorted(turned.items(), key=lambda kv: (kv[0][1], kv[0][0])))
        solving = [r for rows in turned.values() for r in rows if r.get("feasible")]
    return ("**The facing corrected (the review of 517b692).** The first version of this scan faced both arms along the base line's normal toward "
            "the outlet POINT (0.675 + s, 1); on a line that the outlet point lies on the thrower's side of, that normal is the -y one and turned the "
            "arms away from the jet (on the 45 deg line it flipped between s 0.22 and 0.23, so the 45 deg rows at s 0.20-0.22 were never tried at the "
            "yaw 45). The ruled facing is the line's normal with the positive y component, toward the jet's axis line y = 1 "
            "(gen_throw_motion.rig_facing_deg: the yaw 90 - the angle, 180 for the line along y); every row of this section is evaluated under it "
            "(the scan rerun whole, no row of the first version kept). The rows the correction turned: %s. Of them %s."
            % (parts, "none meets every rule" if not solving else "%d meet every rule now: %s" % (
                len(solving), ", ".join("s %.2f at %g deg (the smallest margin %.1f deg)" % (r["shift_m"], r["angle_deg"], r["smallest_margin_deg"])
                                         for r in solving))))


def write_md_r29(rec, path, key="r29", title="The jet shifted (R29)"):
    """The section "The jet shifted (R29)" appended to the study's report (or the information scan beyond the smallest s)."""
    r = rec[key]
    L = ["", "## " + title, "",
         "The controller's ruling after the study: the gap stands at %.4f m and the jet moves. %s. %s. The jet's cylinder is translated "
         "along its axis by s (the outlet at 0.675 + s; the x1.6 dryer's mouth on it); s scanned over %s m, the base line's angle over "
         "%s deg (in 5 deg); the thrower's base first at the study's best. %s. %.0f s on the CPU."
         % (r["rules"]["spacing_m"], r["rules"]["order"], r["rules"]["facing"],
            "%g-%g" % (r["rules"]["shifts_m"][0], r["rules"]["shifts_m"][-1]), "%g-%g" % (r["rules"]["angles_deg"][0], r["rules"]["angles_deg"][-1]),
            r["rules"]["choice"], r["seconds"]), ""]
    L += [facing_correction_text(r["bases_tried"]), ""]
    c = r["chosen"]
    label = "**Chosen (R29):**" if key == "r29" else "**The first solving s of this information scan (not the placement; the ruling takes the smallest s of all, above):**"
    if c:
        L.append(label + " s = %.2f m (the outlet at x = %.3f m, the plume %.2f m from the outlet at the crossing), the line %g deg "
                 "from the x edge, both arms facing the yaw %.1f deg; the thrower at (%.2f, %.2f, %.2f), the dryer's arm at (%.4f, %.4f, %.2f); "
                 "the smallest joint margin %.1f deg (the thrower's %.1f; the left arm's %.1f, the grasp (%+d, %g, %.3f), %d fingers on the handle, "
                 "the right arm's path %.3f m, the jet %s m, the arm %.3f m from the dryer)."
                 % (c["shift_m"], c["outlet_x_m"], c["plume_to_crossing_m"], c["angle_deg"], c["yaw_deg"], *c["thrower_base"], *c["left_base"],
                    c["smallest_margin_deg"], c["thrower_arm_margin_deg_min"], c["left"]["chosen"]["joint_margin_deg"], c["left"]["chosen"]["ysign"],
                    c["left"]["chosen"]["roll_deg"], c["left"]["chosen"]["slide_m"], c["left"]["chosen"]["on_handle"], c["left"]["chosen"]["right_arm_m"],
                    "-" if c["left"]["chosen"]["jet_m"] is None else "%.3f" % c["left"]["chosen"]["jet_m"], c["left"]["chosen"]["arm_dryer_m"]))
        L.append("")
        L.append("The four throws at the chosen facing (the keep-outs against the shifted outlet):")
        L.append("")
        L.append("| throw | arm margin (deg) | arm to the axis until / after t_r (m) | hand after t_r (m) | dryer x1.6 (m) | elbow (m) |")
        L.append("| --- | --- | --- | --- | --- | --- |")
        for tag, m in c["throws"].items():
            f = lambda v: "-" if v is None else "%.3f" % v
            L.append("| rig_%s | %.1f (%s) | %s / %s | %s | %s | %.3f |" % (tag, m["arm_margin_deg_min"], m["arm_margin_joint"],
                                                                            f(m["arm_axis_until_release_m"]), f(m["arm_axis_after_release_m"]),
                                                                            f(m["hand_axis_after_release_m"]), f(m["dryer_mesh_m_min"]), m["elbow_rise_m_min"]))
        L.append("")
        if len(c["feasible_at_this_shift"]) > 1:
            L.append("The other pairs feasible at this s: " + "; ".join("the angle %g deg (yaw %.1f), the smallest margin %.1f deg" % (
                x["angle_deg"], x["yaw_deg"], x["smallest_margin_deg"]) for x in c["feasible_at_this_shift"] if x["angle_deg"] != c["angle_deg"]) + ".")
            L.append("")
    else:
        L.append("**No s up to %.2f m solves.** The nearest miss follows the table." % r["rules"]["shifts_m"][-1])
        L.append("")
    for entry in r["bases_tried"]:
        if "rows" not in entry:
            L.append("The thrower at (%.2f, %.2f, %.2f): %s" % (*entry["base"], entry["note"]))
            L.append("")
            continue
        L.append("### The thrower at (%.2f, %.2f, %.2f): the pairs tried (the first solving s %s, refined to %s)" % (
            *entry["base"], "none" if entry["first_solving_shift_m"] is None else "%.2f m" % entry["first_solving_shift_m"],
            "-" if entry["solving_shift_m"] is None else "%.2f m" % entry["solving_shift_m"]))
        L.append("")
        L.append("| s (m) | angle (deg) | yaw (deg) | left base (m) | the four throws: smallest margin, feasible | left reach margin (m) | grasps solved / reaching / feasible | wrist miss (mm) | what fails | feasible, smallest margin |")
        L.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
        for row in entry["rows"]:
            lf = row.get("left") or {}
            L.append("| %.2f | %g | %.1f | (%.3f, %.3f) | %s, %s | %s | %s | %s | %s | %s |" % (
                row["shift_m"], row["angle_deg"], row["yaw_deg"], row["left_base"][0], row["left_base"][1],
                "-" if row["thrower_arm_margin_deg_min"] is None else "%.1f" % row["thrower_arm_margin_deg_min"], "yes" if row["thrower_feasible"] else "no",
                "%+.3f" % row["left_reach_margin_m"] if "left_reach_margin_m" in row else "-",
                "%d / %d / %d" % (lf["solved"], lf["reach_the_wrist"], lf["feasible"]) if lf else "-",
                "%.1f" % lf["wrist_miss_mm_min"] if lf.get("wrist_miss_mm_min") is not None else "-",
                (", ".join("%s x%d" % kv for kv in lf.get("fails_at_the_reaching_grasps", {}).items()) or "-") if lf else row.get("note", "-")[:60],
                "YES, %.1f" % row["smallest_margin_deg"] if row.get("feasible") else "no"))
        L.append("")
    if r["nearest_miss"] and not c:
        n = r["nearest_miss"]
        lf = n.get("left") or {}
        L.append("### The nearest miss (R29)")
        L.append("")
        L.append("s %.2f m, the angle %g deg: the thrower %s; the dryer's arm at (%.3f, %.3f): %s" % (
            n["shift_m"], n["angle_deg"], "meets every rule" if n["thrower_feasible"] else "fails (" + n.get("note", "") + ")",
            n["left_base"][0], n["left_base"][1],
            ("the wrist missed by %.1f mm / %.2f deg at the nearest grasp, what fails at the reaching grasps: %s" % (
                lf["wrist_miss_mm_min"], lf["wrist_miss_deg"], lf.get("fails_at_the_reaching_grasps") or "nothing")) if lf.get("wrist_miss_mm_min") is not None
            else "every wrist frame beyond the shoulder's reach by %.3f m" % -n.get("left_reach_margin_m", 0.0)))
        L.append("")
    with open(path, "a", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L) + "\n")



# =============================================================================================== the margin scan (R30)
# The controller's ruling on the hand-back's concern (the dryer's arm's margin 2.8 deg at the ruled s = 0.24): one bounded scan for a
# better margin at a small s. s 0.20-0.30 m in 0.01, the line's angle 30-60 deg in 5 (the facing rig_facing_deg's: the +y normal, 90 - the
# angle), over three families:
# (1) each of the R26 study's 12 feasible thrower bases at its own level (the dryer's arm on the table); (2) the pair raised together on
# a common plate of 0.05 and 0.10 m under both bases (the throws re-solved at the raised base; rig_h106's 0.06 m block stands ON the
# plate); (3) the dryer's arm alone on a block of 0.05 and 0.10 m at the thrower (1.50, 0.40, 0.40). Every rule of R26 and R29 as
# before, the thrower's margin >= 10 deg a rule, the left arm's margin the scanned quantity. The choice: the smallest s at which the
# smallest margin over both arms is >= 10 deg, among ties the largest smallest margin, among equal margins the family (2) over (3)
# over (1); if none reaches 10 deg, the largest smallest margin found if it exceeds 2.8 deg by at least 5 deg; else the built
# placement (s = 0.24, 45 deg) stands.
R30_SHIFTS = tuple(round(s, 3) for s in np.arange(0.20, 0.30 + 1e-9, 0.01))
R30_ANGLES = tuple(float(a) for a in np.arange(30.0, 60.0 + 1e-9, 5.0))
R30_PLATES = (0.05, 0.10)
R30_LEFT_BLOCKS = (0.05, 0.10)
R30_MARGIN_DEG = 10.0
R30_BUILT = dict(shift_m=0.24, angle_deg=45.0, smallest_margin_deg=2.8)
R30_BETTER_BY_DEG = 5.0


def r30_families(rec):
    """The candidates: (family, label, the thrower's xy, the thrower's level (its block or plate height), h106's block, the left level)."""
    fams = []
    ok = [(c, c["facings"]["+y"]) for c in rec["thrower_candidates"] if c["facings"] and c["facings"]["+y"]["feasible"]]
    ok.sort(key=lambda cf: (-cf[1]["arm_margin_deg_min"]))
    for c, fr in ok:                                                   # (1): the 12 bases of the R26 window at their own level
        fams.append(dict(family=1, label="R26 base (%.2f, %.2f) on %s" % (c["base"][0], c["base"][1], "the table" if c["block_h"] == 0 else "a %.2f m block" % c["block_h"]),
                         thrower_xy=(c["base"][0], c["base"][1]), thrower_level=c["block_h"], h106_block=c["block_h"] + gtm.RIG_BLOCK_H_OF["h106"],
                         left_level=0.0, plate_h=0.0, left_block_h=0.0, r26_margin_deg=fr["arm_margin_deg_min"]))
    for p in R30_PLATES:                                               # (2): the pair on a common plate
        fams.append(dict(family=2, label="the pair on a %.2f m plate at (1.50, 0.40)" % p, thrower_xy=tuple(gtm.RIG_BASE[:2]), thrower_level=p,
                         h106_block=p + gtm.RIG_BLOCK_H_OF["h106"], left_level=p, plate_h=p, left_block_h=0.0))
    for b in R30_LEFT_BLOCKS:                                          # (3): the dryer's arm alone on a block
        fams.append(dict(family=3, label="the dryer's arm on a %.2f m block, the thrower at (1.50, 0.40, 0.40)" % b, thrower_xy=tuple(gtm.RIG_BASE[:2]),
                         thrower_level=0.0, h106_block=gtm.RIG_BLOCK_H_OF["h106"], left_level=b, plate_h=0.0, left_block_h=b))
    return fams


def study_r30(args, log, rec):
    """The R30 scan; the record's "r30" section."""
    t0 = time.time()
    thrower = Thrower(log)
    dryer_arm = DryerArm(log)
    shifts = R30_SHIFTS if args.shifts is None else tuple(args.shifts)
    angles = R30_ANGLES if args.angles is None else tuple(args.angles)
    fams = r30_families(rec)
    if args.bases is not None:
        fams = fams[:args.bases]
    if args.members is not None:                        # a slice of the family list: the scan split over processes, merged after
        a, b = (int(x) for x in args.members.split(":"))
        fams = fams[a:b]
    r30 = dict(rules=dict(shifts_m=list(shifts), angles_deg=list(angles), plates_m=list(R30_PLATES), left_blocks_m=list(R30_LEFT_BLOCKS),
                          margin_deg=R30_MARGIN_DEG, built=R30_BUILT, better_by_deg=R30_BETTER_BY_DEG, spacing_m=SPACING,
                          families="(1) the R26 window's 12 thrower bases at their own level, the dryer's arm on the table; (2) the pair on a common "
                                   "plate under both bases (the throws re-solved at the raised base, rig_h106's 0.06 m block on the plate); (3) the "
                                   "dryer's arm alone on a block at the thrower (1.50, 0.40, 0.40)",
                          choice="the smallest s at which the smallest margin over both arms is >= 10 deg; among ties the largest smallest margin; "
                                 "among equal margins the family 2 over 3 over 1; none: the largest smallest margin if it exceeds the built 2.8 deg "
                                 "by 5 deg, else the built placement stands",
                          dryer_clearance=R30_DRYER_CLEARANCE_RULE, left_margin=R30_LEFT_MARGIN_RULE),
               candidates=[], feasible=[], chosen=None, decision=None)
    all_rows = []
    for fam in fams:
        bx, by = fam["thrower_xy"]
        log(f"R30 family {fam['family']}: {fam['label']} ({time.time() - t0:.0f} s)")
        solved = {}
        for tag in R29_TAGS:
            bh = fam["h106_block"] if tag == "h106" else fam["thrower_level"]
            base = (bx, by, TABLE_BASE_Z + bh)
            m, motion, frames, t = thrower.solve(tag, base, SOLVE_YAW, bh, seed=args.seed, keep_frames=True)
            solved[tag] = (m, motion, frames, t, gtm.rig_throw(tag, gtm.RIG_Z_H[tag], (bx, by, TABLE_BASE_Z), SOLVE_YAW, bh))
            log(f"  {tag} at z {base[2]:.2f} (block {bh:g}): margin {None if m.get('arm_margin_deg_min') is None else round(m['arm_margin_deg_min'], 2)}, fails {m['fails']} ({time.time() - t0:.0f} s)")
        entry = dict(fam, rows=[], throws_at_yaw90={tag: {k: v for k, v in solved[tag][0].items() if k != 'arm_margin_per_joint_deg'} for tag in R29_TAGS})
        if any(solved[tag][1] is None for tag in R29_TAGS):
            entry["note"] = "a throw's hold is out of reach from this base: skipped"
            r30["candidates"].append(entry)
            continue
        tree = pda.right_path_tree_of([solved[tag][1] for tag in R29_TAGS])
        s_max = max(shifts)
        exact = {tag: thrower_at_shift(thrower, solved[tag][4], solved[tag][3], solved[tag][2], solved[tag][0], s_max) for tag in R29_TAGS}
        for s in shifts:
            geo = {}
            for tag in R29_TAGS:
                g = thrower_at_shift(thrower, solved[tag][4], solved[tag][3], solved[tag][2], solved[tag][0], s, dryer_bound=(s_max, exact[tag]["dryer_mesh_m_min"]))
                geo[tag] = g
            for ang in angles:
                tb = (bx, by, TABLE_BASE_Z + fam["thrower_level"])
                yaw = gtm.rig_facing_deg(tb, ang, s)
                lb = np.asarray(gtm.rig_left_base(tb, ang, SPACING, level=0.0))
                lb[2] = TABLE_BASE_Z + fam["left_level"]
                per = {tag: thrower.at_facing(geo[tag], SOLVE_YAW, yaw) for tag in R29_TAGS}
                ok_t = all(per[tag]["feasible"] for tag in R29_TAGS)
                margins = [per[tag]["arm_margin_deg_min"] for tag in R29_TAGS if per[tag].get("arm_margin_deg_min") is not None]
                row = dict(family=fam["family"], label=fam["label"], shift_m=s, angle_deg=ang, yaw_deg=yaw, thrower_base=[bx, by, tb[2]],
                           thrower_level_m=fam["thrower_level"], h106_block_m=fam["h106_block"], plate_h_m=fam["plate_h"], left_block_h_m=fam["left_block_h"],
                           left_base=[float(v) for v in lb], throws=per, thrower_feasible=ok_t,
                           thrower_arm_margin_deg_min=min(margins) if len(margins) == len(per) else None,
                           outlet_x_m=gtm.OUTLET_X + s, plume_to_crossing_m=1.29 - s)
                if ok_t:
                    handle = dict(dryer_arm.handle)
                    handle["axis_point_m"] = [handle["axis_point_m"][0] + s, handle["axis_point_m"][1], handle["axis_point_m"][2]]
                    dryer_arm.arm.move(lb, yaw)
                    sh = dryer_arm.arm.shoulder()
                    reach = REACH_M - min(np.linalg.norm(dryer_arm.arm.rod_frame(handle["axis_point_m"], handle["axis_dir"], dryer_arm.rod_axis, ys, roll, sl)[1] - sh)
                                          for ys in pda.YSIGNS for roll in RIG_ROLLS for sl in RIG_SLIDES)
                    row["left_reach_margin_m"] = round(float(reach), 4)
                    if reach >= 0.0:
                        saved = pda.TABLE_TOP_Z
                        pda.TABLE_TOP_Z = TABLE_TOP_Z + fam["left_level"]           # the links beyond link1 above the block's / plate's top
                        try:
                            lrows = pda.scan(dryer_arm.arm, ShiftedMesh(dryer_arm.dryer, s), handle, dryer_arm.z_t, dryer_arm.rod_axis, tree,
                                             lambda *a: None, slides=RIG_SLIDES, rolls=RIG_ROLLS, stout_radius=STOUT_RADIUS_RIG, reach_m=REACH_M,
                                             evaluate_misses=False, outlet_x=gtm.OUTLET_X + s)
                            chosen, summary = left_summary(lrows)
                        finally:
                            pda.TABLE_TOP_Z = saved
                        row.update(left=summary, feasible=chosen is not None)
                        if chosen is not None:
                            # the grasp with the largest margin among the feasible ones (the margin is what is scanned)
                            best_g = max((r for r in lrows if r["ok"]), key=lambda r: r["ev"]["margin_deg"])
                            row["left_best_margin"] = row_of(best_g)
                            row["smallest_margin_deg"] = float(min(row["thrower_arm_margin_deg_min"], best_g["ev"]["margin_deg"]))
                    else:
                        row.update(feasible=False, note="every wrist frame of the grasp beyond the shoulder's reach: not solved")
                else:
                    row.update(feasible=False, note="the thrower fails at this facing: " + "; ".join(
                        "%s %s" % (tag, "+".join(per[tag]["fails"])) for tag in R29_TAGS if not per[tag]["feasible"]))
                entry["rows"].append(row)
                all_rows.append(row)
                log(f"  f{fam['family']} s {s:.2f} angle {ang:4.1f} yaw {yaw:6.1f}: thrower {'ok' if ok_t else 'no'} ({row['thrower_arm_margin_deg_min']}), left "
                    f"({lb[0]:.3f}, {lb[1]:.3f}, {lb[2]:.2f}) " + ("FEASIBLE smallest margin %.1f" % row["smallest_margin_deg"] if row.get("feasible") else
                                                                  ("reach %+.3f, miss %s, fails %s" % (row.get("left_reach_margin_m", float('nan')),
                                                                   None if not row.get("left") else row["left"].get("wrist_miss_mm_min"),
                                                                   None if not row.get("left") else row["left"].get("fails_at_the_reaching_grasps")) if ok_t else "thrower fails"))
                    + f" ({time.time() - t0:.0f} s)")
        r30["candidates"].append(entry)
    r30 = r30_decide(r30)
    r30["seconds"] = round(time.time() - t0, 1)
    return r30


# The controller's ruling R31 (2026-11-03) on the R30 decision: the two s = 0.20 rows are a tie and the tie goes to the unmoved thrower.
# On R30's grid (5 deg in the angle, 2 cm in the base, 1 cm in s) smallest margins within R31_TIE_DEG of each other are a tie (one grid
# step moves them 1.6-2.5 deg), so R30 (b)'s second key does not separate 10.51 from 10.32; its family preference then decides, and within
# family 1 the thrower unmoved at its own level stands before a moved one (the ordering plate > block > moved thrower ranked moving the
# thrower last). The record keeps r30["chosen"] and r30["decision"] as the rule's pick and adds r30["ruling"] with the built row.
# the two rule texts of the R30 section (the reviewer's notes on b88cc07: whose clearance the bound serves, whose rule the left margin is)
R30_DRYER_CLEARANCE_RULE = ("the THROWER\'s arm and hand from the x1.6 dryer\'s mesh measured exactly at the largest s and bounded from below at the others by the shift\'s difference (the distance is 1-Lipschitz in the shift; the thrower\'s base and throws do not move with s); the dryer\'s arm is measured exactly at every s against the shifted mesh")
R30_LEFT_MARGIN_RULE = ("the row\'s left margin is the best feasible grasp\'s: the largest joint margin over the grasps of the row that keep every clearance (left_best_margin), not pose_dryer_arm.choose\'s pick (the most fingers on the slim part, then the margin rounded to whole degrees, then the nearest to roll -10 and slide 0.055), which the built pose takes and which can be another grasp of the same row")
R31_TIE_DEG = 1.0
R31_BUILT = dict(family=1, thrower_xy=(1.50, 0.40), thrower_level_m=0.0, shift_m=0.20, angle_deg=45.0)
R31_WHY = ["the thrower stays at the R26 best (1.50, 0.40) on the table - the window\'s best-margin base, 0.6 / 3.0 cm from the crossing scan\'s own (1.506, 0.430) at yaw 110, the first joint carrying the yaw 45 - with the margins 17.3/25.1/26.5/26.5 (the rule\'s pick moved it 2 / 3 cm further and onto a 0.05 m block, its margin 10.5 deg at the hold); the throw\'s record is the scan\'s (R27), the base the window\'s",
           "no block under the thrower at three depths (the bench's one level kept, but for h106's inherited 0.06 m block)",
           "the R29 and R30 sections then name one placement"]
R31_LEFT_NOTE = ("The dryer's arm's 10.3 deg meets R30's bar and is accepted as it is, elbow-down or not (S5's rules bound neither)")


def apply_r31(r30):
    """r30["ruling"]: R31 applied to the merged R30 section - the built row (the table base at s 0.20, 45 deg) with its numbers, the tie
    width, the reasons; the rule's own pick stays in r30["chosen"] / r30["decision"]."""
    rows = [row for e in r30["candidates"] for row in e.get("rows", [])]
    built = [row for row in rows if row["family"] == R31_BUILT["family"] and tuple(row["thrower_base"][:2]) == R31_BUILT["thrower_xy"]
             and abs(row["thrower_level_m"] - R31_BUILT["thrower_level_m"]) < 1e-12 and abs(row["shift_m"] - R31_BUILT["shift_m"]) < 1e-9
             and abs(row["angle_deg"] - R31_BUILT["angle_deg"]) < 1e-9]
    assert len(built) == 1 and built[0].get("feasible"), "R31 names a row the scan does not hold as feasible"
    r30["rules"]["dryer_clearance"] = R30_DRYER_CLEARANCE_RULE
    r30["rules"]["left_margin"] = R30_LEFT_MARGIN_RULE
    c = r30["chosen"]
    r30["ruling"] = dict(id="R31", date="2026-11-03", left_margin_rule="the scan's: " + R30_LEFT_MARGIN_RULE,
                         rule="on the scan's grid (5 deg in the angle, 2 cm in the base, 1 cm in s) smallest margins within tie_deg of each other "
                              "are a tie (one grid step moves them 1.6-2.5 deg), so R30 (b)'s second key does not separate them; the family "
                              "preference decides, and within family 1 the thrower unmoved at its own level stands before a moved one",
                         tie_deg=R31_TIE_DEG,
                         rule_pick=dict(thrower_base=c["thrower_base"], angle_deg=c["angle_deg"], yaw_deg=c["yaw_deg"], shift_m=c["shift_m"],
                                        smallest_margin_deg=c["smallest_margin_deg"]) if c else None,
                         margin_gap_deg=(round(c["smallest_margin_deg"] - built[0]["smallest_margin_deg"], 6) if c else None),
                         built=built[0], why=list(R31_WHY), left_note=R31_LEFT_NOTE,
                         placement="s = 0.20 m (the cylinder (0.80, 1, 1), the outlet x 0.875, the plume 1.09 m to the crossing), the thrower "
                                   "(1.50, 0.40, 0.40) on the table yawed 45 (rig_h106 on its 0.06 m block as in phase 2; no block at "
                                   "h093/h097/h100), the line 45 deg, the dryer's arm 0.5334 m along it at (1.1228292429, 0.7771707571, 0.40) "
                                   "yawed 45, the table y 0.2-1.7 (R29 (g) at this base)")
    return r30


# =============================================================================================== the grasp and the table (R32)
# The owner's two corrections after seeing h093's shell-only run rendered with the set (S8 Task 8d, R32): the arm attached at a side of
# the table (the hand demo's bench top turned to the base line with the arms at its edge, R32 (d) as the owner amended it: no rail plate,
# the near edge the line through the base plates' back edges) and the hand's hold of the dryer natural (ysign +1, the thumb on
# the handle pointing up toward the barrel, the hand high, R32 (a)); the dryer's arm's keep-out from the jet the plume's MEASURED edge
# plus 0.05 m (R32 (b), tool/plane/plume_edge.py); the placement stands if a grasp meets every rule at the built row with the joint
# margin >= 10 deg (R32 (c)), else the scans are rerun with the natural family and reported before anything is built. --r32 records
# the result from the tools' outputs (nothing is scanned here).
PLUME_EDGE_RIG = os.path.join(ASSET, "plume_edge_rig.json")
POSE_REPORT_RIG = os.path.join(ASSET, "dryer_arm_report_rig.json")


def r32_section(rec):
    """r32 from asset/aero/plume_edge_rig.json, dryer_arm_report_rig.json and the four hand_meta_rig_<tag>.json."""
    with open(PLUME_EDGE_RIG) as f:
        plume = json.load(f)
    with open(POSE_REPORT_RIG) as f:
        pose = json.load(f)
    metas = {}
    for tag in R29_TAGS:
        with open(os.path.join(ASSET, f"hand_meta_rig_{tag}.json")) as f:
            metas[tag] = json.load(f)
    g, fin, rig = pose["grip"], pose["final"], pose.get("rig", {})
    built = rec["r30"]["ruling"]["built"]
    stands = bool(not pose["problems"] and g["ysign"] == 1 and g.get("thumb", {}).get("ok") and fin["joint_margin_deg"] >= 10.0
                  and fin.get("jet_margin_m", -1.0) >= 0.0)
    m0 = metas["h100"]
    bench = m0["table"]["bench"]
    per_tag = {}
    for tag, m in metas.items():
        gl, lc = m["glide"], m["left"]["clearance"]
        per_tag[tag] = dict(right_arm_above_table_m=gl["right_arm_table"]["arm_min_above_top_m"], right_hand_above_table_m=gl["right_arm_table"]["hand_min_above_top_m"],
                            flight_table_m=gl["flight_over_table"]["min_gap_m"], flight_table_at_s=gl["flight_over_table"]["min_gap_at_s"],
                            footprint_left_at_s=gl["flight_over_table"].get("footprint_left_at_s"),
                            lowest_above_top_when_left_m=gl["flight_over_table"].get("lowest_vertex_above_top_when_footprint_left_m"),
                            right_block=({"arm_m": gl["right_arm_block"]["arm_min_m"], "flight_m": gl["flight_over_block"]["min_gap_m"]}
                                         if "right_arm_block" in gl else None),
                            left_arm_above_table_m=lc["table"]["arm_min_z_above_top_m"],
                            left_jet_edge_margin_m=lc["jet_axis"].get("edge_margin_min_m"), left_jet_edge_at=lc["jet_axis"].get("edge_at"),
                            left_hand_dryer_m=lc["dryer"]["hand"]["min_m"], left_arm_dryer_m=lc["dryer"]["arm"]["min_m"],
                            left_plane_m=lc["plane_until_release"]["min_m"], left_plane_required_m=lc["plane_until_release"].get("required_m"),
                            left_right_path_m=lc["right_arm_path"]["min_m"], left_right_path_pairs_m=lc["right_arm_path"]["vertex_pairs_m"])
    return dict(
        ruling="R32 (2026-11-03, (d) amended 22:55): the arm attached at the EDGE of the table (the hand demo's bench top turned to the base line, "
               "its near edge the line through the base plates' back edges, no rail plate); the hand's hold "
               "natural (the index toward the barrel, the thumb closed on the handle pointing up toward the barrel, the hand high); the "
               "dryer's arm's keep-out from the jet the plume's measured edge plus 0.05 m; the placement stands if a grasp meets every rule "
               "at the built row with the joint margin >= 10 deg, else the scans rerun with the natural family and reported first",
        plume_edge=dict(file=os.path.basename(PLUME_EDGE_RIG), run=plume["run"], frames=[(fr["frame"], fr["t_s"]) for fr in plume["frames"]],
                        threshold_m_s=plume["threshold_m_s"], probe=plume["probe"], scan_x_m=plume["scan"]["x_m"],
                        rig_x_m=plume["rig"]["x_m"], edge_radius_m=plume["rig"]["edge_radius_m"], held=plume["scan"]["envelope_held"],
                        per_frame_edge_m={str(fr["frame"]): [r["edge_m"] for r in fr["rows"]] for fr in plume["frames"]},
                        keep_out_margin_m=plume["rig"]["keep_out_margin_m"]),
        grasp=dict(ysign=g["ysign"], roll_deg=g["roll_deg"], slide_m=g["slide_m"], fingers_on_handle=g["fingers_on_handle"], thumb=g.get("thumb"),
                   index_to_barrel_m=g.get("index_to_barrel_m"), index_station_t_m=g.get("index_station_t_m"), natural=g.get("natural"),
                   joint_margin_deg=fin["joint_margin_deg"], joint_margin_joint=fin["joint_margin_joint"], elbow_rise_m=fin["elbow_rise_m"],
                   hand_dryer_m=fin["hand_dryer_m"], arm_dryer_m=fin["arm_dryer_m"], right_arm_path_m=fin["right_arm_path_m"],
                   jet_margin_m=fin.get("jet_margin_m"), jet_at=fin.get("jet_at"), jet_downstream_m=fin.get("jet_downstream_m"),
                   table_min_z_above_top_m=fin["table_min_z_above_top_m"], scan=pose["scan"], first_joint_deg=rig.get("first_joint_deg")),
        placement=dict(stands=stands, row=dict(shift_m=built["shift_m"], angle_deg=built["angle_deg"], yaw_deg=built["yaw_deg"],
                                              thrower_base=built["thrower_base"], left_base=built["left_base"]),
                       note="R32 (c): the built row (R31) tried first under (a) and (b); stands: a natural grasp meets every rule there with the "
                            "joint margin >= 10 deg, nothing moves and nothing is rescanned"),
        bench=dict(frame=bench["frame"], top_along_m=bench["top_along_m"], top_across_m=bench["top_across_m"], back_half_width_m=bench["back_half_width_m"],
                   top_corners_m=bench["top_corners_m"], top_z_m=m0["table"]["top_z_m"], thickness_m=m0["table"]["thickness_m"],
                   edge_coincidence=bench["edge_coincidence"], spare_m=bench["spare_m"], legs_m=m0["table"]["legs_m"], bases_m=m0["table"]["bases_m"],
                   block_h106_on_top=bool(metas["h106"].get("block")), block_h106=({k: metas["h106"]["block"][k] for k in ("corners_m", "along_m", "across_m", "height_m", "top_z_m")}
                                                                                   if metas["h106"].get("block") else None)),
        clearances=per_tag,
        r33="Ruling R33: the carried plane's clearance from the left hand and arm before the release is >= 0.05 m in the rig stage, proven by the shell-only "
            "run's exact contact check (the plane never touches the left hand); S5's and phase 2's 0.10 m was a plausibility margin that the natural "
            "grasp's higher hand no longer leaves at h093 and h097 (bake_hand.PLANE_LEFT_MIN_RIG, the record's plane_until_release.required_m)")


def write_md_r32(rec, path):
    r = rec["r32"]
    pe, g, b, pl = r["plume_edge"], r["grasp"], r["bench"], r["placement"]
    th = g["thumb"] or {}
    L = ["", "## The grasp and the table (R32)", "", r["ruling"] + ".", ""]
    L.append("**The plume's edge (R32 (b)).** Measured in the crossing scan's h100 run (%s) at the frames %s (t %s s), the speed |u| below %g m/s, "
             "scanning outward from the axis on %d rays every %g m; per station the largest ray, over the frames the largest (the envelope); the "
             "rig's curve is the scan's at x + %g m. The dryer's arm's keep-out is the edge plus %g m at each link vertex's x downstream of the "
             "outlet. The nearest link of the built pose: %s at x = %.3f m, %.3f m from the axis; the edge there %.3f m, the keep-out %.3f m, "
             "the margin %+.3f m."
             % (pe["run"], [f[0] for f in pe["frames"]], [f[1] for f in pe["frames"]], pe["threshold_m_s"], pe["probe"]["n_azimuth"], pe["probe"]["dr_m"],
                float(pe["rig_x_m"][0]) - float(pe["scan_x_m"][0]), pe["keep_out_margin_m"], g["jet_at"]["link"], g["jet_at"]["x_m"],
                g["jet_at"]["axis_m"], g["jet_at"]["edge_m"], g["jet_at"]["keep_out_m"], g["jet_margin_m"]))
    L.append("")
    L.append("| x downstream of the outlet (m) | x in the scan's run (m) | x in the rig (m) | edge radius, the envelope (m) | " + " | ".join(
        "frame %s" % k for k in pe["per_frame_edge_m"]) + " |")
    L.append("| --- | --- | --- | --- | " + " | ".join("---" for _ in pe["per_frame_edge_m"]) + " |")
    for i, (xs, xr, e) in enumerate(zip(pe["scan_x_m"], pe["rig_x_m"], pe["edge_radius_m"])):
        L.append("| %.2f | %.3f | %.3f | %s | %s |" % (xs - pe["scan_x_m"][0], xs, xr, "-" if e is None else "%.3f%s" % (e, " (held)" if pe["held"][i] else ""),
                                                    " | ".join("-" if v[i] is None else "%.3f" % v[i] for v in pe["per_frame_edge_m"].values())))
    L.append("")
    L.append("**The grasp (R32 (a)).** ysign %+d, roll %g deg, slide %.3f m, %d fingers on the handle's slim part; the thumb's pad (%s) %.2f mm from the "
             "handle (within %.1f mm, not inside: %s; its point at t = %.3f m on the handle, %.3f m from the barrel's axis), the thumb pointing along "
             "the handle toward the barrel with the component %+.2f; the index finger %.1f mm from the barrel, its knuckle at t = %.3f m (the stout "
             "root ends at about -0.013 m: the hand as high as the root allows); the joint margin %.1f deg (%s), the elbow %+.3f m against the "
             "shoulder-wrist line, the hand %.2f mm and the arm %.0f mm from the dryer, the links %.3f m from the four throws' paths, %.1f mm above "
             "the table; the first joint %.1f deg. The scan: %d candidates (ysign +1 only), %d with every clearance; polished in turn: %s."
             % (g["ysign"], g["roll_deg"], g["slide_m"], g["fingers_on_handle"], th.get("pad_link"), 1e3 * th.get("pad_m", float("nan")),
                1e3 * th.get("within_m", float("nan")), th.get("ok"), th.get("handle_t_m", float("nan")), th.get("radial_from_barrel_axis_m", float("nan")),
                th.get("tip_toward_barrel", float("nan")), 1e3 * (g["index_to_barrel_m"] or float("nan")), g["index_station_t_m"] or float("nan"),
                g["joint_margin_deg"], g["joint_margin_joint"], g["elbow_rise_m"], 1e3 * g["hand_dryer_m"], 1e3 * g["arm_dryer_m"], g["right_arm_path_m"],
                1e3 * g["table_min_z_above_top_m"], g["first_joint_deg"] or float("nan"), g["scan"]["candidates"], g["scan"]["feasible"],
                "; ".join("roll %g slide %.3f (%d fingers, %.1f deg): the thumb %.2f mm, %s" % (t["roll_deg"], t["slide_m"], t["on_handle"], t["margin_deg"],
                                                                                 1e3 * t["thumb_pad_m"], "accepted" if t["accepted"] else "set aside")
                          for t in (g.get("natural") or {}).get("tried", []))))
    L.append("")
    L.append("**The placement (R32 (c)).** %s" % ("The built row stands: the natural grasp above meets every rule at s = %.2f m, the line %g deg, "
                                                "both arms yawed %g, with the joint margin %.1f deg (>= 10); nothing moves and nothing was rescanned."
                                                % (pl["row"]["shift_m"], pl["row"]["angle_deg"], pl["row"]["yaw_deg"], g["joint_margin_deg"]) if pl["stands"]
                                                else "No natural grasp meets every rule at the built row with the joint margin >= 10 deg: the scans are to be "
                                                     "rerun with the natural family under (b) and reported before anything is built (R32 (c))."))
    L.append("")
    ec = b["edge_coincidence"]
    L.append("**The table (R32 (d), as the owner amended it).** The hand demo's bench top turned to the base line with the arms at its edge: %g m along "
             "the line centred on the pair, %g m across it in the facing direction from its near edge - the line through the back edges of the two "
             "base plates, %.4f m behind the base centres (the base link's mesh footprint: the left plate's back edge defines the edge, the right "
             "plate's is %+.1f mm off it, both from the base links' visual meshes, 0.200 m along the line by 0.070 m along the facing; the tolerance %g m) - "
             "its corners %s, %g m thick with "
             "its top at z = %.4f m (the bases' level, the base mesh's underside, as before; no rail plate); the bases %s and %s on it, rig_h106's "
             "0.06 m block on it; the base centres %.4f m from the near edge, %.3f m from the table's ends along the line (the plates %.3f m); the "
             "legs (0.04 m, inset 0.03 m at the turned corners, drawn only) at %s."
             % (b["top_along_m"], b["top_across_m"], b["back_half_width_m"], 1e3 * ec["right_m"],
                ec["tolerance_m"], ", ".join("(%.3f, %.3f)" % tuple(c) for c in b["top_corners_m"]), b["thickness_m"], b["top_z_m"], b["bases_m"]["right"],
                b["bases_m"]["left"], b["spare_m"]["base_centres_to_near_edge"], b["spare_m"]["base_centres_to_end_along_line"],
                b["spare_m"]["base_plates_to_end_along_line"], ", ".join("(%.3f, %.3f)" % (0.5 * (l[0][0] + l[1][0]), 0.5 * (l[0][1] + l[1][1])) for l in b["legs_m"])))
    L.append("")
    L.append("The clearances against the bench, per throw (the bakes' records). " + r["r33"] + ".")
    L.append("")
    L.append("| throw | right arm / hand above the top (m) | flight over the top (m) at t_r + (s) | the footprint left at t_r + (s), the lowest vertex above the top then (m) | "
             "block: arm / flight (m) | left arm above the top (m) | left links to the axis: margin over the edge + 0.05 (m) at | left hand / arm to the dryer (m) | left to the right path (m) | "
             "left to the carried plane (m; >= 0.05, R33) |")
    L.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for tag, c in r["clearances"].items():
        ja = c["left_jet_edge_at"] or {}
        L.append("| rig_%s | %.3f / %.3f | %.3f at %.3f | %s | %s | %.3f | %+.3f at %s x %.3f (%.3f from the axis, the edge %.3f) | %.4f / %.3f | %.3f (pairs %.3f) | %.4f |"
                 % (tag, c["right_arm_above_table_m"], c["right_hand_above_table_m"], c["flight_table_m"], c["flight_table_at_s"],
                    "-" if c["footprint_left_at_s"] is None else "%.3f, %.3f" % (c["footprint_left_at_s"], c["lowest_above_top_when_left_m"]),
                    "-" if c["right_block"] is None else "%.3f / %.3f" % (c["right_block"]["arm_m"], c["right_block"]["flight_m"]), c["left_arm_above_table_m"],
                    c["left_jet_edge_margin_m"] if c["left_jet_edge_margin_m"] is not None else float("nan"), ja.get("link", "-"), ja.get("x_m", float("nan")),
                    ja.get("axis_m", float("nan")), ja.get("edge_m", float("nan")), c["left_hand_dryer_m"], c["left_arm_dryer_m"], c["left_right_path_m"],
                    c["left_right_path_pairs_m"], c["left_plane_m"]))
    L.append("")
    with open(path, "a", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L) + "\n")


def r30_decide(r30):
    """The feasible pairs, the choice (R30 (b)) and the nearest misses from the candidates' rows (also after a merge of slices)."""
    all_rows = [row for e in r30["candidates"] for row in e.get("rows", [])]
    feasible = [r for r in all_rows if r.get("feasible")]
    r30["feasible"] = [dict(family=r["family"], shift_m=r["shift_m"], angle_deg=r["angle_deg"], yaw_deg=r["yaw_deg"], thrower_base=r["thrower_base"],
                            left_base=r["left_base"], smallest_margin_deg=r["smallest_margin_deg"], thrower_arm_margin_deg_min=r["thrower_arm_margin_deg_min"],
                            left_margin_deg=r["left_best_margin"]["joint_margin_deg"]) for r in feasible]
    pref = {2: 0, 3: 1, 1: 2}
    good = [r for r in feasible if r["smallest_margin_deg"] >= R30_MARGIN_DEG]
    if good:
        s_min = min(r["shift_m"] for r in good)
        at = [r for r in good if abs(r["shift_m"] - s_min) < 1e-9]
        best = max(at, key=lambda r: (round(r["smallest_margin_deg"], 6), -pref[r["family"]]))
        r30["decision"] = "a pair reaches %g deg: the smallest such s %.2f m" % (R30_MARGIN_DEG, s_min)
    elif feasible and max(r["smallest_margin_deg"] for r in feasible) >= R30_BUILT["smallest_margin_deg"] + R30_BETTER_BY_DEG:
        best = max(feasible, key=lambda r: (round(r["smallest_margin_deg"], 6), -pref[r["family"]], -r["shift_m"]))
        r30["decision"] = "no pair reaches %g deg; the largest smallest margin %.1f deg exceeds the built 2.8 deg by %g deg or more" % (
            R30_MARGIN_DEG, best["smallest_margin_deg"], R30_BETTER_BY_DEG)
    else:
        best = None
        r30["decision"] = ("no pair reaches %g deg and none betters the built 2.8 deg by %g deg (the best %s): the built placement s = 0.24 m, 45 deg stands"
                           % (R30_MARGIN_DEG, R30_BETTER_BY_DEG, "%.1f" % max(r["smallest_margin_deg"] for r in feasible) if feasible else "none feasible"))
    r30["chosen"] = best
    # the nearest misses of the failing (s, angle) pairs per family: the best left margin or the wrist miss
    for entry in r30["candidates"]:
        rows = entry.get("rows", [])
        fe = [r for r in rows if r.get("feasible")]
        entry["best_smallest_margin_deg"] = max((r["smallest_margin_deg"] for r in fe), default=None)
        missed = [r for r in rows if not r.get("feasible") and r.get("left") and r["left"].get("wrist_miss_mm_min") is not None]
        entry["nearest_miss"] = (min(missed, key=lambda r: r["left"]["wrist_miss_mm_min"]) if missed else None)
    return r30


def write_md_r30(rec, path):
    r = rec["r30"]
    ru = r["rules"]
    L = ["", "## The margin scan (R30)", "",
         "The controller's ruling on the hand-back's concern (the dryer's arm's margin 2.8 deg at s = 0.24): s %s m in 0.01, the line's angle %s deg in 5 "
         "(the facing the line's +y normal toward the jet's axis, 90 - the angle: the rule as the review of 517b692 corrected it; the scan ran whole "
         "under it, the slices begun under the first version's rule - the normal toward the outlet point, which turned the arms away from the jet on "
         "the lines of 50 deg and more and on the 45 deg line below s 0.23 - were stopped and none of their rows is here), three families: %s. %s. %s. "
         "%s. %.0f s on the CPU."
         % ("%g-%g" % (ru["shifts_m"][0], ru["shifts_m"][-1]), "%g-%g" % (ru["angles_deg"][0], ru["angles_deg"][-1]), ru["families"], ru["choice"],
            ru["dryer_clearance"], ru.get("left_margin", R30_LEFT_MARGIN_RULE), r["seconds"]), ""]
    L.append("**Decision:** " + r["decision"] + ".")
    L.append("")
    if r.get("ruling"):
        ru31, b = r["ruling"], r["ruling"]["built"]
        g = b["left_best_margin"]
        L.append("**The ruling (%s).** The two s = %.2f m rows are a tie and the tie goes to the unmoved thrower: %s. The rule's pick (%s) is "
                 "the row above; the pair stands at %s. The built row: family %d, s = %.2f m, the line %g deg, both arms facing the yaw %.1f deg; "
                 "the thrower at (%.2f, %.2f, %.2f) (its level %g m, rig_h106's block %g m), the dryer's arm at (%.4f, %.4f, %.2f); the smallest "
                 "joint margin %.1f deg (the thrower's %.1f, the left arm's %.1f - the best feasible grasp's, the scan's rule; the built pose takes "
                 "pose_dryer_arm.choose's grasp, which may differ - with the grasp (%+d, %g, %.3f), %d fingers on the handle, the right "
                 "arm's path %.3f m, the jet %s m, the arm %.3f m from the dryer, the elbow %+.3f m against the shoulder-wrist line); the gap to the "
                 "rule's pick %.2f deg, within the tie's %g. The reasons, in this order: %s. %s."
                 % (ru31["id"], b["shift_m"], ru31["rule"],
                    "the thrower (%.2f, %.2f) at %g deg, %.1f deg" % (*ru31["rule_pick"]["thrower_base"][:2], ru31["rule_pick"]["angle_deg"],
                                                                     ru31["rule_pick"]["smallest_margin_deg"]) if ru31.get("rule_pick") else "none",
                    ru31["placement"], b["family"], b["shift_m"], b["angle_deg"], b["yaw_deg"], *b["thrower_base"], b["thrower_level_m"],
                    b["h106_block_m"], *b["left_base"], b["smallest_margin_deg"], b["thrower_arm_margin_deg_min"], g["joint_margin_deg"],
                    g["ysign"], g["roll_deg"], g["slide_m"], g["on_handle"], g["right_arm_m"], "-" if g["jet_m"] is None else "%.3f" % g["jet_m"],
                    g["arm_dryer_m"], g["elbow_rise_m"], ru31["margin_gap_deg"] or 0.0, ru31["tie_deg"],
                    "; ".join("(%d) %s" % (i + 1, w) for i, w in enumerate(ru31["why"])), ru31["left_note"]))
        L.append("")
    c = r["chosen"]
    if c:
        g = c["left_best_margin"]
        L.append("**The placement (R30):** family %d (%s): s = %.2f m (the outlet at x = %.3f m, the plume %.2f m from the outlet at the crossing), the line "
                 "%g deg from the x edge, both arms facing the yaw %.1f deg; the thrower at (%.2f, %.2f, %.2f) (its level %g m, rig_h106's block %g m), the "
                 "dryer's arm at (%.4f, %.4f, %.2f) (plate %g m, its block %g m); the smallest joint margin %.1f deg (the thrower's %.1f, the left arm's %.1f "
                 "- the best feasible grasp's, the scan's rule - with the grasp (%+d, %g, %.3f), %d fingers on the handle, the right arm's path %.3f m, "
                 "the jet %s m, the arm %.3f m from the dryer)."
                 % (c["family"], c["label"], c["shift_m"], c["outlet_x_m"], c["plume_to_crossing_m"], c["angle_deg"], c["yaw_deg"], *c["thrower_base"],
                    c["thrower_level_m"], c["h106_block_m"], *c["left_base"], c["plate_h_m"], c["left_block_h_m"], c["smallest_margin_deg"],
                    c["thrower_arm_margin_deg_min"], g["joint_margin_deg"], g["ysign"], g["roll_deg"], g["slide_m"], g["on_handle"], g["right_arm_m"],
                    "-" if g["jet_m"] is None else "%.3f" % g["jet_m"], g["arm_dryer_m"]))
        L.append("")
    L.append("Every feasible pair of the scan (the smallest margin over both arms):")
    L.append("")
    L.append("| family | s (m) | angle (deg) | yaw (deg) | thrower base (m) | left base (m) | thrower margin (deg) | left margin (deg; the best feasible grasp's) | smallest (deg) |")
    L.append("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for f in sorted(r["feasible"], key=lambda f: (-f["smallest_margin_deg"], f["shift_m"])):
        L.append("| %d | %.2f | %g | %.1f | (%.2f, %.2f, %.2f) | (%.4f, %.4f, %.2f) | %.1f | %.1f | %.1f |" % (
            f["family"], f["shift_m"], f["angle_deg"], f["yaw_deg"], *f["thrower_base"], *f["left_base"], f["thrower_arm_margin_deg_min"], f["left_margin_deg"],
            f["smallest_margin_deg"]))
    if not r["feasible"]:
        L.append("| (none) | | | | | | | | |")
    L.append("")
    L.append("Per family member: the best smallest margin, and the nearest miss among the failing pairs:")
    L.append("")
    L.append("| family | member | the four throws at yaw 90 (arm margins) | best smallest margin (deg) | nearest miss |")
    L.append("| --- | --- | --- | --- | --- |")
    for e in r["candidates"]:
        th = e.get("throws_at_yaw90", {})
        marg = "/".join("%.1f" % th[t]["arm_margin_deg_min"] if th.get(t, {}).get("arm_margin_deg_min") is not None else "miss" for t in R29_TAGS)
        n = e.get("nearest_miss")
        nm = ("s %.2f angle %g: wrist miss %.1f mm / %.2f deg, fails %s" % (n["shift_m"], n["angle_deg"], n["left"]["wrist_miss_mm_min"], n["left"]["wrist_miss_deg"],
              n["left"].get("fails_at_the_reaching_grasps") or "-")) if n else ("-" if "rows" in e else e.get("note", "-"))
        L.append("| %d | %s | %s | %s | %s |" % (e["family"], e["label"], marg, "-" if e.get("best_smallest_margin_deg") is None else "%.1f" % e["best_smallest_margin_deg"], nm))
    L.append("")
    with open(path, "a", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(L) + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--x", type=float, nargs="+", default=None, help="the thrower's base x values to scan (default the grid)")
    ap.add_argument("--y", type=float, nargs="+", default=None, help="... y values")
    ap.add_argument("--blocks", type=float, nargs="+", default=None, help="... block heights (default %s)" % (BLOCKS,))
    ap.add_argument("--facings", nargs="+", default=None, choices=sorted(FACINGS), help="the facings (default all four)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--r29", action="store_true", help="the jet shifted (ruling R29): the (s, angle) scan on the study's record, "
                                                      "the record's r29 section and the report's section appended")
    ap.add_argument("--shifts", type=float, nargs="+", default=None, help="--r29: the shifts s to scan, m (default %s)" % (R29_SHIFTS,))
    ap.add_argument("--angles", type=float, nargs="+", default=None, help="--r29: the line angles, deg (default 0-90 in 5)")
    ap.add_argument("--bases", type=int, default=None, help="--r29: try at most this many thrower bases (default all of the window)")
    ap.add_argument("--r30", action="store_true", help="the margin scan (ruling R30) on the study's record: the record's r30 section and the "
                                                      "report's section appended")
    ap.add_argument("--members", default=None, metavar="A:B", help="--r30: this slice of the family list only (the scan split over processes)")
    ap.add_argument("--r31", action="store_true", help="record the ruling R31 on the merged R30 section (r30.ruling: the built row, the tie, the reasons)")
    ap.add_argument("--r32", action="store_true", help="record R32 (the plume's edge, the natural grasp, the placement's verdict, the bench) from the "
                                                       "tools' outputs: asset/aero/plume_edge_rig.json, dryer_arm_report_rig.json, hand_meta_rig_*.json")
    ap.add_argument("--r30-merge", nargs="+", default=None, metavar="JSON",
                    help="merge the r30 sections of these records (the slices) into --out's record, decide, and write the report")
    ap.add_argument("--all-shifts", action="store_true", help="--r29: scan every shift given (no stop at the first solving one, no refinement): information")
    ap.add_argument("--r29-key", default="r29", help="--r29: the record's key the scan is written under (default r29)")
    ap.add_argument("--no-refine", dest="refine", action="store_false",
                    help="skip the fine grid (%g m) around the thrower's feasible coarse points" % REFINE_STEP)
    ap.add_argument("--out", default=OUT_JSON, help="the record (default asset/aero/rig_placement_study.json)")
    ap.add_argument("--md", default=OUT_MD, help="the report (default handoff/s8/rig-placement-study.md)")
    a = ap.parse_args(argv)

    def log(msg):
        print(msg, flush=True)

    if a.r30_merge:                            # the slices of the R30 scan merged, the decision taken on all of them
        with open(a.out) as f:
            rec = json.load(f)
        parts = []
        for path in a.r30_merge:
            with open(path) as f:
                parts.append(json.load(f)["r30"])
        r30 = dict(parts[0])
        r30["candidates"] = [e for part in parts for e in part["candidates"]]
        r30["seconds"] = round(sum(part["seconds"] for part in parts), 1)
        r30["seconds_note"] = "the slices' CPU times summed (%s run in parallel)" % len(parts)
        rec["r30"] = apply_r31(r30_decide(r30))
        with open(a.out, "w", encoding="ascii", newline="\n") as f:
            json.dump(rec, f, indent=1)
            f.write("\n")
        write_md(rec, a.md)
        write_md_r29(rec, a.md)
        if "r29_beyond" in rec:
            write_md_r29(rec, a.md, key="r29_beyond", title="Every shift (R29, information: s 0.10-0.60 all scanned under the corrected facing, no stop)")
        write_md_r30(rec, a.md)
        if "r32" in rec:
            write_md_r32(rec, a.md)
        log("R30: " + rec["r30"]["decision"])
        log(f"wrote {a.out} and {a.md}")
        return 0
    if a.r32:                                  # R32: the grasp, the plume's edge, the placement's verdict and the bench from the tools' outputs
        with open(a.out) as f:
            rec = json.load(f)
        rec["r32"] = r32_section(rec)
        with open(a.out, "w", encoding="ascii", newline="\n") as f:
            json.dump(rec, f, indent=1)
            f.write("\n")
        write_md(rec, a.md)
        write_md_r29(rec, a.md)
        if "r29_beyond" in rec:
            write_md_r29(rec, a.md, key="r29_beyond", title="Every shift (R29, information: s 0.10-0.60 all scanned under the corrected facing, no stop)")
        write_md_r30(rec, a.md)
        write_md_r32(rec, a.md)
        log("R32: the placement %s; the grasp ysign %+d roll %g slide %.3f, the margin %.1f deg" % (
            "stands" if rec["r32"]["placement"]["stands"] else "DOES NOT stand", rec["r32"]["grasp"]["ysign"], rec["r32"]["grasp"]["roll_deg"],
            rec["r32"]["grasp"]["slide_m"], rec["r32"]["grasp"]["joint_margin_deg"]))
        log(f"wrote {a.out} and {a.md}")
        return 0
    if a.r31:                                  # the ruling R31 recorded on the merged R30 section (the record and the report rewritten)
        with open(a.out) as f:
            rec = json.load(f)
        rec["r30"] = apply_r31(rec["r30"])
        with open(a.out, "w", encoding="ascii", newline="\n") as f:
            json.dump(rec, f, indent=1)
            f.write("\n")
        write_md(rec, a.md)
        write_md_r29(rec, a.md)
        if "r29_beyond" in rec:
            write_md_r29(rec, a.md, key="r29_beyond", title="Every shift (R29, information: s 0.10-0.60 all scanned under the corrected facing, no stop)")
        write_md_r30(rec, a.md)
        if "r32" in rec:
            write_md_r32(rec, a.md)
        log("R31: the built row " + json.dumps({k: rec["r30"]["ruling"]["built"][k] for k in ("thrower_base", "angle_deg", "yaw_deg", "shift_m", "smallest_margin_deg")}))
        log(f"wrote {a.out} and {a.md}")
        return 0
    if a.r30:                                  # the margin scan (R30) on the study's record
        with open(a.out) as f:
            rec = json.load(f)
        rec["r30"] = study_r30(a, log, rec)
        with open(a.out, "w", encoding="ascii", newline="\n") as f:
            json.dump(rec, f, indent=1)
            f.write("\n")
        write_md(rec, a.md)
        write_md_r29(rec, a.md)
        if "r29_beyond" in rec:
            write_md_r29(rec, a.md, key="r29_beyond", title="Every shift (R29, information: s 0.10-0.60 all scanned under the corrected facing, no stop)")
        write_md_r30(rec, a.md)
        log("R30: " + rec["r30"]["decision"])
        log(f"wrote {a.out} and {a.md} in {rec['r30']['seconds']:.0f} s")
        return 0
    if a.r29:                                  # the jet shifted (R29): the scan on the study's record, the record and the report extended
        with open(a.out) as f:
            rec = json.load(f)
        rec[a.r29_key] = study_r29(a, log, rec)
        with open(a.out, "w", encoding="ascii", newline="\n") as f:
            json.dump(rec, f, indent=1)
            f.write("\n")
        write_md(rec, a.md)
        write_md_r29(rec, a.md)
        if "r29_beyond" in rec:
            write_md_r29(rec, a.md, key="r29_beyond", title="Every shift (R29, information: s 0.10-0.60 all scanned under the corrected facing, no stop)")
        c = rec[a.r29_key]["chosen"]
        log("R29 CHOSEN: s %.2f m, the angle %g deg, the left base %s, the smallest margin %.1f deg"
            % (c["shift_m"], c["angle_deg"], c["left_base"], c["smallest_margin_deg"]) if c
            else "R29: NO s SOLVES (the nearest miss is in the record)")
        log(f"wrote {a.out} and {a.md} in {rec[a.r29_key]['seconds']:.0f} s")
        return 0
    rec = study(a, log)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w", encoding="ascii", newline="\n") as f:
        json.dump(rec, f, indent=1)
        f.write("\n")
    os.makedirs(os.path.dirname(os.path.abspath(a.md)), exist_ok=True)
    write_md(rec, a.md)
    c = rec["chosen"]
    log("CHOSEN: thrower %s facing %s, the dryer's arm %s, the smallest margin %.1f deg" % (c["thrower_base"], c["facing"], c["left_base"], c["smallest_margin_deg"])
        if c else "NO PLACEMENT MEETS EVERY RULE (the nearest miss and the smallest change are in the record)")
    log(f"wrote {a.out} and {a.md} in {rec['seconds']:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
