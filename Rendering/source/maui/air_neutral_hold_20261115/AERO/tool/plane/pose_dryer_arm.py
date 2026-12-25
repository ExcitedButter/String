#!/usr/bin/env python
"""The left arm's pose holding the dryer (S5 Task 1): the left YAM arm with the Sharpa hand in a power grasp of the
dryer's handle, a static pose by IK, written as asset/aero/dryer_arm_pose.npz (the link transforms tool/plane/bake_hand.py
bakes into the static collider and the viewer's arm) and dryer_arm_report.json.

    uv sync --project tool/plane --group robot
    uv run --project tool/plane python tool/plane/pose_dryer_arm.py     # -> asset/aero/dryer_arm_pose.npz, dryer_arm_report.json
    uv run --project tool/plane python tool/plane/pose_dryer_arm.py --dryer-tag rig --base X Y 0.4 --yaw 90 --rod-radius 0.014 \
        --slides 0.015 0.025 0.035 0.045 0.055 0.065 --right-motion asset/aero/throw_motion_rig_h093.npz ... (S8 Task 8a: the rig's
        left arm holding the x1.6 dryer from the rig's base -> dryer_arm_pose_rig.npz, dryer_arm_report_rig.json)

The robot model is the hand demo's (tool/robot, asset/aero/robot): `gen_throw_motion.Robot` over the Newton bench, side
"left", its base on the table at BASE = (0.45, 1.45, 0.4) m (the plan's Global Constraints: near that point; the right
arm's is (1.0, 0.55, 0.4)). The dryer is tool/plane/gen_dryer.py's (asset/aero/dryer.obj and dryer.json): the barrel's axis
+x through (0.6, 1, 1), the handle below it and 107 degrees from the nozzle direction.

The grasp, in three steps.

1. The hand's shape, a template. In the wrist frame (x the way the fingers flex, y across the knuckles, pinky at +y; the
   left hand's thumb at -y, z along the open fingers) the four fingers and the thumb are closed round a rod of radius
   ROD_RADIUS parallel to y: by least squares over the 17 finger and thumb joints and the rod's position (x_a, z_a)
   in the wrist's xz plane, every vertex of the hand's visual meshes kept ROD_GAP outside the rod and every phalanx of
   the fingers, the thumb's and the palm touching it (their nearest vertex to the rod's surface at ROD_GAP). The prior
   is a loose fist; the joints stay inside their limits (the demo's), a few degrees of margin from them. The rod is 9
   mm: the tightest fist the joint limits allow round the dryer's slim grip (radius 6.5-9 mm, dryer.json).
2. The wrist's pose, a family. The rod is the handle's axis; the hand's lateral axis y lies along it, the index
   finger toward the barrel (ysign +1: the natural left-hand grip; -1, the index toward the handle's tail, is scanned too
   and recorded: the arm cannot reach it), the hand rolled by `roll` about the axis and slid by `slide` along it from
   the handle's centroid. For each (ysign, roll, slide) the wrist's frame follows in closed form (the rod's position in
   the wrist frame is the template's) and the arm's 6 joints by yam_kin's bounded least squares: the wrist's position and
   axes (hard terms), the arm's links clear of the jet's axis (JET_KEEP_OUT, the one-sided terms of gen_throw_motion) and
   the elbow above the shoulder-wrist line. The candidates are measured on the visual meshes: IK residual, joint margins,
   the hand against the dryer, the arm against the dryer, the jet's axis downstream of the outlet, the table, the right
   arm's path (the committed motion's links, 4 times interpolated). The choice: among the candidates that reach the
   wrist exactly and keep every clearance, the largest joint margin among those that put the most fingers on the handle's
   slim part (the margins are all large; the grip decides).
3. The polish. With the arm fixed, the 17 hand joints are moved by least squares against the dryer's true mesh: no vertex of
   the hand closer than POLISH_GAP inside its surface (a signed distance by the closest triangle's normal), each finger
   and the thumb attracted to the surface within POLISH_NEAR, the template as the prior. The hand then touches the handle
   and does not penetrate it (the exact test, collider against mesh, is the bake's).

S8 Task 8d (ruling R32): --natural is the owner's grasp and nothing else - ysign +1 (the index toward the barrel, the thumb pointing
up toward it), the four fingers AND the thumb closed on the handle: after the polish the thumb's pad (thumb_DP / thumb_elastomer)
within POLISH_NEAR of the handle's surface and not inside it, its tip pointing with a positive component along the handle toward
the barrel (thumb_contact, recorded), the hand high on the handle (among the rows with every clearance and the joint margin >=
NATURAL_MIN_MARGIN_DEG, the most fingers on the slim part, then the smallest slide: the index finger just under the handle's stout
root below the barrel; the gap of the index to the barrel recorded), the roll scanned as before; a grasp whose penetration the polish
cannot resolve is set aside for the next (the bake's exact test decides). --plume-edge FILE is R32 (b): the dryer's arm's keep-out
from the jet is the plume's MEASURED edge (tool/plane/plume_edge.py, the rig's curve) plus PLUME_MARGIN at each link vertex's x
downstream of the outlet, in the IK terms and in the measurement (jet_margin_m, the nearest link's x and distance beside the edge).

The base's yaw is chosen last: the arm's first joint is a rotation about the vertical through the base, so a yaw offset
and the first joint are interchangeable; the base is turned until the first joint is 0 (the arm "faces" the grip)
and the arm is solved again (the world pose is the same).

Output dryer_arm_pose.npz (one frame; F = 1, L = 43 links, the link names `left_...` of the URDF): t [1], side, joint_names
[28], joint_q [1, 28], joint_lower / joint_upper, link_names [L], link_R [1, L, 3, 3], link_p [1, L, 3] (world <- link,
metres), base_p [3], base_yaw_deg, base_T [4, 4], and the grip: grip_ysign, grip_roll_deg, grip_slide_m,
grip_rod_radius_m, grip_rod_axis_wrist_m [2] (x_a, z_a), grip_template_q [17], grip_handle_point_m, grip_handle_dir.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import bake_hand  # noqa: E402  (the visual meshes, sample_faces; numpy, scipy and trimesh only)
import gen_throw_motion as gtm  # noqa: E402

ASSET = gtm.ASSET
URDF = os.path.join(ASSET, "robot", "yam_sharpa_left.urdf")
DRYER_OBJ = os.path.join(ASSET, "dryer.obj")
DRYER_JSON = os.path.join(ASSET, "dryer.json")
MOTION = os.path.join(ASSET, "throw_motion.npz")
RIGHT_URDF = os.path.join(ASSET, "robot", "yam_sharpa_right.urdf")

BASE_DEFAULT = (0.45, 1.45, 0.4)   # m: on the table, near the plan's (0.45, 1.45, 0.4); the IK turns it
ROD_RADIUS = 0.009                 # m: the template's rod
ROD_GAP = 0.0005                   # m: the hand's vertices at least this far outside the rod, the contacts at this distance
SAMPLE_STEP = 0.012                # m: surface samples of the link meshes (thinned to SAMPLE_VOXEL)
SAMPLE_VOXEL = 0.004
RIGHT_SAMPLE_VOXEL = 0.008
JOINT_MARGIN = 0.05                # rad (2.9 deg): the hand joints' bounds inside the joint limits
POLISH_GAP = 0.001                 # m: no hand vertex closer than this inside the dryer's surface after the polish
POLISH_NEAR = 0.0012               # m: the fingers' attraction target, their nearest vertex's distance to the surface
POLISH_REACH = 0.012               # m: no attraction beyond this distance (fingers off the handle keep the template)
POLISH_CUTOFF = 0.03               # m: signed distances are exact below this
SIGN_SPACING = 0.0015              # m: the dryer's surface samples for the signed distance's candidates
SIGN_NEIGHBOURS = 5                # their nearest neighbours' triangles are the candidates
ROLLS_DEG = tuple(float(r) for r in np.arange(-40.0, 31.0, 10.0))
SLIDES_M = (0.035, 0.045, 0.055, 0.065)
YSIGNS = (+1, -1)
CLEAR_ARM_DRYER = 0.008            # m: the arm's links (not the hand) from the dryer's mesh
CLEAR_RIGHT = 0.11                 # m: scan filter (the plan's 0.1 m plus the samples' resolution)
CLEAR_JET = gtm.JET_KEEP_OUT + 0.01
TABLE_TOP_Z = 0.4063               # m: the plan's table top (the base mesh's underside)
THUMB_PAD = ("thumb_DP", "thumb_elastomer")                  # R32 (a): the thumb's pad, closed on the handle
INDEX_LINKS = ("index_PP", "index_MP", "index_DP", "index_elastomer")
PLUME_MARGIN = 0.05                # m: R32 (b): the keep-out is the plume's measured edge plus this
NATURAL_MIN_MARGIN_DEG = 10.0      # deg: R30's bar, the natural grasp's rows below it are not chosen (R32 (c))
THUMB_TOL = 1e-4                   # m: the thumb pad's distance may exceed POLISH_NEAR by this (the least squares' landing)
THUMB_TILT_DEG = 70.0              # deg: the natural grasp's thumb, tilted from "straight up the handle" toward the rod so that its pad lands on
                                   # the handle's upper part, not past the handle's top on the barrel (the thumb is longer than the handle above the hand)
WRIST_TOL_MM, WRIST_TOL_DEG = 1.0, 0.5
FINGERS = ("index", "middle", "ring", "pinky")
HAND_FIRST = "hand_flange"


# ------------------------------------------------------------------------------------------------ inputs
def load_dryer(path=DRYER_OBJ, record=DRYER_JSON):
    """The dryer's mesh (V, F) and its sidecar record."""
    V, F = bake_hand.read_obj(path)
    with open(record) as f:
        return V, F, json.load(f)


def thin(P, cell):
    """One sample per voxel of side `cell` (the hand's meshes are dense: three samples per tiny triangle)."""
    k = np.floor(P / cell).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return P[np.sort(idx)]


class SignedMesh:
    """Signed distances to a triangle mesh with outward winding, below a cutoff: the distance to the closest triangle among
    the owners of the surface samples nearest to the point (a k-d tree of samples SIGN_SPACING apart, so the exact
    closest triangle is missed only where two are within that spacing of equally close, and then by less than it),
    negative when the point is behind that triangle's plane (inside, for a closed mesh away from its edges)."""

    def __init__(self, V, F, spacing=SIGN_SPACING, k=SIGN_NEIGHBOURS):
        V, F = np.asarray(V, float), np.asarray(F)
        self.T = V[F]
        n = np.cross(self.T[:, 1] - self.T[:, 0], self.T[:, 2] - self.T[:, 0])
        self.n = n / np.maximum(np.linalg.norm(n, axis=1), 1e-300)[:, None]
        P, self.own = bake_hand.sample_faces(self.T, spacing)
        self.tree, self.k = cKDTree(P), k
        self.lo, self.hi = V.min(0), V.max(0)

    def sdist(self, P, cutoff=POLISH_CUTOFF):
        P = np.asarray(P, float)
        out = np.full(len(P), float(cutoff))
        near = np.flatnonzero(np.all((P > self.lo - cutoff) & (P < self.hi + cutoff), axis=1))
        if len(near) == 0:
            return out
        Q = P[near]
        _, idx = self.tree.query(Q, k=self.k, distance_upper_bound=cutoff + 0.002)
        ok = idx < len(self.own)
        if not ok.any():
            return out
        tri = self.own[np.where(ok, idx, 0)]                                   # [n, k]
        best = np.full(len(Q), np.inf)
        sgn = np.ones(len(Q))
        for j in range(self.k):
            T = self.T[tri[:, j]]
            cp = gtm.closest_on_triangles(Q, T[:, 0], T[:, 1], T[:, 2])
            d = np.where(ok[:, j], np.linalg.norm(Q - cp, axis=1), np.inf)
            better = d < best
            s = np.where(np.einsum("ij,ij->i", Q - cp, self.n[tri[:, j]]) < 0.0, -1.0, 1.0)
            best, sgn = np.where(better, d, best), np.where(better, s, sgn)
        got = np.isfinite(best)
        out[near[got]] = np.minimum(sgn[got] * best[got], cutoff)
        return out


# ------------------------------------------------------------------------------------------------ the plume's edge (R32 (b))
class PlumeEdge:
    """The plume's measured edge r_edge(x) (tool/plane/plume_edge.py's record, its `rig` curve: the x of the rig's jet) and the
    dryer's arm's keep-out r_edge(x) + margin, held constant beyond the last station; no rule upstream of the outlet."""

    def __init__(self, path, margin=PLUME_MARGIN):
        with open(path) as f:
            self.rec = json.load(f)
        rig = self.rec["rig"]
        self.path, self.margin = path, float(margin)
        self.x = np.asarray(rig["x_m"], float)
        self.r = np.asarray([np.nan if v is None else v for v in rig["edge_radius_m"]], float)
        ok = np.isfinite(self.r)
        self.x, self.r = self.x[ok], self.r[ok]
        self.outlet_x = float(rig["outlet_x_m"])

    def radius(self, x):
        return np.interp(x, self.x, self.r)

    def keep_out(self, x):
        return self.radius(x) + self.margin

    def margins(self, X):
        """Per point downstream of the outlet: the distance from the axis less the keep-out there (NaN upstream)."""
        X = np.asarray(X, float)
        r = np.hypot(X[:, 1] - gtm.JET_Y, X[:, 2] - gtm.JET_Z)
        m = r - self.keep_out(X[:, 0])
        return np.where(X[:, 0] >= self.outlet_x, m, np.nan), r


# ------------------------------------------------------------------------------------------------ the robot
class LeftArm:
    """The left arm of the bench with its link meshes (the URDF's visuals), their surface samples, the rod grasp's
    kinematics and the checks."""

    def __init__(self, base=BASE_DEFAULT, yaw_deg=-75.0, urdf=URDF):
        self.robot = gtm.Robot(base, yaw_deg, side="left")
        self.kin = self.robot.kin
        self.names = self.kin.names
        self.visuals = bake_hand.load_visuals(urdf)
        self.meshes, self.samples = {}, {}
        for b, n in enumerate(self.names):
            key = "left_" + n
            if key in self.visuals:
                V, F = self.visuals[key]
                P, _ = bake_hand.sample_faces(V[F], SAMPLE_STEP)
                self.meshes[b], self.samples[b] = (V, F), thin(P, SAMPLE_VOXEL)
        self.hand_links = [b for b in self.samples if b >= self.kin.b(HAND_FIRST)]
        self.arm_links = [b for b in self.samples if b < self.kin.b(HAND_FIRST)]
        k = self.kin
        self.finger_vars = []
        for f in FINGERS:
            self.finger_vars += [k.jidx[f"{f}_MCP_FE"], k.jidx[f"{f}_PIP"], k.jidx[f"{f}_DIP"]]
        self.thumb_vars = [k.jidx[n] for n in ("thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP")]
        self.hand_vars = self.finger_vars + self.thumb_vars

    def set_yaw(self, yaw_deg):
        r = self.robot
        r.yaw = float(yaw_deg)
        r.R = gtm.rot_z(np.radians(r.yaw)) @ r.R_base_bench.T

    def move(self, base, yaw_deg):
        """The base elsewhere (S8 Task 8a's placement study moves one arm over the candidates instead of building the bench again)."""
        self.robot.B = np.asarray(base, float)
        self.set_yaw(yaw_deg)

    def shoulder(self, q=None):
        """The shoulder's (link2's origin) place in the rig, m, at the joints q (the home pose by default)."""
        return self.pose(self.kin.home() if q is None else q)[1][self.kin.b("link2")]

    def pose(self, q):
        """(R [L, 3, 3], p [L, 3]) of every link in the rig, metres."""
        return self.robot.link_poses(self.kin.fk(q))

    # ------------------------------------------------------------------------------ the template (step 1)
    def template(self, log, rod_radius=ROD_RADIUS, gap=ROD_GAP, thumb_along=False, thumb_tilt_deg=0.0):
        """The closed hand and the rod's place in the wrist frame: (hand joints [17], (x_a, z_a) m, the fit's record). With `thumb_along`
        (R32 (a): the natural hold of a hair dryer) the thumb is not wrapped round the rod with the fingers but laid ALONG it toward -y
        (the barrel's side for ysign +1: the thumb pointing up toward the barrel), its pad (THUMB_PAD) touching the rod's surface; the
        four fingers and the palm close round the rod as before; `thumb_tilt_deg` tilts the thumb's target direction from -y toward the
        rod (the direction from the thumb's MCP to the rod's axis in the wrist's xz plane), so that a thumb longer than the handle above
        the hand lands its pad on the handle rather than past it on the barrel."""
        tilt = np.radians(thumb_tilt_deg)
        k = self.kin
        w = k.b("hand_wrist")
        rho, g = 100.0 * rod_radius, 100.0 * gap                      # cm: the bench's unit
        lo = k.lo[self.hand_vars] + JOINT_MARGIN
        hi = k.hi[self.hand_vars] - JOINT_MARGIN
        prior = np.zeros(17)
        prior[:12] = np.tile([1.1, 1.3, 0.8], 4)
        prior[12:] = [0.9, 0.0, 0.5, 0.0, 0.6] if not thumb_along else [0.3, 0.0, 0.1, 0.0, 0.1]
        groups = {f: [b for b in self.hand_links if self.names[b] in (f"{f}_PP", f"{f}_MP", f"{f}_DP", f"{f}_elastomer")]
                  for f in FINGERS}
        thumb = [b for b in self.hand_links if self.names[b] in ("thumb_PP", "thumb_DP", "thumb_elastomer")]
        pad = [b for b in self.hand_links if self.names[b] in THUMB_PAD]
        palm = [b for b in self.hand_links if self.names[b] == "hand_C_MC"]
        b_pp = self.kin.b("thumb_PP")

        # the samples are in the links' frames in metres (a coarser set for the fit); the bench's FK is in centimetres
        loc = {b: 100.0 * self.samples[b][::2] for b in self.hand_links}

        def residuals(z):
            q = np.zeros(k.n_q)
            q[self.hand_vars] = z[:17]
            xa, za = z[17], z[18]
            fk = k.fk(q)
            r, near = [], {}
            for b in self.hand_links:
                X = loc[b] @ fk.R[b].T + fk.p[b]
                X = (X - fk.p[w]) @ fk.R[w]                           # the wrist frame, cm
                d = np.hypot(X[:, 0] - xa, X[:, 2] - za)
                r.append(3.0 * np.maximum(rho + g - d, 0.0))
                near[b] = d.min()
            for grp in list(groups.values()) + ([thumb] if not thumb_along else []) + [palm]:
                for b in grp:
                    r.append(np.array([near[b] - rho - g]))
            if thumb_along:                                       # the pad on the rod, the thumb pointing along -y
                r.append(np.array([2.0 * (min(near[b] for b in pad) - rho - g)]))
                tip = np.vstack([loc[b] @ fk.R[b].T + fk.p[b] for b in pad]).mean(0) - fk.p[b_pp]
                tip = fk.R[w].T @ tip
                tip = tip / max(np.linalg.norm(tip), 1e-9)
                mcp = fk.R[w].T @ (fk.p[b_pp] - fk.p[w])                      # the thumb's MCP in the wrist frame, cm
                to_rod = np.array([xa - mcp[0], 0.0, za - mcp[2]])
                to_rod = to_rod / max(np.linalg.norm(to_rod), 1e-9)
                thumb_target = np.cos(tilt) * np.array([0.0, -1.0, 0.0]) + np.sin(tilt) * to_rod
                r.append(3.0 * (tip - thumb_target))
            r.append(0.02 * (z[:17] - prior))
            return np.concatenate(r)

        z0 = np.concatenate([np.clip(prior, lo + 0.02, hi - 0.02), [3.0, 10.0]])
        lb, ub = np.concatenate([lo, [-1.0, 4.0]]), np.concatenate([hi, [7.0, 16.0]])
        t0 = time.time()
        res = least_squares(residuals, z0, bounds=(lb, ub), method="trf", diff_step=1e-4, max_nfev=150)
        z = res.x
        log(f"template: rod {1e3 * rod_radius:g} mm, cost {res.cost:.4f} in {res.nfev} evaluations ({time.time() - t0:.0f} s), "
            f"rod axis at x = {z[17]:.2f}, z = {z[18]:.2f} cm in the wrist frame")
        rec = dict(rod_radius_m=rod_radius, rod_gap_m=gap, cost=float(res.cost), nfev=int(res.nfev),
                   **({} if not thumb_along else dict(thumb_along=True, thumb_tilt_deg=float(thumb_tilt_deg))),
                   rod_axis_wrist_m=[float(z[17]) / 100.0, float(z[18]) / 100.0],
                   hand_q_deg=dict(zip([k.joint_names[i] for i in self.hand_vars], [float(np.degrees(x)) for x in z[:17]])),
                   joint_margin_deg=float(np.degrees(np.minimum(z[:17] - k.lo[self.hand_vars], k.hi[self.hand_vars] - z[:17]).min())))
        return z[:17].copy(), (float(z[17]) / 100.0, float(z[18]) / 100.0), rec

    # ------------------------------------------------------------------------------ the wrist's frame (step 2)
    @staticmethod
    def rod_frame(handle_point, handle_dir, rod_axis_wrist, ysign, roll_deg, slide):
        """The wrist's rotation and origin (rig): the wrist frame's y along the handle (ysign * its direction), rolled by
        roll_deg about it, the rod through the handle's point `slide` from the centroid at (x_a, 0, z_a) of the wrist."""
        d = np.asarray(handle_dir, float)
        x0 = np.cross(np.array([0.0, 1.0, 0.0]), d)
        x0 /= np.linalg.norm(x0)
        y = ysign * d
        R0 = np.column_stack([x0, y, np.cross(x0, y)])
        a = np.radians(roll_deg)
        K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
        Rw = (np.eye(3) + np.sin(a) * K + (1.0 - np.cos(a)) * K @ K) @ R0
        pw = np.asarray(handle_point, float) + slide * d - Rw @ np.array([rod_axis_wrist[0], 0.0, rod_axis_wrist[1]])
        return Rw, pw

    def solve_arm(self, q_init, Rw, pw, elbow=True, outlet_x=gtm.OUTLET_X, plume=None):
        """The arm's 6 joints for the wrist frame (Rw, pw): position and axes hard, the jet's keep-out (downstream of `outlet_x`: the
        record's outlet, or the rig's shifted one, R29; with `plume` the measured edge plus its margin at each vertex's x, R32 (b))
        and the elbow soft."""
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Rw, pw
        terms = gtm.wrist_terms(self.robot, T, q_init, w_post=1e-3)
        fk = self.kin.fk(q_init)
        terms += gtm.jet_keep_out_terms(self.robot, fk, outlet_x=outlet_x,
                                        **({} if plume is None else dict(keep_out=plume.keep_out)))
        if elbow:
            terms.append(gtm.elbow_up_term(self.robot, fk))
        return self.kin.solve(q_init, self.kin.ARM, terms, max_nfev=300).q

    def wrist_error(self, q, Rw, pw):
        R, p = self.pose(q)
        w = self.kin.b("hand_wrist")
        return 1e3 * float(np.linalg.norm(p[w] - pw)), gtm.rot_err_deg(R[w], Rw)

    def evaluate(self, q, dryer, right=None, outlet_x=gtm.OUTLET_X, plume=None):
        """The candidate's measurements on the link meshes (see the module docstring); the jet's axis downstream of `outlet_x`; with
        `plume` (R32 (b)) also jet_margin_m, the smallest distance-less-keep-out over the links' vertices and samples downstream of the
        outlet, and jet_at, where it is (the link, its x, the distance from the axis, the edge and the keep-out there)."""
        k = self.kin
        R, p = self.pose(q)
        hd = ad = jet = zmin = np.inf
        hand_pts, all_pts = [], []
        pm, pm_at = np.inf, None
        for b, P in self.samples.items():
            X = P @ R[b].T + p[b]
            sd = dryer.sdist(X)
            if plume is not None:
                Vb = self.meshes[b][0] @ R[b].T + p[b]
                XX = np.vstack([X, Vb])
                mm, rr = plume.margins(XX)
                if np.isfinite(mm).any():
                    i = int(np.nanargmin(mm))
                    if mm[i] < pm:
                        pm, pm_at = float(mm[i]), dict(link=self.names[b], x_m=float(XX[i, 0]), axis_m=float(rr[i]),
                                                        edge_m=float(plume.radius(XX[i, 0])), keep_out_m=float(plume.keep_out(XX[i, 0])))
            if b in self.hand_links:
                hd = min(hd, float(sd.min()))
                hand_pts.append(X)
            elif b > k.b("link1"):
                ad = min(ad, float(sd.min()))
            if b > k.b("link1"):
                zmin = min(zmin, float(X[:, 2].min()))
            all_pts.append(X)
            V, F = self.meshes[b]
            jet = min(jet, gtm.jet_axis_distance(V @ R[b].T + p[b], F, x0=outlet_x)[0])
        lim = np.minimum(q[:6] - k.lo[:6], k.hi[:6] - q[:6])
        sh, el, wr = p[k.b("link2")], p[k.b("link3")], p[k.b("hand_wrist")]
        e = (wr - sh) / np.linalg.norm(wr - sh)
        nn = np.array([0.0, 0.0, 1.0]) - e * e[2]
        nn /= np.linalg.norm(nn)
        out = dict(hand_dryer_m=hd, arm_dryer_m=ad, jet_m=jet, zmin_m=zmin, margin_deg=float(np.degrees(lim.min())),
                   margin_joint=k.joint_names[int(np.argmin(lim))], elbow_rise_m=float(nn @ (el - sh)))
        if plume is not None:
            out.update(jet_margin_m=pm, jet_at=pm_at)
        if right is not None:
            out["right_m"] = float(right.query(np.vstack(all_pts))[0].min())
        return out

    # ------------------------------------------------------------------------------ the natural grasp's measures (R32 (a))
    def thumb_contact(self, q, dryer, handle, barrel_limit):
        """The thumb's pad against the dryer: its nearest sample's signed distance and link, whether that point lies on the handle (its
        station t within the handle's range and farther from the barrel's axis than the barrel's radial limit), and the thumb's
        direction (from thumb_PP's origin to the pad's mean vertex) along the handle toward the barrel (-axis_dir), unit; ok when the
        pad is within POLISH_NEAR (+ THUMB_TOL) of the surface, not inside, on the handle, pointing toward the barrel."""
        R, p = self.pose(q)
        d = np.asarray(handle["axis_dir"], float)
        a0 = np.asarray(handle["axis_point_m"], float)
        best = (np.inf, None, None)
        pts = []
        for b in self.hand_links:
            if self.names[b] not in THUMB_PAD:
                continue
            X = np.vstack([self.samples[b] @ R[b].T + p[b], self.meshes[b][0] @ R[b].T + p[b]])
            pts.append(X)
            sd = dryer.sdist(X)
            i = int(np.argmin(sd))
            if sd[i] < best[0]:
                best = (float(sd[i]), self.names[b], X[i])
        pad_m, link, pt = best
        t = float((pt - a0) @ d)
        radial = float(np.hypot(pt[1] - gtm.JET_Y, pt[2] - gtm.JET_Z))
        below = float(gtm.JET_Z - pt[2])                                  # the handle is the mesh more than 0.035 m below the barrel's axis (gen_dryer)
        on_handle = bool(handle["t_min_m"] - 0.005 <= t <= handle["t_max_m"] + 0.005 and below >= 0.035 - 0.003)
        tip = np.vstack(pts).mean(0) - p[self.kin.b("thumb_PP")]
        tip /= max(np.linalg.norm(tip), 1e-12)
        toward = float(tip @ (-d))
        ok = bool(0.0 < pad_m <= POLISH_NEAR + THUMB_TOL and on_handle and toward > 0.0)
        return dict(pad_m=pad_m, pad_link=link, point_m=[float(v) for v in pt], handle_t_m=t, radial_from_barrel_axis_m=radial,
                    below_barrel_axis_m=below, on_handle=on_handle, tip_dir=[float(v) for v in tip], tip_toward_barrel=toward,
                    within_m=POLISH_NEAR + THUMB_TOL, ok=ok)

    def index_gap(self, q, barrel, handle):
        """The index finger's nearest distance to the barrel's faces (its upper edge against the barrel's underside) and the index
        knuckle's station on the handle (index_PP's origin projected on the axis)."""
        R, p = self.pose(q)
        gap = np.inf
        for b in self.hand_links:
            if self.names[b] in INDEX_LINKS:
                X = np.vstack([self.samples[b] @ R[b].T + p[b], self.meshes[b][0] @ R[b].T + p[b]])
                gap = min(gap, float(np.abs(barrel.sdist(X, cutoff=0.2)).min()))
        d, a0 = np.asarray(handle["axis_dir"], float), np.asarray(handle["axis_point_m"], float)
        return dict(index_to_barrel_m=gap, index_station_t_m=float((p[self.kin.b("index_PP")] - a0) @ d))

    # ------------------------------------------------------------------------------ the polish (step 3)
    def polish(self, q, dryer, z_template, log, thumb_pad=False):
        """Hand joints against the dryer's true mesh with the arm fixed: no penetration, fingers attracted to the handle; with
        `thumb_pad` (R32 (a)) the thumb's pad (THUMB_PAD) has its own attraction to POLISH_NEAR, weighted twice the groups'."""
        k = self.kin
        lo, hi = k.lo[self.hand_vars] + JOINT_MARGIN, k.hi[self.hand_vars] - JOINT_MARGIN
        hl = self.hand_links
        groups = {f: [b for b in hl if self.names[b] in (f"{f}_PP", f"{f}_MP", f"{f}_DP", f"{f}_elastomer")] for f in FINGERS}
        groups["thumb"] = [b for b in hl if self.names[b] in ("thumb_CMC_VL", "thumb_MC", "thumb_MCP_VL", "thumb_PP",
                                                              "thumb_DP", "thumb_elastomer")]
        groups["palm"] = [b for b in hl if self.names[b] == "hand_C_MC"]
        if thumb_pad:
            groups["thumb_pad"] = [b for b in hl if self.names[b] in THUMB_PAD]
        sub = {b: self.samples[b] for b in hl}

        def residuals(z):
            qq = q.copy()
            qq[self.hand_vars] = z
            R, p = self.pose(qq)
            sd = {}
            r = []
            for b in hl:
                s = dryer.sdist(sub[b] @ R[b].T + p[b])
                sd[b] = float(s.min())
                r.append(np.array([30.0 * max(POLISH_GAP - sd[b], 0.0)]))
            for g, bs in groups.items():
                m = min(sd[b] for b in bs)
                r.append(np.array([(6.0 if g == "thumb_pad" else 3.0) * (min(m, POLISH_REACH) - POLISH_NEAR)]))
            r.append(0.05 * (z - z_template))
            return np.concatenate(r)

        z0 = np.clip(z_template, lo + 1e-3, hi - 1e-3)
        t0 = time.time()
        r0 = residuals(z0)
        res = least_squares(residuals, z0, bounds=(lo, hi), method="trf", diff_step=2e-3, max_nfev=40)
        log(f"polish: cost {0.5 * float(r0 @ r0):.5f} -> {res.cost:.5f} in {res.nfev} evaluations ({time.time() - t0:.0f} s)")
        return res.x, dict(cost_before=0.5 * float(r0 @ r0), cost_after=float(res.cost), nfev=int(res.nfev),
                           hand_q_change_deg_max=float(np.degrees(np.abs(res.x - z_template).max())))


# ------------------------------------------------------------------------------------------------ the right arm's path
def right_path_points(m, vis):
    """Surface samples of the right arm and hand over a throw `m` (a motion's arrays: link_names, link_R, link_p), the frames
    interpolated 4 times; `vis` the right URDF's visuals (bake_hand.load_visuals)."""
    names = [str(n) for n in m["link_names"]]
    pts = []
    for key, (V, F) in vis.items():
        if key not in names:
            continue
        k = names.index(key)
        P, _ = bake_hand.sample_faces(V[F], SAMPLE_STEP)
        P = thin(P, RIGHT_SAMPLE_VOXEL)
        W = np.einsum("fij,nj->fni", m["link_R"][:, k], P) + m["link_p"][:, k][:, None, :]
        for s in (0.0, 0.25, 0.5, 0.75):
            pts.append((W[:-1] * (1 - s) + W[1:] * s).reshape(-1, 3))
    return np.vstack(pts)


def right_path_tree(motion=MOTION, urdf=RIGHT_URDF):
    """A k-d tree of surface samples of the right arm and hand over the committed throw, the frames interpolated 4 times. `motion`
    may be several files (S8 Task 8a: the left arm is checked against the three rig throws' paths at once)."""
    vis = bake_hand.load_visuals(urdf)
    pts = []
    for path in ([motion] if isinstance(motion, (str, os.PathLike)) else list(motion)):
        with np.load(path) as z:
            m = {k: z[k] for k in z.files}
        pts.append(right_path_points(m, vis))
    return cKDTree(np.vstack(pts))


def right_path_tree_of(motions, urdf=RIGHT_URDF):
    """The tree of right_path_tree from motions already in memory (dicts with link_names, link_R, link_p)."""
    vis = bake_hand.load_visuals(urdf)
    return cKDTree(np.vstack([right_path_points(m, vis) for m in motions]))


# ------------------------------------------------------------------------------------------------ the search
def feasible(ev, err):
    jet_ok = (ev["jet_margin_m"] >= 0.0) if "jet_margin_m" in ev else (ev["jet_m"] >= CLEAR_JET)     # R32 (b): the measured edge + 0.05
    return (err[0] < WRIST_TOL_MM and err[1] < WRIST_TOL_DEG and ev["arm_dryer_m"] >= CLEAR_ARM_DRYER
            and jet_ok and ev["right_m"] >= CLEAR_RIGHT and ev["zmin_m"] >= TABLE_TOP_Z + 0.002)


STOUT_RADIUS = 0.012               # m: a handle station wider than this is the stout root (the fitted dryer's: the root 15.8 mm, the
                                   # grip 4.7-8.7 mm); S8 Task 8a scales it with the dryer (x1.6: 19.2 mm; the root 23-25, the grip 10-14)
REACH_M = 0.64                     # m: the wrist is never farther than this from the shoulder (link2's origin: 0.589 m at the throws'
                                   # farthest, the arm's 0.63 m plus the shoulder's 4 cm offset): a scan's candidate beyond it is not solved


def fingers_on_handle(slide, ysign, handle, stout_radius=STOUT_RADIUS):
    """How many of the four fingers' knuckle stations lie on the handle between its stout root and its tip."""
    stations = np.array([-0.0303, -0.0100, 0.0103, 0.0311]) * ysign + slide      # t along the handle, index .. pinky
    slim_from = max(p["t_m"] for p in handle["radius_profile"] if p["radius_m"] > stout_radius) + 0.005
    return int(np.sum((stations >= slim_from) & (stations <= handle["t_max_m"])))


def scan(arm, dryer, handle, z_template, rod_axis, right, log, slides=SLIDES_M, rolls=ROLLS_DEG, ysigns=YSIGNS,
         stout_radius=STOUT_RADIUS, reach_m=None, evaluate_misses=True, outlet_x=gtm.OUTLET_X, plume=None):
    """Scan (ysign, roll, slide); returns the rows (dicts). S8 Task 8a: `slides`, `rolls`, `ysigns` and `stout_radius` are the
    scan's (the defaults the committed pose's); with `reach_m` a candidate whose wrist lies farther than that from the shoulder is
    recorded unsolved (err inf) instead of solved; with `evaluate_misses` False a solved candidate that misses the wrist (the
    tolerances WRIST_TOL_MM, WRIST_TOL_DEG) is not measured on the meshes (ev None, not feasible); `outlet_x` is the jet's outlet the
    keep-out is measured downstream of (the rig's shifted one, R29); `plume` the measured edge (PlumeEdge, R32 (b)) for the IK terms and
    the measurement."""
    q_seed = np.zeros(arm.kin.n_q)
    q_seed[:6] = [0.0, 1.2, 1.5, 0.0, 0.0, 0.0]
    q_seed[arm.hand_vars] = z_template
    rows = []
    t0 = time.time()
    shoulder = arm.shoulder() if reach_m is not None else None
    for ysign in ysigns:
        for slide in slides:
            q_prev = q_seed.copy()
            for roll in rolls:
                Rw, pw = arm.rod_frame(handle["axis_point_m"], handle["axis_dir"], rod_axis, ysign, roll, slide)
                if reach_m is not None and np.linalg.norm(pw - shoulder) > reach_m:
                    rows.append(dict(ysign=ysign, roll_deg=roll, slide_m=slide, q=None, err=(np.inf, np.inf), ev=None, ok=False,
                                     on_handle=fingers_on_handle(slide, ysign, handle, stout_radius),
                                     wrist_from_shoulder_m=float(np.linalg.norm(pw - shoulder))))
                    continue
                best = None
                for q0 in (q_prev, q_seed):
                    q = arm.solve_arm(q0, Rw, pw, outlet_x=outlet_x, plume=plume)
                    err = arm.wrist_error(q, Rw, pw)
                    if best is None or err[0] + 2 * err[1] < best[0]:
                        best = (err[0] + 2 * err[1], q, err)
                _, q, err = best
                q_prev = q
                if not evaluate_misses and not (err[0] < WRIST_TOL_MM and err[1] < WRIST_TOL_DEG):
                    rows.append(dict(ysign=ysign, roll_deg=roll, slide_m=slide, q=q, err=err, ev=None, ok=False,
                                     on_handle=fingers_on_handle(slide, ysign, handle, stout_radius)))
                    continue
                ev = arm.evaluate(q, dryer, right, outlet_x, plume=plume)
                rows.append(dict(ysign=ysign, roll_deg=roll, slide_m=slide, q=q, err=err, ev=ev,
                                 ok=bool(feasible(ev, err)), on_handle=fingers_on_handle(slide, ysign, handle, stout_radius)))
        log(f"scan: ysign {ysign:+d} done ({time.time() - t0:.0f} s)")
    return rows


def choose(rows):
    """The chosen row among the feasible ones (None if there is none): the most fingers on the handle's slim part; then the largest
    joint margin; then the closest to (roll -10, slide 0.055)."""
    ok = [r for r in rows if r["ok"]]
    if not ok:
        return None
    return max(ok, key=lambda r: (r["on_handle"], round(r["ev"]["margin_deg"], 0), -abs(r["roll_deg"] + 10.0) - abs(r["slide_m"] - 0.055) * 100))


def choose_natural(rows, min_margin=NATURAL_MIN_MARGIN_DEG):
    """R32 (a): the feasible rows with the joint margin >= min_margin, ranked: the most fingers on the handle's slim part, then the
    smallest slide (the hand highest: the index just under the stout root below the barrel), then the largest joint margin (whole
    degrees), then the roll nearest -10. The first is the choice; the rest are the fallbacks when the polish cannot settle the thumb."""
    ok = [r for r in rows if r["ok"] and r["ev"]["margin_deg"] >= min_margin]
    return sorted(ok, key=lambda r: (-r["on_handle"], r["slide_m"], -round(r["ev"]["margin_deg"], 0), abs(r["roll_deg"] + 10.0)))


def search(arm, dryer, handle, z_template, rod_axis, right, log, **kw):
    """Scan (ysign, roll, slide); returns the rows (dicts) and the chosen one (SystemExit when none is feasible)."""
    rows = scan(arm, dryer, handle, z_template, rod_axis, right, log, **kw)
    chosen = choose(rows)
    if chosen is None:
        raise SystemExit("no candidate reaches the wrist exactly with every clearance")
    return rows, chosen


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", type=float, nargs=3, default=list(BASE_DEFAULT), metavar=("X", "Y", "Z"),
                    help="the arm's base in the rig, m (default %s)" % (BASE_DEFAULT,))
    ap.add_argument("--out", default=None, help="the pose (default asset/aero/dryer_arm_pose.npz, written only when the "
                                                 "checks pass; a path given here is written either way)")
    ap.add_argument("--report", default=None, help="the report (default asset/aero/dryer_arm_report.json, same rule)")
    ap.add_argument("--dryer-tag", default=None,
                    help="S8 Task 8a: the dryer to hold, asset/aero/dryer_TAG.obj and dryer_TAG.json (default the fitted dryer.*); the "
                         "pose and the report are then dryer_arm_pose_TAG.npz and dryer_arm_report_TAG.json")
    ap.add_argument("--yaw", type=float, default=None,
                    help="S8 Task 8a: the base's facing, deg from +x, fixed (the rig's arrangement: perpendicular to the base line); "
                         "the arm's first joint carries the difference. Default: the base is turned until the first joint is 0")
    ap.add_argument("--rod-radius", type=float, default=ROD_RADIUS,
                    help="the grasp template's rod, m (default %g: the fitted dryer's slim grip; the x1.6 dryer's is 0.014)" % ROD_RADIUS)
    ap.add_argument("--slides", type=float, nargs="+", default=None,
                    help="the slides along the handle scanned, m (default %s)" % (SLIDES_M,))
    ap.add_argument("--rolls", type=float, nargs="+", default=None,
                    help="the rolls about the handle scanned, deg (default %s)" % (ROLLS_DEG,))
    ap.add_argument("--stout-radius", type=float, default=None,
                    help="a handle station wider than this is the stout root, m (default %g times the dryer's scale factor)" % STOUT_RADIUS)
    ap.add_argument("--natural", action="store_true",
                    help="S8 Task 8d (R32 (a)): the natural grasp only - ysign +1, the thumb's pad on the handle after the polish, the hand "
                         "high (choose_natural), the joint margin >= %g deg" % NATURAL_MIN_MARGIN_DEG)
    ap.add_argument("--thumb-tilt", type=float, default=None,
                    help="--natural: the thumb's tilt from straight up the handle toward the rod, deg (default %g; 0 lays it along the handle, "
                         "whose pad then lands on the barrel past the handle's top)" % THUMB_TILT_DEG)
    ap.add_argument("--plume-edge", default=None, metavar="JSON",
                    help="S8 Task 8d (R32 (b)): the plume's measured edge (tool/plane/plume_edge.py); the keep-out is its rig curve + %g m "
                         "at each link vertex's x in place of the fixed %g m" % (PLUME_MARGIN, CLEAR_JET))
    ap.add_argument("--right-motion", action="append", default=None, metavar="NPZ",
                    help="the right arm's motion(s) whose path the left arm must keep %g m from (default asset/aero/throw_motion.npz; "
                         "repeatable: S8 Task 8a gives the three rig throws)" % CLEAR_RIGHT)
    a = ap.parse_args(argv)
    t0 = time.time()

    def log(msg):
        print(msg, flush=True)

    tag = a.dryer_tag
    dryer_obj = DRYER_OBJ if not tag else os.path.join(ASSET, f"dryer_{tag}.obj")
    dryer_json = DRYER_JSON if not tag else os.path.join(ASSET, f"dryer_{tag}.json")
    pose_name = "dryer_arm_pose.npz" if not tag else f"dryer_arm_pose_{tag}.npz"
    report_name = "dryer_arm_report.json" if not tag else f"dryer_arm_report_{tag}.json"
    Vd, Fd, drec = load_dryer(dryer_obj, dryer_json)
    dryer = SignedMesh(Vd, Fd)
    handle = drec["handle"]
    scale_factor = float(drec["placement"].get("scale_factor", 1.0))
    jet_shift = float(drec["air_cylinder"].get("jet_shift_m", 0.0))          # R29: the dryer record's jet, the rig's shifted one
    outlet_x = gtm.OUTLET_X + jet_shift
    stout = STOUT_RADIUS * scale_factor if a.stout_radius is None else a.stout_radius
    slides = tuple(SLIDES_M) if a.slides is None else tuple(float(s) for s in a.slides)
    rolls = tuple(ROLLS_DEG) if a.rolls is None else tuple(float(r) for r in a.rolls)
    base = np.asarray(a.base, float)
    fixed_yaw = a.yaw is not None
    yaw0 = float(a.yaw) if fixed_yaw else float(np.degrees(np.arctan2(1.05 - base[1], 0.56 - base[0])))    # toward the dryer's handle
    arm = LeftArm(base, yaw0)
    right_motions = [MOTION] if not a.right_motion else list(a.right_motion)
    right = right_path_tree(right_motions)
    log(f"left arm and the right arm's path ready ({time.time() - t0:.0f} s)")
    tilt = THUMB_TILT_DEG if a.thumb_tilt is None else float(a.thumb_tilt)
    natural_keys = bool(a.natural or a.thumb_tilt is not None)         # the natural grasp's report keys; the committed S5 mode's report is byte-identical
    z_t, rod_axis, trec = arm.template(log, a.rod_radius, thumb_along=a.natural, thumb_tilt_deg=tilt)
    plume = PlumeEdge(a.plume_edge) if a.plume_edge else None
    Fd_arr = np.asarray(Fd)
    barrel_limit = float(drec["barrel"]["radial_limit_m"])
    barrel_faces = np.all(np.hypot(Vd[Fd_arr][:, :, 1] - gtm.JET_Y, Vd[Fd_arr][:, :, 2] - gtm.JET_Z) <= barrel_limit + 1e-6, axis=1)
    barrel = SignedMesh(Vd, Fd_arr[barrel_faces])
    thumb = tried = None
    if a.natural:
        rows = scan(arm, dryer, handle, z_t, rod_axis, right, log, slides=slides, rolls=rolls, ysigns=(+1,), stout_radius=stout,
                    outlet_x=outlet_x, plume=plume)
        ranked = choose_natural(rows)
        if not ranked:
            raise SystemExit("no natural grasp (ysign +1) reaches the wrist with every clearance and the joint margin >= %g deg"
                             % NATURAL_MIN_MARGIN_DEG)
        tried = []
        for cand in ranked:
            Rw, pw = arm.rod_frame(handle["axis_point_m"], handle["axis_dir"], rod_axis, cand["ysign"], cand["roll_deg"], cand["slide_m"])
            q = cand["q"].copy()
            z_p, prec = arm.polish(q, dryer, z_t, log, thumb_pad=True)
            q[arm.hand_vars] = z_p
            ev_c = arm.evaluate(q, dryer, right, outlet_x, plume=plume)
            th_c = arm.thumb_contact(q, dryer, handle, barrel_limit)
            ok = bool(feasible(ev_c, arm.wrist_error(q, Rw, pw)) and ev_c["hand_dryer_m"] >= 0.0 and th_c["ok"])
            tried.append(dict(ysign=cand["ysign"], roll_deg=cand["roll_deg"], slide_m=cand["slide_m"], on_handle=cand["on_handle"],
                              margin_deg=float(ev_c["margin_deg"]), hand_dryer_m=float(ev_c["hand_dryer_m"]), thumb_pad_m=th_c["pad_m"],
                              thumb_on_handle=th_c["on_handle"], thumb_toward_barrel=th_c["tip_toward_barrel"], accepted=ok))
            log("natural grasp: roll %.0f slide %.3f (%d fingers, margin %.1f): after the polish the hand %.2f mm from the dryer, the thumb's "
                "pad %.2f mm (%s, on the handle %s, toward the barrel %+.2f) -> %s" % (
                    cand["roll_deg"], cand["slide_m"], cand["on_handle"], ev_c["margin_deg"], 1e3 * ev_c["hand_dryer_m"], 1e3 * th_c["pad_m"],
                    th_c["pad_link"], th_c["on_handle"], th_c["tip_toward_barrel"], "accepted" if ok else "set aside"))
            if ok:
                ch, thumb = cand, th_c
                break
        else:
            raise SystemExit("no natural grasp settles the thumb on the handle without penetration after the polish (%d tried)" % len(tried))
    else:
        rows, ch = search(arm, dryer, handle, z_t, rod_axis, right, log, slides=slides, rolls=rolls, stout_radius=stout, outlet_x=outlet_x,
                          plume=plume)
        Rw, pw = arm.rod_frame(handle["axis_point_m"], handle["axis_dir"], rod_axis, ch["ysign"], ch["roll_deg"], ch["slide_m"])
        q = ch["q"].copy()
        z_p, prec = arm.polish(q, dryer, z_t, log)
        q[arm.hand_vars] = z_p
    log("chosen: ysign %+d, roll %.0f deg, slide %.3f m, %d fingers on the handle, joint margin %.1f deg"
        % (ch["ysign"], ch["roll_deg"], ch["slide_m"], ch["on_handle"], ch["ev"]["margin_deg"]))
    if fixed_yaw:
        # the facing is the rig's (S8 Task 8a): the base stays as given, the first joint carries it; the chosen arm joints stand (the
        # committed path's solve below only zeroes the first joint after turning the base)
        yaw1 = yaw0
    else:
        # the base's yaw: the first joint to 0 (the world pose is unchanged), the arm solved again
        yaw1 = round(yaw0 + float(np.degrees(q[0])), 2)
        arm.set_yaw(yaw1)
        q0 = q.copy()
        q0[0] = 0.0
        q = arm.solve_arm(q0, Rw, pw, outlet_x=outlet_x, plume=plume)
    q[arm.hand_vars] = z_p
    err = arm.wrist_error(q, Rw, pw)
    ev = arm.evaluate(q, dryer, right, outlet_x, plume=plume)
    if a.natural:
        thumb = arm.thumb_contact(q, dryer, handle, barrel_limit)
    index = arm.index_gap(q, barrel, handle) if natural_keys else {}
    log(f"base yaw {yaw1:.2f} deg (first joint {np.degrees(q[0]):.3f} deg); wrist error {err[0]:.4f} mm, {err[1]:.4f} deg; "
        f"hand to the dryer {1e3 * ev['hand_dryer_m']:.2f} mm, arm {1e3 * ev['arm_dryer_m']:.0f} mm; jet "
        f"{ev['jet_m']:.3f} m, right arm {ev['right_m']:.3f} m, joint margin {ev['margin_deg']:.1f} deg")
    if plume is not None:
        ja = ev["jet_at"]
        log("the plume's edge (R32 (b)): the nearest link %s at x = %.3f m, %.3f m from the axis; the edge there %.3f m, the keep-out %.3f m: "
            "the margin %+.3f m" % (ja["link"], ja["x_m"], ja["axis_m"], ja["edge_m"], ja["keep_out_m"], ev["jet_margin_m"]))
    if a.natural:
        log("the thumb's pad %.2f mm from the handle (%s; t %.3f m on the handle, toward the barrel %+.2f); the index %.1f mm from the "
            "barrel, its knuckle at t %.3f m" % (1e3 * thumb["pad_m"], thumb["pad_link"], thumb["handle_t_m"], thumb["tip_toward_barrel"],
                                                  1e3 * index["index_to_barrel_m"], index["index_station_t_m"]))
    problems = []
    if not feasible(ev, err):
        problems.append("the final pose fails a clearance or misses the wrist")
    if ev["hand_dryer_m"] < 0.0:
        problems.append("the hand penetrates the dryer")
    if a.natural and not thumb["ok"]:
        problems.append("the thumb's pad is not on the handle within POLISH_NEAR, pointing toward the barrel (R32 (a))")
    if a.natural and ev["margin_deg"] < NATURAL_MIN_MARGIN_DEG:
        problems.append("the joint margin is below %g deg (R32 (c))" % NATURAL_MIN_MARGIN_DEG)
    R, p = arm.pose(q)
    k = arm.kin
    names = ["world" if n == "world" else f"left_{n}" for n in k.names]
    out = a.out if a.out is not None else (os.path.join(ASSET, pose_name) if not problems else None)
    rep_path = a.report if a.report is not None else (os.path.join(ASSET, report_name) if not problems else None)
    rep = dict(
        generator="tool/plane/pose_dryer_arm.py", base_m=[float(x) for x in base], yaw_deg=yaw1,
        grip=dict(ysign=ch["ysign"], roll_deg=ch["roll_deg"], slide_m=ch["slide_m"], fingers_on_handle=ch["on_handle"],
                  rod_radius_m=a.rod_radius, rod_axis_wrist_m=list(rod_axis), template=trec, polish=prec,
                  **index, **({} if thumb is None else dict(thumb=thumb)),
                  **({} if tried is None else dict(natural=dict(rule="R32 (a): ysign +1 only; the rows with every clearance and the joint "
                                                                      "margin >= %g deg ranked by the most fingers on the slim part, the "
                                                                      "smallest slide (the hand highest), the largest margin, the roll "
                                                                      "nearest -10; polished in turn until the thumb's pad settles on the "
                                                                      "handle within POLISH_NEAR without penetration" % NATURAL_MIN_MARGIN_DEG,
                                                                 thumb_tilt_deg=tilt, tried=tried)))),
        final=dict(wrist_error_mm=err[0], wrist_error_deg=err[1], q_deg={n: float(np.degrees(v)) for n, v in
                                                                         zip(k.joint_names, q)},
                   hand_dryer_m=ev["hand_dryer_m"], arm_dryer_m=ev["arm_dryer_m"], jet_downstream_m=(
                       None if not np.isfinite(ev["jet_m"]) else ev["jet_m"]), right_arm_path_m=ev["right_m"],
                   table_min_z_above_top_m=ev["zmin_m"] - TABLE_TOP_Z, joint_margin_deg=ev["margin_deg"],
                   joint_margin_joint=ev["margin_joint"], elbow_rise_m=ev["elbow_rise_m"],
                   **({} if plume is None else dict(jet_margin_m=ev["jet_margin_m"], jet_at=ev["jet_at"]))),
        scan=dict(candidates=len(rows), feasible=int(sum(r["ok"] for r in rows)),
                  by_ysign={str(s): dict(candidates=sum(r["ysign"] == s for r in rows),
                                         reach_the_wrist=sum(r["ysign"] == s and r["err"][0] < WRIST_TOL_MM and
                                                             r["err"][1] < WRIST_TOL_DEG for r in rows),
                                         feasible=sum(r["ysign"] == s and r["ok"] for r in rows)) for s in YSIGNS},
                  rolls_deg=list(rolls), slides_m=list(slides),
                  chosen=dict(ysign=ch["ysign"], roll_deg=ch["roll_deg"], slide_m=ch["slide_m"]),
                  rule="most fingers on the handle's slim part, then the largest joint margin, then the closest to roll -10 "
                       "and slide 0.055"),
        problems=problems)
    if (tag or fixed_yaw or a.right_motion or a.stout_radius is not None or a.rod_radius != ROD_RADIUS or a.slides is not None
            or a.rolls is not None):
        rep["rig"] = dict(                     # S8 Task 8a: what this pose was built with beyond the committed pose's defaults
            dryer=dict(obj=os.path.basename(dryer_obj), record=os.path.basename(dryer_json), scale=drec["placement"]["scale"],
                       scale_factor=scale_factor),
            jet=dict(shift_m=jet_shift, outlet_x_m=outlet_x, center_m=list(gtm.jet_cylinder(jet_shift)["center"]),
                     note="the jet's cylinder the keep-out is measured against: the dryer record's air_cylinder (R29: shifted along its "
                          "axis by jet_shift_m from gen_throw_motion.DRYER)"),
            yaw_fixed=fixed_yaw, yaw_note=("the facing given (--yaw): perpendicular to the base line, both bases facing the same way; the "
                                           "arm's first joint carries the difference" if fixed_yaw else "the base turned until the first joint is 0"),
            first_joint_deg=float(np.degrees(q[0])), stout_radius_m=stout, rod_radius_m=a.rod_radius, slides_m=list(slides),
            rolls_deg=list(rolls),
            right_motions=[os.path.basename(m) for m in right_motions],
            right_path_note="the right arm's path the clearance is measured against: every motion named, their links sampled and "
                            "the frames interpolated (right_path_tree)",
            **({} if plume is None else dict(plume_edge=dict(
                file=os.path.basename(a.plume_edge), threshold_m_s=plume.rec["threshold_m_s"], margin_m=plume.margin,
                frames=[fr["frame"] for fr in plume.rec["frames"]], x_m=[float(v) for v in plume.x], edge_radius_m=[float(v) for v in plume.r],
                rule="R32 (b): the dryer's arm's links downstream of the outlet keep edge_radius_m(x) + margin_m from the jet's axis (the "
                     "IK terms and the measurement jet_margin_m / jet_at); the fixed %g m of S4/S5 no longer applies to this arm" % CLEAR_JET))),
            **({} if not a.natural else dict(grasp_rule="R32 (a): the natural grasp, ysign +1, the thumb's pad on the handle")))
    if rep_path is not None:
        with open(rep_path, "w") as f:
            json.dump(rep, f, indent=1)
            f.write("\n")
    if out is not None:
        np.savez_compressed(
            out, t=np.zeros(1), side=np.array("left"), joint_names=np.array(k.joint_names), joint_q=q[None],
            joint_lower=k.lo, joint_upper=k.hi, link_names=np.array(names), link_R=R[None], link_p=p[None],
            base_p=base, base_yaw_deg=np.float64(yaw1), base_T=arm.robot.base_T(), grip_ysign=np.int64(ch["ysign"]),
            grip_roll_deg=np.float64(ch["roll_deg"]), grip_slide_m=np.float64(ch["slide_m"]),
            grip_rod_radius_m=np.float64(a.rod_radius), grip_rod_axis_wrist_m=np.array(rod_axis), grip_template_q=z_t,
            grip_handle_point_m=np.array(handle["axis_point_m"]), grip_handle_dir=np.array(handle["axis_dir"]))
    written = [x for x in (out, rep_path) if x is not None]
    log(f"wrote {' and '.join(written) if written else 'nothing'} in {time.time() - t0:.0f} s")
    if problems:
        log("PROBLEMS:\n  " + "\n  ".join(problems))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
