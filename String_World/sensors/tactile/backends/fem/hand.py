"""The Sharpa fingertips of a String_World run as Tacmap sensors.

The hands of a run are keyframed triangle colliders baked by tool/bake_hand_motion.py: `<asset>/hand_<side>.obj`, a keyframe
array (frames, vertices, 3) in metres, and `<asset>/hand_meta.json` with every link's vertex range and the recorded motion
(`motion.npz`, centimetres) that holds the pose of each `<side>_<finger>_elastomer` link, the frame Sharpa's sensor maps are
defined in.

Two things differ from the Isaac Lab original and are handled here:

* The collider is not the surface of Sharpa's sensor map. The map lies on the elastomer of the current Wave model
  (`elastomer.STL`, 0.04 mm median distance); the robot description of this repository carries an older pad
  (`elastomer_HB1_*.STL`) that stands up to about 1 mm proud of it, and the bake decimates it. So every pixel is moved along
  its own normal onto the collider the solver really uses ("snapped"); the pixel grid and the ray directions stay Sharpa's.
* The strings never enter a collider: the string module pushes a node away once it is within r + offset of the surface, with
  f = k (r + offset - d). The sensing surface is therefore the collider's surface moved outward by `offset`; what reaches
  into it is the string's own surface, by f / k at a node."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os
import numpy as np
from scipy.spatial import cKDTree
from String_World.sensors.tactile.tacmap import load_sensor_map, CapsuleChain, closest_on_mesh

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
PREFILTER_SLACK = 0.0002  # the pixels' rest positions (used to pick candidates) are within this of where they are at any instant
MAX_LIFT = 0.00005
SNAP_REACH = 0.004        # a pixel is looked for on the collider within this distance of the map's surface, along its normal


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def kabsch(L, X):
    """Rotation R and translation t with X ~ L R^T + t."""
    cl = L.mean(0); cx = X.mean(0); H = (L - cl).T @ (X - cx)
    U, _, Vt = np.linalg.svd(H); d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, cx - cl @ R.T


def read_obj(path):
    V, F = [], []
    for ln in open(path):
        if ln.startswith("v "): V.append([float(x) for x in ln.split()[1:4]])
        elif ln.startswith("f "): F.append([int(x.split("/")[0]) - 1 for x in ln.split()[1:4]])
    return np.array(V), np.array(F)


class Fingertip:
    """One sensor: Sharpa's pixel grid snapped onto the collider of one fingertip."""

    def __init__(self, name, kind, vert_idx, fit_idx, faces, local_verts, P, N, valid, offset):
        # Offline probe generation only reads OBJ files and rotations.
        from String_World.sensors.tactile.raycast import RayMesh

        self.name = name; self.kind = kind
        self.vert_idx = vert_idx; self.fit_idx = fit_idx                     # collider vertices of the tip; those of the elastomer link
        self.faces = faces; self.local_verts = local_verts                   # the tip's collider in the elastomer frame (m)
        self.offset = offset
        p = P[valid]; n = N[valid]
        o = p + SNAP_REACH * n                                               # from outside, along the inward normal: the first hit is the outer surface
        rm = RayMesh(local_verts, faces)
        t, face, w = rm.first_hit(o, -n, 2 * SNAP_REACH, with_face=True)
        ok = np.isfinite(t)
        self.valid = np.zeros_like(valid); self.valid[valid] = ok            # pixels of the map that have a collider under them
        self.snap = (SNAP_REACH - t[ok])                                     # collider surface minus map surface, along the normal (m)
        hit0 = o[ok] - t[ok, None] * n[ok]; n_ok = n[ok]
        # out along the pixel's normal until the collider is `offset` away. On a flat facet that is `offset` itself; next
        # to a convex edge of the decimated collider, where the pixel's normal is not the facets', it is a little more.
        # Capped: in the groove between the pad and the shell around it the walls stay near for millimetres, and a pixel
        # carried up there would cast its ray obliquely through a string and read its chord instead of its depth
        s = np.full(len(hit0), offset)
        for _ in range(12):
            dist = rm.distance(hit0 + s[:, None] * n_ok)
            if (dist > offset - 2e-7).all(): break
            s = np.minimum(s + np.maximum(offset - dist, 0.0), offset + MAX_LIFT)
        self.lift = s - offset
        self.start = hit0 + s[:, None] * n_ok                                # sensing surface, elastomer frame
        # each pixel rides its collider triangle: between keyframes the solver moves the vertices linearly, which is not a
        # rigid motion of the fingertip (up to 0.08 mm off the rigid fit in the fast part of a pluck), and the depths
        # measured here are tenths of a millimetre
        self.tri = vert_idx[faces[face[ok]]]; self.w = w[ok]; self.out = n_ok * s[:, None]
        hit = (local_verts[faces[face[ok]]] * self.w[:, :, None]).sum(1)
        self.attach_error = float(np.abs(hit + self.out - self.start).max())
        self.dir = -n[ok]
        self.map_points = p[ok]
        self.tree = cKDTree(self.start)

    def pose(self, hand_verts):
        """Pose of the elastomer link from the collider's vertices at one instant."""
        return kabsch(self.local_verts[: len(self.fit_idx)], hand_verts[self.fit_idx])

    def starts(self, hand_verts, R, t, idx=slice(None)):
        """Sensing-surface points in the fingertip's frame at this instant: on their collider triangles, moved out by the offset."""
        tri = self.tri[idx]
        world = (np.asarray(hand_verts)[tri] * self.w[idx][:, :, None]).sum(1)
        return (world - t) @ R + self.out[idx]

    def rays(self, hand_verts):
        """Ray starts and directions in the world."""
        R, t = self.pose(hand_verts)
        return (self.starts(hand_verts, R, t)) @ R.T + t, self.dir @ R.T

    def depth(self, hand_verts, chains):
        """Penetration depth (m) per valid pixel against strings given in the world, as (index, nodes, radius); (None, -1)
        if no pixel is touched. The strings are brought into the fingertip's frame, where the ray directions are fixed,
        and only the pixels near a string's axis are cast (the others start outside it and read zero)."""
        R, t = self.pose(hand_verts)
        out = None; best = -1; peak = 0.0
        for k, nodes, r in chains:
            loc = (nodes - t) @ R
            seg = np.linalg.norm(np.diff(loc, axis=0), axis=1); n = np.maximum(np.ceil(seg / (0.9 * r)).astype(int), 1)
            S = np.concatenate([loc[i] + np.linspace(0, 1, n[i] + 1)[:, None] * (loc[i + 1] - loc[i]) for i in range(len(seg))])
            reach = 1.1 * r + PREFILTER_SLACK
            S = S[self.tree.query(S, distance_upper_bound=reach)[0] < np.inf]       # axis samples with a pixel in reach
            if len(S) == 0: continue
            idx = np.unique(np.concatenate(self.tree.query_ball_point(S, reach)).astype(int))
            d = CapsuleChain(loc, r).depth(self.starts(hand_verts, R, t, idx), self.dir[idx])
            if d.max() <= 0: continue
            if out is None: out = np.zeros(len(self.start))
            out[idx] = np.maximum(out[idx], d)
            if d.max() > peak: peak = float(d.max()); best = k
        return out, best

    def force(self, hand_verts, chains, stiffness, margin=0.004):
        """Normal contact force of the strings on this fingertip (N, world frame), its point of application (m, world) and the
        number of string nodes in contact, by the string module's own rule: a node within r + offset of the collider is
        pushed away along the line from the nearest surface point with k (r + offset - d); the finger gets the opposite.
        This is the elastic normal part only. The solver also applies a damping term in the normal velocity and Coulomb
        friction, which need velocities it does not save."""
        v, f = self.collider(hand_verts); lo = v.min(0) - margin; hi = v.max(0) + margin
        F = np.zeros(3); M = np.zeros(3); W = 0.0; n = 0
        for k, nodes, r in chains:
            cand = nodes[np.all((nodes > lo) & (nodes < hi), axis=1)]
            if len(cand) == 0: continue
            q, d = closest_on_mesh(cand, v, f); gap = r + self.offset - d; m = (gap > 0) & (d > 1e-9)
            if not m.any(): continue
            fn = stiffness * gap[m]; push = (q[m] - cand[m]) / d[m][:, None]             # on the finger: from the node toward the surface
            F += (fn[:, None] * push).sum(0); M += (fn[:, None] * q[m]).sum(0); W += float(fn.sum()); n += int(m.sum())
        return F, (M / W if n else np.full(3, np.nan)), n

    def collider(self, hand_verts):
        return hand_verts[self.vert_idx], self.faces


class Hand:
    """One keyframed hand collider of a run and its five fingertip sensors."""

    def __init__(self, collider_cfg, offset, motion_offset=0):
        self.name = collider_cfg["name"]; self.side = self.name.split("_")[-1]
        asset_dir = os.path.dirname(collider_cfg["file"])
        mo = collider_cfg["motion"]; assert mo and mo["type"] == "keyframes", "%s is not a keyframed collider" % self.name
        self.substeps = int(mo["substeps"]); self.start_frame = int(mo.get("start_frame") or 0)
        self.kf = np.load(mo["file"], mmap_mode="r")
        self.V0, self.F = read_obj(collider_cfg["file"])
        meta = _sw.load_json(os.path.join(asset_dir, "hand_meta.json")); links = meta["links"][self.side]
        z = np.load(os.path.join(asset_dir, meta["motion"]), allow_pickle=True)
        names = [str(n).split("/")[-1] for n in z["body_names"]]
        f0 = int(meta["first"]) + motion_offset
        self.tips = []; self.residual = {}
        for finger in FINGERS:
            if "%s_%s_elastomer" % (self.side, finger) not in links: continue    # a probe may carry a single fingertip
            el = links["%s_%s_elastomer" % (self.side, finger)]; dp = links["%s_%s_DP" % (self.side, finger)]
            fit = np.arange(el[0], el[1]); idx = np.r_[fit, np.arange(dp[0], dp[1])]
            remap = -np.ones(len(self.V0), int); remap[idx] = np.arange(len(idx))
            faces = remap[self.F[np.all(remap[self.F] >= 0, axis=1)]]
            q = z["body_q"][f0, names.index("%s_%s_elastomer" % (self.side, finger))].astype(np.float64)
            R = quat_R(q[3:7]); p = q[:3] * 0.01
            local = (np.asarray(self.kf[0][idx], np.float64) - p) @ R
            # the same link pose must explain the collider at another recorded frame, or the keyframes are not those of the motion file
            j = min(len(self.kf) - 1, len(z["body_q"]) - 1 - f0)
            qj = z["body_q"][f0 + j, names.index("%s_%s_elastomer" % (self.side, finger))].astype(np.float64)
            pred = local[: len(fit)] @ quat_R(qj[3:7]).T + qj[:3] * 0.01
            self.residual[finger] = float(np.abs(pred - self.kf[j][fit]).max())
            kind = "TH" if finger == "thumb" else "4F"
            P, N, valid = load_sensor_map(kind)
            self.tips.append(Fingertip("%s_%s" % (self.side, finger), kind, idx, fit, faces, local, P, N, valid, offset))

    def verts(self, step):
        """Collider vertices after `step` solver steps: the solver moves them linearly between keyframes."""
        s = max(step - self.start_frame, 0) / self.substeps
        i = min(int(np.floor(s)), len(self.kf) - 1); a = s - i
        if a < 1e-9 or i + 1 >= len(self.kf): return np.asarray(self.kf[i], np.float64)
        return (1 - a) * np.asarray(self.kf[i], np.float64) + a * np.asarray(self.kf[i + 1], np.float64)


def load_run(run_dir, motion_offset=0):
    """Config, string metadata and hands of a finished run directory."""
    cfg = _sw.load_json(os.path.join(run_dir, "resolved_config.json"))
    smeta = _sw.load_json(os.path.join(run_dir, "strings_meta.json"))
    offset = float(smeta["contact"]["offset"])
    hands = [Hand(c, offset, motion_offset) for c in cfg["colliders"]
             if c.get("motion") and c["motion"].get("type") == "keyframes" and c["name"] in cfg["strings"]["colliders"]]
    return cfg, smeta, hands
