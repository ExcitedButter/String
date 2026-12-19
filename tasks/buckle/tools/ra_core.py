"""Interpenetration audit of a task's rendered frames (CPU only). Used by render_audit/{buckle,battery,dealcards,needle,cardpyr_table}.

What the task videos draw: the YAM + Sharpa robot at its IK (commanded) joint angles (YamSharpaBench + ViewerGL.log_state), the simulated
objects, and the force-controlled fingertip links at their SIMULATED poses. This module rebuilds that geometry per saved frame and
measures (winding-number inside tests with warp on the CPU; depth = distance from the inside point to the other surface):
  - IK-drawn robot link vs object (link vertices inside a closed object, object vertices inside the link mesh)
  - simulated fingertip vs object (physics; the IPC barrier should keep this ~0)
  - fingertip lag: rigid offset of the simulated tip from its commanded pose, and the DIP-joint gap it opens to the IK finger
  - left-hand vs right-hand links, robot vs table, objects vs table
Lengths in cm internally (the rig frame), reported in mm.
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import os, sys, json, re
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [SP.COMMON]
import warp as wp
wp.config.log_level = 30
wp.init()
DEV = "cpu"


@wp.kernel
def _k_sd(mesh: wp.uint64, pts: wp.array(dtype=wp.vec3), maxd: float, out: wp.array(dtype=float)):
    i = wp.tid()
    q = wp.mesh_query_point_sign_winding_number(mesh, pts[i], maxd, 2.0, 0.5)
    if q.result:
        cp = wp.mesh_eval_position(mesh, q.face, q.u, q.v)
        out[i] = wp.length(pts[i] - cp) * q.sign
    else:
        out[i] = maxd


def signed_dist(mesh, P, maxd=5.0):
    if len(P) == 0: return np.zeros(0)
    pts = wp.array(np.ascontiguousarray(P, dtype=np.float32), dtype=wp.vec3, device=DEV)
    out = wp.zeros(len(P), dtype=float, device=DEV)
    wp.launch(_k_sd, dim=len(P), inputs=[mesh.id, pts, float(maxd), out], device=DEV)
    return out.numpy()


def make_mesh(V, F):
    return wp.Mesh(points=wp.array(np.ascontiguousarray(V, dtype=np.float32), dtype=wp.vec3, device=DEV),
                   indices=wp.array(np.ascontiguousarray(np.asarray(F).reshape(-1), dtype=np.int32), dtype=wp.int32, device=DEV))


def qmat(q):
    x, y, z, w = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)); R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


FINGERS = ("thumb", "index", "middle", "ring", "pinky")


class Robot:
    """The drawn robot: per-shape body-frame meshes (cm), warp meshes for inside tests, labels."""
    def __init__(self, with_table=True):
        from robot_scene import YamSharpaBench
        self.bench = YamSharpaBench(device=DEV, with_table=with_table)
        m = self.bench.model; self.m = m
        sb = m.shape_body.numpy(); st = m.shape_transform.numpy(); ss = m.shape_scale.numpy(); bl = [str(x) for x in m.body_label]
        self.short = [b.split("/")[-1] for b in bl]; self.shapes = []
        for i in range(m.shape_count):
            src = m.shape_source[i]
            if sb[i] < 0 or src is None or not hasattr(src, "vertices"): continue
            V = np.asarray(src.vertices, np.float64) * ss[i]; F = np.asarray(src.indices, np.int64).reshape(-1, 3)
            V = V @ qmat(st[i, 3:]).T + st[i, :3]
            name = self.short[sb[i]]
            fing = next((f for f in FINGERS if "_%s_" % f in name + "_"), "palm" if ("hand" in name) else "arm")
            self.shapes.append(dict(i=i, body=int(sb[i]), name=name, V=V, F=F, mesh=make_mesh(V, F), side=name.split("_")[0], finger=fing))
        self.by_name = {s["name"]: s for s in self.shapes}

    def fk(self, q):
        self.bench.joint_q[:] = q; return self.bench._fk().astype(np.float64)

    @staticmethod
    def T(bq, b):
        return qmat(bq[b, 3:7]), bq[b, :3]

    def world(self, s, bq):
        R, t = self.T(bq, s["body"]); return s["V"] @ R.T + t, R, t


class Obj:
    def __init__(self, name, V, F, closed=True):
        self.name, self.V, self.F, self.closed = name, np.asarray(V, np.float64), np.asarray(F), closed
        self.S = self.V[np.unique(self.F)]                      # surface vertices (tet meshes also carry interior nodes)
        self.lo, self.hi = self.S.min(0), self.S.max(0); self._mesh = None

    @property
    def mesh(self):
        if self._mesh is None: self._mesh = make_mesh(self.V, self.F)
        return self._mesh


def _inside_depth(mesh, P, maxd):
    d = signed_dist(mesh, P, maxd); return np.maximum(-d, 0.0)


def link_obj_depth(robot, s, bq, obj, maxd=3.0, Vw=None):
    """Max depth (cm) between an IK-drawn link and an object: link vertices inside obj (closed objects) and obj vertices inside
    the link (link winding number). Returns (depth, world point, tag)."""
    if Vw is None: Vw, R, t = robot.world(s, bq)
    else: R, t = robot.T(bq, s["body"])
    lo, hi = Vw.min(0) - 0.05, Vw.max(0) + 0.05
    if np.any(lo > obj.hi) or np.any(hi < obj.lo): return (0.0, None, "")
    best = (0.0, None, "")
    if obj.closed:
        sel = np.all((Vw >= obj.lo - 0.05) & (Vw <= obj.hi + 0.05), axis=1)
        if sel.any():
            P = Vw[sel]; dd = _inside_depth(obj.mesh, P, maxd); k = int(np.argmax(dd))
            if dd[k] > best[0]: best = (float(dd[k]), P[k], "link_in_obj")
    sel = np.all((obj.S >= lo) & (obj.S <= hi), axis=1)
    if sel.any():
        P = obj.S[sel]; dd = _inside_depth(s["mesh"], (P - t) @ R, maxd); k = int(np.argmax(dd))
        if dd[k] > best[0]: best = (float(dd[k]), P[k], "obj_in_link")
    return best


def obj_obj_depth(a, b, maxd=3.0):
    if np.any(a.lo > b.hi + 0.05) or np.any(a.hi < b.lo - 0.05): return (0.0, None, "")
    best = (0.0, None, "")
    for x, y, tag in ((a, b, "a_in_b"), (b, a, "b_in_a")):
        if not y.closed: continue
        sel = np.all((x.S >= y.lo - 0.05) & (x.S <= y.hi + 0.05), axis=1)
        if not sel.any(): continue
        P = x.S[sel]; dd = _inside_depth(y.mesh, P, maxd); k = int(np.argmax(dd))
        if dd[k] > best[0]: best = (float(dd[k]), P[k], tag)
    return best


class FCLinks:
    """Force-controlled fingertip links: vertex slices in x_<step>.npy, surfaces, commanded pose from the DP body."""
    def __init__(self, meta_file, x0, robot, q0, names=None):
        from String_World.FEM.extensions.bimanual import compliant_hand
        meta = _sw.load_json(meta_file); self.links = []
        bq0 = robot.fk(q0); bl = robot.short
        for nm, g in meta["links"].items():
            if names is not None and nm not in names: continue
            if not all(p in bl for p in g.get("parts", [])) or not g.get("parts"): continue     # e.g. needle_eye: not a finger link
            P0, SF = compliant_hand.load_obj(g["surface"])
            first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
            s0 = first - k; n = g["n_vertices"]; X0 = x0[s0:s0 + n] * 100.0
            parts = g["parts"]; root = bl.index(parts[0])
            R0, t0 = robot.T(bq0, root)
            self.links.append(dict(name=nm, side=nm.split("_")[0], finger=nm.split("_")[1], s0=s0, n=n, F=np.asarray(SF), root=root,
                                   Xl=(X0 - t0) @ R0, parts=parts))

    def sim(self, L, X):
        return np.asarray(X[L["s0"]:L["s0"] + L["n"]], np.float64) * 100.0

    def cmd(self, L, bq):
        R, t = Robot.T(bq, L["root"]); return L["Xl"] @ R.T + t

    def lag(self, L, X, bq):
        """(max vertex lag cm, joint gap cm): rigid offset of the simulated tip from its commanded pose; the gap is the motion of the
        link's root-joint origin under that offset (what opens between the drawn tip and the IK finger)."""
        S = self.sim(L, X); C = self.cmd(L, bq)
        Rd, td = kabsch(C, S); pj = Robot.T(bq, L["root"])[1]
        return float(np.linalg.norm(S - C, axis=1).max()), float(np.linalg.norm(Rd @ pj + td - pj))


def box_depth(P, lo, hi):
    sel = np.all((P > lo) & (P < hi), axis=1)
    if not sel.any(): return 0.0, None
    Q = P[sel]; d = np.minimum(Q - lo, hi - Q).min(1); k = int(np.argmax(d)); return float(d[k]), Q[k]


class Recorder:
    """Keeps, per (category, a, b) pair, the per-frame max depth; prints the worst frames."""
    def __init__(self): self.rows = []

    def add(self, t, cat, a, b, depth_cm, where=None, tag=""):
        if depth_cm > 0: self.rows.append(dict(t=float(t), cat=cat, a=a, b=b, mm=round(depth_cm * 10.0, 3), tag=tag,
                                               where=None if where is None else [round(float(v), 2) for v in where]))

    def summary(self, top=6):
        out = {}
        for r in self.rows:
            k = (r["cat"], r["a"], r["b"]); o = out.setdefault(k, dict(cat=r["cat"], a=r["a"], b=r["b"], frames=0, worst=None, over05=0, over1=0, over2=0))
            o["frames"] += 1; o["over05"] += r["mm"] > 0.5; o["over1"] += r["mm"] > 1.0; o["over2"] += r["mm"] > 2.0
            if o["worst"] is None or r["mm"] > o["worst"]["mm"]: o["worst"] = r
        return sorted(out.values(), key=lambda o: -o["worst"]["mm"])


def finger_shapes(robot, side, finger):
    return [s for s in robot.shapes if s["side"] == side and s["finger"] == finger]
