"""Drawing fixes shared by the render-audit renderers (render_audit/<task>/render_*_fix.py).

TipFixer: draws each force-controlled (compliant) finger link with the robot's OWN link meshes at the pose the SIMULATION
has it, instead of drawing the commanded (IK) copy plus a separate orange envelope on top. The finger's joints are re-solved
(damped least squares, joint limits respected) so that the rest of the finger meets the simulated tip; the tip bodies are then
placed exactly at the simulated pose. Only bench.state.body_q / bench.joint_q are changed (after bench._fk()), so newton's
ViewerGL.log_state draws it and the Lab capture (lab_render/capture.py) records it as ordinary robot instances.

clip_mesh: exact half-space clipping of a triangle mesh (a stable cut-away: no whole-triangle selection, so no popping).
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # common/ (compliant_hand, swpaths)


def quat_R(q):
    x, y, z, w = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_quat(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2; q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2; q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2; q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2; q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.array(q); return q / np.linalg.norm(q)


def rotvec(R):
    c = np.clip((np.trace(R) - 1) / 2, -1, 1); a = np.arccos(c)
    if a < 1e-9: return np.zeros(3)
    return a / (2 * np.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def rigid_fit(A, B):
    ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)); R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


ORANGE = (0.95, 0.45, 0.10)


# ---------------------------------------------------------------- link geometry for the obstacle-clearance clamp (no warp-device side effects)
class _LinkGeom:
    def __init__(self, bench):
        m = bench.model; self.sb = m.shape_body.numpy(); self.X = m.shape_transform.numpy(); self.sc = m.shape_scale.numpy(); self.src = m.shape_source
        self.cache = {}

    def get(self, body):
        if body in self.cache: return self.cache[body]
        from scipy.spatial import ConvexHull
        import trimesh
        Vs, Fs, n0 = [], [], 0
        for s in np.where(self.sb == body)[0]:
            g = self.src[s]
            if g is None or not hasattr(g, "vertices"): continue
            V = np.asarray(g.vertices, dtype=np.float64) * self.sc[s]; V = V @ quat_R(self.X[s][3:7]).T + self.X[s][:3]
            Vs.append(V); Fs.append(np.asarray(g.indices, dtype=np.int64).reshape(-1, 3) + n0); n0 += len(V)
        if not Vs: self.cache[body] = None; return None
        V = np.vstack(Vs); F = np.vstack(Fs); tm = trimesh.Trimesh(V, F, process=False)
        self.cache[body] = (V, F, ConvexHull(V).equations, tm, tm.face_normals.copy(), V.min(0), V.max(0)); return self.cache[body]


def _winding(V, F, P):
    a, b, c = V[F[:, 0]][None] - P[:, None], V[F[:, 1]][None] - P[:, None], V[F[:, 2]][None] - P[:, None]
    la, lb, lc = np.linalg.norm(a, axis=2), np.linalg.norm(b, axis=2), np.linalg.norm(c, axis=2)
    num = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
    den = la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc + np.einsum("ijk,ijk->ij", b, c) * la + np.einsum("ijk,ijk->ij", c, a) * lb
    return np.arctan2(num, den).sum(1) / (2 * np.pi)


def _body_depth(G, bq, P):
    """deepest penetration (bench units) of world points P into the body's real mesh at pose bq (7,)."""
    g = G
    if g is None or len(P) == 0: return 0.0
    V, F, eq, tm, fn, lo, hi = g
    Pb = (P - bq[:3]) @ quat_R(bq[3:7])
    sel = np.all((Pb > lo) & (Pb < hi), axis=1)
    if not sel.any(): return 0.0
    Pb = Pb[sel]; h = -(Pb @ eq[:, :3].T + eq[:, 3]).max(1); Pb = Pb[h > 0]
    if not len(Pb): return 0.0
    import trimesh
    c, dist, tri = trimesh.proximity.closest_point(tm, Pb)
    cand = np.where((np.einsum("ij,ij->i", Pb - c, fn[tri]) < 0) & (dist > 1e-9))[0]
    cand = cand[np.argsort(-dist[cand])]
    for i in range(0, len(cand), 8):
        c8 = cand[i:i + 8]; ok = c8[np.abs(_winding(V, F, Pb[c8])) > 0.5]
        if len(ok): return float(dist[ok].max())
    return 0.0


class TipFixer:
    """bench: robot_scene.YamSharpaBench (renderer's); meta_file: compliant_meta.json; x0: simulated positions at step 0 (m);
    q0: bench joint_q of the frame drawn at step 0. scale: length unit of the bench per metre (100 = cm)."""

    def __init__(self, bench, meta_file, x0, q0, tint=None, ik=True, scale=100.0, iters=12, verbose=False):
        from String_World_Solver.FEM.extensions.bimanual import compliant_hand
        self.b = bench; self.ik = ik; self.scale = scale; self.iters = iters; self.stats = []
        m = bench.model; self.labels = [str(x).split("/")[-1] for x in m.body_label]
        jp = m.joint_parent.numpy(); jc = m.joint_child.numpy(); jt = m.joint_type.numpy(); qs = m.joint_q_start.numpy()
        self.lo = m.joint_limit_lower.numpy(); self.hi = m.joint_limit_upper.numpy()
        child_joint = {int(c): j for j, c in enumerate(jc)}
        meta = _sw.load_json(meta_file); self.links = []
        bench.joint_q[:] = q0; BQ0 = bench._fk().astype(np.float64)
        for nm, g in meta["links"].items():
            V0, _ = compliant_hand.load_obj(g["surface"])
            first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1)))
            k = int(np.argmin(np.linalg.norm(V0 - np.array(g["anchors"][0]), axis=1))); s = first - k
            bodies = [self.labels.index(p) for p in g["parts"]]
            # root = the part whose parent body is not a part
            root = [b for b in bodies if int(jp[child_joint[b]]) not in bodies][0]
            Rr, pr = quat_R(BQ0[root][3:7]), BQ0[root][:3]
            Xb = (x0[s:s + g["n_vertices"]] * scale - pr) @ Rr                       # sim body vertices in the root frame at step 0
            # finger joints from the palm to the root (revolute only)
            dofs, b = [], root
            while True:
                j = child_joint[b]; pb = int(jp[j])
                if pb < 0 or not any(t in self.labels[pb] for t in ("thumb", "index", "middle", "ring", "pinky")):
                    if jt[j] == 1: dofs.append(int(qs[j]))
                    break
                if jt[j] == 1: dofs.append(int(qs[j]))
                b = pb
            self.links.append(dict(name=nm, s=s, n=g["n_vertices"], bodies=bodies, root=root, Xb=Xb, dofs=dofs[::-1], parent=int(jp[child_joint[root]])))
        cb = {b_ for L in self.links for b_ in L["bodies"]}
        for L in self.links: L["attach"] = L["parent"] not in cb          # its parent link is drawn from the IK chain (not itself compliant)
        if tint is not None and m.shape_color is not None:
            sc = m.shape_color.numpy(); sb = m.shape_body.numpy()
            for L in self.links:
                for b_ in L["bodies"]: sc[sb == b_] = tint
            m.shape_color.assign(sc)
        if verbose:
            for L in self.links: print("[TipFixer]", L["name"], [self.labels[b] for b in L["bodies"]], "root", self.labels[L["root"]], "dofs", L["dofs"])

    def _fk(self, q):
        self.b.joint_q[:] = q; return self.b._fk().astype(np.float64)

    def _chain_depth(self, key, q, P):
        B = self._fk(q); dmax = 0.0
        if not hasattr(self, "_G"): self._G = _LinkGeom(self.b); self._cb = {b_ for L in self.links for b_ in L["bodies"]}
        for bi, nm in enumerate(self.labels):
            if not nm.startswith(key + "_") or bi in self._cb: continue
            dmax = max(dmax, _body_depth(self._G.get(bi), B[bi], P))
        return dmax

    def _clamp(self, key, d, q_cmd, q_sol, P, tol):
        """largest blend a in [0, 1] of q_cmd -> q_sol (finger dofs d) whose drawn finger links (the compliant ones are hidden) are not
        deeper in the obstacle points P than the commanded pose (+ tol)."""
        Bc = self._fk(q_cmd); lo, hi = Bc[:, :3].min(0) - 20, Bc[:, :3].max(0) + 20
        P = P[np.all((P > lo) & (P < hi), axis=1)]
        if not len(P): return q_sol
        d0 = self._chain_depth(key, q_cmd, P); lim = max(d0, 0.03) + tol
        if self._chain_depth(key, q_sol, P) <= lim: return q_sol
        a0, a1 = 0.0, 1.0
        for _ in range(6):
            am = 0.5 * (a0 + a1); qm = q_sol.copy(); qm[d] = q_cmd[d] + am * (q_sol[d] - q_cmd[d])
            if self._chain_depth(key, qm, P) <= lim: a0 = am
            else: a1 = am
        q = q_sol.copy(); q[d] = q_cmd[d] + a0 * (q_sol[d] - q_cmd[d]); self.clamped = getattr(self, "clamped", 0) + 1
        # then a feasible coordinate search: shrink the tip gap while the finger stays out of the obstacle (depth <= lim)
        idx = [i for i, L in enumerate(self.links) if L["attach"] and self.labels[L["root"]].startswith(key + "_")]
        if not idx: return q
        T = self._T
        def gap(qq): B = self._fk(qq); return sum(float(np.linalg.norm(T[i][1] - B[self.links[i]["root"]][:3])) for i in idx)
        g = gap(q); step = 0.06
        while step > 0.004:
            improved = False
            for k in d:
                for sgn in (1.0, -1.0):
                    qq = q.copy(); qq[k] = np.clip(q[k] + sgn * step, self.lo[k], self.hi[k])
                    gq = gap(qq)
                    if gq < g - 1e-4 and self._chain_depth(key, qq, P) <= lim: q, g, improved = qq, gq, True
            if not improved: step *= 0.5
        return q

    def target(self, L, X):
        Xs = np.asarray(X[L["s"]:L["s"] + L["n"]], dtype=np.float64) * self.scale
        return rigid_fit(L["Xb"], Xs)

    def apply(self, X, lam=0.3, max_step=0.08, tol_mm=0.05, obstacles=None, clear_tol=0.02):
        """X: simulated positions of this step (m). Call right after bench._fk() for the frame.
        Re-solves the finger joints (position only, damped least squares, joint limits, step-clamped, monotone) so that the
        proximal joint of every compliant link of the finger lands where the simulation has it; writes FK(q_drawn) into
        bench.state.body_q (the compliant bodies themselves are then hidden by Hider and drawn as their simulated envelopes).
        Returns per-link joint gaps before/after (mm)."""
        q_cmd = np.asarray(self.b.joint_q, dtype=np.float64).copy(); q = q_cmd.copy()
        BQ = self.b.state.body_q.numpy().astype(np.float64)
        T = [self.target(L, X) for L in self.links]; self._T = T
        groups = {}
        for i, L in enumerate(self.links):
            if L["attach"]: groups.setdefault("_".join(self.labels[L["root"]].split("_")[:2]), []).append(i)
        def err(B, idx): return np.concatenate([T[i][1] - B[self.links[i]["root"]][:3] for i in idx])
        if self.ik:
            for key, idx in groups.items():
                d = sorted({k for i in idx for k in self.links[i]["dofs"]})
                if not d: continue
                B = self._fk(q); e = err(B, idx); best = np.linalg.norm(e); lm = lam
                for it in range(self.iters):
                    if best * 10 < tol_mm: break
                    J = np.zeros((len(e), len(d)))
                    for c, k in enumerate(d):
                        qq = q.copy(); qq[k] += 1e-4; J[:, c] = (err(B, idx) - err(self._fk(qq), idx)) / 1e-4
                    dq = J.T @ np.linalg.solve(J @ J.T + lm ** 2 * np.eye(len(e)), e)
                    sc = min(1.0, max_step / max(1e-12, np.abs(dq).max()))
                    q_new = q.copy(); q_new[d] = np.clip(q[d] + sc * dq, self.lo[d], self.hi[d])
                    B2 = self._fk(q_new); e2 = err(B2, idx); n2 = np.linalg.norm(e2)
                    if n2 >= best: lm *= 2.0; continue
                    q, B, e, best = q_new, B2, e2, n2
                if obstacles is not None and len(obstacles):              # obstacle clearance: never push the re-posed finger deeper into an object
                    q = self._clamp(key, d, q_cmd, q, obstacles, clear_tol)
        B = self._fk(q)
        out = [dict(link=L["name"], attach=L["attach"], gap_before_mm=float(np.linalg.norm(BQ[L["root"]][:3] - pt)) * 10.0, gap_after_mm=float(np.linalg.norm(B[L["root"]][:3] - pt)) * 10.0)
               for L, (Rt, pt) in zip(self.links, T)]
        self.b.state.body_q.assign(B.astype(np.float32))
        self.b.joint_q[:] = q_cmd                                                    # leave the commanded q in place for the caller
        self.q_drawn = q
        self.stats.append(out)
        return out


def clip_mesh(P, F, n, d):
    """Keep the part of the triangle mesh (P (V,3), F (T,3)) with n.x + d >= 0, cutting triangles exactly at the plane.
    Returns (P2, F2) with new vertices appended for the cut edges."""
    P = np.asarray(P, dtype=np.float64); F = np.asarray(F, dtype=np.int64)
    s = P @ np.asarray(n, dtype=np.float64) + d; inside = s >= 0
    ins = inside[F]; cnt = ins.sum(1)
    keep = F[cnt == 3]; newP = [P]; newF = [keep]; nV = len(P); cache = {}
    def cut(i, j):
        key = (min(i, j), max(i, j))
        if key not in cache:
            t = s[i] / (s[i] - s[j]); newP.append((P[i] + t * (P[j] - P[i]))[None]); cache[key] = nV + len(cache)
        return cache[key]
    for tri, m in zip(F[(cnt > 0) & (cnt < 3)], ins[(cnt > 0) & (cnt < 3)]):
        a, b, c = tri; ma, mb, mc = m
        # rotate so the odd vertex is first
        if (ma and not mb and not mc) or (not ma and mb and mc): o, u, v = a, b, c
        elif (mb and not ma and not mc) or (not mb and ma and mc): o, u, v = b, c, a
        else: o, u, v = c, a, b
        if inside[o]:                                                               # one vertex in: one triangle
            newF.append(np.array([[o, cut(o, u), cut(o, v)]]))
        else:                                                                       # two in: a quad
            cu, cv = cut(o, u), cut(o, v); newF.append(np.array([[cu, u, v], [cu, v, cv]]))
    P2 = np.vstack(newP); F2 = np.vstack(newF) if newF else np.zeros((0, 3), np.int64)
    used = np.unique(F2); remap = -np.ones(len(P2), np.int64); remap[used] = np.arange(len(used))
    return P2[used], remap[F2]


class Hider:
    """Hide robot bodies in ViewerGL.log_state (and in the Lab capture) by moving them 100 m below the scene after bench._fk().
    Used for the robot's own copies of the force-controlled links: the simulated envelope (/fc_<link>) is drawn instead."""

    def __init__(self, bench, body_names, dz=-10000.0):
        labels = [str(x).split("/")[-1] for x in bench.model.body_label]
        self.b = bench; self.idx = np.array([labels.index(n) for n in body_names], dtype=np.int64); self.dz = dz

    @staticmethod
    def compliant_parts(meta_file):
        return [p for g in _sw.load_json(meta_file)["links"].values() for p in g["parts"]]

    def apply(self):
        if len(self.idx) == 0: return
        B = self.b.state.body_q.numpy(); B[self.idx, 2] += self.dz; self.b.state.body_q.assign(B)


def reset_mesh(viewer, name):
    """newton's ViewerGL keeps a mesh's topology from its first log_mesh; drop the GL object so a clipped mesh whose vertex/index
    count changes can be logged again (no-op for the Lab CaptureViewer, which stores every frame's topology anyway)."""
    objs = viewer.__dict__.get("objects")
    if not isinstance(objs, dict): return
    key = viewer._qualify(name) if hasattr(viewer, "_qualify") else name
    o = objs.pop(key, None)
    if o is not None:
        try: o.destroy()
        except Exception: pass


class QFix:
    """Render-side posture change of fingers that touch nothing (verified by the audit): spec "joint*scale,joint+delta,..." with joint
    names as in the model (e.g. "left_middle_PIP*0.2,left_ring_MCP_AA+0.2"); applied to bench.joint_q before bench._fk()."""

    def __init__(self, bench, spec):
        m = bench.model; jl = [str(x).split("/")[-1] for x in m.joint_label]; qs = m.joint_q_start.numpy()
        self.lo = m.joint_limit_lower.numpy(); self.hi = m.joint_limit_upper.numpy(); self.ops = []
        for it in [s for s in (spec or "").split(",") if s.strip()]:
            op = "*" if "*" in it else "+"; n, v = it.split(op); k = int(qs[jl.index(n.strip())]); self.ops.append((k, op, float(v)))

    def apply(self, q):
        for k, op, v in self.ops: q[k] = np.clip(q[k] * v if op == "*" else q[k] + v, self.lo[k], self.hi[k])
        return q


class QTrack:
    """Per-motion-frame joint offsets (render-side posture of idle fingers that touch nothing), from onesheet/tools/idle_track.py:
    npz files with dofs [k] and dq [n_frames, k]; apply(q, f) adds dq[f] (clipped to the joint limits)."""

    def __init__(self, bench, files):
        m = bench.model; self.lo = m.joint_limit_lower.numpy(); self.hi = m.joint_limit_upper.numpy()
        self.tr = [(np.asarray(z["dofs"]), np.asarray(z["dq"])) for z in (np.load(f) for f in (files or "").split(",") if f)]

    def apply(self, q, f):
        for d, dq in self.tr:
            k = min(int(f), len(dq) - 1); q[d] = np.clip(q[d] + dq[k], self.lo[d], self.hi[d])
        return q
