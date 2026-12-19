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
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "Rendering", "bimanual", "common"))   # common/ (compliant_hand)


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


class TipFixer:
    """bench: robot_scene.YamSharpaBench (renderer's); meta_file: compliant_meta.json; x0: simulated positions at step 0 (m);
    q0: bench joint_q of the frame drawn at step 0. scale: length unit of the bench per metre (100 = cm)."""

    def __init__(self, bench, meta_file, x0, q0, tint=ORANGE, ik=True, scale=100.0, iters=8, verbose=False):
        from String_World.FEM.extensions.bimanual import compliant_hand
        self.b = bench; self.ik = ik; self.scale = scale; self.iters = iters; self.stats = []
        m = bench.model; self.labels = [str(x).split("/")[-1] for x in m.body_label]
        jp = m.joint_parent.numpy(); jc = m.joint_child.numpy(); jt = m.joint_type.numpy(); qs = m.joint_q_start.numpy()
        self.lo = m.joint_limit_lower.numpy(); self.hi = m.joint_limit_upper.numpy()
        child_joint = {int(c): j for j, c in enumerate(jc)}
        meta = _sw.load_json(meta_file); self.links = []
        bench.joint_q[:] = q0; BQ0 = bench._fk().astype(np.float64)
        for nm, g in meta["links"].items():
            if not g.get("parts") or not all(p in self.labels for p in g["parts"]): continue   # not a robot finger link (e.g. needle_eye)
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
            self.links.append(dict(name=nm, s=s, n=g["n_vertices"], bodies=bodies, root=root, Xb=Xb, dofs=dofs[::-1]))
        if tint is not None and m.shape_color is not None:
            sc = m.shape_color.numpy(); sb = m.shape_body.numpy()
            for L in self.links:
                for b_ in L["bodies"]: sc[sb == b_] = tint
            m.shape_color.assign(sc)
        if verbose:
            for L in self.links: print("[TipFixer]", L["name"], [self.labels[b] for b in L["bodies"]], "root", self.labels[L["root"]], "dofs", L["dofs"])

    def _fk(self, q):
        self.b.joint_q[:] = q; return self.b._fk().astype(np.float64)

    def target(self, L, X):
        Xs = np.asarray(X[L["s"]:L["s"] + L["n"]], dtype=np.float64) * self.scale
        return rigid_fit(L["Xb"], Xs)

    def apply(self, X, wrot=1.5, lam=0.02):
        """X: simulated positions of this step (m). Call right after bench._fk() for the frame; returns per-link stats."""
        q_cmd = np.asarray(self.b.joint_q, dtype=np.float64).copy(); q = q_cmd.copy()
        BQ = self.b.state.body_q.numpy().astype(np.float64)
        T = [self.target(L, X) for L in self.links]
        st = []
        for L, (Rt, pt) in zip(self.links, T):
            r = L["root"]; gap0 = float(np.linalg.norm(BQ[r][:3] - pt))
            if self.ik and L["dofs"]:
                d = L["dofs"]
                for it in range(self.iters):
                    B = self._fk(q); R0 = quat_R(B[r][3:7]); e = np.concatenate([pt - B[r][:3], wrot * rotvec(Rt @ R0.T)])
                    if np.linalg.norm(e) < 1e-4: break
                    J = np.zeros((6, len(d)))
                    for i, k in enumerate(d):
                        qq = q.copy(); qq[k] += 1e-4; B2 = self._fk(qq); R2 = quat_R(B2[r][3:7])
                        J[:3, i] = (B2[r][:3] - B[r][:3]) / 1e-4; J[3:, i] = wrot * rotvec(R2 @ R0.T) / 1e-4
                    dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
                    q[d] = np.clip(q[d] + dq, self.lo[d], self.hi[d])
            st.append(gap0)
        B = self._fk(q)
        out = []
        for L, (Rt, pt), g0 in zip(self.links, T, st):
            r = L["root"]; Rr = quat_R(B[r][3:7]); gap = float(np.linalg.norm(B[r][:3] - pt))
            for b_ in L["bodies"]:                                                   # tip bodies exactly at the simulated pose
                Rb = quat_R(B[b_][3:7]); Rrel = Rr.T @ Rb; prel = Rr.T @ (B[b_][:3] - B[r][:3])
                B[b_][:3] = pt + Rt @ prel; B[b_][3:7] = R_quat(Rt @ Rrel)
            out.append(dict(link=L["name"], gap_before_mm=g0 * 10.0, gap_after_mm=gap * 10.0))
        self.b.state.body_q.assign(B.astype(np.float32))
        self.b.joint_q[:] = q_cmd                                                    # leave the commanded q in place for the caller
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
