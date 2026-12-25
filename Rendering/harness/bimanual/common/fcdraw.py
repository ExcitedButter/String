"""Draw force-controlled (compliant_hand.py) finger links consistently with the simulation.

Problem in the task renderers: viewer.log_state(bench.state) draws EVERY hand link at its commanded (IK) pose, including the
compliant links whose commanded pose is 2-3 mm INSIDE the object (commanded over-closure), and the simulated link is drawn on
top as a separate orange tet-surface blob. Result: the IK-drawn fingertip visibly sinks into the object while the blob sits
on its surface. The two representations show different contact depths.

Fix (render-only, the simulation is untouched), per the 01:20 brief update: what is drawn is what was simulated.
  * every compliant link is drawn as its simulated ENVELOPE surface (the tet body's boundary triangles with the simulated vertex
    positions of x_<step>.npy), log_mesh("/fc_<name>"); the real link meshes of those bodies (e.g. thumb_DP + thumb_elastomer)
    are NOT drawn (their bodies are moved 100 m below the scene before log_state);
  * so that the envelope does not hang off its finger (a visible gap or overlap at the joint), the joint angles of that
    finger's chain (palm -> distal) are re-solved so the chain's distal body lands on the simulated pose of the envelope
    (rigid fit of the simulated vertices; correction relative to the commanded pose of the same keyframe). Residual reported.
  * all other links stay at their commanded (= kinematic collider) pose; everything still goes through viewer.log_state /
    log_mesh, so lab_render/capture.py records it as usual.

    fx = FCDraw(bench, fc_meta_file, run_dir)                     # bench: YamSharpaBench; positions in x_<step>.npy in metres
    q_fixed = fx.apply(step, q_cmd, X)[0]; bench.joint_q[:] = q_fixed; bench._fk(); fx.hide()
    viewer.log_state(bench.state); for nm, V, F in fx.envelope(X): viewer.log_mesh("/fc_" + nm, V, F, ...)
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os
import numpy as np


def _rigid_fit(A, B):
    ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, S, Vt = np.linalg.svd(H); d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


def _qR(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _Rq(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2; w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s; y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2; w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s; y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2; w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s; y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2; w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s; y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    q = np.array([x, y, z, w]); return q / np.linalg.norm(q)


def _axis_R(a, t):
    a = a / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K


def _load_obj(p):
    V, F = [], []
    for l in open(p):
        if l.startswith("v "): V.append([float(x) for x in l.split()[1:4]])
        elif l.startswith("f "): F.append([int(x.split("/")[0]) - 1 for x in l.split()[1:4]])
    return np.array(V), np.array(F)


class _Chain:
    """numpy FK of one finger chain (palm body -> distal parts) from the newton model's joint frames."""

    def __init__(self, model, labels, end_bodies):
        jt = model.joint_type.numpy(); jp = model.joint_parent.numpy(); jc = model.joint_child.numpy(); qs = model.joint_q_start.numpy()
        Xp = model.joint_X_p.numpy(); Xc = model.joint_X_c.numpy(); ax = model.joint_axis.numpy(); ds = model.joint_qd_start.numpy()
        lo = model.joint_limit_lower.numpy(); hi = model.joint_limit_upper.numpy()
        of = {int(jc[j]): j for j in range(len(jt))}
        seq = []                                     # joints from the palm outwards, ending at every end body
        need = set()
        for b in end_bodies:
            path = []; c = b
            while True:
                j = of[c]; p = int(jp[j]); path.append(j)
                if "hand_C_MC" in labels[p] or p < 0: break
                c = p
            for j in reversed(path):
                if j not in need: need.add(j); seq.append(j)
        self.root = int(jp[seq[0]]); self.seq = seq; self.jt = jt; self.jp = jp; self.jc = jc
        T = lambda x: (_qR(x[3:]), x[:3].astype(float))
        self.Xp = {j: T(Xp[j]) for j in seq}; self.Xc = {j: T(Xc[j]) for j in seq}
        self.axis = {j: ax[ds[j]].astype(float) for j in seq if jt[j] == 1}
        self.qi = [int(qs[j]) for j in seq if jt[j] == 1]; self.rev = [j for j in seq if jt[j] == 1]
        self.lim = np.array([[lo[ds[j]], hi[ds[j]]] for j in self.rev])

    def fk(self, root_T, q):
        """root_T: (R, p) world pose of the palm body; q: joint values for self.rev. Returns {body: (R, p)}."""
        out = {self.root: root_T}; qd = dict(zip(self.rev, q))
        for j in self.seq:
            Rw, pw = out[int(self.jp[j])]; Rp, pp = self.Xp[j]; Rc, pc = self.Xc[j]
            R1 = Rw @ Rp; p1 = Rw @ pp + pw
            if j in qd: R1 = R1 @ _axis_R(self.axis[j], qd[j])
            Rci = Rc.T; R2 = R1 @ Rci; p2 = p1 - R2 @ pc
            out[int(self.jc[j])] = (R2, p2)
        return out


class FCDraw:
    def __init__(self, bench, fc_meta_file, run_dir, links=None, ik=True, prox_weight=0.0):
        self.bench = bench; m = bench.model; labels = [l.split("/")[-1] for l in bench.body_labels]
        self.labels = labels; self.run = run_dir; self.ik = ik; self.prox_weight = prox_weight   # >0: keep the proximal joints near their command (cm per rad)
        fm = _sw.load_json(fc_meta_file); self.substeps = int(fm.get("substeps", 10))
        x0 = np.load(os.path.join(run_dir, "x_0.npy")).astype(np.float64)
        self.L = []
        for name, g in fm["links"].items():
            if links is not None and name not in links: continue
            V0, _ = _load_obj(g["surface"])
            k = int(np.argmin(np.linalg.norm(V0 - np.array(g["anchors"][0]), axis=1))); first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1)))
            s = first - k; n = int(g["n_vertices"])
            assert np.abs(x0[s:s + n] - V0).max() < 1e-5, "fc vertex block not found for " + name
            _, Fs = _load_obj(g["surface"])
            pz = np.load(g["pose"]); bodies = [labels.index(p) for p in g["parts"]]
            # all bodies of that finger beyond the palm that hang below the compliant parts (elastomer, fingertip frame) follow the parts
            self.L.append(dict(name=name, s=s, n=n, X0=x0[s:s + n], F=Fs.astype(np.int32), parts=list(g["parts"]), Rc=pz["R"].astype(np.float64), pc=pz["p"].astype(np.float64), bodies=bodies,
                               chain=_Chain(m, labels, bodies) if ik else None))
        self._last = {}

    def sim_delta(self, Lk, step, X=None):
        """correction (R_D, p_D [m]) that maps the commanded link pose at this step onto the simulated one."""
        if X is None: X = np.load(os.path.join(self.run, "x_%d.npy" % step)).astype(np.float64)
        Rs, ps = _rigid_fit(Lk["X0"], X[Lk["s"]:Lk["s"] + Lk["n"]])
        k = min(int(round(step / self.substeps)), len(Lk["Rc"]) - 1); Rc, pc = Lk["Rc"][k], Lk["pc"][k]
        RD = Rs @ Rc.T; pD = ps - RD @ pc
        return RD, pD

    def apply(self, step, q_cmd, X=None, scale=100.0):
        """Returns (q_fixed, targets, info). targets: {body index: (R, p_cm)} exact simulated poses of the compliant bodies.
        scale: renderer units per metre (100: cm)."""
        b = self.bench; b.joint_q[:] = q_cmd; bq = b._fk()
        q = np.array(q_cmd, dtype=np.float64).copy(); targets = {}; info = {}
        if X is None: X = np.load(os.path.join(self.run, "x_%d.npy" % step)).astype(np.float64)
        for Lk in self.L:
            RD, pD = self.sim_delta(Lk, step, X)
            tg = {}
            for bi in Lk["bodies"]:
                R = _qR(bq[bi][3:]); p = bq[bi][:3].astype(float)
                tg[bi] = (RD @ R, RD @ p + pD * scale)
            targets.update(tg)
            shift = np.linalg.norm(pD * scale + (RD - np.eye(3)) @ bq[Lk["bodies"][0]][:3]) * 10.0   # mm, at the link origin
            res = 0.0
            if self.ik:
                ch = Lk["chain"]; root_T = (_qR(bq[ch.root][3:]), bq[ch.root][:3].astype(float))
                qq = q[ch.qi].copy()
                pts = np.array([[0, 0, 0], [1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]])          # 1 cm frame points per part body
                q_c = qq.copy(); wv = np.full(len(qq), self.prox_weight); wv[-1] = 0.0          # the distal joint is free
                def err(qv):
                    out = ch.fk(root_T, qv); e = []
                    for bi in Lk["bodies"]:
                        R, p = out[bi]; Rt, pt = tg[bi]; e.append((pts @ R.T + p) - (pts @ Rt.T + pt))
                    return np.concatenate(e).ravel() if self.prox_weight <= 0 else np.r_[np.concatenate(e).ravel(), wv * (qv - q_c)]
                e0 = err(qq)
                for it in range(30):
                    J = np.zeros((len(e0), len(qq)))
                    for i in range(len(qq)):
                        d = np.zeros(len(qq)); d[i] = 1e-5; J[:, i] = (err(qq + d) - e0) / 1e-5
                    dq = -np.linalg.solve(J.T @ J + 1e-6 * np.eye(len(qq)), J.T @ e0)
                    qn = np.clip(qq + dq, ch.lim[:, 0] - 0.02, ch.lim[:, 1] + 0.02); en = err(qn)
                    if en @ en < e0 @ e0: qq, e0 = qn, en
                    if np.abs(dq).max() < 1e-7: break
                q[ch.qi] = qq
                # residual = how far the IK chain's distal body is from the simulated pose (the joint gap left when the parts are pinned)
                ne = 3 * len(pts) * len(Lk["bodies"]); res = np.abs(e0[:ne].reshape(-1, 3)).max() * 10.0
            info[Lk["name"]] = dict(shift_mm=float(shift), ik_residual_mm=float(res))
        self._last = targets
        return q, targets, info

    def hidden_links(self):
        return [p for Lk in self.L for p in Lk["parts"]]

    def envelope(self, X, scale=100.0):
        """[(name, V (n,3) float32 in renderer units, F (m,3) int32)] simulated envelope surfaces of the compliant links."""
        return [(Lk["name"], (np.asarray(X[Lk["s"]:Lk["s"] + Lk["n"]], np.float64) * scale).astype(np.float32), Lk["F"]) for Lk in self.L]

    def hide(self, far=-1.0e4):
        """after bench._fk(): move the real link bodies of the compliant links far below the scene (not drawn)."""
        bq = self.bench.state.body_q.numpy()
        for Lk in self.L:
            for bi in Lk["bodies"]: bq[bi][:3] = [0.0, 0.0, far]
        self.bench.state.body_q.assign(bq)

    def override(self, targets=None):
        """after bench._fk() with the fixed q: put the compliant bodies exactly on their simulated poses."""
        targets = self._last if targets is None else targets
        if not targets: return
        bq = self.bench.state.body_q.numpy()
        for bi, (R, p) in targets.items():
            bq[bi][:3] = p; bq[bi][3:] = _Rq(R)
        self.bench.state.body_q.assign(bq)
