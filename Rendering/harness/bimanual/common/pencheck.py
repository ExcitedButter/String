"""Interpenetration checker for the YAM + Sharpa task renderers (CPU, warp).

Robot links are taken exactly as ViewerGL.log_state draws them (newton model of YamSharpaBench, body_q from eval_fk of the
recorded joint_q), objects as the renderer draws them (world cm). Penetration = negative signed distance (winding-number
sign) of
  (a) robot link vertices inside a closed object mesh, and
  (b) object vertices inside a robot link mesh (works for thin sheets / cloth / rods, too),
  (c) robot link vertices below the table top z = 0 inside the table footprint,
  (d) left-hand link vertices inside right-hand link meshes (and vice versa).
All lengths in cm internally; reports in mm.
"""
import os, sys, json
import numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[4]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")]
os.environ["CUDA_VISIBLE_DEVICES"] = ""
import warp as wp
wp.config.quiet = True
wp.init()
wp.set_device("cpu")


@wp.kernel
def _sd_kernel(mesh: wp.uint64, pts: wp.array(dtype=wp.vec3), max_d: float, out: wp.array(dtype=float)):
    i = wp.tid()
    p = pts[i]
    q = wp.mesh_query_point_sign_winding_number(mesh, p, max_d, 2.0, 0.5)
    if q.result:
        c = wp.mesh_eval_position(mesh, q.face, q.u, q.v)
        out[i] = wp.length(p - c) * q.sign
    else:
        out[i] = max_d


def signed_dist(mesh, pts, max_d=2.0):
    """signed distance of pts (n,3) to the wp.Mesh (negative inside); max_d where farther than max_d."""
    pts = np.ascontiguousarray(pts, dtype=np.float32)
    if len(pts) == 0: return np.zeros(0)
    P = wp.array(pts, dtype=wp.vec3); o = wp.zeros(len(pts), dtype=float)
    wp.launch(_sd_kernel, dim=len(pts), inputs=[mesh.id, P, float(max_d), o])
    return o.numpy()


_ORIENT = {}


def orient(V, F):
    """consistently oriented, outward faces (trimesh fix_winding / fix_inversion); cached per face array."""
    F = np.asarray(F, np.int64).reshape(-1, 3)
    key = (F.shape, hash(F[:64].tobytes()), hash(F[-64:].tobytes()))
    if key not in _ORIENT:
        import trimesh
        m = trimesh.Trimesh(np.asarray(V, float), F, process=False)
        trimesh.repair.fix_winding(m)
        if m.is_watertight: trimesh.repair.fix_inversion(m)
        _ORIENT[key] = np.asarray(m.faces, np.int64)
    return _ORIENT[key]


def make_mesh(V, F):
    return wp.Mesh(points=wp.array(np.ascontiguousarray(V, dtype=np.float32), dtype=wp.vec3),
                   indices=wp.array(np.ascontiguousarray(np.asarray(F, np.int32).reshape(-1)), dtype=wp.int32))


def quat_R(q):   # x y z w
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Robot:
    """The drawn robot: per shape a body-local mesh (wp.Mesh) and vertex samples."""

    def __init__(self, max_samples=2500):
        from robot_scene import YamSharpaBench
        self.bench = b = YamSharpaBench(device="cpu", with_table=True)
        m = b.model; st = m.shape_type.numpy(); sb = m.shape_body.numpy(); sc = m.shape_scale.numpy(); X = m.shape_transform.numpy()
        self.links = []
        for i in range(len(st)):
            if sb[i] < 0 or m.shape_source[i] is None: continue
            src = m.shape_source[i]; V = np.asarray(src.vertices, float) * sc[i]; F = np.asarray(src.indices, np.int32).reshape(-1, 3)
            R = quat_R(X[i][3:]); V = V @ R.T + X[i][:3]; F = orient(V, F)
            lab = b.body_labels[sb[i]].split("/")[-1]
            rng = np.random.default_rng(i)
            S = V if len(V) <= max_samples else V[rng.choice(len(V), max_samples, replace=False)]
            self.links.append(dict(name=lab, body=int(sb[i]), V=V, F=F, mesh=make_mesh(V, F), S=S, lo=V.min(0), hi=V.max(0),
                                   side=("left" if lab.startswith("left") else "right")))
        self.by_name = {L["name"]: L for L in self.links}

    def pose(self, q, override=None):
        """override: {body index: (R, p_cm)} poses that replace the FK result (e.g. compliant links at their simulated pose)."""
        self.bench.joint_q[:] = q
        bq = self.bench._fk()
        out = {}
        for L in self.links:
            if override and L["body"] in override: out[L["name"]] = (np.asarray(override[L["body"]][0], float), np.asarray(override[L["body"]][1], float)); continue
            T = bq[L["body"]]; out[L["name"]] = (quat_R(T[3:]), T[:3].astype(float))
        return out

    def world(self, name, pose, pts=None):
        R, p = pose[name]; P = self.by_name[name]["S"] if pts is None else pts
        return P @ R.T + p

    def world_aabb(self, name, pose):
        L = self.by_name[name]; R, p = pose[name]
        c = 0.5 * (L["lo"] + L["hi"]); h = 0.5 * (L["hi"] - L["lo"])
        cw = R @ c + p; hw = np.abs(R) @ h
        return cw - hw, cw + hw


def overlap(lo1, hi1, lo2, hi2, pad=0.0):
    return np.all(lo1 - pad <= hi2) and np.all(lo2 - pad <= hi1)


def check_frame(robot, q, objects, hidden=(), table=True, hands=True, max_d=1.5, table_xy=((-63.5, 63.5), (-8.1, 68.1)), extra_links=(), override=None, pairs=None):
    """objects: list of dict(name, V (n,3) cm world, F (m,3), closed bool).
    extra_links: list of dict(name, V, F, parent) for meshes drawn at simulated poses (compliant fingertips): checked like links.
    Returns list of (depth_mm, link, other, kind) with depth > 0 only (one row per link/other pair, the max)."""
    pose = robot.pose(q, override)
    rows = []
    obj_m = []
    for o in objects:
        V = np.asarray(o["V"], float); lo, hi = V.min(0), V.max(0)
        obj_m.append((o, V, lo, hi, make_mesh(V, orient(V, o["F"])) if o.get("closed") else None))
    links = [L for L in robot.links if L["name"] not in hidden]
    waabb = {L["name"]: robot.world_aabb(L["name"], pose) for L in links}
    for L in links:
        lo, hi = waabb[L["name"]]
        for o, V, olo, ohi, om in obj_m:
            if not overlap(lo, hi, olo, ohi, 0.2): continue
            dep = 0.0
            if om is not None:
                d = signed_dist(om, robot.world(L["name"], pose), max_d); dep = max(dep, -d.min())
            # object vertices into link frame
            R, p = pose[L["name"]]
            sel = np.all((V >= lo - 0.2) & (V <= hi + 0.2), axis=1)
            if sel.any():
                d2 = signed_dist(L["mesh"], (V[sel] - p) @ R, max_d); dep = max(dep, -d2.min())
            if dep > 0: rows.append((dep * 10, L["name"], o["name"], "link-object"))
        if table:
            W = robot.world(L["name"], pose)
            inside = (W[:, 0] > table_xy[0][0]) & (W[:, 0] < table_xy[0][1]) & (W[:, 1] > table_xy[1][0]) & (W[:, 1] < table_xy[1][1])
            if inside.any() and W[inside, 2].min() < 0 and "base" not in L["name"]:
                rows.append((-W[inside, 2].min() * 10, L["name"], "table", "link-table"))
    for e in extra_links:
        V = np.asarray(e["V"], float); elo, ehi = V.min(0), V.max(0); em = make_mesh(V, orient(V, e["F"]))
        for o, OV, olo, ohi, om in obj_m:
            if not overlap(elo, ehi, olo, ohi, 0.2): continue
            dep = 0.0
            if om is not None:
                d = signed_dist(om, V, max_d); dep = max(dep, -d.min())
            sel = np.all((OV >= elo - 0.2) & (OV <= ehi + 0.2), axis=1)
            if sel.any(): dep = max(dep, -signed_dist(em, OV[sel], max_d).min())
            if dep > 0: rows.append((dep * 10, e["name"], o["name"], "simlink-object"))
        if table and V[:, 2].min() < 0: rows.append((-V[:, 2].min() * 10, e["name"], "table", "simlink-table"))
    if hands:
        Ls = [L for L in links if L["side"] == "left" and "base" not in L["name"]]; Rs = [L for L in links if L["side"] == "right" and "base" not in L["name"]]
        for A in Ls:
            for B in Rs:
                la, ha = waabb[A["name"]]; lb, hb = waabb[B["name"]]
                if not overlap(la, ha, lb, hb): continue
                Ra, pa = pose[A["name"]]; Rb, pb = pose[B["name"]]
                d1 = signed_dist(B["mesh"], (robot.world(A["name"], pose) - pb) @ Rb, max_d).min()
                d2 = signed_dist(A["mesh"], (robot.world(B["name"], pose) - pa) @ Ra, max_d).min()
                dep = -min(d1, d2)
                if dep > 0: rows.append((dep * 10, A["name"], B["name"], "hand-hand"))
    return rows


def summarize(all_rows, top=25, thresh=0.3):
    """all_rows: list of (t, frame, rows). Prints the worst per (link, other) pair and returns a json-able dict."""
    best = {}
    for t, j, rows in all_rows:
        for dep, a, b, kind in rows:
            k = (a, b, kind)
            if k not in best or dep > best[k][0]: best[k] = (dep, t, j)
            best.setdefault(("_n", k), 0)
    cnt = {}
    for t, j, rows in all_rows:
        for dep, a, b, kind in rows:
            if dep >= thresh: cnt[(a, b, kind)] = cnt.get((a, b, kind), 0) + 1
    items = sorted([(v[0], k, v[1], v[2]) for k, v in best.items() if k[0] != "_n"], reverse=True)
    out = []
    for dep, (a, b, kind), t, j in items[:top]:
        print("  %7.2f mm  t=%6.2f s (frame %4d)  %-28s vs %-22s [%s]  frames>=%.1fmm: %d" % (dep, t, j, a, b, kind, thresh, cnt.get((a, b, kind), 0)))
        out.append(dict(depth_mm=round(float(dep), 2), t=round(float(t), 3), frame=int(j), link=a, other=b, kind=kind, n_frames_over=int(cnt.get((a, b, kind), 0))))
    return out


def worst_per_frame(all_rows, kinds=None):
    """[(t, frame, max depth, link, other)] for plotting / picking frames."""
    r = []
    for t, j, rows in all_rows:
        rr = [x for x in rows if kinds is None or x[3] in kinds]
        m = max(rr, key=lambda x: x[0]) if rr else (0.0, "", "", "")
        r.append((round(float(t), 3), int(j), round(float(m[0]), 2), m[1], m[2]))
    return r
