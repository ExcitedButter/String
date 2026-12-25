"""Render-audit helpers (CPU only): robot link geometry of the YAM+Sharpa bench in body frames, per-frame FK, convex-hull
penetration tests between drawn robot links and simulated objects, and the simulated pose of force-controlled links.

All lengths in cm (the bench / renderer unit) unless a name says _mm.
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [SP.COMMON]
import warp as wp                                   # noqa: E402
wp.config.log_level = wp.LOG_WARNING if hasattr(wp, "LOG_WARNING") else None
try: wp.set_device("cpu")
except Exception: pass
from scipy.spatial import ConvexHull               # noqa: E402


def quat_R(q):
    """xyzw quaternion(s) -> rotation matrix(es)."""
    q = np.asarray(q, dtype=np.float64); x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z); R[..., 0, 1] = 2 * (x * y - z * w); R[..., 0, 2] = 2 * (x * z + y * w)
    R[..., 1, 0] = 2 * (x * y + z * w); R[..., 1, 1] = 1 - 2 * (x * x + z * z); R[..., 1, 2] = 2 * (y * z - x * w)
    R[..., 2, 0] = 2 * (x * z - y * w); R[..., 2, 1] = 2 * (y * z + x * w); R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def R_quat(R):
    """rotation matrix -> xyzw quaternion."""
    R = np.asarray(R, dtype=np.float64); t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2; w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s; y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2; w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s; y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2; w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s; y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2; w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s; y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    q = np.array([x, y, z, w]); return q / np.linalg.norm(q)


def rigid_fit(A, B):
    """R, p with B ~ A R^T + p (least squares)."""
    ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)); D = np.diag([1, 1, d]); R = Vt.T @ D @ U.T
    return R, cb - R @ ca


class RobotGeom:
    """Body-frame geometry of every robot link shape of a YamSharpaBench (cm)."""

    def __init__(self, bench, n_sample=600):
        m = bench.model; self.bench = bench
        sb = m.shape_body.numpy(); X = m.shape_transform.numpy(); sc = m.shape_scale.numpy(); src = m.shape_source
        self.body_label = [str(x).split("/")[-1] for x in m.body_label]
        self.links = []                                                       # (body index, name, V body frame, hull eq, sample V)
        rng = np.random.default_rng(0)
        for s in range(len(sb)):
            if sb[s] < 0 or src[s] is None or not hasattr(src[s], "vertices"): continue
            V = np.asarray(src[s].vertices, dtype=np.float64) * sc[s]
            R = quat_R(X[s][3:7]); V = V @ R.T + X[s][:3]
            F = np.asarray(src[s].indices, dtype=np.int64).reshape(-1, 3)
            h = ConvexHull(V); eq = h.equations                                # n.x + d <= 0 inside
            samp = V[rng.choice(len(V), min(n_sample, len(V)), replace=False)]
            self.links.append(dict(body=int(sb[s]), name=self.body_label[sb[s]], V=V, F=F, eq=eq, samp=samp, lo=V.min(0), hi=V.max(0)))
        self.by_name = {l["name"]: l for l in self.links}

    def body_index(self, name):
        return self.body_label.index(name)


def fk(bench, q):
    bench.joint_q[:] = q
    return bench._fk().astype(np.float64)                                    # (n_body, 7): p (cm), quat xyzw


def to_body(bq, P):
    """world points P (cm) -> frame of body transform bq (7,)."""
    R = quat_R(bq[3:7]); return (P - bq[:3]) @ R


def to_world(bq, P):
    R = quat_R(bq[3:7]); return P @ R.T + bq[:3]


def hull_depth(eq, Pb):
    """penetration depth (cm, >0 inside) of body-frame points Pb in the convex hull with equations eq; -inf-ish outside."""
    s = Pb @ eq[:, :3].T + eq[:, 3]                                           # (n, n_planes)
    return -s.max(1)


def links_vs_points(geom, BQ, P, links=None, margin=0.0):
    """For each robot link (or the subset `links` by name): deepest point of P (world cm) inside its convex hull.
    Returns list of (depth cm, link name, index of the point)."""
    out = []
    lo, hi = P.min(0), P.max(0)
    for L in geom.links:
        if links is not None and L["name"] not in links: continue
        bq = BQ[L["body"]]
        # world AABB of the link, cheap prefilter
        Vw = to_world(bq, np.array([[a, b, c] for a in (L["lo"][0], L["hi"][0]) for b in (L["lo"][1], L["hi"][1]) for c in (L["lo"][2], L["hi"][2])]))
        wl, wh = Vw.min(0) - margin, Vw.max(0) + margin
        if np.any(wh < lo) or np.any(wl > hi): continue
        sel = np.all((P >= wl) & (P <= wh), axis=1)
        if not sel.any(): continue
        idx = np.where(sel)[0]; d = link_depth(L, to_body(bq, P[idx]))
        k = int(np.argmax(d))
        if d[k] > 0: out.append((float(d[k]), L["name"], int(idx[k])))
    return out


def winding(V, F, P, chunk=20000):
    """generalized winding number of points P w.r.t. triangle mesh (V, F) (any closedness); ~1 inside a closed shell."""
    P = np.asarray(P, dtype=np.float64)
    if len(P) == 0: return np.zeros(0)
    A0, B0, C0 = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    out = np.zeros(len(P)); step = max(1, chunk // max(1, len(F)) * 50)
    for i in range(0, len(P), step):
        p = P[i:i + step, None, :]
        a, b, c = A0[None] - p, B0[None] - p, C0[None] - p
        la, lb, lc = np.linalg.norm(a, axis=2), np.linalg.norm(b, axis=2), np.linalg.norm(c, axis=2)
        num = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        den = la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc + np.einsum("ijk,ijk->ij", b, c) * la + np.einsum("ijk,ijk->ij", c, a) * lb
        out[i:i + step] = np.arctan2(num, den).sum(1) / (2 * np.pi)
    return out


def _tm(key, V, F, cache={}):
    import trimesh
    if key not in cache:
        tm = trimesh.Trimesh(V, F, process=False); cache[key] = (tm, tm.face_normals.copy())
    return cache[key]


def mesh_depth(tm, fn, P):
    """depth (>0 inside) of points P w.r.t. a triangle mesh: closest point; candidates flagged inside by that face's outward
    normal are CONFIRMED with the generalized winding number (|w| > 0.5), which removes the false 'inside' of points whose
    closest point lies on a sharp edge."""
    import trimesh
    P = np.asarray(P, dtype=np.float64)
    if len(P) == 0: return np.zeros(0)
    c, dist, tri = trimesh.proximity.closest_point(tm, P)
    sgn = np.einsum("ij,ij->i", P - c, fn[tri]); out = np.zeros(len(P))
    cand = np.where((sgn < 0) & (dist > 1e-9))[0]
    if len(cand):
        # only the deepest confirmed point matters to the callers: confirm candidates in descending depth, stop at the first
        cand = cand[np.argsort(-dist[cand])]; V, F = np.asarray(tm.vertices), np.asarray(tm.faces)
        for i in range(0, len(cand), 8):
            c8 = cand[i:i + 8]; ok = c8[np.abs(winding(V, F, P[c8])) > 0.5]
            if len(ok): out[ok] = dist[ok]; break
    return out


def link_depth(L, Pb):
    """depth (cm, 0 outside) of body-frame points Pb inside the link's REAL mesh: convex-hull prefilter, then the closest point
    on the mesh and the sign of that face's normal (the outer shell decides near the surface)."""
    d = np.zeros(len(Pb))
    if len(Pb) == 0: return d
    h = hull_depth(L["eq"], Pb); cand = np.where(h > 0)[0]
    if len(cand) == 0: return d
    tm, fn = _tm(id(L), L["V"], L["F"])
    d[cand] = mesh_depth(tm, fn, Pb[cand])
    return d


def link_samples_world(geom, BQ, names=None):
    """dict name -> sampled link vertices in world (cm)."""
    return {L["name"]: to_world(BQ[L["body"]], L["samp"]) for L in geom.links if names is None or L["name"] in names}


# ---------------------------------------------------------------- force-controlled (compliant) links
class Compliant:
    """The simulated pose of each compliant link of a run vs. its IK (commanded) pose.

    meta: compliant_meta.json; x0: sim positions at step 0 (m); BQ0: bench body_q at the frame of step 0 (the asset's first baked frame)."""

    def __init__(self, meta_file, x0, geom, BQ0):
        from String_World_Solver.FEM.extensions.bimanual import compliant_hand
        self.meta = _sw.load_json(meta_file); self.geom = geom; self.links = []
        for nm, g in self.meta["links"].items():
            V0, SF = compliant_hand.load_obj(g["surface"])
            first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1)))
            k = int(np.argmin(np.linalg.norm(V0 - np.array(g["anchors"][0]), axis=1))); s = first - k
            parts = g["parts"]; bodies = [geom.body_index(p) for p in parts]
            X0 = x0[s:s + g["n_vertices"]] * 100.0
            # body-frame coordinates of the simulated body's vertices at step 0 (relative to the FIRST part = the DP link)
            Xb = to_body(BQ0[bodies[0]], X0)
            self.links.append(dict(name=nm, s=s, n=g["n_vertices"], F=SF, parts=parts, bodies=bodies, Xb=Xb, X0=X0))

    def sim_pose(self, L, X, BQ):
        """(R, p) world pose of the DP body as the simulation has it (fit of the sim vertices to the body-frame vertices),
        the sim vertices (cm) and the vertex-wise offset of the IK-drawn copy from the simulated one (cm)."""
        Xs = X[L["s"]:L["s"] + L["n"]] * 100.0
        R, p = rigid_fit(L["Xb"], Xs)
        Xik = to_world(BQ[L["bodies"][0]], L["Xb"])
        return R, p, Xs, np.linalg.norm(Xik - Xs, axis=1)
