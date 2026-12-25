"""Force-controlled (compliant) finger links for baked YAM + Sharpa hand assets. No pads, nothing added to the hand:
a chosen finger link stops being a kinematic collider and becomes a stiff free tet body of the link's own outer shape,
tied to the link's recorded motion by springs along its three axes whose force is capped per axis (solver option "max_force",
fem_spring build of the FEM solver). The fingertip follows the IK pose but cannot push harder than F_max.

    import os, sys; sys.path.insert(0, os.path.join(<task dir>, "..", "common"))
    from String_World_Solver.FEM.extensions.bimanual import compliant_hand
    ch = compliant_hand.build(asset_dir, out_dir, ["left_thumb", "left_index"], K=3000.0, F_max=4.0, substeps=10)
    ch.install(cfg, objects=["block"], mu=0.8)        # cfg: the scene dict, before json.dump
    ...
    r = compliant_hand.read_run(run_dir, os.path.join(out_dir, "compliant_meta.json"))   # forces, tracking error

See COMPLIANT_HAND.md next to this file. Pure Python (numpy only; trimesh is used for the optional error report).
Run the scene with the spring build of the solver (solver_patches/springs.diff): swpaths.CS_RUN_SPRING, cwd swpaths.SPRING_SRC.
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os
import numpy as np

import sys as _sys
_sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
SOLVER = _sw.CS_RUN_SPRING
SOLVER_CWD = _sw.SPRING_SRC


# ------------------------------------------------------------------------------------------------ files
def load_obj(path):
    V, F = [], []
    for l in open(path):
        p = l.split()
        if not p: continue
        if p[0] == "v": V.append([float(x) for x in p[1:4]])
        elif p[0] == "f": F.append([int(x.split("/")[0]) - 1 for x in p[1:4]])
    return np.array(V), np.array(F, dtype=np.int64)


def write_obj(path, V, F):
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in F: f.write("f %d %d %d\n" % tuple(np.asarray(t) + 1))


def write_msh(path, V, T):
    with open(path, "w") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(V))
        for i, p in enumerate(V): f.write("%d %.9g %.9g %.9g\n" % (i + 1, *p))
        f.write("$EndNodes\n$Elements\n%d\n" % len(T))
        for i, t in enumerate(T): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(np.asarray(t) + 1)))
        f.write("$EndElements\n")


# ------------------------------------------------------------------------------------------------ the link's tet mesh
def _far_hit(orig, dirs, V, F):
    """Farthest intersection distance of each ray (orig[i] + t dirs[i], t > 0) with the triangles; nan without a hit."""
    a, e1, e2 = V[F[:, 0]], V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]
    out = np.full(len(orig), np.nan)
    for i in range(len(orig)):
        p = np.cross(dirs[i], e2); det = np.einsum("ij,ij->i", e1, p)
        ok = np.abs(det) > 1e-18; inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        s = orig[i] - a; u = np.einsum("ij,ij->i", s, p) * inv
        q = np.cross(s, e1); v = (q @ dirs[i]) * inv; t = np.einsum("ij,ij->i", q, e2) * inv
        hit = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-9)
        if hit.any(): out[i] = t[hit].max()
    return out


_ROT = [[0, 1, 2, 3, 4, 5], [1, 2, 0, 4, 5, 3], [2, 0, 1, 5, 3, 4], [3, 5, 4, 0, 2, 1], [4, 3, 5, 1, 0, 2], [5, 4, 3, 2, 1, 0]]


def _prism(p):
    """Three tets of the prism p (p[k + 3] above p[k]); the diagonals follow the global vertex indices, so neighbours agree."""
    q = [p[k] for k in _ROT[int(np.argmin(p))]]
    if min(q[1], q[5]) < min(q[2], q[4]): return [[q[0], q[1], q[2], q[5]], [q[0], q[1], q[5], q[4]], [q[0], q[4], q[5], q[3]]]
    return [[q[0], q[1], q[2], q[4]], [q[0], q[4], q[2], q[5]], [q[0], q[4], q[5], q[3]]]


def envelope_tets(V, F, n_around=24, spacing=2.0e-3, n_cap=3):
    """Tet mesh of the outer envelope of a (possibly non-manifold, multi-part) link mesh.

    The link meshes of the baked hands are not watertight (15 to 45 parts, inner structure, non-manifold edges), so no
    tetrahedraliser could take them as they are, and none is installed. The envelope is sampled instead: stations every
    `spacing` along the link's principal axis, `n_around` rays per station perpendicular to the axis, and a fan of rays
    over each end; every ray keeps its FARTHEST hit on the link mesh, so every surface vertex of the result lies on the
    link's real outer surface. Between the samples the surface is piecewise linear. Returns V, T (positive volumes),
    the surface triangles, and a dict: anchors (8 surface vertices: two rings of four), axis vertices, stations."""
    c = V.mean(0); _, _, vt = np.linalg.svd(V - c, full_matrices=False); u = vt[0]
    e1 = vt[1]; e2 = np.cross(u, e1)
    tt = (V - c) @ u; rad = np.median(np.linalg.norm((V - c) - np.outer(tt, u), axis=1))
    margin = min(0.6 * rad, 0.25 * (tt.max() - tt.min()))
    t0, t1 = tt.min() + margin, tt.max() - margin
    n = max(2, int(np.ceil((t1 - t0) / spacing)))
    ang = 2 * np.pi * np.arange(n_around) / n_around; ring_dir = np.outer(np.cos(ang), e1) + np.outer(np.sin(ang), e2)
    P = []                                                                    # vertices
    from scipy.spatial import ConvexHull
    hullF = ConvexHull(V).simplices; n_hull = [0]; real = []                 # real[i]: vertex i is a hit on the link's own surface
    def cast(o, D):
        r = _far_hit(np.repeat(o[None], len(D), 0), D, V, F)
        miss = np.isnan(r)
        if miss.any():                                                        # a hole (the open joint end of a link): close it with the convex hull
            r[miss] = _far_hit(np.repeat(o[None], int(miss.sum()), 0), D[miss], V, hullF); n_hull[0] += int(miss.sum())
        if np.isnan(r).any(): raise RuntimeError("compliant_hand: the link axis leaves the link's convex hull")
        real.extend(~miss)
        return o + D * r[:, None]
    axis = [c + u * t for t in np.linspace(t0, t1, n + 1)]
    A = list(range(n + 1)); P += axis; real.extend([False] * (n + 1))
    rings = []
    for i in range(n + 1):
        rings.append(list(range(len(P), len(P) + n_around))); P += list(cast(axis[i], ring_dir))
    def cap(o, sgn):
        cr = []
        for j in range(1, n_cap + 1):
            al = 0.5 * np.pi * (1 - j / (n_cap + 1.0)); D = np.sin(al) * ring_dir + np.cos(al) * sgn * u
            cr.append(list(range(len(P), len(P) + n_around))); P.extend(cast(o, D))
        pole = len(P); P.extend(cast(o, (sgn * u)[None]))
        return cr, pole
    cs, ps = cap(axis[0], -1.0); ce, pe = cap(axis[n], +1.0)
    T = []
    K = n_around
    for i in range(n):
        for k in range(K):
            k2 = (k + 1) % K
            T += _prism([A[i], rings[i][k], rings[i][k2], A[i + 1], rings[i + 1][k], rings[i + 1][k2]])
    for apex, seq, pole in ((A[0], [rings[0]] + cs, ps), (A[n], [rings[n]] + ce, pe)):
        for j in range(len(seq) - 1):
            for k in range(K):
                k2 = (k + 1) % K; a, b, cc, d = seq[j][k], seq[j][k2], seq[j + 1][k2], seq[j + 1][k]
                if min(a, cc) < min(b, d): T += [[apex, a, b, cc], [apex, a, cc, d]]
                else: T += [[apex, a, b, d], [apex, b, cc, d]]
        for k in range(K): T.append([apex, seq[-1][k], seq[-1][(k + 1) % K], pole])
    P = np.array(P); T = np.array(T, dtype=np.int64)
    vol = np.einsum("ij,ij->i", np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]]), P[T[:, 3]] - P[T[:, 0]]) / 6
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    from collections import Counter
    fc = Counter(tuple(sorted(t[list(f)])) for t in T for f in ((0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3)))
    surf_keys = {f for f, m in fc.items() if m == 1}
    ec = Counter(tuple(sorted((f[a], f[b]))) for f in surf_keys for a, b in ((0, 1), (0, 2), (1, 2)))
    if max(fc.values()) != 2 or set(ec.values()) != {2}: raise RuntimeError("compliant_hand: the envelope tet mesh is not conforming (internal)")
    S = []                                                                    # outward surface triangles
    for t in T:
        for f, o in (((1, 2, 3), 0), ((0, 3, 2), 1), ((0, 1, 3), 2), ((0, 2, 1), 3)):
            if tuple(sorted(t[list(f)])) in surf_keys: S.append([t[f[0]], t[f[1]], t[f[2]]])
    i1, i2 = max(1, int(round(0.2 * n))), min(n - 1, int(round(0.8 * n)))
    if i1 == i2: i1, i2 = 0, n
    anchors = [rings[i][k] for i in (i1, i2) for k in (0, K // 4, K // 2, 3 * K // 4)]   # station i1: +e1, +e2, -e1, -e2; then station i2
    return P, T, np.array(S), dict(anchors=anchors, frame=np.array([u, e1, e2]), n_stations=n + 1, volume=float(np.abs(vol).sum()), min_tet_volume=float(np.abs(vol).min()),
                                   length=float(tt.max() - tt.min()), radius=float(rad), hull_filled=n_hull[0], real=np.array(real, bool))


def envelope_error(V, F, P, S, real=None):
    """Geometric error of the envelope in metres: (a) how far the new surface (triangle centroids and edge midpoints)
    stands off the link's real surface, (b) how far real link vertices stick out of the new body. Needs trimesh."""
    import trimesh
    orig = trimesh.Trimesh(V, F, process=False); new = trimesh.Trimesh(P, S, process=False)
    Sr = S if real is None else S[np.all(real[S], axis=1)]                     # leave out the hull closure of the open joint end
    tri = P[Sr]; pts = np.vstack([tri.mean(1), 0.5 * (tri[:, 0] + tri[:, 1]), 0.5 * (tri[:, 1] + tri[:, 2]), 0.5 * (tri[:, 0] + tri[:, 2])])
    d_new = trimesh.proximity.closest_point(orig, pts)[1]
    d_old = trimesh.proximity.closest_point(new, V)[1]
    # outside test by the solid angle of the closed new surface (no ray engine needed)
    a = P[S[:, 0]][None] - V[:, None]; b = P[S[:, 1]][None] - V[:, None]; cc = P[S[:, 2]][None] - V[:, None]
    la, lb, lc = np.linalg.norm(a, axis=2), np.linalg.norm(b, axis=2), np.linalg.norm(cc, axis=2)
    num = np.einsum("ijk,ijk->ij", a, np.cross(b, cc))
    den = la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc + np.einsum("ijk,ijk->ij", b, cc) * la + np.einsum("ijk,ijk->ij", cc, a) * lb
    wn = np.abs(np.arctan2(num, den).sum(1) / (2 * np.pi))
    out = wn < 0.5
    dp = np.where(out, d_old, 0.0)
    return dict(standoff_p50=float(np.percentile(d_new, 50)), standoff_p90=float(np.percentile(d_new, 90)), standoff_max=float(d_new.max()),
                protrude_p50=float(np.percentile(dp, 50)), protrude_p90=float(np.percentile(dp, 90)), protrude_max=float(dp.max()),
                watertight=bool(new.is_watertight))


def _rigid_fit(X0, X):
    """Rotation and translation taking X0 (n, 3) onto each X[f] (frames, n, 3): X ~ X0 R^T + p (least squares)."""
    c0 = X0.mean(0); cf = X.mean(1); H = np.einsum("ni,fnj->fij", X0 - c0, X - cf[:, None])
    U, _, Vt = np.linalg.svd(H); d = np.sign(np.linalg.det(np.einsum("fij,fjk->fik", U, Vt)))
    Dm = np.repeat(np.eye(3)[None], len(X), 0); Dm[:, 2, 2] = d
    R = np.einsum("fji,fjk,flk->fil", Vt, Dm, U)                               # R = V D U^T
    return R, cf - np.einsum("fij,j->fi", R, c0)


# ------------------------------------------------------------------------------------------------ the builder
def _expand(spec, links):
    """'left_thumb' -> the distal link and its elastomer cover (one rigid piece of the hand); a full link name -> itself;
    a list of link names -> those, fused into one body."""
    if isinstance(spec, (list, tuple)): return "_".join(spec[0].split("_")[:2]) + "_x%d" % len(spec), list(spec)
    if spec in links: return spec, [spec]
    names = [n for n in (spec + "_DP", spec + "_elastomer") if n in links]
    if not names: raise KeyError("compliant_hand: '%s' is neither a link nor a finger of this asset (links: %s)" % (spec, ", ".join(sorted(links))))
    return spec + "_tip", names


class CompliantHand:
    """Result of build(): bodies, colliders (both hands without the compliant links, plus the ghosts), springs,
    the material, exclusions; install(cfg, ...) puts them into a scene dict."""

    def __init__(self): self.bodies, self.colliders, self.springs, self.exclude, self.meta = [], [], [], [], {}

    def install(self, cfg, objects=(), mu=None):
        """Append everything to the scene dict `cfg` (bodies, colliders, springs, material, contact_table). Call it
        after the scene's own bodies are in cfg["bodies"]: every ghost is excluded from contact with every body that is
        in the scene at this moment. `objects`: body names that the fingers handle; with `mu` given, the pair friction of
        (compliant link, object) is set to it (otherwise the solver's default sqrt(mu_link * mu_object) applies).
        cfg["colliders"] entries named hand_left / hand_right are REPLACED by the reduced hands."""
        cfg.setdefault("materials", {})[self.meta["material"]] = self.material
        cfg["colliders"] = [c for c in cfg.get("colliders", []) if c["name"] not in ("hand_left", "hand_right")] + self.colliders
        cfg.setdefault("bodies", []).extend(self.bodies)
        self.meta["spring_offset"] = len(cfg.setdefault("springs", []))
        cfg["springs"].extend(self.springs)
        ct = cfg.setdefault("contact_table", {}); ex = ct.setdefault("exclude", []); fr = ct.setdefault("friction", [])
        ex.extend(self.exclude)
        for g in self.meta["links"].values():
            ex.extend([g["ghost"], b["name"]] for b in cfg["bodies"])
            if mu is not None: fr.extend([g["body"], o, float(mu)] for o in objects)
        json.dump(self.meta, open(self.meta["meta_file"], "w"), indent=1)
        return cfg


def build(asset_dir, out_dir, fingers, K=3000.0, F_max=4.0, zeta=1.0, friction=0.8, mu_hand=0.5, E=5e7, nu=0.3, density=1000.0,
          substeps=10, n_around=32, spacing=1.5e-3, prefix="fc", report_error=True, reach=0.04):
    """asset_dir: output of tool/bake_hand_motion.py (hand_<side>.obj, hand_<side>_kf.npy, hand_meta.json).
    out_dir:   where the generated files go (tet meshes, ghost meshes and keyframes, the reduced hands).
    fingers:   e.g. ["left_thumb", "left_index", "left_middle"] (distal link + its elastomer cover as one body), full
               link names ("left_index_MP"), or lists of link names to fuse.
    K, F_max may be dicts {finger spec: value} for per-finger values.
    K:         translational stiffness of a link's tie to its commanded pose (N/m), the same along each link axis.
    F_max:     force cap of the tie (N) along each link axis (along the link, and the two directions across it): the
               most the link can push in that direction; the corner case of all three axes at their cap is sqrt(3) F_max.
    reach:     length of the tie springs (m); longer = less cross-talk between the axes (K d^3 / (2 reach^2) for an offset d).
    zeta:      damping ratio of the tie for the link's own mass (1 = critical).
    friction:  the compliant links' friction coefficient; mu_hand: that of the remaining rigid hand.
    substeps:  solver steps per keyframe (1 / fps / dt), as in the scene's other keyframed colliders.
    The scene must start at the asset's first baked frame (the tet bodies are written at that pose)."""
    os.makedirs(out_dir, exist_ok=True)
    meta = _sw.load_json(os.path.join(asset_dir, "hand_meta.json"))
    ch = CompliantHand(); mat = prefix + "_link"
    ch.material = {"model": "NH", "E": E, "nu": nu, "density": density}
    ch.meta = dict(asset=os.path.abspath(asset_dir), K=K, F_max=F_max, zeta=zeta, friction=friction, material=mat, links={},
                   meta_file=os.path.join(os.path.abspath(out_dir), "compliant_meta.json"), fps=meta["fps"], substeps=substeps)
    by_side = {}
    for spec in fingers:
        side = (spec[0] if isinstance(spec, (list, tuple)) else spec).split("_")[0]
        by_side.setdefault(side, []).append(spec)
    for side in ("left", "right"):
        obj = os.path.join(asset_dir, "hand_%s.obj" % side); kfp = os.path.join(asset_dir, "hand_%s_kf.npy" % side)
        if not os.path.exists(obj): continue
        col = {"name": "hand_" + side, "type": "tri", "file": obj, "thickness": 0.0, "friction": mu_hand, "scale": [1, 1, 1], "rotation": [0, 0, 0],
               "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": kfp, "substeps": substeps}}
        if side not in by_side:
            ch.colliders.append(col); continue
        V, F = load_obj(obj); kf = np.load(kfp, mmap_mode="r"); links = meta["links"][side]
        drop = np.zeros(len(V), bool); made = []
        for spec in by_side[side]:
            name, parts = _expand(spec, links)
            Kl = K.get(spec, K.get(name)) if isinstance(K, dict) else K           # per-finger values: {spec: value}
            Fl_max = F_max.get(spec, F_max.get(name)) if isinstance(F_max, dict) else F_max
            sel = np.zeros(len(V), bool)
            for p in parts: sel[links[p][0]:links[p][1]] = True
            drop |= sel
            idx = np.where(sel)[0]; remap = -np.ones(len(V), np.int64); remap[idx] = np.arange(len(idx))
            Fl = remap[F[np.all(sel[F], axis=1)]]; Vl = np.asarray(kf[0][idx], dtype=np.float64)     # the link at the first baked frame
            P, T, S, info = envelope_tets(Vl, Fl, n_around=n_around, spacing=spacing)
            body = "%s_%s" % (prefix, name); ghost = "%s_ghost_%s" % (prefix, name)
            mp = os.path.join(out_dir, body + ".msh"); write_msh(mp, P, T)
            write_obj(os.path.join(out_dir, body + "_surface.obj"), P, S)                             # for renderers / inspection
            mass = density * info["volume"]
            # The tie: three families of four springs, one family per link axis (u along the link, e1, e2 across). A spring of
            # family a runs from a surface vertex of the body along +-a to a ghost point `reach` away, so it acts along a only;
            # the four attachment points of a family are spread across the other two axes, so the families that are NOT
            # saturated keep the link's orientation. Each family has stiffness K, damping and the force cap F_max.
            R, p = _rigid_fit(Vl, np.asarray(kf[:, idx], dtype=np.float64))
            u, e1, e2 = info["frame"]; an = info["anchors"]                                     # an[0..3]: station 1 at +e1, +e2, -e1, -e2; an[4..7]: station 2
            fam = [(u, [an[0], an[2], an[5], an[7]]), (e1, [an[1], an[3], an[5], an[7]]), (e2, [an[0], an[2], an[4], an[6]])]
            Pb, Pg, tiny = [], [], []
            for a_dir, vs in fam:
                for j, v in enumerate(vs):
                    q = P[v]; gq = q + (1.0 if j % 2 == 0 else -1.0) * reach * a_dir
                    Pb.append(q); Pg.append(gq)
                    tiny += [gq, gq + 1e-4 * e1, gq + 1e-4 * e2] if abs(a_dir @ u) > 0.5 else [gq, gq + 1e-4 * u, gq + 1e-4 * (e2 if abs(a_dir @ e1) > 0.5 else e1)]
            Pa = np.array(Pb); Pg = np.array(Pg); tiny = np.array(tiny)
            gk = (np.einsum("fij,nj->fni", R, tiny) + p[:, None]).astype(np.float32)
            gp = os.path.join(out_dir, ghost + ".obj"); write_obj(gp, tiny, [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(Pg))])
            np.save(os.path.join(out_dir, ghost + "_kf.npy"), gk)
            np.savez(os.path.join(out_dir, body + "_pose.npz"), R=R.astype(np.float32), p=p.astype(np.float32))   # link pose per keyframe: x = R x0 + p
            ch.bodies.append({"name": body, "type": "tet", "file": mp, "material": mat, "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                              "translation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": friction, "self_collision": False})
            ch.colliders.append({"name": ghost, "type": "tri", "file": gp, "thickness": 0.0, "friction": 0.0, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                                 "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": os.path.join(out_dir, ghost + "_kf.npy"), "substeps": substeps}})
            na = len(Pa); c_tot = zeta * 2.0 * np.sqrt(Kl * mass)
            first = len(ch.springs)
            for i in range(na):
                ch.springs.append({"a": {"body": body, "nearest": [float(x) for x in Pa[i]]}, "b": {"body": ghost, "vertex": 3 * i}, "stiffness": Kl / 4,
                                   "rest_length": reach, "damping": c_tot / 4, "max_force": Fl_max / 4})
            ch.exclude += [[body, "hand_" + side], [body, ghost]]
            g = dict(K=Kl, F_max=Fl_max, body=body, ghost=ghost, parts=parts, side=side, springs=[first, first + na], anchors=[[float(x) for x in q] for q in Pa], ghost_anchors=[[float(x) for x in q] for q in Pg], reach=reach,
                     axes=[[float(x) for x in v] for v in (u, e1, e2)],
                     n_vertices=int(len(P)), n_tets=int(len(T)), mass=float(mass), damping=float(c_tot), surface=os.path.join(out_dir, body + "_surface.obj"),
                     pose=os.path.join(out_dir, body + "_pose.npz"), mesh=mp, length_mm=info["length"] * 1e3, radius_mm=info["radius"] * 1e3, hull_filled_vertices=info["hull_filled"])
            if report_error:
                er = envelope_error(Vl, Fl, P, S, info["real"]); g["error_mm"] = {k: (v * 1e3 if isinstance(v, float) else v) for k, v in er.items()}
            ch.meta["links"][name] = g; made.append((name, parts))
        # compliant links of the same finger overlap at their joint: no contact between them
        for i in range(len(made)):
            for j in range(i + 1, len(made)):
                if made[i][1][0].split("_")[1] == made[j][1][0].split("_")[1]:
                    ch.exclude.append(["%s_%s" % (prefix, made[i][0]), "%s_%s" % (prefix, made[j][0])])
        # the rest of the hand stays a kinematic collider
        keep = ~drop; remap = -np.ones(len(V), np.int64); remap[keep] = np.arange(keep.sum())
        Fr = remap[F[np.all(keep[F], axis=1)]]
        ro = os.path.join(out_dir, "hand_%s_rest.obj" % side); rk = os.path.join(out_dir, "hand_%s_rest_kf.npy" % side)
        if len(Fr) == 0:                                                      # every link of this hand is compliant (test assets)
            ch.exclude = [e for e in ch.exclude if e[1] != "hand_" + side]; continue
        used = np.unique(Fr); rm2 = -np.ones(int(keep.sum()), np.int64); rm2[used] = np.arange(len(used)); kidx = np.where(keep)[0][used]
        write_obj(ro, np.asarray(kf[0][kidx], dtype=np.float64), rm2[Fr]); np.save(rk, np.asarray(kf[:, kidx], dtype=np.float32))
        col["file"] = ro; col["motion"]["file"] = rk; ch.colliders.insert(0 if side == "left" else len(ch.colliders), col)
    json.dump(ch.meta, open(ch.meta["meta_file"], "w"), indent=1)
    return ch


# ------------------------------------------------------------------------------------------------ reading a run back
def read_run(run_dir, meta_file, steps=None):
    """Per compliant link, from springs_<step>.npy (and x_<step>.npy for the force direction):
       t [n] s; error_mm [n] distance of the link from its commanded position; offset_axes_mm [n, 3] the same along the link
       axes (u, e1, e2 of meta "axes", at the link's current pose); force_axes [n, 3] N force of the tie on the link along those
       axes and force_norm [n]; saturated [n, 3] fraction of each axis family's springs at the cap; force [n, 3] N the same
       force in world coordinates (needs the x files of the same steps). dt is read from resolved_config.json."""
    import glob
    meta = _sw.load_json(meta_file); off = meta["spring_offset"]
    dt = _sw.load_json(os.path.join(run_dir, "resolved_config.json"))["simulation"]["dt"]
    fs = sorted(glob.glob(os.path.join(run_dir, "springs_*.npy")), key=lambda f: int(os.path.basename(f)[8:-4]))
    st = np.array([int(os.path.basename(f)[8:-4]) for f in fs])
    if steps is not None:
        m = np.isin(st, steps); fs = [f for f, k in zip(fs, m) if k]; st = st[m]
    S = np.stack([np.load(f) for f in fs])
    out = {}
    x0p = os.path.join(run_dir, "x_0.npy"); x0 = np.load(x0p).astype(np.float64) if os.path.exists(x0p) else None
    for name, g in meta["links"].items():
        a, b = off + g["springs"][0], off + g["springs"][1]; L, T = S[:, a:b, 0], S[:, a:b, 1]
        sgn = np.tile([1.0, -1.0], (b - a) // 2)                                # the ghost end is at +axis for even springs
        dax = ((L - g["reach"]) * sgn).reshape(len(st), 3, 4).mean(2)           # commanded - actual position along (u, e1, e2), m
        fax = (T * sgn).reshape(len(st), 3, 4).sum(2)                           # force of the tie on the link along (u, e1, e2), N
        r = dict(t=st * dt, steps=st, error_mm=np.linalg.norm(dax, axis=1) * 1e3, offset_axes_mm=dax * 1e3, force_axes=fax,
                 force_norm=np.linalg.norm(fax, axis=1), saturated=(np.abs(T) >= 0.999 * g.get("F_max", meta["F_max"]) / 4).reshape(len(st), 3, 4).mean(2))
        if x0 is not None:
            ib = [int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["anchors"]]
            ig = [int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["ghost_anchors"]]
            Fv = np.zeros((len(st), 3))
            for k, s in enumerate(st):
                xp = os.path.join(run_dir, "x_%d.npy" % s)
                if not os.path.exists(xp): Fv[k] = np.nan; continue
                X = np.load(xp).astype(np.float64); d = X[ig] - X[ib]; n = np.linalg.norm(d, axis=1)
                Fv[k] = (T[k][:, None] * d / np.maximum(n, 1e-12)[:, None]).sum(0)
            r["force"] = Fv; r["body_anchor_vertices"] = ib
        out[name] = r
    return out


def link_pose(run_dir, meta_file, name, step):
    """Simulated pose of a compliant link at a saved step: (R, p) with x = R x_first + p for the points x_first of the
    body at the first baked frame (use it to draw the link's surface, <body>_surface.obj, at its simulated pose)."""
    meta = _sw.load_json(meta_file); g = meta["links"][name]
    x0 = np.load(os.path.join(run_dir, "x_0.npy")).astype(np.float64); X = np.load(os.path.join(run_dir, "x_%d.npy" % step)).astype(np.float64)
    first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1)))
    V0, _ = load_obj(g["surface"])
    # the body's vertices are a contiguous block in file order; find its start from the first anchor
    k = int(np.argmin(np.linalg.norm(V0 - np.array(g["anchors"][0]), axis=1))); s = first - k
    R, p = _rigid_fit(x0[s:s + g["n_vertices"]], X[None, s:s + g["n_vertices"]])
    return R[0], p[0], X[s:s + g["n_vertices"]]


if __name__ == "__main__":
    import sys
    ch = build(sys.argv[1], sys.argv[2], sys.argv[3:])
    for n, g in ch.meta["links"].items():
        print(n, "parts", g["parts"], "| %d vertices, %d tets, mass %.2f g, length %.1f mm, radius %.1f mm | error mm:" % (
            g["n_vertices"], g["n_tets"], g["mass"] * 1e3, g["length_mm"], g["radius_mm"]), g.get("error_mm"))
