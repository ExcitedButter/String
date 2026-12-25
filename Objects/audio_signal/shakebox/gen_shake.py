#!/usr/bin/env python
"""Shake-box scene for String_World FEM (cs_run): a closed opaque box (keyframed triangle collider) is shaken by a
scripted motion; inside are N small stiff parts (tet bodies).

  loose : the parts are free, they slide, fly and hit the walls
  fixed : the same parts are glued to the box floor (every vertex follows the box: a fixed counterweight of equal mass)

Writes configs/<name>.json and assets/<name>_*.{obj,mesh,npy}. Units m, z up. Nothing inside the repo is touched.
  gen_shake.py loose --name shake_loose [--parts 3] [--freq 4] [--amp 0.03] [--seed 0]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def icosphere(sub):
    t = (1 + 5 ** 0.5) / 2
    V = np.array([[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t], [0, 1, -t],
                  [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]], float)
    F = [[0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
         [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1]]
    V /= np.linalg.norm(V, axis=1)[:, None]; V = list(V)
    for _ in range(sub):
        cache = {}; F2 = []
        def mid(a, b):
            k = (min(a, b), max(a, b))
            if k not in cache:
                m = V[a] + V[b]; V.append(m / np.linalg.norm(m)); cache[k] = len(V) - 1
            return cache[k]
        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a); F2 += [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
        F = F2
    return np.array(V), np.array(F)


def write_ball_mesh(path, radius, sub=1):
    V, F = icosphere(sub); V = np.vstack([V * radius, [0, 0, 0]]); c = len(V)       # centre fan of tets
    with open(path, "w") as f:
        f.write("MeshVersionFormatted 1\nDimension 3\nVertices\n%d\n" % len(V))
        for v in V: f.write("%.9g %.9g %.9g 0\n" % tuple(v))
        f.write("Tetrahedra\n%d\n" % len(F))
        for a, b, cc in F: f.write("%d %d %d %d 0\n" % (a + 1, b + 1, cc + 1, c))
        f.write("End\n")
    vol = sum(abs(np.dot(V[a], np.cross(V[b], V[cc]))) / 6 for a, b, cc in F)
    return V, vol


def box_mesh(half, n=4):
    """Closed box, each face n x n quads. Returns V, F and the face id of every triangle."""
    V = []; F = []
    for ax in range(3):
        u, w = (ax + 1) % 3, (ax + 2) % 3
        for sgn in (-1, 1):
            base = len(V)
            for i in range(n + 1):
                for j in range(n + 1):
                    p = np.zeros(3); p[ax] = sgn * half[ax]; p[u] = (2 * i / n - 1) * half[u]; p[w] = (2 * j / n - 1) * half[w]
                    V.append(p)
            for i in range(n):
                for j in range(n):
                    a = base + i * (n + 1) + j; b = a + 1; c = a + n + 1; d = c + 1
                    F += [[a, c, b], [b, c, d]] if sgn > 0 else [[a, b, c], [b, d, c]]
    return np.array(V), np.array(F)


def rot(axis, ang):
    axis = np.asarray(axis, float); axis /= np.linalg.norm(axis); K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["loose", "fixed"]); ap.add_argument("--name", default=None)
    ap.add_argument("--parts", type=int, default=3); ap.add_argument("--radius", type=float, default=0.007)
    ap.add_argument("--density", type=float, default=7800.0, help="steel parts")
    ap.add_argument("--E", type=float, default=5e7, help="Young's modulus of the simulated part (softer than steel so the implicit solve stays well conditioned)")
    ap.add_argument("--box", type=float, nargs=3, default=[0.10, 0.07, 0.05], help="inner size x y z (m)")
    ap.add_argument("--centre", type=float, nargs=3, default=[0.0, 0.3, 0.30])
    ap.add_argument("--dt", type=float, default=0.001)
    ap.add_argument("--rest", type=float, default=0.4); ap.add_argument("--shake", type=float, default=2.0); ap.add_argument("--tail", type=float, default=0.6)
    ap.add_argument("--freq", type=float, default=4.0); ap.add_argument("--amp", type=float, default=0.03)
    ap.add_argument("--dir", type=float, nargs=3, default=[1.0, 0.0, 0.5], help="shake direction (world)")
    ap.add_argument("--wobble-deg", type=float, default=8.0, help="pitch oscillation about y during the shake")
    ap.add_argument("--friction", type=float, default=0.3); ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    name = a.name or f"shake_{a.mode}"; rng = np.random.default_rng(a.seed)
    os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True)
    half = np.array(a.box) / 2; C = np.array(a.centre)

    # ---- the box and its motion
    Vb, Fb = box_mesh(half)
    obj = f"{HERE}/assets/{name}_box.obj"
    with open(obj, "w") as f:
        for v in Vb: f.write("v %.9g %.9g %.9g\n" % tuple(v))
        for t in Fb: f.write("f %d %d %d\n" % tuple(t + 1))
    T = a.rest + a.shake + a.tail; n = int(round(T / a.dt)); t = np.arange(n + 1) * a.dt
    ts = np.clip(t - a.rest, 0, a.shake); ramp = 0.25
    env = np.clip(ts / ramp, 0, 1) * np.clip((a.shake - ts) / ramp, 0, 1); env = env * env * (3 - 2 * env)   # smooth in and out
    d = np.array(a.dir) / np.linalg.norm(a.dir)
    disp = (a.amp * env * np.sin(2 * np.pi * a.freq * ts))[:, None] * d[None]
    ang = np.deg2rad(a.wobble_deg) * env * np.sin(2 * np.pi * a.freq * ts + np.pi / 2)
    R = np.stack([rot([0, 1, 0], x) for x in ang]); p = C[None] + disp
    KFb = np.einsum("fij,nj->fni", R, Vb) + p[:, None]
    np.save(f"{HERE}/assets/{name}_box_kf.npy", KFb.astype(np.float64))
    np.savez(f"{HERE}/assets/{name}_pose.npz", R=R, p=p, t=t, half=half)

    # ---- the parts: resting on the box floor, random non-overlapping places
    Vp, vol = write_ball_mesh(f"{HERE}/assets/{name}_part.mesh", a.radius); mass = vol * a.density
    gap = 0.0006; places = []
    while len(places) < a.parts:
        q = np.array([rng.uniform(-half[0] + a.radius + 0.004, half[0] - a.radius - 0.004),
                      rng.uniform(-half[1] + a.radius + 0.004, half[1] - a.radius - 0.004), -half[2] + a.radius + gap])
        if all(np.linalg.norm(q[:2] - o[:2]) > 2 * a.radius + 0.004 for o in places): places.append(q)
    bodies = []
    for i, q in enumerate(places):
        b = {"name": f"part{i}", "type": "tet", "file": f"{HERE}/assets/{name}_part.mesh", "material": "part", "move_to_origin": False,
             "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": (C + q).tolist(), "initial_velocity": [0, 0, 0],
             "thickness": 0.0, "friction": a.friction, "self_collision": False}
        if a.mode == "fixed":
            kf = np.einsum("fij,nj->fni", R, Vp + q) + p[:, None]
            np.save(f"{HERE}/assets/{name}_part{i}_kf.npy", kf.astype(np.float64))
            b["dirichlet"] = [{"select": list(range(len(Vp))), "motion": {"type": "keyframes", "file": f"{HERE}/assets/{name}_part{i}_kf.npy", "substeps": 1}}]
        bodies.append(b)

    cfg = {
        "_shake": {"mode": a.mode, "parts": a.parts, "radius": a.radius, "part_mass_kg": mass, "box_inner_m": a.box, "centre": a.centre,
                   "rest_s": a.rest, "shake_s": a.shake, "tail_s": a.tail, "freq_hz": a.freq, "amp_m": a.amp, "dir": d.tolist(),
                   "wobble_deg": a.wobble_deg, "n_part_vertices": len(Vp), "n_box_vertices": len(Vb), "seed": a.seed,
                   "pose": f"{HERE}/assets/{name}_pose.npz"},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"{_sw.FEM_OUTPUT}/{name}", "save_bgeo": False,
                       "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.0003, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9,
                    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "off", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-5, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"part": {"model": "SNH", "E": a.E, "nu": 0.3, "density": a.density}},
        "bodies": bodies,
        "colliders": [{"name": "box", "type": "tri", "file": obj, "thickness": 0.0, "friction": a.friction, "translation": C.tolist(),
                       "motion": {"type": "keyframes", "file": f"{HERE}/assets/{name}_box_kf.npy", "substeps": 1}}],
        "planes": [], "spheres": [], "contact_table": {"exclude": [], "friction": []},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True},
    }
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
