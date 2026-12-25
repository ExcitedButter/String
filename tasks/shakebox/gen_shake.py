#!/usr/bin/env python
"""Shake-box scene for String_World FEM (cs_run): a closed opaque box (keyframed triangle collider) is shaken by a
scripted motion; inside are N small stiff parts (tet bodies).

  loose : the parts are free, they slide, fly and hit the walls
  fixed : the same parts are glued to the box floor (every vertex follows the box: a fixed counterweight of equal mass)

Writes $SW_OUT/shakebox/inputs/<name>.json and its sibling asset folder. Units m, z up. Nothing inside the repo is touched.
  gen_shake.py loose --name shake_loose [--parts 3] [--freq 4] [--amp 0.03] [--seed 0]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


from String_World.harness.fem.meshes import box_mesh, write_ball_mesh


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
    target = _sw.scene_config(HERE, name, generate=True)
    assets = target.parent / name
    half = np.array(a.box) / 2; C = np.array(a.centre)

    # ---- the box and its motion
    Vb, Fb = box_mesh(half)
    obj = f"{assets}/{name}_box.obj"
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
    np.save(f"{assets}/{name}_box_kf.npy", KFb.astype(np.float64))
    np.savez(f"{assets}/{name}_pose.npz", R=R, p=p, t=t, half=half)

    # ---- the parts: resting on the box floor, random non-overlapping places
    Vp, vol = write_ball_mesh(f"{assets}/{name}_part.mesh", a.radius); mass = vol * a.density
    gap = 0.0006; places = []
    while len(places) < a.parts:
        q = np.array([rng.uniform(-half[0] + a.radius + 0.004, half[0] - a.radius - 0.004),
                      rng.uniform(-half[1] + a.radius + 0.004, half[1] - a.radius - 0.004), -half[2] + a.radius + gap])
        if all(np.linalg.norm(q[:2] - o[:2]) > 2 * a.radius + 0.004 for o in places): places.append(q)
    bodies = []
    for i, q in enumerate(places):
        b = {"name": f"part{i}", "type": "tet", "file": f"{assets}/{name}_part.mesh", "material": "part", "move_to_origin": False,
             "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": (C + q).tolist(), "initial_velocity": [0, 0, 0],
             "thickness": 0.0, "friction": a.friction, "self_collision": False}
        if a.mode == "fixed":
            kf = np.einsum("fij,nj->fni", R, Vp + q) + p[:, None]
            np.save(f"{assets}/{name}_part{i}_kf.npy", kf.astype(np.float64))
            b["dirichlet"] = [{"select": list(range(len(Vp))), "motion": {"type": "keyframes", "file": f"{assets}/{name}_part{i}_kf.npy", "substeps": 1}}]
        bodies.append(b)

    cfg = {
        "_shake": {"mode": a.mode, "parts": a.parts, "radius": a.radius, "part_mass_kg": mass, "box_inner_m": a.box, "centre": a.centre,
                   "rest_s": a.rest, "shake_s": a.shake, "tail_s": a.tail, "freq_hz": a.freq, "amp_m": a.amp, "dir": d.tolist(),
                   "wobble_deg": a.wobble_deg, "n_part_vertices": len(Vp), "n_box_vertices": len(Vb), "seed": a.seed,
                   "pose": f"{assets}/{name}_pose.npz"},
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
                       "motion": {"type": "keyframes", "file": f"{assets}/{name}_box_kf.npy", "substeps": 1}}],
        "planes": [], "spheres": [], "contact_table": {"exclude": [], "friction": []},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True},
    }
    target.write_text(json.dumps(cfg, indent=1))
    print(target)


if __name__ == "__main__":
    main()
