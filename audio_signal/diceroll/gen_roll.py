#!/usr/bin/env python
"""Listen to the die (ting tou zi), for String_World FEM (cs_run): a closed tin (keyframed triangle collider) with ONE die in it is shaken
by a scripted motion, held in the humanoid's right hand; then it is held still and given short upward jolts (--jolts), so that the die
hops and lands flat on the face it rests on.

The die's six faces carry caps of six materials (CAPS: number -> material, hard to soft). A cap sounds only when the die lands flat
on that face; edges and corners are the die's plastic body. So the last flat landings tell which face is DOWN, and the number shown
is 7 minus that one. The solver sees a uniform die: the caps change the sound (roll_sound.py), not the motion.

Writes configs/<name>.json and assets/<name>_*.{obj,mesh,npy}. Units m, z up.
  gen_roll.py --name roll_s0 --seed 0"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "shakebox"), os.path.join(os.path.dirname(HERE), "dice")]
# face number -> cap material (roll_sound.MATERIALS), colour for the check view. Opposite faces add to seven.
CAPS = {1: ("steel", (0.75, 0.77, 0.80)), 2: ("wood", (0.62, 0.42, 0.22)), 3: ("plastic", (0.95, 0.95, 0.90)), 4: ("soft_plastic", (0.25, 0.55, 0.85)), 5: ("rubber", (0.12, 0.12, 0.13)), 6: ("foam", (0.95, 0.80, 0.20))}
from gen_shake import box_mesh, rot
from dice import die_tets, write_mesh

ROBOT = [0.0, -0.23, 0.0]; HEAD = [0.0, -0.20, 1.27]; CAM_POS = [-0.018, -0.17, 1.26]      # where the robot stands; nominal ears and head camera (the renderer writes the posed ones to stance.json)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default=None); ap.add_argument("--jolts", type=float, nargs="*", default=[0.55, 1.0], help="times after the shake of the upward jolts (s)")
    ap.add_argument("--jolt-amp", type=float, default=0.006); ap.add_argument("--jolt-time", type=float, default=0.09)
    ap.add_argument("--dice", type=int, default=1); ap.add_argument("--side", type=float, default=0.024, help="edge of a die (m)")
    ap.add_argument("--density", type=float, default=1070.0, help="plastic dice")
    ap.add_argument("--E", type=float, default=5e7, help="Young's modulus of the simulated die (softer than the plastic so the implicit solve stays well conditioned)")
    ap.add_argument("--box", type=float, nargs=3, default=[0.10, 0.07, 0.05], help="inner size x y z (m)")
    ap.add_argument("--centre", type=float, nargs=3, default=[0.0, 0.06, 0.93])
    ap.add_argument("--dt", type=float, default=0.001)
    ap.add_argument("--rest", type=float, default=0.4); ap.add_argument("--shake", type=float, default=2.0); ap.add_argument("--tail", type=float, default=1.5)
    ap.add_argument("--freq", type=float, default=4.0); ap.add_argument("--amp", type=float, default=0.04)
    ap.add_argument("--dir", type=float, nargs=3, default=[1.0, 0.0, 0.8], help="shake direction (world)")
    ap.add_argument("--wobble-deg", type=float, default=8.0, help="pitch oscillation about y during the shake")
    ap.add_argument("--friction", type=float, default=0.3); ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(); a.mode = "loose"
    name = a.name or f"roll_s{a.seed}"; rng = np.random.default_rng(a.seed)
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
    jolts = [a.rest + a.shake + x for x in a.jolts]                             # short upward jolts: up and back down along a raised cosine
    for tj in jolts: u = np.clip((t - tj) / a.jolt_time, 0, 1); p[:, 2] += a.jolt_amp * 0.5 * (1 - np.cos(2 * np.pi * u))
    KFb = np.einsum("fij,nj->fni", R, Vb) + p[:, None]
    np.save(f"{HERE}/assets/{name}_box_kf.npy", KFb.astype(np.float64))
    np.savez(f"{HERE}/assets/{name}_pose.npz", R=R, p=p, t=t, half=half)

    # ---- the dice: resting on the box floor, random non-overlapping places and headings
    Vp, Tp, w = die_tets(a.side, n=2); write_mesh(f"{HERE}/assets/{name}_die.mesh", Vp, Tp); mass = float(w.sum() * a.density); np.savez(f"{HERE}/assets/{name}_die_rest.npz", V=Vp, T=Tp)
    h = a.side / 2; reach = h * 1.42; gap = 0.0006; places = []
    while len(places) < a.dice:
        q = np.array([rng.uniform(-half[0] + reach + 0.004, half[0] - reach - 0.004), rng.uniform(-half[1] + reach + 0.004, half[1] - reach - 0.004), -half[2] + h + gap])
        if all(np.linalg.norm(q[:2] - o[:2]) > 2 * reach + 0.004 for o in places): places.append(q)
    yaws = rng.uniform(0, 90, a.dice); bodies = []; tip = [(0, 0), (90, 0), (180, 0), (270, 0), (0, 90), (0, 270)][int(rng.integers(6))]   # which face starts up
    for i, q in enumerate(places):
        Rz = rot([0, 0, 1], np.deg2rad(yaws[i]))
        b = {"name": f"die{i}", "type": "tet", "file": f"{HERE}/assets/{name}_die.mesh", "material": "die", "move_to_origin": False,
             "scale": [1, 1, 1], "rotation": [tip[0], tip[1], float(yaws[i])], "translation": (C + q).tolist(), "initial_velocity": [0, 0, 0],
             "thickness": 0.0, "friction": a.friction, "self_collision": False}
        if a.mode == "fixed":
            kf = np.einsum("fij,nj->fni", R, Vp @ Rz.T + q) + p[:, None]
            np.save(f"{HERE}/assets/{name}_die{i}_kf.npy", kf.astype(np.float64))
            b["dirichlet"] = [{"select": list(range(len(Vp))), "motion": {"type": "keyframes", "file": f"{HERE}/assets/{name}_die{i}_kf.npy", "substeps": 1}}]
        bodies.append(b)

    cfg = {
        "_shake": {"mode": a.mode, "parts": a.dice, "side": a.side, "radius": 0.6 * a.side, "contact_radius": 0.0015, "part_mass_kg": mass, "box_inner_m": a.box, "centre": a.centre,
                   "jolts_s": jolts, "jolt_amp_m": a.jolt_amp, "jolt_time_s": a.jolt_time, "caps": {str(k): v[0] for k, v in CAPS.items()}, "cap_colours": {str(k): v[1] for k, v in CAPS.items()}, "rest_s": a.rest, "shake_s": a.shake, "tail_s": a.tail, "freq_hz": a.freq, "amp_m": a.amp, "dir": d.tolist(),
                   "wobble_deg": a.wobble_deg, "n_part_vertices": len(Vp), "n_box_vertices": len(Vb), "seed": a.seed, "yaw_deg": yaws.tolist(),
                   "pose": f"{HERE}/assets/{name}_pose.npz", "die_rest_file": f"{HERE}/assets/{name}_die_rest.npz", "robot": ROBOT, "head": HEAD, "camera": {"pos": CAM_POS, "target": a.centre, "fov_deg": 40.0}},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"output/{name}", "save_bgeo": False,
                       "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.0003, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9,
                    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "off", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-5, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"die": {"model": "SNH", "E": a.E, "nu": 0.35, "density": a.density}},
        "bodies": bodies,
        "colliders": [{"name": "box", "type": "tri", "file": obj, "thickness": 0.0, "friction": a.friction, "translation": C.tolist(),
                       "motion": {"type": "keyframes", "file": f"{HERE}/assets/{name}_box_kf.npy", "substeps": 1}}],
        "planes": [], "spheres": [], "contact_table": {"exclude": [], "friction": []},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False},
    }
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
