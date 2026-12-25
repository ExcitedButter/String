#!/usr/bin/env python
"""Footsteps on the floor above, for String_World FEM (cs_run): somebody runs across the upper storey while the robot holds its
position on the ground floor (the situation of a tactical shooter: you are downstairs and hear steps overhead).

What is simulated is each footfall. A boot (a rubber sole block carrying the effective mass of foot and shank at heel strike) comes
down toe-up at heel-strike speed, is let go 2 mm above the floor (the solver's hold-then-release boundary condition), lands on its
heel, slaps down on its forefoot and stays. One boot body per footfall, left and right alternating along a straight line (+x of the
walk frame, the floor at z = 0). The body's weight shifting onto the foot afterwards is slow and makes no sound; it is not simulated.

The walk is simulated once per seed (cadence, step length and the scatter of each step differ); step_sound.py then places it on the
upper floor along one of several paths, the way basketball/dribble_sound.py turned one dribble to several bearings: a walk along
another line is the same physics.

  gen_walk.py --name walk_s0 --seed 0 [--steps 8]"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "shakebox"), os.path.join(os.path.dirname(HERE), "dice")]
from dice import write_mesh

SOLE = np.array([0.26, 0.10, 0.03])                                            # length (x, heel at -x), width, thickness (m)
CADENCE, STEP = [2.5, 2.8, 2.2], [0.66, 0.62, 0.70]                            # per seed: footfalls per second, step length (m)


def sole_tets(nx=6, ny=3, nz=2):
    g = [np.linspace(-s / 2, s / 2, n + 1) for s, n in zip(SOLE, (nx, ny, nz))]; V = np.array([[x, y, z] for x in g[0] for y in g[1] for z in g[2]])
    idx = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k; T = []
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                c = [idx(i + a, j + b, k + d) for a in (0, 1) for b in (0, 1) for d in (0, 1)]
                for p in ((1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)): T.append([c[0], c[p[0]], c[p[0] + p[1]], c[7]])
    T = np.array(T); vol = np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]])) / 6; T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    w = np.zeros(len(V)); np.add.at(w, T.ravel(), np.repeat(np.abs(vol) / 4, 4)); return V, T, w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--steps", type=int, default=8)
    ap.add_argument("--mass", type=float, default=3.0, help="effective mass of foot and shank at heel strike (kg)")
    ap.add_argument("--E", type=float, default=1e6); ap.add_argument("--nu", type=float, default=0.42)
    ap.add_argument("--v-down", type=float, default=0.7, help="heel-strike speed (m/s)"); ap.add_argument("--v-fwd", type=float, default=0.35)
    ap.add_argument("--pitch-deg", type=float, default=12.0, help="toe-up angle at heel strike"); ap.add_argument("--stance", type=float, default=0.09, help="half the lateral distance between the feet (m)")
    ap.add_argument("--first", type=float, default=0.5, help="time of the first footfall (s)"); ap.add_argument("--swing", type=float, default=0.22, help="the simulated last part of each swing (s)")
    ap.add_argument("--friction", type=float, default=0.8); ap.add_argument("--tail", type=float, default=0.7); ap.add_argument("--dt", type=float, default=0.001)
    a = ap.parse_args(); rng = np.random.default_rng(a.seed); cad = CADENCE[a.seed % 3]; L = STEP[a.seed % 3]
    os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True); name = a.name
    V, T, w = sole_tets(); rho = a.mass / w.sum(); write_mesh(f"{HERE}/assets/boot.mesh", V, T); np.save(f"{HERE}/assets/boot_mass.npy", w * rho); np.savez(f"{HERE}/assets/boot_rest.npz", V=V, T=T)
    th = np.deg2rad(a.pitch_deg); Ry = np.array([[np.cos(th), 0, -np.sin(th)], [0, 1, 0], [np.sin(th), 0, np.cos(th)]])       # toe (+x) up
    low = float((V @ Ry.T)[:, 2].min()); vel = np.array([a.v_fwd, 0.0, -a.v_down]); steps = []; bodies = []
    t_k = a.first + np.arange(a.steps) / cad + rng.uniform(-0.02, 0.02, a.steps); t_k[0] = a.first
    for k in range(a.steps):
        side = -1 if k % 2 == 0 else 1                                          # the right foot (y < 0 when walking along +x) first
        land = np.array([0.30 + k * L + rng.uniform(-0.02, 0.02), side * a.stance + rng.uniform(-0.015, 0.015), 0.0]); t_rel = float(t_k[k]); f_rel = int(round(t_rel / a.dt)); f0 = int(round((t_rel - a.swing) / a.dt))
        p_rel = land + [0, 0, 0.002 - low]; p0 = p_rel - vel * (f_rel - f0) * a.dt                                     # centre at the release and at the start of the simulated swing
        steps.append(dict(k=k, foot="right" if side < 0 else "left", release_s=t_rel, swing_start_s=f0 * a.dt, land=land.tolist(), start=p0.tolist(), release_point=p_rel.tolist()))
        bodies.append({"name": f"boot{k}", "type": "tet", "file": f"{HERE}/assets/boot.mesh", "material": "sole", "move_to_origin": False, "scale": [1, 1, 1],
                       "rotation": [0, -a.pitch_deg, 0], "translation": p0.tolist(), "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": a.friction, "self_collision": False,
                       "dirichlet": [{"select": list(range(len(V))), "release_frame": f_rel, "motion": {"type": "translation", "velocity": vel.tolist(), "start_frame": f0, "end_frame": -1, "ramp_time": 0.0}}]})
    dur = float(t_k[-1] + a.tail); n = int(round(dur / a.dt))
    cfg = {
        "_walk": {"seed": a.seed, "cadence_hz": cad, "step_m": L, "speed_mps": cad * L, "steps": steps, "n_boot_vertices": len(V), "boot_mass": a.mass, "boot_mass_file": f"{HERE}/assets/boot_mass.npy",
                  "boot_rest_file": f"{HERE}/assets/boot_rest.npz", "sole": SOLE.tolist(), "pitch_deg": a.pitch_deg, "v_down": a.v_down, "v_fwd": a.v_fwd},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"output/{name}", "save_bgeo": False, "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.0005, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
                    "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-6, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"sole": {"model": "SNH", "E": a.E, "nu": a.nu, "density": rho}},
        "bodies": bodies, "colliders": [], "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": a.friction}], "spheres": [],
        "contact_table": {"exclude": [], "friction": []}, "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False},
    }
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
