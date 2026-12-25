#!/usr/bin/env python
"""Spent cartridge cases for the gunfight scene, for String_World FEM (cs_run): N brass cases (tet bodies, the size and mass of a
9 mm case: 10 mm across, 19 mm long, 4 g) are thrown from the ejection port of a pistol and bounce on the concrete floor.

All cases fly at once, each in its own lane 0.5 m apart along x so that they never meet; shot_sound.py and render_fight.py give every
shot of a clip one of the cases, moved to its shooter and delayed to its shot. Frame of a lane: the shooter stands at the lane's
origin and fires along +x; the port is at (0.25, 0, 1.38) and throws the case to the shooter's right (-y), up and a little back.
The solver runs the case softer than brass and as a solid of the case's mass. Writes configs/casings.json and assets/. Units m, z up.
  gen_casings.py [--n 6] [--seed 0]"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "dice")]
from dice import die_tets, write_mesh
LANE, PORT, R_CASE, L_CASE, M_CASE = 0.5, (0.25, 0.0, 1.38), 0.005, 0.019, 0.004


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--n", type=int, default=6); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--dt", type=float, default=0.0005)
    ap.add_argument("--duration", type=float, default=1.8); ap.add_argument("--E", type=float, default=5e7); ap.add_argument("--friction", type=float, default=0.35)
    a = ap.parse_args(); rng = np.random.default_rng(a.seed); os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True)
    V, T, w = die_tets(2.0, n=2); u, v = V[:, 0].copy(), V[:, 1].copy()         # a rounded cube of half size 1 -> a cylinder along z
    V = np.stack([u * np.sqrt(1 - v ** 2 / 2) * R_CASE, v * np.sqrt(1 - u ** 2 / 2) * R_CASE, V[:, 2] * L_CASE / 2], 1)
    vol = np.abs(np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]]))) / 6; w = np.zeros(len(V)); np.add.at(w, T.ravel(), np.repeat(vol / 4, 4))
    density = M_CASE / w.sum(); write_mesh(f"{HERE}/assets/case.mesh", V, T); np.save(f"{HERE}/assets/case_mass.npy", w * density); np.savez(f"{HERE}/assets/case_rest.npz", V=V, T=T)
    bodies = []; thrown = []
    for i in range(a.n):
        vel = [float(rng.uniform(-0.6, -0.1)), float(rng.uniform(-2.2, -1.4)), float(rng.uniform(0.8, 1.6))]; rotd = [float(rng.uniform(0, 360)) for _ in range(3)]
        p0 = [PORT[0] + i * LANE, PORT[1], PORT[2]]; thrown.append(dict(lane_x=i * LANE, start=p0, velocity=vel, rotation_deg=rotd))
        bodies.append({"name": f"case{i}", "type": "tet", "file": f"{HERE}/assets/case.mesh", "material": "case", "move_to_origin": False, "scale": [1, 1, 1], "rotation": rotd,
                       "translation": p0, "initial_velocity": vel, "thickness": 0.0, "friction": a.friction, "self_collision": False})
    n = int(round(a.duration / a.dt))
    cfg = {"_casings": {"n": a.n, "thrown": thrown, "n_case_vertices": len(V), "case_mass_kg": M_CASE, "radius_m": R_CASE, "length_m": L_CASE, "port": list(PORT), "lane_m": LANE,
                        "case_mass_file": f"{HERE}/assets/case_mass.npy", "case_rest_file": f"{HERE}/assets/case_rest.npz", "seed": a.seed},
           "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": "output/casings", "save_bgeo": False, "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
           "contact": {"enable": True, "d_hat": 0.0003, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1,
                       "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                       "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "off", "self_collision_default": False,
                       "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
           "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
           "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-5, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
           "materials": {"case": {"model": "SNH", "E": a.E, "nu": 0.35, "density": float(density)}}, "bodies": bodies, "colliders": [],
           "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": a.friction}], "spheres": [], "contact_table": {"exclude": [], "friction": []},
           "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False}}
    out = f"{HERE}/configs/casings.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
