#!/usr/bin/env python3
"""Generates the C-IPC "precision" card shuffle scene (Li, Kaufman, Jiang 2021, Fig. 8) for
contact_solver: app/config/card_shuffle*.json and the hand-plate keyframes
asset/card_shuffle/plates_{L,R}.npy. Every number is the authors' own
(Codim-IPC Projects/FEMShell/8_precision_card_shuffle.py, argv 1 4 15x7 1 1); see
doc/card-shuffle-reproduction.md §1 for the sources and §2 for the conversions.

  --cards N     cards per packet (27 = the paper; small values for probes)
  --frames F    frames (300 = the paper)
  --soft S      membrane and bending stiffness multiplier (1 = the paper's paper)
  --name NAME   config name (default card_shuffle)
"""
import argparse, json, math, os
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASSET = os.path.join(ROOT, "asset", "card_shuffle")

def load_obj(path):
    vs, fs = [], []
    for line in open(path):
        if line.startswith("v "): vs.append([float(t) for t in line.split()[1:4]])
        elif line.startswith("f "): fs.append([int(t.split("/")[0]) - 1 for t in line.split()[1:]])
    return np.array(vs), fs

def rot_z(deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cards", type=int, default=27)
    ap.add_argument("--frames", type=int, default=300)
    ap.add_argument("--soft", type=float, default=1.0)
    ap.add_argument("--name", default="card_shuffle")
    ap.add_argument("--save-every", type=int, default=1)
    ap.add_argument("--substeps", type=int, default=1, help="time steps per 0.02 s frame (release/plate schedule scaled)")
    ap.add_argument("--spacing", type=float, default=0.22e-3, help="per-card offset along x and y (m); the authors use 0.22e-3")
    ap.add_argument("--packet-x", type=float, default=0.05, help="|x| of card 0 of each packet (m); the authors use 0.05")
    ap.add_argument("--plate-x", type=float, default=0.09, help="|x| of the plates before they squeeze (m); the authors use 0.09")
    ap.add_argument("--plate-end", type=float, default=0.05, help="|x| of the plates at the end of the squeeze (m); the authors use 0.05")
    ap.add_argument("--density", type=float, default=800.0, help="card density kg/m^3 (authors: 800)")
    ap.add_argument("--xi", type=float, default=5e-5, help="per-body contact thickness (m); two cards sum to the pair offset (authors: 1e-4 pair offset)")
    ap.add_argument("--d-hat", type=float, default=2e-4, help="contact activation distance (m)")
    ap.add_argument("--release-order", choices=("inner", "outer"), default="inner", help="inner: bottom (innermost) card first, the authors; outer: outermost card first")
    ap.add_argument("--eps-v", type=float, default=3.162e-5, help="friction velocity threshold (m/s); the authors use 3.16e-5")
    ap.add_argument("--newton-tol", type=float, default=5e-4, help="increment velocity tolerance (m/s) used with --newton-rule cipc")
    ap.add_argument("--inner-max", type=int, default=0, help="inner Newton cap (0 = 8 for paper, 50 for cipc)")
    ap.add_argument("--release-interval", type=int, default=1, help="frames between consecutive card releases (authors: 1); the plates follow the last release")
    ap.add_argument("--newton-rule", choices=("paper", "cipc"), default="paper",
                    help="paper: [Z25] full-step rule (8 inner steps); cipc: increment velocity tolerance 5e-4 m/s, 50 inner steps")
    a = ap.parse_args()

    card_v, _ = load_obj(os.path.join(ASSET, "card15x7.obj"))
    xmin, xmax = card_v[:, 0].min(), card_v[:, 0].max()
    row_lo = [int(i) for i in np.where(np.abs(card_v[:, 0] - xmin) < 1e-6)[0]]   # local x = -0.04445
    row_hi = [int(i) for i in np.where(np.abs(card_v[:, 0] - xmax) < 1e-6)[0]]   # local x = +0.04445
    assert len(row_lo) == 7 and len(row_hi) == 7, (len(row_lo), len(row_hi))

    # ---- material: C-IPC "paper" clothI=4: rho 800, t 0.3 mm, E 3e9, nu 0.3
    E, nu, t, rho = 3e9, 0.3, 3e-4, a.density
    mu_mem = E * t / (2.0 * (1.0 + nu)) * a.soft            # areal shear modulus, N/m
    k_bend = E * t ** 3 / (24.0 * (1.0 - nu ** 2)) * a.soft # discrete-hinge constant, N m
    materials = {"card": {"model": "cloth_stvk", "mu_mem": mu_mem, "nu": nu, "density": rho,
                          "thickness": t, "k_bend": k_bend}}

    # ---- cards: two packets, +45 / -45 deg about z, 0.22 mm offsets, grips on the two short rows
    N = a.cards
    bodies = []
    n = a.substeps
    h = 0.02 / n
    v_grip = 0.005   # 5 mm over frames 0..49 (1 s)
    for side, sgn in (("L", -1.0), ("R", +1.0)):
        for i in range(N):
            tx = sgn * (a.packet_x + a.spacing * i); ty = 0.032 + a.spacing * i
            rot = 45.0 if sgn < 0 else -45.0
            # the authors release right card i at step 50+2i, left card i at 51+2i (bottom card first)
            j = i if a.release_order == "inner" else (N - 1 - i)
            release = (50 + a.release_interval * (2 * j + (0 if sgn > 0 else 1))) * n
            if sgn < 0:   # left: lower-outer row = local x min moves +x; upper-inner = local x max moves -y
                lower, upper = row_lo, row_hi
                v_lower = [+v_grip, 0.0, 0.0]
            else:         # right: lower-outer row = local x max moves -x; upper-inner = local x min moves -y
                lower, upper = row_hi, row_lo
                v_lower = [-v_grip, 0.0, 0.0]
            bodies.append({
                "name": "card_%s%02d" % (side, i), "type": "cloth", "file": "card_shuffle/card15x7.obj",
                "material": "card", "move_to_origin": False, "scale": [1, 1, 1],
                "rotation": [0.0, 0.0, rot], "translation": [tx, ty, 0.0],
                "initial_velocity": [0.0, 0.0, 0.0],
                "thickness": a.xi,          # xi per primitive: two cards sum to C-IPC's 0.1 mm offset by default
                "friction": 0.02,           # card-card 0.02; sqrt(0.02 * 0.5) = 0.1 against floor and plates
                "self_collision": False,
                "dirichlet": [
                    {"select": lower, "motion": {"type": "translation", "velocity": v_lower, "start_frame": 0, "end_frame": 50 * n - 1},
                     "release_frame": release},
                    {"select": upper, "motion": {"type": "translation", "velocity": [0.0, -v_grip, 0.0], "start_frame": 0, "end_frame": 50 * n - 1},
                     "release_frame": release},
                ],
            })

    # ---- hand plates: card4.obj rotated -90 / +90 about z at x = -0.09 / +0.09, keyframed inward
    #      0.8 mm per step over frames 151-200 and back out over 201-251, held otherwise
    plate_v, _ = load_obj(os.path.join(ASSET, "card4.obj"))
    colliders = []
    t_last = 50 + a.release_interval * (2 * N - 1)          # frame of the last (left) release; 103 for the authors
    t_in, t_mid, t_out = t_last + 48, t_last + 98, t_last + 149   # 151 / 201 / 252 for the authors
    if a.frames <= 0: a.frames = t_out + 48
    F = a.frames * n
    for side, sgn, rot in (("L", -1.0, -90.0), ("R", +1.0, +90.0)):
        px = a.plate_x
        travel = px - a.plate_end               # the plates end at |x| = plate_end (authors: 0.05)
        placed = (rot_z(rot) @ plate_v.T).T + np.array([sgn * px, 0.0, 0.0])
        kf = np.zeros((F + 1, 4, 3))
        for k in range(F + 1):
            if k <= t_in * n: x = sgn * px
            elif k <= t_mid * n: x = sgn * (px - travel / (50 * n) * (k - t_in * n))
            elif k <= t_out * n: x = sgn * (a.plate_end + travel / (50 * n) * (k - t_mid * n))
            else: x = sgn * (a.plate_end + travel * 51 / 50)
            kf[k] = placed + np.array([x - sgn * px, 0.0, 0.0])
        fname = "plates_%s_%s.npy" % (side, a.name)   # one keyframe file per config: lengths differ
        np.save(os.path.join(ASSET, fname), kf)
        colliders.append({"name": "plate_%s" % side, "type": "tri", "file": "card_shuffle/card4.obj",
                          "thickness": 5e-5, "friction": 0.5, "scale": [1, 1, 1],
                          "rotation": [0.0, 0.0, rot], "translation": [sgn * px, 0.0, 0.0],
                          "motion": {"type": "keyframes", "file": "card_shuffle/%s" % fname, "substeps": 1}})

    cfg = {
        "simulation": {"dt": h, "frames": F, "gravity": [0.0, -9.81, 0.0],
                       "output_dir": "output/%s" % a.name, "save_bgeo": True, "save_every": a.save_every * n},
        "materials": materials,
        "bodies": bodies,
        "colliders": colliders,
        "planes": [{"point": [0.0, 0.0, 0.0], "normal": [0.0, 1.0, 0.0], "friction": 0.5}],
        "contact": {"enable": True, "d_hat": a.d_hat, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500,
                    "decay_factor": 0.9, "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1,
                    "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "off", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": a.eps_v, "normal_force": "paper"},
                    "drop_parallel_edge_pairs": False},
        "newton": {"inner_max_iters": a.inner_max if a.inner_max > 0 else (50 if a.newton_rule == "cipc" else 8), "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12, "batched": True},
                   "early_accept_velocity_tol": 0.0,
                   "increment_velocity_tol": a.newton_tol if a.newton_rule == "cipc" else 0.0},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4,
                          "max_iters": 10000 if a.soft >= 0.5 else 2000, "check_interval": 8, "graph": True,
                          "fused": True, "fused_max_rows": 65536},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False},
    }
    out = os.path.join(ROOT, "app", "config", a.name + ".json")
    json.dump(cfg, open(out, "w"), indent=2)
    nv = 105 * 2 * N + 8
    print("wrote %s: %d cards, %d frames, mu_mem %.4g N/m, k_bend %.4g N m, %d card+plate vertices; plates keyframes %s" %
          (out, 2 * N, F, mu_mem, k_bend, nv, kf.shape))
    # placed bbox of the first left card as a sanity print (expected min corner (-0.0814, 0.00057))
    R = rot_z(45.0); pl = (R @ card_v.T).T + np.array([-0.05, 0.032, 0.0])
    print("card L00 placed bbox min (%.4f, %.5f, %.4f) max (%.4f, %.4f, %.4f)" % (pl[:, 0].min(), pl[:, 1].min(), pl[:, 2].min(), pl[:, 0].max(), pl[:, 1].max(), pl[:, 2].max()))

if __name__ == "__main__":
    main()
