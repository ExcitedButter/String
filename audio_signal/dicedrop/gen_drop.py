#!/usr/bin/env python
"""A die slipping out of the humanoid's hand toward the robot itself, for String_World FEM (cs_run).

The robot (a Unitree G1 with Sharpa hands, drawn by the renderer) stands at ROBOT facing +y in front of a table (top 1.0 x 0.6 m at
z = 0.75, near edge at y = 0.15). Its right hand holds a 6 cm die over the table, wrapped in the fingers, and draws it back toward
the body. On the way the grip loosens and the die slips out: carried by the hand's own speed it clears the near edge of the table
and drops to the floor between the table and the robot's feet, below the head camera's picture. Down there it lands on a sloping
board (never in view) and tumbles away:
  left / right   along the robot's side of the table
  under          forward, under the table
Hold, carry, release point and release velocity are the same in every run, so the head camera's picture is the same; the board's
direction (--dir, with a random yaw per seed) is what differs, and only the sound tells.
The die is held as a prescribed region (the solver's hold-then-release boundary condition) and let go while moving.

  gen_drop.py --name drop_left_s0 --dir left --seed 0"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "shakebox"), os.path.join(os.path.dirname(HERE), "dice")]
from gen_shake import box_mesh
from dice import die_tets, write_mesh, write_obj

ROBOT = [0.0, -0.23, 0.0]; HEAD = [0.0, -0.11, 1.22]; CAM_POS = [-0.018, -0.07, 1.23]      # where the robot stands; nominal ears and head camera (the renderer writes the posed ones to stance.json)
TOP, TX, TY, TYC = 0.75, 0.5, 0.3, 0.45                                         # table top height, half sizes, centre y
CAM = {"pos": CAM_POS, "target": [0.0, 0.38, 0.75], "fov_deg": 44.0, "aspect": 4 / 3}
APRON = 0.12                                                                    # a front panel under the near edge of the table top (m): it hides the floor under the table from the head camera
P_START, P_REL, V_CARRY, T0, RAMP_T = np.array([0.0, 0.30, 0.90]), np.array([0.0, 0.11, 0.90]), 0.25, 0.30, 0.05


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True); ap.add_argument("--dir", choices=["left", "right", "under"], required=True)
    ap.add_argument("--seed", type=int, default=0); ap.add_argument("--side", type=float, default=0.06)
    ap.add_argument("--density", type=float, default=1070.0); ap.add_argument("--E", type=float, default=3e6); ap.add_argument("--nu", type=float, default=0.40)
    ap.add_argument("--slope-deg", type=float, default=10.0); ap.add_argument("--yaw-jitter", type=float, default=10.0)
    ap.add_argument("--friction", type=float, default=0.3); ap.add_argument("--duration", type=float, default=3.2); ap.add_argument("--dt", type=float, default=0.0005)
    a = ap.parse_args(); rng = np.random.default_rng(a.seed + {"left": 0, "right": 1000, "under": 2000}[a.dir])
    os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True); name = a.name; h = a.side / 2
    push = np.array([0.0, -1.0, 0.0]); carry = float(np.linalg.norm(P_REL - P_START)); t_rel = T0 + RAMP_T / 2 + carry / V_CARRY; f_rel = int(round(t_rel / a.dt))   # push: the hand draws the die back toward the robot

    Vb, T, w = die_tets(a.side); write_mesh(f"{HERE}/assets/die.mesh", Vb, T); np.save(f"{HERE}/assets/die_mass.npy", w * a.density); np.savez(f"{HERE}/assets/die_rest.npz", V=Vb, T=T)

    slab = box_mesh(np.array([TX, TY, 0.015]), n=6); parts = [(slab[0] + [0, TYC, TOP - 0.015], slab[1])]
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = box_mesh(np.array([0.02, 0.02, (TOP - 0.03) / 2]), n=1); parts.append((leg[0] + [sx * (TX - 0.05), TYC + sy * (TY - 0.05), (TOP - 0.03) / 2], leg[1]))
    apron = box_mesh(np.array([TX, 0.008, APRON / 2]), n=4); parts.append((apron[0] + [0, TYC - TY + 0.008, TOP - 0.03 - APRON / 2 + 0.015], apron[1]))
    write_obj(f"{HERE}/assets/table.obj", parts)

    # the board: an inclined plane (analytic collider, like the floor) under the landing point, sloping down toward `d`, where the
    # die is sent. Colliders made of triangles return almost no bounce in this solver, planes do.
    # A wedge-shaped marker 4 mm under the plane shows the board in the renders; the die never touches it.
    j = float(rng.uniform(-a.yaw_jitter, a.yaw_jitter))
    yaw = np.deg2rad({"left": 180.0 + j, "right": 0.0 + j, "under": 90.0 + j}[a.dir])
    d = np.array([np.cos(yaw), np.sin(yaw), 0.0]); lat = np.array([-d[1], d[0], 0.0]); th = np.deg2rad(a.slope_deg); tan = np.tan(th); z_hit = 0.05
    t_fall = np.sqrt(2 * (P_REL[2] - h - z_hit) / 9.81); land = P_REL + push * V_CARRY * t_fall; land[2] = 0.0     # ground track of the die at the hit
    normal = np.array([np.sin(th) * d[0], np.sin(th) * d[1], np.cos(th)]); point = land + [0, 0, z_hit]
    lo, hi, wid, ng = z_hit / tan, -0.22, 0.22, 6; W = []; idx = {}                # along d: from 0.22 m uphill to the line where the plane meets the floor
    for i, x in enumerate(np.linspace(hi, lo, ng)):
        for jj, y in enumerate(np.linspace(-wid, wid, ng)): idx[("t", i, jj)] = len(W); W.append(land + d * x + lat * y + [0, 0, max(z_hit - x * tan - 0.004, 0.0)])
    for i, x in enumerate(np.linspace(hi, lo, ng)):
        for jj, y in enumerate(np.linspace(-wid, wid, ng)): idx[("b", i, jj)] = len(W); W.append(land + d * x + lat * y)
    Fw = []
    for i in range(ng - 1):
        for jj in range(ng - 1):
            for s_ in ("t", "b"):
                p, q, r_, u_ = idx[(s_, i, jj)], idx[(s_, i + 1, jj)], idx[(s_, i, jj + 1)], idx[(s_, i + 1, jj + 1)]; Fw += [[p, q, r_], [q, u_, r_]]
    for k in range(ng - 1):                                                    # the four sides
        for (i0, j0, i1, j1) in ((k, 0, k + 1, 0), (k, ng - 1, k + 1, ng - 1), (0, k, 0, k + 1), (ng - 1, k, ng - 1, k + 1)):
            p, q, r_, u_ = idx[("t", i0, j0)], idx[("t", i1, j1)], idx[("b", i0, j0)], idx[("b", i1, j1)]; Fw += [[p, q, r_], [q, u_, r_]]
    write_obj(f"{HERE}/assets/{name}_ramp.obj", [(np.array(W), np.array(Fw))])

    # the hand's path (for the renders): with the die until the release, then it eases on for 5 cm and stops
    n = int(round(a.duration / a.dt)); t = np.arange(n + 1) * a.dt
    u = np.clip(t - T0, 0, None); s = np.where(u < RAMP_T, 0.5 * V_CARRY * u ** 2 / RAMP_T, V_CARRY * (u - RAMP_T / 2))
    over = np.clip(s - carry, 0, None); s = np.where(s > carry, carry + 0.05 * (1 - np.exp(-over / 0.05)), s); np.save(f"{HERE}/assets/hand_s.npy", s)

    cfg = {
        "_drop": {"dir": a.dir, "seed": a.seed, "ramp_dir": d.tolist(), "ramp_azimuth_world_deg": float(np.rad2deg(yaw) % 360), "ramp_centre": land.tolist(),
                  "slope_deg": a.slope_deg, "ramp_plane": {"point": point.tolist(), "normal": normal.tolist()}, "side": a.side, "die_mass": float(w.sum() * a.density), "n_die_vertices": len(Vb),
                  "die_mass_file": f"{HERE}/assets/die_mass.npy", "die_rest_file": f"{HERE}/assets/die_rest.npz", "hand_path_file": f"{HERE}/assets/hand_s.npy", "push": push.tolist(),
                  "start": P_START.tolist(), "release_point": P_REL.tolist(), "release_s": t_rel, "carry_speed": V_CARRY,
                  "table": {"top": TOP, "x": [-TX, TX], "y": [TYC - TY, TYC + TY], "apron_bottom": TOP - 0.015 - APRON}, "robot": ROBOT, "head": HEAD, "camera": CAM, "colliders": ["table", "ramp"]},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"output/{name}", "save_bgeo": False,
                       "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.0005, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9,
                    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "auto", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-6, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"die": {"model": "SNH", "E": a.E, "nu": a.nu, "density": a.density}},
        "bodies": [{"name": "die", "type": "tet", "file": f"{HERE}/assets/die.mesh", "material": "die", "move_to_origin": False,
                    "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": P_START.tolist(), "initial_velocity": [0, 0, 0],
                    "thickness": 0.0, "friction": a.friction, "self_collision": False,
                    "dirichlet": [{"select": list(range(len(Vb))), "release_frame": f_rel,
                                   "motion": {"type": "translation", "velocity": (V_CARRY * push).tolist(), "start_frame": int(round(T0 / a.dt)), "end_frame": -1, "ramp_time": RAMP_T}}]}],
        "colliders": [{"name": "table", "type": "tri", "file": f"{HERE}/assets/table.obj", "thickness": 0.0, "friction": a.friction},
                      {"name": "ramp", "type": "tri", "file": f"{HERE}/assets/{name}_ramp.obj", "thickness": 0.0, "friction": a.friction}],
        "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": a.friction},
                   {"point": point.tolist(), "normal": normal.tolist(), "friction": a.friction}], "spheres": [],
        "contact_table": {"exclude": [], "friction": []}, "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False},
    }
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
