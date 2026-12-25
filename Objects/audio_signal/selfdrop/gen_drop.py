#!/usr/bin/env python
"""A ball slipping out of the robot's hand toward the robot itself, for String_World FEM (cs_run).

The robot / listener is at the origin facing +y, head at --head-height; its two arms stand on the near part of a table (top
1.0 x 0.6 m at z = 0.75, centred at y = 0.55). It is working on the table: it holds a ball over the table and draws it back toward
itself. On the way the ball slips out of the hand (the hand does not open and keeps moving for a moment). Carried by the hand's own
speed, the ball clears the near edge of the table and drops to the floor at the robot's feet, below the head camera's picture.
Down there it lands on a sloping obstacle (out of view) and bounces away:
  left / right   along the robot's side of the table
  under          forward, under the table
Hold, carry, release point and release velocity are the same in every run, so the camera's picture is the same; the slope's direction
(--dir, with a random yaw per seed) is what differs, and only the sound tells.
The ball is held as a prescribed region (the solver's hold-then-release boundary condition) and let go while moving. The marker
block is a keyframed collider that stays clear of the ball (it only records where the hand is; renders draw the robot's hand there).

  gen_drop.py --name drop_left_s0 --dir left --seed 0"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os, sys
import numpy as np
from scipy.spatial import Delaunay
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "shakebox"))
from gen_shake import box_mesh, icosphere

TOP, TX, TY, TYC = 0.75, 0.5, 0.3, 0.55                                        # table top height, half sizes, centre y
CAM = {"target": [0.0, 0.56, 0.75], "fov_deg": 44.0, "aspect": 4 / 3}
APRON = 0.12                                                                   # a front panel under the near edge of the table top (m): it hides the floor just under the table from the head camera
P_START, P_REL, V_CARRY, T0, RAMP_T = np.array([0.0, 0.55, 0.90]), np.array([0.0, 0.22, 0.90]), 0.50, 0.50, 0.05


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True); ap.add_argument("--dir", choices=["left", "right", "under"], required=True)
    ap.add_argument("--seed", type=int, default=0); ap.add_argument("--radius", type=float, default=0.025)
    ap.add_argument("--density", type=float, default=1100.0); ap.add_argument("--E", type=float, default=2e6); ap.add_argument("--nu", type=float, default=0.40)
    ap.add_argument("--slope-deg", type=float, default=10.0); ap.add_argument("--yaw-jitter", type=float, default=15.0)
    ap.add_argument("--head-height", type=float, default=1.4); ap.add_argument("--friction", type=float, default=0.3)
    ap.add_argument("--duration", type=float, default=3.8); ap.add_argument("--dt", type=float, default=0.00025)
    a = ap.parse_args(); rng = np.random.default_rng(a.seed + {"left": 0, "right": 1000, "under": 2000}[a.dir])
    os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True); name = a.name; R = a.radius
    push = np.array([0.0, -1.0, 0.0]); carry = float(np.linalg.norm(P_REL - P_START)); t_rel = T0 + RAMP_T / 2 + carry / V_CARRY; f_rel = int(round(t_rel / a.dt))   # push: the hand draws the ball back toward the robot

    # ball: icosphere surface, an inner shell and the centre, Delaunay tets
    Vs, _ = icosphere(2); Vi, _ = icosphere(1); Vb = np.vstack([Vs * R, Vi * R * 0.55, [[0, 0, 0]]]); T = Delaunay(Vb).simplices
    vol = np.abs(np.einsum("ij,ij->i", Vb[T[:, 1]] - Vb[T[:, 0]], np.cross(Vb[T[:, 2]] - Vb[T[:, 0]], Vb[T[:, 3]] - Vb[T[:, 0]]))) / 6
    T = T[vol > 1e-3 * vol.max()]; vol = vol[vol > 1e-3 * vol.max()]
    with open(f"{HERE}/assets/{name}_ball.mesh", "w") as f:
        f.write("MeshVersionFormatted 1\nDimension 3\nVertices\n%d\n" % len(Vb))
        for p in Vb: f.write("%.9g %.9g %.9g 0\n" % tuple(p))
        f.write("Tetrahedra\n%d\n" % len(T))
        for t in T: f.write("%d %d %d %d 0\n" % tuple(t + 1))
        f.write("End\n")
    w = np.zeros(len(Vb)); np.add.at(w, T.ravel(), np.repeat(vol / 4, 4)); np.save(f"{HERE}/assets/{name}_ball_mass.npy", w * a.density)

    def obj(path, parts):
        Vs_, Fs_, k = [], [], 0
        for V, F in parts: Vs_.append(V); Fs_.append(F + k); k += len(V)
        V = np.vstack(Vs_); F = np.vstack(Fs_)
        with open(path, "w") as f:
            for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
            for t in F: f.write("f %d %d %d\n" % tuple(t + 1))
        return V
    slab = box_mesh(np.array([TX, TY, 0.015]), n=6); parts = [(slab[0] + [0, TYC, TOP - 0.015], slab[1])]
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = box_mesh(np.array([0.02, 0.02, (TOP - 0.03) / 2]), n=1); parts.append((leg[0] + [sx * (TX - 0.05), TYC + sy * (TY - 0.05), (TOP - 0.03) / 2], leg[1]))
    apron = box_mesh(np.array([TX, 0.008, APRON / 2]), n=4); parts.append((apron[0] + [0, TYC - TY + 0.008, TOP - 0.03 - APRON / 2 + 0.015], apron[1]))
    obj(f"{HERE}/assets/{name}_table.obj", parts)

    # the ramp: an inclined plane (analytic collider, like the floor) under the landing point, sloping down toward `d`, where the
    # ball is sent. Colliders made of triangles do not return a bounce in this solver (the ball lands dead and rolls), planes do.
    # A wedge-shaped marker 4 mm under the plane shows the ramp in the renders; the ball never touches it.
    j = float(rng.uniform(-a.yaw_jitter, a.yaw_jitter))
    yaw = np.deg2rad({"left": 180.0 + j, "right": 0.0 + j, "under": 90.0 + j}[a.dir])
    d = np.array([np.cos(yaw), np.sin(yaw), 0.0]); lat = np.array([-d[1], d[0], 0.0]); th = np.deg2rad(a.slope_deg); tan = np.tan(th); z_hit = 0.05
    t_fall = np.sqrt(2 * (P_REL[2] - R - z_hit) / 9.81); land = P_REL + push * V_CARRY * t_fall; land[2] = 0.0     # ground track of the ball at the hit
    normal = np.array([np.sin(th) * d[0], np.sin(th) * d[1], np.cos(th)]); point = land + [0, 0, z_hit]
    lo, hi, wid, ng = z_hit / tan, -0.30, 0.25, 6; W = []; idx = {}                # along d: from 0.30 m uphill to the line where the plane meets the floor
    for i, x in enumerate(np.linspace(hi, lo, ng)):
        for j, y in enumerate(np.linspace(-wid, wid, ng)):
            idx[("t", i, j)] = len(W); W.append(land + d * x + lat * y + [0, 0, max(z_hit - x * tan - 0.004, 0.0)])
    for i, x in enumerate(np.linspace(hi, lo, ng)):
        for j, y in enumerate(np.linspace(-wid, wid, ng)): idx[("b", i, j)] = len(W); W.append(land + d * x + lat * y)
    Fw = []
    for i in range(ng - 1):
        for j in range(ng - 1):
            for s_ in ("t", "b"):
                p, q, r_, u_ = idx[(s_, i, j)], idx[(s_, i + 1, j)], idx[(s_, i, j + 1)], idx[(s_, i + 1, j + 1)]; Fw += [[p, q, r_], [q, u_, r_]]
    for k in range(ng - 1):                                                    # the four sides
        for (i0, j0, i1, j1) in ((k, 0, k + 1, 0), (k, ng - 1, k + 1, ng - 1), (0, k, 0, k + 1), (ng - 1, k, ng - 1, k + 1)):
            p, q, r_, u_ = idx[("t", i0, j0)], idx[("t", i1, j1)], idx[("b", i0, j0)], idx[("b", i1, j1)]; Fw += [[p, q, r_], [q, u_, r_]]
    obj(f"{HERE}/assets/{name}_ramp.obj", [(np.array(W), np.array(Fw))])

    # gripper marker: rides 6 mm above the ball until the release, eases on for 5 cm and stays
    n = int(round(a.duration / a.dt)); t = np.arange(n + 1) * a.dt
    gv, gf = box_mesh(np.array([0.035, 0.035, 0.025]), n=2); g0 = P_START + [0, 0, R + 0.006 + 0.025]
    obj(f"{HERE}/assets/{name}_gripper.obj", [(gv + g0, gf)])
    u = np.clip(t - T0, 0, None); s = np.where(u < RAMP_T, 0.5 * V_CARRY * u ** 2 / RAMP_T, V_CARRY * (u - RAMP_T / 2))
    over = np.clip(s - carry, 0, None); s = np.where(s > carry, carry + 0.05 * (1 - np.exp(-over / 0.05)), s)
    np.save(f"{HERE}/assets/{name}_gripper_kf.npy", (gv[None] + g0[None, None] + s[:, None, None] * push[None, None]).astype(np.float64))

    cfg = {
        "_drop": {"dir": a.dir, "seed": a.seed, "ramp_dir": d.tolist(), "ramp_azimuth_world_deg": float(np.rad2deg(yaw) % 360), "ramp_centre": land.tolist(),
                  "slope_deg": a.slope_deg, "ramp_plane": {"point": point.tolist(), "normal": normal.tolist()}, "radius": R, "ball_mass": float(w.sum() * a.density), "n_ball_vertices": len(Vb),
                  "ball_mass_file": f"{HERE}/assets/{name}_ball_mass.npy", "start": P_START.tolist(), "release_point": P_REL.tolist(), "release_s": t_rel,
                  "carry_speed": V_CARRY, "table": {"top": TOP, "x": [-TX, TX], "y": [TYC - TY, TYC + TY], "apron_bottom": TOP - 0.015 - APRON}, "head": [0, 0, a.head_height],
                  "camera": dict(CAM, pos=[0, 0, a.head_height]), "colliders": ["gripper", "table", "ramp"]},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"{_sw.FEM_OUTPUT}/{name}", "save_bgeo": False,
                       "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.0005, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9,
                    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "auto", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-6, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"rubber": {"model": "SNH", "E": a.E, "nu": a.nu, "density": a.density}},
        "bodies": [{"name": "ball", "type": "tet", "file": f"{HERE}/assets/{name}_ball.mesh", "material": "rubber", "move_to_origin": False,
                    "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": P_START.tolist(), "initial_velocity": [0, 0, 0],
                    "thickness": 0.0, "friction": a.friction, "self_collision": False,
                    "dirichlet": [{"select": list(range(len(Vb))), "release_frame": f_rel,
                                   "motion": {"type": "translation", "velocity": (V_CARRY * push).tolist(), "start_frame": int(round(T0 / a.dt)), "end_frame": -1, "ramp_time": RAMP_T}}]}],
        "colliders": [{"name": "gripper", "type": "tri", "file": f"{HERE}/assets/{name}_gripper.obj", "thickness": 0.0, "friction": a.friction,
                       "motion": {"type": "keyframes", "file": f"{HERE}/assets/{name}_gripper_kf.npy", "substeps": 1}},
                      {"name": "table", "type": "tri", "file": f"{HERE}/assets/{name}_table.obj", "thickness": 0.0, "friction": a.friction},
                      {"name": "ramp", "type": "tri", "file": f"{HERE}/assets/{name}_ramp.obj", "thickness": 0.0, "friction": a.friction}],
        "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": a.friction},
                   {"point": point.tolist(), "normal": normal.tolist(), "friction": a.friction}], "spheres": [],
        "contact_table": {"exclude": [], "friction": []}, "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True},
    }
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
