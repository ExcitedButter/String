#!/usr/bin/env python
"""A cluttered table where several accidents happen while the camera is on the task, for String_World FEM (cs_run).

The robot (a Unitree G1 with Sharpa hands, drawn by the renderer) stands at ROBOT facing +y in front of a table (top 1.0 x 0.6 m at
z = 0.75, near edge at y = 0.15) that carries a tray (the task) and coloured boxes all over it. Its right hand holds a die over the
tray and lowers it slowly: that is what the head camera watches. Three more identical dice sit on top of three tall boxes (left,
right, far). One after the other, at --times, each of them slides off its box and drops onto the table top beside it.
  --order left,far,right   which die goes first, second, last (the question: where did the LATEST accident happen?)
The dice do not interact, so every order ends in the same picture: three fallen dice. The head camera (render_clutter.py) shows
the whole table before, only the tray while the accidents happen (they are outside that narrow view), and the whole table after.
Each die is held as a prescribed region (the solver's hold-then-release boundary condition), slid over the box edge and let go.
The die in the hand is prescribed all the time.

  gen_clutter.py --name acc_LFR --order left,far,right"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "shakebox"), os.path.join(os.path.dirname(HERE), "dice")]
from gen_shake import box_mesh
from dice import die_tets, write_mesh, write_obj

ROBOT = [0.0, -0.10, 0.0]; HEAD = [0.0, -0.06, 1.26]; CAM_POS = [-0.018, -0.01, 1.25]      # where the robot stands; nominal ears and head camera (the renderer writes the posed ones to stance.json)
TOP, TX, TY, TYC = 0.75, 0.5, 0.4, 0.55
TRAY = np.array([0.0, 0.35])
CAMS = {"narrow": {"pos": CAM_POS, "target": [0.0, 0.35, TOP + 0.04], "fov_deg": 20.0, "aspect": 4 / 3},
        "wide": {"pos": CAM_POS, "target": [0.0, 0.45, TOP], "fov_deg": 62.0, "aspect": 4 / 3}}
T_BEFORE, T_AFTER = 0.6, 3.3                                                   # wide view until T_BEFORE and from T_AFTER on, narrow in between
# perch boxes (centre x, y, half size, height) and the direction each die slides off (toward free table top)
PERCH = {"left": dict(c=[-0.40, 0.32], half=0.05, h=0.20, slide=[0.0, 1.0], col=(0.20, 0.55, 0.35)),
         "right": dict(c=[0.40, 0.52], half=0.05, h=0.20, slide=[0.0, -1.0], col=(0.55, 0.30, 0.65)),
         "far": dict(c=[0.02, 0.70], half=0.05, h=0.20, slide=[1.0, 0.0], col=(0.20, 0.45, 0.75))}
# other clutter: (x, y, half x, half y, height, colour)
CLUTTER = [(-0.22, 0.26, 0.03, 0.03, 0.07, (0.85, 0.75, 0.25)), (0.21, 0.23, 0.035, 0.025, 0.05, (0.30, 0.65, 0.70)), (-0.17, 0.52, 0.03, 0.04, 0.10, (0.80, 0.35, 0.30)),
           (0.24, 0.70, 0.04, 0.03, 0.12, (0.90, 0.55, 0.20)), (-0.30, 0.68, 0.045, 0.045, 0.15, (0.45, 0.45, 0.50)), (0.43, 0.26, 0.03, 0.03, 0.09, (0.70, 0.70, 0.72)),
           (-0.43, 0.58, 0.025, 0.05, 0.06, (0.35, 0.60, 0.85)), (0.15, 0.53, 0.025, 0.025, 0.04, (0.60, 0.80, 0.35)), (-0.05, 0.60, 0.03, 0.02, 0.08, (0.85, 0.45, 0.65))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True); ap.add_argument("--order", default="left,far,right"); ap.add_argument("--times", type=float, nargs=3, default=[1.2, 1.9, 2.6])
    ap.add_argument("--side", type=float, default=0.04); ap.add_argument("--density", type=float, default=1070.0); ap.add_argument("--E", type=float, default=5e7)
    ap.add_argument("--friction", type=float, default=0.3); ap.add_argument("--duration", type=float, default=4.0); ap.add_argument("--dt", type=float, default=0.0005)
    a = ap.parse_args(); order = a.order.split(","); assert sorted(order) == ["far", "left", "right"]
    os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True); name = a.name; h = a.side / 2
    n = int(round(a.duration / a.dt)); t = np.arange(n + 1) * a.dt

    Vb, T, w = die_tets(a.side, n=3); write_mesh(f"{HERE}/assets/die.mesh", Vb, T); np.save(f"{HERE}/assets/die_mass.npy", w * a.density); np.savez(f"{HERE}/assets/die_rest.npz", V=Vb, T=T)

    def box(cx, cy, hx, hy, height, z0=TOP, n_=2):
        V, F = box_mesh(np.array([hx, hy, height / 2]), n=n_); return V + [cx, cy, z0 + height / 2], F
    colliders = []; colours = {}
    def add(nm, parts, col, motion=None):
        path = f"{HERE}/assets/{nm}.obj"; write_obj(path, parts); c = {"name": nm, "type": "tri", "file": path, "thickness": 0.0, "friction": a.friction}
        if motion: c["motion"] = motion
        colliders.append(c); colours[nm] = col
    slab = box_mesh(np.array([TX, TY, 0.015]), n=8); parts = [(slab[0] + [0, TYC, TOP - 0.015], slab[1])]
    for sx in (-1, 1):
        for sy in (-1, 1):
            leg = box_mesh(np.array([0.02, 0.02, (TOP - 0.03) / 2]), n=1); parts.append((leg[0] + [sx * (TX - 0.05), TYC + sy * (TY - 0.05), (TOP - 0.03) / 2], leg[1]))
    add("table", parts, (0.62, 0.44, 0.27))
    tp = [box(TRAY[0], TRAY[1], 0.10, 0.07, 0.006, n_=1)]
    for sx, sy, hx, hy in ((-1, 0, 0.004, 0.07), (1, 0, 0.004, 0.07), (0, -1, 0.10, 0.004), (0, 1, 0.10, 0.004)): tp.append(box(TRAY[0] + sx * 0.10, TRAY[1] + sy * 0.07, hx, hy, 0.02, n_=1))
    add("tray", tp, (0.25, 0.27, 0.32))
    for k, P in PERCH.items(): add(f"perch_{k}", [box(P["c"][0], P["c"][1], P["half"], P["half"], P["h"], n_=3)], P["col"])
    for i, (x, y, hx, hy, hh, col) in enumerate(CLUTTER): add(f"clutter{i}", [box(x, y, hx, hy, hh)], col)

    # the dice on the boxes: resting 3 mm above their box, slid 0.11 m at 0.25 m/s over the edge, released
    v_s, travel, ramp = 0.25, 0.11, 0.05; bodies = []; events = {}
    for k in ("left", "right", "far"):                                         # fixed body order, whatever the time order
        P = PERCH[k]; t_rel = a.times[order.index(k)]; t_start = t_rel - ramp / 2 - travel / v_s; s = np.array([P["slide"][0], P["slide"][1], 0.0])
        p0 = np.array([P["c"][0], P["c"][1], TOP + P["h"] + h + 0.003]) - s * 0.01
        events[k] = dict(release_s=t_rel, slide_start_s=t_start, start=p0.tolist(), release_point=(p0 + s * travel).tolist(), perch=P["c"])
        bodies.append({"name": f"die_{k}", "type": "tet", "file": f"{HERE}/assets/die.mesh", "material": "die", "move_to_origin": False,
                       "scale": [1, 1, 1], "rotation": [0, 0, {"left": 20.0, "right": 55.0, "far": 35.0}[k]], "translation": p0.tolist(), "initial_velocity": [0, 0, 0],
                       "thickness": 0.0, "friction": a.friction, "self_collision": False,
                       "dirichlet": [{"select": list(range(len(Vb))), "release_frame": int(round(t_rel / a.dt)),
                                      "motion": {"type": "translation", "velocity": (v_s * s).tolist(), "start_frame": int(round(t_start / a.dt)), "end_frame": -1, "ramp_time": ramp}}]})
    # the die in the hand: over the tray, lowered and raised slowly (the task the camera is watching)
    g0 = np.array([TRAY[0], TRAY[1], TOP + 0.15]); dip = 0.06 * (0.5 - 0.5 * np.cos(2 * np.pi * t / 2.0))
    np.save(f"{HERE}/assets/die_hand_kf.npy", (Vb[None] + g0[None, None] - np.stack([0 * dip, 0 * dip, dip], 1)[:, None]).astype(np.float64))
    bodies.append({"name": "die_hand", "type": "tet", "file": f"{HERE}/assets/die.mesh", "material": "die", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                   "translation": g0.tolist(), "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": a.friction, "self_collision": False,
                   "dirichlet": [{"select": list(range(len(Vb))), "motion": {"type": "keyframes", "file": f"{HERE}/assets/die_hand_kf.npy", "substeps": 1}}]})
    assert min(e["slide_start_s"] for e in events.values()) > T_BEFORE + 0.05 and max(a.times) + 0.6 < T_AFTER, "accidents must fall inside the narrow-view interval"
    cfg = {
        "_scene": {"order": order, "times": a.times, "events": events, "bodies": ["die_left", "die_right", "die_far"], "held": "die_hand", "n_die_vertices": len(Vb),
                   "die_mass_file": f"{HERE}/assets/die_mass.npy", "die_rest_file": f"{HERE}/assets/die_rest.npz", "die_side": a.side, "colours": colours, "cameras": CAMS, "t_before": T_BEFORE, "t_after": T_AFTER,
                   "robot": ROBOT, "head": HEAD, "table": {"top": TOP, "x": [-TX, TX], "y": [TYC - TY, TYC + TY]}},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"output/{name}", "save_bgeo": False, "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.0003, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
                    "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "off", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-5, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"die": {"model": "SNH", "E": a.E, "nu": 0.35, "density": a.density}},
        "bodies": bodies, "colliders": colliders,
        "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": a.friction}], "spheres": [], "contact_table": {"exclude": [], "friction": []},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False},
    }
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
