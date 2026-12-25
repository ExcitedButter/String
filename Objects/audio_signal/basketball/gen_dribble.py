#!/usr/bin/env python
"""Basketball dribble behind a listener, for String_World FEM (cs_run).

The listener stands at the origin facing +y, ears at --ear-height. The ball is dribbled on the spot at --azimuth (degrees,
clockwise from straight ahead seen from above: 90 = right, 180 = directly behind, 270 = left) and --distance (m).
  ball   elastic tet sphere (size 7: radius 0.12 m, 0.62 kg), on the floor plane z = 0
  hand   a keyframed pad (collider) that waits above the ball's apex, strokes down to --v-hand and retracts, once per bounce
  head   a static marker (collider, far from the ball), only so that renders show where the listener is and faces

  gen_dribble.py --name NAME [--azimuth 180 --distance 3] [--schedule strokes.json]      (shoot.py builds the schedule)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os
import numpy as np
from scipy.spatial import Delaunay

HERE = os.path.dirname(os.path.abspath(__file__))
import sys; sys.path.insert(0, os.path.join(os.path.dirname(HERE), "shakebox"))
from gen_shake import icosphere, box_mesh


def ball_mesh(path, R):
    Vs, _ = icosphere(2); Vi, _ = icosphere(1)
    V = np.vstack([Vs * R, Vi * R * 0.55, [[0, 0, 0]]])
    T = Delaunay(V).simplices
    vol = np.abs(np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]]))) / 6
    T = T[vol > 1e-3 * vol.max()]; vol = vol[vol > 1e-3 * vol.max()]
    with open(path, "w") as f:
        f.write("MeshVersionFormatted 1\nDimension 3\nVertices\n%d\n" % len(V))
        for v in V: f.write("%.9g %.9g %.9g 0\n" % tuple(v))
        f.write("Tetrahedra\n%d\n" % len(T))
        for t in T: f.write("%d %d %d %d 0\n" % tuple(t + 1))
        f.write("End\n")
    w = np.zeros(len(V)); np.add.at(w, T.ravel(), np.repeat(vol / 4, 4))      # lumped vertex volumes
    return V, w


def write_obj(path, V, F):
    with open(path, "w") as f:
        for v in V: f.write("v %.9g %.9g %.9g\n" % tuple(v))
        for t in F: f.write("f %d %d %d\n" % tuple(t + 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True); ap.add_argument("--schedule", default=None, help="JSON list of [start, dx, dy, wait height] per stroke")
    ap.add_argument("--azimuth", type=float, default=180.0); ap.add_argument("--distance", type=float, default=3.0)
    ap.add_argument("--ear-height", type=float, default=1.6)
    ap.add_argument("--radius", type=float, default=0.12); ap.add_argument("--mass", type=float, default=0.62)
    ap.add_argument("--E", type=float, default=4e5); ap.add_argument("--nu", type=float, default=0.40)
    ap.add_argument("--z-hi", type=float, default=1.03, help="pad height while it waits (m)")
    ap.add_argument("--z-lo", type=float, default=0.78, help="pad height where the stroke reaches --v-hand and lets go (m)")
    ap.add_argument("--v-hand", type=float, default=3.8)
    ap.add_argument("--friction", type=float, default=0.6); ap.add_argument("--pad", type=float, default=0.07, help="half width of the hand pad (m)")
    ap.add_argument("--duration", type=float, default=None, help="default: 0.8 s past the last release"); ap.add_argument("--dt", type=float, default=0.0005)
    a = ap.parse_args()
    os.makedirs(f"{HERE}/assets", exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True)
    name = a.name; R = a.radius
    az = np.deg2rad(a.azimuth); spot = a.distance * np.array([np.sin(az), np.cos(az), 0.0])

    Vb, w = ball_mesh(f"{HERE}/assets/{name}_ball.mesh", R); rho = a.mass / w.sum()
    np.save(f"{HERE}/assets/{name}_ball_mass.npy", w * rho)

    # ---- the hand: pad bottom at z(t). Stroke: constant acceleration z_hi -> z_lo reaching v_hand, a short stop, a smooth return.
    # The schedule (one [start time, x offset, y offset, wait height] per stroke) comes from shoot.py, which times and centres every stroke on
    # the simulated ball's apex, the way a dribbler's hand follows the ball.
    acc = a.v_hand ** 2 / (2 * (a.z_hi - a.z_lo)); t_acc = a.v_hand / acc; t_stop = 0.03; t_back = 0.22
    sched = _sw.load_json(a.schedule) if a.schedule else [[0.005, 0.0, 0.0, a.z_hi]]
    starts = [s[0] for s in sched]; L = a.z_hi - a.z_lo; z_park = a.z_hi + 0.25
    dur = a.duration if a.duration else starts[-1] + t_acc + 0.80
    n = int(round(dur / a.dt)); t = np.arange(n + 1) * a.dt
    z = np.full(n + 1, sched[0][3]); px = np.full(n + 1, sched[0][1]); py = np.full(n + 1, sched[0][2])
    for i, (s, ox, oy, zw) in enumerate(sched):                               # the pad waits at zw (just above the ball's apex)
        z_lo = zw - L; z_stop = z_lo - a.v_hand * t_stop / 2                  # linear deceleration to rest
        z_next = sched[i + 1][3] if i + 1 < len(sched) else z_park            # where it retracts to
        u = t - s
        m1 = (u >= 0) & (u < t_acc); z[m1] = zw - 0.5 * acc * u[m1] ** 2
        m2 = (u >= t_acc) & (u < t_acc + t_stop); v = u[m2] - t_acc; z[m2] = z_lo - a.v_hand * v + 0.5 * (a.v_hand / t_stop) * v ** 2
        m3 = (u >= t_acc + t_stop) & (u < t_acc + t_stop + t_back); x = (u[m3] - t_acc - t_stop) / t_back
        z[m3] = z_stop + (z_next - z_stop) * (x * x * (3 - 2 * x)); z[u >= t_acc + t_stop + t_back] = z_next
        px[u >= 0] = ox; py[u >= 0] = oy
        if i + 1 < len(sched):                                                # glide to the next stroke's place while retracting and waiting
            t0 = s + t_acc + t_stop; t1 = min(sched[i + 1][0], t0 + t_back); m4 = (t >= t0) & (t < t1); x = (t[m4] - t0) / (t1 - t0); x = x * x * (3 - 2 * x)
            px[m4] = ox + (sched[i + 1][1] - ox) * x; py[m4] = oy + (sched[i + 1][2] - oy) * x
            px[(t >= t1) & (t < sched[i + 1][0])] = sched[i + 1][1]; py[(t >= t1) & (t < sched[i + 1][0])] = sched[i + 1][2]
    half = np.array([a.pad, a.pad, 0.01]); Vp, Fp = box_mesh(half, n=3); Vp = Vp + [0, 0, half[2]]     # pad bottom at local z = 0
    write_obj(f"{HERE}/assets/{name}_hand.obj", Vp, Fp)
    kf = Vp[None] + spot[None, None] + np.stack([px, py, z], 1)[:, None]
    np.save(f"{HERE}/assets/{name}_hand_kf.npy", kf.astype(np.float64))

    # ---- the listener marker: a head-sized box and a nose pointing where the listener faces (+y)
    Vh, Fh = box_mesh(np.array([0.08, 0.10, 0.11]), n=1); Vn, Fn = box_mesh(np.array([0.02, 0.05, 0.02]), n=1)
    write_obj(f"{HERE}/assets/{name}_head.obj", np.vstack([Vh, Vn + [0, 0.15, 0]]) + [0, 0, a.ear_height], np.vstack([Fh, Fn + len(Vh)]))

    gap = 0.002; z0 = sched[0][3] - R - gap                                         # ball just under the waiting pad, at rest
    cfg = {
        "_dribble": {"azimuth_deg": a.azimuth, "distance_m": a.distance, "spot": spot.tolist(), "ear_height": a.ear_height, "radius": R,
                     "mass": a.mass, "n_ball_vertices": len(Vb), "ball_mass_file": f"{HERE}/assets/{name}_ball_mass.npy",
                     "stroke_starts": [float(s) for s in starts], "t_acc": t_acc, "acc": acc, "schedule": sched, "z_hi": a.z_hi, "z_lo": a.z_lo, "stroke_len": L,
                     "v_hand": a.v_hand, "hand_z": f"{HERE}/assets/{name}_hand_z.npy"},
        "simulation": {"dt": a.dt, "frames": n, "gravity": [0, 0, -9.81], "output_dir": f"{_sw.FEM_OUTPUT}/{name}", "save_bgeo": False,
                       "save_npy": True, "save_every": 1, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 0.001, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9,
                    "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "auto", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-6, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "materials": {"ball": {"model": "SNH", "E": a.E, "nu": a.nu, "density": rho}},
        "bodies": [{"name": "ball", "type": "tet", "file": f"{HERE}/assets/{name}_ball.mesh", "material": "ball", "move_to_origin": False,
                    "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": (spot + [0, 0, z0]).tolist(), "initial_velocity": [0, 0, 0],
                    "thickness": 0.0, "friction": a.friction, "self_collision": False}],
        "colliders": [{"name": "hand", "type": "tri", "file": f"{HERE}/assets/{name}_hand.obj", "thickness": 0.0, "friction": a.friction,
                       "translation": (spot + [sched[0][1], sched[0][2], sched[0][3]]).tolist(),
                       "motion": {"type": "keyframes", "file": f"{HERE}/assets/{name}_hand_kf.npy", "substeps": 1}},
                      {"name": "head", "type": "tri", "file": f"{HERE}/assets/{name}_head.obj", "thickness": 0.0, "friction": 0.0}],
        "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": a.friction}], "spheres": [],
        "contact_table": {"exclude": [], "friction": []},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True},
    }
    np.save(cfg["_dribble"]["hand_z"], z)
    out = f"{HERE}/configs/{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out)


if __name__ == "__main__":
    main()
