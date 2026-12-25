#!/usr/bin/env python
"""Snow-hardening check (the material gate of docs/snowball/DESIGN.md).

Two robot-free scenarios on the Stomakhin snow material, each with
machine-checked gates; the run PASSes only if all hold:

  A. press -- a 6 cm sphere in one-sided contact pushes 3.5 cm into a
     powder mound and lifts away:
     H1 compaction   mean Jp under the press < 0.80 at the end of the press
     H2 dent stays   surface under the press >= 15 mm below its start, 1 s
                     after it left (plastic, not elastic)
     H3 rim inert    mean Jp of powder outside the footprint > 0.97

  B. squeeze -- two 15 cm friction spheres (flat over the contact patch,
     no glue) close on a small mound to a 6 cm gap:
     H4 compaction   median Jp between the spheres < 0.85

     The spheres then also try to carry the packed mound up in a cage of
     two small "finger" spheres (H5 carried, H6 one fragment: reported,
     not gated): a two-sphere cage is not the hand, and whether the real
     hands carry the handful is what the demo's own S2/S3 gates measure.
     With the box preset (run_snowball.SNOW_MODELS["box"], this gate's
     parameters; the delivered run uses the stomakhin preset) the proxy
     cage loses the ball.

Outputs: outputs/check_snow/{press,lift}.mp4 (side views) + verdict table.

    uv run python check_snow.py
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np
import warp as wp

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from coupling import HandColliderBC, install_domain_guard  # noqa: E402
from mpm_solver_warp import MPM_Simulator_WARP  # noqa: E402
from run_mpm import lattice_mound  # noqa: E402
from run_tear import fragment_stats  # noqa: E402

SNOW = {"material": "snow", "E": 3.0e4, "nu": 0.1, "theta_c": 6.0e-3,
        "theta_s": 7.5e-3, "theta_s_loose": 1.0e-3, "sinter_dj": 0.15, "xi": 10.0, "hardening_max": 30.0, "density": 300.0,
        "g": [0.0, 0.0, -9.8], "grid_v_damping_scale": 0.9999, "rpic_damping": 1.0}
FLOOR = 0.10


def make_solver(args, radius, height):
    position, volume = lattice_mound((0.5, 0.5), FLOOR,
                                     radius, height, args.n_grid, 1.0,
                                     args.device, per_cell=2, jitter=0.5, seed=0)
    solver = MPM_Simulator_WARP(n_particles=1, n_grid=args.n_grid, grid_lim=1.0,
                                device=args.device)
    solver.load_initial_data_from_torch(position, volume, n_grid=args.n_grid,
                                        grid_lim=1.0, device=args.device)
    solver.set_parameters_dict(dict(SNOW), device=args.device)
    solver.finalize_mu_lam_bulk(device=args.device)
    install_domain_guard(solver)
    return solver


def side_video(path, snaps, extra=None):
    import matplotlib
    matplotlib.use("Agg")
    import imageio.v2 as iio
    import matplotlib.pyplot as plt
    w = iio.get_writer(path, fps=15, codec="libx264", quality=8, macro_block_size=1)
    for title, x, jp, shapes in snaps:
        fig, ax = plt.subplots(figsize=(6, 5), dpi=110)
        keep = np.abs(x[:, 1] - 0.5) < 0.03
        ax.scatter(x[keep, 0], x[keep, 2], s=2, c=jp[keep], cmap="Blues_r",
                   vmin=0.4, vmax=1.0)
        for kind, a, b in shapes:
            if kind == "box":
                ax.add_patch(plt.Rectangle((a[0] - b[0], a[2] - b[2]), 2 * b[0],
                                           2 * b[2], fill=False, lw=2, color="#333"))
            else:
                ax.add_patch(plt.Circle((a[0], a[2]), b, fill=False, lw=2, color="#333"))
        ax.axhline(FLOOR, color="#888", lw=1)
        ax.set_xlim(0.30, 0.70); ax.set_ylim(FLOOR - 0.02, FLOOR + 0.24)
        ax.set_aspect("equal"); ax.set_title(title)
        fig.tight_layout(); fig.canvas.draw()
        w.append_data(np.asarray(fig.canvas.buffer_rgba())[:, :, :3])
        plt.close(fig)
    w.close()
    print("wrote", path)


def scenario_press(args):
    radius, height = 0.10, 0.06
    solver = make_solver(args, radius, height)
    # the press is a 6 cm sphere in one-sided contact (the cuboid velocity
    # BC is a sticky grip: it would carry a column of snow up on retreat)
    bc = HandColliderBC(solver, max_spheres=1, friction=0.5, sticky=False,
                        device=args.device)
    solver.add_surface_collider((0.0, 0.0, FLOOR), (0.0, 0.0, 1.0), "sticky", 0.0)
    R = 0.06
    z_top = FLOOR + height + R + 0.005
    depth, v_down, v_up, dwell = 0.035, 0.06, 0.10, 0.3
    t1 = depth / v_down
    t2 = t1 + dwell
    t3 = t2 + (depth + 0.04) / v_up
    frame_dt = 1.0 / 30.0
    sub = max(1, round(frame_dt / args.dt))
    n_frames = int((t3 + 1.0) * 30)
    x0 = solver.export_particle_x_to_torch().cpu().numpy()
    foot = np.hypot(x0[:, 0] - 0.5, x0[:, 1] - 0.5) < 0.02
    rim = np.hypot(x0[:, 0] - 0.5, x0[:, 1] - 0.5) > 0.07
    top0 = float(np.percentile(x0[foot, 2], 98))
    snaps, jp_press, top_after, z_prev = [], None, None, z_top
    for f in range(n_frames):
        t = f * frame_dt
        if t < t1:
            zc = z_top - v_down * t
        elif t < t2:
            zc = z_top - depth
        else:
            zc = z_top - depth + v_up * min(t - t2, t3 - t2)
        bc.update(np.array([[0.5, 0.5, zc]]), np.array([[0.0, 0.0, (zc - z_prev) / frame_dt]]),
                  np.array([R]), sticky_mask=np.zeros(1, dtype=bool))
        z_prev = zc
        for _ in range(sub):
            solver.p2g2p(f, args.dt, device=args.device)
        x = solver.export_particle_x_to_torch().cpu().numpy()
        jp = solver.mpm_state.particle_Jp.numpy()
        if abs(t - t2) < frame_dt / 2:
            jp_press = float(jp[foot].mean())
        if f == n_frames - 1:
            top_after = float(np.percentile(x[foot, 2], 98))
            jp_rim = float(jp[rim].mean())
        if f % 2 == 0:
            snaps.append((f"press  t={t:.2f}s  Jp(foot)={jp[foot].mean():.2f}", x, jp,
                          [("sph", [0.5, 0.5, zc], R)]))
        if f % 15 == 0:
            print(f"[press] frame {f}/{n_frames} Jp foot={jp[foot].mean():.3f} rim={jp[rim].mean():.3f}")
    if not args.no_video:
        side_video(os.path.join(args.out, "press.mp4"), snaps)
    return [
        ("H1 compaction under the press (Jp)", jp_press, "< 0.80", jp_press < 0.80),
        ("H2 dent persists after retreat", top0 - top_after, ">= 0.015 m",
         (top0 - top_after) >= 0.015),
        ("H3 rim powder inert (Jp)", jp_rim, "> 0.97", jp_rim > 0.97),
    ]


def scenario_lift(args):
    radius, height = 0.055, 0.05
    solver = make_solver(args, radius, height)
    bc = HandColliderBC(solver, max_spheres=4, friction=1.0, sticky=False,
                        device=args.device)
    solver.add_surface_collider((0.0, 0.0, FLOOR), (0.0, 0.0, 1.0), "friction", 0.6)
    Rf = 0.025                 # the cage "fingers"
    y_far, y_in = 0.09, 0.045
    # two 15 cm spheres: over the 5 cm contact patch their surfaces are
    # flat to 8 mm, i.e. palms; small spheres push the snow out below their
    # equators instead of carrying it
    R = 0.15
    zc = FLOOR + 0.035
    x_far, x_close = radius + R + 0.01, 0.03 + R   # 6 cm gap when closed
    lift = 0.08
    phases = [("settle", 0.4, x_far, 0.0, y_far), ("close", 1.2, x_close, 0.0, y_far),
              ("dwell", 0.4, x_close, 0.0, y_far), ("ease", 0.3, x_close + 0.008, 0.0, y_far),
              ("close2", 0.5, x_close - 0.003, 0.0, y_far),
              ("dwell2", 0.4, x_close - 0.003, 0.0, y_far),
              ("cage", 0.6, x_close - 0.003, 0.0, y_in),
              ("lift", 1.0, x_close - 0.003, lift, y_in), ("hold", 0.8, x_close - 0.003, lift, y_in)]
    frame_dt = 1.0 / 30.0
    sub = max(1, round(frame_dt / args.dt))
    frames, prev = [], (x_far, 0.0, y_far)
    for name, dur, xo, dz, yo in phases:
        n = max(1, int(round(dur * 30)))
        for i in range(n):
            a = (i + 1) / n
            a = a * a * (3.0 - 2.0 * a)
            frames.append((name, prev[0] + a * (xo - prev[0]), prev[1] + a * (dz - prev[1]),
                           prev[2] + a * (yo - prev[2])))
        prev = (xo, dz, yo)
    x0 = solver.export_particle_x_to_torch().cpu().numpy()
    n_all = len(x0)
    snaps, C_prev, jp_dwell = [], None, None
    for f, (name, xo, dz, yo) in enumerate(frames):
        C = np.array([[0.5 - xo, 0.5, zc + dz], [0.5 + xo, 0.5, zc + dz],
                      [0.5, 0.5 - yo, FLOOR + Rf - 0.01 + dz],
                      [0.5, 0.5 + yo, FLOOR + Rf - 0.01 + dz]])
        V = np.zeros_like(C) if C_prev is None else (C - C_prev) / frame_dt
        C_prev = C
        bc.update(C, V, np.array([R, R, Rf, Rf]), sticky_mask=np.zeros(4, dtype=bool))
        for _ in range(sub):
            solver.p2g2p(f, args.dt, device=args.device)
        x = solver.export_particle_x_to_torch().cpu().numpy()
        jp = solver.mpm_state.particle_Jp.numpy()
        between = (np.abs(x[:, 0] - 0.5) < xo - R) & (np.abs(x[:, 1] - 0.5) < 0.03) \
            & (np.abs(x[:, 2] - zc - dz) < 0.03)
        # median: particles torn loose at the edges stretch to Jp >> 1
        jp_b = float(np.median(jp[between])) if between.any() else 1.0
        if name == "dwell2":
            jp_dwell = jp_b
        if f % 2 == 0:
            snaps.append((f"{name}  Jp(between)={jp_b:.2f}", x, jp,
                          [("sph", C[i], r) for i, r in enumerate((R, R, Rf, Rf))]))
        if f % 15 == 0:
            print(f"[lift] frame {f}/{len(frames)} {name:7s} Jp between median="
                  f"{jp_b:.3f} hardened={(jp[between] < 0.85).mean() * 100 if between.any() else 0:.0f}% "
                  f"lifted={(x[:, 2] > FLOOR + 0.05).mean() * 100:.0f}%")
    carried = x[:, 2] > FLOOR + 0.05
    frac = float(carried.mean())
    spacing = 0.5 / args.n_grid
    n_major, major, labels = fragment_stats(x, bond_r=2.2 * spacing, intact=carried)
    share = 0.0
    if carried.any() and len(major):
        share = max(float((labels == m).sum()) for m in major) / float(carried.sum())
    if not args.no_video:
        side_video(os.path.join(args.out, "lift.mp4"), snaps)
    return [
        ("H4 compaction between the spheres (median Jp)", jp_dwell, "< 0.85", jp_dwell < 0.85),
        ("H5 snow carried up with the cage", frac, ">= 0.15", frac >= 0.15),
        ("H6 carried snow is one fragment", share, ">= 0.70", share >= 0.70),
    ]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--n-grid", type=int, default=100)
    ap.add_argument("--dt", type=float, default=4e-5)
    ap.add_argument("--out", default="outputs/check_snow")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--only", choices=["press", "lift"], default=None)
    ap.add_argument("--E", type=float, default=None)
    ap.add_argument("--nu", type=float, default=None)
    ap.add_argument("--theta-c", type=float, default=None)
    ap.add_argument("--theta-s", type=float, default=None)
    ap.add_argument("--theta-s-loose", type=float, default=None)
    ap.add_argument("--sinter-dj", type=float, default=None)
    args = ap.parse_args()
    for key, val in (("E", args.E), ("nu", args.nu), ("theta_c", args.theta_c), ("theta_s", args.theta_s),
                     ("theta_s_loose", args.theta_s_loose), ("sinter_dj", args.sinter_dj)):
        if val is not None:
            SNOW[key] = val
    print(f"[snow] E={SNOW['E']:.0f} theta_c={SNOW['theta_c']} theta_s={SNOW['theta_s']} "
          f"loose={SNOW['theta_s_loose']} sinter_dj={SNOW['sinter_dj']}")
    wp.init()
    os.makedirs(args.out, exist_ok=True)
    checks = []
    if args.only in (None, "press"):
        checks += scenario_press(args)
    if args.only in (None, "lift"):
        checks += scenario_lift(args)
    print("\n=== snow material verdict " + "=" * 36)
    ok = True
    for name, val, gate, passed in checks:
        gated = not name.startswith(("H5", "H6"))
        ok &= bool(passed) or not gated
        tag = ("PASS" if passed else "FAIL") if gated else ("pass" if passed else "fail")
        print(f"  {tag}  {name:42s} {val:+.4f}  ({gate}{'' if gated else ', not gated'})")
    print("=" * 62)
    print("snow:", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
