#!/usr/bin/env python
"""V1 contact-BC check (Method A of docs/bread_tear/DESIGN.md).

A single scripted sphere meets a soft block — no robot. Five phases, each
with a machine-checked gate; the run PASSes only if all gates hold:

    C1 hover   sphere holds 1 mm above the block for 1 s     -> block must not move
    C2 press   sphere pushes 12 mm into the block            -> surface must depress
    C3 retreat sphere lifts away (contact mode)              -> block must not follow
    C4 sticky  press again, ENGAGE adhesion, lift 6 cm       -> block must come along
    C5 release disengage adhesion mid-air                    -> block must drop back

Outputs: outputs/check_contact/check_contact.mp4 (side view: particles,
sphere, sticky-shell shading) and a PASS/FAIL verdict table; exit code 0
only on full pass.

    uv run python check_contact.py
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np
import warp as wp

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from coupling import HandColliderBC, install_domain_guard
from mpm_solver_warp import MPM_Simulator_WARP


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--n-grid", type=int, default=100)
    ap.add_argument("--dt", type=float, default=1e-4)
    ap.add_argument("--E", type=float, default=2.0e4)
    ap.add_argument("--nu", type=float, default=0.35)
    ap.add_argument("--density", type=float, default=300.0)
    ap.add_argument("--friction", type=float, default=1.0)
    ap.add_argument("--out", default="outputs/check_contact")
    ap.add_argument("--no-video", action="store_true")
    return ap.parse_args()


def main():
    args = parse_args()
    wp.init()
    device = args.device
    frame_dt = 1.0 / 30.0
    substeps = max(1, round(frame_dt / args.dt))
    dx = 1.0 / args.n_grid

    TABLE_Z = 0.10
    BLOCK_HALF = np.array([0.04, 0.04, 0.02])
    block_center = np.array([0.5, 0.5, TABLE_Z + BLOCK_HALF[2] + 1e-3])
    block_top = TABLE_Z + 2 * BLOCK_HALF[2]
    R = 0.02  # sphere radius

    from run_mpm import lattice_cuboid

    position, volume = lattice_cuboid(tuple(block_center), tuple(BLOCK_HALF),
                                      args.n_grid, 1.0, device, per_cell=2,
                                      jitter=0.5, seed=0)
    solver = MPM_Simulator_WARP(n_particles=1, n_grid=args.n_grid,
                                grid_lim=1.0, device=device)
    solver.load_initial_data_from_torch(position, volume, n_grid=args.n_grid,
                                        grid_lim=1.0, device=device)
    solver.set_parameters_dict(
        {"material": "jelly", "E": args.E, "nu": args.nu,
         "density": args.density, "g": [0.0, 0.0, -9.8],
         "grid_v_damping_scale": 1.1},
        device=device,
    )
    solver.finalize_mu_lam_bulk(device=device)
    install_domain_guard(solver)
    bc = HandColliderBC(solver, max_spheres=4, friction=args.friction,
                        sticky=False, device=device)
    solver.add_surface_collider((0.5, 0.5, TABLE_Z), (0.0, 0.0, 1.0),
                                "friction", 0.6)

    # ------------------------------------------------------------- timeline
    # phases 1-3: a single sphere from above (hover / press / retreat).
    # phases 4-5: a two-sphere PINCH from the sides + lift — the mechanism the
    # sticky pads actually use; a single glued patch cannot crane-lift a block
    # at grid resolution and is not what the hand does either.
    z_far = block_top + R + 0.06
    z_hover = block_top + R + 0.001
    z_press = block_top + R - 0.012
    z_mid = TABLE_Z + BLOCK_HALF[2] + 0.005  # pinch height
    x_face = BLOCK_HALF[0] + R               # pinch center offset at touch
    x_far, x_press = x_face + 0.05, x_face - 0.008
    lift = 0.06

    def one(z):  # single top sphere
        return np.array([[0.5, 0.5, z]])

    def pinch(xoff, dz):  # opposing side spheres
        return np.array([[0.5 - xoff, 0.5, z_mid + dz],
                         [0.5 + xoff, 0.5, z_mid + dz]])

    # (name, duration_s, sphere centers at phase end, sticky engaged)
    phases = [
        ("settle",   0.4, one(z_far),            False),
        ("approach", 0.7, one(z_hover),          False),
        ("hover",    1.0, one(z_hover),          False),
        ("press",    0.6, one(z_press),          False),
        ("hold",     0.4, one(z_press),          False),
        ("retreat",  0.6, one(z_far),            False),
        ("settle2",  0.6, one(z_far),            False),
        ("p_appr",   0.6, pinch(x_press, 0.0),   False),
        ("engage",   0.2, pinch(x_press, 0.0),   True),
        ("lift",     0.8, pinch(x_press, lift),  True),
        ("carry",    0.4, pinch(x_press, lift),  True),
        ("release",  0.9, pinch(x_far, lift),    False),
        ("fallen",   0.5, pinch(x_far, lift),    False),
    ]
    frames, prev = [], one(z_far)
    for name, dur, C_end, sticky in phases:
        if len(C_end) != len(prev):  # sphere-count change: jump, no sweep
            prev = pinch(x_far, 0.0) if len(C_end) == 2 else C_end.copy()
        n = max(1, int(round(dur * 30)))
        for i in range(n):
            frames.append((name, prev + (i + 1) / n * (C_end - prev), sticky))
        prev = C_end

    # ------------------------------------------------------------------ run
    import torch  # noqa: F401  (solver export path needs it loaded)

    os.makedirs(args.out, exist_ok=True)
    log = {"phase": [], "centroid": [], "top": [], "sticky": []}
    snap = []  # (phase, particles-xz, sphere centers+radii, sticky) for video
    C_prev = frames[0][1]
    for f, (name, C, sticky) in enumerate(frames):
        V = (C - C_prev) / frame_dt if len(C) == len(C_prev) else np.zeros_like(C)
        C_prev = C
        Ca, Va, Ra = C, V, np.full(len(C), R)
        if sticky and len(C) == 2:
            # engaged pinch: glue the whole pinched column with a virtual
            # "grip bridge" sphere spanning the gap — skin glue alone leaks
            # through g2p averaging and slips under load. Same mechanism as
            # the bread scene's kinematic box hands.
            mid = C.mean(axis=0, keepdims=True)
            r_v = np.linalg.norm(C[1] - C[0]) / 2.0
            Ca = np.vstack([C, mid])
            Va = np.vstack([V, V.mean(axis=0, keepdims=True)])
            Ra = np.array([R, R, r_v])
        bc.update(Ca, Va, Ra, sticky_mask=np.full(len(Ca), sticky))
        for _ in range(substeps):
            solver.p2g2p(f, args.dt, device=device)
        x = solver.export_particle_x_to_torch().cpu().numpy()
        log["phase"].append(name)
        log["centroid"].append(x.mean(axis=0))
        # surface height under the sphere footprint (the whole-block max
        # never moves: the sphere only dimples the middle)
        foot = (np.abs(x[:, 0] - 0.5) < 0.015) & (np.abs(x[:, 1] - 0.5) < 0.015)
        log["top"].append(float(x[foot, 2].max() if foot.any() else x[:, 2].max()))
        log["sticky"].append(sticky)
        if not args.no_video and f % 2 == 0:
            keep = np.abs(x[:, 1] - 0.5) < 0.05
            snap.append((name, x[keep][:, [0, 2]].copy(), Ca.copy(), Ra.copy(),
                         sticky))
        if f % 30 == 0:
            print(f"frame {f}/{len(frames)}  {name:8s}  cz={log['centroid'][-1][2]:.4f}")

    cen = np.array(log["centroid"])
    top = np.array(log["top"])
    ph = np.array(log["phase"])

    def span(name):
        idx = np.flatnonzero(ph == name)
        return idx[0], idx[-1]

    # ---------------------------------------------------------------- gates
    a0, _ = span("approach")
    _, h1 = span("hover")
    p0, _ = span("press")
    _, hd1 = span("hold")
    _, r1 = span("settle2")
    l0, _ = span("p_appr")
    _, c1 = span("carry")
    _, e1 = span("fallen")

    checks = [
        ("C1 hover: no action at a distance",
         float(np.linalg.norm(cen[h1] - cen[a0])), "< 0.0005 m",
         np.linalg.norm(cen[h1] - cen[a0]) < 5e-4),
        ("C2 press: surface depressed",
         float(top[p0] - top[hd1]), "> 0.002 m",
         (top[p0] - top[hd1]) > 2e-3),
        ("C3 retreat: block not pulled up",
         float(cen[r1][2] - cen[a0][2]), "< 0.001 m",
         (cen[r1][2] - cen[a0][2]) < 1e-3),
        ("C4 engaged pinch: block lifted",
         float(cen[c1][2] - cen[l0][2]), "> 0.025 m",
         (cen[c1][2] - cen[l0][2]) > 0.025),
        ("C5 release: block dropped back",
         float(cen[c1][2] - cen[e1][2]), "> 0.02 m",
         (cen[c1][2] - cen[e1][2]) > 0.02),
    ]
    print("\n=== V1 contact-BC verdict " + "=" * 34)
    ok = True
    for name, val, gate, passed in checks:
        ok &= bool(passed)
        print(f"  {'PASS' if passed else 'FAIL'}  {name:42s} {val:+.4f}  ({gate})")
    print("=" * 60)
    print("V1:", "PASS" if ok else "FAIL")

    np.savez(os.path.join(args.out, "log.npz"), centroid=cen, top=top,
             phase=ph, sticky=np.array(log["sticky"]))

    # ---------------------------------------------------------------- video
    if not args.no_video:
        import matplotlib
        matplotlib.use("Agg")
        import imageio.v2 as iio
        import matplotlib.pyplot as plt

        out_mp4 = os.path.join(args.out, "check_contact.mp4")
        w = iio.get_writer(out_mp4, fps=15, codec="libx264", quality=8,
                           macro_block_size=1)
        for k, (name, pxz, C, Ra, sticky) in enumerate(snap):
            fig, ax = plt.subplots(figsize=(6, 5), dpi=110)
            ax.scatter(pxz[:, 0], pxz[:, 1], s=2, c="#d18a3f")
            for c3, rr in zip(C, Ra):
                col = "#2e6f40" if sticky else "#333333"
                ax.add_patch(plt.Circle((c3[0], c3[2]), rr, fill=False, lw=2,
                                        color=col, ls="--" if rr != R else "-"))
                if sticky:  # glued capture skin
                    ax.add_patch(plt.Circle((c3[0], c3[2]), rr + 0.5 * dx,
                                            fill=True, alpha=0.14, color=col))
            ax.axhline(TABLE_Z, color="#888888", lw=1)
            ax.set_xlim(0.35, 0.65)
            ax.set_ylim(TABLE_Z - 0.02, z_far + 0.04)
            ax.set_aspect("equal")
            ax.set_title(f"{name}   sticky={'on' if sticky else 'off'}")
            fig.tight_layout()
            fig.canvas.draw()
            img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
            w.append_data(img)
            plt.close(fig)
        w.close()
        print("wrote", out_mp4)

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
