#!/usr/bin/env python
"""Gates for the water material (mpm_utils.kirchoff_stress_water) and the
shell colliders (rigid_shell.ShellCollider). A few minutes on the GPU.

    uv run python check_water.py                 # all three tests
    uv run python check_water.py --only tube     # one of hydrostatic, dam, tube

1. hydrostatic: 12 x 12 cm of water 8 cm deep settles for 1.2 s in an open
   box (64^3 over 32 cm, 5 mm cells; the WATER settings of run_mpm.py: K 4e5 Pa,
   c 20 m/s, dt 1e-4 s).
   W1 at rest: 99th-percentile particle speed < 2 cm/s
   W2 hydrostatic: the mean compression 1 - J of the layer 2-3 cm above the
      bottom is the Tait law's for rho g h at its mean depth, within x0.5 ..
      x1.5 (the bottom two cells are carried by the grid constraint rather
      than by pressure, so they read less compression; see the printed profile)
   W3 watertight: no particle beyond the wall (outside the cavity and outside
      the wall material), and the 99.9th-percentile penetration into the wall
      is below half its thickness
   W4 volume: the water's volume (sum of J V0) within 1 % of the initial
   W5 stand-off: the water's bottom (0.5th-percentile z) within 1.5 cells of
      the floor (the margin keeps the fluid about a cell off a wall face)
   W6 level: the water's height (99th minus 0.5th percentile z) within 1.5
      cells of the 8 cm it was sampled with
2. dam break: a 10 cm wide, 20 cm tall slab of water across a 10 cm channel
   60 cm long (5 mm cells) is released; at t = 0.15 s
   D1 the front has run out past its face by more than three quarters of a
      free-falling toe's g t^2 / 2 (so it flows, not creeps) and by less than
      Ritter's dry-bed front 2 sqrt(g h) t (the hydrostatic upper bound)
   D2 watertight: as W3, for the channel
   D3 volume within 2 % of the initial
3. tube shake: a test tube (r 1.25 cm, L 9 cm, 5 mm walls) holding 6 cm of
   water is shaken sideways, 1 cm amplitude at 2 Hz under a sin^2 envelope
   for 1 s, then held 0.5 s (5 mm cells).
   T1 nothing crossed the wall: as W3, for the tube
   T2 the water came along: its centroid lies on the tube's axis within 3 mm
   T3 nothing hangs on the wall nodes: 99th-percentile speed < 10 cm/s

Prints each gate as PASS/FAIL with the measured value and exits 1 on any FAIL.
"""
import argparse
import sys

import numpy as np
import torch
import warp as wp

from mpm_solver_warp import MPM_Simulator_WARP
from rigid_shell import ShellCollider
from run_mpm import WATER, lattice_cuboid

G = 9.81


def make_solver(position, volume, n_grid, grid_lim, device):
    solver = MPM_Simulator_WARP(10, device=device)
    solver.load_initial_data_from_torch(position, volume, n_grid=n_grid, grid_lim=grid_lim,
                                        device=device)
    solver.set_parameters_dict(WATER, device=device)
    return solver


def advance(solver, dt, seconds, device, label):
    n = int(round(seconds / dt))
    for k in range(n):
        solver.p2g2p(k, dt, device=device)
        if k % max(1, n // 4) == 0:
            v = np.linalg.norm(solver.export_particle_v_to_torch().cpu().numpy(), axis=1)
            print(f"[{label}] t = {solver.time:.3f} s  max |v| {v.max():.2f} m/s")


def state(solver):
    x = solver.export_particle_x_to_torch().cpu().numpy().astype(np.float64)
    v = np.linalg.norm(solver.export_particle_v_to_torch().cpu().numpy(), axis=1)
    F = solver.export_particle_F_to_torch().cpu().numpy().astype(np.float64).reshape(-1, 3, 3)
    J = np.linalg.det(F)
    V0 = solver.mpm_state.particle_vol.numpy().astype(np.float64)
    return x, v, J, V0


def tait_J(p):
    K, g = WATER["bulk_modulus"], WATER["fluid_gamma"]
    return (1.0 + g * p / K) ** (-1.0 / g)


def gate(name, value, bound, ok):
    print(f"  {'PASS' if ok else 'FAIL'}  {name:46s} {value:+.5f}  ({bound})")
    return ok


def watertight(tag, shell, x):
    """Two gates: particles beyond the wall (through it), and how deep the
    rest got into the wall material (99.9th percentile, m)."""
    cav, sol = shell.cavity_sdf(x), shell.solid_sdf(x)
    beyond = int(((cav > 0) & (sol > 0)).sum())
    pen = float(np.percentile(np.maximum(cav, 0.0), 99.9))
    ok = gate(f"{tag}a watertight (particles beyond the wall)", beyond, "== 0", beyond == 0)
    ok &= gate(f"{tag}b penetration into the wall (m, 99.9th pct)", pen,
               f"< {0.5 * shell.thickness:.4f}", pen < 0.5 * shell.thickness)
    return ok


def hydrostatic(device):
    n_grid, grid_lim, dt = 64, 0.32, 1.0e-4
    dx = grid_lim / n_grid
    hx, hy, H, floor_z, depth = 0.06, 0.06, 0.12, 0.03, 0.08
    c = (0.5 * grid_lim, 0.5 * grid_lim, floor_z)
    position, volume = lattice_cuboid((c[0], c[1], floor_z + 0.5 * depth),
                                      (hx, hy, 0.5 * depth), n_grid, grid_lim, device)
    solver = make_solver(position, volume, n_grid, grid_lim, device)
    box = ShellCollider(solver, "box", (hx, hy, H), 2.0 * dx, pose=(c, np.eye(3)), device=device)
    solver.add_bounding_box()
    V_init = float(volume.sum().cpu())
    advance(solver, dt, 1.2, device, "hydrostatic")
    x, v, J, V0 = state(solver)
    rho = WATER["density"]
    print("[hydrostatic] depth (cm)   1 - J measured   1 - J Tait(rho g h)")
    z_top = np.percentile(x[:, 2], 99)
    z_bot = np.percentile(x[:, 2], 0.5)
    for lo, hi in ((0.0, 0.01), (0.03, 0.04), (0.06, 0.07)):
        band = (x[:, 2] >= z_bot + lo) & (x[:, 2] < z_bot + hi)
        if band.any():
            h = z_top - x[band, 2].mean()
            print(f"[hydrostatic]  {100 * h:5.2f}          {1 - J[band].mean():.5f}          "
                  f"{1 - tait_J(rho * G * h):.5f}")
    layer = (x[:, 2] >= z_bot + 0.02) & (x[:, 2] < z_bot + 0.03)
    h = z_top - x[layer, 2].mean()
    ratio = (1.0 - J[layer].mean()) / (1.0 - tait_J(rho * G * h))
    ok = True
    ok &= gate("W1 at rest (99th pct speed, m/s)", np.percentile(v, 99), "< 0.02", np.percentile(v, 99) < 0.02)
    ok &= gate("W2 hydrostatic (measured / Tait compression)", ratio, "in [0.5, 1.5]", 0.5 <= ratio <= 1.5)
    ok &= watertight("W3", box, x)
    dV = float((J * V0).sum() / V_init - 1.0)
    ok &= gate("W4 volume change (share)", dV, "|.| < 0.01", abs(dV) < 0.01)
    off = z_bot - floor_z
    ok &= gate("W5 stand-off from the floor (m)", off, f"in [0, {1.5 * dx:.4f}]", 0.0 <= off <= 1.5 * dx)
    lvl = (z_top - z_bot) - depth
    ok &= gate("W6 water height vs 8 cm (m)", lvl, f"|.| < {1.5 * dx:.4f}", abs(lvl) < 1.5 * dx)
    return ok


def dam_break(device):
    n_grid, grid_lim, dt = 128, 0.64, 1.0e-4
    dx = grid_lim / n_grid
    hx, hy, H, floor_z = 0.30, 0.05, 0.30, 0.05
    w, h = 0.10, 0.20
    c = (0.5 * grid_lim, 0.5 * grid_lim, floor_z)
    x0 = c[0] - hx                            # the channel's near wall (inner face)
    position, volume = lattice_cuboid((x0 + 0.5 * w, c[1], floor_z + 0.5 * h),
                                      (0.5 * w, hy, 0.5 * h), n_grid, grid_lim, device)
    solver = make_solver(position, volume, n_grid, grid_lim, device)
    box = ShellCollider(solver, "box", (hx, hy, H), 2.0 * dx, pose=(c, np.eye(3)), device=device)
    solver.add_bounding_box()
    V_init = float(volume.sum().cpu())
    t_end = 0.15
    advance(solver, dt, t_end, device, "dam")
    x, v, J, V0 = state(solver)
    face = x0 + w
    front = np.percentile(x[:, 0], 99.5) - face
    lo_b, hi_b = 0.75 * 0.5 * G * t_end ** 2, 2.0 * np.sqrt(G * h) * t_end
    print(f"[dam] front {100 * front:.1f} cm past the face at t = {t_end} s "
          f"(free-fall toe {100 * 0.5 * G * t_end ** 2:.1f} cm, Ritter {100 * hi_b:.1f} cm); "
          f"tau = t sqrt(2 g / a) = {t_end * np.sqrt(2 * G / w):.2f}, front / a = {front / w:.2f}")
    ok = True
    ok &= gate("D1 front run-out past the face (m)", front, f"in [{lo_b:.3f}, {hi_b:.3f}]", lo_b <= front <= hi_b)
    ok &= watertight("D2", box, x)
    dV = float((J * V0).sum() / V_init - 1.0)
    ok &= gate("D3 volume change (share)", dV, "|.| < 0.02", abs(dV) < 0.02)
    return ok


def tube_shake(device):
    n_grid, grid_lim, dt = 64, 0.32, 1.0e-4
    dx = grid_lim / n_grid
    r, L, fill, t_wall = 0.0125, 0.09, 0.06, 2.0 * dx
    pivot = np.array([0.16, 0.16, 0.25])
    A, f, T = 0.01, 2.0, 1.0

    def pose(t):
        s = 0.0 if t >= T else A * np.sin(np.pi * t / T) ** 2 * np.sin(2.0 * np.pi * f * t)
        return pivot + np.array([s, 0.0, 0.0]), np.eye(3)

    from rigid_shell import tube_cavity_sdf_np
    z_low = pivot[2] - L - r
    position, volume = lattice_cuboid((pivot[0], pivot[1], z_low + 0.5 * fill), (r, r, 0.5 * fill),
                                      n_grid, grid_lim, device)
    q = position.cpu().numpy().astype(np.float64) - pivot
    keep = torch.from_numpy(tube_cavity_sdf_np(q, r, L) < -0.5 * dx).to(position.device)
    position, volume = position[keep].contiguous(), volume[keep].contiguous()
    solver = make_solver(position, volume, n_grid, grid_lim, device)
    tube = ShellCollider(solver, "tube", (r, L), t_wall, pose_fn=pose, device=device)
    solver.add_bounding_box()
    print(f"[tube] {len(position)} particles in the tube")
    advance(solver, dt, T + 0.5, device, "tube")
    x, v, J, V0 = state(solver)
    ok = True
    ok &= watertight("T1", tube, x)
    off = float(np.linalg.norm(x[:, :2].mean(axis=0) - tube.center[:2]))
    ok &= gate("T2 centroid off the axis (m)", off, "< 0.003", off < 0.003)
    ok &= gate("T3 at rest (99th pct speed, m/s)", np.percentile(v, 99), "< 0.10", np.percentile(v, 99) < 0.10)
    return ok


TESTS = {"hydrostatic": hydrostatic, "dam": dam_break, "tube": tube_shake}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--only", choices=sorted(TESTS), default=None)
    ap.add_argument("--flip", type=float, default=None,
                    help="FLIP share of the velocity update (default 0 = APIC here; the scenes use 0.8, "
                         "which fails the at-rest gates by its particle jitter, see the README)")
    ap.add_argument("--bulk-alpha", type=float, default=None,
                    help="artificial bulk viscosity coefficient (default: WATER's)")
    ap.add_argument("--viscosity", type=float, default=None,
                    help="shear viscosity mu, Pa s (default: WATER's)")
    args = ap.parse_args()
    WATER["flip"] = 0.0 if args.flip is None else args.flip   # the gates test the material and the colliders with APIC
    if args.bulk_alpha is not None:
        WATER["fluid_bulk_alpha"] = args.bulk_alpha
    if args.viscosity is not None:
        WATER["fluid_viscosity"] = args.viscosity
    print(f"water settings: K {WATER['bulk_modulus']:.0e} Pa, gamma {WATER['fluid_gamma']}, "
          f"FLIP {WATER['flip']}, mu {WATER['fluid_viscosity']} Pa s, bulk alpha {WATER['fluid_bulk_alpha']}")
    wp.init()
    ok = True
    for name, fn in TESTS.items():
        if args.only and name != args.only:
            continue
        print(f"=== {name} " + "=" * (60 - len(name)))
        ok &= fn(args.device)
    print("water:", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
