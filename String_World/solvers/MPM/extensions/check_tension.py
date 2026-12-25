#!/usr/bin/env python
"""Gates for the surface tension (surface_tension.SurfaceTension) on the water
of the pipette run: 1.25 mm cells, 8 particles per cell, dt 20.8 us, the
WATER settings of run_mpm.py (FLIP 0.8), gamma 0.072 N/m. About a minute.

    python String_World/solvers/MPM/extensions/check_tension.py               # all three
    python String_World/solvers/MPM/extensions/check_tension.py --only drop   # drop, rest, cup

1. drop: a 10 mm water drop without gravity, stretched along z by 15 % (an
   ellipsoid of the same volume), oscillates in its l = 2 mode.
   S1 the period (from the z extent's crossings of its mean) is Rayleigh's
      2 pi / sqrt(8 gamma / (rho R^3)) within 15 % (an inviscid, small-amplitude
      law; the grid's own dissipation slows the oscillation a little)
   S2 the amplitude falls by less than half over the first period (it
      oscillates, rather than creeping)
2. rest: the same drop, round, for 0.3 s.
   R1 still (99th percentile speed below 2 cm/s: the CSF's spurious currents
      stay small)
   R2 round (the z extent over the x extent within 3 %)
   Its pressure (Tait, from the mean compression of the inner half) is
   printed next to the Laplace pressure 2 gamma / R = 29 Pa, not gated: the
   acoustic noise of FLIP transfers at rest (rho c v, about 150 Pa at 0.8 cm/s)
   is larger than that.
3. cup: 20 mm of water settling for 0.8 s in a glass cup the size of the
   pipette run's tube (r 12.3 mm) under gravity: without tension, and with it
   on glass at 90 and at 30 degrees. (Without the glass's adhesion the tension
   treats the glass as air, a contact angle near 180 degrees: the surface sags
   2.6 mm toward the wall at 2 mm from it, the water drawing off the glass.)
   C1 the tension leaves the pool as still as it was (99th percentile speed
      at 30 degrees below 1.25 x without tension: FLIP 0.8 leaves a floor of
      about 5 cm/s in a pool either way)
   C2 at 90 degrees the surface meets the glass flat: 1.8-2.3 mm off the
      glass it lies within 0.4 cell of the centre's height (the adhesion
      cancels exactly the tension's pull off the glass; this calibrates k_a)
   C3 at 30 degrees the meniscus holds gamma cos(theta) / (rho g) of water
      per length of glass (6.4 mm^2 per mm), within x0.7 .. x1.4: measured by
      the level it takes from the free surface against the 90 degree run
      (its shape at two cells is coarse; the force balance is not)
   C4 watertight at 30 degrees: no particle beyond the wall
   C5 the meniscus's shape: at 1.25 mm cells a film thinner than a cell costs
      too little surface energy, so at glass's own 30 degrees a film climbs
      about 6 mm up the wall where Laplace-Young's meniscus rises 2.7 mm. At a
      model angle of 50 degrees (run_pipette.py --contact-angle) the surface
      1-4 mm from the water's edge follows Laplace-Young's for 30-degree glass
      at a flat wall within 0.6 mm (the 0-1 mm next to the glass, a cell
      wide, is not gated)
--only calibrate prints k_a (surface_tension.ADHESION_K): the glass's
sum V psi per wetted area of water at rest on it without adhesion.

Prints each gate as PASS/FAIL with the measured value and exits 1 on any FAIL.
"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))  # the pinned MPM solver (this folder stays first)

import numpy as np
import torch
import warp as wp

from mpm_solver_warp import MPM_Simulator_WARP
from rigid_shell_ext import ShellCollider
from run_mpm import WATER
from surface_tension import SurfaceTension

DX = 1.25e-3
DT = 62.5e-6 / 3
GAMMA = 0.072
RHO = WATER["density"]


def gate(name, value, bound, ok):
    print(f"  {'PASS' if ok else 'FAIL'}  {name:58s} {value:+.5f}  ({bound})")
    return ok


def sample(inside, lo, hi, seed=0):
    """Particles 2 per cell along each axis, jittered within their lattice cells, where inside(x)."""
    s = DX / 2
    axes = [np.arange(l + 0.5 * s, h, s) for l, h in zip(lo, hi)]
    X = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    X += (np.random.default_rng(seed).random(X.shape) - 0.5) * s
    return X[inside(X)], s ** 3


def make(X, vp, n_grid, gravity, device, tension=True, walls_fn=None, theta=30.0, adhesion_k=None):
    solver = MPM_Simulator_WARP(10, device=device)
    pos = torch.tensor(X, dtype=torch.float32, device=device)
    vol = torch.full((len(X),), vp, dtype=torch.float32, device=device)
    solver.load_initial_data_from_torch(pos, vol, n_grid=n_grid, grid_lim=n_grid * DX, device=device)
    p = dict(WATER)
    p["g"] = [0.0, 0.0, -9.81 if gravity else 0.0]
    solver.set_parameters_dict(p, device=device)
    walls = walls_fn(solver) if walls_fn else []
    st = SurfaceTension(solver, GAMMA, RHO, walls=walls, contact_angle=theta, adhesion_k=adhesion_k,
                        device=device) if tension else None
    solver.add_bounding_box()
    return solver, walls, st


def extents(solver):
    x = solver.export_particle_x_to_torch().cpu().numpy().astype(np.float64)
    q = x - x.mean(0)
    return np.sqrt(5.0 * (q ** 2).mean(0))            # the semi-axes of a uniform ellipsoid


def drop(device):
    R, eps = 0.005, 0.15
    n_grid = 32
    c0 = np.full(3, 0.5 * n_grid * DX)
    a, cz = R * (1 + eps) ** -0.5, R * (1 + eps)
    X, vp = sample(lambda X: (((X - c0) / [a, a, cz]) ** 2).sum(1) < 1.0, c0 - 1.2 * cz, c0 + 1.2 * cz)
    R = (len(X) * vp * 3 / (4 * math.pi)) ** (1 / 3)
    solver, _, st = make(X, vp, n_grid, False, device)
    T_ray = 2 * math.pi / math.sqrt(8 * GAMMA / (RHO * R ** 3))
    print(f"[drop] {len(X)} particles, R {R * 1e3:.2f} mm; k {st.k:.3f}, gamma' {st.gamma_eff:.4f} N/m; "
          f"Rayleigh period {T_ray * 1e3:.1f} ms")
    every = 24
    n = int(round(2.2 * T_ray / DT))
    ts, zs = [], []
    for k in range(n):
        solver.p2g2p(k, DT, device=device)
        if k % every == 0:
            e = extents(solver)
            ts.append(solver.time)
            zs.append(e[2] - 0.5 * (e[0] + e[1]))
    ts, zs = np.array(ts), np.array(zs)
    s = zs                                            # oscillates about 0 (round)
    cross = [ts[i] - s[i] * (ts[i + 1] - ts[i]) / (s[i + 1] - s[i]) for i in range(len(s) - 1)
             if s[i] > 0 >= s[i + 1] or s[i] < 0 <= s[i + 1]]
    T = 2 * float(np.mean(np.diff(cross[:4]))) if len(cross) >= 3 else float("nan")
    i1 = int(np.searchsorted(ts, T_ray))
    amp0, amp1 = abs(s[0]), np.abs(s[max(i1 - 40, 0):i1 + 40]).max() if i1 < len(s) else 0.0
    print(f"[drop] crossings at {[round(float(c) * 1e3, 1) for c in cross[:5]]} ms; period {T * 1e3:.1f} ms; "
          f"deformation {amp0 * 1e3:.2f} mm -> {amp1 * 1e3:.2f} mm after one period")
    ok = gate("S1 period / Rayleigh's", T / T_ray, "in [0.85, 1.15]", 0.85 <= T / T_ray <= 1.15)
    ok &= gate("S2 amplitude after one period / initial", amp1 / amp0, "> 0.5", amp1 / amp0 > 0.5)
    return ok


def rest(device):
    R = 0.005
    n_grid = 32
    c0 = np.full(3, 0.5 * n_grid * DX)
    X, vp = sample(lambda X: (((X - c0) / R) ** 2).sum(1) < 1.0, c0 - 1.2 * R, c0 + 1.2 * R)
    R = (len(X) * vp * 3 / (4 * math.pi)) ** (1 / 3)
    solver, _, st = make(X, vp, n_grid, False, device)
    for k in range(int(round(0.3 / DT))):
        solver.p2g2p(k, DT, device=device)
    x = solver.export_particle_x_to_torch().cpu().numpy().astype(np.float64)
    v = np.linalg.norm(solver.export_particle_v_to_torch().cpu().numpy(), axis=1)
    J = np.linalg.det(solver.export_particle_F_to_torch().cpu().numpy().astype(np.float64).reshape(-1, 3, 3))
    e = extents(solver)
    r = np.linalg.norm(x - x.mean(0), axis=1)
    Jin = J[r < 0.5 * R].mean()
    p = WATER["bulk_modulus"] / WATER["fluid_gamma"] * (Jin ** -WATER["fluid_gamma"] - 1.0)
    print(f"[rest] p99 speed {np.percentile(v, 99) * 100:.2f} cm/s; extents {np.round(e * 1e3, 3)} mm; "
          f"inner pressure {p:.1f} Pa vs Laplace 2 gamma / R = {2 * GAMMA / R:.1f} Pa")
    ok = gate("R1 still (99th pct speed, m/s)", np.percentile(v, 99), "< 0.02", np.percentile(v, 99) < 0.02)
    asp = e[2] / (0.5 * (e[0] + e[1])) - 1.0
    ok &= gate("R2 round (z extent / x extent - 1)", asp, "|.| < 0.03", abs(asp) < 0.03)
    return ok


CUP = dict(r=0.0123, H=0.04, depth=0.02, n_grid=48)


def settle_cup(device, tension, theta=30.0, adhesion_k=None, seconds=0.8):
    """The pipette tube's size of glass cup holding 20 mm of water, settled under gravity."""
    r, H, depth, n_grid = CUP["r"], CUP["H"], CUP["depth"], CUP["n_grid"]
    c0 = np.array([0.5 * n_grid * DX, 0.5 * n_grid * DX, 4 * DX])
    X, vp = sample(lambda X: (np.hypot(X[:, 0] - c0[0], X[:, 1] - c0[1]) < r - DX) & (X[:, 2] > c0[2] + DX)
                   & (X[:, 2] < c0[2] + DX + depth), c0 - [r, r, 0], c0 + [r, r, depth + 2 * DX])
    solver, walls, st = make(X, vp, n_grid, True, device, tension=tension, theta=theta, adhesion_k=adhesion_k,
                             walls_fn=lambda s: [ShellCollider(s, "cup", (r, H), 2 * DX, pose=(c0, np.eye(3)),
                                                               device=device)])
    for k in range(int(round(seconds / DT))):
        solver.p2g2p(k, DT, device=device)
    x = solver.export_particle_x_to_torch().cpu().numpy().astype(np.float64)
    v = np.linalg.norm(solver.export_particle_v_to_torch().cpu().numpy(), axis=1)
    J = np.linalg.det(solver.export_particle_F_to_torch().cpu().numpy().astype(np.float64).reshape(-1, 3, 3))
    q = x - c0
    rho = np.hypot(q[:, 0], q[:, 1])
    top = lambda m: float(np.percentile(q[m, 2], 97))            # the surface over a ring: 97th pct height
    centre = top(rho < 0.006)
    near = top((rho >= 0.010) & (rho < 0.0105))                  # 1.8 to 2.3 mm off the glass
    cav, sol = walls[0].cavity_sdf(x), walls[0].solid_sdf(x)
    return dict(x=x, vp=vp, J=J, st=st, centre=centre, near=near, v99=float(np.percentile(v, 99)),
                beyond=int(((cav > 0) & (sol > 0)).sum()))


def cup(device):
    """C1..C4 (the module's docstring)."""
    res = {key: settle_cup(device, tension=t, theta=th) for key, t, th in
           (("none", False, 30.0), ("90", True, 90.0), ("30", True, 30.0))}
    for key, r_ in res.items():
        print(f"[cup] {key:>4}: surface at the centre {r_['centre'] * 1e3:.2f} mm, 1.8-2.3 mm off the glass "
              f"{(r_['near'] - r_['centre']) * 1e3:+.2f} mm; p99 speed {r_['v99'] * 100:.2f} cm/s")
    q99 = res["30"]["v99"] / res["none"]["v99"]
    ok = gate("C1 99th pct speed, with / without tension", q99, "< 1.25", q99 < 1.25)
    flat = res["90"]["near"] - res["90"]["centre"]
    ok &= gate("C2 at 90 degrees the surface meets the glass flat (m)", flat, f"|.| < {0.4 * DX:.5f}",
               abs(flat) < 0.4 * DX)
    # at 30 degrees the meniscus holds gamma cos(theta) / (rho g) per length of glass (the force balance,
    # whatever its shape at two cells); the level it takes from the free surface measures it
    free = math.pi * (CUP["r"] - DX) ** 2
    held = (res["90"]["centre"] - res["30"]["centre"]) * free / (2 * math.pi * CUP["r"])
    theory = GAMMA * math.cos(math.radians(30.0)) / (RHO * 9.81)
    print(f"[cup] the 30 degree meniscus holds {held * 1e6:.2f} mm^2 per mm of glass (theory {theory * 1e6:.2f}); "
          f"it rises {(res['30']['near'] - res['30']['centre']) * 1e3:+.2f} mm 1.8-2.3 mm off the glass")
    ok &= gate("C3 meniscus at 30 degrees / gamma cos(theta) / (rho g)", held / theory, "in [0.7, 1.4]",
               0.7 <= held / theory <= 1.4)
    ok &= gate("C4 watertight at 30 degrees (particles beyond the wall)", res["30"]["beyond"], "== 0",
               res["30"]["beyond"] == 0)
    m50 = settle_cup(device, tension=True, theta=50.0, seconds=1.2)
    xs = (1.25e-3, 2.0e-3, 3.25e-3)
    rise, edge = meniscus(m50, xs)
    ly = laplace_young(30.0, xs)
    err = max(abs(a - b) for a, b in zip(rise, ly))
    print(f"[cup] model 50 degrees, water's edge at {edge * 1e3:.2f} mm: rise {[round(v * 1e3, 2) for v in rise]} mm at "
          f"{[x * 1e3 for x in xs]} mm from it; Laplace-Young for 30-degree glass {[round(v * 1e3, 2) for v in ly]}")
    ok &= gate("C5 50-degree meniscus vs Laplace-Young 30 degrees (m)", err, "< 0.0006", err < 6e-4)
    return ok


def laplace_young(theta, xs):
    """The meniscus at a flat vertical wall: its height at distances xs from the contact line."""
    from scipy.optimize import brentq
    lc = math.sqrt(GAMMA / (RHO * 9.81))
    h0 = lc * math.sqrt(2 * (1 - math.sin(math.radians(theta))))
    X = lambda h: lc * (math.acosh(2 * lc / h) - math.sqrt(4 - (h / lc) ** 2))
    return [brentq(lambda h: X(h) - X(h0) - x, 1e-9, h0) for x in xs]


def meniscus(res, xs, width=0.25e-3):
    """The settled surface (97th pct height) over 0.5 mm rings at distances xs from the water's edge (its
    outermost particles at mid depth), above the centre's height."""
    c0 = np.array([0.5 * CUP["n_grid"] * DX, 0.5 * CUP["n_grid"] * DX, 4 * DX])
    q = res["x"] - c0
    rho = np.hypot(q[:, 0], q[:, 1])
    edge = float(np.percentile(rho[(q[:, 2] > 0.004) & (q[:, 2] < 0.012)], 99.5))
    x = edge - rho
    return [float(np.percentile(q[np.abs(x - x0) < width, 2], 97)) - res["centre"] for x0 in xs], edge


def calibrate(device):
    """k_a: the glass's sum V psi per wetted area, water at rest in the cup with no adhesion (theta 180)."""
    r_ = settle_cup(device, tension=True, theta=180.0, seconds=0.6)
    st, x, J, vp = r_["st"], r_["x"], r_["J"], r_["vp"]
    psi = st.stored_adhesion(x)[0]
    area = math.pi * CUP["r"] ** 2 + 2 * math.pi * CUP["r"] * r_["centre"]
    k_a = float((vp * J * psi).sum() / area)
    print(f"[calibrate] k_a = {k_a * 1e3:.3f} mm = {k_a / DX:.3f} cells (surface_tension.ADHESION_K)")
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", choices=["drop", "rest", "cup", "calibrate"])
    ap.add_argument("--device", default="cuda:0")
    a = ap.parse_args()
    wp.init()
    ok = True
    for name, fn in (("drop", drop), ("rest", rest), ("cup", cup), ("calibrate", calibrate)):
        if a.only == name or (a.only is None and name != "calibrate"):
            print(f"== {name}")
            ok &= fn(a.device)
    print("ALL PASS" if ok else "SOME FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
