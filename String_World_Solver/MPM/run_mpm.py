#!/usr/bin/env python
"""Unified runner for the WARP MPM example scenes.

    uv run python run_mpm.py --list
    uv run python run_mpm.py sand
    uv run python run_mpm.py fluid
    uv run python run_mpm.py pour

A scene is one self-contained function `(solver, args)`: it loads the particles,
sets the material parameters, and adds the boundary conditions. Stepping and
writing frames are shared and driven by the command line. To add a scene, write a
function and decorate it with @scene("name", "description", **defaults), where
the defaults (n_grid, grid_lim, dt, substeps, frames) replace the command
line's for that scene unless the flag is given. A scene may return a callable
`hook(frame, out_dir)`; it runs after every saved frame (the pour scene writes
its shells' poses with it).
"""

import argparse
import os

import numpy as np
import torch
import warp as wp

from coupling import install_friction_plane
from engine_utils import save_data_at_frame
from mpm_solver_warp import MPM_Simulator_WARP
from rigid_shell import ShellCollider, rot_axis, smoothstep, tube_cavity_sdf_np

SCENES = {}


def scene(name, description, **defaults):
    """Register a scene under `name`.

    A scene is a function `(solver, args)` that sets everything up: it loads the
    particles (via load_cuboid or load_cylinder), sets the material parameters,
    and adds the boundary conditions. `defaults` are command-line defaults for
    this scene (n_grid, grid_lim, dt, substeps, frames); an explicit flag wins.
    """

    def register(setup):
        setup.description = description
        setup.defaults = defaults
        SCENES[name] = setup
        return setup

    return register


def load_cuboid(solver, args, center, half_size, per_cell=2):
    """Load particles filling an axis-aligned cuboid.

    Returns the particle spacing, so scene geometry that should track the
    sampling resolution -- a scored fracture band, say -- can key off it.
    """
    position, volume = lattice_cuboid(
        center,
        half_size,
        args.n_grid,
        args.grid_lim,
        args.device,
        per_cell=per_cell,
        jitter=args.jitter,
        seed=args.seed,
    )
    return _load(solver, args, position, volume, per_cell)


def load_cylinder(solver, args, center, radius, half_height, axis=2, per_cell=2):
    """Load particles filling a cylinder, `axis` being the axis it stands on."""
    position, volume = lattice_cylinder(
        center,
        radius,
        half_height,
        args.n_grid,
        args.grid_lim,
        args.device,
        axis=axis,
        per_cell=per_cell,
        jitter=args.jitter,
        seed=args.seed,
    )
    return _load(solver, args, position, volume, per_cell)


def _load(solver, args, position, volume, per_cell):
    solver.load_initial_data_from_torch(
        position,
        volume,
        n_grid=args.n_grid,
        grid_lim=args.grid_lim,
        device=args.device,
    )
    return args.grid_lim / args.n_grid / per_cell


def lattice_cuboid(
    center, half_size, n_grid, grid_lim, device, per_cell=2, jitter=1.0, seed=0
):
    """Fill an axis-aligned cuboid with a jittered particle lattice.

    Spacing follows the usual MPM convention of `per_cell` particles per grid cell
    along each axis; each particle carries the volume of its lattice cell.

    `jitter` is the fraction of a cell each particle is scattered within, so 1.0
    places every particle uniformly at random inside its own cell (stratified
    sampling) and 0.0 leaves a perfectly regular lattice. A regular lattice is a
    poor sample: every particle sits at the same offset within its grid cell, so
    they all get identical interpolation weights and the aliasing shows up as
    grid-aligned artefacts. Jittering stays inside the cuboid and keeps exactly
    one particle per cell, so the per-particle volume is still exact.
    """
    spacing = grid_lim / n_grid / per_cell
    axes = []
    for c, h in zip(center, half_size):
        count = max(int(round(2.0 * h / spacing)), 1)
        start = c - h + 0.5 * spacing
        axes.append(torch.arange(count, dtype=torch.float32, device=device) * spacing + start)
    lattice = torch.meshgrid(*axes, indexing="ij")
    position = torch.stack([axis.reshape(-1) for axis in lattice], dim=1)

    if jitter:
        generator = torch.Generator(device=device).manual_seed(seed)
        offset = torch.rand(
            position.shape, generator=generator, device=device, dtype=torch.float32
        )
        position = position + (offset - 0.5) * (jitter * spacing)

    position = position.contiguous()
    volume = torch.full((position.shape[0],), spacing**3, device=device)
    return position, volume


def lattice_cylinder(
    center, radius, half_height, n_grid, grid_lim, device,
    axis=2, per_cell=2, jitter=1.0, seed=0,
):
    """Fill a cylinder with a jittered particle lattice.

    Samples the enclosing box with lattice_cuboid and keeps what falls inside, so
    spacing, jitter and per-particle volume behave exactly as they do for a
    cuboid. The kept cells tile the cylinder, so the volumes still sum to its
    true volume to within one layer of cells at the curved surface.
    """
    half_size = [radius, radius, radius]
    half_size[axis] = half_height
    position, volume = lattice_cuboid(
        center, half_size, n_grid, grid_lim, device,
        per_cell=per_cell, jitter=jitter, seed=seed,
    )
    radial = [i for i in range(3) if i != axis]
    offset = position[:, radial] - torch.tensor(
        [center[i] for i in radial], dtype=torch.float32, device=device
    )
    inside = offset.square().sum(dim=1) <= radius**2
    return position[inside].contiguous(), volume[inside].contiguous()


def lattice_capsule(
    center, half_length, radius, n_grid, grid_lim, device,
    axis=0, z_squash=1.0, per_cell=2, jitter=1.0, seed=0,
):
    """Fill a capsule (cylinder of `half_length` along `axis` with
    hemispherical end caps, cross-section `radius`) with a jittered lattice.

    `z_squash` < 1 flattens the shape vertically (a loaf resting on a table
    rather than a perfectly round baguette). Samples the enclosing box with
    lattice_cuboid and keeps what falls inside the capsule SDF, so spacing,
    jitter and per-particle volume behave exactly as the other samplers.
    """
    half_size = [radius, radius, radius]
    half_size[axis] = half_length + radius
    if axis != 2:
        half_size[2] *= z_squash
    position, volume = lattice_cuboid(
        center, half_size, n_grid, grid_lim, device,
        per_cell=per_cell, jitter=jitter, seed=seed,
    )
    d = position - torch.tensor(center, dtype=torch.float32, device=device)
    if axis != 2:
        d[:, 2] = d[:, 2] / z_squash  # unsquash before the round SDF test
    t = d[:, axis].clamp(-half_length, half_length)
    d[:, axis] = d[:, axis] - t
    inside = d.square().sum(dim=1) <= radius**2
    return position[inside].contiguous(), volume[inside].contiguous()


def lattice_mound(
    center_xy, z_base, radius, height, n_grid, grid_lim, device,
    per_cell=2, jitter=1.0, seed=0,
):
    """Fill a mound -- the upper half of an ellipsoid of horizontal `radius`
    and vertical `height`, standing on the plane z = `z_base` -- with a
    jittered lattice: a heap of powder on a table. Samples the enclosing
    box with lattice_cuboid and keeps what falls inside, so spacing, jitter
    and per-particle volume behave exactly as the other samplers."""
    cx, cy = center_xy
    position, volume = lattice_cuboid(
        (cx, cy, z_base + 0.5 * height), (radius, radius, 0.5 * height),
        n_grid, grid_lim, device, per_cell=per_cell, jitter=jitter, seed=seed,
    )
    d = position - torch.tensor([cx, cy, z_base], dtype=torch.float32,
                                device=device)
    q = (d[:, 0] / radius) ** 2 + (d[:, 1] / radius) ** 2 + (d[:, 2] / height) ** 2
    inside = (q <= 1.0) & (d[:, 2] >= 0.0)
    return position[inside].contiguous(), volume[inside].contiguous()


def _value_noise_2d(x, y, cell, seed):
    """Deterministic 2-D value noise in [-1, 1] (torch), bilinear on a lattice."""
    qx, qy = x / cell, y / cell
    ix, iy = torch.floor(qx), torch.floor(qy)
    fx, fy = qx - ix, qy - iy
    fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)

    def h(ax, ay):
        n = (ax.long() * 73856093) ^ (ay.long() * 19349663) ^ (seed * 1013904223)
        n = (n * 2654435761) & 0xFFFFFFFF
        n = ((n ^ (n >> 13)) * 1274126177) & 0xFFFFFFFF
        return ((n ^ (n >> 16)) & 0xFFFF).float() / 65535.0 * 2.0 - 1.0

    v = ((1 - fx) * (1 - fy) * h(ix, iy) + fx * (1 - fy) * h(ix + 1, iy)
         + (1 - fx) * fy * h(ix, iy + 1) + fx * fy * h(ix + 1, iy + 1))
    return v


def drift_height(x, y, center_xy, axes, peak, angle_deg=0.0, power=1.3,
                 noise=0.3, noise_cell=0.06, seed=0):
    """Height field of a natural-looking snow drift (torch tensors in, out):
    an elliptical cone with straight-ish slopes (`power` ~1.3 is between a
    cone and a dome), rotated by `angle_deg`, with its radius modulated by
    low-frequency value noise (`noise` is the relative amplitude, cell the
    feature size) so the outline and the ridges are irregular -- a heap
    the wind left, not a shape anyone drew."""
    cx, cy = center_xy
    a, b = axes
    th = torch.tensor(float(np.radians(angle_deg)), dtype=torch.float32, device=x.device)
    dx, dy = x - cx, y - cy
    u = dx * torch.cos(th) + dy * torch.sin(th)
    v = -dx * torch.sin(th) + dy * torch.cos(th)
    r = torch.sqrt((u / a) ** 2 + (v / b) ** 2 + 1e-12)
    # irregular outline: the radius at which the drift ends varies with the
    # direction and position (two octaves)
    n = (_value_noise_2d(x, y, noise_cell, seed)
         + 0.5 * _value_noise_2d(x, y, 0.5 * noise_cell, seed + 7))
    r = r / (1.0 + noise * n)
    h = peak * torch.clamp(1.0 - r, min=0.0) ** power
    # a little surface texture, so the slopes are not perfectly smooth
    h = h * (1.0 + 0.08 * _value_noise_2d(x, y, 0.25 * noise_cell, seed + 3))
    return h


def drift_parts_height(x, y, parts, noise=0.25, noise_cell=0.06, seed=0):
    """Height field of a natural drift made of several heaps (torch in/out):
    the pointwise maximum of `drift_height` cones, each a dict with
    center, axes, peak and optionally angle_deg, power and base (a flat
    offset the cone stands on, e.g. a lobe sitting on an apron). An apron
    is a wide, low cone with power ~0.5 (flat top, soft edge)."""
    h = torch.zeros_like(x)
    for k, prt in enumerate(parts):
        hk = drift_height(x, y, prt["center"], prt["axes"], prt["peak"],
                          prt.get("angle_deg", 0.0), prt.get("power", 1.3),
                          noise, noise_cell, seed + 11 * k)
        base = prt.get("base", 0.0)
        hk = torch.where(hk > 0.0, hk + base, hk)
        h = torch.maximum(h, hk)
    return h


def _chunked_height(height_fn, position, chunk=1 << 21):
    """Evaluate the elementwise `height_fn(x, y)` over a lattice in chunks.
    The noise octaves build a dozen temporaries per point; over the ~280M
    lattice points of the mound drift's box at 6 particles per cell on a
    192^3 grid that exceeded a 24 GB GPU. Elementwise, so the result is the
    same (bit-identical on CUDA; the CPU backend's pow with a non-integer
    exponent can differ by a few ulp between chunk tails, far below the
    lattice's distance to the surface)."""
    out = torch.empty(position.shape[0], dtype=torch.float32, device=position.device)
    for s in range(0, position.shape[0], chunk):
        e = min(s + chunk, position.shape[0])
        out[s:e] = height_fn(position[s:e, 0], position[s:e, 1])
    return out


def lattice_drift_parts(parts, z_base, n_grid, grid_lim, device, noise=0.25,
                        noise_cell=0.06, per_cell=2, jitter=1.0, seed=0):
    """Fill a composite drift (see drift_parts_height) with a jittered
    lattice standing on z = `z_base`."""
    xs = [p["center"][0] for p in parts]; ys = [p["center"][1] for p in parts]
    ax = max(max(p["axes"]) for p in parts) * (1.0 + noise) * 1.3
    peak = max(p["peak"] + p.get("base", 0.0) for p in parts)
    cx, cy = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
    hx, hy = 0.5 * (max(xs) - min(xs)) + ax, 0.5 * (max(ys) - min(ys)) + ax
    position, volume = lattice_cuboid(
        (cx, cy, z_base + 0.5 * peak * 1.1), (hx, hy, 0.5 * peak * 1.1),
        n_grid, grid_lim, device, per_cell=per_cell, jitter=jitter, seed=seed,
    )
    h = _chunked_height(lambda x, y: drift_parts_height(x, y, parts, noise, noise_cell, seed),
                        position)
    inside = (position[:, 2] - z_base >= 0.0) & (position[:, 2] - z_base <= h)
    return position[inside].contiguous(), volume[inside].contiguous()


def load_mound(solver, args, center_xy, z_base, radius, height, per_cell=2):
    """Load particles filling a powder mound (see lattice_mound)."""
    position, volume = lattice_mound(
        center_xy, z_base, radius, height, args.n_grid, args.grid_lim,
        args.device, per_cell=per_cell, jitter=args.jitter, seed=args.seed,
    )
    return _load(solver, args, position, volume, per_cell)


@scene("sand", "Sand column collapsing onto a sticky floor")
def sand(solver, args):
    device = args.device
    # the same column the old sand_column.h5 sampling described:
    # radius 0.05, 0.24 tall, standing on the floor at z = 0.14
    load_cylinder(solver, args, center=(0.5, 0.5, 0.26), radius=0.05, half_height=0.12)

    solver.set_parameters_dict(
        {
            "E": 2000,
            "nu": 0.2,
            "material": "sand",
            "friction_angle": 35,
            "g": [0.0, 0.0, -4.0],
            "density": 200.0,
        },
        device=device,
    )
    solver.finalize_mu_lam_bulk(device=device)  # set mu and lambda from E and nu

    solver.add_surface_collider((0.0, 0.0, 0.13), (0.0, 0.0, 1.0), "sticky", 0.0)


WATER = {
    # the water material (mpm_utils.kirchoff_stress_water): Tait equation of
    # state with gamma 7 and an artificial bulk modulus of 4e5 Pa, i.e. a sound
    # speed of 20 m/s and a density error of rho v^2 / K = 1 % at 2 m/s; the
    # time step must keep (c + v) dt below about half a cell. Water's own
    # viscosity (1 mPa s) is far below the scheme's numerical viscosity but
    # costs nothing. No tension: a stretched fluid carries no pressure. The
    # grid-to-particle transfer is 80 % FLIP (mpm_utils.g2p): pure APIC loses
    # 15 % of a slosh's amplitude per half period at 5 mm cells and kills a
    # jet's ripples within a tenth of a second (the pool reads as jelly); FLIP
    # 0.8 loses 5 % and keeps the ripples, at the price of particle-level
    # velocity jitter that the grid never sees (about 0.1 m/s at the 99th
    # percentile in a pool that has been shaken) and a pool about 2 % looser.
    # Higher shares grow that jitter (0.9: 0.9 m/s; 0.99 blew up). --flip
    # overrides; check_water.py runs with APIC unless told otherwise.
    "material": "water",
    "bulk_modulus": 4.0e5,
    "fluid_gamma": 7.0,
    "fluid_viscosity": 1.0e-3,
    "fluid_tension": 0,
    "fluid_bulk_alpha": 0.0,   # artificial bulk viscosity: available, not needed (it did not touch the jitter)
    "flip": 0.8,
    "density": 1000.0,
    "g": [0.0, 0.0, -9.81],
}


def water_params(args):
    params = dict(WATER)
    if getattr(args, "flip", None) is not None:
        params["flip"] = args.flip
    if getattr(args, "bulk_alpha", None) is not None:
        params["fluid_bulk_alpha"] = args.bulk_alpha
    return params


def water_report(tag, solver, args, n_particles):
    params = water_params(args)
    c = (params["bulk_modulus"] / params["density"]) ** 0.5
    dx = args.grid_lim / args.n_grid
    print(f"[{tag}] {n_particles} water particles, dx {dx * 1000:.2f} mm, "
          f"K {params['bulk_modulus']:.0e} Pa (c {c:.0f} m/s), dt {args.dt:.2e} s: "
          f"c dt / dx = {c * args.dt / dx:.2f}; FLIP {params['flip']:.2f}, bulk alpha {params['fluid_bulk_alpha']:.2f}")


@scene("fluid", "Water column collapsing inside an open box (dam break)",
       n_grid=100, grid_lim=1.0, dt=1.0 / 30.0 / 200, substeps=200, frames=60)
def fluid(solver, args):
    """A 10 cm radius, 24 cm tall column of water standing on the floor of a
    40 x 40 cm open box (floor at z = 0.13) collapses under gravity: 2 s at
    30 frames per second. A dam break: the front runs out at about
    2 sqrt(g h) and the water sloshes off the far walls."""
    device = args.device
    dx = args.grid_lim / args.n_grid
    load_cylinder(solver, args, center=(0.5, 0.5, 0.26), radius=0.05, half_height=0.12)
    solver.set_parameters_dict(water_params(args), device=device)
    # NOTE: no finalize_mu_lam_bulk() here. It recomputes bulk from E and nu,
    # which would overwrite the bulk_modulus set above with zero.
    water_report("fluid", solver, args, solver.n_particles)
    ShellCollider(solver, "box", (0.2, 0.2, 0.3), thickness=2.0 * dx,
                  pose=((0.5, 0.5, 0.13), np.eye(3)), device=device)
    solver.add_bounding_box()


@scene("pour", "Water poured from a test tube into a container holding water",
       n_grid=144, grid_lim=0.36, dt=1.0 / 30.0 / 800, substeps=800, frames=108)
def pour(solver, args):
    """An open container (inner 12 x 12 x 12 cm, floor 3 cm up) holds 4.5 cm
    of water. A test tube (inner radius 1.25 cm, a 9 cm cylinder over a
    hemispherical bottom, 6 cm of water) hangs upright above it, its bottom
    4.75 cm above the rim and its axis 2.5 cm past the centre. It stands
    still for 0.4 s, then turns about its mouth by 135 degrees over 1.6 s (a
    smoothstep in the angle) while the mouth descends: the body swings up and
    outward as it tilts, and the mouth comes down as far as keeps every part
    of the tube over the container 3 cm above the rim (`mouth_z`), to
    4.75 cm above the rim from 90 degrees on (soft minimum and maximum, so
    the mouth's speed is continuous). So the water leaves a mouth whose
    lip is 3.5 cm over the rim and falls 11-14 cm into the pool, and
    the 7.5 cm of wall above the pool keep the splash inside. The pool
    settles with APIC transfers and switches to the scene's FLIP share when
    the tube starts to move (see `WATER`). The tube holds there to the
    end, 3.6 s (108 frames at 30 fps). Both shells are slip walls at least two
    cells and 4 mm thick (`rigid_shell.ShellCollider`); their poses go to `shells.npz` in
    the output folder for `render_pour.py`. A friction plane at the
    container's outer bottom is the table. At setup the tube's outer surface
    is swept along the schedule against the container and the table (the
    clearance is printed; a collision is an error); at the last frame the
    run prints how much water lies outside the container.

    Grid 144^3 over 36 cm (2.5 mm cells, 8 particles per cell: 1.25 mm
    spacing, about 340k particles); water as in `WATER`; dt 1/24000 s keeps
    the sound speed (20 m/s) plus the fall speed below half a cell per step.
    The high-resolution run doubles the grid and halves the step:
    `--n-grid 288 --dt 2.0833e-5 --substeps 1600` (1.25 mm cells, 0.625 mm
    spacing, about 2.7M particles); `--per-cell 3` would put 27 per cell.
    """
    device = args.device
    dx = args.grid_lim / args.n_grid
    per_cell = args.per_cell or 2
    spacing = dx / per_cell
    t_wall = max(2.0 * dx, 0.004)
    cx = cy = 0.5 * args.grid_lim

    # the container and its pool (sampled flush with the walls; the lattice
    # keeps half a spacing off every face)
    hx = hy = 0.06
    H, floor_z, depth = 0.12, 0.03, 0.045
    rim = floor_z + H
    pos_pool, vol_pool = lattice_cuboid(
        (cx, cy, floor_z + 0.5 * depth), (hx, hy, 0.5 * depth),
        args.n_grid, args.grid_lim, device, per_cell=per_cell, jitter=args.jitter, seed=args.seed)

    # the test tube: its mouth (the pivot) and its tilt schedule
    r, L, fill = 0.0125, 0.09, 0.06
    R_o = r + t_wall                 # outer radius
    body = L + r + t_wall            # mouth to the outer bottom
    px, py = cx + 0.025, cy
    reach = (hx + t_wall + R_o) - (px - cx)   # how far the body may swing in x before it clears the outer wall
    t0, t1, tilt = 0.4, 2.0, np.radians(135.0)

    def angle(t):
        return tilt * smoothstep((t - t0) / (t1 - t0))

    def mouth_z(theta, k=0.015):
        # the body hangs body cos(theta) below the mouth, swung sin(theta)
        # outward; the part of it still over the container (x within `reach`
        # of the pivot) must clear the rim by the outer radius and a margin.
        # The two rules meet at 31 degrees and the descent ends at 90; a hard
        # min and max there would jump the mouth's speed (0.10 to 0.39 m/s at
        # the first), and that kick sends a tongue of water up the tube and
        # out of the mouth. Soft min and max (scale k) keep the path C1.
        cot = np.cos(theta) / max(np.sin(theta), 1e-9)
        drop = -k * np.logaddexp(-body * np.cos(theta) / k, -reach * cot / k)   # soft min
        return rim + R_o + 0.03 + k * np.logaddexp(0.0, drop / k)              # soft max(0, drop)

    def tube_pose(t):
        # about -y: the body swings up toward +x, the mouth turns to face
        # down and toward the container's centre
        th = angle(t)
        return np.array([px, py, mouth_z(th)]), rot_axis((0.0, -1.0, 0.0), th)

    # the tube's water: a lattice over the column's box, kept where it lies
    # inside the cavity by half a cell (the tube is upright at t = 0)
    pivot0 = tube_pose(0.0)[0]
    z_low = pivot0[2] - L - r
    pos_tube, vol_tube = lattice_cuboid(
        (px, py, z_low + 0.5 * fill), (r, r, 0.5 * fill),
        args.n_grid, args.grid_lim, device, per_cell=per_cell, jitter=args.jitter, seed=args.seed + 1)
    q = pos_tube.cpu().numpy().astype(np.float64) - pivot0
    keep = torch.from_numpy(tube_cavity_sdf_np(q, r, L) < -0.5 * dx).to(pos_tube.device)
    pos_tube, vol_tube = pos_tube[keep].contiguous(), vol_tube[keep].contiguous()

    _load(solver, args, torch.cat([pos_pool, pos_tube]), torch.cat([vol_pool, vol_tube]), per_cell)
    params = water_params(args)
    solver.set_parameters_dict(params, device=device)
    water_report("pour", solver, args, solver.n_particles)
    # the pool settles from its lattice with APIC transfers (the settling
    # transient would otherwise live on as swirl under FLIP); the scene's FLIP
    # share takes over when the tube starts to move
    flip_frame = int(round(t0 / (args.dt * args.substeps)))
    solver.mpm_model.flip = 0.0
    print(f"[pour] pool {len(pos_pool)} particles ({len(pos_pool) * spacing ** 3 * 1e6:.0f} cm3), "
          f"tube {len(pos_tube)} ({len(pos_tube) * spacing ** 3 * 1e6:.0f} cm3); walls {t_wall * 1000:.1f} mm")

    box = ShellCollider(solver, "box", (hx, hy, H), t_wall, pose=((cx, cy, floor_z), np.eye(3)),
                        device=device)
    tube = ShellCollider(solver, "tube", (r, L), t_wall, pose_fn=tube_pose, device=device)
    table_z = floor_z - t_wall
    install_friction_plane(solver, (0.0, 0.0, table_z), (0.0, 0.0, 1.0), friction=0.3)
    solver.add_bounding_box()

    # sweep the tube's outer surface along the schedule: it must clear the
    # container's wall and the table at every moment
    ang = np.linspace(0.0, 2.0 * np.pi, 24, endpoint=False)
    ring = np.stack([np.cos(ang), np.sin(ang)], axis=1) * R_o
    zs = np.arange(-L, 1e-9, 0.005)
    cyl = np.concatenate([np.column_stack([ring, np.full(len(ring), z)]) for z in zs])
    el = np.linspace(-np.pi / 2, 0.0, 6)
    hemi = np.concatenate([np.column_stack([ring * np.cos(e), np.full(len(ring), -L + R_o * np.sin(e))])
                           for e in el])
    surf = np.concatenate([cyl, hemi])
    t_end = args.frames * args.dt * args.substeps
    clear_box, clear_table = np.inf, np.inf
    for t in np.linspace(0.0, t_end, 361):
        c, R = tube_pose(t)
        w = surf @ R.T + c
        clear_box = min(clear_box, float(box.solid_sdf(w).min()))
        clear_table = min(clear_table, float(w[:, 2].min() - table_z))
    print(f"[pour] tube clearance over the motion: container {1000 * clear_box:.1f} mm, "
          f"table {1000 * clear_table:.1f} mm; mouth from {100 * pivot0[2]:.1f} cm down to "
          f"{100 * mouth_z(np.pi / 2):.1f} cm (rim {100 * rim:.1f} cm)")
    if clear_box <= 0.0 or clear_table <= 0.0:
        raise RuntimeError("the tube's motion runs into the container or the table")

    shells, poses = [box, tube], []
    n_pool = len(pos_pool)

    def on_save(frame, out_dir):
        if frame == flip_frame and params["flip"] > 0.0:
            solver.mpm_model.flip = params["flip"]
            print(f"[pour] frame {frame} (t = {solver.time:.2f} s): transfers switch from APIC to FLIP {params['flip']:.2f}")
        poses.append(np.array([np.concatenate([[solver.time], s.center, s.R.reshape(-1)])
                               for s in shells]))
        np.savez(os.path.join(out_dir, "shells.npz"),
                 kinds=np.array([s.kind_name for s in shells]),
                 dims=np.array([s.dims for s in shells]),
                 thickness=np.array([s.thickness for s in shells]),
                 poses=np.array(poses),          # (frames, shells, 1 + 3 + 9): t, center, R
                 n_pool=n_pool, n_tube=len(pos_tube), spacing=spacing, dx=dx,
                 pivot_xy=np.array([px, py]), schedule=np.array([t0, t1, tilt]))
        if frame == args.frames:
            x = solver.export_particle_x_to_torch().cpu().numpy().astype(np.float64)
            cav, sol = box.cavity_sdf(x), box.solid_sdf(x)
            outside = (cav > 0) & (sol > 0)
            in_wall = (cav > 0) & (sol < 0)
            v_out = outside.sum() * spacing ** 3 * 1e6
            print(f"[pour] at the end: {outside.sum()} particles ({v_out:.2f} cm3) lie outside the container "
                  f"({outside[n_pool:].sum()} of the tube's {len(pos_tube)}, {outside[:n_pool].sum()} of the pool's), "
                  f"{in_wall.sum()} sit inside its wall (max {1000 * cav[in_wall].max() if in_wall.any() else 0:.1f} mm deep)")

    return on_save


@scene("bread", "Loaf of bread held at both ends and snapped in two")
def bread(solver, args):
    device = args.device

    # -- the loaf ---------------------------------------------------------
    half_size = (0.16, 0.06, 0.05)  # a 0.32 x 0.12 x 0.10 loaf
    floor_height = 0.15

    # How high the hands hold the loaf above the table. Keep it small: crumbs
    # then land where they break off, instead of drifting down through the whole
    # frame. The floor zeroes the grid nodes beneath it and the interpolation
    # stencil is 1.5 cells wide either way, so any closer than that and the table
    # grabs the underside of the loaf and drags it as the halves are pulled
    # apart -- hence the grid-dependent floor on the gap.
    dx = args.grid_lim / args.n_grid
    clearance = max(0.015, 1.5 * dx)
    center = (0.5, 0.5, floor_height + clearance + half_size[2])

    # -- the hands --------------------------------------------------------
    grip_half_length = 0.05  # how much of each end they hold
    grip_margin = 0.01  # ... plus this much, kept undamageable, so the hands
    #                     cannot crush the loaf to crumbs where they hold it
    grip_yield = 1e9  # unbreakable, but finite so damage stats stay readable
    pull_speed = 0.2  # each hand moves outwards at this speed
    pull_time = 0.3  # ... for this long, then holds still. They never let go.

    # -- how it fails -----------------------------------------------------
    body_yield = 5000.0  # yield stress of the loaf: high enough it never yields
    score_yield = 25.0  # ... and inside the scored band across the middle
    score_layers = 0.3  # half-width of that band, in particle spacings
    softening = 10000.0  # how fast a yielding particle loses its strength

    spacing = load_cuboid(solver, args, center, half_size)
    score_half_width = score_layers * spacing

    solver.set_parameters_dict(
        {
            "E": 4000,
            "nu": 0.3,
            # "plasticine" is the one material that runs the von Mises return
            # mapping *with damage*: once a particle has yielded enough its yield
            # stress reaches zero, mu and lam are zeroed, and it stops carrying
            # any stress at all. That is what lets the loaf come apart.
            "material": "plasticine",
            "yield_stress": body_yield,
            "softening": softening,
            # real gravity, not the gentler -4 the other scenes use: it pulls
            # the crumbs out of the gap and onto the table instead of leaving
            # them hanging between the halves for the rest of the run.
            "g": [0.0, 0.0, -9.8],
            "density": 450.0,
        },
        device=device,
    )
    solver.finalize_mu_lam_bulk(device=device)

    cx, cy, cz = center
    grip_offset = half_size[0] - grip_half_length

    # Per-particle yield stress. set_parameters_dict can only set it uniformly,
    # so build the profile here and swap the whole array in -- Warp re-packs the
    # struct at every launch, so no kernel of our own is needed. This has to come
    # after set_parameters_dict, which would otherwise flatten it back out.
    x = solver.export_particle_x_to_torch()[:, 0].detach().cpu().numpy()
    offset = np.abs(x - cx)

    # Score the loaf across the middle: a band that is fully weak out to
    # score_half_width, then ramps back to full strength. A flat-bottomed band
    # rather than a bell curve, so that how *weak* the score is and how *wide* it
    # is stay independent -- with a bell curve, raising body_yield silently
    # narrows the weak band until only a handful of particles can fail.
    #
    # The band is measured in particle spacings, not world units, so it stays
    # about one particle layer thick at any --n-grid. Every particle in it ends
    # up as a loose crumb, so a wider band is simply more debris. The large
    # `softening` matters just as much: it is what makes the band fail brittly at
    # ~0.2% plastic strain. With a small one the band yields and *flows* first,
    # drawing out into a long taffy-like neck that then rains down as dust.
    ramp = np.clip((offset - score_half_width) / (2.0 * score_half_width), 0.0, 1.0)
    yield_stress = score_yield + (body_yield - score_yield) * ramp

    # Where the hands hold, make the bread undamageable, so it cannot crumble
    # away in the grip.
    held = np.abs(offset - grip_offset) < grip_half_length + grip_margin
    yield_stress = np.where(held, grip_yield, yield_stress)

    solver.mpm_model.yield_stress = wp.from_numpy(
        yield_stress.astype(np.float32), dtype=float, device=device
    )

    # Two hands, one on each end, pulling outwards along x.
    #
    # These have to be *grid* constraints, not the particle-level
    # enforce_particle_velocity_translation. That one only rewrites particle
    # velocities before p2g, and g2p then overwrites them straight back from the
    # grid -- which has already had gravity added -- so it cannot actually hold
    # anything up. set_velocity_on_cuboid stamps the grid after gravity, and the
    # box translates with its own velocity, so the hands really do keep their
    # grip and stay level.
    grip_size = [grip_half_length, half_size[1] + 0.02, half_size[2] + 0.02]
    pull_distance = pull_speed * pull_time
    for side in (-1.0, 1.0):
        # pull outwards ...
        solver.set_velocity_on_cuboid(
            point=[cx + side * grip_offset, cy, cz],
            size=grip_size,
            velocity=[side * pull_speed, 0.0, 0.0],
            start_time=0.0,
            end_time=pull_time,
        )
        # ... then hold the half still, indefinitely, where the hand stopped.
        # Without this second grip the hands would let go at pull_time and both
        # halves would drop on the table.
        solver.set_velocity_on_cuboid(
            point=[cx + side * (grip_offset + pull_distance), cy, cz],
            size=grip_size,
            velocity=[0.0, 0.0, 0.0],
            start_time=pull_time,
            end_time=999.0,
        )

    # The table for the crumbs to land on, plus a catch-all that keeps a long run
    # on the grid.
    solver.add_surface_collider(
        (0.0, 0.0, floor_height), (0.0, 0.0, 1.0), "sticky", 0.0
    )
    solver.add_bounding_box()


@scene("snow", "Powder snow mound pressed by a plate: the dent stays (hardening)")
def snow(solver, args):
    """Stomakhin snow. A mound of loose powder on a sticky floor; a flat
    kinematic plate descends into its middle, compacting the snow beneath
    it (Jp drops, the material hardens by exp(xi (1 - Jp))), then lifts
    away. Compacted snow keeps the dent and the hardened plug stays put;
    the untouched rim stays powder. The same model, driven by the hand
    boundary instead of a plate, is what run_snowball.py uses."""
    device = args.device
    floor_z = 0.15
    radius, height = 0.10, 0.06
    load_mound(solver, args, (0.5, 0.5), floor_z, radius, height)
    solver.set_parameters_dict(
        {
            "material": "snow",
            "E": 3.0e4,          # softer than the paper's 1.4e5: loose powder
            "nu": 0.2,
            "theta_c": 1.5e-2,   # low critical compression = powdery
            "theta_s": 7.5e-3,   # the paper's; smaller and a squeeze extrudes instead of compacting
            "xi": 10.0,
            "hardening_max": 30.0,
            "density": 300.0,
            "g": [0.0, 0.0, -9.8],
            "grid_v_damping_scale": 0.9999,
        },
        device=device,
    )
    solver.finalize_mu_lam_bulk(device=device)

    # a 6 x 6 cm plate, 2 cm thick, pressing 3 cm into the mound at 6 cm/s,
    # dwelling, then rising clear at 10 cm/s
    plate_half = [0.03, 0.03, 0.01]
    z_top = floor_z + height + plate_half[2] + 0.005
    press_depth, v_down, v_up = 0.035, 0.06, 0.10
    t_down = press_depth / v_down
    t_dwell = 0.3
    t_up = (press_depth + 0.04) / v_up
    solver.set_velocity_on_cuboid(
        point=[0.5, 0.5, z_top], size=plate_half, velocity=[0.0, 0.0, -v_down],
        start_time=0.0, end_time=t_down)
    solver.set_velocity_on_cuboid(
        point=[0.5, 0.5, z_top - press_depth], size=plate_half,
        velocity=[0.0, 0.0, 0.0], start_time=t_down, end_time=t_down + t_dwell)
    solver.set_velocity_on_cuboid(
        point=[0.5, 0.5, z_top - press_depth], size=plate_half,
        velocity=[0.0, 0.0, v_up], start_time=t_down + t_dwell,
        end_time=t_down + t_dwell + t_up)
    solver.add_surface_collider((0.0, 0.0, floor_z), (0.0, 0.0, 1.0), "sticky", 0.0)
    solver.add_bounding_box()


def run(args):
    setup = SCENES[args.scene]

    # n_particles is fixed up when the scene loads its particles.
    # Note: the scene must set 'density'; mass is derived as density * volume.
    solver = MPM_Simulator_WARP(10, device=args.device)
    hook = setup(solver, args)

    out_dir = args.output or os.path.join("outputs", args.scene)

    def save(frame):
        save_data_at_frame(solver, out_dir, frame, save_to_ply=not args.no_ply)
        if callable(hook):
            hook(frame, out_dir)

    save(0)
    for frame in range(1, args.frames + 1):
        if frame == args.shift_at:
            # Extract the positions, change them, load them back, keep simulating.
            position = solver.export_particle_x_to_torch()
            position = position + torch.tensor(args.shift, device=position.device)
            solver.import_particle_x_from_torch(position)

        for _ in range(args.substeps):
            solver.p2g2p(frame, args.dt, device=args.device)
        save(frame)

    if args.profile:
        solver.print_time_profile()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "scene", nargs="?", choices=sorted(SCENES), help="which scene to simulate"
    )
    parser.add_argument(
        "--list", action="store_true", help="list the available scenes and exit"
    )

    sim = parser.add_argument_group("simulation")
    sim.add_argument("--frames", type=int, default=100, help="number of frames (100)")
    sim.add_argument("--dt", type=float, default=0.002, help="time step (0.002)")
    sim.add_argument("--substeps", type=int, default=1,
                     help="time steps per saved frame (1); stiff materials "
                     "such as snow need a small dt and many substeps per frame")
    sim.add_argument("--n-grid", type=int, default=100, help="grid resolution (100)")
    sim.add_argument("--grid-lim", type=float, default=1.0, help="domain extent (1.0)")
    sim.add_argument("--device", default="cuda:0", help="warp device (cuda:0)")
    sim.add_argument("--flip", type=float, default=None,
                     help="water scenes: FLIP share of the particle velocity update, 0 = APIC "
                          "(default: the scene's, 0.8)")
    sim.add_argument("--bulk-alpha", type=float, default=None,
                     help="water scenes: artificial bulk viscosity coefficient alpha (zeta = alpha sqrt(K rho) dx; "
                          "default: the scene's, 0)")

    particles = parser.add_argument_group("particles")
    particles.add_argument(
        "--jitter",
        type=float,
        default=1.0,
        help="for generated particles, fraction of a cell to scatter each one "
        "within; 0 gives a perfectly regular lattice (1.0)",
    )
    particles.add_argument(
        "--seed", type=int, default=0, help="seed for the particle jitter (0)"
    )
    particles.add_argument(
        "--per-cell", type=int, default=None,
        help="particles per grid cell along each axis for scenes that honour it (pour: "
        "default 2, i.e. 8 per cell; 3 gives 27)",
    )

    output = parser.add_argument_group("output")
    output.add_argument("--output", help="output directory (outputs/<scene>)")
    output.add_argument("--no-ply", action="store_true", help="do not write .ply files")
    output.add_argument(
        "--profile", action="store_true", help="print the per-kernel time profile"
    )

    demo = parser.add_argument_group("torch interop demo")
    demo.add_argument(
        "--shift-at",
        type=int,
        metavar="FRAME",
        help="at this frame, pull the positions into torch, translate them, and "
        "push them back (the standalone run_sand.py/run_fluid.py used 50)",
    )
    demo.add_argument(
        "--shift",
        type=float,
        nargs=3,
        default=[0.1, 0.0, 0.0],
        metavar=("X", "Y", "Z"),
        help="translation applied by --shift-at (0.1 0 0)",
    )

    debug = parser.add_argument_group("debug")
    debug.add_argument(
        "--verify-cuda",
        action="store_true",
        help="check for CUDA errors after every kernel launch (slow)",
    )

    pre, _ = parser.parse_known_args(argv)
    if pre.scene in SCENES and SCENES[pre.scene].defaults:
        parser.set_defaults(**SCENES[pre.scene].defaults)
    args = parser.parse_args(argv)
    if not args.list and args.scene is None:
        parser.error("a scene is required (use --list to see them)")
    return args


def main():
    args = parse_args()

    if args.list:
        width = max(len(name) for name in SCENES)
        for name, setup in sorted(SCENES.items()):
            print(f"  {name:<{width}}  {setup.description}")
        return

    wp.init()
    wp.config.verify_cuda = args.verify_cuda
    run(args)


if __name__ == "__main__":
    main()
