#!/usr/bin/env python
"""The water of the pipette sequence (tasks/daily_life/cell_culture) on the MPM solver.

    python tasks/daily_life/cell_culture/pour/run_pipette.py --t-start 61 --t-end 83 --volume 3.901e-5 \
        --save all --surface-tension 0.072 --contact-angle 50 --tube-contact-angle 90   # the pour
    python tasks/daily_life/cell_culture/pour/run_pipette.py --t-end 2 --out /tmp/pipette_test         # a short check

The pour (task pipette_pour, README.md here) is the first command: the 22 s
around the pour, every source frame saved, surface tension on. Without
--t-start it runs the whole 96.8 s from the water at rest.

The saved sequence (bomex250_guided_release_v6, tasks/daily_life/cell_culture/replay) is a
96.8 s robot run: the right hand mounts a tip on a pipette, dips it into a
large tube holding 40 mL of water and draws about 1 mL (24.5-27.5 s), the
left hand then lifts the tube, tilts it to 105 degrees over a BOMEX 250 mL
beaker and pours (about 70-77 s; the tube knocks the beaker, which rocks by
up to 16 degrees), and puts the tube back in its rack. The original run
coupled a spatial MPM for the tube's water and the pour with a reduced
(0-D) model of the tip's lumen and the small receiving tube. This runner
redoes the spatial part with our solver, the same split as the original:

- the bodies follow their recorded poses (replay/native_sources/scene.npz,
  30 samples per second of the native clock): a cubic spline through the
  positions and a rotation spline through the orientations, evaluated at
  every substep, drive three rigid shells (rigid_shell_ext.ShellCollider): the
  tube and the beaker as flat-floored cups, the tip as a solid capped cone
  (active 23.5-28.5 s, the only time it is near the water). Their
  dimensions are the collision geometry of the original model (scene.json);
  a wall thinner than two cells is thickened outward to two cells.
- the aspiration: the recorded volume the tip drew from the tube
  (event edd4231d, liquid__mpm_source_region_m3, 100 Hz, made monotone) is
  taken out of the water by retiring the particles nearest the tip's
  orifice (particle_selection = 1: they leave the transfers) as the record
  goes up. The tip's lumen, the dispensing into the small tube and its
  liquid stay the recorded reduced model, as in the original.
- the water: `run_mpm.WATER` (Tait, K = 4e5 Pa, gamma 7), 40 mL at rest in
  the tube at t = 0, 1.25 mm cells and 8 particles per cell (0.625 mm
  spacing, about 164k particles: the original had 165k); APIC transfers
  while the water stands, 80 % FLIP from 62 s on (the tube is lifted at
  62.5 s). dt = 62.5 us / 3 (the native clock's step over three), which
  keeps (c + v) dt below 0.35 cells.
- --surface-tension (off by default, as the original runs): water's surface
  energy (0.072 N/m) as a capillary stress on the grid
  (surface_tension.SurfaceTension, gated by check_tension.py) and the
  walls' adhesion: the beaker borosilicate glass at --contact-angle (50
  degrees in the model, the meniscus of 30-degree glass at these cells), the
  tube at --tube-contact-angle (90). With it, drop
  --hold-floor: the adhesion keeps the film on the floor, and the held floor
  nodes, which it keeps filling, pack the water into them. Without it the stream leaves the
  lip as a flat, holed ribbon and the pool's surface stays crinkled at the
  grid scale; the capillary length (2.7 mm) is about two cells. It costs
  about 45 % more per step.
- the grid is a box (not a cube) around everything the water can reach:
  the tube's swept volume, the beaker and the table under them; the table
  is a friction plane at z = 0.

Output (--out, default $SW_OUT/cell_culture/pour/run): particles/NNNN.npy, the live particles' positions in the
native world frame (float32) at source frame NNNN of the replay's clock (the
frames the 900-frame display uses, or all with --save all); shells.npz (the
colliders' dims and their poses at those frames); log.csv, one row per
source frame: the wall time of its substeps (synchronised, output excluded)
and the counts; run.json, the setup and the summary.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
import warp as wp
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from String_World import paths  # noqa: E402
from tasks.daily_life.cell_culture.pour.sampling import integration_step, sample_steps  # noqa: E402

# the pinned MPM solver and its extensions (surface tension, cup and cone colliders), extensions first
sys.path[:0] = [str(Path(paths.SOLVER) / "solvers" / "MPM" / "extensions"), str(Path(paths.SOLVER) / "solvers" / "MPM")]
from coupling import install_friction_plane  # noqa: E402
from mpm_solver_warp import MPM_Simulator_WARP  # noqa: E402
from rigid_shell_ext import ShellCollider  # noqa: E402
from run_mpm import WATER  # noqa: E402
from surface_tension import SurfaceTension  # noqa: E402

REPLAY = Path(os.environ.get("SW_CELL_CULTURE_REPLAY", HERE.parent / "replay"))
EVENT = HERE.parent / "experience" / "events" / \
    "event_edd4231d3211b2cafaa5f36b014975260a1a897dabd423f98a21d0508bf099c0.json"

# collision geometry of the original model, in each body's frame (scene.json
# parts): the inner floor's height above the body origin, the inner radius,
# the inner depth to the rim and the wall
TUBE = dict(floor=0.004, r=0.0123, H=0.100, t=0.002)       # large_tube: base, 16 walls, 16 rims
BEAKER = dict(floor=0.0035, r=0.03285, H=0.0915, t=0.00148)  # beaker (BOMEX 250 mL, 70 x 95 mm)
TIP = dict(z0=-0.0408, r0=0.00085, r1=0.00495, h=0.024)    # tip taper: orifice end, then the cone
V0 = 40.0e-6                                                # the tube's water (liquid__mpm_source_region_m3 at t = 0)
NATIVE_DT = 62.5e-6


class PoseTrack:
    """A body's recorded pose as a C2 function of time: (center, R) of the
    frame `T_body @ offset` (offset: a 4x4 in the body frame), in the solver's
    coordinates (native world minus `origin`). Evaluated in blocks of substeps
    and cached, since the colliders ask for three times per substep."""

    def __init__(self, times, T_body, offset, origin, dt, block=4096):
        T = T_body @ offset
        self.c = CubicSpline(times, T[:, :3, 3] - origin, axis=0)
        self.r = RotationSpline(times, Rotation.from_matrix(T[:, :3, :3]))
        self.t0, self.t1, self.dt, self.block = times[0], times[-1], dt, block
        self.cache = {}

    def _block(self, b):
        if b not in self.cache:
            if len(self.cache) > 3:
                self.cache.pop(next(iter(self.cache)))
            ts = np.clip((b * self.block + np.arange(self.block)) * self.dt, self.t0, self.t1)
            self.cache[b] = (self.c(ts), self.r(ts).as_matrix())
        return self.cache[b]

    def __call__(self, t):
        n = int(round(t / self.dt))
        c, R = self._block(n // self.block)
        k = n % self.block
        return c[k], R[k]

    def batch(self, ts):
        ts = np.clip(ts, self.t0, self.t1)
        return self.c(ts), self.r(ts).as_matrix()


def offset(z, R=None):
    T = np.eye(4)
    T[2, 3] = z
    return T


def aspiration_curve():
    """Cumulative volume (m3) the tip took out of the tube's water, against
    time: the recorded source-region volume's loss, made monotone (a 2 %
    backflow near the end is not put back) and capped at its final value."""
    e = json.loads(EVENT.read_text())
    t = np.asarray(e["physics"]["state_time_s"], dtype=np.float64)
    v = np.asarray(e["physics"]["channels"]["liquid__mpm_source_region_m3"]["values"], dtype=np.float64)
    removed = np.maximum.accumulate(np.maximum(V0 - v, 0.0))
    removed = np.minimum(removed, V0 - v[-1])
    return t, removed


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", default=paths.task_output(HERE, "run", create=False))
    p.add_argument("--dx", type=float, default=1.25e-3, help="grid cell (m)")
    p.add_argument("--per-cell", type=int, default=2, help="particles per cell along each axis")
    p.add_argument("--substeps", type=int, default=3, help="solver steps per native step (62.5 us)")
    p.add_argument("--t-end", type=float, default=None, help="stop at this time (default: the record's end)")
    p.add_argument("--t-start", type=float, default=0.0,
                   help="start the clock here with the water at rest in the tube (checks of a later window; "
                        "the tube stands still in its rack until 62.5 s)")
    p.add_argument("--volume", type=float, default=V0, help="the tube's water at the start (m3)")
    p.add_argument("--flip-from", type=float, default=62.0, help="switch APIC -> FLIP at this time")
    p.add_argument("--save", choices=["display", "all", "none"], default="display",
                   help="which source frames to write particles for")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--quarter-ticks", type=int, nargs=2, metavar=("FIRST", "LAST"),
                   help="Save extra samples between source frames, in units of a quarter frame")
    p.add_argument("--wall-tick", type=int, help="Keep every solver state from this quarter tick to the next")
    p.add_argument("--hold-floor", action="store_true",
                   help="the beaker's floor holds the water both ways (no air in the model keeps a thin "
                        "sheet down otherwise, and it hops off the floor after the jet's impact)")
    p.add_argument("--surface-tension", type=float, default=0.0,
                   help="the water's surface tension (N/m; water 0.072; 0: none, as before): "
                        "surface_tension.SurfaceTension, with the tube and the beaker as wetted glass")
    p.add_argument("--contact-angle", type=float, default=50.0,
                   help="the model's contact angle of water on the beaker's borosilicate glass (degrees). Glass "
                        "is about 30, but at 1.25 mm cells a film thinner than a cell costs too little surface "
                        "energy and at 30 one climbs 6 mm up the wall; at 50 the meniscus follows Laplace-Young's "
                        "for 30-degree glass (check_tension.py C5)")
    p.add_argument("--tube-contact-angle", type=float, default=90.0,
                   help="water on the large tube (degrees): a ribbed 50 mL centrifuge tube, polypropylene-like "
                        "(90-100); at glass's 30 the water poured over its lip runs down its outside")
    p.add_argument("--device", default="cuda:0")
    return p.parse_args()


def main():
    a = parse_args()
    wp.init()
    dev = a.device
    out = Path(a.out)
    (out / "particles").mkdir(parents=True, exist_ok=True)

    z = np.load(REPLAY / "native_sources" / "scene.npz")
    scene = json.loads((REPLAY / "native_sources" / "scene.json").read_text())
    times = z["time_s"].astype(np.float64)
    B = z["body_poses"].astype(np.float64)
    body = {name: B[:, i] for i, name in enumerate(scene["bodies"])}
    dx = a.dx
    dt = NATIVE_DT / a.substeps
    t_end = min(a.t_end if a.t_end is not None else times[-1], times[-1])

    # ---- the domain: everything the water can reach ------------------------
    t_wall = 2.0 * dx
    tube_t = max(TUBE["t"], t_wall)
    beaker_t = max(BEAKER["t"], t_wall)
    ang = np.linspace(0, 2 * np.pi, 32, endpoint=False)
    ring = np.c_[np.cos(ang), np.sin(ang)]
    Ro = TUBE["r"] + tube_t
    tube_pts = np.concatenate([np.c_[ring * Ro, np.full(32, zz)] for zz in np.linspace(0.0, TUBE["floor"] + TUBE["H"], 12)])
    Rb = BEAKER["r"] + beaker_t
    beaker_pts = np.concatenate([np.c_[ring * Rb, np.full(32, zz)] for zz in (0.0, BEAKER["floor"] + BEAKER["H"])])
    pts = []
    for T in body["large_tube"]:
        pts.append(tube_pts @ T[:3, :3].T + T[:3, 3])
    for T in body["beaker"][::10]:
        pts.append(beaker_pts @ T[:3, :3].T + T[:3, 3])
    pts = np.concatenate(pts)
    pad = 6.0 * dx
    lo = pts.min(0) - pad
    hi = pts.max(0) + pad
    lo[2] = min(lo[2], -pad)               # the table (z = 0) inside, with the bounding box's padding below it
    hi[2] += 0.02                          # head room over the tube's highest mouth
    origin = np.floor(lo / dx) * dx
    dims = np.ceil((hi - origin) / dx).astype(int) + 1
    print(f"[pipette] domain {np.round(origin, 4)} .. {np.round(origin + dims * dx, 4)} m: "
          f"grid {dims[0]} x {dims[1]} x {dims[2]} ({np.prod(dims) / 1e6:.2f}M nodes), dx {dx * 1e3:.2f} mm")

    tracks = {
        "large_tube": PoseTrack(times, body["large_tube"], offset(TUBE["floor"]), origin, dt),
        "beaker": PoseTrack(times, body["beaker"], offset(BEAKER["floor"]), origin, dt),
        "tip": PoseTrack(times, body["tip"], offset(TIP["z0"]), origin, dt),
    }

    # ---- the water: 40 mL standing in the tube -----------------------------
    spacing = dx / a.per_cell
    vp = spacing ** 3
    c0, R0 = tracks["large_tube"](a.t_start)
    if abs(R0[2, 2] - 1.0) > 1e-4:
        raise RuntimeError("the tube is expected upright at the start")
    n_r = int(np.ceil(TUBE["r"] / spacing)) + 1
    u = (np.arange(-n_r, n_r) + 0.5) * spacing
    gx, gy = np.meshgrid(u, u, indexing="ij")
    cols = np.c_[gx.ravel(), gy.ravel()]
    cols = cols[np.hypot(cols[:, 0], cols[:, 1]) < TUBE["r"]]
    layers = int(round(a.volume / (len(cols) * vp)))
    zz = (np.arange(layers) + 0.5) * spacing
    local = np.concatenate([np.c_[cols, np.full(len(cols), zl)] for zl in zz])
    rng = np.random.default_rng(a.seed)
    local += (rng.random(local.shape) - 0.5) * spacing          # stratified: one per lattice cell
    x0 = local @ R0.T + c0
    position = torch.tensor(x0, dtype=torch.float32, device=dev)
    volume = torch.full((len(x0),), vp, dtype=torch.float32, device=dev)
    n0 = len(x0)
    print(f"[pipette] water: {n0} particles ({n0 * vp * 1e6:.2f} mL), {layers} layers of {len(cols)} "
          f"({layers * spacing * 1e3:.1f} mm deep), spacing {spacing * 1e3:.3f} mm")

    solver = MPM_Simulator_WARP(10, device=dev)
    n_cube = int(dims.max())
    solver.load_initial_data_from_torch(position, volume, n_grid=n_cube, grid_lim=n_cube * dx, device=dev)
    # a box grid: the kernels run over grid_dim_*, so only the arrays change
    m, s = solver.mpm_model, solver.mpm_state
    m.grid_dim_x, m.grid_dim_y, m.grid_dim_z = int(dims[0]), int(dims[1]), int(dims[2])
    shape = (int(dims[0]), int(dims[1]), int(dims[2]))
    s.grid_m = wp.zeros(shape=shape, dtype=float, device=dev)
    s.grid_v_in = wp.zeros(shape=shape, dtype=wp.vec3, device=dev)
    s.grid_v_out = wp.zeros(shape=shape, dtype=wp.vec3, device=dev)
    params = dict(WATER)
    solver.set_parameters_dict(params, device=dev)
    m.flip = 0.0
    c_sound = (params["bulk_modulus"] / params["density"]) ** 0.5
    print(f"[pipette] water K {params['bulk_modulus']:.0e} Pa (c {c_sound:.0f} m/s), dt {dt:.4e} s: "
          f"c dt / dx = {c_sound * dt / dx:.2f}; APIC until {a.flip_from} s, then FLIP {params['flip']}")

    tube = ShellCollider(solver, "cup", (TUBE["r"], TUBE["H"]), tube_t, pose_fn=tracks["large_tube"], device=dev)
    beaker = ShellCollider(solver, "cup", (BEAKER["r"], BEAKER["H"]), beaker_t, pose_fn=tracks["beaker"],
                           hold_floor=a.hold_floor, device=dev)
    tip = ShellCollider(solver, "cone", (TIP["r0"], TIP["r1"], TIP["h"]), 0.0, pose_fn=tracks["tip"], device=dev)
    tip.param.start_time, tip.param.end_time = 23.5, 28.5
    install_friction_plane(solver, (0.0, 0.0, -origin[2]), (0.0, 0.0, 1.0), friction=0.3)
    solver.add_bounding_box()
    shells = {"large_tube": tube, "beaker": beaker, "tip": tip}
    tension = None
    if a.surface_tension > 0.0:
        tension = SurfaceTension(solver, a.surface_tension, params["density"], walls=[tube, beaker],
                                 contact_angle=[a.tube_contact_angle, a.contact_angle], per_cell=a.per_cell,
                                 device=dev)
        print(f"[pipette] surface tension {a.surface_tension} N/m (k {tension.k:.3f}, gamma' "
              f"{tension.gamma_eff:.4f}), contact angles: tube {a.tube_contact_angle:g}, beaker {a.contact_angle:g} degrees")

    # ---- the aspiration sink --------------------------------------------------
    asp_t, asp_v = aspiration_curve()
    x_t = wp.to_torch(s.particle_x)
    sel_t = wp.to_torch(s.particle_selection)
    removed = 0
    sink_radius = 4.0e-3
    deficit_log = []

    def sink(t):
        nonlocal removed
        target = int(np.interp(t, asp_t, asp_v) / vp)
        need = target - removed
        if need <= 0:
            return
        o, _ = tracks["tip"](t)
        wp.synchronize_device(dev)
        d2 = ((x_t - torch.tensor(o, dtype=torch.float32, device=x_t.device)) ** 2).sum(1)
        d2 = torch.where(sel_t != 0, torch.full_like(d2, float("inf")), d2)
        vals, idx = torch.topk(d2, need, largest=False)
        idx = idx[vals < sink_radius ** 2]
        if len(idx):
            sel_t[idx] = 1
            removed += int(len(idx))
        torch.cuda.synchronize()
        if len(idx) < need:
            deficit_log.append((t, need - int(len(idx))))

    # ---- which frames to write -----------------------------------------------
    frames = json.loads((REPLAY / "frames.json").read_text())
    display_src = sorted({f["source_frame"] for f in frames
                          if "Saved MPM water surface::0" in f["objects"]})
    if a.save == "all":
        save_set = set(range(len(times)))
    elif a.save == "display":
        save_set = set(display_src)
    else:
        save_set = set()
    step_of = np.rint(times / dt).astype(np.int64)        # native times are whole native steps
    n_end = int(round(t_end / dt))
    extra = sample_steps(step_of, *a.quarter_ticks) if a.quarter_ticks else {}
    samples = []
    if extra:
        (out / "subframes").mkdir(exist_ok=False)

    shell_poses = []

    def snapshot():
        wp.synchronize_device(dev)
        live = (sel_t == 0)
        x = x_t[live].detach().cpu().numpy().astype(np.float64) + origin
        return x.astype(np.float32)

    def write(k):
        np.save(out / "particles" / f"{k:04d}.npy", snapshot())
        shell_poses.append([k, times[k]] + [np.r_[sh.center + origin, sh.R.ravel()] for sh in shells.values()])

    log = open(out / "log.csv", "w")
    log.write("source_frame,t,steps,ms_per_step,live,removed,flip\n")
    run = dict(origin=origin.tolist(), dims=dims.tolist(), dx=dx, dt=dt, spacing=spacing, n_particles=n0,
               volume_ml=n0 * vp * 1e6, tube=TUBE, beaker=BEAKER, tip=TIP, wall=dict(tube=tube_t, beaker=beaker_t),
               water=params, flip_from=a.flip_from, t_start=a.t_start, t_end=t_end, saved=a.save, hold_floor=a.hold_floor,
               surface_tension=tension.describe() if tension else None)
    (out / "run.json").write_text(json.dumps(run, indent=1))

    k = int(np.searchsorted(times, a.t_start, side="right")) - 1 if a.t_start > 0 else 0
    n = int(step_of[k]) if a.t_start > 0 else 0
    if extra and (a.save != "all" or min(extra) <= n or max(extra) > n_end):
        raise ValueError("Quarter ticks require --save all and must be within the run")
    window = None
    if a.wall_tick is not None:
        if not extra or not a.quarter_ticks[0] <= a.wall_tick < a.quarter_ticks[1]:
            raise ValueError("--wall-tick and the following tick must be in the capture window")
        first = integration_step(step_of, a.wall_tick)
        last = integration_step(step_of, a.wall_tick+1)
        if first <= n or last > n_end or last <= first:
            raise ValueError("Wall check outside the run")
        window = np.lib.format.open_memmap(out / "wall.npy", mode="w+", dtype="<f4",
                                          shape=(last-first+1, n0, 3))
    solver.time = n * dt
    for sh in shells.values():               # the colliders' poses at the start time
        c_, R_ = sh.pose_at(solver.time)
        sh.set_pose(c_, R_)
    if k in save_set:
        write(k)
    flip_on = False
    wall_total, steps_total = 0.0, 0
    t_start = time.perf_counter()
    while k + 1 < len(times) and step_of[k + 1] <= n_end:
        k += 1
        n_target = int(step_of[k])
        wp.synchronize_device(dev)
        tic = time.perf_counter()
        steps = 0
        wall = 0.
        while n < n_target:
            t = n * dt
            if not flip_on and t >= a.flip_from:
                m.flip = params["flip"]
                flip_on = True
                print(f"[pipette] t = {t:.2f} s: transfers switch to FLIP {params['flip']}")
            if 24.0 <= t <= 28.5:
                sink(t)
            solver.p2g2p(n, dt, device=dev)
            n += 1
            steps += 1
            sample_wall = window is not None and first <= n <= last
            if (extra and n in extra) or sample_wall:
                wp.synchronize_device(dev)
                wall += time.perf_counter() - tic
                x_sample = snapshot()
                if sample_wall:
                    if x_sample.shape != (n0, 3):
                        raise ValueError("Particle IDs changed during the wall check")
                    window[n-first] = x_sample
                if n in extra:
                    frame, quarter = extra[n]
                    np.save(out / "subframes" / f"{frame:04d}_{quarter}.npy", x_sample)
                    samples.append(dict(frame=frame, quarter=quarter, step=n, time_s=n * dt))
                tic = time.perf_counter()
        wp.synchronize_device(dev)
        wall += time.perf_counter() - tic
        wall_total += wall
        steps_total += steps
        live = int((sel_t == 0).sum())
        log.write(f"{k},{times[k]:.6f},{steps},{1e3 * wall / max(steps, 1):.4f},{live},{removed},{int(flip_on)}\n")
        if k in save_set:
            write(k)
        if k % 150 == 0:
            log.flush()
            el = time.perf_counter() - t_start
            print(f"[pipette] t {times[k]:6.2f} s  frame {k}/{len(times) - 1}  {1e3 * wall_total / steps_total:.3f} ms/step  "
                  f"live {live}  removed {removed} ({removed * vp * 1e6:.3f} mL)  elapsed {el / 60:.1f} min", flush=True)
    log.close()
    if extra:
        if len(samples) != len(extra):
            raise ValueError("Did not reach all requested subframes")
        (out / "samples.json").write_text(json.dumps(samples, allow_nan=False, indent=2) + "\n")

    x = x_t[sel_t == 0].detach().cpu().numpy().astype(np.float64) + origin
    cav = beaker.cavity_sdf(x - origin)
    in_beaker = int((cav < 0).sum())
    cav_t = tube.cavity_sdf(x - origin)
    in_tube = int((cav_t < 0).sum())
    summary = dict(steps=steps_total, wall_s=wall_total, ms_per_step=1e3 * wall_total / max(steps_total, 1),
                   t_end=float(n * dt), removed_particles=removed, removed_ml=removed * vp * 1e6,
                   live=int(len(x)), in_beaker_ml=in_beaker * vp * 1e6, in_tube_ml=in_tube * vp * 1e6,
                   elsewhere_ml=(len(x) - in_beaker - in_tube) * vp * 1e6,
                   sink_deficit_events=len(deficit_log))
    if window is not None:
        if n < last:
            raise ValueError("Incomplete wall capture")
        window.flush()
        del window
        run["wall_window"] = dict(first_tick=a.wall_tick, first_step=first, last_step=last)
    run["summary"] = summary
    (out / "run.json").write_text(json.dumps(run, indent=1))
    names = list(shells)
    np.savez(out / "shells.npz", names=np.array(names),
             kinds=np.array([shells[n_].kind_name for n_ in names]),
             dims=np.array([shells[n_].dims for n_ in names]),
             thickness=np.array([shells[n_].thickness for n_ in names]),
             frames=np.array([p[0] for p in shell_poses], dtype=np.int64),
             times=np.array([p[1] for p in shell_poses]),
             poses=np.array([np.stack(p[2:]) for p in shell_poses]) if shell_poses else np.zeros((0, 3, 12)))
    print(f"[pipette] done: {json.dumps(summary)}")


if __name__ == "__main__":
    main()
