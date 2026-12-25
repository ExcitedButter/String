#!/usr/bin/env python
"""The coupled teaser (S4 §4 items 4-5) checked from its run: the coupled step's ledger, the air's ledger, the shell's
per-step stats, the console log, the frames' surfaces and the air's dumps.

    uv run --project tool/plane python tool/plane/check_teaser.py output/s4/teaser [--json F] [--baseline DIR]
    uv run --project tool/plane python tool/plane/check_teaser.py output/s4/teaser --watch     # a running run's health

The run is aero_run's of app/config/aero/teaser.json (`aero_run <scene> --output DIR [--frames N]`): resolved_config.json,
ledger.csv (the coupled step's ledger, one row per step: src/couple/ledger.h), air_ledger.csv (the air's own, one row
per committed step: src/air/air_ledger.h), stats.csv (the shell's step stats, one row per coupled step), surface_<n>.bgeo
at every frame (n = 0 the initial state, frame n at t = n dt), fluid<nnnn>.airdump every `dump_stride` frames, and the
console log (default <run>/aero_run.log; aero_run writes none itself: keep it with `... 2>&1 | tee <run>/aero_run.log`)
with run.txt (the wrapper's start, end, exit code and wall time) when present. The log is the penetration sweep's only
record (below): when the scene's sweep is on and the log is absent, the check refuses (exit 2, MissingInput) rather than
report no violation; likewise --baseline without the no-air run's check_throw.json. The full check's exit status is 0 when
the ledger's checks hold (mom_err on the converged steps, finite values, no leak away from the floor; with the frames also
the hand, the self-intersections and the floor gap) AND the log reports no penetration violation (`sweep_reports` 0: no
step of the log has a 'frame N: K pairs violate the minimum separation' line), 1 otherwise, 2 for a missing input; the
release's carry and the landing are reported, not judged.
S5 Task 1/3 (the stage): the scene's colliders after the hand are static (the left hand, the dryer, the table's top; their
points and triangles are checked at frame 0 against their OBJ files) and a plane that comes down on the table's top has landed
(`landing.landed_on` "table"; the floor's verdict holds when it slides off and lands there), and a frame in which the plane's
lowest vertex over the table's footprint is within FREE_FLOOR of its top is not free flight (check_throw.table_gap, no force
other than gravity is inferred from it), exactly as for the floor. The other S4 particulars (hand_meta.json's phases and links,
the thrust speed, the uniform masses) are the S4 throw's: a glide-throw run is read by check_throw.py and check_glide.py.
This worktree's runner writes no sheet.csv (S3's later runner does): the plane's centre of mass and velocity come from the
frames' surfaces (float32), every 5 ms. A run still being written is read up to its last complete row and frame.

The ledger (the coupled step): the steps and their sizes h (h0 unless the CFL step or the a-priori sheet bound binds; a
frame's end is reached by splitting the last 2 h0 or less into two equal steps, which are not counted as binding); the
sweeps per step (a histogram), the capped steps (no stop test passed within k_max), the redone and the flagged steps
(S3 §4.6), the ratio mom_err / mom_err_bound on the converged (not capped) steps (criterion: <= 1, S4 §4 item 4),
leak_sum_m3 (criterion: 0 away from the floor: a nonzero leak only while the plane's lowest vertex is within
LEAK_FLOOR_CELLS band cells of the floor), the flow-map phases (air_phase: at flowmap_stride 1 every step is phase 0),
the walls (n_walls, and the step-to-step change), the impulse J_norm as a force J_norm / h (its spikes: a step above
SPIKE_FACTOR times the median of the SPIKE_WINDOW steps around it), every value finite. The cost: the ledger's ms per
step by column (shell_ms: the shell's solves and commit with the penetration sweep; air_ms: the air's begin_step, warm
start and probe; robin_ms: the Robin solves; commit_ms: the air's commit; other: total_ms less the four, the ledger's
own bookkeeping, the snapshots and a redo's discarded attempts), per motion phase, per simulated second and in hours;
the wall time beside it (the outputs and the log included).

The air's ledger: the leaf cells, particles, band tiles and walls, the trace counters trace_no_predecessor and
trace_shared_face (S2 Task 17: 0 at every step that traces nothing, i.e. at flow-map phase 0, hence at every step at
flowmap_stride 1), the largest speed (the CFL step's), the hash load, the solves' residuals and the air's phase timers.

The frames (unless --no-geometry): the strip on its keys until t_r (< STRIP_TOL m; check_throw.keys_at); the centre of
mass (the rest mesh's lumped masses) and its velocity (x_n - x_(n-1)) / dt; the plane's attitude from the frame's best
rigid motion (Kabsch, check_creases.rigid_fit's) of the placed rest shape (whose nose is +x and whose up is +z): the
pitch (the nose's elevation, + up), the yaw (the nose's heading from +x toward +y) and the roll (the bank: the side axis'
elevation over the up axis'), and the deformation (the largest distance from that rigid motion); the release (the
plane's velocity at t_r, and the release window below); the hand against the plane (check_throw's exact distance less
the pair offset; criterion: >= 0 and no crossing), the plane's self-intersections (criterion: none), the floor gap of the
lowest vertex less the offset (criterion: never below 0) and the landing (landed: the first frame within xi + d_hat of
the floor, and never below the offset; reported beside it, not part of it: whether the plane is on the floor at the last
frame, the frames in contact after the first one and the largest bounce, and whether it is at rest at the end,
check_throw's rest window); the creases per motion phase (check_creases.analyse: the hold within 5 deg, the thrust
within 10 deg, no kink beyond; the other phases reported). The solver's own penetration sweep (the scene's
logging.debug_check_penetration) is read from the log ('frame N: K pairs violate the minimum separation', N the shell's
step counter = the coupled step), its only record in a coupled run: the sweep runs in the shell's commit, after the coupled
driver has copied the step's last solve's stats (src/couple/aero_simulator.cu, add_shell_stats; the stepper resets its
stats at every solve), so stats.csv's max_penetration is 0 at every coupled step whether the sweep ran or not.

The release window [t_r + 0.01, t_r + 0.1] s (S4 §4 item 3; the round-2 ruling 4; Task 5 review I2). The jet carries the
plane if it adds speed along its axis (+x): the verdict compares v_x at the window's end with the plane's own v_x at t_r
(a ballistic plane keeps it, gravity having no x component), carried when it exceeds it by more than CARRY_TOL; with
--baseline also with the no-air throw's v_x at the same time, and |v| with the no-air throw's (and the time from which it
stays below it). The speed |v| above the thrust speed is reported as the brief words it, "as worded (gravity
included)", and is no verdict on the jet: gravity alone raises a released plane's speed, and the no-air throw meets it on
every frame of the window. --frames A:B prints the frames A to B one row each (the centre of mass, v, the force other
than gravity m (a - g) from the centre of mass's central second difference, the attitude, the hand's gap, the floor gap,
and with --baseline the no-air throw's v_x and v_z at the same time).

The shell's Newton loop: the ledger keeps per-step sums over the step's solves (N Newton steps over O outer iterations;
each outer iteration's inner loop takes 1 to newton.inner_max_iters = cap steps, src/solver/stepper.cu
solve_subproblem). A step FORCES at least one capped inner loop when N > (cap - 1) O, and ALLOWS one when
N >= O + cap - 1; whether a single loop reached the cap is not recorded. The stop criteria of the round-2 ruling (more
than STOP_POCKETS pockets, or J_norm / h above STOP_J_N N, on STOP_RUN consecutive steps): the longest run of each and the
time the first run reaches STOP_RUN steps; the longest run of capped steps beside them.

The dumps: their count (frames / dump_stride + 1 expected) and sizes.

--watch reads only the ledgers, the log (<run>/aero_run.log or --log's) and the last two frames (the hourly check of a
running run): the steps, t, h, the redone, flagged and capped steps, the largest mom_err ratio, the finite check, the
sweep's reports in the log, the last frame's centre of mass and its speed. --split T compares the ledger before and after
the time T (the cost per column, the sweeps and capped steps, r_p and dv, the pockets, J / h and mom_tan / h, the walls'
motion, the shell's work) with r_p's, dv's and the pockets' history per 10 frames and the rank correlation of J / h with
the walls' motion (wall_move_cells, the change of the wall count). --ab RUN pairs this run's steps with RUN's (the same
scene without the penetration sweep) for the sweep's cost.
After the release the frames also give the force on the plane other than gravity, m (a - g) from the centre of mass's
second differences, at the frames where nothing touches it (the hand beyond check_throw's cutoff, the floor more than
FREE_FLOOR away; its noise on the shell-only throw, where it is 0, is about 0.01 mN). tool/plane/teaser_walls.py rebuilds a
frame's walls, pockets and per-wall impulses from its dump.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_creases as cc  # noqa: E402
import check_throw as ct  # noqa: E402
import panel_mesh as pm  # noqa: E402
from bake_hand import Proximity, edges_of  # noqa: E402
from bgeo import frames as run_frames, read_frame  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
THRUST_SPEED = 1.5         # m/s: the strip's speed at t_r (hand_meta.json; the shell-only throw's 1.5002)
STRIP_TOL = ct.STRIP_TOL   # m
SPIKE_FACTOR = 2.0         # a step's J_norm / h above this many times the median around it is a spike
SPIKE_WINDOW = 101         # steps: the median's window (one frame of 5 ms is 103 steps at h0)
FREE_FLOOR = 2e-3          # m: the plane in free flight when its lowest vertex is this far above the floor's offset (and
                           # the hand beyond check_throw's cutoff) at a frame and at both its neighbours
LEAK_FLOOR_CELLS = 4       # a nonzero leak is "at the floor" while the plane's lowest vertex is within this many band
                           # cells of the floor (the air's floor layer, the band's two cells and a pocket's cell)
WINDOW = (0.01, 0.1)       # s after t_r: the release window [t_r + 0.01, t_r + 0.1] (S4 §4 item 3; the round-2 ruling 4)
CARRY_TOL = 0.01           # m/s: carried along the jet when v_x at the window's end exceeds the reference by more
SPEED_RES = 1e-4           # m/s: a speed difference counted as above or below (the frames' float32 positions: ~1e-5 m/s)
STOP_POCKETS, STOP_J_N, STOP_RUN = 5, 5.0, 100   # the round-2 ruling's stop criteria: more than 5 pockets, or J_norm / h
                                                 # above 5 N, on 100 consecutive steps
COST_COLUMNS = ("shell_ms", "air_ms", "robin_ms", "commit_ms")
AIR_TIMERS = ("reseeding_ms", "particle_advection_ms", "adaptive_ms", "p2g_ms", "nfm_ms", "walls_ms", "components_ms",
              "robin_ms", "probe_ms", "commit_ms")


# ------------------------------------------------------------------------------------------------ reading
def read_table(path):
    """{column: float array} of a CSV with one header line (lines starting with '#' skipped; rows of the wrong length,
    such as the last line of a file being written, dropped)."""
    with open(path, errors="replace") as f:
        lines = [ln for ln in f.read().splitlines() if ln and not ln.startswith("#")]
    if not lines:
        return {}
    names = lines[0].split(",")
    rows = []
    for ln in lines[1:]:
        r = ln.split(",")
        if len(r) != len(names):
            continue
        try:
            rows.append([float(x) for x in r])
        except ValueError:
            continue
    A = np.array(rows, float).reshape(-1, len(names))
    return {k: A[:, i] for i, k in enumerate(names)}


def air_header(path):
    """The air ledger's settings, its comment lines '# key value' (src/air/air_ledger.h: floor_z, fine_level, dx_band, ...)."""
    out = {}
    if not os.path.isfile(path):
        return out
    with open(path, errors="replace") as f:
        for line in f:
            if not line.startswith("#"):
                break
            parts = line[1:].split()
            if len(parts) == 2:
                try:
                    out[parts[0]] = float(parts[1])
                except ValueError:
                    pass
    return out


def dx_band(run_dir, cfg):
    """The band's cell size (m): the air ledger's dx_band, else 0.125 m / 2^fine_level (a level-L cell of the box scene is
    0.125 / 2^L m: the floor's layer, one coarse_level cell, is 0.0625 m at coarse_level 1; src/air/README.md)."""
    h = air_header(os.path.join(run_dir, "air_ledger.csv"))
    if "dx_band" in h:
        return h["dx_band"]
    return 0.125 / (1 << int(cfg["air"]["scene"]["fine_level"]))


def table_len(T):
    return len(next(iter(T.values()))) if T else 0


def cut(T, n):
    return {k: v[:n] for k, v in T.items()}


def throw_meta_path(cfg):
    """The bake's record of the run's throw (S5 Task 4), found as check_throw does from the strip's key file that the plane's held region
    names: hand_meta.json for S4's plane_held_kf.npy, hand_meta_glide.json for the glide throw's plane_held_glide_kf.npy; None for a
    scene with no keyed strip or when the record is not beside the key file (the caller then takes S4's)."""
    try:
        keys = cfg["bodies"][0]["dirichlet"][0]["motion"]["file"]
    except (KeyError, IndexError, TypeError):
        return None
    path = ct.meta_path_for(keys)
    return path if os.path.isfile(path) else None


def motion_phases(t_end, meta_path=None):
    """The motion's phases with a duration (hand_meta.json, or the record `meta_path` names: the glide throw's hand_meta_glide.json,
    throw_meta_path), then 'after the motion' to the run's end."""
    out = [(name, a, b) for name, a, b in (ct.phases() if meta_path is None else ct.phases(meta_path))[:-1]]
    out.append(("after the motion", out[-1][2], max(t_end, out[-1][2])))
    return out


def phase_of(t, phases):
    """The phase index of each time t (a step's midpoint): the phase whose (t0, t1] holds it (t = 0 in the first)."""
    idx = np.full(len(t), len(phases) - 1)
    for k in range(len(phases) - 1, -1, -1):
        a, b = phases[k][1], phases[k][2]
        idx[(t > a) & (t <= b)] = k
    idx[t <= 0] = 0
    return idx


class MissingInput(RuntimeError):
    """A file the check needs is absent: the run's console log while the scene's penetration sweep is on (the sweep's only
    record), or the --baseline run's check_throw.json. The check refuses (main: exit 2) rather than pass on no evidence."""


def require_log(cfg, log_path):
    """Refuse a run whose penetration sweep is on (logging.debug_check_penetration) and whose console log is absent: the
    sweep reports only in that log, so without it 'no report' would be a pass on no evidence."""
    if cfg.get("logging", {}).get("debug_check_penetration") and not (log_path and os.path.isfile(log_path)):
        raise MissingInput(f"{log_path}: no such file. The scene's penetration sweep (logging.debug_check_penetration) "
                           "reports only in the run's console log, so there is no penetration evidence without it: keep the "
                           "log (aero_run <scene> --output DIR ... 2>&1 | tee output/DIR/aero_run.log) or name it with --log")


def require_baseline(baseline_dir):
    """Refuse a --baseline directory without its check_throw.json (check_throw.py --json writes it): the no-air throw's
    centre of mass per frame, which the comparison reads."""
    p = os.path.join(baseline_dir, "check_throw.json")
    if not os.path.isfile(p):
        raise MissingInput(f"{p}: no such file. --baseline compares with the no-air throw's centre of mass per frame from "
                           f"its check: run check_throw.py {baseline_dir} --json {p} first")


def log_violations(log_path):
    """{coupled step: pairs} from the log's 'frame N: K pairs violate the minimum separation' (N the shell's step
    counter: the coupled step), or from S7 Task 13 on 'frame N (step N): K pairs ...' (the step the ledger's 0-based index
    of the committed step, the same number); both forms are read."""
    out = {}
    if not log_path or not os.path.isfile(log_path):
        return out
    pat = re.compile(r"frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation")
    with open(log_path, errors="replace") as f:
        for line in f:
            m = pat.search(line)
            if m:
                out[int(m.group(1))] = int(m.group(2))
    return out


def log_counts(log_path):
    """The log's warning, error and fatal lines (spdlog's [warning], [error], [critical] and 'fatal'), and its size."""
    out = dict(path=log_path, bytes=None, warning=0, error=0, fatal=0, first_problems=[])
    if not log_path or not os.path.isfile(log_path):
        return out
    out["bytes"] = os.path.getsize(log_path)
    with open(log_path, errors="replace") as f:
        for line in f:
            kind = ("fatal" if "fatal" in line else "error" if "[error]" in line else
                    "warning" if "[warning]" in line or "[warn]" in line else None)
            if kind:
                out[kind] += 1
                if len(out["first_problems"]) < 10:
                    out["first_problems"].append(line.strip()[:300])
    return out


def run_info(run_dir):
    """run.txt (the wrapper's record) as a dict, and gpu.csv's samples summarised."""
    out = {}
    p = os.path.join(run_dir, "run.txt")
    if os.path.isfile(p):
        with open(p, errors="replace") as f:
            for line in f:
                k, _, v = line.partition(":")
                out[k.strip()] = v.strip()
    g = os.path.join(run_dir, "gpu.csv")
    if os.path.isfile(g):
        util, mem = [], []
        with open(g, errors="replace") as f:
            for line in f.read().splitlines()[1:]:
                parts = [x.strip() for x in line.split(",")]
                try:
                    util.append(float(parts[1].split()[0]))
                    mem.append(float(parts[2].split()[0]))
                except (IndexError, ValueError):
                    continue
        if util:
            out["gpu"] = dict(samples=len(util), util_mean=float(np.mean(util)), util_median=float(np.median(util)),
                              mem_mib_max=float(np.max(mem)), mem_mib_min=float(np.min(mem)))
    return out


def dumps(run_dir, dump_stride, frames_done):
    files = sorted(glob.glob(os.path.join(run_dir, "fluid*.airdump")))
    sizes = np.array([os.path.getsize(f) for f in files], float)
    expected = frames_done // dump_stride + 1 if dump_stride > 0 else 0
    return dict(count=len(files), expected=expected, bytes_total=float(sizes.sum()) if len(sizes) else 0.0,
                bytes_min=float(sizes.min()) if len(sizes) else None, bytes_max=float(sizes.max()) if len(sizes) else None,
                first=os.path.basename(files[0]) if files else None, last=os.path.basename(files[-1]) if files else None,
                sizes_mb={os.path.basename(f): round(s / 1e6, 2) for f, s in zip(files, sizes)})


# ------------------------------------------------------------------------------------------------ the ledgers
def frame_end_steps(t, h, dt):
    """The steps that end a frame or precede the frame's last step: the two equal steps a frame's end is reached by."""
    end = t + h
    k = np.round(end / dt)
    on_end = np.abs(end - k * dt) <= 1e-9 * np.maximum(end, dt)
    before = np.zeros_like(on_end)
    before[:-1] = on_end[1:] & (np.abs(h[:-1] - h[1:]) <= 1e-9 * h[1:].clip(1e-30))   # the summed clock's round-off
    return on_end | before


def ledger_stats(L, A, S, cfg, phases, dt, dxb=None):
    n = table_len(L)
    t, h = L["t"], L["h"]
    h0 = float(cfg["coupling"]["h0"])
    k_max = int(cfg["coupling"]["k_max"])
    fe = frame_end_steps(t, h, dt)
    short = (h < h0 * (1 - 1e-9)) & ~fe
    out = dict(steps=n, t_first=float(t[0]), t_end=float(t[-1] + h[-1]), h0=h0,
               h=dict(min=float(h.min()), median=float(np.median(h)), max=float(h.max()), at_h0=int((np.abs(h - h0) <= 1e-12).sum()),
                      frame_end_split=int(fe.sum()), shorter_than_h0_elsewhere=int(short.sum()),
                      shorter_first_t=float(t[short][0]) if short.any() else None,
                      shorter_min=float(h[short].min()) if short.any() else None))
    sw = L["sweeps"].astype(int)
    out["sweeps"] = dict(mean=float(sw.mean()), max=int(sw.max()),
                         histogram={int(k): int((sw == k).sum()) for k in range(0, max(k_max, int(sw.max())) + 1)})
    capped = L["capped"] > 0
    out["capped"] = int(capped.sum())
    # the stop test (src/couple/aero_simulator.cu): r_p and r_d <= eps_a + eps_r dv after a regular sweep; a capped step
    # exits after k_max sweeps above it. Its residuals over that threshold, and mom_err over the exchanged impulse (S3's
    # measure for capped steps, mom_err_rel)
    tol = float(cfg["coupling"]["eps_a"]) + float(cfg["coupling"]["eps_r"]) * L["dv"]
    over = np.maximum(L["r_p"], L["r_d"]) / tol
    out["capped_detail"] = dict(
        steps=int(capped.sum()),
        residual_over_threshold_median=float(np.median(over[capped])) if capped.any() else None,
        residual_over_threshold_max=float(over[capped].max()) if capped.any() else None,
        r_p_median=float(np.median(L["r_p"][capped])) if capped.any() else None,
        dv_median=float(np.median(L["dv"][capped])) if capped.any() else None,
        threshold_median=float(np.median(tol[capped])) if capped.any() else None,
        mom_err_rel_max=float(L["mom_err_rel"][capped].max()) if capped.any() else None,
        mom_err_rel_median=float(np.median(L["mom_err_rel"][capped])) if capped.any() else None,
        converged_residual_over_threshold_max=float(over[~capped & (L["sweeps"] > 0)].max())
        if (~capped & (L["sweeps"] > 0)).any() else None)
    out["flagged"] = int((L["flagged"] > 0).sum())
    out["redo"] = dict(total=int(L["redo"].sum()), steps=int((L["redo"] > 0).sum()),
                       first=[dict(step=int(L["step"][i]), t=float(t[i]), redo=int(L["redo"][i]))
                              for i in np.flatnonzero(L["redo"] > 0)[:10]])
    out["flagged_steps"] = [dict(step=int(L["step"][i]), t=float(t[i])) for i in np.flatnonzero(L["flagged"] > 0)[:10]]
    b = L["mom_err_bound"]
    ratio = np.where(b > 0, L["mom_err"] / np.where(b > 0, b, 1.0), np.where(L["mom_err"] > 0, np.inf, 0.0))
    conv = ~capped
    rc = ratio[conv]
    out["mom_err"] = dict(converged_steps=int(conv.sum()),
                          ratio_max=float(rc.max()) if len(rc) else None,
                          ratio_p99=float(np.percentile(rc, 99)) if len(rc) else None,
                          ratio_median=float(np.median(rc)) if len(rc) else None,
                          above_1=int((rc > 1).sum()),
                          at_max=dict(step=int(L["step"][conv][np.argmax(rc)]), t=float(t[conv][np.argmax(rc)]),
                                      mom_err=float(L["mom_err"][conv][np.argmax(rc)]),
                                      bound=float(b[conv][np.argmax(rc)])) if len(rc) else None,
                          capped_ratio_max=float(ratio[capped].max()) if capped.any() else None,
                          mom_err_max=float(L["mom_err"].max()), mom_err_rel_max=float(L["mom_err_rel"].max()))
    out["passed_mom_err"] = bool(len(rc) and rc.max() <= 1.0)
    leak = L["leak_sum_m3"]
    out["leak"] = dict(steps_nonzero=int((leak != 0).sum()), sum_max=float(np.abs(leak).max()),
                       total_m3=float(np.abs(leak).sum()), steps_with_pockets=int((L["n_pockets"] > 0).sum()),
                       nonzero_without_pockets=int(((leak != 0) & (L["n_pockets"] == 0)).sum()),
                       max_max=float(np.abs(L["leak_max_m3"]).max()), pockets_max=int(L["n_pockets"].max()),
                       components_max=int(L["n_components"].max()),
                       first_nonzero_t=float(t[leak != 0][0]) if (leak != 0).any() else None)
    out["air_phase"] = sorted({int(x) for x in np.unique(L["air_phase"])})
    w = L["n_walls"]
    dw = np.diff(w)
    out["walls"] = dict(min=int(w.min()), median=float(np.median(w)), max=int(w.max()), first=int(w[0]), last=int(w[-1]),
                        dmax=int(np.abs(dw).max()) if len(dw) else 0,
                        dmax_t=float(t[1:][np.argmax(np.abs(dw))]) if len(dw) else None)
    F = L["J_norm"] / h
    out["J"] = dict(force_median=float(np.median(F)), force_max=float(F.max()), force_max_t=float(t[np.argmax(F)]),
                    J_norm_max=float(L["J_norm"].max()))
    # spikes: F above SPIKE_FACTOR x the median of the window around the step
    half = SPIKE_WINDOW // 2
    if n > SPIKE_WINDOW:
        from numpy.lib.stride_tricks import sliding_window_view
        med = np.median(sliding_window_view(np.pad(F, half, mode="edge"), SPIKE_WINDOW), axis=1)
    else:
        med = np.full(n, np.median(F))
    spike = F > SPIKE_FACTOR * med
    order = np.argsort(-(F / np.where(med > 0, med, np.inf)) * spike)
    out["J"]["spikes"] = int(spike.sum())
    out["J"]["spikes_with_pockets"] = int((spike & (L["n_pockets"] > 0)).sum())
    out["pocket_steps"] = int((L["n_pockets"] > 0).sum())
    out["pocket_steps_capped"] = int(((L["n_pockets"] > 0) & capped).sum())
    out["J"]["spike_top"] = [dict(step=int(L["step"][i]), t=float(t[i]), force=float(F[i]), window_median=float(med[i]),
                                  ratio=float(F[i] / med[i]) if med[i] > 0 else None, n_walls=int(w[i]),
                                  d_walls=int(w[i] - w[i - 1]) if i else 0, sweeps=int(sw[i]),
                                  pockets=int(L["n_pockets"][i]), capped=int(L["capped"][i]))
                             for i in order[:12] if spike[i]]
    finite = {k: int((~np.isfinite(v)).sum()) for k, v in L.items()}
    out["nonfinite"] = {k: v for k, v in finite.items() if v}
    out["probe_steps"] = int((L["probe"] > 0).sum())
    out["m_a_trace"] = [float(L["m_a_trace"].min()), float(L["m_a_trace"].max())]
    out["shell"] = dict(solves_mean=float(L["shell_solves"].mean()), newton_mean=float(L["shell_newton"].mean()),
                        pcg_mean=float(L["shell_pcg_iters"].mean()), outer_mean=float(L["shell_outer_iters"].mean()))
    # the shell's Newton loop from the ledger's per-step sums: a step forces a capped inner loop when N > (cap - 1) O and
    # allows one when N >= O + cap - 1 (the docstring); per phase below
    cap = int(cfg.get("newton", {}).get("inner_max_iters", 8))
    out["newton"] = newton_loop(L, cap, np.ones(n, bool))
    out["newton"]["first_forcing_t"] = (float(t[newton_forcing(L, cap)][0]) if newton_forcing(L, cap).any() else None)
    # the stop criteria's runs (the round-2 ruling) and the capped steps' longest run
    cr_p = consecutive(L["n_pockets"] > STOP_POCKETS, t + h)
    cr_j = consecutive(L["J_norm"] / h > STOP_J_N, t + h)
    cr_c = consecutive(L["capped"] > 0, t + h)
    out["stop_criteria"] = dict(run=STOP_RUN, pockets_above=STOP_POCKETS, J_over_h_above_N=STOP_J_N,
                                pockets=cr_p, J_over_h=cr_j, capped=cr_c)
    out["poisson"] = dict(iters_mean=float(L["poisson_iters_mean"].mean()), iters_max=int(L["poisson_iters_max"].max()),
                          resid_max=float(L["poisson_resid_max"].max()), commit_iters_mean=float(L["commit_iters"].mean()))
    out["wall_move_cells_max"] = float(L["wall_move_cells"].max())
    # per phase: steps, sweeps, cost, walls, J
    mid = t + 0.5 * h
    ph = phase_of(mid, phases)
    tot = L["total_ms"]
    other = tot - sum(L[c] for c in COST_COLUMNS)
    rows = []
    for k, (name, a, bb) in enumerate(phases):
        s = ph == k
        if not s.any():
            continue
        dur = float(h[s].sum())
        r = dict(phase=name, t0=a, t1=min(bb, out["t_end"]), steps=int(s.sum()), sim_s=dur,
                 sweeps_mean=float(sw[s].mean()), sweeps_max=int(sw[s].max()), capped=int(capped[s].sum()),
                 redo=int(L["redo"][s].sum()), flagged=int((L["flagged"][s] > 0).sum()),
                 walls_min=int(w[s].min()), walls_max=int(w[s].max()), force_median=float(np.median(F[s])),
                 force_max=float(F[s].max()), spikes=int(spike[s].sum()),
                 mom_ratio_max=float(ratio[s & conv].max()) if (s & conv).any() else None,
                 total_ms_mean=float(tot[s].mean()), total_ms_median=float(np.median(tot[s])),
                 other_ms_mean=float(other[s].mean()), hours=float(tot[s].sum() / 3.6e6),
                 hours_per_sim_s=float(tot[s].sum() / 3.6e6 / dur) if dur > 0 else None,
                 shell_solves_mean=float(L["shell_solves"][s].mean()), shell_newton_mean=float(L["shell_newton"][s].mean()),
                 newton=newton_loop(L, cap, s))
        for c in COST_COLUMNS:
            r[c + "_mean"] = float(L[c][s].mean())
        rows.append(r)
    out["phases"] = rows
    # the trend: per block of `trend_frames` frames (5 for a run of 100 frames or less, else 25)
    n_frames = int(round(out["t_end"] / dt))
    tf = 5 if n_frames <= 100 else 25
    blk = np.floor((mid / dt) / tf).astype(int)
    trend = []
    cells = A["n_leaf_cells"] if table_len(A) == n else None
    for k in range(int(blk.max()) + 1):
        s_ = blk == k
        if not s_.any():
            continue
        r = dict(frames=[k * tf + 1, min((k + 1) * tf, n_frames)], steps=int(s_.sum()),
                 total_ms_mean=float(tot[s_].mean()), total_ms_median=float(np.median(tot[s_])),
                 sweeps_mean=float(sw[s_].mean()), capped_share=float(capped[s_].mean()),
                 pocket_steps=int((L["n_pockets"][s_] > 0).sum()), dv_median=float(np.median(L["dv"][s_])),
                 walls_median=float(np.median(w[s_])))
        for c in COST_COLUMNS:
            r[c + "_mean"] = float(L[c][s_].mean())
        if cells is not None:
            r["leaf_cells_mean"] = float(cells[s_].mean())
            r["max_speed_air"] = float(A["max_speed"][s_].max())
        trend.append(r)
    out["trend"] = dict(frames_per_block=tf, blocks=trend)
    # shell_ms = a + b x shell_solves (least squares): a the per-step part (the commit with the penetration sweep), b a
    # solve's; the sweep's cost is the difference of a between a run with it and one without
    Xs = np.c_[np.ones(n), L["shell_solves"]]
    (a_fit, b_fit), *_ = np.linalg.lstsq(Xs, L["shell_ms"], rcond=None)
    out["shell_fit"] = dict(per_step_ms=float(a_fit), per_solve_ms=float(b_fit))
    out["cost"] = dict(total_ms_mean=float(tot.mean()), total_ms_median=float(np.median(tot)),
                       total_ms_p95=float(np.percentile(tot, 95)), total_ms_max=float(tot.max()),
                       other_ms_mean=float(other.mean()),
                       hours=float(tot.sum() / 3.6e6), sim_s=float(h.sum()),
                       hours_per_sim_s=float(tot.sum() / 3.6e6 / h.sum()),
                       **{c + "_mean": float(L[c].mean()) for c in COST_COLUMNS},
                       **{c + "_share": float(L[c].sum() / tot.sum()) for c in COST_COLUMNS},
                       other_share=float(other.sum() / tot.sum()))
    # the air's ledger
    na = table_len(A)
    if na:
        air = dict(rows=na, leaf_cells=[int(A["n_leaf_cells"].min()), int(A["n_leaf_cells"].max())],
                   leaf_cells_last=int(A["n_leaf_cells"][-1]), particles_max=int(A["n_particles"].max()),
                   particles_last=int(A["n_particles"][-1]),
                   band_tiles=[int(A["n_band_tiles"].min()), int(A["n_band_tiles"].max())],
                   locked_tiles_max=int(A["n_locked_tiles"].max()),
                   walls_match_driver=bool(na == n and np.array_equal(A["n_walls"], w)),
                   trace_no_predecessor=dict(sum=int(A["trace_no_predecessor"].sum()), max=int(A["trace_no_predecessor"].max()),
                                             steps_nonzero=int((A["trace_no_predecessor"] > 0).sum())),
                   trace_shared_face=dict(sum=int(A["trace_shared_face"].sum()), max=int(A["trace_shared_face"].max()),
                                          steps_nonzero=int((A["trace_shared_face"] > 0).sum())),
                   phases=sorted({int(x) for x in np.unique(A["phase"])}),
                   max_speed=float(A["max_speed"].max()), max_speed_t=float(A["t"][np.argmax(A["max_speed"])]),
                   hash_load_max=float(A["hash_load_max"].max()), poisson_residual_max=float(A["poisson_residual"].max()),
                   pockets_max=int(A["n_pockets"].max()), solid_faces=[int(A["n_solid_faces"].min()), int(A["n_solid_faces"].max())],
                   particles_removed_at_walls=int(A["particles_removed_at_walls"].sum()),
                   faces_replaced_sl=int(A["faces_replaced_sl"].sum()), scatter_skips=int(A["scatter_skips"].sum()),
                   timers_mean={c: float(A[c].mean()) for c in AIR_TIMERS if c in A},
                   nonfinite={k: int((~np.isfinite(v)).sum()) for k, v in A.items() if (~np.isfinite(v)).any()})
        cfl = float(cfg["air"]["driver"]["cfl"])
        if dxb is None:
            dxb = 0.125 / (1 << int(cfg["air"]["scene"]["fine_level"]))
        air["dx_band"] = dxb
        air["dt_cfl_min_estimate"] = cfl * dxb / air["max_speed"] if air["max_speed"] > 0 else None
        # leaf cells per phase (their largest)
        tm = A["t"] + 0.5 * A["h"]
        pa = phase_of(tm, phases)
        air["per_phase"] = [dict(phase=phases[k][0], leaf_cells_max=int(A["n_leaf_cells"][pa == k].max()),
                                 particles_max=int(A["n_particles"][pa == k].max()),
                                 max_speed=float(A["max_speed"][pa == k].max()),
                                 nfm_ms_mean=float(A["nfm_ms"][pa == k].mean()),
                                 adaptive_ms_mean=float(A["adaptive_ms"][pa == k].mean()))
                            for k in range(len(phases)) if (pa == k).any()]
        out["air"] = air
    # the shell's stats
    if table_len(S):
        mp = S["max_penetration"]
        out["shell_stats"] = dict(rows=table_len(S), max_penetration_nonzero_steps=int((mp != 0).sum()),
                                  pairs_pt_max=int(S["pairs_pt"].max()), pairs_ee_max=int(S["pairs_ee"].max()),
                                  pairs_ph_max=int(S["pairs_ph"].max()),
                                  first_contact_t=float(t[np.flatnonzero((S["pairs_pt"] + S["pairs_ee"] + S["pairs_ph"]) > 0)[0]])
                                  if ((S["pairs_pt"] + S["pairs_ee"] + S["pairs_ph"]) > 0).any() and table_len(S) == n else None,
                                  hit_cap=int(S["hit_cap"].sum()), time_ms_mean=float(S["time_ms"].mean()),
                                  nonfinite={k: int((~np.isfinite(v)).sum()) for k, v in S.items() if (~np.isfinite(v)).any()})
    return out, dict(F=F, spike=spike, ratio=ratio)


def newton_forcing(L, cap):
    """The steps whose sums force a capped inner loop: N > (cap - 1) O."""
    return (L["shell_outer_iters"] > 0) & (L["shell_newton"] > (cap - 1) * L["shell_outer_iters"])


def newton_loop(L, cap, s):
    """The shell's Newton loop over the steps s: outer iterations and Newton steps per solve, Newton steps per outer
    iteration (over the steps and the largest of one step), and the steps whose sums force or allow a capped inner loop
    (the docstring)."""
    N, O, S = L["shell_newton"][s], L["shell_outer_iters"][s], L["shell_solves"][s]
    has = O > 0
    return dict(inner_max_iters=cap,
                outer_per_solve=float(O.sum() / S.sum()) if S.sum() else None,
                newton_per_solve=float(N.sum() / S.sum()) if S.sum() else None,
                newton_per_outer=float(N.sum() / O.sum()) if O.sum() else None,
                newton_per_outer_step_max=float((N[has] / O[has]).max()) if has.any() else None,
                steps_forcing_a_capped_inner_loop=int((has & (N > (cap - 1) * O)).sum()),
                steps_allowing_a_capped_inner_loop=int((has & (N >= O + cap - 1)).sum()))


def consecutive(mask, t_end):
    """The longest run of consecutive True steps, its end, and the end time of the step at which a run first reaches
    STOP_RUN steps (None if none does)."""
    best, run, best_end, fires = 0, 0, None, None
    for i, m_ in enumerate(mask):
        run = run + 1 if m_ else 0
        if run > best:
            best, best_end = run, float(t_end[i])
        if run == STOP_RUN and fires is None:
            fires = float(t_end[i])
    return dict(longest_run=int(best), longest_run_ends_t=best_end, reaches_run_at_t=fires, steps=int(np.sum(mask)))


# ------------------------------------------------------------------------------------------------ the frames
def attitude(R):
    """(pitch, yaw, roll) in degrees of the rotation R applied to the plane's frame (nose +x, side +y, up +z)."""
    nose, side, up = R[:, 0], R[:, 1], R[:, 2]
    pitch = float(np.degrees(np.arcsin(np.clip(nose[2], -1.0, 1.0))))
    yaw = float(np.degrees(np.arctan2(nose[1], nose[0])))
    roll = float(np.degrees(np.arctan2(side[2], up[2])))
    return pitch, yaw, roll


def kabsch(X0, X):
    """The rotation R and translation c with R (X0 - mean X0) + c closest to X (least squares)."""
    c0, c = X0.mean(0), X.mean(0)
    U, _, Vt = np.linalg.svd((X0 - c0).T @ (X - c))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, c0, c


def geometry(run_dir, cfg, log=print):
    """Per frame: the strip's error until t_r, the centre of mass and its velocity, the attitude and the deformation, the
    hand's distance, the plane's self-intersections, the floor gap; frames that are not finite are reported and stop it."""
    dt = float(cfg["simulation"]["dt"]) * int(cfg["simulation"].get("save_every", 1))
    body, hand_c = cfg["bodies"][0], cfg["colliders"][0]
    d_hat = float(cfg["contact"]["d_hat"])
    xi_plane = float(body["thickness"])
    xi_hand = xi_plane + float(hand_c["thickness"])
    floor_z = float(cfg["planes"][0]["point"][2])
    dirich = body["dirichlet"][0]
    t_r = float(dirich["release_time"])
    S = np.asarray(dirich["select"])
    K = np.load(dirich["motion"]["file"])
    dt_kf = float(cfg["simulation"]["dt"]) * int(dirich["motion"]["substeps"])
    V, F, rec = cc.load_plane()
    n = len(V)
    HV, HF = ct.read_obj(hand_c["file"])
    HE = edges_of(HF)
    nh = len(HV)
    statics = ct.static_meshes(cfg)                                  # S5 Task 1: static colliders after the hand
    n_static = sum(len(v) for _, v, _ in statics)
    box = ct.table_box(statics)                                      # the table's top, or None (T1 review M2)
    fr = run_frames(run_dir)
    P0, T0 = read_frame(run_dir, fr[0])
    if fr[0] != 0 or len(P0) != n + nh + n_static or not np.array_equal(np.sort(T0[:len(F)], 1), np.sort(F, 1)):
        raise ValueError(f"{run_dir}: the bgeo is not the plane, then the hand, then the static colliders")
    X0 = P0[:n]
    if np.abs(X0 - (V + body["translation"])).max() > 1e-6:
        raise ValueError(f"{run_dir}: frame 0 is not the scene's initial state")
    m = ct.lumped_masses(V, F)
    mat = cfg["materials"][body["material"]]
    mass = float(m.sum()) * float(mat["density"]) * float(mat["thickness"])    # kg: the sheet's area times sigma_s
    m /= m.sum()
    with open(os.path.join(ASSET, "hand_meta.json")) as fh:
        links = json.load(fh)["hand"]["links"]
    link_of = np.empty(len(HV), dtype=object)
    for name, rg in links.items():
        link_of[rg["vertices"][0]:rg["vertices"][1]] = name
    tp = cc.triangle_panels(rec, len(F))
    panel_names = [p["name"] for p in rec["panels"]]
    PE = edges_of(F)

    def where(kind, i, j):
        if not kind:
            return None, None
        hv = {"vf": lambda: i, "fv": lambda: HF[i, 0], "ee": lambda: HE[i, 0], "ef": lambda: HE[i, 0],
              "fe": lambda: HF[i, 0]}[kind]()
        pf = {"vf": lambda: j, "ef": lambda: j}.get(kind, lambda: None)()
        pv = {"fv": lambda: j, "ee": lambda: PE[j, 0], "fe": lambda: PE[j, 0]}.get(kind, lambda: None)()
        if pf is None:
            pf = int(np.flatnonzero((F == pv).any(axis=1))[0])
        return str(link_of[int(hv)]), panel_names[int(tp[int(pf)])]

    rows, X_prev, f_prev = [], None, None
    for f in fr:
        try:
            P = read_frame(run_dir, f)[0]
        except Exception as e:  # a frame being written
            log(f"frame {f}: unreadable ({e}); stopping there")
            break
        X, Y = P[:n], P[n:n + nh]
        t = f * dt
        row = dict(frame=f, t=t, finite=bool(np.isfinite(P).all()))
        if not row["finite"]:
            rows.append(row)
            log(f"frame {f}: positions not finite; stopping there")
            break
        com = m @ X
        R, c0, c = kabsch(X0, X)
        pitch, yaw, roll = attitude(R)
        dev = np.linalg.norm(X - ((X0 - c0) @ R.T + c), axis=1)
        row.update(com=com.tolist(), lo=X.min(0).tolist(), hi=X.max(0).tolist(), z_min=float(X[:, 2].min()),
                   floor_gap=float(X[:, 2].min() - floor_z - xi_plane),
                   pitch=pitch, yaw=yaw, roll=roll, deform_max=float(dev.max()))
        if X_prev is not None:
            v = (X - X_prev) / ((f - f_prev) * dt)
            vc = m @ v
            row.update(v_com=vc.tolist(), speed=float(np.linalg.norm(vc)), v_max=float(np.linalg.norm(v, axis=1).max()))
        if box is not None:
            row["table_gap"] = ct.table_gap(X, box, xi_plane)
        if t <= t_r * (1 + 1e-9):
            row["strip_err"] = float(np.linalg.norm(X[S] - ct.keys_at(K, dt_kf, t), axis=1).max())
        d, kind, i, j = Proximity(X, F).distance(Y, HF, HE, cutoff=ct.CUTOFF)
        link, panel = where(kind, i, j)
        row.update(hand_dist=float(d), hand_gap=float(d - xi_hand), hand_kind=kind, hand_link=link, plane_panel=panel,
                   self_x=len(pm.self_intersections(X, F, np.arange(len(F)))))
        rows.append(row)
        X_prev, f_prev = X, f
    return dict(dt=dt, t_r=t_r, xi_hand=xi_hand, xi_plane=xi_plane, d_hat=d_hat, floor_z=floor_z, rows=rows, mass=mass,
                gravity=[float(g) for g in cfg["simulation"]["gravity"]], has_table=box is not None)


def baseline_v(baseline, t, dt):
    """The no-air throw's centre-of-mass velocity at time t: its backward difference over dt, the coupled run's frame,
    as the coupled run's own; None where the baseline lacks either time."""
    k1, k0 = round(t, 9), round(t - dt, 9)
    if k1 in baseline and k0 in baseline:
        return (np.asarray(baseline[k1]) - np.asarray(baseline[k0])) / dt
    return None


def baseline_com(run_dir):
    """The shell-only throw's centre of mass per frame (its check_throw.json, or its frames), {t: com}."""
    p = os.path.join(run_dir, "check_throw.json")
    if os.path.isfile(p):
        with open(p) as f:
            rows = json.load(f)["per_frame"]
        return {round(r["t"], 9): np.asarray(r["com"]) for r in rows}
    return None


def flight(G, baseline=None):
    """The release, the flight and the landing from the per-frame rows."""
    rows = [r for r in G["rows"] if r.get("finite")]
    dt, t_r = G["dt"], G["t_r"]
    out = {}
    held = [r for r in rows if "strip_err" in r]
    if held:
        out["strip"] = dict(frames=len(held), last_held_frame=held[-1]["frame"],
                            max_err_m=max(r["strip_err"] for r in held), limit_m=STRIP_TOL)
        out["strip"]["passed"] = out["strip"]["max_err_m"] < STRIP_TOL
    after = [r for r in rows if r["t"] > t_r + 1e-9 and "v_com" in r]
    at_r = [r for r in rows if abs(r["t"] - t_r) < 1e-9 and "v_com" in r]
    rel = dict(t_r=t_r, thrust_speed=THRUST_SPEED)
    if at_r:
        rel["v_com_at_t_r"] = at_r[0]["v_com"]
        rel["speed_at_t_r"] = at_r[0]["speed"]
    if after:
        sp = np.array([r["speed"] for r in after])
        vx = np.array([r["v_com"][0] for r in after])
        k, kx = int(np.argmax(sp)), int(np.argmax(vx))
        rel.update(frames=[after[0]["frame"], after[-1]["frame"]], speed_max=float(sp[k]), speed_max_t=after[k]["t"],
                   v_x_max=float(vx[kx]), v_x_max_t=after[kx]["t"], v_x_min=float(vx.min()),
                   speed_above_thrust_first_t=next((r["t"] for r in after if r["speed"] > THRUST_SPEED), None),
                   v_x_above_thrust_first_t=next((r["t"] for r in after if r["v_com"][0] > THRUST_SPEED), None),
                   frames_v_x_above_thrust=int((vx > THRUST_SPEED).sum()))
        # the first 0.1 s and the window of the shell-only criterion, per 10 ms
        rel["after_release"] = [dict(t=r["t"], v_com=[round(x, 4) for x in r["v_com"]], speed=round(r["speed"], 4),
                                     com=[round(x, 4) for x in r["com"]], pitch=round(r["pitch"], 2))
                                for r in after if r["t"] <= t_r + 0.2 + 1e-9 and round((r["t"] - t_r) / dt) % 2 == 0]
        if baseline:
            cmp_rows = []
            for r in after:
                vb = baseline_v(baseline, r["t"], dt)
                if vb is not None:
                    cmp_rows.append(dict(t=r["t"], v=r["v_com"], v_base=vb.tolist(),
                                         dv=(np.asarray(r["v_com"]) - vb).tolist(),
                                         dcom=(np.asarray(r["com"]) - baseline[round(r["t"], 9)]).tolist()))
            rel["baseline"] = dict(frames=len(cmp_rows),
                                   per_20ms=[dict(t=c["t"], dv=[round(x, 4) for x in c["dv"]],
                                                  dcom_mm=[round(1e3 * x, 2) for x in c["dcom"]],
                                                  v=[round(x, 4) for x in c["v"]], v_base=[round(x, 4) for x in c["v_base"]])
                                             for c in cmp_rows if round((c["t"] - t_r) / dt) % 4 == 0])
    # the release window (the docstring): v_x at the window's end against the plane's own at t_r and, with the baseline,
    # against the no-air throw's; |v| against the no-air throw's; |v| above the thrust speed as worded (gravity included)
    win = [r for r in rows if t_r + WINDOW[0] - 1e-9 <= r["t"] <= t_r + WINDOW[1] + 1e-9 and "v_com" in r]
    if at_r and win:
        rel["window"] = release_window(at_r[0], win, baseline, dt)
    # the force on the plane other than gravity, m (a - g): the air's alone while nothing touches it (after the hand has
    # gone beyond the cutoff and before the floor), from the centre of mass's central second difference at each frame
    g = np.asarray(G["gravity"])
    fr_t = {round(r["t"] / dt): r for r in rows}

    def on_table(r):           # the lowest vertex over the table's footprint is within FREE_FLOOR of its top (T1 review M2)
        g_ = r.get("table_gap")
        return g_ is not None and g_ <= FREE_FLOOR

    def is_free(r):            # nothing touches the plane: the hand beyond the cutoff, the floor and the table's top
        # (when the scene has one) more than FREE_FLOOR away
        return (r["t"] > t_r + 1e-9 and r["hand_dist"] >= ct.CUTOFF and r["floor_gap"] > FREE_FLOOR
                and not on_table(r))

    free = []
    for r in rows:
        k = round(r["t"] / dt)
        if not all(j in fr_t and is_free(fr_t[j]) for j in (k - 1, k, k + 1)):
            continue
        a = (np.asarray(fr_t[k + 1]["com"]) - 2 * np.asarray(r["com"]) + np.asarray(fr_t[k - 1]["com"])) / dt ** 2
        free.append(dict(t=r["t"], F=(G["mass"] * (a - g)).tolist()))
    rel["mass_kg"] = G["mass"]
    if free:
        Fm = np.array([f_["F"] for f_ in free])
        rel["air_force"] = dict(frames=len(free), t=[free[0]["t"], free[-1]["t"]], mean_N=Fm.mean(0).tolist(),
                                per_20ms=[dict(t=f_["t"], F_mN=[round(1e3 * x, 3) for x in f_["F"]])
                                          for f_ in free if round((f_["t"] - t_r) / dt) % 4 == 0])
    out["release"] = rel
    # the plane's extent over the run and after the release (a camera's framing)
    out["extent"] = dict(all=[np.min([r["lo"] for r in rows], 0).round(4).tolist(),
                              np.max([r["hi"] for r in rows], 0).round(4).tolist()])
    if after:
        out["extent"]["after_release"] = [np.min([r["lo"] for r in after], 0).round(4).tolist(),
                                          np.max([r["hi"] for r in after], 0).round(4).tolist()]
    # the trajectory every 0.05 s
    out["trajectory"] = [dict(frame=r["frame"], t=r["t"], com=[round(x, 4) for x in r["com"]],
                              v_com=[round(x, 4) for x in r["v_com"]] if "v_com" in r else None,
                              speed=round(r["speed"], 4) if "speed" in r else None, pitch=round(r["pitch"], 2),
                              yaw=round(r["yaw"], 2), roll=round(r["roll"], 2), deform_mm=round(1e3 * r["deform_max"], 3),
                              floor_gap_mm=round(1e3 * r["floor_gap"], 3))
                         for r in rows if round(r["t"] / dt) % 10 == 0]
    # the hand against the plane
    ph = {}
    for name, a, b in motion_phases(rows[-1]["t"]):
        sel = [r for r in rows if a < r["t"] <= b + 1e-12 or (a == 0.0 and r["t"] == 0.0)]
        if not sel:
            continue
        k = int(np.argmin([r["hand_dist"] for r in sel]))
        ph[name] = dict(t0=a, t1=min(b, rows[-1]["t"]), min_dist_m=sel[k]["hand_dist"], min_gap_m=sel[k]["hand_gap"],
                        at_frame=sel[k]["frame"], kind=sel[k]["hand_kind"], capped=sel[k]["hand_dist"] >= ct.CUTOFF,
                        link=sel[k]["hand_link"], panel=sel[k]["plane_panel"],
                        frames_within_d_hat=sum(1 for r in sel if r["hand_gap"] < G["d_hat"]))
    aft = []
    for r in rows:
        if r["t"] < t_r - 1e-9:
            continue
        aft.append(dict(frame=r["frame"], t=r["t"], dist_m=r["hand_dist"], gap_m=r["hand_gap"], link=r["hand_link"]))
        if r["hand_dist"] >= ct.CUTOFF and r["t"] > t_r + 0.1:
            break
    out["hand"] = dict(phases=ph, crossings=sum(1 for r in rows if r["hand_dist"] == 0.0),
                       min_gap_m=min(r["hand_gap"] for r in rows), after_release=aft)
    out["hand"]["passed"] = out["hand"]["crossings"] == 0 and out["hand"]["min_gap_m"] >= 0.0
    out["self_intersections_max"] = max(r["self_x"] for r in rows)
    out["self_intersection_frames"] = [r["frame"] for r in rows if r["self_x"]][:20]
    # the floor and the landing
    gaps = np.array([r["floor_gap"] for r in rows])
    touch = [r for r in rows if r["floor_gap"] <= G["d_hat"] + ct.GAP_TOL]
    last = rows[-1]
    L = dict(first_contact_frame=touch[0]["frame"] if touch else None, first_contact_t=touch[0]["t"] if touch else None,
             com_at_first_contact=touch[0]["com"] if touch else None,
             v_com_at_first_contact=touch[0].get("v_com") if touch else None,
             pitch_at_first_contact=touch[0]["pitch"] if touch else None,
             min_floor_gap_m=float(gaps.min()), min_floor_gap_t=rows[int(np.argmin(gaps))]["t"],
             last_floor_gap_m=last["floor_gap"], com_last=last["com"], pitch_last=last["pitch"], yaw_last=last["yaw"],
             roll_last=last["roll"], last_v_max=last.get("v_max"))
    with_v = [r for r in rows if "v_com" in r]
    if with_v:
        win, sp, at_rest = ct.rest_window(with_v)
        L.update(rest_window_s=[win[0]["t"], win[-1]["t"]], rest_window_com_speed_m_s=[float(sp.min()), float(sp.max())],
                 at_rest=at_rest)
    # landed: on the floor at some frame (within xi + d_hat), never below the offset; beside it, not part of it: on the floor
    # at the last frame, the frames in contact after the first one, the largest bounce, at rest at the end
    L["passed"] = bool(touch and gaps.min() >= 0.0)
    L["passed_never_below"] = bool(gaps.min() >= 0.0)
    L["on_floor_at_last_frame"] = bool(last["floor_gap"] <= G["d_hat"] + ct.GAP_TOL)
    L["landed_on"] = "floor" if L["passed"] else None
    if G.get("has_table"):
        # S5: with the table in the scene the plane may come down on its top (check_throw.landing_verdict: touched it, ends
        # in contact with it, never below it); the floor's verdict stands when the plane slid off and landed there
        tab = ct.landing_verdict(list(gaps), [r.get("table_gap") for r in rows], G["d_hat"])["table"]
        L["table"] = dict(first_contact_frame=rows[tab["first"]]["frame"] if tab["first"] is not None else None,
                          first_contact_t=rows[tab["first"]]["t"] if tab["first"] is not None else None,
                          min_gap_m=tab["min"], last_gap_m=tab["last"], on_table=tab["on_table"])
        if tab["on_table"] and not L["passed"]:
            L["passed"], L["landed_on"] = bool(tab["min"] >= 0.0), "table"
    if touch:
        aft = [r for r in rows if r["frame"] >= touch[0]["frame"]]
        ga = np.array([r["floor_gap"] for r in aft])
        L.update(frames_from_first_contact=len(aft), frames_on_floor=int((ga <= G["d_hat"] + ct.GAP_TOL).sum()),
                 bounce_max_m=float(ga.max()), bounce_max_t=aft[int(np.argmax(ga))]["t"],
                 speed_at_first_contact=touch[0].get("speed"),
                 speed_frame_before=next((r.get("speed") for r in reversed(rows) if r["frame"] == touch[0]["frame"] - 1),
                                         None))
    out["landing"] = L
    return out


def release_window(r0, win, baseline, dt):
    """The release window's numbers and verdicts (the docstring): r0 the frame at t_r, win the window's frames."""
    vx0 = float(r0["v_com"][0])
    tw = [r["t"] for r in win]
    vx = np.array([r["v_com"][0] for r in win])
    sp = np.array([r["speed"] for r in win])
    gain = vx - vx0
    W = dict(t=[tw[0], tw[-1]], frames=[win[0]["frame"], win[-1]["frame"]], n=len(win), v_x_at_t_r=vx0,
             speed_at_t_r=float(r0["speed"]), v_x=[float(vx.min()), float(vx.max())],
             speed=[float(sp.min()), float(sp.max())], v_x_gain_end=float(gain[-1]), v_x_gain_mean=float(gain.mean()),
             v_x_gain_max=float(gain.max()), v_x_gain_max_t=tw[int(np.argmax(gain))],
             frames_v_x_above_t_r=int((gain > CARRY_TOL).sum()), frames_speed_above_thrust=int((sp > THRUST_SPEED).sum()),
             carried_v_x_vs_release=bool(gain[-1] > CARRY_TOL),
             speed_above_thrust_as_worded=bool((sp > THRUST_SPEED).any()))
    rows_ = [dict(frame=r["frame"], t=r["t"], v_com=list(r["v_com"]), speed=r["speed"]) for r in win]
    vb = [baseline_v(baseline, t, dt) for t in tw] if baseline else []
    if baseline and all(v is not None for v in vb):
        vb = np.array(vb)
        bvx, bsp = vb[:, 0], np.linalg.norm(vb, axis=1)
        dvx, dsp = vx - bvx, sp - bsp
        W.update(no_air_v_x=[float(bvx.min()), float(bvx.max())], no_air_speed=[float(bsp.min()), float(bsp.max())],
                 no_air_frames_speed_above_thrust=int((bsp > THRUST_SPEED).sum()),
                 v_x_vs_no_air_end=float(dvx[-1]), v_x_vs_no_air=[float(dvx.min()), float(dvx.max())],
                 v_x_vs_no_air_max_t=tw[int(np.argmax(dvx))], speed_vs_no_air_end=float(dsp[-1]),
                 speed_vs_no_air=[float(dsp.min()), float(dsp.max())],
                 frames_speed_above_no_air=int((dsp > SPEED_RES).sum()),
                 speed_below_no_air_from_t=next((tw[i] for i in range(len(tw)) if (dsp[i:] < -SPEED_RES).all()), None),
                 carried_v_x_vs_no_air=bool(dvx[-1] > CARRY_TOL), speed_above_no_air=bool(dsp[-1] > CARRY_TOL))
        for x, v in zip(rows_, vb):
            x.update(v_no_air=v.tolist(), speed_no_air=float(np.linalg.norm(v)))
    W["rows"] = rows_
    return W


def frame_table(G, baseline, f0, f1):
    """The frames f0..f1 one row each (the docstring's --frames): the centre of mass, its velocity and speed, the force
    other than gravity m (a - g) (the centre of mass's central second difference, at frames with both neighbours), the
    attitude, the hand's gap less the pair offset, the floor gap; with the baseline the no-air throw's velocity at the same
    time and the centre of mass's offset from its."""
    rows = {r["frame"]: r for r in G["rows"] if r.get("finite")}
    dt, g = G["dt"], np.asarray(G["gravity"])
    out = []
    for f in range(f0, f1 + 1):
        if f not in rows:
            continue
        r = rows[f]
        F = None
        if f - 1 in rows and f + 1 in rows:
            a = (np.asarray(rows[f + 1]["com"]) - 2 * np.asarray(r["com"]) + np.asarray(rows[f - 1]["com"])) / dt ** 2
            F = (G["mass"] * (a - g)).tolist()
        x = dict(frame=f, t=r["t"], com=list(r["com"]), v_com=r.get("v_com"), speed=r.get("speed"), F_N=F,
                 pitch=r["pitch"], yaw=r["yaw"], roll=r["roll"], hand_gap_m=r["hand_gap"], hand_dist_m=r["hand_dist"],
                 hand_beyond_cutoff=bool(r["hand_dist"] >= ct.CUTOFF), hand_link=r.get("hand_link"),
                 plane_panel=r.get("plane_panel"), floor_gap_m=r["floor_gap"])
        if baseline:
            vb = baseline_v(baseline, r["t"], dt)
            x["v_no_air"] = None if vb is None else vb.tolist()
            k = round(r["t"], 9)
            x["dcom_no_air_m"] = (np.asarray(r["com"]) - np.asarray(baseline[k])).tolist() if k in baseline else None
        out.append(x)
    return out


# ------------------------------------------------------------------------------------------------ the report
def fmt_phase_cost(rows):
    head = ("| phase (s) | steps | sweeps mean (max) | shell ms | air ms | Robin ms | commit ms | other ms | total ms mean "
            "(median) | h / sim-s |")
    out = [head, "| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | --- | ---: |"]
    for r in rows:
        out.append(f"| {r['phase']} ({r['t0']:.2f}-{r['t1']:.3f}) | {r['steps']:,} | {r['sweeps_mean']:.2f} ({r['sweeps_max']}) | "
                   f"{r['shell_ms_mean']:.1f} | {r['air_ms_mean']:.1f} | {r['robin_ms_mean']:.1f} | {r['commit_ms_mean']:.1f} | "
                   f"{r['other_ms_mean']:.1f} | {r['total_ms_mean']:.1f} ({r['total_ms_median']:.1f}) | "
                   f"{r['hours_per_sim_s']:.2f} |")
    return "\n".join(out)


def report(out, log=print):
    led = out["ledger"]
    log(f"# {out['run']}: {led['steps']:,} coupled steps, t = {led['t_first']:g} to {led['t_end']:.6f} s "
        f"({out['frames_done']} frames of {out['dt']:g} s)")
    ri = out.get("run_info", {})
    if ri:
        log(f"run.txt: start {ri.get('start')}, end {ri.get('end')}, exit {ri.get('exit')}, wall {ri.get('wall_s')} s; "
            f"GPU {ri.get('gpu')}")
    h = led["h"]
    log(f"h: median {h['median']:.4g} s, min {h['min']:.4g}, max {h['max']:.4g}; {h['at_h0']:,} steps at h0 "
        f"{led['h0']:g}, {h['frame_end_split']:,} frame-end halves, {h['shorter_than_h0_elsewhere']} shorter elsewhere "
        f"(first at t = {h['shorter_first_t']}, min {h['shorter_min']})")
    sw = led["sweeps"]
    log(f"sweeps per step: mean {sw['mean']:.3f}, max {sw['max']}; histogram " +
        ", ".join(f"{k}: {v:,}" for k, v in sw["histogram"].items() if v))
    log(f"capped {led['capped']}, flagged {led['flagged']}, redo {led['redo']['total']} over {led['redo']['steps']} steps "
        f"{led['redo']['first'][:3]}")
    log(f"capped steps: {led['capped_detail']}")
    me = led["mom_err"]
    log(f"mom_err / mom_err_bound on the {me['converged_steps']:,} converged steps: max {me['ratio_max']:.4g} (at "
        f"{me['at_max']}), p99 {me['ratio_p99']:.4g}, median {me['ratio_median']:.4g}, {me['above_1']} above 1 "
        f"({'PASS' if led['passed_mom_err'] else 'FAIL'}); capped steps' max ratio {me['capped_ratio_max']}")
    lk = led["leak"]
    log(f"leak: {lk['steps_nonzero']} steps nonzero (first t = {lk['first_nonzero_t']}; {lk['nonzero_without_pockets']} "
        f"without a pocket; {lk['steps_with_pockets']} steps with a pocket), max sum {lk['sum_max']:.3e} m^3, total "
        f"{lk['total_m3']:.3e} m^3; "
        f"pockets max {lk['pockets_max']}, components max {lk['components_max']}; {out.get('leak_verdict')}")
    log(f"air_phase values: {led['air_phase']}; walls {led['walls']}; J {dict((k, v) for k, v in led['J'].items() if k != 'spike_top')}")
    for s in led["J"]["spike_top"][:6]:
        log(f"  J spike: step {s['step']} t {s['t']:.6f} force {s['force']:.4g} N ({s['ratio']:.2f} x the median "
            f"{s['window_median']:.4g}), walls {s['n_walls']} ({s['d_walls']:+d}), sweeps {s['sweeps']}, pockets "
            f"{s['pockets']}, capped {s['capped']}")
    log(f"pocket steps {led['pocket_steps']} ({led['pocket_steps_capped']} capped); J spikes with a pocket "
        f"{led['J']['spikes_with_pockets']} of {led['J']['spikes']}")
    log(f"non-finite ledger values: {led['nonfinite'] or 'none'}; probe steps {led['probe_steps']}; m_a_trace "
        f"{led['m_a_trace']}; shell per step {led['shell']}; poisson {led['poisson']}")
    nw = led["newton"]
    log(f"the shell's Newton loop (the ledger's sums; the inner cap {nw['inner_max_iters']}): {nw['outer_per_solve']} outer "
        f"iterations and {nw['newton_per_solve']} Newton steps per solve, {nw['newton_per_outer']} Newton steps per outer "
        f"iteration (at most {nw['newton_per_outer_step_max']} in a step); steps whose sums force a capped inner loop "
        f"{nw['steps_forcing_a_capped_inner_loop']} (the first at t = {nw['first_forcing_t']}), allow one "
        f"{nw['steps_allowing_a_capped_inner_loop']}; whether a single inner loop reached the cap is not recorded")
    for p_ in led["phases"]:
        q = p_["newton"]
        log(f"  {p_['phase']:16s}: {q['outer_per_solve']} outer and {q['newton_per_solve']} Newton per solve, "
            f"{q['newton_per_outer']} per outer (step max {q['newton_per_outer_step_max']}), forcing "
            f"{q['steps_forcing_a_capped_inner_loop']}, allowing {q['steps_allowing_a_capped_inner_loop']}")
    sc = led["stop_criteria"]
    log(f"the stop criteria (the round-2 ruling: on {sc['run']} consecutive steps): more than {sc['pockets_above']} pockets "
        f"on {sc['pockets']['steps']} steps, the longest run {sc['pockets']['longest_run']}, {sc['run']} reached at t = "
        f"{sc['pockets']['reaches_run_at_t']}; J_norm / h above {sc['J_over_h_above_N']} N on {sc['J_over_h']['steps']} "
        f"steps, the longest run {sc['J_over_h']['longest_run']}, reached at t = {sc['J_over_h']['reaches_run_at_t']}; "
        f"capped steps, the longest run {sc['capped']['longest_run']}")
    c = led["cost"]
    log(f"cost: {c['total_ms_mean']:.1f} ms per step mean ({c['total_ms_median']:.1f} median, p95 {c['total_ms_p95']:.1f}, max "
        f"{c['total_ms_max']:.1f}): shell {c['shell_ms_mean']:.1f} ({100 * c['shell_ms_share']:.1f} %), air "
        f"{c['air_ms_mean']:.1f} ({100 * c['air_ms_share']:.1f} %), Robin {c['robin_ms_mean']:.1f} "
        f"({100 * c['robin_ms_share']:.1f} %), commit {c['commit_ms_mean']:.1f} ({100 * c['commit_ms_share']:.1f} %), "
        f"other {c['other_ms_mean']:.1f} ({100 * c['other_share']:.1f} %); {c['hours']:.3f} h of steps for "
        f"{c['sim_s']:.4f} s simulated = {c['hours_per_sim_s']:.2f} h per simulated second")
    log(f"shell_ms per step = {led['shell_fit']['per_step_ms']:.2f} + {led['shell_fit']['per_solve_ms']:.2f} x the step's "
        f"shell solves (least squares)")
    log(fmt_phase_cost(led["phases"]))
    log(f"| frames | steps | total ms mean (median) | shell | air | Robin | commit | sweeps mean | capped | pocket steps | "
        f"dv median (m/s) | leaf cells (M) | air's max speed (m/s) |")
    log("| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    for r in led["trend"]["blocks"]:
        log(f"| {r['frames'][0]}-{r['frames'][1]} | {r['steps']:,} | {r['total_ms_mean']:.1f} ({r['total_ms_median']:.1f}) | "
            f"{r['shell_ms_mean']:.1f} | {r['air_ms_mean']:.1f} | {r['robin_ms_mean']:.1f} | {r['commit_ms_mean']:.1f} | "
            f"{r['sweeps_mean']:.2f} | {100 * r['capped_share']:.1f} % | {r['pocket_steps']} | {r['dv_median']:.2e} | "
            f"{r.get('leaf_cells_mean', float('nan')) / 1e6:.3f} | {r.get('max_speed_air', float('nan')):.2f} |")
    if "air" in led:
        a = led["air"]
        log(f"air ledger: {a['rows']:,} rows; leaf cells {a['leaf_cells']} (last {a['leaf_cells_last']:,}), particles max "
            f"{a['particles_max']:,}, band tiles {a['band_tiles']}, walls match the driver's: {a['walls_match_driver']}; "
            f"trace_no_predecessor {a['trace_no_predecessor']}, trace_shared_face {a['trace_shared_face']}; phases "
            f"{a['phases']}; max speed {a['max_speed']:.3f} m/s at t {a['max_speed_t']:.4f} (the CFL step's lower bound "
            f"{a['dt_cfl_min_estimate']}); hash load max {a['hash_load_max']:.4f}; residual max "
            f"{a['poisson_residual_max']:.3e}; pockets max {a['pockets_max']}; non-finite {a['nonfinite'] or 'none'}")
        log("air timers, ms per step: " + ", ".join(f"{k} {v:.1f}" for k, v in a["timers_mean"].items()))
        for p in a["per_phase"]:
            log(f"  air in {p['phase']}: leaf cells max {p['leaf_cells_max']:,}, particles max {p['particles_max']:,}, "
                f"max speed {p['max_speed']:.2f} m/s, NFM {p['nfm_ms_mean']:.1f} ms, adaptation {p['adaptive_ms_mean']:.1f} ms")
    if "shell_stats" in led:
        log(f"shell stats: {led['shell_stats']}")
    log(f"the penetration sweep (logging.debug_check_penetration {out['debug_check_penetration']}): "
        f"{out['sweep_violations']['steps']} steps reported in the log (pairs max {out['sweep_violations']['pairs_max']}); "
        f"log {out['log']['warning']} warnings, {out['log']['error']} errors, {out['log']['fatal']} fatal, "
        f"{(out['log']['bytes'] or 0) / 1e6:.1f} MB")
    d = out["dumps"]
    log(f"dumps: {d['count']} of {d['expected']} expected ({d['first']} .. {d['last']}), "
        f"{d['bytes_total'] / 1e9:.3f} GB, {(d['bytes_min'] or 0) / 1e6:.1f} to {(d['bytes_max'] or 0) / 1e6:.1f} MB each")
    fl = out.get("flight")
    if fl:
        s = fl.get("strip")
        if s:
            log(f"strip on its keys, frames 0..{s['last_held_frame']}: max error {s['max_err_m']:.3e} m "
                f"({'PASS' if s['passed'] else 'FAIL'}: < {STRIP_TOL:g} m)")
        r = fl["release"]
        if "speed_max" in r:
            log(f"release: at t_r {r.get('v_com_at_t_r')} m/s (speed {r.get('speed_at_t_r')}); from t_r to the run's end (the "
                f"fall to the floor included) the speed peaks at {r['speed_max']:.4f} m/s at t = {r['speed_max_t']:.3f} s; "
                f"v_x {r['v_x_min']:.4f}..{r['v_x_max']:.4f} m/s (max at {r['v_x_max_t']:.3f} s)")
            W = r.get("window")
            if W:
                log(f"release window [{W['t'][0]:.3f}, {W['t'][1]:.3f}] s ({W['n']} frames {W['frames'][0]}-{W['frames'][1]}): "
                    f"v_x {W['v_x'][0]:.4f}..{W['v_x'][1]:.4f} m/s against its own {W['v_x_at_t_r']:.4f} at t_r: at the "
                    f"window's end {W['v_x_gain_end']:+.4f} m/s (mean {W['v_x_gain_mean']:+.4f}, at most "
                    f"{W['v_x_gain_max']:+.4f} at {W['v_x_gain_max_t']:.3f} s): "
                    f"{'CARRIED' if W['carried_v_x_vs_release'] else 'NOT CARRIED'} (more than {CARRY_TOL} m/s gained by "
                    f"the window's end)")
                if "v_x_vs_no_air_end" in W:
                    log(f"  against the no-air throw at the same times: v_x {W['v_x_vs_no_air'][0]:+.4f}..{W['v_x_vs_no_air'][1]:+.4f} "
                        f"m/s (at most at {W['v_x_vs_no_air_max_t']:.3f} s), at the window's end {W['v_x_vs_no_air_end']:+.4f}: "
                        f"{'CARRIED' if W['carried_v_x_vs_no_air'] else 'NOT CARRIED'}; |v| {W['speed_vs_no_air'][0]:+.4f}.."
                        f"{W['speed_vs_no_air'][1]:+.4f} m/s, above it on {W['frames_speed_above_no_air']} of {W['n']} frames, "
                        f"below it for good from t = {W['speed_below_no_air_from_t']} s, at the window's end "
                        f"{W['speed_vs_no_air_end']:+.4f} m/s")
                log(f"  as worded (gravity included): |v| {W['speed'][0]:.4f}..{W['speed'][1]:.4f} m/s, above the thrust "
                    f"speed {THRUST_SPEED} m/s on {W['frames_speed_above_thrust']} of {W['n']} frames"
                    + (f" (the no-air throw: |v| {W['no_air_speed'][0]:.4f}..{W['no_air_speed'][1]:.4f}, on "
                       f"{W['no_air_frames_speed_above_thrust']} of {W['n']})" if "no_air_speed" in W else "")
                    + "; no verdict on the jet")
            for x in r["after_release"]:
                log(f"  t {x['t']:.3f}: v {x['v_com']} speed {x['speed']} com {x['com']} pitch {x['pitch']}")
            if "air_force" in r:
                af = r["air_force"]
                log(f"  the force other than gravity in free flight (m = {1e3 * r['mass_kg']:.3f} g; {af['frames']} frames, "
                    f"t {af['t'][0]:.3f}..{af['t'][1]:.3f} s): mean {[round(1e3 * x, 3) for x in af['mean_N']]} mN")
                for x in af["per_20ms"]:
                    log(f"    t {x['t']:.3f}: {x['F_mN']} mN")
            if "baseline" in r:
                for x in r["baseline"]["per_20ms"]:
                    log(f"  vs the shell-only throw at t {x['t']:.3f}: v {x['v']} (shell-only {x['v_base']}), dv {x['dv']}, "
                        f"dcom {x['dcom_mm']} mm")
        log(f"the plane's extent (m): over the run {fl['extent']['all']}; after the release "
            f"{fl['extent'].get('after_release')}")
        for x in fl["trajectory"]:
            log(f"  t {x['t']:.3f}: com {x['com']} v {x['v_com']} |v| {x['speed']} pitch {x['pitch']} yaw {x['yaw']} roll "
                f"{x['roll']} deform {x['deform_mm']} mm floor gap {x['floor_gap_mm']} mm")
        hd = fl["hand"]
        for name, p in hd["phases"].items():
            log(f"hand-plane, {name:16s} ({p['t0']:.2f}..{p['t1']:.3f} s): min distance "
                f"{'>= ' if p['capped'] else ''}{p['min_dist_m'] * 1e3:.4f} mm, gap {p['min_gap_m'] * 1e3:.4f} mm at frame "
                f"{p['at_frame']} ({p['link']} - {p['panel']}); {p['frames_within_d_hat']} frames within d_hat")
        log(f"hand-plane crossings {hd['crossings']}, min gap {hd['min_gap_m'] * 1e3:.4f} mm "
            f"({'PASS' if hd['passed'] else 'FAIL'}); after t_r: " +
            "; ".join(f"{a['frame']} {a['gap_m'] * 1e3:.3f} mm" for a in hd["after_release"][:30]))
        log(f"plane self-intersections at any frame: {fl['self_intersections_max']} (frames {fl['self_intersection_frames']})")
        L = fl["landing"]
        log(f"landing: first within xi + d_hat of the floor at frame {L['first_contact_frame']} (t = {L['first_contact_t']} s) "
            f"at com {L['com_at_first_contact']}, v {L['v_com_at_first_contact']} (speed {L.get('speed_at_first_contact')}; "
            f"the frame before {L.get('speed_frame_before')}), pitch {L['pitch_at_first_contact']}; floor gap min "
            f"{L['min_floor_gap_m'] * 1e3:.4f} mm (t = {L['min_floor_gap_t']:.3f}): "
            f"{'LANDED' if L['passed'] else 'FAIL: below the offset' if not L['passed_never_below'] else 'NOT LANDED'}")
        if "table" in L:
            tb = L["table"]
            log(f"  the table's top: the lowest vertex over it first within xi + d_hat at frame {tb['first_contact_frame']}, "
                f"gap min {'-' if tb['min_gap_m'] is None else format(tb['min_gap_m'] * 1e3, '.4f') + ' mm'}, last "
                f"{'-' if tb['last_gap_m'] is None else format(tb['last_gap_m'] * 1e3, '.4f') + ' mm'}; landed on {L['landed_on']}")
        if L["first_contact_frame"] is not None:
            log(f"  after the first contact: on the floor at {L['frames_on_floor']} of {L['frames_from_first_contact']} "
                f"frames, the largest bounce {L['bounce_max_m'] * 1e3:.3f} mm at t = {L['bounce_max_t']:.3f} s; on the floor "
                f"at the last frame: {'yes' if L['on_floor_at_last_frame'] else 'no'} (gap {L['last_floor_gap_m'] * 1e3:.4f} mm)")
        log(f"  at the end com {L['com_last']}, pitch {L['pitch_last']:.2f} yaw {L['yaw_last']:.2f} roll {L['roll_last']:.2f}; "
            f"at rest over the last 0.1 s: {L.get('at_rest')} (the centre of mass at {L.get('rest_window_com_speed_m_s')} m/s)")
        if out.get("frame_table"):
            log("| frame | t (s) | centre of mass (m) | v (m/s) | F = m (a - g) (N) | pitch, yaw, roll (deg) | the hand's gap | "
                "the floor gap |" + (" no-air (v_x, v_z) |" if "v_no_air" in out["frame_table"][0] else ""))
            log("| ---: | ---: | --- | --- | --- | --- | ---: | ---: |" + (" --- |" if "v_no_air" in out["frame_table"][0] else ""))
            for x in out["frame_table"]:
                f3 = lambda v: "-" if v is None else "(" + ", ".join(f"{c:.3f}" for c in v) + ")"  # noqa: E731
                gap = f"> {ct.CUTOFF * 1e3:g} mm (the cutoff)" if x["hand_beyond_cutoff"] else f"{x['hand_gap_m'] * 1e3:.3f} mm"
                extra = ""
                if "v_no_air" in x:
                    extra = (" - |" if x["v_no_air"] is None else f" ({x['v_no_air'][0]:.4f}, {x['v_no_air'][2]:.3f}) |")
                log(f"| {x['frame']} | {x['t']:.3f} | {f3(x['com'])} | {f3(x['v_com'])} | {f3(x['F_N'])} | {x['pitch']:.1f}, "
                    f"{x['yaw']:.1f}, {x['roll']:.1f} | {gap} | {x['floor_gap_m'] * 1e3:.1f} mm |" + extra)
    cr = out.get("creases")
    if cr:
        log(f"{'phase':18s} {'t (s)':>11s} {'bound':>6s} {'max |change| (crease, frame)':>38s} {'kink (crease, frame)':>36s}  verdict")
        for name, p in cr["phases"].items():
            log(f"{name:18s} {p['t0']:5.2f}-{p['t1']:5.2f} {'-' if p['bound_deg'] is None else p['bound_deg']:>6} "
                f"{p['max_abs_change_deg']:9.3f} ({p['worst_crease']}, {p['at_frame']}) "
                f"{p['kink_deg']:9.3f} ({p['worst_kink_crease']}, {p['kink_frame']})  "
                f"{'reported' if p['passed'] is None else 'PASS' if p['passed'] else 'FAIL'}")
    log("verdicts: " + json.dumps(out["verdicts"]))


def analyse(run_dir, log_path=None, geometry_on=True, baseline_dir=None, log=print, until=None, frames=None):
    with open(os.path.join(run_dir, "resolved_config.json")) as f:
        cfg = json.load(f)
    log_path = log_path or os.path.join(run_dir, "aero_run.log")
    require_log(cfg, log_path)               # before any work: MissingInput
    if geometry_on and baseline_dir:
        require_baseline(baseline_dir)
    dt = float(cfg["simulation"]["dt"])
    L = read_table(os.path.join(run_dir, cfg["coupling"].get("ledger_csv", "ledger.csv")))
    A = read_table(os.path.join(run_dir, "air_ledger.csv")) if os.path.isfile(os.path.join(run_dir, "air_ledger.csv")) else {}
    S = read_table(os.path.join(run_dir, cfg["logging"].get("stats_csv", "stats.csv")))
    n = min(table_len(L), table_len(A) or table_len(L), table_len(S) or table_len(L))
    if until is not None:
        n = min(n, int(np.searchsorted(L["t"] + L["h"], until * (1 + 1e-12), side="right")))
    L, A, S = cut(L, n), cut(A, n) if A else A, cut(S, n) if S else S
    t_end = float(L["t"][-1] + L["h"][-1])
    phases = motion_phases(t_end, throw_meta_path(cfg))        # the run's own throw: the glide round's phases are not S4's
    dxb = dx_band(run_dir, cfg)
    led, per_step = ledger_stats(L, A, S, cfg, phases, dt, dxb)
    viol = log_violations(log_path)
    step_t = dict(zip(L["step"].astype(int).tolist(), L["t"].tolist()))
    fr = run_frames(run_dir)
    out = dict(run=run_dir, dt=dt, frames_done=fr[-1] if fr else 0, ledger=led, run_info=run_info(run_dir),
               debug_check_penetration=bool(cfg["logging"].get("debug_check_penetration")),
               sweep_violations=dict(steps=len(viol), pairs_max=max(viol.values()) if viol else 0,
                                     first=[dict(step=k, t=step_t.get(k), pairs=v) for k, v in sorted(viol.items())[:10]]),
               log=log_counts(log_path),
               dumps=dumps(run_dir, int(cfg["air"]["scene"].get("dump_stride", 1)), fr[-1] if fr else 0))
    verdicts = dict(mom_err=led["passed_mom_err"], redo=led["redo"]["total"], flagged=led["flagged"],
                    capped=led["capped"], nonfinite=not led["nonfinite"] and not led.get("air", {}).get("nonfinite"),
                    sweep_reports=len(viol))
    if geometry_on:
        G = geometry(run_dir, cfg, log=log)
        base = baseline_com(baseline_dir) if baseline_dir else None
        fl = flight(G, base)
        out["flight"] = fl
        out["per_frame"] = G["rows"]
        if frames:
            out["frame_table"] = frame_table(G, base, *frames)
        # the leak against the plane's floor gap at the step (the frames' gap, linear in t)
        tf = np.array([r["t"] for r in G["rows"] if r.get("finite")])
        gf = np.array([r["floor_gap"] for r in G["rows"] if r.get("finite")])
        nz = np.flatnonzero(L["leak_sum_m3"] != 0)
        gaps = np.interp(L["t"][nz], tf, gf) if len(nz) else np.zeros(0)
        away = int((gaps > LEAK_FLOOR_CELLS * dxb).sum())
        out["leak_floor_gaps"] = dict(steps=len(nz), gap_max_m=float(gaps.max()) if len(gaps) else None,
                                      away_from_floor=away, threshold_m=LEAK_FLOOR_CELLS * dxb)
        out["leak_verdict"] = ("PASS: no leak" if not len(nz) else
                               f"{'PASS' if away == 0 else 'FAIL'}: {len(nz)} steps with a leak, {away} of them with the "
                               f"plane more than {LEAK_FLOOR_CELLS} band cells above the floor")
        W = fl["release"].get("window", {})
        verdicts.update(leak=away == 0, strip=fl.get("strip", {}).get("passed"),
                        carried_v_x_vs_release=W.get("carried_v_x_vs_release"),
                        carried_v_x_vs_no_air=W.get("carried_v_x_vs_no_air"),
                        speed_above_no_air=W.get("speed_above_no_air"),
                        speed_above_thrust_as_worded_gravity_included=W.get("speed_above_thrust_as_worded"),
                        hand=fl["hand"]["passed"], self_intersections=fl["self_intersections_max"] == 0,
                        floor_never_below=fl["landing"]["passed_never_below"], landed=fl["landing"]["passed"],
                        on_floor_at_end=fl["landing"]["on_floor_at_last_frame"], at_rest=fl["landing"].get("at_rest"))
        try:
            crr = cc.analyse(run_dir, log=lambda *a, **k: None)
            out["creases"] = dict(phases=crr["phases"], criterion=crr["criterion"])
            verdicts["creases_hold_thrust"] = crr["criterion"]["phases_passed"]
        except Exception as e:  # noqa: BLE001 (a partial run: reported, not fatal)
            out["creases"] = None
            log(f"check_creases: {e}")
    else:
        out["leak_verdict"] = ("no leak" if not led["leak"]["steps_nonzero"] else
                               f"{led['leak']['steps_nonzero']} steps with a leak (floor gaps need the frames)")
        verdicts["leak"] = led["leak"]["steps_nonzero"] == 0 or None
    out["verdicts"] = verdicts
    report(out, log)
    return out


def paired_cost(run_a, run_b, log=print):
    """The cost of what run_a does and run_b does not (the same scene with logging.debug_check_penetration on and off):
    their ledgers' steps paired by number over the common steps, the paired differences of shell_ms (where the penetration
    sweep runs, once per step in the commit) and total_ms over the steps that ran the same number of shell solves in both
    (the particles make two runs differ a little, so the sweeps may), and that difference as a share of run_a's step."""
    def ledger(d):
        with open(os.path.join(d, "resolved_config.json")) as f:
            cfg = json.load(f)
        return read_table(os.path.join(d, cfg["coupling"].get("ledger_csv", "ledger.csv")))
    A, B = ledger(run_a), ledger(run_b)
    n = min(table_len(A), table_len(B))
    A, B = cut(A, n), cut(B, n)
    same_t = bool(np.allclose(A["t"], B["t"], rtol=0, atol=1e-12))
    eq = A["shell_solves"] == B["shell_solves"]
    ds, dt_ = (A["shell_ms"] - B["shell_ms"])[eq], (A["total_ms"] - B["total_ms"])[eq]
    out = dict(run_a=run_a, run_b=run_b, steps=n, same_times=same_t, steps_same_solves=int(eq.sum()),
               d_shell_ms_median=float(np.median(ds)), d_shell_ms_mean=float(ds.mean()),
               d_total_ms_median=float(np.median(dt_)), d_total_ms_mean=float(dt_.mean()),
               a_total_ms_mean=float(A["total_ms"].mean()), b_total_ms_mean=float(B["total_ms"].mean()),
               a_shell_ms_mean=float(A["shell_ms"].mean()), b_shell_ms_mean=float(B["shell_ms"].mean()),
               share_of_step=float(np.median(ds) / A["total_ms"][eq].mean()))
    log(f"paired over {n:,} steps ({out['steps_same_solves']:,} with the same shell solves; times equal: {same_t}): "
        f"shell_ms {out['a_shell_ms_mean']:.1f} vs {out['b_shell_ms_mean']:.1f} mean; the paired difference of shell_ms "
        f"median {out['d_shell_ms_median']:.2f} ms (mean {out['d_shell_ms_mean']:.2f}), of total_ms median "
        f"{out['d_total_ms_median']:.2f} ms (mean {out['d_total_ms_mean']:.2f}); {100 * out['share_of_step']:.2f} % of "
        f"the step ({out['a_total_ms_mean']:.1f} ms mean with, {out['b_total_ms_mean']:.1f} without)")
    return out


def rank_corr(a, b):
    """Spearman's rank correlation of two series."""
    ra, rb = np.argsort(np.argsort(a)), np.argsort(np.argsort(b))
    return float(np.corrcoef(ra, rb)[0, 1]) if len(a) > 2 else None


def split_report(run_dir, t_split, log=print):
    """The ledgers before and after t_split (a step by its midpoint): the cost per column, the sweeps and capped steps,
    the residual r_p and its scale dv, the pockets, J / h and mom_tan / h, the walls' motion per step (wall_move_cells)
    and the change of the wall count, the shell's work; the history of r_p, dv and the pockets per 10 frames; whether the
    J spikes coincide with the walls' motion (the rank correlation of J / h with wall_move_cells and with |d n_walls|,
    and the spikes' share of steps whose wall count changed)."""
    with open(os.path.join(run_dir, "resolved_config.json")) as f:
        cfg = json.load(f)
    dt = float(cfg["simulation"]["dt"])
    L = read_table(os.path.join(run_dir, cfg["coupling"].get("ledger_csv", "ledger.csv")))
    n = table_len(L)
    t, h = L["t"], L["h"]
    mid = t + 0.5 * h
    F = L["J_norm"] / h
    MT = L["mom_tan"] / h
    dw = np.r_[0, np.diff(L["n_walls"])]
    half = SPIKE_WINDOW // 2
    from numpy.lib.stride_tricks import sliding_window_view
    med = np.median(sliding_window_view(np.pad(F, half, mode="edge"), SPIKE_WINDOW), axis=1)
    spike = F > SPIKE_FACTOR * med
    out = dict(t_split=t_split, parts={})
    for name, s_ in (("before", mid < t_split), ("after", mid >= t_split)):
        if not s_.any():
            continue
        tot = L["total_ms"][s_]
        r = dict(steps=int(s_.sum()), t=[float(t[s_][0]), float((t + h)[s_][-1])],
                 sweeps_mean=float(L["sweeps"][s_].mean()), capped_share=float((L["capped"][s_] > 0).mean()),
                 pocket_steps_share=float((L["n_pockets"][s_] > 0).mean()), pockets_max=int(L["n_pockets"][s_].max()),
                 r_p_median=float(np.median(L["r_p"][s_])), r_p_p90=float(np.percentile(L["r_p"][s_], 90)),
                 dv_median=float(np.median(L["dv"][s_])), dv_p90=float(np.percentile(L["dv"][s_], 90)),
                 J_over_h_median=float(np.median(F[s_])), mom_tan_over_h_median=float(np.median(MT[s_])),
                 wall_move_cells_median=float(np.median(L["wall_move_cells"][s_])),
                 wall_move_cells_max=float(L["wall_move_cells"][s_].max()),
                 d_walls_abs_mean=float(np.abs(dw[s_]).mean()), spikes=int(spike[s_].sum()),
                 total_ms_mean=float(tot.mean()), total_ms_median=float(np.median(tot)),
                 shell_solves_mean=float(L["shell_solves"][s_].mean()), shell_newton_mean=float(L["shell_newton"][s_].mean()),
                 shell_pcg_mean=float(L["shell_pcg_iters"][s_].mean()),
                 poisson_iters_mean=float(L["poisson_iters_mean"][s_].mean()),
                 corr_J_wall_move=rank_corr(F[s_], L["wall_move_cells"][s_]),
                 corr_J_d_walls=rank_corr(F[s_], np.abs(dw[s_])),
                 spikes_with_wall_change=int((spike[s_] & (dw[s_] != 0)).sum()),
                 steps_with_wall_change_share=float((dw[s_] != 0).mean()))
        for c in COST_COLUMNS:
            r[c + "_mean"] = float(L[c][s_].mean())
        out["parts"][name] = r
    hist = []
    fr = np.floor(mid / dt).astype(int)
    for k0 in range(0, int(fr.max()) + 1, 10):
        s_ = (fr >= k0) & (fr < k0 + 10)
        if s_.any():
            hist.append(dict(frames=[k0 + 1, k0 + 10], r_p_median=float(np.median(L["r_p"][s_])),
                             dv_median=float(np.median(L["dv"][s_])), capped_share=float((L["capped"][s_] > 0).mean()),
                             pockets_max=int(L["n_pockets"][s_].max()), J_over_h_median=float(np.median(F[s_])),
                             mom_tan_over_h_median=float(np.median(MT[s_]))))
    out["history"] = hist
    log(f"| part | steps | sweeps | capped | pocket steps (max pockets) | r_p median (p90) m/s | dv median (p90) m/s | J/h median (N) | "
        f"mom_tan/h median (N) | wall_move_cells median (max) | shell | air | Robin | commit | total ms mean (median) | shell solves, "
        f"Newton, PCG per step | Poisson its |")
    log("| --- | ---: | ---: | ---: | --- | --- | --- | ---: | ---: | --- | ---: | ---: | ---: | ---: | --- | --- | ---: |")
    for name, r in out["parts"].items():
        log(f"| {name} {t_split:g} s ({r['t'][0]:.3f}-{r['t'][1]:.3f}) | {r['steps']:,} | {r['sweeps_mean']:.2f} | "
            f"{100 * r['capped_share']:.1f} % | {100 * r['pocket_steps_share']:.1f} % ({r['pockets_max']}) | "
            f"{r['r_p_median']:.2e} ({r['r_p_p90']:.2e}) | {r['dv_median']:.2e} ({r['dv_p90']:.2e}) | {r['J_over_h_median']:.3f} | "
            f"{r['mom_tan_over_h_median']:.4f} | {r['wall_move_cells_median']:.4f} ({r['wall_move_cells_max']:.4f}) | "
            f"{r['shell_ms_mean']:.1f} | {r['air_ms_mean']:.1f} | {r['robin_ms_mean']:.1f} | {r['commit_ms_mean']:.1f} | "
            f"{r['total_ms_mean']:.1f} ({r['total_ms_median']:.1f}) | {r['shell_solves_mean']:.2f}, {r['shell_newton_mean']:.1f}, "
            f"{r['shell_pcg_mean']:,.0f} | {r['poisson_iters_mean']:.1f} |")
    for name, r in out["parts"].items():
        log(f"{name}: J/h against wall_move_cells: rank correlation {r['corr_J_wall_move']:.3f}; against |d n_walls| "
            f"{r['corr_J_d_walls']:.3f}; {r['spikes']} spikes, {r['spikes_with_wall_change']} of them at a step whose wall count "
            f"changed ({100 * r['steps_with_wall_change_share']:.1f} % of all the part's steps change it)")
    log("| frames | r_p median (m/s) | dv median (m/s) | capped | pockets (max) | J/h median (N) | mom_tan/h median (N) |")
    log("| --- | ---: | ---: | ---: | ---: | ---: | ---: |")
    for r in hist:
        log(f"| {r['frames'][0]}-{r['frames'][1]} | {r['r_p_median']:.2e} | {r['dv_median']:.2e} | {100 * r['capped_share']:.0f} % | "
            f"{r['pockets_max']} | {r['J_over_h_median']:.3f} | {r['mom_tan_over_h_median']:.4f} |")
    return out


def watch(run_dir, log_path=None, log=print):
    """The running run's health from the ledgers, the log (default <run>/aero_run.log, or the one --log names) and its last
    two frames."""
    with open(os.path.join(run_dir, "resolved_config.json")) as f:
        cfg = json.load(f)
    log_path = log_path or os.path.join(run_dir, "aero_run.log")
    require_log(cfg, log_path)
    dt = float(cfg["simulation"]["dt"])
    L = read_table(os.path.join(run_dir, cfg["coupling"].get("ledger_csv", "ledger.csv")))
    A = read_table(os.path.join(run_dir, "air_ledger.csv"))
    n = table_len(L)
    b = L["mom_err_bound"]
    conv = L["capped"] == 0
    ratio = np.where(b > 0, L["mom_err"] / np.where(b > 0, b, 1.0), 0.0)
    nonfinite = {k: int((~np.isfinite(v)).sum()) for k, v in L.items() if (~np.isfinite(v)).any()}
    tot = L["total_ms"]
    last1000 = tot[-1000:]
    out = dict(steps=n, t=float(L["t"][-1] + L["h"][-1]), h_last=float(L["h"][-1]), h_min=float(L["h"].min()),
               redo=int(L["redo"].sum()), flagged=int((L["flagged"] > 0).sum()), capped=int((L["capped"] > 0).sum()),
               mom_ratio_max_converged=float(ratio[conv].max()) if conv.any() else None,
               sweeps_mean_last1000=float(L["sweeps"][-1000:].mean()), ms_per_step_last1000=float(last1000.mean()),
               hours_so_far=float(tot.sum() / 3.6e6), leak_steps=int((L["leak_sum_m3"] != 0).sum()),
               walls_last=int(L["n_walls"][-1]), nonfinite=nonfinite,
               air_rows=table_len(A), leaf_cells_last=int(A["n_leaf_cells"][-1]) if table_len(A) else None,
               max_speed_air=float(A["max_speed"].max()) if table_len(A) else None,
               sweep_violations=len(log_violations(log_path)))
    fr = run_frames(run_dir)
    if len(fr) >= 3:
        V, F, _ = cc.load_plane()
        m = ct.lumped_masses(V, F)
        m /= m.sum()
        nv = len(V)
        try:                       # the newest frame may be being written: then the two before it
            Xa, Xb = read_frame(run_dir, fr[-2])[0][:nv], read_frame(run_dir, fr[-1])[0][:nv]
        except Exception:  # noqa: BLE001
            fr = fr[:-1]
            Xa, Xb = read_frame(run_dir, fr[-2])[0][:nv], read_frame(run_dir, fr[-1])[0][:nv]
        v = (Xb - Xa) / ((fr[-1] - fr[-2]) * dt)
        out.update(frame=fr[-1], com=(m @ Xb).round(4).tolist(), v_com=(m @ v).round(4).tolist(),
                   speed=float(np.linalg.norm(m @ v)), v_max=float(np.linalg.norm(v, axis=1).max()),
                   finite=bool(np.isfinite(Xb).all()))
    log(json.dumps(out))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's output directory")
    ap.add_argument("--log", default=None,
                    help="the run's console log (default <run>/aero_run.log; required when the scene's penetration sweep "
                         "is on)")
    ap.add_argument("--json", default=None, help="write the numbers to this JSON file")
    ap.add_argument("--no-geometry", action="store_true", help="the ledgers only (no frames, no creases)")
    ap.add_argument("--baseline", default=None,
                    help="the shell-only throw's run directory, with its check_throw.json (check_throw.py --json; refused "
                         "without it), to compare the release with")
    ap.add_argument("--watch", action="store_true", help="a running run's health (the ledgers and the last two frames)")
    ap.add_argument("--until", type=float, default=None,
                    help="the ledgers' steps that end by this time (s) only (the frames are not cut: use --no-geometry)")
    ap.add_argument("--ab", default=None,
                    help="pair this run's steps with those of the same scene run without the penetration sweep (the "
                         "sweep's cost); nothing else is analysed")
    ap.add_argument("--split", type=float, default=None,
                    help="the ledgers before and after this time (s), and the histories per 10 frames; nothing else")
    ap.add_argument("--frames", default=None,
                    help="A:B, print the frames A to B one row each (the release table; with --baseline the no-air throw's)")
    a = ap.parse_args(argv)
    frames = None
    if a.frames:
        try:
            frames = tuple(int(x) for x in a.frames.split(":"))
            assert len(frames) == 2 and 0 <= frames[0] <= frames[1]
        except (ValueError, AssertionError):
            ap.error("--frames takes A:B, two frame numbers, A <= B")
    if a.split is not None:
        out = split_report(a.run, a.split)
        if a.json:
            with open(a.json, "w") as f:
                json.dump(out, f, indent=1)
        return 0
    if a.ab:
        out = paired_cost(a.run, a.ab)
        if a.json:
            with open(a.json, "w") as f:
                json.dump(out, f, indent=1)
        return 0
    try:
        if a.watch:
            watch(a.run, a.log)
            return 0
        out = analyse(a.run, a.log, not a.no_geometry, a.baseline, until=a.until, frames=frames)
    except MissingInput as e:
        print(f"check_teaser.py: FAIL: {e}", file=sys.stderr)
        return 2
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1, default=float)
    v = out["verdicts"]
    ok = v["mom_err"] and v["nonfinite"] and v.get("hand", True) and v.get("self_intersections", True) and \
        v.get("floor_never_below", True) and v.get("leak", True) is not False and v["sweep_reports"] == 0
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
