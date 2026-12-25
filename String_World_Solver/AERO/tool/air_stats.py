"""Per-step cost tables from air_run output directories, and the jet's vortices from dumps.

usage: python tool/air_stats.py OUTPUT_DIR [STDOUT_LOG]
       python tool/air_stats.py --bench RUN_DIR [RUN_DIR ...] [--last N] [--csv OUT.csv]
       python tool/air_stats.py --jet DUMP [DUMP ...] [--outlet X Y Z] [--length L] [--radius R] [--planes X ...]
                                [--flux-radius R]
(--bench and --jet may stand anywhere among the arguments; without either the first form applies.)

OUTPUT_DIR [STDOUT_LOG] (S1's cost table, doc/aero-s1-measurements.md section 3): the per-frame table from Cirrus's
logs/simulator_stat_*.txt and logs/frame_driver_info*.txt, and, when the run's stdout is given too, per-step statistics over every
step. What the files hold (src/cirrus/src/FluidEuler.h, src/cirrus/common/Driver.cpp):
- simulator_stat_NNNN.txt: the milliseconds of the LAST step of frame NNNN. Every timer is assigned, not
  accumulated, in each step, and Output() writes the file after the frame's last step; the values are whole
  milliseconds (CPUTimer's default unit). "total leaf cells" is leaf tiles x 512. `projection` is the MGPCG
  solve only, `advance` the whole step (reseeding .. projection plus everything between them).
- frame_driver_infoNNNN.txt: `Iterations` = the frame's step count, `Frame time` = wall seconds of all its steps.
  It is written when the frame is done, so a frame without one is incomplete (a run that was stopped).
So a stat value is already a per-step value (it is not divided by the step count); the table adds the frame's
wall time per step as the cross-check. The stdout log carries every step (the phase timers, `frame N dt`, the
MGPCG iteration count, the driver's per-step wall time `cost`), so the means over all steps come from it.
The driver shortens the last two steps of every frame to land on the frame end (the last to the remainder, the
one before to half of it), so the step-size statistics use the other steps, the ones the CFL number set; from
those the largest speed in the domain follows: dt = cfl*dx/vmax with dx = (1/8)/2^fine_level (h0 = 1/8 in
FluidEuler::init). The printed `CFL=` is no help here: the driver computes it before it shortens a step.
A run through air::AirSolver (a box scene with sheets or solids, src/air/README.md, Run a scene) prints the same lines, the MGPCG
lines of a step's Robin solves before its commit's (a step's MGPCG times and iterations are summed) and a probed step's `probe at
step` line; its own timers (the walls, the components, the Robin solves, the probe, the commit) are in its ledger, which --bench
reads.

--bench (S2's cost benchmark: doc/aero-s2-spec.md section 6, doc/aero-s2-measurements.md section 6). RUN_DIR is an air_run output
directory of a scene with "ledger": true (ledger.csv, src/air/air_ledger.h; config.json; J_per_step.csv with sheets), and beside it,
when they exist, RUN_DIR.log (the run's stdout and stderr) and RUN_DIR_gpu.csv (nvidia-smi --query-gpu=timestamp,memory.used,
memory.total,utilization.gpu --format=csv -lms 200, sampled from before the run's start to its end). Per run:
- per frame (the steps whose start t lies in [f / fps, (f + 1) / fps)): the steps; the CFL-set step size h (the frame's steps but its
  last two, which the Driver shortens to land on the frame's end), its median, and the largest speed of the ledger's max_speed;
  the leaf cells and the particles at the frame's last step (the summary's are the largest over its frames); and the mean per
  step of: advect = reseeding_ms + particle_advection_ms + adaptive_ms + p2g_ms + nfm_ms (Cirrus's phases; adaptive_ms includes
  the wall build); walls = walls_ms (the wall build, which adaptive_ms also holds, the walls' upload and their gauge terms); comp
  = components_ms; robin = robin_ms; probe = probe_ms (a probed step's cost spread over every step: amortized); commit =
  commit_ms; and total, the step's wall time from RUN_DIR.log (the Driver's `Iteration ... cost`: the CFL query, the step and its
  ledger row; a frame's dump is not in it), else the sum of the columns but walls;
- over the last N complete frames (--last N, default every frame): per column the median of the frames' per-step means with their
  smallest and largest (the spread); the per-step phase means over those frames' steps, and nfm_ms and the total per flow-map
  phase; the solves: the step's MGPCG time from the log (its `MGPCG: N ms` lines, the commit's solve and a pocket's Robin solves)
  with the ledger's commit_iters, and a probe solve's time and iterations, a third of probe_ms and probe_iters on the probed
  steps; the step's impulse on the sheet per flow-map phase (J_per_step.csv, the phase's sum of J over its sum of h: the mean
  force, N; over those frames but the run's first, the start, when there are others), phase 0 against the mean of the other
  phases' forces |F|; the steps per simulated second 1 / h (h the median CFL-set step) and the hours per simulated second, steps
  per simulated second x the median total per step, at that step and at S2 section 6's (20,500 steps per simulated second at L_b
  6, 10,250 at L_b 5); the GPU memory: the largest `Using CUDA Memory ... used` of the log
  (cudaMemGetInfo after each step, the whole device), and from the samples the first (before the run), the largest and their
  difference (the run's own, if nothing else on the device changed), and the mean utilization; the particle vector's growths (the
  log's `particles: N needed, capacity A grown to B`);
- the verdict against S2 section 6's budget at the scene's L_b (L_b 6: at most 1.5 M leaf cells, 10 M particles, 250 ms per step,
  14 GiB, 1.42 h per simulated second; L_b 5: 0.3 M, 2 M, 80 ms, 0.23 h, and 14 GiB, which section 6 states at L_b 6): the largest
  leaf cells and particles over the summary's frames, the median total, the samples' peak less their first value, and the hours at
  the measured step.
Then one line per run (the matrix) and, with --csv, every run's numbers as a CSV file.

--jet (the jet's vortices; S2 section 6, the flow-map stride's effect): for each AIRDUMP2 dump, over the INTERIOR leaf cells whose
centre lies within --radius (default 0.15 m) of the dryer's axis (along +x through --outlet, default 1.075 1.0 1.0 m: the outlet of
app/config/air/teaser_sheet.json's dryer) and between the outlet and --length (default 0.6 m) downstream of it: the largest vorticity
|omega| (the dump's vor) and where, the enstrophy sum |omega|^2 V, the kinetic energy sum rho |u|^2 V / 2 (u at the cell centres,
rho 1.2 kg/m^3), and the dye front, the largest x of a cell whose dye exceeds 0.05. With --planes X ..., also the jet's momentum flux
through each plane x = X: rho sum u_x^2 A over the lower x faces lying on the plane (to 1e-9 m) of the INTERIOR leaf cells whose centre
lies within --flux-radius (default 0.25 m) of the axis, u_x the face's own value, A its cell's face area, with the faces' total area
(a plane that is a cell face at every level from 2 on, a multiple of 1/32 m at coarse_level 1, misses only coarser leaves, where the
jet's u_x is near 0; the area printed shows the coverage). An inviscid round jet keeps the flux of rho u_x^2 + p - p_inf, of which this
is the first term (the outlet's rho U^2 pi R^2 is 0.217 N for the 12 m/s dryer of teaser_sheet.json). (--jet reads dumps through
tool/air_v3.py's Cells; it stays here beside --bench, whose runs it reads.)
"""
import argparse
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from air_ledger import read_ledger  # noqa: E402

FIELDS = ["reseeding", "particle_advection", "adaptive", "p2g", "projection", "nfm_advection", "advance"]
ANSI = re.compile(r"\x1b\[[0-9;]*m")
NUM = r"([-+0-9.eE]+)"

# stdout: the phase timers print "<name>: <int>ms" (fmt::print, no prefix); map them to the stat fields
LOG_TIMERS = {"reseeding and remove particles in solid": "reseeding",
              "reset all particles impulse": "reset_impulse",
              "reset newly sampled particles impulse": "reset_impulse",
              "Advect particles": "particle_advection",
              "adapt with particles": "adaptive",
              "P2G": "p2g",
              "MGPCG": "projection",
              "NFM advection": "nfm_advection"}
LOG_FIELDS = ["reseeding", "reset_impulse", "particle_advection", "adaptive", "p2g", "projection", "nfm_advection"]
TIMER_LINE = re.compile(r"^(" + "|".join(re.escape(k) for k in LOG_TIMERS) + r"): (\d+)ms", re.M)
STEP_START = re.compile(r"frame (\d+) dt " + NUM)
ITERATION = re.compile(rf"Iteration {NUM}/{NUM}s with CFL={NUM}, cost {NUM}s")
CUDA_MEMORY = re.compile(rf"Using CUDA Memory: total {NUM}G, free {NUM}G, used {NUM}G")
GROWTH = re.compile(r"particles: (\d+) needed, capacity (\d+) grown to (\d+)")

# --bench: the ledger's timers in the table's columns
ADVECT = ["reseeding_ms", "particle_advection_ms", "adaptive_ms", "p2g_ms", "nfm_ms"]
COLUMNS = {"advect": ADVECT, "walls": ["walls_ms"], "comp": ["components_ms"], "robin": ["robin_ms"], "probe": ["probe_ms"],
           "commit": ["commit_ms"]}
# S2 section 6's budget per L_b: leaf cells, particles, ms per step, GiB (stated at L_b 6), hours per simulated second, and the
# steps per simulated second it assumes (h = 0.5 x 1.95 mm / 20 m/s at L_b 6, twice that at L_b 5)
BUDGET = {6: dict(cells=1.5e6, particles=10e6, ms=250.0, gib=14.0, hours=1.42, steps=20500),
          5: dict(cells=0.3e6, particles=2e6, ms=80.0, gib=14.0, hours=0.23, steps=10250)}


def parse_stat(path):
    text = path.read_text()
    row = {"frame": int(re.search(r"^frame (\d+)", text, re.M).group(1)),
           "particles": int(re.search(r"^total particles (\d+)", text, re.M).group(1)),
           "cells": int(re.search(r"^total leaf cells (\d+)", text, re.M).group(1))}
    for f in FIELDS:
        m = re.search(rf"^{f}(?:[ _]time)? {NUM} ms", text, re.M)   # "reseeding time", "p2g_time", ...
        if not m:
            raise ValueError(f"{path}: no '{f}' line")
        row[f] = float(m.group(1))
    return row


def parse_driver(path):
    text = path.read_text()
    return (int(re.search(r"^Frame: (\d+)", text, re.M).group(1)),
            int(re.search(r"^Iterations: (\d+)", text, re.M).group(1)),
            float(re.search(rf"^Frame time \(seconds\): {NUM}", text, re.M).group(1)))


def parse_log(path):
    """One dict per finished step: frame, dt (s, as printed by Cirrus), the phase ms (a step's MGPCG lines summed: an AirSolver
    step prints its Robin solves' before its commit's), iters (summed likewise), wall ms, gpu_used_gb."""
    text = ANSI.sub("", Path(path).read_text(errors="replace"))
    starts = list(STEP_START.finditer(text))
    steps = []
    for k, m in enumerate(starts):
        chunk = text[m.start(): starts[k + 1].start() if k + 1 < len(starts) else len(text)]
        step = {"frame": int(m.group(1)), "dt": float(m.group(2))}
        for name, ms in TIMER_LINE.findall(chunk):
            field = LOG_TIMERS[name]
            step[field] = step.get(field, 0) + int(ms) if field == "projection" else int(ms)
        its = re.findall(r"at (\d+) iters", chunk)
        wall = ITERATION.search(chunk)
        mem = CUDA_MEMORY.search(chunk)
        if not (its and wall and mem and all(f in step for f in LOG_FIELDS)):
            continue          # the step a stopped run was in
        step.update(iters=sum(int(i) for i in its), wall=1000 * float(wall.group(4)), gpu_gb=float(mem.group(3)))
        steps.append(step)
    return steps


def mean(xs):
    xs = list(xs)
    return sum(xs) / len(xs)


def frame_table(rows, driver):
    print("per frame, ms of the frame's LAST step (simulator_stat); steps and frame_s from frame_driver_info\n")
    print(f"{'frame':>5} {'steps':>5} {'frame_s':>8} {'wall_ms/step':>12} {'cells':>10} {'particles':>10} "
          + " ".join(f"{f:>{len(f)}}" for f in FIELDS))
    for r in rows:
        n, sec = driver.get(r["frame"], (None, None))
        head = (f"{r['frame']:>5} {n:>5} {sec:8.3f} {1000 * sec / n:12.1f}" if n else f"{r['frame']:>5} {'-':>5} {'-':>8} {'-':>12}")
        print(f"{head} {r['cells']:>10} {r['particles']:>10} " + " ".join(f"{r[f]:{len(f)}.0f}" for f in FIELDS))
    used = [r for r in rows if r["frame"] >= 2 and driver.get(r["frame"])]
    if used:
        n_tot = sum(driver[r["frame"]][0] for r in used)
        sec_tot = sum(driver[r["frame"]][1] for r in used)
        print(f"{'mean':>5} {n_tot / len(used):5.1f} {sec_tot / len(used):8.3f} {1000 * sec_tot / n_tot:12.1f} "
              f"{mean(r['cells'] for r in used):10,.0f} {mean(r['particles'] for r in used):10,.0f} "
              + " ".join(f"{mean(r[f] for r in used):{len(f)}.1f}" for f in FIELDS) + "   <- frames >= 2 (wall_ms/step: total seconds / total steps)")


def step_tables(steps, driver, cfg):
    fps = cfg.get("driver", {}).get("fps")
    cfl = cfg.get("driver", {}).get("cfl")
    fine = cfg.get("scene", {}).get("fine_level")
    dx = (1 / 8) / 2 ** fine if fine is not None else None
    frames = sorted({s["frame"] for s in steps})
    by_frame = {fr: [s for s in steps if s["frame"] == fr] for fr in frames}
    complete = set(driver) if driver else set(frames[:-1])

    def cfl_steps(fr):    # the driver shortens the last two steps of a finished frame
        return by_frame[fr][:-2] if fr in complete else by_frame[fr]

    def vmax(dt):
        return cfl * dx / dt if (cfl and dx) else float("nan")

    print("\nper step, from the stdout log: per frame, the mean over its steps in ms (the timers are whole milliseconds)")
    print("  reseed = reseeding, reset = reset_impulse, padv = particle_advection, adapt = adaptive, proj = projection,")
    print("  nfm = nfm_advection, wall = the driver's `Iteration ... cost`; dt_set = dt of the steps the CFL number set\n")
    cols = LOG_FIELDS + ["wall"]
    short = {"reseeding": "reseed", "reset_impulse": "reset", "particle_advection": "padv", "adaptive": "adapt", "p2g": "p2g",
             "projection": "proj", "nfm_advection": "nfm", "wall": "wall"}
    print(f"{'frame':>5} {'steps':>5} {'dt_ms':>7} {'dt_set min':>10} {'dt_set max':>10} {'vmax':>6} {'iters min/mean/max':>19} "
          + " ".join(f"{short[c]:>7}" for c in cols))
    for fr in frames:
        ss = by_frame[fr]
        cs = cfl_steps(fr)
        its = [s["iters"] for s in ss]
        if fr in driver and driver[fr][0] != len(ss):
            print(f"warning: frame {fr}: {len(ss)} steps in the log, Iterations: {driver[fr][0]} in frame_driver_info")
        dts = [1000 * s["dt"] for s in cs]
        dtc = f"{min(dts):10.4f} {max(dts):10.4f}" if dts else f"{'-':>10} {'-':>10}"
        vm = f"{vmax(min(s['dt'] for s in cs)):6.1f}" if cs else f"{'-':>6}"
        note = "" if (fr in complete) else "   <- incomplete: the run stopped in this frame"
        print(f"{fr:>5} {len(ss):>5} {1000 * mean(s['dt'] for s in ss):7.4f} {dtc} {vm} "
              f"{min(its):>6}/{mean(its):>5.1f}/{max(its):<5} " + " ".join(f"{mean(s[c] for s in ss):7.1f}" for c in cols) + note)
    used_frames = [fr for fr in frames if fr >= 2 and fr in complete]
    used = [s for fr in used_frames for s in by_frame[fr]]
    if not used:
        return
    nfr = len(used_frames)
    span = f"{used_frames[0]}..{used_frames[-1]}" if used_frames == list(range(used_frames[0], used_frames[-1] + 1)) else str(used_frames)
    cdt = [1000 * s["dt"] for fr in used_frames for s in cfl_steps(fr)]
    its = [s["iters"] for s in used]
    print(f"\nover all {len(used)} steps of the {nfr} complete frames >= 2 (frames {span}):")
    print(f"  steps per frame        {len(used) / nfr:.2f} (mean)"
          + (f"  ->  {len(used) / nfr * fps:,.0f} steps per simulated second at {fps:g} frames per second" if fps else ""))
    print(f"  dt (ms), all steps     mean {1000 * mean(s['dt'] for s in used):.4f}  (= frame duration / steps)")
    if cdt:
        print(f"  dt (ms), CFL-set steps min {min(cdt):.4f}  median {statistics.median(cdt):.4f}  mean {mean(cdt):.4f}  max {max(cdt):.4f}"
              f"  ({len(cdt)} steps; not the last two of a frame)")
        print(f"  vmax (m/s) = cfl*dx/dt max {vmax(min(cdt) / 1000):.1f}  median {vmax(statistics.median(cdt) / 1000):.1f}  (cfl {cfl}, dx {dx * 1000:.4f} mm)")
    print(f"  MGPCG iterations       min {min(its)}  mean {mean(its):.2f}  max {max(its)}")
    print(f"  GPU memory in use (cudaMemGetInfo after each step, whole device, all steps of the log)  max {max(s['gpu_gb'] for s in steps):.3f} GiB")
    print("  mean ms per step:")
    total = 0.0
    for c in LOG_FIELDS:
        v = mean(s[c] for s in used)
        total += v
        print(f"    {c:>18}: {v:10.2f}")
    wall = mean(s["wall"] for s in used)
    print(f"    {'sum of the timers':>18}: {total:10.2f}")
    print(f"    {'unattributed':>18}: {wall - total:10.2f}   (step wall minus the timers: node velocities, divergence, gradient, vorticity, BC, CFL)")
    print(f"    {'step wall (cost)':>18}: {wall:10.2f}   (driver's `Iteration ... cost`: CFL query + Advance)")
    dr = [driver[f] for f in sorted(driver) if f >= 2]
    if dr:
        print(f"    {'frame wall/step':>18}: {1000 * sum(d[1] for d in dr) / sum(d[0] for d in dr):10.2f}   (frame_driver_info: total seconds / total steps)")


# ------------------------------------------------------------------------------------------------------------------- --bench

def bench_fail(msg):
    sys.exit(f"air_stats: {msg}")   # message on stderr, exit code 1


def read_bench_log(path):
    """RUN_DIR.log -> (per finished step in order: its wall ms from the Driver's `Iteration ... cost` line and its MGPCG ms, the
    sum of its `MGPCG: N ms` lines (the commit's solve, and the Robin solves' of a step with a pocket); the largest `used` GiB; the
    particle vector's growths); ([], [], nan, []) without the file"""
    if not path.is_file():
        return [], [], float("nan"), []
    text = ANSI.sub("", path.read_text(errors="replace"))
    starts = list(STEP_START.finditer(text))
    walls, solves = [], []
    for k, m in enumerate(starts):
        chunk = text[m.start(): starts[k + 1].start() if k + 1 < len(starts) else len(text)]
        wall = ITERATION.search(chunk)
        if not wall:
            continue          # the step a stopped run was in
        walls.append(1000 * float(wall.group(4)))
        solves.append(sum(int(ms) for name, ms in TIMER_LINE.findall(chunk) if name == "MGPCG"))
    used = [float(m.group(3)) for m in CUDA_MEMORY.finditer(text)]
    growths = [tuple(int(g) for g in m.groups()) for m in GROWTH.finditer(text)]
    return walls, solves, (max(used) if used else float("nan")), growths


def read_gpu_samples(path):
    """RUN_DIR_gpu.csv (nvidia-smi's csv: timestamp, memory.used [MiB], memory.total [MiB], utilization.gpu [%]) -> (the first
    used MiB, the largest, the mean utilization %, the samples); Nones without the file or samples"""
    if not path.is_file():
        return None
    used, util = [], []
    with open(path, newline="") as f:
        for row in csv.reader(f):
            if len(row) < 4 or not row[1].strip().split()[0].isdigit():
                continue   # the header, or a line nvidia-smi cut short when it was stopped
            used.append(int(row[1].split()[0]))
            util.append(int(row[3].split()[0]) if row[3].split() and row[3].split()[0].isdigit() else 0)
    if not used:
        return None
    return used[0], max(used), sum(util) / len(util), len(used)


def read_impulse_rows(path):
    """J_per_step.csv -> {step: (h, Jx, Jy, Jz)}, {} without the file"""
    if not path.is_file():
        return {}
    with open(path, newline="") as f:
        return {int(r["step"]): (float(r["h"]), float(r["Jx"]), float(r["Jy"]), float(r["Jz"])) for r in csv.DictReader(f)}


def spread(values):
    """(median, min, max) of a list"""
    return statistics.median(values), min(values), max(values)


def bench_run(run, last):
    """one benchmark run's numbers (see the docstring, --bench), as a dict"""
    header, names, rows = read_ledger(run / "ledger.csv")
    try:
        cfg = json.loads((run / "config.json").read_text())
        fps = float(cfg["driver"]["fps"])
    except (OSError, KeyError, ValueError) as e:
        bench_fail(f"{run}/config.json: {e}")
    need = ["step", "t", "h", "phase", "n_leaf_cells", "n_particles", "max_speed"] + [c for cs in COLUMNS.values() for c in cs]
    missing = [c for c in need if c not in rows]
    if missing:
        bench_fail(f"{run}/ledger.csv lacks the columns {', '.join(missing)}")
    n = len(rows["step"])
    level = int(float(header.get("fine_level", "nan")))
    walls, solves, used_gib, growths = read_bench_log(Path(str(run) + ".log"))
    if walls and len(walls) != n:
        print(f"warning: {run}: {len(walls)} `Iteration ... cost` lines in the log for {n} ledger rows; the first {min(n, len(walls))} are paired")
    frame_of = [math.floor(t * fps + 1e-6) for t in rows["t"]]
    end = rows["t"][-1] + rows["h"][-1]
    frames = sorted(set(frame_of))
    complete = [f for f in frames if f != frames[-1] or abs(end - (f + 1) / fps) < 1e-9]
    chosen = complete[-last:] if last else complete
    if not chosen:
        bench_fail(f"{run}: no complete frame")
    per_frame = []
    for f in frames:
        idx = [i for i in range(n) if frame_of[i] == f]
        cfl = idx[:-2] if f in complete else idx
        rec = {"frame": f, "steps": len(idx), "complete": f in complete,
               "h_ms": statistics.median(rows["h"][i] for i in cfl) * 1000 if cfl else float("nan"),
               "vmax": max(rows["max_speed"][i] for i in idx),
               "cells": rows["n_leaf_cells"][idx[-1]], "particles": rows["n_particles"][idx[-1]]}
        for col, parts in COLUMNS.items():
            rec[col] = mean(sum(rows[c][i] for c in parts) for i in idx)
        paired = [i for i in idx if i < len(walls)]
        rec["mgpcg"] = mean(solves[i] for i in idx) if walls and len(paired) == len(idx) else float("nan")
        if walls and len(paired) == len(idx):
            rec["total"] = mean(walls[i] for i in idx)
        else:   # no log: the sum of the timers (walls_ms is partly inside adaptive_ms, so it is left out)
            rec["total"] = mean(sum(rows[c][i] for col, parts in COLUMNS.items() if col != "walls" for c in parts) for i in idx)
        rec["cfl_h"] = [rows["h"][i] for i in cfl]
        rec["idx"] = idx
        per_frame.append(rec)
    sel = [r for r in per_frame if r["frame"] in chosen]
    steps_sel = [i for r in sel for i in r["idx"]]
    out = {"run": run.name, "dir": run, "level": level, "ppc": int(float(header.get("particles_per_cell", "nan"))),
           "stride": int(float(header.get("flowmap_stride", "nan"))), "life": float(header.get("particle_life", "nan")),
           "steps": n, "frames": per_frame, "chosen": chosen, "has_log": bool(walls), "growths": growths}
    for col in list(COLUMNS) + ["total", "mgpcg"]:
        out[col] = spread([r[col] for r in sel])
    out["commit_iters"] = mean(rows["commit_iters"][i] for i in steps_sel) if "commit_iters" in rows else float("nan")
    probed = [i for i in steps_sel if rows.get("probe") and rows["probe"][i] == 1]
    out["probe_solve_ms"] = mean(rows["probe_ms"][i] / 3 for i in probed) if probed else float("nan")
    out["probe_solve_iters"] = mean(rows["probe_iters"][i] / 3 for i in probed) if probed else float("nan")
    out["n_probed"] = len(probed)
    out["steps_per_frame"] = statistics.median(r["steps"] for r in sel)
    cfl_h = [h for r in sel for h in r["cfl_h"]]
    out["h_ms"] = statistics.median(cfl_h) * 1000 if cfl_h else float("nan")
    out["vmax"] = max(r["vmax"] for r in sel)
    out["cells"] = max(r["cells"] for r in sel)
    out["particles"] = max(r["particles"] for r in sel)
    out["phase_means"] = {c: mean(rows[c][i] for i in steps_sel) for c in ADVECT + ["walls_ms", "components_ms", "robin_ms",
                                                                                     "probe_ms", "commit_ms"]}
    if walls:
        out["phase_means"]["total"] = mean(walls[i] for i in steps_sel if i < len(walls))
    phases = sorted({int(rows["phase"][i]) for i in steps_sel})
    out["nfm_by_phase"] = {p: mean(rows["nfm_ms"][i] for i in steps_sel if int(rows["phase"][i]) == p) for p in phases}
    if walls:
        out["total_by_phase"] = {p: mean(walls[i] for i in steps_sel if int(rows["phase"][i]) == p and i < len(walls)) for p in phases}
    imp = read_impulse_rows(run / "J_per_step.csv")
    force = {}
    loaded = [i for r in sel if r["frame"] != frames[0] or len(sel) == 1 for i in r["idx"]]   # the first frame holds the start
    out["force_frames"] = sorted({frame_of[i] for i in loaded})
    for p in phases:   # the ledger's row and J_per_step.csv's line of a step by its number, the ledger's step column
        ks = [i for i in loaded if int(rows["phase"][i]) == p and int(rows["step"][i]) in imp]
        if ks:
            hs = sum(imp[int(rows["step"][i])][0] for i in ks)
            force[p] = tuple(sum(imp[int(rows["step"][i])][a] for i in ks) / hs for a in (1, 2, 3))
    out["force_by_phase"] = force
    others = [math.sqrt(sum(c * c for c in force[p])) for p in force if p != 0]
    out["phase0_ratio"] = (math.sqrt(sum(c * c for c in force[0])) / mean(others)) if (0 in force and others) else float("nan")
    out["steps_per_s"] = 1000 / out["h_ms"] if out["h_ms"] > 0 else float("nan")
    out["hours"] = out["steps_per_s"] * out["total"][0] / 1000 / 3600
    b = BUDGET.get(level)
    out["hours_spec"] = b["steps"] * out["total"][0] / 1000 / 3600 if b else float("nan")
    out["gpu_log_gib"] = used_gib
    smi = read_gpu_samples(Path(str(run) + "_gpu.csv"))
    out["gpu"] = smi
    if smi:
        out["gpu_peak_gib"], out["gpu_base_gib"] = smi[1] / 1024, smi[0] / 1024
        out["gpu_own_gib"] = (smi[1] - smi[0]) / 1024
    else:
        out["gpu_peak_gib"] = out["gpu_base_gib"] = out["gpu_own_gib"] = float("nan")
    verdict = {}
    if b:
        verdict["cells"] = out["cells"] <= b["cells"]
        verdict["particles"] = out["particles"] <= b["particles"]
        verdict["ms"] = out["total"][0] <= b["ms"]
        verdict["gib"] = (out["gpu_own_gib"] <= b["gib"]) if smi else None
        verdict["hours"] = out["hours"] <= b["hours"]
    out["verdict"] = verdict
    return out


def yes(v):
    return "-" if v is None else ("pass" if v else "FAIL")


def print_bench_run(r):
    b = BUDGET.get(r["level"])
    print(f"=== {r['run']} ({r['dir'].as_posix()}): fine_level {r['level']}, particles_per_cell {r['ppc']}, flowmap_stride {r['stride']}, "
          f"particle_life {r['life']:g} s; {r['steps']} steps; total from {'the log' if r['has_log'] else 'the ledger (no log)'}")
    print(f"{'frame':>5} {'steps':>5} {'h_ms':>7} {'vmax':>6} {'cells':>10} {'particles':>10} "
          + " ".join(f"{c:>8}" for c in list(COLUMNS) + ["total"]))
    for f in r["frames"]:
        mark = "" if f["frame"] in r["chosen"] else "   (not in the summary)"
        print(f"{f['frame']:>5} {f['steps']:>5} {f['h_ms']:7.4f} {f['vmax']:6.2f} {f['cells']:10,.0f} {f['particles']:10,.0f} "
              + " ".join(f"{f[c]:8.1f}" for c in list(COLUMNS) + ["total"]) + mark)
    span = f"frames {r['chosen'][0]} to {r['chosen'][-1]}"
    print(f"ms per step over {span}, the median of the frames' means [smallest, largest]:")
    print("  " + "; ".join(f"{c} {r[c][0]:.1f} [{r[c][1]:.1f}, {r[c][2]:.1f}]" for c in list(COLUMNS) + ["total"]))
    print("per-step phase means over those frames' steps (ms): " + ", ".join(f"{k} {v:.2f}" for k, v in r["phase_means"].items()))
    print(f"the solves: the commit's MGPCG {r['mgpcg'][0]:.1f} ms per step [{r['mgpcg'][1]:.1f}, {r['mgpcg'][2]:.1f}] (the log), "
          f"{r['commit_iters']:.1f} iterations (the ledger's commit_iters); the probe {r['n_probed']} times, "
          f"{r['probe_solve_ms']:.1f} ms and {r['probe_solve_iters']:.1f} iterations per solve (a third of probe_ms and probe_iters)")
    print("nfm_ms per flow-map phase: " + ", ".join(f"{p}: {v:.1f}" for p, v in r["nfm_by_phase"].items())
          + ("; the step's total per phase: " + ", ".join(f"{p}: {v:.1f}" for p, v in r["total_by_phase"].items()) if "total_by_phase" in r else ""))
    if r["force_by_phase"]:
        print(f"the step's impulse on the sheet per flow-map phase over frames {r['force_frames'][0]} to {r['force_frames'][-1]}, "
              "sum J / sum h (N): "
              + "; ".join(f"{p}: ({v[0]:.4e}, {v[1]:.4e}, {v[2]:.4e})" for p, v in r["force_by_phase"].items())
              + f"; |F| at phase 0 / the mean of the others' {r['phase0_ratio']:.3f}")
    print(f"step: median CFL-set h {r['h_ms']:.4f} ms, {r['steps_per_frame']:g} steps per frame (median), largest speed {r['vmax']:.2f} m/s; "
          f"{r['steps_per_s']:,.0f} steps per simulated second -> {r['hours']:.3f} h per simulated second at the median total"
          + (f"; at S2 section 6's {b['steps']:,} steps per simulated second {r['hours_spec']:.3f} h" if b else ""))
    smi = r["gpu"]
    print(f"GPU memory: the log's largest used {r['gpu_log_gib']:.3f} GiB (the whole device)"
          + (f"; nvidia-smi samples ({smi[3]}): first {r['gpu_base_gib']:.3f} GiB, peak {r['gpu_peak_gib']:.3f} GiB, the run's "
             f"{r['gpu_own_gib']:.3f} GiB; mean utilization {smi[2]:.0f} %" if smi else "; no nvidia-smi samples"))
    if r["growths"]:
        print(f"the particle vector grew {len(r['growths'])} times: " + ", ".join(f"{a:,} -> {c:,} ({n:,} needed)" for n, a, c in r["growths"]))
    if b:
        v = r["verdict"]
        print(f"budget at L_b {r['level']} (S2 section 6): leaf cells {r['cells'] / 1e6:.3f} M <= {b['cells'] / 1e6:g} M {yes(v['cells'])}; "
              f"particles {r['particles'] / 1e6:.3f} M <= {b['particles'] / 1e6:g} M {yes(v['particles'])}; "
              f"{r['total'][0]:.1f} ms <= {b['ms']:g} ms {yes(v['ms'])}; {r['gpu_own_gib']:.2f} GiB <= {b['gib']:g} GiB {yes(v['gib'])}; "
              f"{r['hours']:.3f} h <= {b['hours']:g} h {yes(v['hours'])}")
    print()


MATRIX = ["run", "L_b", "ppc", "stride", "steps", "steps_per_frame", "h_ms", "vmax", "cells_M", "particles_M", "advect", "walls", "comp",
          "robin", "probe", "commit", "total", "total_min", "total_max", "mgpcg", "commit_iters", "probe_solve_ms", "gpu_peak_GiB",
          "gpu_run_GiB", "steps_per_s", "hours", "hours_spec", "phase0_ratio", "cells_ok", "particles_ok", "ms_ok", "gib_ok", "hours_ok"]


def matrix_row(r):
    v = r["verdict"]
    return [r["run"], r["level"], r["ppc"], r["stride"], r["steps"], r["steps_per_frame"], r["h_ms"], r["vmax"], r["cells"] / 1e6,
            r["particles"] / 1e6] + [r[c][0] for c in COLUMNS] + [r["total"][0], r["total"][1], r["total"][2], r["mgpcg"][0],
                                                                  r["commit_iters"], r["probe_solve_ms"], r["gpu_peak_gib"],
                                                                  r["gpu_own_gib"], r["steps_per_s"], r["hours"], r["hours_spec"],
                                                                  r["phase0_ratio"]] + [yes(v.get(k)) for k in ("cells", "particles", "ms", "gib", "hours")]


def bench(runs, last, csv_out):
    results = [bench_run(Path(r), last) for r in runs]
    for r in results:
        print_bench_run(r)
    print("the matrix: ms per step, the median of the frames' means (total [smallest, largest]); GiB the nvidia-smi peak and the run's "
          "own (peak less the first sample); h per simulated second at the measured step and at S2 section 6's; the verdict: cells, "
          "particles, ms, GiB, h")
    print(f"{'run':<26} {'steps':>5} {'h_ms':>6} {'cells_M':>7} {'part_M':>7} {'advect':>7} {'walls':>6} {'comp':>6} {'robin':>6} "
          f"{'probe':>6} {'commit':>6} {'total [min, max]':>24} {'mgpcg':>6} {'GiB':>11} {'h/s':>6} {'h/s@6':>6} {'J0/Jk':>6}  verdict")
    for r in results:
        v = r["verdict"]
        print(f"{r['run']:<26} {r['steps']:>5} {r['h_ms']:6.4f} {r['cells'] / 1e6:7.3f} {r['particles'] / 1e6:7.3f} "
              + " ".join(f"{r[c][0]:{w}.1f}" for c, w in zip(COLUMNS, (7, 6, 6, 6, 6, 6)))
              + f" {r['total'][0]:8.1f} [{r['total'][1]:6.1f}, {r['total'][2]:6.1f}] {r['mgpcg'][0]:6.1f} {r['gpu_peak_gib']:5.2f}/{r['gpu_own_gib']:5.2f} "
              f"{r['hours']:6.3f} {r['hours_spec']:6.3f} {r['phase0_ratio']:6.3f}  "
              + " ".join(yes(v.get(k)) for k in ("cells", "particles", "ms", "gib", "hours")))
    if csv_out:
        with open(csv_out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(MATRIX)
            for r in results:
                w.writerow([f"{x:.6g}" if isinstance(x, float) else x for x in matrix_row(r)])
        print(f"csv: {csv_out}")


# --------------------------------------------------------------------------------------------------------------------- --jet

def jet(paths, outlet, length, radius, planes=(), flux_radius=0.25, rho=1.2):
    import numpy as np
    from air_v3 import INTERIOR, Cells
    print(f"the jet: INTERIOR cells within {radius:g} m of the axis through ({', '.join(f'{c:g}' for c in outlet)}) m along +x, from the "
          f"outlet to {length:g} m downstream")
    print(f"{'dump':<52} {'cells':>9} {'max |vor|':>10} {'at x':>7} {'y':>7} {'z':>7} {'enstrophy':>11} {'kinetic':>11} {'dye front':>9}")
    fluxes = []
    for p in paths:
        c = Cells(p)
        if planes:   # the momentum flux rho sum u_x^2 A through each plane x = X (see the docstring, --jet)
            lower = c.g[:, 0] * c.dx
            near = (c.type == INTERIOR) & (np.hypot(c.centre[:, 1] - outlet[1], c.centre[:, 2] - outlet[2]) < flux_radius)
            row = []
            for X in planes:
                on = np.nonzero(near & np.isclose(lower, X, rtol=0, atol=1e-9))[0]
                area = c.dx[on] ** 2
                row.append((rho * float(np.sum(c.ch["u"][on] ** 2 * area)), float(np.sum(area))))
            fluxes.append((p, row))
        x, y, z = c.centre[:, 0], c.centre[:, 1], c.centre[:, 2]
        r = np.hypot(y - outlet[1], z - outlet[2])
        idx = np.nonzero((c.type == INTERIOR) & (x > outlet[0]) & (x < outlet[0] + length) & (r < radius))[0]
        if len(idx) == 0:
            print(f"{str(p):<52} no cells")
            continue
        vol = c.dx[idx] ** 3
        vor = c.ch["vor"][idx]
        u2 = sum(c.centred(idx, a) ** 2 for a in range(3))
        k = int(np.argmax(vor))
        dye = c.ch.get("dye")
        front = float(x[idx][dye[idx] > 0.05].max()) if dye is not None and (dye[idx] > 0.05).any() else float("nan")
        print(f"{str(p):<52} {len(idx):>9,} {vor[k]:10.1f} {x[idx][k]:7.4f} {y[idx][k]:7.4f} {z[idx][k]:7.4f} "
              f"{float(np.sum(vor ** 2 * vol)):11.4e} {float(np.sum(0.5 * rho * u2 * vol)):11.4e} {front:9.4f}")
    if planes:
        print(f"\nthe momentum flux rho sum u_x^2 A (N) through the planes x = X, over the faces within {flux_radius:g} m of the axis "
              f"(and the faces' area, m^2)")
        print(f"{'dump':<52} " + " ".join(f"{'x = ' + format(X, 'g'):>18}" for X in planes))
        for p, row in fluxes:
            print(f"{str(p):<52} " + " ".join(f"{m:8.4f} ({a:7.4f})" for m, a in row))


def main():
    if any(a in ("--bench", "--jet") for a in sys.argv[1:]):
        p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
        p.add_argument("--bench", nargs="+", default=None, metavar="RUN_DIR")
        p.add_argument("--last", type=int, default=0, help="--bench: the last N complete frames (default every frame)")
        p.add_argument("--csv", default=None, help="--bench: also write the matrix to this CSV file")
        p.add_argument("--jet", nargs="+", default=None, metavar="DUMP")
        p.add_argument("--outlet", type=float, nargs=3, default=[1.075, 1.0, 1.0], metavar=("X", "Y", "Z"))
        p.add_argument("--length", type=float, default=0.6)
        p.add_argument("--radius", type=float, default=0.15)
        p.add_argument("--planes", type=float, nargs="+", default=[], metavar="X",
                       help="--jet: also the momentum flux through these planes x = X (m)")
        p.add_argument("--flux-radius", type=float, default=0.25, help="--jet --planes: the faces within this distance of the axis (m)")
        args = p.parse_args()
        if args.bench:
            bench(args.bench, args.last, args.csv)
        if args.jet:
            jet(args.jet, args.outlet, args.length, args.radius, args.planes, args.flux_radius)
        return
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    out = Path(sys.argv[1])
    logs = out / "logs"
    rows = [parse_stat(p) for p in sorted(logs.glob("simulator_stat_*.txt"))]
    if not rows:
        sys.exit(f"{logs}: no simulator_stat_*.txt")
    driver = {}
    for p in sorted(logs.glob("frame_driver_info*.txt")):
        frame, n, sec = parse_driver(p)
        driver[frame] = (n, sec)
    frame_table(rows, driver)
    if len(sys.argv) == 3:
        cfg = json.loads((out / "config.json").read_text()) if (out / "config.json").exists() else {}
        step_tables(parse_log(sys.argv[2]), driver, cfg)


if __name__ == "__main__":
    main()
