"""V7: the coupled step's cost per step and per simulated second (doc/aero-s3-spec.md section 7 test 12, section 6;
doc/aero-s3-measurements.md section 5), and the ledger over all of S3's kept runs (section 6).

usage: python tool/aero_v7.py run [RUN ...] [--force] [--poll-s 600] [--wait-h 12] [--repeats 2] [--frames 40]
           the timed runs of RUNS (all, in RUN_ORDER, or the named ones: L5 L4_teaser L4 L6), one after the other, each as
               build/win-release-double/Release/aero_run.exe app/config/aero/<scene>.json --frames 40 --output s3/v7/<RUN>
           into output/s3/v7/<RUN>/ (aero_run's output in aero_run.log), on an idle GPU (the exclusivity protocol of
           doc/aero-s2-measurements.md section 6.1, as the controller's notes for Task 10 set it):
             - before each run the process list (tasklist) holds no other simulation process (aero_run, cs_run, air_run,
               test_air*, test_aero*, test_couple*, test_duo*; the viewer aero_view and python are not ones) and the GPU's utilization
               (nvidia-smi) is below 5 %; while a process runs the tool waits, polling every --poll-s seconds (default 600) for up
               to --wait-h hours (default 12; then it stops, exit 3), each wait logged in output/s3/v7/waits.log; a busy GPU
               without such a process is looked at again every 30 s; while output/s3/v7/HOLD exists nothing starts;
             - during the run the process list is polled every 5 s into procs.log (one line a poll: the other simulation
               processes seen, or none) and nvidia-smi every 10 s into gpu.csv (utilization, memory used);
             - run.json and run.txt: the command, the scene's git blob, HEAD, the start and end, the wall time, the exit code,
               the GPU before and after, the memory's peak, the polls, and "idle" or "shared" (another simulation process seen
               before or during the run); a shared run's directory is renamed <RUN>_shared<k> and the run repeated (up to
               --repeats times) once the GPU is free again.
           A run whose run.json exists (and is idle) is kept unless --force.
       python tool/aero_v7.py probe-snapshot [RUN ...] [--frames 2]
           the air's snapshot cost: the scenes of RUNS (L4, L5, L6) with coupling.snapshot "always" (copies written into
           output/s3/v7/snapshot_probe/scenes/, not committed), their first 2 frames under the same GPU rule into
           output/s3/v7/snapshot_probe/<RUN>/; the timed runs' when_needed policy snapshots only when the a-priori bound
           fires (c_s h max|v| > dx_band / 2, src/couple/aero_simulator.cu take_snapshot)
       python tool/aero_v7.py report [--json FILE] [--s4-root DIR]
           section 5's tables from the kept runs (each run's ledger.csv, air_ledger.csv, resolved_config.json, gpu.csv and
           run.json; the docstrings of analyse, analyse_probe and s4_crosscheck say what each number is), the snapshot probe
           and S4's coupled teaser runs as the cross-check (their ledgers in the s4-scene worktree, read only); and last a
           section of the numbers section 5's prose quotes beyond the tables (run_extras, prose_numbers and prose_section: the
           capped steps without a pocket, the plane's fall, one sweep a step, the level's and the settings' ratios, S3
           section 6's model cell, the probes' excess), which --json also writes, as the "prose" key of the JSON
           (output/s3/v7/report.json). A run, or an S4 ledger, that is not there is named on stderr (--s4-root names S4's
           output/s4 once its worktree is gone) and the report is printed without it.
       python tool/aero_v7.py ledger [--json FILE]
           section 6's table: one row per kept coupled run of sections 2 to 5 (V4, V5, V6, V7)
       python tool/aero_v7.py overlap RUN --ref REF --from HH:MM:SS --to HH:MM:SS [--json FILE]
           a window of wall clock in which a process that is not a simulation (and so not the protocol's) ran on the host:
           RUN's frames that ran in it against its other frames, each frame's per-step and per-iteration costs over REF's same
           frame (per_frame, overlap: a slower host would raise the work-normalized times, the shell's ms per PCG iteration
           and the Robin solve's ms per Poisson iteration)
"""
import argparse
import csv
import json
import math
import re
import shutil
import statistics
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
AERO_RUN = ROOT / "build" / "win-release-double" / "Release" / "aero_run.exe"
CONFIG = ROOT / "app" / "config" / "aero"
OUT = ROOT / "output" / "s3"
V7_DIR = OUT / "v7"
WAITS_LOG = V7_DIR / "waits.log"
HOLD_FILE = V7_DIR / "HOLD"
FRAMES = 40                          # 0.2 s at the scenes' dt of 5 ms (the controller's ruling 1)
# the timed runs: name -> (scene, what differs from v6b_folded_jet.json); RUN_ORDER puts the longest last
RUNS = {
    "L5": ("v6b_folded_jet.json", "L_b 5, S3's defaults (as committed)"),
    "L6": ("v6b_folded_jet_L6.json", "L_b 6, S3's defaults"),
    "L4": ("v6b_folded_jet_L4.json", "L_b 4, S3's defaults"),
    "L4_teaser": ("v6b_folded_jet_L4_teaser.json", "L_b 4, the teaser's settings (K_min 2, rel_tol 1e-4, h0 1.95e-4 s)"),
}
RUN_ORDER = ["L5", "L4_teaser", "L4", "L6"]
OTHER = ("aero_run", "cs_run", "air_run", "test_air", "test_aero", "test_couple", "test_duo",   # the simulation processes (S7 4.1 item 1:
         "aero_canary")                                    # test_duo*); a canary not the caller's own (S7 R30: no two canaries at once)
UTIL_IDLE = 5.0                      # % : the GPU's utilization below which it counts as idle
PROC_POLL_S = 5.0                    # the process list during a run
GPU_POLL_S = 10.0                    # nvidia-smi's memory during a run
BUSY_RECHECK_S = 30.0                # a busy GPU without a simulation process: looked at again after this


# ------------------------------------------------------------------------------------------------------------- the GPU rule

def parse_tasklist(text, exclude=()):
    """[(image name, pid)] of the simulation processes (OTHER, case-insensitive prefixes) in `tasklist /FO CSV /NH` output,
    other than the pids in exclude."""
    out = []
    for row in csv.reader(text.splitlines()):
        if len(row) < 2 or not row[1].strip().isdigit():
            continue
        name, pid = row[0].strip(), int(row[1])
        if name.lower().startswith(OTHER) and pid not in exclude:
            out.append((name, pid))
    return out


def other_processes(exclude=()):
    try:
        text = subprocess.run(["tasklist", "/FO", "CSV", "/NH"], capture_output=True, text=True, timeout=60).stdout
    except (OSError, subprocess.SubprocessError):
        return None   # unknown: the caller treats it as busy
    return parse_tasklist(text, exclude)


def parse_gpu(text):
    """(utilization %, memory used MiB, memory total MiB) from `nvidia-smi --query-gpu=utilization.gpu,memory.used,memory.total
    --format=csv,noheader,nounits` (the first GPU's line); None when it cannot be read."""
    for line in text.splitlines():
        parts = [p.strip() for p in line.split(",")]
        if len(parts) >= 3:
            try:
                return float(parts[0]), float(parts[1]), float(parts[2])
            except ValueError:
                return None
    return None


def gpu_state():
    try:
        text = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total",
                               "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=60).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    return parse_gpu(text)


def gpu_text(g):
    return "?" if g is None else f"{g[0]:.0f} %, {g[1]:.0f} MiB of {g[2]:.0f}"


def is_idle(procs, gpu):
    """The protocol's start condition: no other simulation process and the GPU below UTIL_IDLE % (both known)."""
    return procs is not None and not procs and gpu is not None and gpu[0] < UTIL_IDLE


# ------------------------------------------------------------------------------------------- S7 section 4.1 items 2 and 3
CANARY_KEYS = ("launch_us", "pcg_us_per_iter", "air_ms_per_step")
CANARY_TOL = 0.05        # a timed run counts as idle only if the canary before and after it is within 5 % of the idle values ...
# ... on the GPU-side measures; the host launch round trip gets 10 % (the controller's ruling of 2026-10-25 03:15: at a 0.1 µs
# resolution on a 7.7 µs idle value the 5 % band is 0.385 µs, under this host's day-to-day drift — 8.0–8.4 µs on 2026-10-25 with the
# GPU measures within 1.5 % — and it refused every window of 2026-10-24/25; the GPU measures keep the 5 % band)
# The air step's band before a run is 10 % too (the controller's ruling of 2026-10-25 20:05 on Task 19's canary study: 68 canaries on
# the quiet machine read the air step a median 6.3 % above the idle values of 2026-10-22, with no recovery curve after a run; the
# 5 % band refused 45 of them; the runs' own times moved under 0.2 % with the excursions). The PCG, the device-side measure, keeps 5 %.
CANARY_TOL_BY_KEY = {"launch_us": 0.10, "pcg_us_per_iter": CANARY_TOL, "air_ms_per_step": 0.10}
# The canary after a run: the air step reads 3–10 % above idle right after a 40-frame window (2026-10-25, every window of queue 10:
# +2.9 to +9.9 %, the PCG within 1 % and the run's own window check clean — the GPU's state after ten minutes of load, not a sharer),
# so the after-run band of the air measure is 10 % (the controller's ruling of 2026-10-25 06:15); the PCG keeps 5 %, the launch 10 %
# (kept as its own table, the record of that ruling; since 20:05 it equals the before-run table)
CANARY_TOL_AFTER_BY_KEY = {**CANARY_TOL_BY_KEY, "air_ms_per_step": 0.10}
# The launch round trip's band after a run is one-sided (the controller's ruling of 2026-10-27 04:15, S7 phase 2 Task 2's windows): above
# the idle value by more than its 10 % the run is shared as before; below it by any amount the canary passes, and the verdict names it.
# Three E4 windows of 2026-10-27 read the launch before each run 8.3–8.5 µs (in band) and after each 5.4–5.7 µs (2 of 3 samples each
# time, -30 to -32 % of the idle 8.1), the PCG and the air step in band before and after, the three runs' times within 0.2 % of one
# another: the host launches faster for a few minutes after a GPU load (2026-10-24's fast mode, decaying), and a faster launch cannot
# be a sharer. The canary before a run kept all three bands symmetric (a fast host state there is another state to measure in) until
# 06:45 (below).
CANARY_ONE_SIDED_AFTER = ("launch_us",)
CANARY_FAST_AFTER_RULING = "the fast mode after a run, passed by the ruling of 2026-10-27"
# The launch round trip's band before a run is one-sided too (the controller's ruling of 2026-10-27 06:45, S7 phase 2 Task 10's windows):
# above the idle value by more than its 10 % the start is refused as before (three tries); below it by any amount the canary passes, and
# the verdict names it. Task 10's E4 window was refused three times at 06:26, 06:30 and 06:34 on the launch alone (medians 5.5 µs against
# the idle 8.1, -32 %; the PCG and the air step in band); the controller's canary at 06:38 on the cold GPU, 15 min after the stream's
# last GPU work and with no user input for 4.3 h, read 8.6, 5.5, 5.5 µs: the fast mode is the idle night machine's own state, alternating
# with the 8.5 state by the minute, not a sharer (a sharer can only slow the launch). Its effect on a step is bounded: about 230 host
# round trips a step on E4 x 3.1 µs = 0.7 ms, 0.3 % of 225 ms; Task 2's four E4 runs across after-states within 0.4 %, the components it
# did not touch within 0.7 %. The PCG and the air step keep their symmetric bands before and after a run.
CANARY_ONE_SIDED_BEFORE = ("launch_us",)
CANARY_FAST_BEFORE_RULING = "the fast mode before the run, passed by the ruling of 2026-10-27 06:45"
WINDOW_STEPS = 1000      # the in-run check's window
WINDOW_TOL = 0.15        # ... and its band around the run's median
# The whole-run check (the controller's ruling of 2026-10-25 20:05 on Task 19's I-2): a run of WHOLE_RUN_STEPS steps or more is checked
# from step START_UP_STEPS (the air's start-up, its grid growing from the seeding, reads 0.83x the run's median a Poisson iteration on
# every glide of the phase-1 tree), its shell quantity against a run-wide fit on the Newton steps and the PCG iterations (the landing's
# PCG mix moves shell_ms per PCG iteration 13-18 %); a shorter run, every 40-frame window among them, keeps the median check. The
# threshold is 3,000 steps: at least two windows after the start-up (the re-review's R-1, ruled 2026-10-25: under 2,500 steps one window
# would be judged against its own median, a deviation of 0 by construction)
WHOLE_RUN_STEPS = 3000
START_UP_STEPS = 1000
FIT_COND_MAX = 1e3       # the column-scaled design matrix's condition above which the fit is ill-conditioned
FALLBACK_RULE = "median after start-up (the fit ill-conditioned)"
# The idle values' agreement (canary --write-idle): five consecutive repeats whose spread, (max - min) / median, is under this on every
# measure - apart from the gate's bands (10 % on the launch round trip and the air step since 2026-10-25); the re-review's R-5, ruled
# 2026-10-25: a 10 % agreement would accept five canaries spanning the quiet machine's whole range
IDLE_AGREE_TOL = 0.05


def parse_canary(text):
    """{key: float} from the canary's output (app/aero_canary, aero_run --canary): the last line of `text` that is a JSON object
    holding launch_us, pcg_us_per_iter and air_ms_per_step. ValueError when there is none."""
    for line in reversed(text.splitlines()):
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if isinstance(d, dict) and all(k in d for k in CANARY_KEYS):
            return {k: float(d[k]) for k in CANARY_KEYS}
    raise ValueError("no canary line (a JSON object with launch_us, pcg_us_per_iter and air_ms_per_step)")


def canary_tol(key, tol=None, when="before"):
    """The measure's band, relative: `tol` for every measure when given (a float), else CANARY_TOL_BY_KEY's (10 % for the host launch
    round trip, 5 % for the two GPU measures) before a run and CANARY_TOL_AFTER_BY_KEY's after it (the air step 10 %)."""
    if tol is not None:
        return tol
    return (CANARY_TOL_AFTER_BY_KEY if when == "after" else CANARY_TOL_BY_KEY)[key]


def one_sided(key, when):
    """the measure's band only from above at `when`: the launch round trip after a run (the ruling of 2026-10-27 04:15) and before it
    (the ruling of 2026-10-27 06:45)"""
    return key in (CANARY_ONE_SIDED_AFTER if when == "after" else CANARY_ONE_SIDED_BEFORE)


def canary_in_band(key, value, idle_value, when="before", tol=None):
    """the measure within its band of the idle value: |value - idle| <= tol idle, but the one-sided measures (one_sided: the launch round
    trip, before and after a run) only from above (value <= (1 + tol) idle; the rulings of 2026-10-27 04:15 and 06:45)"""
    t = canary_tol(key, tol, when)
    if one_sided(key, when):
        return value <= (1.0 + t) * idle_value
    return abs(value - idle_value) <= t * idle_value


def _canary_fast(c, idle, when, tol=None):
    """the note of a canary that passed only by the one-sided band at `when` (a one-sided measure below the idle value by more than
    its band), None otherwise"""
    if not c:
        return None
    for k in (CANARY_ONE_SIDED_AFTER if when == "after" else CANARY_ONE_SIDED_BEFORE):
        if c[k] < (1.0 - canary_tol(k, tol, when)) * idle[k]:
            return (f"the launch {when} {c[k]:.2g} µs against the idle {idle[k]:.2g}, {100 * (c[k] / idle[k] - 1):+.0f} %: "
                    f"{CANARY_FAST_AFTER_RULING if when == 'after' else CANARY_FAST_BEFORE_RULING}")
    return None


def canary_fast_after(after, idle, tol=None):
    """the verdict's note when the canary after a run passed only by the one-sided band (a measure of CANARY_ONE_SIDED_AFTER below the
    idle value by more than its band): "the launch after 5.5 µs against the idle 8.1, -32 %: the fast mode after a run, passed by the
    ruling of 2026-10-27"; None otherwise"""
    return _canary_fast(after, idle, "after", tol)


def canary_fast_before(before, idle, tol=None):
    """the same for the canary before a run (CANARY_ONE_SIDED_BEFORE, the ruling of 2026-10-27 06:45): "the launch before 5.5 µs
    against the idle 8.1, -32 %: the fast mode before the run, passed by the ruling of 2026-10-27 06:45"; None otherwise"""
    return _canary_fast(before, idle, "before", tol)


def canary_fast_notes(before, after, idle, tol=None):
    """the verdict's note of a run whose canaries passed by the one-sided bands: the before's and the after's notes joined, None when
    neither applies"""
    notes = [n for n in (canary_fast_before(before, idle, tol), canary_fast_after(after, idle, tol)) if n]
    return "; ".join(notes) if notes else None


def canary_within(before, after, idle, tol=None):
    """(ok, why): both canaries within each measure's band (canary_tol: before the run, and after it; the launch one-sided before and
    after a run, canary_in_band), relative, of the idle values on all three measures; why names the first that is not, with its band."""
    for when, c in (("before", before), ("after", after)):
        if c is None:
            return False, f"no canary {when} the run"
        for k in CANARY_KEYS:
            t = canary_tol(k, tol, when)
            if not canary_in_band(k, c[k], idle[k], when, tol):
                side = " above" if one_sided(k, when) else ""
                return False, (f"canary {when} the run: {k} {c[k]:.4g} against idle {idle[k]:.4g} ({100 * (c[k] / idle[k] - 1):+.1f} %, "
                               f"the band {100 * t:g} %{side})")
    bands = ", ".join(f"{k} {100 * canary_tol(k, tol):g}/{100 * canary_tol(k, tol, 'after'):g} %"
                      + (" (above only)" if one_sided(k, "before") and one_sided(k, "after") else
                         " (after: above only)" if one_sided(k, "after") else "") for k in CANARY_KEYS)
    fast = canary_fast_notes(before, after, idle, tol)
    return True, f"the canary within its bands of idle before/after ({bands})" + (f"; {fast}" if fast else "")


def canary_median(canaries):
    """the median per measure of canaries (the canary before and after a run each the median of three, the ruling of 2026-10-25
    20:05); None when there is none or one of them failed"""
    import numpy as np
    if not canaries or any(c is None for c in canaries):
        return None
    return {k: float(np.median([c[k] for c in canaries])) for k in CANARY_KEYS}


def _window_starts(n, window, start=0):
    starts = list(range(start, n, window))
    if len(starts) > 1 and n - starts[-1] < window // 2:
        starts.pop()                       # a last window shorter than half of one joins the window before it
    return starts


def whole_run_check(robin_ms, poisson_iters, shell_ms, pcg_iters, newton, window=WINDOW_STEPS, tol=WINDOW_TOL, start=START_UP_STEPS,
                    min_steps=WHOLE_RUN_STEPS):
    """S7 4.1 item 3 for whole runs (the ruling of 2026-10-25 20:05): a run of `min_steps` steps or more is judged from step `start`
    (the steps before it are left to the canary and the process list): robin_ms per Poisson iteration, and shell_ms over its
    least-squares fit a Newton step + b PCG iteration (no intercept; the steps from `start`), each window of `window` steps against
    the median of its quantity over the steps from `start`, the tolerance `tol`. The fit needs a, b >= 0, rank 2 and a column-scaled
    condition under FIT_COND_MAX; else (or without the Newton steps) the shell's quantity is shell_ms per PCG iteration and the rule
    is marked "median after start-up (the fit ill-conditioned)". A shorter run keeps window_check (rule "median"). Returns
    dict(rule, first_out (the first step of the first window off, or None), steps, from_step, coef, cond, worst, note, why_fallback)"""
    import numpy as np
    robin_ms, poisson_iters, shell_ms, pcg_iters = (np.asarray(a, float) for a in (robin_ms, poisson_iters, shell_ms, pcg_iters))
    n = len(robin_ms)
    if n < min_steps:
        return dict(rule="median", first_out=window_check(robin_ms, poisson_iters, shell_ms, pcg_iters, window, tol), steps=n,
                    from_step=0, coef=None, cond=None, worst=None, why_fallback=None,
                    note=f"a run under {min_steps} steps: the median check over every window")

    def per(a, b):
        out = np.full(a.shape, np.nan)
        ok = b > 0
        out[ok] = a[ok] / b[ok]
        return out
    q1 = per(robin_ms[start:], poisson_iters[start:])
    coef, cond, why = None, None, None
    if newton is None:
        why = "no Newton steps column"
    else:
        X = np.column_stack([np.asarray(newton, float)[start:n], pcg_iters[start:]])
        y = shell_ms[start:]
        ok = np.all(np.isfinite(X), axis=1) & np.isfinite(y)
        Xs = X[ok] / np.maximum(np.linalg.norm(X[ok], axis=0), 1e-300)
        rank = np.linalg.matrix_rank(Xs)
        cond = float(np.linalg.cond(Xs)) if rank == 2 else float("inf")
        if rank < 2 or not cond < FIT_COND_MAX:
            why = f"the design matrix's rank {rank}, its scaled condition {cond:.3g}"
        else:
            c, *_ = np.linalg.lstsq(X[ok], y[ok], rcond=None)
            coef = [float(c[0]), float(c[1])]
            if min(coef) < 0:
                why = f"a negative coefficient ({coef[0]:.4g} ms a Newton step, {1000 * coef[1]:.4g} us a PCG iteration)"
    if why is None:
        pred = X @ np.array(coef)
        q2 = np.where(pred > 0, shell_ms[start:] / np.where(pred > 0, pred, 1.0), np.nan)
        rule = "whole run"
    else:
        q2 = per(shell_ms[start:], pcg_iters[start:])
        rule = FALLBACK_RULE
    starts = _window_starts(n - start, window)
    first_out, worst = None, {}
    for name, q in (("robin_per_iteration", q1), ("shell", q2)):
        if not np.any(np.isfinite(q)):
            continue
        m = float(np.nanmedian(q))
        devs = []
        for i, a in enumerate(starts):
            b = starts[i + 1] if i + 1 < len(starts) else n - start
            seg = q[a:b]
            if np.any(np.isfinite(seg)):
                d = float(np.nanmedian(seg)) / m - 1.0
                devs.append(d)
                if abs(d) > tol and (first_out is None or start + a < first_out):
                    first_out = start + a
        worst[name] = [min(devs), max(devs)] if devs else None
    return dict(rule=rule, first_out=first_out, steps=n, from_step=start, coef=coef, cond=cond, worst=worst, why_fallback=why,
                note=f"steps 0-{start - 1} are left to the canary and the process list")


def window_check(robin_ms, poisson_iters, shell_ms, pcg_iters, window=WINDOW_STEPS, tol=WINDOW_TOL):
    """S7 4.1 item 3: robin_ms per Poisson iteration and shell_ms per PCG iteration, each window of `window` steps against the run's
    median of that quantity: the first step of the first window whose median lies more than tol (relative) from it, the run shared
    from there; None when every window is within. A step without Poisson (or PCG) iterations is left out of that quantity; a last
    window shorter than half of one joins the window before it (the median of a few steps leaves the band by chance)."""
    import numpy as np

    def per(a, b):
        a, b = np.asarray(a, float), np.asarray(b, float)
        out = np.full(a.shape, np.nan)
        ok = b > 0
        out[ok] = a[ok] / b[ok]
        return out

    qs = [per(robin_ms, poisson_iters), per(shell_ms, pcg_iters)]
    n = len(qs[0])
    meds = [float(np.nanmedian(q)) if np.any(np.isfinite(q)) else float("nan") for q in qs]
    starts = list(range(0, n, window))
    if len(starts) > 1 and n - starts[-1] < window // 2:
        starts.pop()                       # a last window shorter than half of one joins the window before it
    for i, w0 in enumerate(starts):
        w1 = starts[i + 1] if i + 1 < len(starts) else n
        for q, m in zip(qs, meds):
            seg = q[w0:w1]
            if not math.isfinite(m) or not np.any(np.isfinite(seg)):
                continue
            if abs(float(np.nanmedian(seg)) - m) > tol * m:
                return w0
    return None


def now():
    return datetime.now().isoformat(timespec="seconds")


def log_wait(text):
    V7_DIR.mkdir(parents=True, exist_ok=True)
    line = f"{now()}  {text}"
    with open(WAITS_LOG, "a", encoding="utf-8") as f:
        f.write(line + "\n")
    print(line, flush=True)


def wait_for_gpu(label, poll_s, wait_h):
    """Wait until is_idle; returns (seconds waited, [what was seen]) or None after wait_h hours."""
    t0 = time.time()
    seen = set()
    while True:
        if time.time() - t0 > wait_h * 3600:
            log_wait(f"{label}: the GPU not free after {wait_h:g} h: stopping")
            return None
        if HOLD_FILE.exists():
            seen.add("hold file")
            log_wait(f"{label}: held ({rel(HOLD_FILE)} exists); next look in {poll_s:g} s")
            time.sleep(poll_s)
            continue
        procs, gpu = other_processes(), gpu_state()
        if is_idle(procs, gpu):
            if seen:
                log_wait(f"{label}: the GPU is free after {(time.time() - t0) / 60:.1f} min ({gpu_text(gpu)})")
            return time.time() - t0, sorted(seen)
        if procs:
            seen.update(f"{n} {p}" for n, p in procs)
            log_wait(f"{label}: waiting for {', '.join(f'{n} {p}' for n, p in procs)} ({gpu_text(gpu)}); next poll in "
                     f"{poll_s:g} s")
            time.sleep(poll_s)
        else:
            seen.add(f"GPU busy ({gpu_text(gpu)})")
            log_wait(f"{label}: no other simulation process but the GPU at {gpu_text(gpu)}; next look in {BUSY_RECHECK_S:g} s")
            time.sleep(BUSY_RECHECK_S)


# ---------------------------------------------------------------------------------------------------------------- the runs

def rel(path):
    """A path as the commands name it: relative to the repository root when below it (posix separators)."""
    try:
        return Path(path).resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return Path(path).as_posix()


def git(*args):
    try:
        return subprocess.run(["git", *args], capture_output=True, text=True, cwd=str(ROOT), timeout=60).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return "?"


def run_dir(name):
    return V7_DIR / name


def read_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def run_txt(info):
    """run.txt: the run's record in words (S4's run.txt layout, with the protocol's verdict)."""
    lines = [f"command: {info['command']}",
             f"scene: {info['scene']} (git blob {info['scene_blob']}; {info['scene_status']})",
             f"git: {info['head']}",
             f"start: {info['start']}",
             f"end: {info['end']}",
             f"exit: {info['exit_code']}",
             f"wall_s: {info['wall_s']:.1f}",
             f"GPU before: {info['gpu_before']}; after: {info['gpu_after']}",
             f"GPU memory: peak {info['mem_peak_mib']} MiB, {info['mem_peak_over_before_mib']} MiB over the sample before the "
             f"run ({info['gpu_samples']} samples every {GPU_POLL_S:g} s in gpu.csv)",
             f"process polls: {info['proc_polls']} every {PROC_POLL_S:g} s (procs.log)",
             f"waited before: {info['waited_s']:.0f} s{' for ' + ', '.join(info['waited_for']) if info['waited_for'] else ''}"]
    if info["shared_with"]:
        lines.append(f"GPU: SHARED with {', '.join(info['shared_with'])} (another simulation process before or during the "
                     f"run): not a timed run")
    else:
        lines.append("GPU: idle (no other simulation process before or during the run; utilization below "
                     f"{UTIL_IDLE:g} % before it)")
    return "\n".join(lines) + "\n"


def launch(cmd, log):
    """aero_run with its output into log: the executable by its absolute path (CreateProcess resolves a relative one against
    this process's directory, not cwd), the scene and the output relative to the repository root, as the command records
    them."""
    return subprocess.Popen([str(AERO_RUN)] + cmd[1:], stdout=log, stderr=subprocess.STDOUT, cwd=str(ROOT))


def run_one(name, args, scene=None, what=None):
    """One run under the GPU rule into output/s3/v7/<name>: RUNS[name]'s scene, or a scene file of one's own (scene, what)."""
    if scene is None:
        scene, what = CONFIG / RUNS[name][0], RUNS[name][1]
    out_dir = run_dir(name)
    info = read_json(out_dir / "run.json")
    if info and not info.get("shared_with") and not args.force:
        print(f"{name}: kept (run.json exists)", flush=True)
        return 0
    for attempt in range(args.repeats + 1):
        waited = wait_for_gpu(name, args.poll_s, args.wait_h)
        if waited is None:
            return 3
        if out_dir.exists():
            k = 1
            while (V7_DIR / f"{name}_shared{k}").exists() or (V7_DIR / f"{name}_old{k}").exists():
                k += 1
            dest = V7_DIR / (f"{name}_shared{k}" if (read_json(out_dir / "run.json") or {}).get("shared_with") else f"{name}_old{k}")
            shutil.move(str(out_dir), str(dest))
            log_wait(f"{name}: the previous {out_dir.name} moved to {dest.name}")
        out_dir.mkdir(parents=True, exist_ok=True)
        rel_scene = rel(scene)
        cmd = [rel(AERO_RUN), rel_scene, "--frames", str(args.frames), "--output", f"s3/v7/{name}"]
        status = git("status", "--porcelain", "--", rel_scene)
        info = {"run": name, "what": what, "command": " ".join(c.replace("\\", "/") for c in cmd),
                "scene": rel_scene, "scene_blob": git("hash-object", rel_scene),
                "scene_status": "tracked, unmodified" if not status else ("untracked" if status.startswith("??") else
                                                                          "modified: " + status),
                "head": git("rev-parse", "HEAD"), "frames": args.frames, "waited_s": waited[0], "waited_for": waited[1]}
        procs0, gpu0 = other_processes(), gpu_state()
        shared = set(f"{n} {p}" for n, p in (procs0 or []))
        info["gpu_before"] = gpu_text(gpu0)
        info["start"] = now()
        t0 = time.time()
        polls = samples = 0
        mem_peak = gpu0[1] if gpu0 else float("nan")
        with open(out_dir / "aero_run.log", "w", encoding="utf-8") as log, \
                open(out_dir / "procs.log", "w", encoding="utf-8") as plog, \
                open(out_dir / "gpu.csv", "w", encoding="utf-8", newline="") as glog:
            glog.write("time,elapsed_s,utilization_pct,memory_used_mib,memory_total_mib\n")
            if gpu0:
                glog.write(f"{now()},0.0,{gpu0[0]:g},{gpu0[1]:g},{gpu0[2]:g}\n")
                samples += 1
            plog.write(f"{now()}  before: {', '.join(sorted(shared)) or 'no other simulation process'}; GPU {gpu_text(gpu0)}\n")
            proc = launch(cmd, log)
            plog.write(f"{now()}  started aero_run pid {proc.pid}\n")
            plog.flush()
            next_gpu = time.time() + GPU_POLL_S
            while proc.poll() is None:
                try:
                    proc.wait(timeout=PROC_POLL_S)
                    break
                except subprocess.TimeoutExpired:
                    pass
                procs = other_processes(exclude=(proc.pid,))
                polls += 1
                if procs is None:
                    plog.write(f"{now()}  tasklist failed\n")
                else:
                    shared.update(f"{n} {p}" for n, p in procs)
                    plog.write(f"{now()}  {', '.join(f'{n} {p}' for n, p in procs) or 'none'}\n")
                plog.flush()
                if time.time() >= next_gpu:
                    g = gpu_state()
                    next_gpu += GPU_POLL_S
                    if g:
                        samples += 1
                        mem_peak = max(mem_peak, g[1]) if mem_peak == mem_peak else g[1]
                        glog.write(f"{now()},{time.time() - t0:.1f},{g[0]:g},{g[1]:g},{g[2]:g}\n")
                        glog.flush()
            plog.write(f"{now()}  aero_run ended, exit {proc.returncode}\n")
        info["wall_s"] = time.time() - t0
        info["end"] = now()
        info["exit_code"] = proc.returncode
        procs1, gpu1 = other_processes(), gpu_state()
        shared.update(f"{n} {p}" for n, p in (procs1 or []))
        info["gpu_after"] = gpu_text(gpu1)
        info["mem_before_mib"] = gpu0[1] if gpu0 else None
        info["mem_peak_mib"] = mem_peak
        info["mem_peak_over_before_mib"] = (mem_peak - gpu0[1]) if gpu0 else None
        info["gpu_samples"] = samples
        info["proc_polls"] = polls
        info["shared_with"] = sorted(shared)
        (out_dir / "run.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
        (out_dir / "run.txt").write_text(run_txt(info), encoding="utf-8")
        verdict = f"SHARED with {', '.join(sorted(shared))}" if shared else "idle"
        log_wait(f"{name}: exit {proc.returncode}, {info['wall_s']:.0f} s, GPU {verdict}")
        if not shared:
            return proc.returncode
        if attempt < args.repeats:
            log_wait(f"{name}: shared: repeated ({attempt + 1} of {args.repeats})")
    return 5   # still shared after the repeats


PROBE_DIR = "snapshot_probe"          # below output/s3/v7
PROBE_FIT_R2 = 0.5                    # the snapshot's line against the particles is extrapolated only at this R² or above
PROBE_RUNS = ["L4", "L5", "L6"]       # the teaser's L_b 4 run has L4's air
PROBE_FRAMES = 2


def probe_scene(name):
    """RUNS[name]'s scene with coupling.snapshot "always" (the air's snapshot before every step once its flow-map ring is
    full: S3 section 4.6), written into output/s3/v7/snapshot_probe/scenes/<name>.json (not committed)."""
    sys.path.insert(0, str(ROOT / "tool"))
    import gen_aero_scenes
    s = json.loads((CONFIG / RUNS[name][0]).read_text(encoding="utf-8"))
    s["_comment"] = (f"S3 Task 10, V7's snapshot probe (tool/aero_v7.py probe-snapshot): app/config/aero/{RUNS[name][0]} "
                     f"with coupling.snapshot always")
    s["coupling"]["snapshot"] = "always"
    s["simulation"]["output_dir"] = f"s3/v7/{PROBE_DIR}/{name}"
    path = V7_DIR / PROBE_DIR / "scenes" / f"{name}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(gen_aero_scenes.text(s), encoding="utf-8", newline="\n")
    return path


def cmd_probe_snapshot(args):
    rc = 0
    for n in args.names or PROBE_RUNS:
        if n not in RUNS:
            sys.exit(f"aero_v7: no run {n} (the runs: {', '.join(RUNS)})")
        r = run_one(f"{PROBE_DIR}/{n}", args, scene=probe_scene(n),
                    what=f"{RUNS[n][1]}, coupling.snapshot always (the air's snapshot cost)")
        rc = r or rc
        if r == 3:
            return 3
    return rc


def cmd_run(args):
    names = args.names or RUN_ORDER
    for n in names:
        if n not in RUNS:
            sys.exit(f"aero_v7: no run {n} (the runs: {', '.join(RUNS)})")
        if not (CONFIG / RUNS[n][0]).exists():
            sys.exit(f"aero_v7: no scene app/config/aero/{RUNS[n][0]}")
    rc = 0
    for n in names:
        r = run_one(n, args)
        rc = r or rc
        if r == 3:
            return 3
    return rc


# --------------------------------------------------------------------------------------------------------------- reading

def read_csv(path):
    """{column: np.ndarray} of a CSV written by cs::CsvWriter or the air's ledger ('#' lines skipped, a row of names first)."""
    import numpy as np
    names, rows = None, []
    with open(path, newline="", encoding="utf-8") as f:
        for line in csv.reader(f):
            if not line or line[0].startswith("#"):
                continue
            if names is None:
                names = [x.strip() for x in line]
                continue
            rows.append([float(x) for x in line])
    if names is None:
        raise ValueError(f"{path}: no header")
    a = np.array(rows, dtype=float).reshape(-1, len(names))
    return {n: a[:, i] for i, n in enumerate(names)}


def cut(table, n):
    return {k: v[:n] for k, v in table.items()}


def settings(cfg):
    """The scene's numbers V7 varies or reads (resolved_config.json, the air inline)."""
    c, air = cfg["coupling"], cfg["air"]
    if isinstance(air, str):
        air = json.loads(air)
    return {"h0": float(c["h0"]), "k_max": int(c["k_max"]), "probe_stride": int(c["probe_stride"]),
            "K_min": int(cfg["contact"]["K_min"]), "rel_tol": float(cfg["linear_solver"]["rel_tol"]),
            "fine_level": int(air["scene"]["fine_level"]), "dt": float(cfg["simulation"]["dt"])}


# ------------------------------------------------------------------------------------------------------------ statistics

def stat(x):
    """mean, median, p95, max of an array (nan when empty)"""
    import numpy as np
    x = np.asarray(x, dtype=float)
    if x.size == 0:
        return {"mean": float("nan"), "median": float("nan"), "p95": float("nan"), "max": float("nan")}
    return {"mean": float(x.mean()), "median": float(np.median(x)), "p95": float(np.percentile(x, 95)), "max": float(x.max())}


def fit_line(x, y):
    """Least squares y = a + b x: (a, b, R^2); None when x does not vary."""
    import numpy as np
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if x.size < 2 or np.ptp(x) == 0:
        return None
    b, a = np.polyfit(x, y, 1)
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    ss_res = float(np.sum((y - (a + b * x)) ** 2))
    return float(a), float(b), (1.0 - ss_res / ss_tot) if ss_tot > 0 else 1.0


def step_kinds(t, h, h0, dt):
    """Per step: at h0, a frame landing (below h0 within 2 h0 of its frame's end: the runner lands the frame's last step on it
    or halves what is left, src/couple/aero_simulator.cu step_size), or below h0 otherwise (the air's CFL step or the
    a-priori bound dx_band / (c_s v_max)). Boolean arrays (at_h0, landing, limited)."""
    import numpy as np
    t, h = np.asarray(t, dtype=float), np.asarray(h, dtype=float)
    at_h0 = np.abs(h - h0) <= 1e-9 * h0
    frame_end = (np.floor(t / dt + 1e-9) + 1.0) * dt
    landing = ~at_h0 & (frame_end - t <= 2.0 * h0 * (1.0 + 1e-6))
    return at_h0, landing, ~at_h0 & ~landing


def hours(ms_sum, T):
    """Hours of wall clock per simulated second from the steps' ms over T simulated seconds."""
    return ms_sum / T / 3.6e6 if T > 0 else float("nan")


S2_AIR_ALONE = {5: 130.2, 6: 348.9}   # ms a step: S2's air alone at stride 1, the developed state (aero-s2-measurements.md 6.4)
WINDOWS = [("the dryer's ramp", 0.0, 0.1), ("the jet", 0.1, None)]


def analyse(L, A=None, cfg=None, info=None, gpu=None, S=None):
    """V7's numbers of one run from its ledger L (and the air's ledger A, the resolved scene, run.json and gpu.csv's rows).

    steps, T (the simulated time: the last step's end), steps per simulated second (n / T), the steps at h0, the frame landings
    and the steps below h0 otherwise (step_kinds; the smallest h);
    total_ms: mean, median, p95, max, its sum (s); the split per step (mean, median): shell_ms (the shell's solves and its
    commit), robin_ms (the air's Robin solves), air_ms (the air's begin_step, the probe on a probed step, the warm start),
    commit_ms (the air's commit), other = total - the four (the driver's own kernels and host work: the operators, beta, the
    residuals, the snapshot when taken; the ledger.h definitions); air + commit (the air's step as S2 timed it alone) and the
    coupling's part, total - air - commit;
    the hours of wall clock per simulated second at the run's own steps (the sum of total_ms over T) and at 1/h0 steps per
    second (the mean total_ms times 1/h0), and the 2 s teaser's hours at each;
    sweeps (the ledger's regular sweeps K): mean, median, max, the share of steps at K = 1, the capped share; the steps with a
    sealed pocket (n_pockets > 0) and the capped share among them and among the others;
    the shell: ms per solve (the sum of shell_ms over the sum of shell_solves, K + 1 a step: sweep 0 and the regular sweeps),
    outer iterations, Newton iterations and PCG iterations per solve, and per window; the least-squares line shell_ms = a + b
    shell_solves over the dryer's ramp's steps (b: one more solve, a warm re-solve; a: the step's fixed part, the first solve's
    excess over a re-solve plus the shell's commit) with R^2, and the same for the PCG and outer iterations;
    the Robin solve: ms per solve (robin_ms over the Robin solves, K + 1 a step with walls: one after sweep 0 and one per
    regular sweep, aero_simulator.cu run_step), the Poisson iterations per solve (poisson_iters_mean weighted by the solves),
    the commit's iterations (mean);
    the probe (every probe_stride steps): air_ms on the probed steps against the others, and the air ledger's probe_ms;
    redo (sum, steps), flagged; the air's snapshots (snapshot_ms > 0: count, mean, max) and restores (restore_ms > 0);
    the air's own timers per step (the air ledger, tool/air_stats.py's groups: advect = reseeding + particle advection +
    adaptive (with the wall build) + P2G + NFM; walls; components; Robin; probe; commit), its leaf cells and particles (max);
    the walls at the first step and their largest count; the shell's contact pairs at a step's end (stats.csv: pairs_pt,
    pairs_ee, pairs_ph of the committed attempt's last solve): the largest count and the steps with any;
    per window (the dryer's ramp, 0 to 0.1 s; the jet, 0.1 s to the end): steps, sweeps, capped share, total_ms mean and median,
    the hours per simulated second at the window's own steps;
    S2's air alone at the same L_b (S2_AIR_ALONE) and the coupling's overhead, total - S2's air step;
    the GPU's memory (gpu.csv: the sample before the run, the peak, the peak less it) and the wall time (run.json) against the
    steps' sum (the rest: the start, the frames' surfaces and the air's dumps)."""
    import numpy as np
    n = len(L["step"])
    out = {"steps": n}
    if n == 0:
        return out
    T = float(L["t"][-1] + L["h"][-1])
    out["T"] = T
    out["steps_per_s"] = n / T
    if cfg:
        s = settings(cfg)
        out["settings"] = s
        at, land, lim = step_kinds(L["t"], L["h"], s["h0"], s["dt"])
        out["steps_at_h0"], out["steps_landing"], out["steps_limited"] = int(at.sum()), int(land.sum()), int(lim.sum())
        out["h_min"] = float(L["h"].min())
        out["steps_per_s_nominal"] = 1.0 / s["h0"]
    tot = L["total_ms"]
    parts = {c: L[c] for c in ("shell_ms", "robin_ms", "air_ms", "commit_ms")}
    other = tot - sum(parts.values())
    out["total"] = stat(tot)
    out["total_sum_s"] = float(tot.sum()) / 1e3
    for c, v in list(parts.items()) + [("other_ms", other), ("air_commit_ms", L["air_ms"] + L["commit_ms"]),
                                         ("coupling_ms", tot - L["air_ms"] - L["commit_ms"])]:
        out[c] = {"mean": float(v.mean()), "median": float(np.median(v))}
    out["h_per_s"] = hours(float(tot.sum()), T)
    out["h_2s"] = 2.0 * out["h_per_s"]
    if cfg:
        out["h_per_s_nominal"] = float(tot.mean()) / out["settings"]["h0"] / 3.6e6
        out["h_2s_nominal"] = 2.0 * out["h_per_s_nominal"]
    K = L["sweeps"].astype(int)
    capped = L["capped"] > 0
    pockets = L["n_pockets"] > 0
    out["sweeps"] = {"mean": float(K.mean()), "median": float(np.median(K)), "max": int(K.max()),
                     "share_1": float(np.mean(K == 1)), "hist": {str(k): int(np.sum(K == k)) for k in range(int(K.max()) + 1)}}
    out["capped"] = int(capped.sum())
    out["capped_share"] = float(capped.mean())
    out["pocket_steps"] = int(pockets.sum())
    out["pockets_max"] = int(L["n_pockets"].max())
    out["capped_share_pocket"] = float(capped[pockets].mean()) if pockets.any() else float("nan")
    out["capped_share_no_pocket"] = float(capped[~pockets].mean()) if (~pockets).any() else float("nan")
    solves = L["shell_solves"]
    out["shell_per_solve_ms"] = float(L["shell_ms"].sum() / solves.sum())
    out["outer_per_solve"] = float(L["shell_outer_iters"].sum() / solves.sum())
    out["newton_per_solve"] = float(L["shell_newton"].sum() / solves.sum())
    out["pcg_per_solve"] = float(L["shell_pcg_iters"].sum() / solves.sum())
    # the first solve against the warm re-solves: the line over the dryer's ramp, where the steps' solves vary (1 to 9) and the
    # sheet's state little; over the whole run the per-solve cost changes with the state (the contact pairs after an event
    # double it), which a line through every step would read as a negative fixed part
    ramp = L["t"] < WINDOWS[0][2] - 1e-12
    f = fit_line(solves[ramp], L["shell_ms"][ramp])
    out["shell_fit"] = None if f is None else {"fixed_ms": f[0], "per_solve_ms": f[1], "r2": f[2]}
    f = fit_line(solves[ramp], L["shell_pcg_iters"][ramp])
    out["pcg_fit"] = None if f is None else {"fixed": f[0], "per_solve": f[1], "r2": f[2]}
    f = fit_line(solves[ramp], L["shell_outer_iters"][ramp])
    out["outer_fit"] = None if f is None else {"fixed": f[0], "per_solve": f[1], "r2": f[2]}
    robin_solves = np.where(L["n_walls"] > 0, K + 1, 0)
    out["robin_solves"] = int(robin_solves.sum())
    out["robin_per_solve_ms"] = float(L["robin_ms"].sum() / robin_solves.sum()) if robin_solves.sum() else float("nan")
    out["poisson_per_solve"] = (float(np.sum(L["poisson_iters_mean"] * robin_solves) / robin_solves.sum())
                                if robin_solves.sum() else float("nan"))
    out["commit_iters"] = float(L["commit_iters"].mean())
    probe = L["probe"] > 0
    out["probe_steps"] = int(probe.sum())
    out["air_ms_probe"] = float(L["air_ms"][probe].mean()) if probe.any() else float("nan")
    out["air_ms_no_probe"] = float(L["air_ms"][~probe].mean()) if (~probe).any() else float("nan")
    out["probe_amortized_ms"] = (float((L["air_ms"][probe].sum() - probe.sum() * out["air_ms_no_probe"]) / n)
                                 if probe.any() and (~probe).any() else float("nan"))
    out["redo"] = int(L["redo"].sum())
    out["redo_steps"] = int(np.sum(L["redo"] > 0))
    out["flagged"] = int(L["flagged"].sum())
    out["walls_first"] = int(L["n_walls"][0])
    out["walls_max"] = int(L["n_walls"].max())
    out["windows"] = []
    for label_, t0, t1 in WINDOWS:
        sel = (L["t"] >= t0 - 1e-12) & ((L["t"] < t1 - 1e-12) if t1 is not None else True)
        if not np.any(sel):
            continue
        span = float((L["t"][sel][-1] + L["h"][sel][-1]) - L["t"][sel][0])
        out["windows"].append({"label": label_, "t0": float(L["t"][sel][0]), "t1": float(L["t"][sel][-1] + L["h"][sel][-1]),
                               "steps": int(sel.sum()), "sweeps_mean": float(K[sel].mean()),
                               "capped_share": float(capped[sel].mean()), "total_mean": float(tot[sel].mean()),
                               "total_median": float(np.median(tot[sel])), "h_per_s": hours(float(tot[sel].sum()), span),
                               "shell_per_solve_ms": float(L["shell_ms"][sel].sum() / solves[sel].sum()),
                               "robin_per_solve_ms": (float(L["robin_ms"][sel].sum() / robin_solves[sel].sum())
                                                      if robin_solves[sel].sum() else float("nan")),
                               "pocket_share": float(pockets[sel].mean())})
    if A is not None and len(A.get("step", [])):
        A = cut(A, n)
        adv = sum(A[c] for c in ("reseeding_ms", "particle_advection_ms", "adaptive_ms", "p2g_ms", "nfm_ms"))
        out["air_timers"] = {"advect": float(adv.mean()), **{c[:-3]: float(A[c].mean()) for c in
                                                            ("walls_ms", "components_ms", "robin_ms", "probe_ms", "commit_ms")}}
        aprobe = A["probe"] > 0
        out["probe_ms_air"] = float(A["probe_ms"][aprobe].mean()) if aprobe.any() else float("nan")
        out["leaf_cells_max"] = int(A["n_leaf_cells"].max())
        out["particles_max"] = int(A["n_particles"].max())
        snap, rest = A["snapshot_ms"] > 0, A["restore_ms"] > 0
        out["snapshots"] = {"count": int(snap.sum()), "mean_ms": float(A["snapshot_ms"][snap].mean()) if snap.any() else None,
                            "max_ms": float(A["snapshot_ms"].max()) if snap.any() else None}
        out["restores"] = {"count": int(rest.sum()), "mean_ms": float(A["restore_ms"][rest].mean()) if rest.any() else None}
        for c in ("trace_no_predecessor", "trace_shared_face"):
            if c in A:
                out[c] = int(A[c].sum())
    if cfg:
        lb = out["settings"]["fine_level"]
        if lb in S2_AIR_ALONE:
            out["s2_air_alone_ms"] = S2_AIR_ALONE[lb]
            out["overhead_vs_s2_ms"] = float(tot.mean()) - S2_AIR_ALONE[lb]
    if S is not None and len(S.get("pairs_pt", [])):
        pairs = S["pairs_pt"][:n] + S["pairs_ee"][:n] + S["pairs_ph"][:n]   # the shell's active set at a step's end
        out["contact_pairs_max"] = int(pairs.max())
        out["contact_steps"] = int(np.sum(pairs > 0))
    if gpu:
        mem = [r[3] for r in gpu]
        out["mem_before_mib"], out["mem_peak_mib"] = mem[0], max(mem)
        out["mem_over_mib"] = max(mem) - mem[0]
        out["gpu_samples"] = len(gpu)
    if info:
        out["wall_s"] = info.get("wall_s")
        out["exit_code"] = info.get("exit_code")
        out["shared_with"] = info.get("shared_with", [])
        out["start"], out["end"] = info.get("start"), info.get("end")
        if out["wall_s"]:
            out["outside_steps_s"] = out["wall_s"] - out["total_sum_s"]
    return out


def analyse_probe(L, A, main_L=None, particles_at=None):
    """The snapshot probe (coupling.snapshot always): the steps whose air ledger row has a snapshot (snapshot_ms > 0): count,
    mean, median, max ms and the particles then; the line snapshot_ms = a + b particles over them (b in ms per million
    particles: the snapshot copies the particles' persistent fields to pinned host memory, S2 section 4.9) and, when it fits
    (R^2 >= PROBE_FIT_R2), its value at particles_at (the timed run's largest count); the restores (restore_ms > 0); the step's
    total_ms (mean) against the timed
    run's same steps (main_L's first steps: the difference is the snapshot's share of the step plus the run-to-run scatter)."""
    import numpy as np
    n = len(L["step"])
    A = cut(A, n)
    snap = A["snapshot_ms"] > 0
    out = {"steps": n, "snapshots": int(snap.sum()), "restores": int(np.sum(A["restore_ms"] > 0))}
    if snap.any():
        ms, parts = A["snapshot_ms"][snap], A["n_particles"][snap]
        out.update({"mean_ms": float(ms.mean()), "median_ms": float(np.median(ms)), "max_ms": float(ms.max()),
                    "particles_max": int(parts.max())})
        f = fit_line(parts / 1e6, ms)
        out["fit"] = None if f is None else {"ms": f[0], "ms_per_M": f[1], "r2": f[2]}
        if f is not None and particles_at and f[2] >= PROBE_FIT_R2:   # no extrapolation from a line that fits nothing
            out["particles_at"] = int(particles_at)
            out["ms_at"] = f[0] + f[1] * particles_at / 1e6
    if main_L is not None:
        m = min(n, len(main_L["step"]))
        out["total_mean_probe"] = float(L["total_ms"][:m].mean())
        out["total_mean_main"] = float(main_L["total_ms"][:m].mean())
    return out


def contact_split(L, S):
    """The shell solve with and without contact: the steps whose shell has an active pair at the step's end (stats.csv's
    pairs_pt + pairs_ee + pairs_ph > 0) against the others: steps, the time span, ms, outer and PCG iterations a solve (sums over
    the solves). V7's runs have no pair; V6(b)'s (Task 9's run) has its layers' pairs after its event (doc section 4.3)."""
    n = len(L["step"])
    pairs = S["pairs_pt"][:n] + S["pairs_ee"][:n] + S["pairs_ph"][:n]
    out = {}
    for name, sel in (("with pairs", pairs > 0), ("without", pairs == 0)):
        if not sel.any():
            continue
        solves = L["shell_solves"][sel].sum()
        out[name] = {"steps": int(sel.sum()), "t0": float(L["t"][sel].min()), "t1": float((L["t"] + L["h"])[sel].max()),
                     "ms_per_solve": float(L["shell_ms"][sel].sum() / solves),
                     "outer_per_solve": float(L["shell_outer_iters"][sel].sum() / solves),
                     "pcg_per_solve": float(L["shell_pcg_iters"][sel].sum() / solves)}
    return out


V6B_DIR = OUT / "v6" / "b_folded_jet"   # Task 9's V6(b) run: the shell solve with contact (contact_split)


def read_gpu(path):
    """gpu.csv's rows as (time, elapsed s, utilization %, memory used MiB, memory total MiB)."""
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append((r["time"], float(r["elapsed_s"]), float(r["utilization_pct"]), float(r["memory_used_mib"]),
                         float(r["memory_total_mib"])))
    return rows


def load_run(d):
    """(ledger, air ledger or None, resolved config, run.json or None, gpu rows or None, stats.csv or None) of a run
    directory."""
    d = Path(d)
    L = read_csv(d / "ledger.csv")
    A = read_csv(d / "air_ledger.csv") if (d / "air_ledger.csv").exists() else None
    cfg = read_json(d / "resolved_config.json")
    info = read_json(d / "run.json")
    gpu = read_gpu(d / "gpu.csv") if (d / "gpu.csv").exists() else None
    S = read_csv(d / "stats.csv") if (d / "stats.csv").exists() else None
    return L, A, cfg, info, gpu, S


# --------------------------------------------------------------------------------------------------------- the cross-checks

S4_ROOT = ROOT.parent / "s4-scene" / "output" / "s4"
S4_RUNS = {"teaser_r3": "S4's round 3: the teaser at L_b 4, K_min 2, rel_tol 1e-4, h0 1.95e-4 s, the plane's skin only coupled",
           "teaser_cost": "S4's cost run: the teaser at L_b 5 (S3's defaults), the hand collider and the held strip"}


def s4_crosscheck(d, window=0.2):
    """S4's coupled teaser runs (another worktree, read only): the ledger's steps, T, total_ms (mean, median), the hours per
    simulated second at its own steps and the run's hours, the walls at the first step, sweeps and capped share; the same over
    its first `window` seconds."""
    import numpy as np
    L = read_csv(Path(d) / "ledger.csv")
    n = len(L["step"])
    T = float(L["t"][-1] + L["h"][-1])
    tot = L["total_ms"]
    out = {"dir": Path(d).as_posix(), "steps": n, "T": T, "total_mean": float(tot.mean()), "total_median": float(np.median(tot)),
           "h_per_s": hours(float(tot.sum()), T), "h_run": float(tot.sum()) / 3.6e6, "walls_first": int(L["n_walls"][0]),
           "sweeps_mean": float(L["sweeps"].mean()), "capped_share": float((L["capped"] > 0).mean()),
           "h_max": float(L["h"].max())}
    sel = L["t"] < window - 1e-12
    if sel.any() and sel.sum() < n:
        span = float(L["t"][sel][-1] + L["h"][sel][-1])
        out["first"] = {"window": window, "steps": int(sel.sum()), "total_mean": float(tot[sel].mean()),
                        "total_median": float(np.median(tot[sel])), "sweeps_mean": float(L["sweeps"][sel].mean()),
                        "capped_share": float((L["capped"][sel] > 0).mean()), "h_per_s": hours(float(tot[sel].sum()), span)}
    return out


# ------------------------------------------------------------------------------------------------------------ formatting

def fmt(x, spec=".3g"):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return "–"
    return format(x, spec)


def pct(x):
    return "–" if x is None or not math.isfinite(x) else f"{100.0 * x:.1f} %"


def table(head, rows):
    lines = ["| " + " | ".join(head) + " |", "| " + " | ".join("---" for _ in head) + " |"]
    lines += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(lines)


def sci(x):
    """A small number as the scenes are read: 1e-4, 1.95e-4, 4.9e-5, 1e-8 (no exponent padding)."""
    if x is None or not math.isfinite(x) or x == 0:
        return fmt(x, "g")
    m, e = f"{x:.3g}".split("e") if "e" in f"{x:.3g}" else (None, None)
    if m is None:
        e = math.floor(math.log10(abs(x)))
        m = f"{x / 10 ** e:.3g}"
    return f"{m}e{int(e)}"


def label(name, r):
    s = r.get("settings", {})
    return (f"{name}: L_b {s.get('fine_level', '?')}, K_min {s.get('K_min', '?')}, rel_tol {sci(s.get('rel_tol'))}, "
            f"h0 {sci(s.get('h0'))} s")


RUN_ORDER_DOC = ["L4_teaser", "L4", "L5", "L6"]


def gpu_word(r):
    """The protocol's verdict from run.json: idle, shared with ..., or no run.json (a run still going, or not this tool's)."""
    if r.get("wall_s") is None and r.get("exit_code") is None:
        return "no run.json"
    return ("shared with " + ", ".join(r["shared_with"])) if r.get("shared_with") else "idle"


def report_tables(R, s4=None, probes=None, contact=None):
    """The Markdown tables of doc/aero-s3-measurements.md section 5 from analyse()'s results R {run: numbers}, S4's
    cross-check (s4_crosscheck), the snapshot probe (analyse_probe) and V6(b)'s shell solve with contact (contact_split)."""
    names = [n for n in RUN_ORDER_DOC if n in R]
    nan = float("nan")
    out = ["### 5.2 The runs\n", table(
        ["run", "steps: at h0, frame landings, below h0 otherwise (smallest h, s)", "steps per simulated second (1/h0)",
         "walls: first step, max; contact pairs (max)", "leaf cells, particles (max)",
         "GPU memory: peak, over the sample before (GiB)",
         "wall time (min); in the steps", "GPU"],
        [[label(n, R[n]),
          f"{R[n]['steps']}: {R[n].get('steps_at_h0', '–')}, {R[n].get('steps_landing', '–')}, "
          f"{R[n].get('steps_limited', '–')} ({sci(R[n].get('h_min'))})",
          f"{R[n]['steps_per_s']:,.0f} ({fmt(R[n].get('steps_per_s_nominal'), ',.0f')})",
          f"{R[n]['walls_first']}, {R[n]['walls_max']}; {R[n].get('contact_pairs_max', '–')}",
          f"{fmt(R[n].get('leaf_cells_max', nan) / 1e6, '.2f')} M, {fmt(R[n].get('particles_max', nan) / 1e6, '.2f')} M",
          f"{fmt(R[n].get('mem_peak_mib', nan) / 1024, '.2f')}, {fmt(R[n].get('mem_over_mib', nan) / 1024, '.2f')}",
          f"{fmt((R[n].get('wall_s') or nan) / 60, '.1f')}; {R[n]['total_sum_s'] / 60:.1f}",
          gpu_word(R[n])] for n in names])]
    out += ["\n### 5.3 The cost per step and per simulated second\n", table(
        ["run", "ms a step: mean, median, p95, max", "shell", "Robin", "air", "commit", "other",
         "air + commit; the coupling (the rest)", "h per simulated second: own steps; at 1/h0", "2 s (h): own steps; at 1/h0"],
        [[n, f"{R[n]['total']['mean']:.1f}, {R[n]['total']['median']:.1f}, {R[n]['total']['p95']:.1f}, "
             f"{R[n]['total']['max']:.1f}",
          f"{R[n]['shell_ms']['mean']:.1f}", f"{R[n]['robin_ms']['mean']:.1f}", f"{R[n]['air_ms']['mean']:.1f}",
          f"{R[n]['commit_ms']['mean']:.1f}", f"{R[n]['other_ms']['mean']:.1f}",
          f"{R[n]['air_commit_ms']['mean']:.1f}; {R[n]['coupling_ms']['mean']:.1f}",
          f"{R[n]['h_per_s']:.2f}; {fmt(R[n].get('h_per_s_nominal'), '.2f')}",
          f"{R[n]['h_2s']:.2f}; {fmt(R[n].get('h_2s_nominal'), '.2f')}"] for n in names])]
    out += ["\n### 5.4 The uncertain terms: the shell solve, the Robin solve, the sweeps\n", table(
        ["run", "sweeps: mean, median, max; K = 1; capped", "pocket steps (capped among them; among the others)",
         "shell: ms a solve; outer, Newton, PCG iterations a solve", "shell's line: a re-solve, the step's fixed part (ms; R²)",
         "Robin: ms a solve; Poisson iterations a solve", "commit: Poisson iterations",
         "probe: air ms on a probed step, the others (amortized a step)", "redo; flagged; snapshots, restores"],
        [[n, f"{R[n]['sweeps']['mean']:.2f}, {R[n]['sweeps']['median']:g}, {R[n]['sweeps']['max']}; "
             f"{pct(R[n]['sweeps']['share_1'])}; {pct(R[n]['capped_share'])}",
          f"{R[n]['pocket_steps']} ({pct(R[n]['capped_share_pocket'])}; {pct(R[n]['capped_share_no_pocket'])})",
          f"{R[n]['shell_per_solve_ms']:.1f}; {R[n]['outer_per_solve']:.2f}, {R[n]['newton_per_solve']:.2f}, "
          f"{R[n]['pcg_per_solve']:.0f}",
          ("–" if not R[n]["shell_fit"] else
           f"{R[n]['shell_fit']['per_solve_ms']:.1f}, {R[n]['shell_fit']['fixed_ms']:.1f} ({R[n]['shell_fit']['r2']:.2f})"),
          f"{R[n]['robin_per_solve_ms']:.1f}; {R[n]['poisson_per_solve']:.1f}", f"{R[n]['commit_iters']:.1f}",
          f"{fmt(R[n]['air_ms_probe'], '.1f')}, {fmt(R[n]['air_ms_no_probe'], '.1f')} ({fmt(R[n]['probe_amortized_ms'], '.1f')})",
          f"{R[n]['redo']}; {R[n]['flagged']}; {R[n].get('snapshots', {}).get('count', '–')}, "
          f"{R[n].get('restores', {}).get('count', '–')}"] for n in names])]
    if contact:
        out += ["\nThe shell solve with contact: V6(b)'s run (§4.3, `output/s3/v6/b_folded_jet`), its steps with an active pair at "
                "the step's end against the others\n", table(
                    ["steps", "number", "t (s)", "shell: ms a solve", "outer iterations a solve", "PCG iterations a solve"],
                    [[k, v["steps"], f"{v['t0']:.4g} to {v['t1']:.4g}", f"{v['ms_per_solve']:.1f}", f"{v['outer_per_solve']:.2f}",
                      f"{v['pcg_per_solve']:.0f}"] for k, v in contact.items()])]
    rows = []
    for n in names:
        for w in R[n]["windows"]:
            rows.append([n, f"{w['label']} ({w['t0']:.3g} to {w['t1']:.3g} s)", w["steps"], f"{w['sweeps_mean']:.2f}",
                         pct(w["capped_share"]), pct(w["pocket_share"]), f"{w['shell_per_solve_ms']:.1f}",
                         fmt(w["robin_per_solve_ms"], ".1f"), f"{w['total_mean']:.1f}, {w['total_median']:.1f}",
                         f"{w['h_per_s']:.2f}"])
    out += ["\n### 5.5 The dryer's ramp and the jet\n", table(
        ["run", "window", "steps", "sweeps (mean)", "capped", "steps with a pocket", "shell: ms a solve", "Robin: ms a solve",
         "ms a step: mean, median", "h per simulated second (its own steps)"], rows)]
    out += ["\n### 5.6 The air: its own timers (the air ledger, ms a step) and S2's air alone\n", table(
        ["run", "advect", "walls", "components", "Robin", "probe", "commit", "S2's air alone (stride 1, developed)",
         "ms a step less S2's air alone"],
        [[n] + [fmt(R[n].get("air_timers", {}).get(k), ".1f") for k in ("advect", "walls", "components", "robin", "probe",
                                                                         "commit")]
         + [fmt(R[n].get("s2_air_alone_ms"), ".1f"), fmt(R[n].get("overhead_vs_s2_ms"), ".1f")] for n in names])]
    out += ["\n### 5.7 S3 section 6's model with the measured inputs\n", table(
        ["L_b, settings", "air step (air + commit)", "shell solve", "Robin solve", "K (mean)", "other", "ms a step (mean)",
         "steps per simulated second: 1/h0; the run's own", "h per simulated second: at 1/h0; at the run's own steps",
         "2 s (h): at 1/h0; at the run's own steps"],
        [[label(n, R[n]).split(": ", 1)[1], f"{R[n]['air_commit_ms']['mean']:.0f} ms", f"{R[n]['shell_per_solve_ms']:.1f} ms",
          f"{R[n]['robin_per_solve_ms']:.1f} ms", f"{R[n]['sweeps']['mean']:.2f}", f"{R[n]['other_ms']['mean']:.0f} ms",
          f"{R[n]['total']['mean']:.0f}", f"{fmt(R[n].get('steps_per_s_nominal'), ',.0f')}; {R[n]['steps_per_s']:,.0f}",
          f"{fmt(R[n].get('h_per_s_nominal'), '.2f')}; {R[n]['h_per_s']:.2f}",
          f"{fmt(R[n].get('h_2s_nominal'), '.2f')}; {R[n]['h_2s']:.2f}"]
         for n in names])]
    if probes:
        out += ["\n### 5.8 The air's snapshot (`coupling.snapshot` always, the first frames)\n", table(
            ["run", "steps", "snapshots; restores", "snapshot ms: mean, median, max", "particles (max at a snapshot)",
             "the line: ms + ms per M particles (R²)", "at the timed run's largest particle count",
             "ms a step: the probe, the timed run's same steps (mean)"],
            [[n, p["steps"], f"{p['snapshots']}; {p['restores']}",
              (f"{p['mean_ms']:.2f}, {p['median_ms']:.2f}, {p['max_ms']:.2f}" if p["snapshots"] else "–"),
              (f"{p['particles_max'] / 1e6:.2f} M" if p["snapshots"] else "–"),
              ("–" if not p.get("fit") else
               f"{p['fit']['ms']:.2f} + {p['fit']['ms_per_M']:.2f} ({p['fit']['r2']:.2f})" if p["fit"]["r2"] >= PROBE_FIT_R2 else
               f"no trend (R² {p['fit']['r2']:.3f})"),
              ("–" if "ms_at" not in p else f"{p['ms_at']:.1f} ms at {p['particles_at'] / 1e6:.2f} M"),
              (f"{p['total_mean_probe']:.1f}, {p['total_mean_main']:.1f}" if "total_mean_main" in p else "–")]
             for n, p in probes.items()])]
    if s4:
        rows = []
        for k, v in s4.items():
            rows.append([f"{k}: {S4_RUNS.get(k, '')}", v["steps"], f"{v['T']:.3g}", f"{v['walls_first']}",
                         f"{v['sweeps_mean']:.2f}; {pct(v['capped_share'])}", f"{v['total_mean']:.1f}, {v['total_median']:.1f}",
                         f"{v['h_per_s']:.2f}; {v['h_run']:.2f}",
                         ("–" if "first" not in v else
                          f"{v['first']['total_mean']:.1f}; {v['first']['sweeps_mean']:.2f}; {pct(v['first']['capped_share'])}; "
                          f"{v['first']['h_per_s']:.2f}")])
        out += ["\n### 5.9 S4's runs: the cross-check (another worktree, read only)\n", table(
            ["run", "steps", "T (s)", "walls, first step", "sweeps (mean); capped", "ms a step: mean, median",
             "h per simulated second; the run's hours",
             "its first 0.2 s: ms a step (mean); sweeps; capped; h per simulated second"], rows)]
    return "\n".join(out) + "\n"


# ------------------------------------------------------------------------------------- the numbers the prose quotes

MODEL = {5: (80.0, 5.0), 6: (250.0, 30.0)}   # S3 section 6's air step and Robin solve (ms) by L_b
MODEL_CELL = (100.0, 6)                       # its nearest cell to the measurement: a 100 ms shell solve, K = 6
MODEL_STEPS = 1.0 / 4.9e-5                     # 20,408 steps per simulated second, the corrected model's


def run_extras(L, SH=None, cfg=None, info=None):
    """The numbers section 5's prose quotes from one run beyond analyse(): the capped steps without a pocket and their r_p and
    r_d over the stop test's tolerance eps_a + eps_r dv (medians); the plane at the run's end from sheet.csv (its centre's fall
    since t = 0 in cm, its velocity) and the fastest vertex over the run; the speed at which when_needed's bound fires,
    0.5 dx_band / (c_s h0) (src/couple/aero_simulator.cu take_snapshot, dx_band the fine level's cell, 1 / 2^(3 + L_b) m); the
    process polls and the GPU before the run (run.json)."""
    import numpy as np
    c = (cfg or {}).get("coupling", {})
    eps_a, eps_r = float(c.get("eps_a", 1e-6)), float(c.get("eps_r", 1e-2))
    tol = eps_a + eps_r * L["dv"]
    sel = (L["capped"] > 0) & (L["n_pockets"] == 0)
    out = {"capped_no_pocket": int(sel.sum())}
    if sel.any():
        out["rp_tol_median"] = float(np.median(L["r_p"][sel] / tol[sel]))
        out["rd_tol_median"] = float(np.median(L["r_d"][sel] / tol[sel]))
    if SH is not None and len(SH.get("step", [])) > 1:
        out["fall_cm"] = float((SH["z_c"][0] - SH["z_c"][-1]) * 100.0)   # row 0 is the state before the first step
        out["vx_end"], out["vz_end"] = float(SH["vx_c"][-1]), float(SH["vz_c"][-1])
        out["vertex_speed_max"] = float(np.max(SH["speed_max"][1:]))
    if cfg:
        s = settings(cfg)
        out["snapshot_bound_speed"] = 0.5 / 2 ** (3 + s["fine_level"]) / (float(c.get("c_s", 2.0)) * s["h0"])
    if info:
        out["proc_polls"], out["gpu_before"] = info.get("proc_polls"), info.get("gpu_before")
    return out


def prose_numbers(R, X, s4=None, probes=None):
    """Per run (X from run_extras, with analyse()'s R): the pocket share, the coupling's share of a step, the PCG iterations per
    Newton iteration, sweep 0's shell ms and PCG iterations from the ramp's lines (a + b), the probe's ms on a probed step, one
    sweep a step's ms and hours (the air step, other and two solves of each), the measured step over it, the teaser's 2 s at the
    jet's rate, the time outside the steps; across runs the level's ratio (L5 / L4, L6 / L5: a step and per simulated second at
    the same settings and steps), the settings' (L4 / L4_teaser per simulated second, L4_teaser / L4 a step), their product
    (L5 / L4_teaser), S3 section 6's nearest model cell against the measurement, S4's cross-check ratios and the snapshot probes'
    step excess."""
    runs = {}
    for n, r in R.items():
        x = dict(X.get(n, {}))
        x["pocket_share"] = r["pocket_steps"] / r["steps"]
        x["coupling_share"] = r["coupling_ms"]["mean"] / r["total"]["mean"]
        x["pcg_per_newton"] = r["pcg_per_solve"] / r["newton_per_solve"]
        if r.get("shell_fit"):
            x["sweep0_shell_ms"] = r["shell_fit"]["fixed_ms"] + r["shell_fit"]["per_solve_ms"]
        if r.get("pcg_fit"):
            x["sweep0_pcg"] = r["pcg_fit"]["fixed"] + r["pcg_fit"]["per_solve"]
        x["probe_extra_ms"] = r["air_ms_probe"] - r["air_ms_no_probe"]
        k1 = r["air_commit_ms"]["mean"] + 2.0 * (r["shell_per_solve_ms"] + r["robin_per_solve_ms"]) + r["other_ms"]["mean"]
        x["one_sweep_ms"], x["one_sweep_h_per_s"] = k1, k1 * r["steps_per_s"] / 3.6e6
        x["step_over_one_sweep"] = r["total"]["mean"] / k1
        jet = [w for w in r["windows"] if w["t0"] >= WINDOWS[1][1] - 1e-9]
        if jet:
            x["jet_2s_h"] = 2.0 * jet[0]["h_per_s"]
        x["outside_steps_s"] = r.get("outside_steps_s")
        runs[n] = x
    out = {"runs": runs, "ratios": {}}
    q = out["ratios"]

    def ratio(a, b, key):
        return R[a][key] / R[b][key] if a in R and b in R else None

    def step(a, b):
        return R[a]["total"]["mean"] / R[b]["total"]["mean"] if a in R and b in R else None
    q["level_L5_L4"] = {"step": step("L5", "L4"), "per_s": ratio("L5", "L4", "h_per_s")}
    q["level_L6_L5"] = {"step": step("L6", "L5"), "per_s": ratio("L6", "L5", "h_per_s")}
    q["settings_L4_L4teaser"] = {"step": step("L4_teaser", "L4"), "per_s": ratio("L4", "L4_teaser", "h_per_s")}
    q["L5_L4teaser_per_s"] = ratio("L5", "L4_teaser", "h_per_s")
    out["model"] = {}
    for n, lb in (("L5", 5), ("L6", 6)):
        if n in R:
            air, robin = MODEL[lb]
            ms = air + (1 + MODEL_CELL[1]) * (MODEL_CELL[0] + robin)
            h = ms * MODEL_STEPS / 3.6e6
            out["model"][n] = {"ms": ms, "h_per_s": h, "over_measured": h / R[n]["h_per_s"]}
    if s4:
        if "teaser_r3" in s4 and "first" in s4["teaser_r3"] and "L4_teaser" in R:
            q["L4teaser_over_r3_first"] = R["L4_teaser"]["total"]["mean"] / s4["teaser_r3"]["first"]["total_mean"]
        if "teaser_cost" in s4 and "L5" in R:
            q["L5_vs_teaser_cost"] = R["L5"]["total"]["mean"] / s4["teaser_cost"]["total_mean"] - 1.0
    if probes:
        out["probe_step_excess_ms"] = {n: p["total_mean_probe"] - p["total_mean_main"] for n, p in probes.items()
                                       if "total_mean_main" in p}
    return out


def prose_section(P):
    """The report's last section: prose_numbers() in words, one line a run and a line a ratio."""
    lines = ["\n### The numbers section 5's prose quotes beyond the tables\n"]
    for n, x in P["runs"].items():
        parts = [f"{x.get('capped_no_pocket', 0)} capped steps without a pocket, r_p / tol {fmt(x.get('rp_tol_median'), '.2f')} and "
                 f"r_d / tol {fmt(x.get('rd_tol_median'), '.2f')} (medians)",
                 f"a pocket at {pct(x['pocket_share'])} of the steps",
                 f"the plane at the end: fallen {fmt(x.get('fall_cm'), '.2f')} cm, v_x {fmt(x.get('vx_end'), '.3f')} m/s, "
                 f"v_z {fmt(x.get('vz_end'), '.3f')} m/s; the fastest vertex {fmt(x.get('vertex_speed_max'), '.3f')} m/s",
                 f"when_needed's bound fires at {fmt(x.get('snapshot_bound_speed'), '.1f')} m/s",
                 f"the coupling {pct(x['coupling_share'])} of a step",
                 f"{x['pcg_per_newton']:.0f} PCG iterations a Newton iteration",
                 f"sweep 0 from the ramp's lines {fmt(x.get('sweep0_shell_ms'), '.1f')} ms and {fmt(x.get('sweep0_pcg'), '.0f')} PCG "
                 f"iterations",
                 f"a probed step +{x['probe_extra_ms']:.1f} ms",
                 f"one sweep a step {x['one_sweep_ms']:.1f} ms, {x['one_sweep_h_per_s']:.2f} h per simulated second (the step "
                 f"{x['step_over_one_sweep']:.2f} times it)",
                 f"2 s at the jet's rate {fmt(x.get('jet_2s_h'), '.2f')} h",
                 f"outside the steps {fmt(x.get('outside_steps_s'), '.1f')} s",
                 f"{x.get('proc_polls', '–')} process polls, the GPU before {x.get('gpu_before', '–')}"]
        lines.append(f"- {n}: " + "; ".join(parts))
    q = P["ratios"]
    lines.append(f"- the level at the same settings: L5 / L4 {fmt(q['level_L5_L4']['step'], '.3f')} a step, "
                 f"{fmt(q['level_L5_L4']['per_s'], '.3f')} per simulated second; L6 / L5 {fmt(q['level_L6_L5']['step'], '.3f')} and "
                 f"{fmt(q['level_L6_L5']['per_s'], '.3f')}")
    lines.append(f"- the settings at L_b 4: L4_teaser / L4 {fmt(q['settings_L4_L4teaser']['step'], '.3f')} a step; L4 / L4_teaser "
                 f"{fmt(q['settings_L4_L4teaser']['per_s'], '.3f')} per simulated second")
    lines.append(f"- L5 at S3's defaults / L4_teaser per simulated second: {fmt(q['L5_L4teaser_per_s'], '.3f')} (the level's times "
                 f"the settings': {fmt((q['level_L5_L4']['per_s'] or float('nan')) * (q['settings_L4_L4teaser']['per_s'] or float('nan')), '.3f')})")
    for n, m in P.get("model", {}).items():
        lines.append(f"- S3 section 6's cell at a {MODEL_CELL[0]:.0f} ms shell solve and K = {MODEL_CELL[1]} for {n}: {m['ms']:.0f} ms, "
                     f"{m['h_per_s']:.2f} h per simulated second at {MODEL_STEPS:,.0f} steps, {m['over_measured']:.2f} times the "
                     f"measured")
    if "L4teaser_over_r3_first" in q:
        lines.append(f"- L4_teaser's step over S4 round 3's in its first 0.2 s: {q['L4teaser_over_r3_first']:.3f}")
    if "L5_vs_teaser_cost" in q:
        lines.append(f"- L5's step against S4's cost run's: {100.0 * q['L5_vs_teaser_cost']:+.1f} %")
    if P.get("probe_step_excess_ms"):
        lines.append("- the snapshot probes' steps over the timed runs' same steps: "
                     + ", ".join(f"{n} {v:+.1f} ms" for n, v in P["probe_step_excess_ms"].items()))
    return "\n".join(lines) + "\n"


def cmd_report(args):
    R, X = {}, {}
    for n in RUN_ORDER_DOC:
        d = run_dir(n)
        if not (d / "ledger.csv").exists():
            print(f"(no run {n})", file=sys.stderr)
            continue
        L, A, cfg, info, gpu, S = load_run(d)
        R[n] = analyse(L, A, cfg, info, gpu, S)
        SH = read_csv(d / "sheet.csv") if (d / "sheet.csv").exists() else None
        X[n] = run_extras(L, SH, cfg, info)
    s4 = {}
    s4_root = Path(args.s4_root) if args.s4_root else S4_ROOT
    for k in S4_RUNS:
        d = s4_root / k
        if (d / "ledger.csv").exists():
            s4[k] = s4_crosscheck(d)
        else:
            print(f"(no S4 run {k} in {d.as_posix()}: section 5.9 is printed without it; --s4-root names S4's output/s4)",
                  file=sys.stderr)
    probes = {}
    for n in PROBE_RUNS:
        d = V7_DIR / PROBE_DIR / n
        if (d / "ledger.csv").exists() and (d / "air_ledger.csv").exists():
            main = run_dir(n)
            main_L = read_csv(main / "ledger.csv") if (main / "ledger.csv").exists() else None
            probes[n] = analyse_probe(read_csv(d / "ledger.csv"), read_csv(d / "air_ledger.csv"), main_L,
                                      R.get(n, {}).get("particles_max"))
            probes[n]["shared_with"] = (read_json(d / "run.json") or {}).get("shared_with", [])
    contact = None
    if (V6B_DIR / "ledger.csv").exists() and (V6B_DIR / "stats.csv").exists():
        contact = contact_split(read_csv(V6B_DIR / "ledger.csv"), read_csv(V6B_DIR / "stats.csv"))
    P = prose_numbers(R, X, s4, probes)
    sys.stdout.write(report_tables(R, s4, probes, contact))
    sys.stdout.write(prose_section(P))
    if args.json:
        Path(args.json).write_text(json.dumps({"runs": R, "s4": s4, "snapshot_probe": probes, "v6b_contact": contact,
                                               "prose": P}, indent=1) + "\n", encoding="utf-8")
    return 0


# ------------------------------------------------------------------------------------- a window of possible host contention

FRAME_CLOCK = re.compile(r"\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+)\] \[info\] frame +(\d+) +t ")
FRAME_COLS = ("sweeps", "total_ms", "shell_per_solve", "shell_per_pcg", "robin_per_solve", "robin_per_iter", "air_ms",
              "commit_ms", "other_ms")


def frame_clock(log_path):
    """{frame: the wall-clock time its last step ended} from aero_run.log's frame lines (the runner logs a frame when its steps
    are done, before the frame's surface and dump)."""
    out = {}
    with open(log_path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = FRAME_CLOCK.search(line)
            if m:
                out[int(m.group(2))] = datetime.strptime(m.group(1), "%Y-%m-%d %H:%M:%S.%f")
    return out


def per_frame(L, dt):
    """{frame (1, 2, ...): FRAME_COLS over its steps}: the sweeps and ms a step (means), the shell's ms per solve and per PCG
    iteration and the Robin solve's ms per solve and per Poisson iteration (sums over the frame's solves, K + 1 a step each: the
    per-iteration times are the work-normalized ones, which a slower host would raise), air_ms, commit_ms and other (total less
    the four; means)."""
    import numpy as np
    frame = np.floor(L["t"] / dt + 1e-9).astype(int) + 1
    robin_solves = np.where(L["n_walls"] > 0, L["sweeps"] + 1, 0)
    other = L["total_ms"] - L["shell_ms"] - L["robin_ms"] - L["air_ms"] - L["commit_ms"]
    out = {}
    for k in np.unique(frame):
        s = frame == k
        iters = float(np.sum(L["poisson_iters_mean"][s] * robin_solves[s]))
        out[int(k)] = {"steps": int(s.sum()), "sweeps": float(L["sweeps"][s].mean()), "total_ms": float(L["total_ms"][s].mean()),
                       "shell_per_solve": float(L["shell_ms"][s].sum() / L["shell_solves"][s].sum()),
                       "shell_per_pcg": float(L["shell_ms"][s].sum() / max(L["shell_pcg_iters"][s].sum(), 1)),
                       "robin_per_solve": float(L["robin_ms"][s].sum() / max(robin_solves[s].sum(), 1)),
                       "robin_per_iter": float(L["robin_ms"][s].sum() / iters) if iters > 0 else float("nan"),
                       "air_ms": float(L["air_ms"][s].mean()), "commit_ms": float(L["commit_ms"][s].mean()),
                       "other_ms": float(other[s].mean())}
    return out


def overlap(run, ref, t_from, t_to):
    """The run's frames that ran while [t_from, t_to] (wall clock: another process on the host, not a simulation process) against
    its other frames, each frame's FRAME_COLS over the reference run's same frame (the same scene's flow at the same time, so
    that the ratio leaves out how the cost changes along the run): per group the frames and the mean of each ratio."""
    d, dr = run_dir(run), run_dir(ref)
    L, Lr = read_csv(d / "ledger.csv"), read_csv(dr / "ledger.csv")
    dt = float(read_json(d / "resolved_config.json")["simulation"]["dt"])
    F, Fr = per_frame(L, dt), per_frame(Lr, dt)
    clock = frame_clock(d / "aero_run.log")
    start = datetime.fromisoformat((read_json(d / "run.json") or {}).get("start") or min(clock.values()).isoformat())
    groups = {"in the window": [], "outside it": []}
    for k in sorted(F):
        if k not in Fr or k not in clock:
            continue
        begin = clock.get(k - 1, start)
        (groups["in the window"] if begin < t_to and clock[k] > t_from else groups["outside it"]).append(k)
    out = {"run": run, "ref": ref, "from": t_from.isoformat(), "to": t_to.isoformat(), "frames": {}}
    for g, ks in groups.items():
        if not ks:
            continue
        out["frames"][g] = {"frames": [ks[0], ks[-1]], "count": len(ks),
                            **{c: statistics.fmean(F[k][c] / Fr[k][c] for k in ks) for c in FRAME_COLS},
                            "abs": {c: statistics.fmean(F[k][c] for k in ks) for c in FRAME_COLS}}
    return out


def overlap_table(o):
    rows = []
    for g, v in o["frames"].items():
        rows.append([g, f"{v['frames'][0]} to {v['frames'][1]} ({v['count']})"]
                    + [f"{v[c]:.3f} ({v['abs'][c]:.3g})" for c in FRAME_COLS])
    return table(["frames", "which", "sweeps", "ms a step", "shell ms a solve", "shell ms a PCG iteration", "Robin ms a solve",
                  "Robin ms a Poisson iteration", "air", "commit", "other"], rows) + "\n"


def cmd_overlap(args):
    day = datetime.fromisoformat((read_json(run_dir(args.run) / "run.json") or {})["start"]).date().isoformat()
    t0 = datetime.fromisoformat(f"{day}T{args.t_from}")
    t1 = datetime.fromisoformat(f"{day}T{args.t_to}")
    o = overlap(args.run, args.ref, t0, t1)
    sys.stdout.write(f"{args.run} against {args.ref}, frame by frame (the run's mean over the reference's; its own mean in "
                     f"brackets), the frames running between {args.t_from} and {args.t_to} and the others:\n\n")
    sys.stdout.write(overlap_table(o))
    if args.json:
        Path(args.json).write_text(json.dumps(o, indent=1) + "\n", encoding="utf-8")
    return 0


# ---------------------------------------------------------------------------------------------- the ledger over all runs

def v4_duration(name):
    """frames x dt of V4's scene app/config/aero/v4_<name>.json (aero_v4 cuts each run there), None without the scene."""
    s = read_json(CONFIG / f"v4_{name}.json")
    return None if s is None else s["simulation"]["frames"] * s["simulation"]["dt"]


def natural_key(s):
    """sigma_10 before sigma_100: the numbers in a name compared as numbers."""
    import re
    return [(0, int(p), "") if p.isdigit() else (1, 0, p) for p in re.split(r"(\d+)", s) if p]


def v4_order():
    """V4's run names (the scene names without v4_) in tool/gen_aero_scenes.py's order, as section 2's tables list them; [] when
    the generator cannot be imported (the runs are then in natural order)."""
    try:
        sys.path.insert(0, str(ROOT / "tool"))
        import gen_aero_scenes
        return [k[len("v4_"):-len(".json")] for k in gen_aero_scenes.v4_files() if not k.startswith("v4_air_")]
    except Exception:   # noqa: BLE001  (an order is a convenience, not a requirement)
        return []


def kept_runs():
    """[(section, label, directory, cut time or None)] of every kept coupled run of sections 2 to 5, in the doc's order:
    V4's runs (output/s3/v4/*, cut at the scene's duration as tool/aero_v4.py does), V5's three cards, V6's four runs (the
    stopped first attempt of V6(a), a_landing_0p6s_stopped_at_0p28s, is not one: the kept run repeats it bit for bit), V7's."""
    out = []
    v4 = OUT / "v4"
    if v4.exists():
        order = v4_order()
        dirs = [d for d in v4.iterdir() if (d / "ledger.csv").exists()]
        for d in sorted(dirs, key=lambda p: (order.index(p.name), []) if p.name in order else (len(order), natural_key(p.name))):
            out.append(("§2 V4", d.name, d, v4_duration(d.name)))
    for name in ("card_1", "card_1p6", "card_2p5"):
        d = OUT / "v5" / name
        if (d / "ledger.csv").exists():
            out.append(("§3 V5", name, d, None))
    for name in ("a_landing", "a_landing_nowarm", "b_folded_jet", "c_stack"):
        d = OUT / "v6" / name
        if (d / "ledger.csv").exists():
            out.append(("§4 V6", name, d, None))
    for name in RUN_ORDER_DOC:
        d = V7_DIR / name
        if (d / "ledger.csv").exists():
            out.append(("§5 V7", name, d, None))
    return out


def ledger_row(L, A=None, S=None, info=None, T_cut=None):
    """One run's row of section 6: steps, T, exit, redo, flagged, capped, the converged steps (not capped, with a bound),
    mom_err max (every step), mom_err / mom_err_bound on the converged steps (max), leak_sum and leak_max (max), the Poisson
    solves' largest relative residual (the divergence they leave) and the steps above the MGPCG's tolerance, the trace counters
    (the air ledger's sums), the steps with a non-finite ledger value or sheet record (sheet.csv's finite flag). With T_cut the
    run is cut at the steps that end by T_cut."""
    import numpy as np
    n = len(L["step"])
    if T_cut is not None:
        n = int(np.sum(L["t"] + L["h"] <= T_cut * (1.0 + 1e-12)))
        L = cut(L, n)
    out = {"steps": n, "T": float(L["t"][-1] + L["h"][-1]) if n else 0.0,
           "exit": None if not info else info.get("exit_code")}
    if n == 0:
        return out
    capped = L["capped"] > 0
    conv = ~capped & (L["mom_err_bound"] > 0)
    out["redo"] = int(L["redo"].sum())
    out["flagged"] = int(L["flagged"].sum())
    out["capped"] = int(capped.sum())
    out["converged"] = int(conv.sum())
    out["mom_err_max"] = float(np.nanmax(L["mom_err"]))
    out["ratio_conv_max"] = float(np.max(L["mom_err"][conv] / L["mom_err_bound"][conv])) if conv.any() else None
    out["leak_sum_max"] = float(np.nanmax(L["leak_sum_m3"]))
    out["leak_max_max"] = float(np.nanmax(L["leak_max_m3"]))
    # the divergence the step's Poisson solves leave (its Robin solves' and the commit's): the largest final relative residual
    # |r| / |b|, b the divergence of the advected field (src/air/air_ledger.h; the MGPCG's tolerance 1e-6); the absolute
    # divergence in the open cells is in no ledger
    res = L["poisson_resid_max"]
    out["poisson_resid_max"] = float(np.nanmax(res))
    out["poisson_resid_over_tol"] = int(np.sum(res > POISSON_TOL))
    finite = np.ones(n, bool)
    for v in L.values():
        finite &= np.isfinite(v)
    if S is not None and "finite" in S:
        f = S["finite"][1:n + 1] > 0   # sheet.csv: step -1 first, then one row a step
        finite[:len(f)] &= f
    out["nonfinite_steps"] = int(np.sum(~finite))
    if A is not None and len(A.get("step", [])):
        A = cut(A, n)
        for c in ("trace_no_predecessor", "trace_shared_face"):   # S2 Task 17's counters: not in an air ledger before it
            if c in A:
                out[c] = int(A[c].sum())
    return out


EXIT_WORDS = {0: "0", 1: "1 (failed)", 3: "3 (CUDA)", 4: "4 (stopped: the blow-up rule)"}
POISSON_TOL = 1e-6       # the air's MGPCG tolerance on |r| / |b| (src/air/air_ledger.h)


def ledger_tables(rows):
    head = ["section", "run", "steps", "T (s)", "exit", "redo", "flagged", "capped", "converged",
            "mom_err max (kg m/s)", "mom_err / bound, converged (max)", "leak_sum max (m³)",
            "Poisson \\|r\\|/\\|b\\| max (steps above 1e-6)", "trace_no_predecessor, trace_shared_face", "non-finite steps"]
    body = []
    for sec, name, r in rows:
        body.append([sec, name, r["steps"], f"{r['T']:.4g}", EXIT_WORDS.get(r["exit"], str(r["exit"])), r.get("redo", "–"),
                     r.get("flagged", "–"), r.get("capped", "–"), r.get("converged", "–"), fmt(r.get("mom_err_max"), ".2e"),
                     fmt(r.get("ratio_conv_max"), ".3g"), fmt(r.get("leak_sum_max"), ".2e"),
                     f"{fmt(r.get('poisson_resid_max'), '.2e')} ({r.get('poisson_resid_over_tol', '–')})",
                     f"{r.get('trace_no_predecessor', '–')}, {r.get('trace_shared_face', '–')}", r.get("nonfinite_steps", "–")])
    return table(head, body) + "\n"


def cmd_ledger(args):
    rows = []
    for sec, name, d, T_cut in kept_runs():
        L = read_csv(d / "ledger.csv")
        A = read_csv(d / "air_ledger.csv") if (d / "air_ledger.csv").exists() else None
        S = read_csv(d / "sheet.csv") if (d / "sheet.csv").exists() else None
        rows.append((sec, name, ledger_row(L, A, S, read_json(d / "run.json"), T_cut)))
    sys.stdout.write(ledger_tables(rows))
    if args.json:
        Path(args.json).write_text(json.dumps([{"section": s, "run": n, **r} for s, n, r in rows], indent=1) + "\n",
                                   encoding="utf-8")
    return 0


# ------------------------------------------------------------------------------------------------------------------- main

def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("names", nargs="*")
    r.add_argument("--force", action="store_true")
    r.add_argument("--poll-s", type=float, default=600.0)
    r.add_argument("--wait-h", type=float, default=12.0)
    r.add_argument("--repeats", type=int, default=2)
    r.add_argument("--frames", type=int, default=FRAMES)
    s = sub.add_parser("probe-snapshot")
    s.add_argument("names", nargs="*")
    s.add_argument("--force", action="store_true")
    s.add_argument("--poll-s", type=float, default=600.0)
    s.add_argument("--wait-h", type=float, default=12.0)
    s.add_argument("--repeats", type=int, default=2)
    s.add_argument("--frames", type=int, default=PROBE_FRAMES)
    q = sub.add_parser("report")
    q.add_argument("--json")
    q.add_argument("--s4-root", help="S4's output/s4 (default: the s4-scene worktree beside this one)")
    g = sub.add_parser("ledger")
    g.add_argument("--json")
    o = sub.add_parser("overlap")
    o.add_argument("run")
    o.add_argument("--ref", required=True)
    o.add_argument("--from", dest="t_from", required=True, help="HH:MM:SS, the run's day")
    o.add_argument("--to", dest="t_to", required=True)
    o.add_argument("--json")
    a = p.parse_args(argv)
    if a.cmd == "run":
        return cmd_run(a)
    if a.cmd == "probe-snapshot":
        return cmd_probe_snapshot(a)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")   # the tables' §, ², ³ and dashes, whatever the console's code page
    if a.cmd == "report":
        return cmd_report(a)
    if a.cmd == "overlap":
        return cmd_overlap(a)
    return cmd_ledger(a)


if __name__ == "__main__":
    sys.exit(main())
