"""S7's measurement driver (doc/aero-s7-performance-spec.md section 4; doc/aero-s7-phase1-plan.md Task 0).

usage: uv run --frozen --project tool/plane python tool/aero_s7.py <command> ...
  canary [--repeats 5] [--write-idle] [--budget 15]
                                             the canary (aero_canary.exe) `repeats` times; --write-idle (each repeat under the
                                             start condition) keeps the medians of the first `repeats` consecutive repeats that
                                             agree within 5 % on every measure, of at most `budget`, as output/s7/canary_idle.json
                                             with the GPU's driver and the measurement CCD (S7 4.1 item 2: on the idle machine, once a
                                             driver); exit 5 if none
  ccd [--repeats 5] [--force]                S7's measurement CCD (4.1 item 4, R30): `repeats` canaries pinned to each L3's logical
                                             processors (a CCD; with one L3, each processor efficiency class: the P-cores and the
                                             E-cores of a hybrid part), alternating, each under the start condition; the steady one with
                                             the lower launch round trip, and every candidate's repeats, into output/s7/affinity.json
  run NAME --scene S [--frames N] [--binary B] [--set K=V ...] [--profile P] [--api-counts] [--untimed [--hold WHO]] [--guard]
      [--repeats 2]
                                             one run under section 4.1 into output/s7/NAME: aero_run's outputs, aero_run.log,
                                             procs.log, gpu.csv, canary_before.json, canary_after.json, run.json, run.txt ("idle",
                                             "shared", "unpinned" or "untimed"); a shared or unpinned run is moved to NAME_shared<k> and repeated; a timed
                                             run starts only after a canary within 5 % of the idle values (exit 6 if none in 10
                                             tries) measured on this driver; run.json and run.txt name the binary's SHA-256
                                             (binary_sha256)
  uncoupled --tag T [--cs-run B] [--ref DIR]  the five S3 baseline scenes with cs_run into output/s7/T/uncoupled/<name> and the
                                             485-file comparison (bgeo bytes; stats.csv's 24 non-timing columns) with DIR
  demos --tag T [--cs-run B] [--ref DIR]      the six shell-only and free-fall demos (section 3.1) likewise
  report RUN [RUN ...] [--baseline RUN] [--baseline-of RUN=BASE ...] [--phase2]
                                             the cost rows of section 4.3 (markdown), against the baseline's minutes (a run named
                                             by --baseline-of against its own BASE); the adaptation passes from air_ledger.csv, the
                                             frames' wall clock from aero_run.log; --phase2: section 3.2's counts row of every run
  items --task N --run RUN --counts RUN [--before RUN]   one row of the measurements' section 2.2 table (and the frames' wall clock)
                                             and section 3.2's counts row (phase 2)
  invariants RUN [--legacy RUN]              section 3.3's invariants of a run (the A15 counters against the legacy-step run, the
                                             floor 1e-4 of the run's mean particle count per simulated second; with check_glide.json's
                                             landing the capped bound over the flight, the landing's capped steps recorded beside)
  sweepcheck RUN [RUN ...]                   the sweep crosscheck of a run made under CS_SWEEP_CROSSCHECK=<t> (phase 2 Task 1, section
                                             3.4's 7.1 row): its sweep_crosscheck.csv in one line; exit 1 when a row is over a tolerance
  factorcheck RUN [RUN ...]                  the factor crosscheck of a run made under CS_FACTOR_CROSSCHECK=1 (phase 2 Task 7, P2-RA14): its
                                             factor_crosscheck.csv in one line, the shares on the factor, absent and stale, each side's
                                             iterations and ms a Newton step, T_run / T_bj and the gate at 0.67; exit 1 on a miss
  matrix --tag T [--json FILE] [--oracle-failed ALPHA,M ...]
                                             S7 phase 2 Task 2 (spec 7.4, P2-RC9): the relax x anderson matrix's runs under
                                             output/s7/T (e4_a<alpha>_m<m>[_rep<k>], v4_<sigma>_a<alpha>_m<m>): the table, the
                                             admissibility and the adopted cell; exit 4 and a "repeat:" line when tied cells need
                                             runs, 2 on a run whose resolved acceleration block is not its name's
  probe-overlap --runs INPLACE STREAM        S7 phase 2 Task 5b (spec 7.5's measured option): per run delta = the probed steps' mean
                                             total_ms minus that of the unprobed steps within +-3 of one, from the 10th step, the air
                                             ledger's probe_ms beside; adopted when delta_stream <= 0.5 delta_inplace and both runs idle
                                             (exit 2: a run missing, different binaries, or probe_stream not false, true)
  mg-table --runs REF [RUN ...] --screen RUN ... --test-log LOG [--out FILE] [--screen-only]
                                             S7 phase 2 Task 4 (spec 7.3 (iii)): per E4 window robin_ms = a S + b I and commit_ms = c +
                                             d C by least squares with R^2 (from the 10th step; the robin_ms fit's uncentred, it has no
                                             intercept, the centred beside; the commit's centred), the table of the multigrid variants with
                                             the screened-out ones' screen (P x us an iteration + S x a), the adoption at >= 2 % below
                                             (1, V, 10)'s robin_ms + commit_ms; --screen-only: the variants within 10 % of the best screened
  rejudge RUN [RUN ...]                      kept timed runs judged again under the final rules of 2026-10-25 20:05 (the bands, the
                                             canaries' medians of three, the whole-run check): run.json's "rejudged", the verdict kept
  split --tag T --h H H H [--k-runs]          V4's order test at forced steps (section 5.8 item 3) and its verdict; the runs under
                                             output/s7/p1/T/v4split (a tag p1/T as T), a later phase's tag p2/T under output/s7/p2/T/v4split
  profile --tag T [--binary B --frames 4 --graph-mode node|graph|both|all|loop | --report PREFIX] [--untraced RUN]
                                             nsys on B2's scene (section 4.4) and the per-range GPU-busy fractions; --report parses
                                             an existing `nsys stats` export instead of running. --graph-mode all adds a
                                             --cuda-graph-trace=graph run (<prefix>_graph) and one of the plain loop CG
                                             (<prefix>_loop): the Poisson iteration's fraction on the right period (poisson_gate: the
                                             loop's direct kernels over the graph-level spans; Tasks 7b, 19); every trace's
                                             synchronising calls classed (api_classes:
                                             not waits, host round trips, blocking 50 us or more); --untraced RUN: the graph-level
                                             trace's cost on the Robin solves' event time against an untraced run of the same steps
  ncu --tag T --binary B --range R --kernel K --skip S [--hold WHO]   Nsight Compute on one launch of kernel K inside NVTX range R
                                             (section 4.4)
  hold WHO [--note TEXT]                      take output/s7/HOLD.<WHO> under the hold convention (below); exit 3 after the wait
  release WHO                                 delete output/s7/HOLD.<WHO> (only that one)

A run whose run.json says idle or untimed is kept unless --force (the waits and the runs are logged in output/s7/waits.log; while
a hold file exists nothing starts). Every canary and timed child (aero_run, nsys, ncu) is pinned to
the measurement CCD right after it starts (SetProcessAffinityMask; its children inherit the mask), the mask in run.json and run.txt
and the idle values' record. The executables are run by their absolute paths (CreateProcess resolves a relative one against this
process's directory); a tool stops only its own child.

The hold convention (the controller's rulings of 2026-10-15): every hold is per owner, output/s7/HOLD.<who> - a task's builds and
GPU tests (HOLD.t3), a measurement (HOLD.ccd), a driver's queue - and the plain output/s7/HOLD is retired (two owners of one name
deleted each other's; it still holds, as any hold file does). A caller checks that no other hold file exists (waiting, bounded),
takes its own by exclusive create (O_CREAT | O_EXCL: `aero_s7.py hold <who>`, take_hold), looks again and gives it back when
another owner took one meanwhile, and deletes only its own (`aero_s7.py release <who>`). The tool's waits (wait_for_gpu, and so
every canary, run and profile) wait while any hold file but the caller's own exists, and count the time held outside their wait
budget (--wait-h).
"""
from __future__ import annotations

import argparse
import csv
import glob
import hashlib
import json
import math
import os
import random
import re
import shutil
import statistics
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tool"))
import aero_v7 as v7  # noqa: E402  (the GPU rule: parse_tasklist, other_processes, gpu_state, is_idle, the canary, the window)

OUT = ROOT / "output" / "s7"
RELEASE = ROOT / "build" / "win-release-double" / "Release"
RELWITHDEBINFO = ROOT / "build" / "win-relwithdebinfo-double" / "RelWithDebInfo"
AERO_RUN = RELEASE / "aero_run.exe"
CS_RUN = RELEASE / "cs_run.exe"
CANARY_PINNED = OUT / "baseline" / "bin" / "aero_canary.exe"   # the canary of the 610.88 baseline's idle values (binaries.txt)
CANARY = CANARY_PINNED if CANARY_PINNED.exists() else RELEASE / "aero_canary.exe"   # pinned: a rebuild changes nothing measured
IDLE = OUT / "canary_idle.json"
WAITS = OUT / "waits.log"
HOLD = OUT / "HOLD"
TMP = OUT / "tmp"                                       # the children's temporary files (child_env)
S3_BASELINE = ROOT / "handoff" / "baseline_scenes"   # the five S3 baseline scenes (MIGRATION.md 4.1; the old machine kept them in
                                                      # .worktrees/s3-shell/output/s3/baseline); cs_run's --output overrides their output_dir
UNCOUPLED = [("card_shuffle_20", S3_BASELINE / "card_shuffle_20.json")] + [
    (n, S3_BASELINE / "supp" / f"{n}.json") for n in ("card_shuffle_probe2", "cube_on_slope", "sphere_in_sphere", "two_cubes_momentum")]
DEMOS = ["teaser_shell_only", "teaser_glide_shell_only", "teaser_glide2_shell_only", "teaser_glide3_shell_only", "plane_freefall",
         "plane_freefall_clip"]
STATS_TIMING = {"time_ms", "ms_elem_cache", "ms_gradient", "ms_assemble", "ms_pcg", "ms_line_search", "ms_ccd", "ms_active_set",
                "ms_contact", "gpu_mem_mb"}            # stats.csv's 34 columns less these 10: the 24 non-timing ones (S4T 2.3)
SPLIT_TIMES = (0.001, 0.0025, 0.005, 0.01)             # s (section 5.8 item 3)
SPLIT_BAND = (0.85, 1.35)
SPLIT_ROOT = "p1"                                      # the order test's runs: output/s7/p1/<tag>/v4split/h<us>_k<k> (a p2/<T>
                                                       # tag's: output/s7/p2/<T>/v4split/..., split_run)
E4 = "app/config/aero/launch_e4.json"                  # section 4's measurement scene (B2, B3)
POLL_S = 600.0                                         # a waiting run looks at the process list again after this
WAIT_H = 12.0                                          # ... for at most this long
BUSY_RECHECK_S = 30.0                                  # a busy GPU without a simulation process: looked at again after this
LOG_EVERY_S = 600.0                                    # an unchanged waiting state is logged at most this often
CANARY_TRIES = 3                                       # a timed run's canary before it: tries before the run is given up (the ruling
                                                       # of 2026-10-25 20:05: three; ten before, a maximum filter on a noisy measure)
CANARY_SAMPLES = 3                                     # ... each try, and the canary after a run, the median of this many canaries
CANARY_SAMPLE_GAP_S = 60.0                             # ... taken this far apart (the same ruling)
CANARY_RETRY_S = 120.0                                 # ... a failed one is tried again after this (and the start condition)
CANARY_BUDGET = 15                                     # canary --write-idle: repeats tried for a window of --repeats that agrees
PROC_POLL_S = 5.0                                      # the process list during a run (procs.log)
GPU_POLL_S = 10.0                                      # nvidia-smi during a run (gpu.csv)
# the runtime API calls of section 4.5, by kind (nsys's cuda_api_sum names; a version suffix "_v<N>" is dropped)
API_KINDS = {
    "launches": ("cudaLaunchKernel", "cudaLaunchCooperativeKernel", "cudaLaunchKernelExC"),
    "graph_launches": ("cudaGraphLaunch",),
    "syncs": ("cudaDeviceSynchronize", "cudaStreamSynchronize", "cudaEventSynchronize", "cudaMemcpy", "cudaMemset"),
    "allocs": ("cudaMalloc", "cudaFree", "cudaMallocHost", "cudaFreeHost", "cudaMallocAsync", "cudaFreeAsync", "cudaHostAlloc"),
}


def find_tool(name, patterns):
    """an NVIDIA tool's executable: on PATH, else the newest match of `patterns` (globs under Program Files); None if absent"""
    p = shutil.which(name)
    if p:
        return p
    for pat in patterns:
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[-1]
    return None


def nsys_exe():
    return find_tool("nsys", ["C:/Program Files/NVIDIA Corporation/Nsight Systems */target-windows-x64/nsys.exe"])


def ncu_exe():
    return find_tool("ncu", ["C:/Program Files/NVIDIA Corporation/Nsight Compute */target/windows-desktop-win7-x64/ncu.exe"])


def gpu_driver():
    """"<name>, driver <version>" of the first GPU from nvidia-smi ("?" when it cannot be read): every run and measurement states its
    driver (the controller's ruling after 596.21 became 610.88 in the middle of S7's baseline)"""
    try:
        text = subprocess.run(["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"], capture_output=True,
                              text=True, timeout=60).stdout.strip().splitlines()
        name, ver = (p.strip() for p in text[0].split(","))
        return f"{name}, driver {ver}"
    except (OSError, subprocess.SubprocessError, IndexError, ValueError):
        return "?"


AFFINITY = OUT / "affinity.json"      # THE measurement CCD of S7 (`aero_s7.py ccd`): every timed child process pinned to it


def l3_groups():
    """[(the L3's size in bytes, its logical-processor mask)] from Windows' GetLogicalProcessorInformationEx (RelationCache): one
    entry per L3, i.e. per CCD on a Ryzen; [] where it cannot be read"""
    import ctypes
    from ctypes import wintypes
    try:
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        n = wintypes.DWORD(0)
        k32.GetLogicalProcessorInformationEx(2, None, ctypes.byref(n))
        buf = (ctypes.c_byte * n.value)()
        if not k32.GetLogicalProcessorInformationEx(2, buf, ctypes.byref(n)):
            return []
    except (AttributeError, OSError):
        return []
    raw, out, off = bytes(buf), [], 0
    while off < n.value:
        size = int.from_bytes(raw[off + 4:off + 8], "little")
        if raw[off + 8] == 3:                                      # CACHE_RELATIONSHIP.Level
            cache = int.from_bytes(raw[off + 12:off + 16], "little")
            mask = int.from_bytes(raw[off + 40:off + 48], "little")    # GroupMask.Mask (group 0)
            out.append((cache, mask))
        off += size
    return out


def core_classes():
    """{efficiency class: the logical-processor mask of its cores} from GetLogicalProcessorInformationEx (RelationProcessorCore):
    on a hybrid Intel part the P-cores (the higher class) and the E-cores; one class on a uniform part; {} where it cannot be read"""
    import ctypes
    from ctypes import wintypes
    try:
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        n = wintypes.DWORD(0)
        k32.GetLogicalProcessorInformationEx(0, None, ctypes.byref(n))
        buf = (ctypes.c_byte * n.value)()
        if not k32.GetLogicalProcessorInformationEx(0, buf, ctypes.byref(n)):
            return {}
    except (AttributeError, OSError):
        return {}
    raw, out, off = bytes(buf), {}, 0
    while off < n.value:
        size = int.from_bytes(raw[off + 4:off + 8], "little")
        eff = raw[off + 9]                                            # PROCESSOR_RELATIONSHIP.EfficiencyClass
        mask = int.from_bytes(raw[off + 32:off + 40], "little")      # GroupMask[0].Mask (Flags, EfficiencyClass, Reserved[20], GroupCount)
        out[eff] = out.get(eff, 0) | mask
        off += size
    return out


def cpus_of(mask):
    """'0-15' for 0xffff"""
    bits = [i for i in range(64) if mask >> i & 1]
    runs, start = [], None
    for i, b in enumerate(bits):
        if start is None:
            start = b
        if i + 1 == len(bits) or bits[i + 1] != b + 1:
            runs.append(f"{start}-{b}" if b > start else f"{start}")
            start = None
    return ",".join(runs)


def affinity():
    """the measurement CCD's record ({"mask": int, "cpus": "0-15", ...}) or None before `aero_s7.py ccd` chose it"""
    a = v7.read_json(AFFINITY)
    return a if a and "mask" in a else None


def _process_affinity(pid, mask=None):
    """process `pid`'s affinity mask, after setting it to `mask` when given (SetProcessAffinityMask; its children inherit it);
    None where it cannot be read or set"""
    if os.name != "nt":
        return None
    import ctypes
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.OpenProcess.restype = ctypes.c_void_p
    h = k32.OpenProcess(0x0200 | 0x0400, False, int(pid))       # PROCESS_SET_INFORMATION | PROCESS_QUERY_INFORMATION
    if not h:
        return None
    try:
        if mask is not None and not k32.SetProcessAffinityMask(ctypes.c_void_p(h), ctypes.c_size_t(mask)):
            return None
        got, system = ctypes.c_size_t(0), ctypes.c_size_t(0)
        if not k32.GetProcessAffinityMask(ctypes.c_void_p(h), ctypes.byref(got), ctypes.byref(system)):
            return None
        return got.value
    finally:
        k32.CloseHandle(ctypes.c_void_p(h))


def set_affinity(pid, mask):
    """pin process `pid` to the logical processors of `mask`; True when the mask read back is `mask`"""
    return bool(mask) and _process_affinity(pid, mask) == mask


def pin(proc, mask=None):
    """pin a just-started child to `mask`, else to the measurement CCD (affinity.json); the mask applied, or None (none chosen,
    or SetProcessAffinityMask failed)"""
    if mask is None:
        a = affinity()
        mask = a["mask"] if a else None
    return mask if mask and set_affinity(proc.pid, mask) else None


def child_env():
    """the environment of every child process: TEMP and TMP under output/s7/tmp, beside the outputs on the data drive (nsys stages
    its report there, nvcc its intermediate files), never on the system drive; and Nsight Compute reading its stock section files
    from its installation (2024.3.1 aborts, 0xC0000409, deploying them into this user's Documents folder, OneDrive\\文档)"""
    TMP.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["TEMP"] = env["TMP"] = str(TMP)
    env["NV_COMPUTE_PROFILER_DISABLE_STOCK_FILE_DEPLOYMENT"] = "1"
    return env


def now():
    return datetime.now().isoformat(timespec="seconds")


def log(text):
    OUT.mkdir(parents=True, exist_ok=True)
    line = f"{now()}  {text}"
    with open(WAITS, "a", encoding="utf-8") as f:
        f.write(line + "\n")
    print(line, flush=True)


def read_csv(path):
    """v7.read_csv; a last line cut short (no newline at the file's end: a run killed inside a flush, or a CSV of a tree before Task 17's
    fix round, whose writers could spill part of a row between two flushes) is dropped with a warning (Task 17's review, I-1)"""
    raw = Path(path).read_bytes()
    if not raw or raw.endswith(b"\n"):
        return v7.read_csv(path)
    keep = raw.rfind(b"\n") + 1
    print(f"aero_s7: {path}: the last row is cut short ({len(raw) - keep} bytes without a newline): dropped", file=sys.stderr)
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        whole = Path(d) / Path(path).name
        whole.write_bytes(raw[:keep])
        try:
            return v7.read_csv(whole)
        except ValueError as e:   # the copy's path is a temp one: name the caller's
            raise ValueError(str(e).replace(str(whole), str(path))) from None


def exe(path):
    """an executable's absolute path (a relative one is taken from the repository root)"""
    p = Path(path)
    return (p if p.is_absolute() else ROOT / p).resolve()


def rel(path):
    return v7.rel(path)


# ------------------------------------------------------------------------------------------------------- the byte checks

def compare_run_dirs(ref, new):
    """the reference directory's .bgeo files byte for byte in `new`, and stats.csv's non-timing cells as text"""
    ref, new = Path(ref), Path(new)
    files = sorted(p.name for p in ref.glob("*.bgeo"))
    same = differ = missing = 0
    for name in files:
        q = new / name
        if not q.exists():
            missing += 1
        elif q.read_bytes() == (ref / name).read_bytes():
            same += 1
        else:
            differ += 1
    cells = 0
    if (ref / "stats.csv").exists():
        with open(ref / "stats.csv", newline="", encoding="utf-8") as f:
            a = list(csv.reader(f))
        b = []
        if (new / "stats.csv").exists():
            with open(new / "stats.csv", newline="", encoding="utf-8") as f:
                b = list(csv.reader(f))
        keep = [i for i, c in enumerate(a[0]) if c.strip() not in STATS_TIMING]
        for k in range(1, max(len(a), len(b))):
            ra = a[k] if k < len(a) else []
            rb = b[k] if k < len(b) else []
            cells += sum(1 for i in keep if (ra[i] if i < len(ra) else None) != (rb[i] if i < len(rb) else None))
    return dict(ref_files=len(files), identical=same, differ=differ, missing=missing, stats_cells_differ=cells)


def run_cs(binary, scene, out_sub):
    out = OUT / out_sub
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(OUT / (out_sub.replace("/", "_") + ".log"), "w", encoding="utf-8") as f:
        return subprocess.run([str(exe(binary)), str(scene), "--output", f"s7/{out_sub}", "--quiet"], stdout=f,
                              stderr=subprocess.STDOUT, cwd=str(ROOT), env=child_env()).returncode


def cmd_byte_checks(args, items, kind):
    total = dict(ref_files=0, identical=0, differ=0, missing=0, stats_cells_differ=0)
    log(f"{kind} --tag {args.tag}: {exe(args.cs_run)} against {args.ref}")
    for name, scene in items:
        t0 = time.time()
        rc = run_cs(args.cs_run, scene, f"{args.tag}/{kind}/{name}")
        r = compare_run_dirs(Path(args.ref) / name, OUT / args.tag / kind / name)
        print(f"{name}: exit {rc}, {time.time() - t0:.0f} s; {r['ref_files']} reference files: identical {r['identical']} differ "
              f"{r['differ']} missing {r['missing']}; stats.csv cells differ {r['stats_cells_differ']}", flush=True)
        for k in total:
            total[k] += r[k]
    print(f"TOTAL {total['ref_files']} reference bgeo files: {total['identical']} identical, {total['differ']} differ, "
          f"{total['missing']} missing; stats.csv: {total['stats_cells_differ']} cells differ")
    return 0 if total["differ"] == total["missing"] == total["stats_cells_differ"] == 0 else 1


def cmd_uncoupled(args):
    args.ref = args.ref or str(OUT / "baseline" / "uncoupled")
    return cmd_byte_checks(args, UNCOUPLED, "uncoupled")


def cmd_demos(args):
    args.ref = args.ref or str(OUT / "baseline" / "demos")
    return cmd_byte_checks(args, [(d, ROOT / "app/config/aero" / f"{d}.json") for d in DEMOS], "demos")


# ------------------------------------------------------------------------------------------------------- the cost row

def cost_row(L, dt, A=None):
    """section 4.3's numbers of a ledger (dict of arrays): steps, steps a frame, ms a step (mean, median, p95) and by phase, the
    counts a step, minutes per simulated second (the steps' summed total_ms over the simulated time); with the air ledger A, its
    adaptation passes a step (Task 8's adapt_passes, the mean over the steps; None without A or without the column)"""
    n = len(L["step"])
    T = float(L["t"][-1] + L["h"][-1] - L["t"][0])
    frames = np.floor((L["t"] + 1e-9 * dt) / dt).astype(int)
    per_frame = np.bincount(frames - frames.min())
    total = np.asarray(L["total_ms"], float)
    phase = {k: float(np.mean(L[k])) for k in ("shell_ms", "air_ms", "robin_ms", "commit_ms")}
    walls = np.asarray(L.get("n_walls", np.ones(n)), float) > 0
    solves = np.where(walls, np.asarray(L["sweeps"], float) + 1.0, 0.0)
    return dict(steps=n, sim_s=T, steps_per_frame=int(np.median(per_frame)), ms_mean=float(total.mean()),
                ms_median=float(np.median(total)), ms_p95=float(np.percentile(total, 95)), **phase,
                driver_ms=float(total.mean()) - sum(phase.values()), K=float(np.mean(L["sweeps"])),
                shell_solves=float(np.mean(L["shell_solves"])), newton=float(np.mean(L["shell_newton"])),
                pcg=float(np.mean(L["shell_pcg_iters"])), poisson_robin=float(np.mean(L["poisson_iters_mean"])),
                robin_solves=float(np.mean(solves)), poisson_commit=float(np.mean(L["commit_iters"])),
                adapt_passes=float(np.mean(np.asarray(A["adapt_passes"], float))) if A is not None and "adapt_passes" in A else None,
                min_per_sim_s=float(total.sum()) / 1000.0 / 60.0 / T)


FRAME_LINE = re.compile(r"\bframe\s+(\d+)\s+t\s+\S+\s+steps\s+(\d+)\s.*\s(\d+(?:\.\d*)?) ms\s*$")


def frame_clock(log_path):
    """the coupled runner's frame lines of aero_run.log ("frame F  t T  steps S ... X ms", coupled_run.cu: the frame's wall clock over
    its steps and their rows, before the frame's flush and export): [(frame, steps, ms)]; a line cut short is skipped; [] without the
    log"""
    p = Path(log_path)
    if not p.exists():
        return []
    out = []
    for ln in p.read_text(encoding="utf-8", errors="replace").splitlines():
        m = FRAME_LINE.search(ln)
        if m:
            out.append((int(m.group(1)), int(m.group(2)), float(m.group(3))))
    return out


def wall_row(L, frames):
    """D6's column (Task 17's concern 1: the sheet record's gain lies outside the ledger's step clock): the frames' wall clock a step
    (their frame lines' sum over their steps) and the time outside the step clock a step (that sum less the same steps' total_ms);
    None without frame lines (or with more frame steps than ledger rows)"""
    steps = sum(n for _, n, _ in frames)
    total = np.asarray(L["total_ms"], float)
    if not frames or steps == 0 or steps > len(total):
        return None
    ms = sum(m for _, _, m in frames)
    return dict(frames=len(frames), steps=steps, frame_ms=ms / steps, outside_ms=(ms - float(total[:steps].sum())) / steps)


def counts_row(L):
    """the API counters a step (section 4.5), over the steps after the 10th; None without the columns (before Task 2)"""
    if "api_launches" not in L or np.all(np.asarray(L["api_launches"]) < 0):
        return None
    k = slice(10, None)
    return {c: float(np.mean(np.asarray(L[c], float)[k])) for c in ("api_launches", "api_graph_launches", "api_syncs", "api_allocs")}


def items_row(task, run, counts, before=None):
    """one row of section 2.2: the task, ms a step and by phase, the counters, the factor against the run before"""
    r = cost_row(read_csv(OUT / run / "ledger.csv"), dt=resolved_dt(OUT / run))
    c = counts_row(read_csv(OUT / counts / "ledger.csv")) if counts else None
    b = cost_row(read_csv(OUT / before / "ledger.csv"), dt=resolved_dt(OUT / before)) if before else None
    info = v7.read_json(OUT / run / "run.json") or {}
    cells = [str(task), info.get("verdict", "?"), f"{r['ms_mean']:.1f}", f"{r['shell_ms']:.1f}", f"{r['air_ms']:.1f}",
             f"{r['robin_ms']:.1f}", f"{r['commit_ms']:.1f}", f"{r['driver_ms']:.1f}"]
    cells += [f"{c['api_syncs']:.0f}", f"{c['api_launches']:.0f}", f"{c['api_graph_launches']:.0f}", f"{c['api_allocs']:.2f}"] if c \
        else ["–"] * 4
    cells.append(f"{b['ms_mean'] / r['ms_mean']:.2f}×" if b else "–")
    return "| " + " | ".join(cells) + " |"


PHASE2_HEAD = ["run", "verdict", "K", "capped steps", "shell solves a step", "Newton a solve", "PCG a Newton step",
               "Poisson a Robin solve", "Poisson a commit", "relax", "anderson a step", "robin_tol_max", "poisson_warm a step",
               "on a factor"]


def items_counts_row(task, run, before=None):
    """S7 phase 2 (the plan's Task 0): one row of section 3.2's counts table for output/s7/<run> (items_counts_cells, joined)"""
    return "| " + " | ".join(items_counts_cells(task, run, before)) + " |"


def items_counts_cells(task, run, before=None):
    """the cells of section 3.2's counts row for output/s7/<run>: the task, the verdict, K (the mean sweeps), the capped steps, the
    shell solves a step, the Newton steps a shell solve and the PCG iterations a Newton step (ratios of the window's sums), the Poisson
    iterations a Robin solve and a commit (cost_row's means), the phase-2 ledger columns of section 9.4 (relax's mean,
    anderson_accepted a step, robin_tol_max's largest, poisson_warm a step, the share of steps with factor_age >= 0), and against
    `before` the factors of K, Newton a solve and Poisson a Robin solve (this run over the one before; "–" without it); a column the
    ledger does not have reads "–". report --phase2 prints all but the last under PHASE2_HEAD (S7 phase 2 Task 13)"""
    L = read_csv(OUT / run / "ledger.csv")
    r = cost_row(L, dt=resolved_dt(OUT / run))
    info = v7.read_json(OUT / run / "run.json") or {}

    def total(c, M=L):
        return float(np.sum(np.asarray(M[c], float)))

    def opt(c, fmt, how=np.mean):
        return fmt.format(float(how(np.asarray(L[c], float)))) if c in L else "–"

    newton = total("shell_newton") / max(total("shell_solves"), 1.0)
    pcg = total("shell_pcg_iters") / max(total("shell_newton"), 1.0)
    cells = [str(task), info.get("verdict", "?"), f"{r['K']:.3f}", str(int(total("capped"))) if "capped" in L else "–",
             f"{r['shell_solves']:.3f}", f"{newton:.2f}", f"{pcg:.1f}", f"{r['poisson_robin']:.2f}", f"{r['poisson_commit']:.2f}",
             opt("relax", "{:.3f}"), opt("anderson_accepted", "{:.2f}"), opt("robin_tol_max", "{:.0e}", np.max),
             opt("poisson_warm", "{:.2f}"),
             f"{float(np.mean(np.asarray(L['factor_age'], float) >= 0)):.2f}" if "factor_age" in L else "–"]
    if before:
        B = read_csv(OUT / before / "ledger.csv")
        b = cost_row(B, dt=resolved_dt(OUT / before))
        b_newton = total("shell_newton", B) / max(total("shell_solves", B), 1.0)
        cells.append(f"{r['K'] / b['K']:.3f}× K, {newton / b_newton:.3f}× Newton, "
                     f"{r['poisson_robin'] / b['poisson_robin']:.3f}× Poisson")
    else:
        cells.append("–")
    return cells


def resolved_dt(run_dir):
    return float(json.loads((Path(run_dir) / "resolved_config.json").read_text(encoding="utf-8"))["simulation"]["dt"])


REPORT_HEAD = ["run", "scene", "binary", "GPU", "steps", "steps a frame", "ms a step mean", "median", "p95", "shell", "air begin",
               "Robin", "air commit", "driver", "frame clock", "outside the step", "K", "shell solves", "Newton", "PCG", "Robin solves", "Poisson a Robin solve",
               "Poisson a commit", "adaptation passes", "min per sim. s", "against the baseline",
               "canary before / after (launch µs, PCG µs/it, air ms)"]


def canary_text(c):
    return "–" if not c else f"{c['launch_us']:.2f}, {c['pcg_us_per_iter']:.2f}, {c['air_ms_per_step']:.2f}"


def report_row(run, base=None):
    """one cost row of section 4.3 (a list of cells) for output/s7/<run>"""
    d = OUT / run
    L = read_csv(d / "ledger.csv")
    A = read_csv(d / "air_ledger.csv") if (d / "air_ledger.csv").exists() else None
    r = cost_row(L, dt=resolved_dt(d), A=A)
    info = v7.read_json(d / "run.json") or {}
    cmd = info.get("command", "").split(" ")
    binary = Path(cmd[0]).name if cmd and cmd[0] else "?"
    before = v7.read_json(d / "canary_before.json")
    after = v7.read_json(d / "canary_after.json")
    vs = f"{base['min_per_sim_s'] / r['min_per_sim_s']:.2f}× faster" if base else "–"
    w = wall_row(L, frame_clock(d / "aero_run.log"))
    r["wall"] = w
    return [run, Path(info.get("scene", "?")).name, binary, info.get("verdict", "?"), str(r["steps"]), str(r["steps_per_frame"]),
            f"{r['ms_mean']:.1f}", f"{r['ms_median']:.1f}", f"{r['ms_p95']:.1f}", f"{r['shell_ms']:.1f}", f"{r['air_ms']:.1f}",
            f"{r['robin_ms']:.1f}", f"{r['commit_ms']:.1f}", f"{r['driver_ms']:.1f}", "–" if w is None else f"{w['frame_ms']:.1f}",
            "–" if w is None else f"{w['outside_ms']:.2f}", f"{r['K']:.3f}", f"{r['shell_solves']:.3f}",
            f"{r['newton']:.2f}", f"{r['pcg']:.0f}", f"{r['robin_solves']:.3f}", f"{r['poisson_robin']:.2f}",
            f"{r['poisson_commit']:.2f}", "–" if r["adapt_passes"] is None else f"{r['adapt_passes']:.2f}", f"{r['min_per_sim_s']:.2f}",
            vs, f"{canary_text(before)} / {canary_text(after)}"], r


def counts_runs_for(run):
    """the names a counting run (aero_run --api-counts, 2 frames, untimed) of `run` has in the plan, in order: <run>_counts (Task 19's
    p1/cost/b2_e4_40f_counts), <run>_2f_counts, the per-item run's p1/t<N>/e4_40f -> p1/t<N>/e4_2f_counts, and the scene's
    <dir>/<first word>_counts (baseline/b2_e4_40f -> baseline/b2_counts, p1/gate/glide3_s7_1 -> p1/gate/glide3_counts)"""
    run = str(run).replace("\\", "/").rstrip("/")
    head, _, base = run.rpartition("/")
    pre = head + "/" if head else ""
    names = [f"{run}_counts", f"{run}_2f_counts"]
    m = re.match(r"(.+)_\d+f$", base)
    if m:
        names.append(f"{pre}{m.group(1)}_2f_counts")
    names.append(f"{pre}{base.split('_')[0]}_counts")
    return list(dict.fromkeys(n for n in names if n != run))


def find_counts_run(run):
    """the first of counts_runs_for(run) that has a ledger, or None"""
    return next((n for n in counts_runs_for(run) if (OUT / n / "ledger.csv").exists()), None)


def cmd_report(args):
    """section 4.3's rows of `runs` against --baseline's minutes; --baseline-of RUN=BASE (repeatable; S7 phase 2 Task 13) gives RUN its
    own base, --baseline staying every other run's; --phase2 adds section 3.2's counts row of every run (without its change column)"""
    def base_of(name):
        d = OUT / name
        return cost_row(read_csv(d / "ledger.csv"), dt=resolved_dt(d))

    own = {}
    for spec in args.baseline_of or []:
        run, eq, b = spec.partition("=")
        if not eq or not run or not b:
            print(f"aero_s7 report: --baseline-of {spec!r}: not RUN=BASE", file=sys.stderr)
            return 2
        own[run] = b
    base = base_of(args.baseline) if args.baseline else None
    rows, counts = [], []
    for run in args.runs:
        if not (OUT / run / "ledger.csv").exists():
            print(f"aero_s7 report: no output/s7/{run}/ledger.csv", file=sys.stderr)
            continue
        cells, r = report_row(run, base_of(own[run]) if run in own else base)
        rows.append(cells)
        if args.phase2:
            counts.append(items_counts_cells(run, run)[:-1])
        sib = find_counts_run(run)
        if sib:
            c = counts_row(read_csv(OUT / sib / "ledger.csv"))
            print(f"{run}: API counts a step from {sib}: " + (", ".join(f"{k} {v:.1f}" for k, v in c.items()) if c else
                                                               "none recorded (no api_* columns)"))
    if own or args.baseline:
        print("against: " + "; ".join(f"{run} {own.get(run, args.baseline) or '–'}" for run in args.runs))
    print(v7.table(REPORT_HEAD, rows))
    if args.phase2:
        print()
        print(v7.table(PHASE2_HEAD, counts))
    return 0


def cmd_items(args):
    print(items_row(args.task, args.run, args.counts, args.before))
    print(items_counts_row(args.task, args.run, args.before))
    for name in (args.run, args.before):   # D6's time lies outside the step clock (Task 17): the frames' wall clock beside the row
        if name:
            w = wall_row(read_csv(OUT / name / "ledger.csv"), frame_clock(OUT / name / "aero_run.log"))
            if w:
                print(f"{name}: the frames' wall clock {w['frame_ms']:.2f} ms a step over {w['steps']} steps, outside the step clock "
                      f"{w['outside_ms']:.3f} ms a step")
    return 0


# ------------------------------------------------------------------------------------------------------- the sweep crosscheck

def sweepcheck_summary(path):
    """S7 phase 2 Task 1 (spec section 3.4's 7.1 row, P2-RA2): a run's sweep_crosscheck.csv (aero_run under CS_SWEEP_CROSSCHECK) read
    into its summary: the later solves compared, those over the state tolerance (d_warm_cold > tol_state) and over the energy
    tolerance (de > tol_energy; a value that is not finite counts as over), the largest d / tol at its step and sweep, the largest
    dE / tol_E, the warm and cold Newton steps a later solve, the largest d_cold_pcg and beside it the largest d_cold_path"""
    X = read_csv(path)
    n = len(X["step"])
    out = dict(solves=n, over_state=0, over_energy=0, worst_ratio=0.0, worst_step=-1, worst_sweep=-1, worst_energy_ratio=0.0,
               newton_warm=float("nan"), newton_cold=float("nan"), d_cold_pcg_max=0.0, d_cold_path_max=0.0)
    if n == 0:
        return out
    d, tol = X["d_warm_cold"], X["tol_state"]
    de, tol_e = X["de"], X["tol_energy"]
    with np.errstate(divide="ignore", invalid="ignore"):
        ratio = np.where(tol > 0, d / tol, np.where(d > 0, np.inf, 0.0))
        eratio = np.where(tol_e > 0, de / tol_e, np.where(de > 0, np.inf, 0.0))
    out["over_state"] = int(np.sum(~(d <= tol)))
    out["over_energy"] = int(np.sum(~(de <= tol_e)))
    ratio = np.where(np.isnan(ratio), np.inf, ratio)
    i = int(np.argmax(ratio))
    out.update(worst_ratio=float(ratio[i]), worst_step=int(X["step"][i]), worst_sweep=int(X["sweep"][i]),
               worst_energy_ratio=float(np.max(np.where(np.isnan(eratio), np.inf, eratio))),
               newton_warm=float(np.mean(X["newton_warm"])), newton_cold=float(np.mean(X["newton_cold"])),
               d_cold_pcg_max=float(np.max(X["d_cold_pcg"])), d_cold_path_max=float(np.max(X["d_cold_path"])))
    return out


def sweepcheck_line(run, s):
    if s["solves"] == 0:
        return f"{run}: 0 later solves compared"
    return (f"{run}: {s['solves']} later solves, {s['over_state']} over the state tolerance, {s['over_energy']} over the energy "
            f"tolerance; the largest d/tol {s['worst_ratio']:.4g} at step {s['worst_step']} sweep {s['worst_sweep']}; the largest dE/tol_E "
            f"{s['worst_energy_ratio']:.4g}; the warm and cold Newton steps a later solve {s['newton_warm']:.3f}, {s['newton_cold']:.3f}; "
            f"the largest d_cold_pcg {s['d_cold_pcg_max']:.3e} m and, beside it, d_cold_path {s['d_cold_path_max']:.3e} m (the path's own "
            f"difference)")


def cmd_sweepcheck(args):
    """one line a run (output/s7/RUN/sweep_crosscheck.csv); exit 1 when a run has a row over either tolerance, 2 when one has no CSV"""
    rc = 0
    for run in args.runs:
        p = OUT / run / "sweep_crosscheck.csv"
        if not p.exists():
            print(f"aero_s7 sweepcheck: no output/s7/{run}/sweep_crosscheck.csv (run under CS_SWEEP_CROSSCHECK=<t>)", file=sys.stderr)
            rc = max(rc, 2)
            continue
        s = sweepcheck_summary(p)
        print(sweepcheck_line(run, s))
        if s["over_state"] > 0 or s["over_energy"] > 0:
            rc = max(rc, 1)
    return rc


# ------------------------------------------------------------------------------------------------------- the factor crosscheck

FACTOR_GATE = 0.67   # spec 7.2's gate (P2-RA14): sum T_run <= 0.67 sum T_block-Jacobi over the window's Newton steps


def factorcheck_summary(path):
    """S7 phase 2 Task 7 (P2-RA14): a run's factor_crosscheck.csv (aero_run under CS_FACTOR_CROSSCHECK=1) read into its summary: the
    Newton steps, the share on the factor, the absent share (on_factor 0), the stale share (stale 1), each side's iterations and ms a
    Newton step and us an iteration, the ratio sum T_run / sum T_bj and the gate's verdict at 0.67 (the absent and stale Newton steps
    included as they ran)"""
    X = read_csv(path)
    n = len(X["step"])
    out = dict(newton=n, on_factor=0.0, absent=0.0, stale=0.0, it_run=float("nan"), it_bj=float("nan"), ms_run=float("nan"),
               ms_bj=float("nan"), us_run=float("nan"), us_bj=float("nan"), ratio=float("nan"), passed=False)
    if n == 0:
        return out
    on = np.asarray(X["on_factor"], dtype=float)
    st = np.asarray(X["stale"], dtype=float)
    ir, ib = np.asarray(X["iters_run"], dtype=float), np.asarray(X["iters_bj"], dtype=float)
    tr, tb = np.asarray(X["ms_run"], dtype=float), np.asarray(X["ms_bj"], dtype=float)
    sr, sb = float(np.sum(tr)), float(np.sum(tb))
    out.update(on_factor=float(np.mean(on > 0)), absent=float(np.mean(on == 0)), stale=float(np.mean(st > 0)),
               it_run=float(np.mean(ir)), it_bj=float(np.mean(ib)), ms_run=sr / n, ms_bj=sb / n,
               us_run=1000.0 * sr / float(np.sum(ir)) if np.sum(ir) > 0 else float("nan"),
               us_bj=1000.0 * sb / float(np.sum(ib)) if np.sum(ib) > 0 else float("nan"),
               ratio=sr / sb if sb > 0 else float("inf"))
    out["passed"] = bool(out["ratio"] <= FACTOR_GATE)
    return out


def factorcheck_line(run, s):
    if s["newton"] == 0:
        return f"{run}: 0 Newton steps crosschecked"
    return (f"{run}: {s['newton']} Newton steps, {100 * s['on_factor']:.1f} % on the factor ({100 * s['absent']:.1f} % absent, "
            f"{100 * s['stale']:.1f} % stale); the run {s['it_run']:.2f} iterations and {s['ms_run']:.4f} ms a Newton step "
            f"({s['us_run']:.2f} us an iteration), block-Jacobi {s['it_bj']:.2f} and {s['ms_bj']:.4f} ms ({s['us_bj']:.2f} us); "
            f"T_run / T_bj = {s['ratio']:.4f}: the gate at {FACTOR_GATE} {'PASSED' if s['passed'] else 'MISSED'}")


def cmd_factorcheck(args):
    """one line a run (output/s7/RUN/factor_crosscheck.csv); exit 0 when every run passes the gate, 1 when one misses it, 2 when one has
    no CSV"""
    rc = 0
    for run in args.runs:
        p = OUT / run / "factor_crosscheck.csv"
        if not p.exists():
            print(f"aero_s7 factorcheck: no output/s7/{run}/factor_crosscheck.csv (run under CS_FACTOR_CROSSCHECK=1)", file=sys.stderr)
            rc = max(rc, 2)
            continue
        s = factorcheck_summary(p)
        print(factorcheck_line(run, s))
        if not s["passed"]:
            rc = max(rc, 1)
    return rc



# ------------------------------------------------------------------------------------------------------- the matrix (phase 2 Task 2)

MATRIX_RE = re.compile(r"^(e4|v4_\d+)_a(\d+\.\d+)_m(\d)(?:_rep(\d+))?$")
S3M_SWEEPS = {10: 1.586, 55: 1.215, 300: 1.043}       # S3M's V4 tol mean sweeps (spec section 3.5's row: preserved within + 0.02)
S3M_SWEEPS_SLACK = 0.02
MATRIX_SIGMAS = (10, 55, 300)
MATRIX_REF = (1.0, 0)


def matrix_row(run_dir):
    """one matrix run (S7 phase 2 Task 2): steps, K (the mean sweeps), capped, the converged steps with mom_err > mom_err_bound, the
    share of steps with sweeps >= 5, and from sweeps.csv (None without it) the per-sweep contraction q_k = max(r_p, r_d)_k /
    max(r_p, r_d)_{k-1} for k >= 2 within a step: its median, its 90th percentile, the share of sweeps with q_k >= 1; relax and anderson
    from resolved_config.json's acceleration block"""
    run_dir = Path(run_dir)
    L = read_csv(run_dir / "ledger.csv")
    sweeps = np.asarray(L["sweeps"], float)
    capped = np.asarray(L["capped"], float) if "capped" in L else np.zeros_like(sweeps)
    conv = capped == 0
    if "mom_err" in L and "mom_err_bound" in L:
        mom = np.asarray(L["mom_err"], float) > np.asarray(L["mom_err_bound"], float)
    else:
        mom = np.zeros(len(sweeps), dtype=bool)
    out = dict(steps=int(len(sweeps)), K=float(np.mean(sweeps)) if len(sweeps) else float("nan"), capped=int(np.sum(capped)),
               mom_viol=int(np.sum(mom & conv)), share5=float(np.mean(sweeps >= 5)) if len(sweeps) else float("nan"),
               q_median=None, q_p90=None, q_share_ge1=None, q_n=0, relax=None, anderson=None)
    p = run_dir / "sweeps.csv"
    if p.exists():
        S = read_csv(p)
        if len(S.get("step", [])):
            step, k = np.asarray(S["step"]), np.asarray(S["k"])
            r = np.maximum(np.asarray(S["r_p"], float), np.asarray(S["r_d"], float))
            same = (step[1:] == step[:-1]) & (k[1:] == k[:-1] + 1) & (k[1:] >= 2) & (r[:-1] > 0)
            q = r[1:][same] / r[:-1][same]
            if len(q):
                out.update(q_median=float(np.median(q)), q_p90=float(np.percentile(q, 90)), q_share_ge1=float(np.mean(q >= 1.0)),
                           q_n=int(len(q)))
    rc = v7.read_json(run_dir / "resolved_config.json") or {}
    acc = rc.get("acceleration", {}) if isinstance(rc, dict) else {}
    if "relax" in acc:
        out["relax"] = float(acc["relax"])
    if "anderson" in acc:
        out["anderson"] = int(acc["anderson"])
    return out


def _rep_index(name):
    r = MATRIX_RE.match(name).group(4)
    return 0 if r is None else int(r)


def matrix_cells_of(root):
    """{(scene, alpha, m): [(name, matrix_row) ...]} of the runs under root whose names match MATRIX_RE, a cell's runs in name order
    (the base run first, then _rep<k>); the mislabelled runs (resolved relax or anderson not the name's); the names left out"""
    cells, bad, left = {}, [], []
    root = Path(root)
    for d in (sorted(root.iterdir()) if root.exists() else []):
        if not d.is_dir() or not (d / "ledger.csv").exists():
            continue
        mt = MATRIX_RE.match(d.name)
        if not mt:
            left.append(d.name)
            continue
        scene, a, m = mt.group(1), float(mt.group(2)), int(mt.group(3))
        row = matrix_row(d)
        if row["relax"] is None or row["anderson"] is None or abs(row["relax"] - a) > 1e-12 or row["anderson"] != m:
            bad.append(f"{d.name} (resolved relax {row['relax']}, anderson {row['anderson']})")
            continue
        cells.setdefault((scene, a, m), []).append((d.name, row))
    for v in cells.values():
        v.sort(key=lambda nr: _rep_index(nr[0]))
    return cells, bad, left


def matrix_decision(cells, delta_floor=0.005, tie_floor=0.015, incumbent=(1.5, 0), oracle_failed=()):
    """cells {(scene, alpha, m): [matrix_row ...]}: P2-RC9's rule. delta_K = |K1 - K2| of the reference cell's two E4 runs (floored);
    admissible = V4 capped <= (1.0, 0)'s at each sigma_s, E4 capped <= (1.0, 0)'s, no momentum violation in any run, and at each V4
    sigma_s the mean sweeps <= (1.0, 0)'s + max(3 delta_K, tie_floor) and <= S3M's + 0.02 (S3M_SWEEPS = {10: 1.586, 55: 1.215, 300:
    1.043}; section 3.5, R12); the least K(c) over the admissible; ties within max(3 delta_K, tie_floor): any tied cell with fewer than
    3 E4 runs -> {"repeat": [names]}; else the incumbent, then the smaller m, then the smaller alpha -> {"adopted": (alpha, m),
    "table": [...], "delta_K": ...}; oracle_failed: the (alpha, m) where test_couple_oracles (c) failed (clause (iv))"""
    rows = cells
    ref_e4 = rows.get(("e4",) + MATRIX_REF, [])
    delta_K = max(abs(ref_e4[0]["K"] - ref_e4[1]["K"]), delta_floor) if len(ref_e4) >= 2 else delta_floor
    tie = max(3.0 * delta_K, tie_floor)
    failed = {(float(x), int(y)) for x, y in oracle_failed}

    def mean(rs, key):
        return float(np.mean([r[key] for r in rs])) if rs else float("nan")

    def q3(rs):
        return [rs[0]["q_median"], rs[0]["q_p90"], rs[0]["q_share_ge1"]] if rs else None

    table = []
    for a, m in sorted({(a, m) for (_, a, m) in rows}):
        e4 = rows.get(("e4", a, m), [])
        why = []
        if not e4:
            why.append("no E4 run")
        ent = dict(alpha=a, m=m, K=mean(e4, "K"), K_runs=[r["K"] for r in e4], e4_capped=mean(e4, "capped"),
                   mom_viol=sum(r["mom_viol"] for k, v in rows.items() if k[1:] == (a, m) for r in v),
                   share5=mean(e4, "share5"), q_e4=q3(e4), v4={})
        ref_cap = mean(rows.get(("e4",) + MATRIX_REF, []), "capped")
        if e4 and ent["e4_capped"] > ref_cap:
            why.append(f"E4 capped {ent['e4_capped']:.4g} > {ref_cap:.4g}")
        for s in MATRIX_SIGMAS:
            v = rows.get((f"v4_{s}", a, m), [])
            vref = rows.get((f"v4_{s}",) + MATRIX_REF, [])
            if not v:
                why.append(f"no V4 run at {s}")
                ent["v4"][s] = None
                continue
            K4, cap4 = mean(v, "K"), mean(v, "capped")
            ent["v4"][s] = dict(K=K4, capped=cap4, q=q3(v))
            if vref:
                Kr, capr = mean(vref, "K"), mean(vref, "capped")
                if cap4 > capr:
                    why.append(f"V4 capped at {s}: {cap4:.4g} > {capr:.4g}")
                if K4 > Kr + tie + 1e-12:
                    why.append(f"V4 sweeps at {s}: {K4:.3f} > (1.0, 0)'s {Kr:.3f} + {tie:.3g}")
            else:
                why.append(f"no (1.0, 0) V4 run at {s}")
            if K4 > S3M_SWEEPS[s] + S3M_SWEEPS_SLACK + 1e-12:
                why.append(f"V4 sweeps at {s}: {K4:.3f} > S3M's {S3M_SWEEPS[s]:.3f} + {S3M_SWEEPS_SLACK:g}")
        if ent["mom_viol"] > 0:
            why.append(f"{ent['mom_viol']} converged steps with mom_err > mom_err_bound")
        if (a, m) in failed:
            why.append("test_couple_oracles (c) failed")
        ent["admissible"] = not why
        ent["why"] = why
        table.append(ent)
    adm = [e for e in table if e["admissible"]]
    if not adm:
        return dict(adopted=None, table=table, delta_K=delta_K, tie=tie)
    k_min = min(e["K"] for e in adm)
    tied = [e for e in adm if e["K"] <= k_min + tie + 1e-12]
    if len(tied) > 1:
        short = [e for e in tied if len(e["K_runs"]) < 3]
        if short:
            return dict(repeat=[f"e4_a{e['alpha']:.1f}_m{e['m']}" for e in short], table=table, delta_K=delta_K, tie=tie,
                        tied=[(e["alpha"], e["m"]) for e in tied])
    inc = [e for e in tied if (e["alpha"], e["m"]) == tuple(incumbent)]
    pick = inc[0] if inc else sorted(tied, key=lambda e: (e["m"], e["alpha"]))[0]
    return dict(adopted=(pick["alpha"], pick["m"]), table=table, delta_K=delta_K, tie=tie,
                tied=[(e["alpha"], e["m"]) for e in tied])


def _q_text(q):
    return "–" if not q or q[0] is None else f"{q[0]:.3f} / {q[1]:.3f} / {q[2]:.3f}"


def matrix_text(dec):
    """the matrix's table (markdown) and its decision in words"""
    head = ["(alpha, m)", "K on E4 (runs)", "E4 capped", "V4 capped 10 / 55 / 300", "V4 mean sweeps 10 / 55 / 300", "mom. viol.",
            "sweeps >= 5 (E4)", "q median / p90 / >= 1 (E4)", "q (V4 300)", "admissible"]
    rows = []
    for e in dec["table"]:
        v4 = [e["v4"].get(s) for s in MATRIX_SIGMAS]
        rows.append([f"({e['alpha']:.1f}, {e['m']})", f"{e['K']:.4f} (" + ", ".join(f"{k:.4f}" for k in e["K_runs"]) + ")",
                     f"{e['e4_capped']:.4g}", " / ".join("–" if v is None else f"{v['capped']:.4g}" for v in v4),
                     " / ".join("–" if v is None else f"{v['K']:.4f}" for v in v4), str(e["mom_viol"]), f"{e['share5']:.4f}",
                     _q_text(e["q_e4"]), _q_text(v4[2]["q"] if v4[2] else None),
                     "yes" if e["admissible"] else "no: " + "; ".join(e["why"])])
    lines = [v7.table(head, rows),
             f"delta_K {dec['delta_K']:.4g} (the reference cell's two E4 runs, floored at 0.005); a tie within {dec['tie']:.4g}; "
             "S3M's V4 mean sweeps + 0.02: " + ", ".join(f"{s}: {S3M_SWEEPS[s] + S3M_SWEEPS_SLACK:.3f}" for s in MATRIX_SIGMAS)]
    if "repeat" in dec:
        lines.append("tied: " + ", ".join(f"({a:.1f}, {m})" for a, m in dec["tied"]))
        lines.append("repeat: " + " ".join(dec["repeat"]))
    elif dec.get("adopted") is None:
        lines.append("no admissible cell")
    else:
        a, m = dec["adopted"]
        if len(dec.get("tied", [])) > 1:
            lines.append("tied (three runs each): " + ", ".join(f"({x:.1f}, {y})" for x, y in dec["tied"]) +
                         ": the incumbent (1.5, 0), then the smaller m, then the smaller alpha")
        lines.append(f"adopted: relax {a:g}, anderson {m}")
    return "\n".join(lines)


def cmd_matrix(args):
    """aero_s7.py matrix --tag T [--json FILE] [--oracle-failed ALPHA,M ...]: every output/s7/T/<cell>[_rep<k>] with a ledger; a run whose
    resolved relax or anderson differs from its name: exit 2 naming it; prints the table (per cell: K on E4 and its runs, capped on E4 and
    at each V4 sigma_s, the mean sweeps at each V4 sigma_s against (1.0, 0)'s and S3M's + 0.02, the momentum violations, the
    sweeps >= 5 share, q's median / p90 / share >= 1 on E4 and on V4 300, admissible or why not) and the decision; exit 4 with the
    "repeat:" line when a tie needs runs, 0 decided (5: no admissible cell)"""
    cells, bad, left = matrix_cells_of(OUT / args.tag)
    if bad:
        for b in bad:
            print(f"aero_s7 matrix: a mislabelled cell: {b}", file=sys.stderr)
        return 2
    if left:
        print("not cells of the matrix (left out of the decision): " + ", ".join(left))
    failed = []
    for x in args.oracle_failed or []:
        a, m = x.split(",")
        failed.append((float(a), int(m)))
    dec = matrix_decision({k: [r for _, r in v] for k, v in cells.items()}, oracle_failed=failed)
    for k, v in sorted(cells.items()):
        if k[0] == "e4":
            print(f"e4 ({k[1]:.1f}, {k[2]}): " + ", ".join(f"{n} K {r['K']:.4f}" for n, r in v))
    print(matrix_text(dec))
    if args.json:
        Path(args.json).write_text(json.dumps(dec, indent=1, default=str), encoding="utf-8")
    if "repeat" in dec:
        return 4
    return 0 if dec.get("adopted") is not None else 5

# ------------------------------------------------------------------------------------------- the probe's second stream (phase 2 Task 5b)

def probe_overlap(run_dir, first_step=9, window=3):
    """S7 phase 2 Task 5b (spec 7.5's measured option): a run's cost of a probed step on the step clock, from output/s7/<run>'s files:
    delta = the mean total_ms of the probed steps (ledger.csv's probe 1) minus the mean total_ms of the unprobed steps within +-window
    steps of one of them, over the steps from the 10th (the step column from 0: step >= first_step); beside it the air ledger's mean
    probe_ms on the same probed steps (air_ledger.csv, its rows in the coupled ledger's order), the run's verdict and its binary's
    SHA-256 (run.json), and its resolved acceleration.probe_stream (resolved_config.json; None when the key is absent: a tree before
    Task 5b)"""
    d = Path(run_dir)
    L = read_csv(d / "ledger.csv")
    step = np.asarray(L["step"], float).astype(int)
    total = np.asarray(L["total_ms"], float)
    probe = np.asarray(L["probe"], float) != 0
    keep = step >= first_step
    probed = keep & probe
    near = np.zeros(len(step), bool)
    for s in step[probed]:
        near |= np.abs(step - s) <= window
    neighbours = keep & ~probe & near
    out = dict(first_step=first_step, window=window, steps=int(np.sum(keep)), probed=int(np.sum(probed)), neighbours=int(np.sum(neighbours)),
               probed_ms=float(np.mean(total[probed])) if probed.any() else float("nan"),
               neighbour_ms=float(np.mean(total[neighbours])) if neighbours.any() else float("nan"), probe_ms=float("nan"))
    out["delta"] = out["probed_ms"] - out["neighbour_ms"]
    if (d / "air_ledger.csv").exists():
        A = read_csv(d / "air_ledger.csv")
        if len(A["probe"]) == len(step) and np.array_equal(np.asarray(A["probe"], float) != 0, probe) and probed.any():
            out["probe_ms"] = float(np.mean(np.asarray(A["probe_ms"], float)[probed]))
    info = v7.read_json(d / "run.json") or {}
    out["verdict"], out["binary_sha256"] = info.get("verdict", "?"), info.get("binary_sha256", "?")
    cfg = v7.read_json(d / "resolved_config.json") or {}
    out["probe_stream"] = (cfg.get("acceleration") or {}).get("probe_stream")
    return out


def probe_overlap_line(run, o):
    return (f"{run}: {o['verdict']}, probe_stream {str(o['probe_stream']).lower()}, binary {str(o['binary_sha256'])[:12]}; delta "
            f"{o['delta']:.3f} ms a probed step ({o['probed']} probed steps at {o['probed_ms']:.3f} ms, {o['neighbours']} unprobed "
            f"neighbours within +-{o['window']} at {o['neighbour_ms']:.3f} ms; the steps from {o['first_step']}, {o['steps']} of them); the "
            f"air ledger's probe_ms {o['probe_ms']:.3f} a probed step")


def probe_overlap_decision(inplace, stream):
    """spec 7.5's rule ("adopted if it removes at least half of the probe's time on a probed step"), the plan's Step 6: adopted when
    delta_stream <= 0.5 delta_inplace and both windows idle; (adopted, the reasons it is not, the ratio)"""
    why = []
    ratio = stream["delta"] / inplace["delta"] if inplace["delta"] > 0 else float("nan")
    if not inplace["delta"] > 0:
        why.append(f"the in-place window's delta {inplace['delta']:.3f} ms is not above 0")
    elif not ratio <= 0.5:
        why.append(f"delta_stream / delta_inplace {ratio:.3f} > 0.5")
    for name, o in (("in place", inplace), ("stream", stream)):
        if o["verdict"] != "idle":
            why.append(f"the {name} window is {o['verdict']}, not idle")
    return not why, why, ratio


def cmd_probe_overlap(args):
    """aero_s7.py probe-overlap --runs INPLACE STREAM: each run's delta (probe_overlap) and the decision; exit 2 when a run lacks its
    ledger, when the two ran different binaries, or when a run's resolved probe_stream is not its role's (false, true)"""
    a, b = args.runs
    for r in (a, b):
        if not (OUT / r / "ledger.csv").exists():
            print(f"aero_s7 probe-overlap: no output/s7/{r}/ledger.csv", file=sys.stderr)
            return 2
    oa, ob = probe_overlap(OUT / a), probe_overlap(OUT / b)
    print(probe_overlap_line(a, oa))
    print(probe_overlap_line(b, ob))
    if oa["binary_sha256"] != ob["binary_sha256"]:
        print(f"aero_s7 probe-overlap: the two runs ran different binaries ({oa['binary_sha256']}, {ob['binary_sha256']}): not a pair",
              file=sys.stderr)
        return 2
    if oa["probe_stream"] is not False or ob["probe_stream"] is not True:
        print(f"aero_s7 probe-overlap: the runs' probe_stream is {oa['probe_stream']}, {ob['probe_stream']} (expected false, true: "
              "INPLACE STREAM)", file=sys.stderr)
        return 2
    adopted, why, ratio = probe_overlap_decision(oa, ob)
    print(f"delta_inplace {oa['delta']:.3f} ms, delta_stream {ob['delta']:.3f} ms a probed step: the ratio {ratio:.3f} (the rule: <= 0.5, "
          f"both windows idle): " + ("ADOPTED" if adopted else "NOT ADOPTED (" + "; ".join(why) + ")"))
    return 0


# ------------------------------------------------------------------------------------ the Robin tolerance's calibration (phase 2 Task 3)

ROBIN_VARIANTS = ("1e-6", "1e-5", "1e-4", "1e-3", "adaptive")   # spec 7.3 (ii): the fixed tolerances, loosest last, and the rule
ROBIN_SCENES = ("e4", "v4_10", "v4_55", "v4_300")                 # E4's first 0.2 s and V4's R0 tol scenes at sigma_s 10, 55, 300
ROBIN_S3M_SWEEPS = {"v4_10": 1.606, "v4_55": 1.235, "v4_300": 1.063}   # section 3.5's tol row: S3M's mean sweeps + 0.02 (spec line 451)
ROBIN_S3M_CAPPED = {"v4_10": 2, "v4_55": 0, "v4_300": 3}               # and S3M's capped steps
ROBIN_ETA = 0.1
ROBIN_JC_LIMIT = 0.01      # P-RB8's J_c deviation limit (both measures)
ROBIN_REPEAT = "1e-6b"     # a scene's second run at 1e-6 (E4's): the per-step J_norm measure's noise floor


def robin_calib_name(variant, scene):
    """the calibration's run name under the tag: cal_e4_<v>, cal_v4_<sigma>_<v> (the plan's Step 9)"""
    return f"cal_{scene}_{variant}"


def read_jc_bin(path):
    """robin_calibration_jc.bin (AeroSimulator::set_robin_calibration, mode 2): {step: (ids, J_c)}, ids an n x 4 int32 array (triangle,
    tile, cell, axis) and J_c n doubles per committed step; a record cut short at the end is dropped"""
    data = Path(path).read_bytes()
    rec = np.dtype([("ids", "<i4", (4,)), ("J", "<f8")])   # packed: 24 bytes a wall
    out, i = {}, 0
    while i + 8 <= len(data):
        step, n = (int(x) for x in np.frombuffer(data, "<i4", 2, i))
        size = n * rec.itemsize
        if n < 0 or i + 8 + size > len(data):
            break
        arr = np.frombuffer(data, rec, n, i + 8)
        out[step] = (arr["ids"].copy(), arr["J"].copy())
        i += 8 + size
    return out


def robin_calib_row(run_dir):
    """one calibration run's numbers (output/s7/<tag>/cal_*): the mean sweeps and the capped steps (ledger.csv), the Poisson iterations a
    step (the air ledger's poisson_iters) and a Robin solve (its (poisson_iters - commit_iters) / (sweeps + 1) on the steps with walls),
    sweep 0's (robin_calibration_steps.csv's sweep0_iters), the inexactness ratio's largest value and its share above eta over the calibrated
    sweeps (robin_calibration.csv), the tol_ok 0 rows and the refusals among them (a sweep that met the stop test eps_a + eps_r dv, read from
    the next sweep's r_p_prev and r_d_prev, the coupling section's eps of resolved_config.json), the resolved robin_tol, robin_warm and
    step_policy, and the step rows and the walls' J_c for the J_c measures"""
    d = Path(run_dir)
    L = read_csv(d / "ledger.csv")
    sweeps = np.asarray(L["sweeps"], float)
    walls = np.asarray(L.get("n_walls", np.ones(len(sweeps))), float) > 0
    out = dict(name=d.name, steps=len(sweeps), sweeps=float(np.mean(sweeps)), capped=int(np.sum(np.asarray(L["capped"], float) != 0)))
    A = read_csv(d / "air_ledger.csv") if (d / "air_ledger.csv").exists() else {}
    if "poisson_iters" in A and len(A["poisson_iters"]) == len(sweeps):
        p = np.asarray(A["poisson_iters"], float)
        c = np.asarray(A["commit_iters"], float)
        out["poisson_step"] = float(np.mean(p))
        out["poisson_robin"] = float(np.mean(((p - c) / (sweeps + 1.0))[walls])) if walls.any() else float("nan")
    else:
        out["poisson_step"] = out["poisson_robin"] = float("nan")
    St = read_csv(d / "robin_calibration_steps.csv") if (d / "robin_calibration_steps.csv").exists() else {}
    out["steps_csv"] = St
    out["sweep0"] = float(np.mean(St["sweep0_iters"])) if St and len(St["step"]) else float("nan")
    cfg = v7.read_json(d / "resolved_config.json") or {}
    acc = cfg.get("acceleration") or {}
    cpl = cfg.get("coupling") or {}
    out["robin_tol"], out["robin_warm"], out["step_policy"] = acc.get("robin_tol"), acc.get("robin_warm"), acc.get("step_policy")
    eps_a, eps_r = float(cpl.get("eps_a", 1e-6)), float(cpl.get("eps_r", 1e-2))
    C = read_csv(d / "robin_calibration.csv") if (d / "robin_calibration.csv").exists() else {}
    if C and len(C["step"]):
        ratio = np.asarray(C["ratio"], float)
        out["ratio_max"] = float(np.max(ratio))
        out["ratio_share"] = float(np.mean(~(ratio <= ROBIN_ETA)))
        out["sweeps_calibrated"] = int(len(ratio))
        step, k, ok = (np.asarray(C[x], float) for x in ("step", "k", "tol_ok"))
        dv, rp, rd = (np.asarray(C[x], float) for x in ("dv", "r_p_prev", "r_d_prev"))
        out["tol_ok0"] = int(np.sum(ok == 0))
        nxt = {(int(s), int(kk)): i for i, (s, kk) in enumerate(zip(step, k))}
        ref = 0
        for i in np.flatnonzero(ok == 0):
            j = nxt.get((int(step[i]), int(k[i]) + 1))
            if j is not None and rp[j] <= eps_a + eps_r * dv[i] and rd[j] <= eps_a + eps_r * dv[i]:
                ref += 1
        out["refusals"] = ref
    else:
        out.update(ratio_max=float("nan"), ratio_share=float("nan"), sweeps_calibrated=0, tol_ok0=0, refusals=0)
    out["jc"] = read_jc_bin(d / "robin_calibration_jc.bin") if (d / "robin_calibration_jc.bin").exists() else {}
    return out


def robin_jc_measures(row, ref):
    """P-RB8 against the reference run (the scene's 1e-6 run, or E4's second 1e-6 run for the noise floor): per wall, over the steps whose
    wall lists (triangle, tile, cell, axis) equal the reference's, the largest max_f |J_c,f - J_c,f^ref| / J_norm^ref (J_norm^ref = sum_f
    |J_c,f^ref|), the steps compared and the steps whose lists differ; the per-step largest |J_norm - J_norm^ref| / J_norm^ref and the net
    impulse's |I - I^ref|_inf / J_norm^ref over the common steps (robin_calibration_steps.csv's J_norm and I_x, I_y, I_z; reported, not a
    criterion)"""
    wall, same, differ = 0.0, 0, 0
    for step, (ids, J) in row["jc"].items():
        if step not in ref["jc"]:
            continue
        rids, rJ = ref["jc"][step]
        if ids.shape != rids.shape or not np.array_equal(ids, rids):
            differ += 1
            continue
        same += 1
        jn = float(np.sum(np.abs(rJ)))
        if jn > 0 and len(J):
            wall = max(wall, float(np.max(np.abs(J - rJ))) / jn)
    norm, impulse = 0.0, 0.0
    a, b = row["steps_csv"], ref["steps_csv"]
    if a and b:
        ib = {int(s): i for i, s in enumerate(b["step"])}
        for i, s in enumerate(a["step"]):
            j = ib.get(int(s))
            if j is None or not b["J_norm"][j] > 0:
                continue
            jn = float(b["J_norm"][j])
            norm = max(norm, abs(float(a["J_norm"][i]) - jn) / jn)
            impulse = max(impulse, max(abs(float(a[c][i]) - float(b[c][j])) for c in ("I_x", "I_y", "I_z")) / jn)
    return dict(wall=wall, steps=same, differ=differ, norm=norm, impulse=impulse)


def robin_calib_decision(rows):
    """the plan's Step 9 rule (spec 7.3 (ii), P-RB8, P-RB9) on rows {(variant, scene): robin_calib_row} with each row's "jc_dev"
    (robin_jc_measures against the scene's 1e-6 run): C = the variants whose mean sweeps are <= the 1e-6 run's + 0.05 and whose capped steps
    are <= the 1e-6 run's on every scene, whose V4 runs meet section 3.5's tol row (mean sweeps <= S3M's + 0.02, capped <= S3M's), whose J_c
    deviation is < 0.01 on every scene (the per-wall measure over the equal-wall-list steps everywhere; the per-step |dJ_norm| / J_norm a
    criterion only where the scene has no repeat run at 1e-6 or its repeat's floor, the same measure of the repeat against the 1e-6 run, is
    below 0.01: otherwise reported with the floor named, not a reason for exclusion; the controller's ruling on Task 3's hand-back: E4's
    floor 0.178) and whose ratio is <= eta on every calibrated sweep of every scene; the pick = the fewest Poisson iterations a step on E4
    among C; if it is "adaptive", the loosest fixed f in C within (1 + max(0.01, 2 delta_P)) of its Poisson iterations (P-RB9: a fixed
    tolerance wins if it does as well; delta_P = |P(1e-6) - P(1e-6b)| / P(1e-6), E4's two 1e-6 runs); without "adaptive" in C the loosest
    fixed f in C; C = {1e-6} keeps 1e-6. Returns dict(C, pick, how, why {variant: [reasons]}, notes {variant: [measures reported, not
    criteria]}, floors {scene: the repeat's per-step floor}, delta_P, P)"""
    why, notes, P = {}, {}, {}
    # each scene's floor: its repeat run's per-step measure against the 1e-6 run (a scene without a measured repeat has none)
    floors = {s: float(rows[(ROBIN_REPEAT, s)]["jc_dev"]["norm"]) for s in ROBIN_SCENES
              if (ROBIN_REPEAT, s) in rows and np.isfinite((rows[(ROBIN_REPEAT, s)].get("jc_dev") or {}).get("norm", float("nan")))}
    for v in ROBIN_VARIANTS:
        w, nt = [], []
        for s in ROBIN_SCENES:
            r, ref = rows.get((v, s)), rows.get(("1e-6", s))
            if r is None or ref is None:
                w.append(f"no {s} run" if r is None else f"no 1e-6 run on {s}")
                continue
            if r["sweeps"] > ref["sweeps"] + 0.05 + 1e-12:
                w.append(f"{s}: mean sweeps {r['sweeps']:.4f} > 1e-6's {ref['sweeps']:.4f} + 0.05")
            if r["capped"] > ref["capped"]:
                w.append(f"{s}: capped {r['capped']} > 1e-6's {ref['capped']}")
            if s in ROBIN_S3M_SWEEPS:
                if r["sweeps"] > ROBIN_S3M_SWEEPS[s] + 1e-12:
                    w.append(f"{s}: mean sweeps {r['sweeps']:.4f} > S3M's + 0.02 = {ROBIN_S3M_SWEEPS[s]:.3f}")
                if r["capped"] > ROBIN_S3M_CAPPED[s]:
                    w.append(f"{s}: capped {r['capped']} > S3M's {ROBIN_S3M_CAPPED[s]}")
            jd = r.get("jc_dev") or {}
            if v != "1e-6":
                if not jd.get("wall", float("inf")) < ROBIN_JC_LIMIT:
                    w.append(f"{s}: J_c deviation {jd.get('wall', float('nan')):.3g} per wall (< {ROBIN_JC_LIMIT:g})")
                norm, fl = jd.get("norm", float("inf")), floors.get(s)
                if fl is not None and not fl < ROBIN_JC_LIMIT:
                    nt.append(f"{s}: J_norm deviation {norm:.3g} per step (the repeat's floor {fl:.3g} >= {ROBIN_JC_LIMIT:g}: not a "
                              f"criterion)")
                elif not norm < ROBIN_JC_LIMIT:
                    w.append(f"{s}: J_norm deviation {norm:.3g} per step (< {ROBIN_JC_LIMIT:g}" +
                             (f"; the repeat's floor {fl:.3g})" if fl is not None else ")"))
            if r.get("sweeps_calibrated", 0) > 0 and not r["ratio_max"] <= ROBIN_ETA:
                w.append(f"{s}: the ratio up to {r['ratio_max']:.3g} > eta = {ROBIN_ETA:g} ({100 * r['ratio_share']:.2f} % of its sweeps)")
        why[v], notes[v] = w, nt
        e4 = rows.get((v, "e4"))
        P[v] = e4["poisson_step"] if e4 else float("nan")
    C = [v for v in ROBIN_VARIANTS if not why[v]]
    a, b = rows.get(("1e-6", "e4")), rows.get(("1e-6b", "e4"))
    delta_P = abs(a["poisson_step"] - b["poisson_step"]) / a["poisson_step"] if a and b else float("nan")
    fixed = [v for v in ROBIN_VARIANTS if v != "adaptive"]
    pick, how = None, ""
    if not C:
        how = "C is empty (not even 1e-6): nothing adopted"
    elif C == ["1e-6"]:
        pick, how = "1e-6", "C = {1e-6}: the tolerance stays 1e-6"
    elif "adaptive" not in C:
        pick = [v for v in fixed if v in C][-1]
        how = f"\"adaptive\" is not in C: the loosest fixed tolerance in C, {pick}"
    else:
        best = min(C, key=lambda v: P[v])
        if best != "adaptive":
            pick, how = best, f"the fewest Poisson iterations a step on E4 in C: {best} ({P[best]:.3f})"
        else:
            slack = max(0.01, 2 * delta_P) if delta_P == delta_P else 0.01
            near = [v for v in fixed if v in C and P[v] <= (1 + slack) * P["adaptive"]]
            if near:
                pick = near[-1]
                how = (f"the rule has the fewest ({P['adaptive']:.3f}); the loosest fixed f in C within (1 + max(0.01, 2 delta_P) = "
                       f"{1 + slack:.4f}) x {P['adaptive']:.3f} = {(1 + slack) * P['adaptive']:.3f}: {pick} ({P[pick]:.3f}), P-RB9")
            else:
                pick = "adaptive"
                how = (f"the rule has the fewest ({P['adaptive']:.3f}) and no fixed f in C within (1 + {slack:.4f}) x {P['adaptive']:.3f} = "
                       f"{(1 + slack) * P['adaptive']:.3f}")
    return dict(C=C, pick=pick, how=how, why=why, notes=notes, floors=floors, delta_P=delta_P, P=P)


def robin_calib_text(rows, dec):
    head = ["variant", "scene", "sweeps (Δ vs 1e-6)", "capped", "Poisson a step", "a Robin solve", "sweep 0's", "J_c dev. (noise)",
            "ratio max (> η)", "refusals (tol_ok 0)", "in C"]
    out = []
    for v in ROBIN_VARIANTS + (ROBIN_REPEAT, "cold"):
        for s in ROBIN_SCENES:
            r = rows.get((v, s))
            if r is None:
                continue
            ref = rows.get(("1e-6", s))
            dS = f" ({r['sweeps'] - ref['sweeps']:+.4f})" if ref else ""
            jd = r.get("jc_dev")
            # the per-wall measure needs the run's walls (mode 2's robin_calibration_jc.bin; a mode-1 run has none)
            jtxt = "–" if v == "1e-6" or not jd else f"{jd['wall']:.3g}" if r.get("jc") else "– (no J_c file)"
            if jtxt != "–":
                jtxt += f" / {jd['norm']:.3g}"
            noise = rows.get((ROBIN_REPEAT, s), {}).get("jc_dev")
            if noise and v != ROBIN_REPEAT and jtxt != "–":
                jtxt += f" ({noise['wall']:.3g} / {noise['norm']:.3g})"
            rt = "–" if not r.get("sweeps_calibrated") else f"{r['ratio_max']:.3g} ({100 * r['ratio_share']:.2f} %)"
            inC = "yes" if v in dec["C"] else ("–" if v not in ROBIN_VARIANTS else "no")
            out.append([v, s, f"{r['sweeps']:.4f}{dS}", str(r["capped"]), f"{r['poisson_step']:.3f}", f"{r['poisson_robin']:.3f}",
                        f"{r['sweep0']:.3f}", jtxt, rt, f"{r['refusals']} ({r['tol_ok0']})", inC])
    lines = [v7.table(head, out),
             "J_c dev.: P-RB8's per-wall max_f |J_c,f - J_c,f^ref| / J_norm^ref over the steps with the 1e-6 run's wall lists / the per-step "
             "|J_norm - J_norm^ref| / J_norm^ref (in brackets the scene's second 1e-6 run against the first, the noise floor: where the "
             f"per-step floor is not below {ROBIN_JC_LIMIT:g}, the per-step measure is reported, not a criterion); the net impulse's "
             "deviation: " + ", ".join(f"{v} {s} {rows[(v, s)]['jc_dev']['impulse']:.3g}" for (v, s) in sorted(rows)
                                        if rows[(v, s)].get("jc_dev")) + " (reported, not a criterion)",
             f"delta_P (E4's two 1e-6 runs, Poisson a step): {dec['delta_P']:.4g}"]
    for s, fl in dec["floors"].items():
        lines.append(f"{s}: the repeat's per-step J_norm floor {fl:.3g} " +
                     (f"< {ROBIN_JC_LIMIT:g}: the per-step measure a criterion" if fl < ROBIN_JC_LIMIT else
                      f">= {ROBIN_JC_LIMIT:g}: the per-step measure reported, not a criterion"))
    for v in ROBIN_VARIANTS:
        lines.append(f"{v}: " + ("in C" if not dec["why"][v] else "not in C: " + "; ".join(dec["why"][v])) +
                     ("; reported: " + "; ".join(dec["notes"][v]) if dec["notes"][v] else ""))
    lines.append("C = {" + ", ".join(dec["C"]) + "}; Poisson iterations a step on E4: " +
                 ", ".join(f"{v} {dec['P'][v]:.3f}" for v in ROBIN_VARIANTS if dec["P"][v] == dec["P"][v]))
    lines.append(f"the decision: {dec['how']} -> robin_tol {dec['pick']}")
    return "\n".join(lines)


def robin_calib_rows(root):
    """{(variant, scene): row} of the calibration's runs under root (with their J_c measures), and the mislabelled runs (their resolved
    robin_tol, robin_warm or step_policy not their name's: a variant "cold" is 1e-6 cold, "1e-6b" a second 1e-6 run; V4 at the legacy step
    policy, E4 at the cfl one)"""
    root = Path(root)
    rows, bad = {}, []
    for v in ROBIN_VARIANTS + ("1e-6b", "cold"):
        for s in ROBIN_SCENES:
            d = root / robin_calib_name(v, s)
            if not (d / "ledger.csv").exists():
                continue
            r = robin_calib_row(d)
            want_tol = "adaptive" if v == "adaptive" else (1e-6 if v in ("1e-6b", "cold") else float(v))
            want_warm = v != "cold"
            want_policy = "cfl" if s == "e4" else "legacy"
            got_tol = r["robin_tol"]
            tol_ok = got_tol == want_tol if isinstance(want_tol, str) else (isinstance(got_tol, (int, float)) and abs(got_tol - want_tol) <= 1e-15)
            if not tol_ok or r["robin_warm"] is not want_warm or r["step_policy"] != want_policy:
                bad.append(f"{d.name} (resolved robin_tol {got_tol}, robin_warm {r['robin_warm']}, step_policy {r['step_policy']})")
                continue
            rows[(v, s)] = r
    for (v, s), r in rows.items():
        ref = rows.get(("1e-6", s)) if v != "1e-6" else None
        if ref is not None:
            r["jc_dev"] = robin_jc_measures(r, ref)
    return rows, bad


def cmd_robin_calib(args):
    """aero_s7.py robin-calib --tag T [--out FILE]: the Robin tolerance's calibration (S7 phase 2 Task 3, spec 7.3 (ii)) from output/s7/T/cal_*:
    the table and the decision with its arithmetic, written to --out (markdown) and printed; exit 2 for a mislabelled run, 3 when a run of
    the decision is missing (named), 0 decided"""
    rows, bad = robin_calib_rows(OUT / args.tag)
    if bad:
        for b in bad:
            print(f"aero_s7 robin-calib: a mislabelled run: {b}", file=sys.stderr)
        return 2
    missing = [robin_calib_name(v, s) for v in ROBIN_VARIANTS for s in ROBIN_SCENES if (v, s) not in rows]
    missing += [robin_calib_name(v, "e4") for v in ("1e-6b",) if (v, "e4") not in rows]
    if missing:
        print("aero_s7 robin-calib: missing runs: " + ", ".join(missing), file=sys.stderr)
        return 3
    dec = robin_calib_decision(rows)
    text = robin_calib_text(rows, dec)
    print(text)
    if args.out:
        Path(args.out).write_text(text + "\n", encoding="utf-8")
    return 0


# --------------------------------------------------------------------------------- the multigrid's cycle variants (phase 2 Task 4)

MG_FIRST_STEP = 10     # the fits and the means over the steps from the 10th (the step column from 0: step >= 10; the plan's Step 6)
MG_SCREEN_BAND = 0.10  # a variant gets its timed window when its screened robin_ms + commit_ms is within 10 % of the best screened (open q. 5)
MG_ADOPT = 0.02        # adopted when its mean robin_ms + commit_ms a step is at least 2 % below (1, V, 10)'s on the same binary (Step 6)
MG_REF = "1V10"        # 83a5db6's cycle: one red-black pair a level, a V-cycle, 10 coarsest sweeps
MG_SCENE = "V6bAirMoving"   # the test's scene whose (e) microseconds an iteration and (a) body counts the table reads


def mg_variant(run_dir):
    """the variant "<nu><V|W><c>" of a run from its resolved_config.json's acceleration block (mg_level_iters, mg_cycle, mg_coarsest_iters);
    a block without them (a tree before Task 4) reads 1V10"""
    acc = (v7.read_json(Path(run_dir) / "resolved_config.json") or {}).get("acceleration") or {}
    return f"{int(acc.get('mg_level_iters', 1))}{acc.get('mg_cycle', 'V')}{int(acc.get('mg_coarsest_iters', 10))}"


def lstsq_fit(X, y):
    """least squares y ~ X beta (the columns of X as given: a column of ones for an intercept): (beta, R^2 centred, R^2 uncentred), the
    centred R^2 = 1 - SS_res / sum (y - y-bar)^2 (the form for a fit with an intercept), the uncentred R^2 = 1 - SS_res / sum y^2 (the form
    for a fit through the origin, the robin_ms fit's: S7 phase 2 Task 6, folded from Task 4's review M3); nan when its denominator is 0"""
    X, y = np.asarray(X, float), np.asarray(y, float)
    beta, *_ = np.linalg.lstsq(X, y, rcond=None)
    res = float(np.sum((y - X @ beta) ** 2))
    tot, raw = float(np.sum((y - y.mean()) ** 2)), float(np.sum(y ** 2))
    return beta, (1.0 - res / tot) if tot > 0 else float("nan"), (1.0 - res / raw) if raw > 0 else float("nan")


def mg_steps(run_dir, first_step=MG_FIRST_STEP):
    """a run's per-step arrays over the steps from first_step (ledger.csv and air_ledger.csv, one row per committed step in the same order):
    S the Robin solves (sweeps + 1 where n_walls > 0, else 0), I their Poisson iterations (the air ledger's poisson_iters - commit_iters), C
    the commit's (commit_iters), robin_ms, commit_ms, total_ms, sweeps"""
    d = Path(run_dir)
    L = read_csv(d / "ledger.csv")
    A = read_csv(d / "air_ledger.csv")
    n = len(L["step"])
    if len(A["poisson_iters"]) != n:
        raise ValueError(f"{d}: the air ledger has {len(A['poisson_iters'])} rows, the ledger {n}")
    keep = np.asarray(L["step"], float) >= first_step
    walls = np.asarray(L.get("n_walls", np.ones(n)), float) > 0
    sweeps = np.asarray(L["sweeps"], float)
    S = np.where(walls, sweeps + 1.0, 0.0)
    C = np.asarray(A["commit_iters"], float)
    I = np.asarray(A["poisson_iters"], float) - C
    return dict(S=S[keep], I=I[keep], C=C[keep], robin_ms=np.asarray(L["robin_ms"], float)[keep],
                commit_ms=np.asarray(L["commit_ms"], float)[keep], total_ms=np.asarray(L["total_ms"], float)[keep], sweeps=sweeps[keep])


def mg_row(run_dir, first_step=MG_FIRST_STEP):
    """a timed window's numbers (the plan's Step 6): robin_ms_n = a S_n + b I_n (no intercept: R^2 uncentred, the centred beside) and
    commit_ms_n = c + d C_n (R^2 centred, the uncentred beside); the Poisson iterations a Robin solve (sum I / sum S) and a commit (C's
    mean); ms a Robin solve a + b I-bar, ms a commit c + d C-bar; the means a step of robin_ms + commit_ms, total_ms and the sweeps; the
    run's variant, verdict and binary"""
    st = mg_steps(run_dir, first_step)
    (a, b), r2_robin, r2u_robin = lstsq_fit(np.column_stack([st["S"], st["I"]]), st["robin_ms"])
    (c, d), r2_commit, r2u_commit = lstsq_fit(np.column_stack([np.ones(len(st["C"])), st["C"]]), st["commit_ms"])
    i_bar = float(np.sum(st["I"]) / np.sum(st["S"])) if np.sum(st["S"]) > 0 else float("nan")
    c_bar = float(np.mean(st["C"]))
    info = v7.read_json(Path(run_dir) / "run.json") or {}
    return dict(variant=mg_variant(run_dir), steps=len(st["S"]), a=float(a), b=float(b), c=float(c), d=float(d), r2_robin=r2_robin,
                r2u_robin=r2u_robin, r2_commit=r2_commit, r2u_commit=r2u_commit, poisson_robin=i_bar, poisson_commit=c_bar,
                robin_solve_ms=float(a + b * i_bar),
                commit_solve_ms=float(c + d * c_bar), rc_ms=float(np.mean(st["robin_ms"] + st["commit_ms"])),
                total_ms=float(np.mean(st["total_ms"])), sweeps=float(np.mean(st["sweeps"])), robin_solves=float(np.mean(st["S"])),
                verdict=info.get("verdict", "?"), binary_sha256=info.get("binary_sha256", "?"))


def mg_screen_row(run_dir, us_per_iter, a_ref, first_step=MG_FIRST_STEP):
    """a screen run's numbers (2 frames, untimed; open question 5 as adopted): the Poisson iterations a step (the Robin solves' and the
    commit's, P), the Robin solves a step (S-bar), the iterations a Robin solve and a commit, the sweeps; the screened robin_ms + commit_ms a
    step = P x us_per_iter / 1000 + S-bar x a_ref (a_ref: (1, V, 10)'s fixed cost a Robin solve, mg_row's a on the reference window)"""
    st = mg_steps(run_dir, first_step)
    P = float(np.mean(st["I"] + st["C"]))
    S = float(np.mean(st["S"]))
    info = v7.read_json(Path(run_dir) / "run.json") or {}
    return dict(variant=mg_variant(run_dir), steps=len(st["S"]), poisson_step=P, robin_solves=S,
                poisson_robin=float(np.sum(st["I"]) / np.sum(st["S"])) if np.sum(st["S"]) > 0 else float("nan"),
                poisson_commit=float(np.mean(st["C"])), sweeps=float(np.mean(st["sweeps"])), us=us_per_iter,
                screened_ms=P * us_per_iter / 1000.0 + S * a_ref, verdict=info.get("verdict", "?"),
                binary_sha256=info.get("binary_sha256", "?"))


MG_TEST_E = re.compile(r"^\(e\) (\S+) variant (\w+): ([0-9.eE+-]+) us an iteration")
MG_TEST_A = re.compile(r"^\(a\) (\S+) M (\d+) variant (\w+): body (\d+) nodes")
MG_TEST_B = re.compile(r"^\(b\) (\S+) variant (\w+): s max ([0-9.eE+-]+).*: (within|MISSED)\s*$")


def mg_test_log(path, scene=MG_SCENE):
    """test_air_multigrid's printed lines: {variant: us an iteration} ((e) on scene), {variant: body nodes} and M ((a) on scene), the W
    variants that missed (b)'s symmetry bound on any scene ({variant: [scene s]}: the plan's bound binds the W variants, Step 6 lists such a
    variant and does not adopt it) and, apart, the V variants whose s is above the same number (noted, not excluded)"""
    us, body, missed, noted, M = {}, {}, {}, {}, None
    for ln in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        m = MG_TEST_E.match(ln)
        if m and m.group(1) == scene:
            us[m.group(2)] = float(m.group(3))
        m = MG_TEST_A.match(ln)
        if m and m.group(1) == scene:
            M, body[m.group(3)] = int(m.group(2)), int(m.group(4))
        m = MG_TEST_B.match(ln)
        if m and m.group(4) == "MISSED":
            (missed if "W" in m.group(2) else noted).setdefault(m.group(2), []).append(f"{m.group(1)} s {float(m.group(3)):.3g}")
    return dict(us=us, body=body, missed=missed, noted=noted, M=M)


def mg_screen_decision(screen, band=MG_SCREEN_BAND):
    """the variants to time: those whose screened robin_ms + commit_ms is within `band` of the best screened (the reference always)"""
    best = min(r["screened_ms"] for r in screen.values())
    return {v: r["screened_ms"] <= (1.0 + band) * best for v, r in screen.items()}, best


def mg_decision(rows, missed, ref=MG_REF, adopt=MG_ADOPT):
    """the adoption (spec 7.3 (iii), the plan's Step 6): among the idle windows of variants that did not miss (b)'s symmetry bound, the least
    mean robin_ms + commit_ms a step; adopted when it is not (1, V, 10) and at least `adopt` below (1, V, 10)'s, and (1, V, 10)'s window is
    idle too; else (1, V, 10) stays. (pick, adopted, the reasons, the best's ratio to the reference)"""
    r0 = rows.get(ref)
    if r0 is None:
        return ref, False, [f"no {ref} window"], float("nan")
    why = []
    ok = {v: r for v, r in rows.items() if r["verdict"] == "idle" and v not in missed}
    for v, r in rows.items():
        if r["verdict"] != "idle":
            why.append(f"{v}'s window is {r['verdict']}, not idle")
        if v in missed:
            why.append(f"{v} missed (b)'s symmetry bound ({'; '.join(missed[v])}): listed, not adopted")
    if ref not in ok:
        return ref, False, why + [f"the reference {ref}'s window is not idle: no decision against it"], float("nan")
    best = min(ok, key=lambda v: ok[v]["rc_ms"])
    ratio = ok[best]["rc_ms"] / r0["rc_ms"]
    if best == ref:
        return ref, False, why + [f"{ref} has the least robin_ms + commit_ms a step"], ratio
    if not ratio <= 1.0 - adopt:
        return ref, False, why + [f"{best}'s {ok[best]['rc_ms']:.3f} ms is {100 * (1 - ratio):.2f} % below {ref}'s {r0['rc_ms']:.3f}, "
                                  f"less than {100 * adopt:g} %"], ratio
    return best, True, why, ratio


def mg_label(v):
    m = re.fullmatch(r"(\d+)([VW])(\d+)", v)
    return f"({m.group(1)}, {m.group(2)}, {m.group(3)})" if m else v


def mg_table_text(rows, screen, tested, a_ref, best_screened):
    """the plan's table (Step 6): the timed windows' rows, then the screened-out variants' rows with their screen's numbers"""
    head = ["(ν, cycle, c)", "body nodes", "Poisson a Robin solve / a commit", "ms an iteration (b / d)", "ms a Robin solve (a + b Ī)",
            "ms a commit (c + d C̄)", "robin_ms + commit_ms a step", "total ms a step", "sweeps", "verdict"]
    order = [v for v in ("1V10", "2V10", "1V20", "1W10", "2W20") if v in rows or v in screen]
    order += sorted(v for v in set(rows) | set(screen) if v not in order)
    out = []
    for v in order:
        body = str(tested["body"].get(v, "–"))
        sc = screen.get(v)
        stxt = f"; screened {sc['screened_ms']:.2f} ms" if sc else ""
        if v in rows:
            r = rows[v]
            out.append([mg_label(v), body, f"{r['poisson_robin']:.2f} / {r['poisson_commit']:.2f}", f"{r['b']:.4f} / {r['d']:.4f}",
                        f"{r['robin_solve_ms']:.3f}", f"{r['commit_solve_ms']:.3f}", f"{r['rc_ms']:.3f}", f"{r['total_ms']:.2f}",
                        f"{r['sweeps']:.4f}", f"{r['verdict']}{stxt}"])
        else:
            pct = 100 * (sc["screened_ms"] / best_screened - 1)
            out.append([mg_label(v), body, f"{sc['poisson_robin']:.2f} / {sc['poisson_commit']:.2f} (screen)",
                        f"{sc['us'] / 1000:.4f} (screen, {MG_SCENE})", f"{a_ref + sc['us'] / 1000 * sc['poisson_robin']:.3f} (screen)", "–",
                        f"{sc['screened_ms']:.3f} (screened)", "–", f"{sc['sweeps']:.4f} (screen)",
                        f"screened out ({pct:+.1f} % against the best screened)"])
    lines = [v7.table(head, out)]
    for v in order:
        if v in rows:
            r = rows[v]
            # the robin_ms fit has no intercept: its R^2 uncentred (1 - SS_res / sum y^2), the centred beside; the commit's has one: its
            # R^2 centred (1 - SS_res / sum (y - y-bar)^2), the uncentred beside (S7 phase 2 Task 6, Task 4's review M3)
            lines.append(f"{v}: robin_ms = {r['a']:.4f} S + {r['b']:.5f} I (R^2 uncentred {r['r2u_robin']:.4f} (centred {r['r2_robin']:.4f})), "
                         f"commit_ms = {r['c']:.4f} + {r['d']:.5f} C (R^2 centred {r['r2_commit']:.4f} (uncentred {r['r2u_commit']:.4f})), "
                         f"over {r['steps']} steps from step {MG_FIRST_STEP}; {r['robin_solves']:.3f} Robin solves a step; binary "
                         f"{str(r['binary_sha256'])[:12]}")
    for v in order:
        if v in screen:
            s = screen[v]
            lines.append(f"{v} screen: {s['poisson_step']:.2f} Poisson iterations a step x {s['us']:.2f} us + {s['robin_solves']:.3f} Robin "
                         f"solves x a {a_ref:.4f} ms = {s['screened_ms']:.3f} ms ({s['verdict']}, {s['steps']} steps from step "
                         f"{MG_FIRST_STEP}; binary {str(s['binary_sha256'])[:12]})")
    if tested.get("M") is not None:
        lines.append(f"body nodes: test_air_multigrid (a) on {MG_SCENE} (M {tested['M']})")
    return "\n".join(lines)


def cmd_mg_table(args):
    """aero_s7.py mg-table --runs REF [RUN ...] --screen RUN ... --test-log LOG [--out FILE] [--screen-only]: S7 phase 2 Task 4 (spec 7.3
    (iii)): the screen (each screen run's screened robin_ms + commit_ms, a from the (1, V, 10) window REF) and, with --screen-only, the
    variants it times ("TIME <v>" lines); else the table of the timed windows and the screened-out rows, and the adoption. Exit 2 for a run
    without its ledgers, two variants of one name, a window or a screen run of another binary than REF's, or no (1, V, 10) window"""
    def load(names, fn):
        out = {}
        for n in names:
            if not (OUT / n / "ledger.csv").exists() or not (OUT / n / "air_ledger.csv").exists():
                raise SystemExit(f"aero_s7 mg-table: no output/s7/{n}/ledger.csv or air_ledger.csv")
            r = fn(OUT / n)
            if r["variant"] in out:
                raise SystemExit(f"aero_s7 mg-table: two runs of variant {r['variant']} ({n})")
            out[r["variant"]] = r
        return out
    try:
        rows = load(args.runs, mg_row)
        tested = mg_test_log(args.test_log)
        if MG_REF not in rows:
            raise SystemExit(f"aero_s7 mg-table: no {MG_REF} window among --runs")
        a_ref = rows[MG_REF]["a"]
        missing_us = [mg_variant(OUT / n) for n in args.screen if mg_variant(OUT / n) not in tested["us"]]
        if missing_us:
            raise SystemExit(f"aero_s7 mg-table: the test log has no (e) line on {MG_SCENE} for {', '.join(missing_us)}")
        screen = load(args.screen, lambda d: mg_screen_row(d, tested["us"][mg_variant(d)], a_ref))
        sha = rows[MG_REF]["binary_sha256"]
        other = [f"{v} ({r['binary_sha256']})" for v, r in list(rows.items()) + list(screen.items()) if r["binary_sha256"] != sha]
        if other:
            raise SystemExit(f"aero_s7 mg-table: runs of another binary than {MG_REF}'s ({sha}): {', '.join(other)}")
    except SystemExit as e:
        print(e, file=sys.stderr)
        return 2
    timed, best_screened = mg_screen_decision(screen) if screen else ({}, float("nan"))
    if args.screen_only:
        for v in sorted(screen, key=lambda v: screen[v]["screened_ms"]):
            s = screen[v]
            print(f"screen {v}: {s['screened_ms']:.3f} ms ({100 * (s['screened_ms'] / best_screened - 1):+.1f} % against the best "
                  f"{best_screened:.3f}): " + ("within 10 %" if timed[v] else "screened out"))
        for v in sorted(v for v in screen if timed[v] and v != MG_REF):
            print(f"TIME {v}")
        return 0
    pick, adopted, why, ratio = mg_decision(rows, tested["missed"])
    text = mg_table_text(rows, screen, tested, a_ref, best_screened)
    ref = rows[MG_REF]
    tail = [f"the adoption (the least mean robin_ms + commit_ms a step, at least {100 * MG_ADOPT:g} % below {MG_REF}'s "
            f"{ref['rc_ms']:.3f} ms, idle): " + (f"{pick} ADOPTED ({ref['rc_ms']:.3f} -> {rows[pick]['rc_ms']:.3f} ms, {100 * (1 - ratio):.2f} % "
                                                 "below)" if adopted else f"{MG_REF} STAYS")]
    tail += [f"  - {w}" for w in why]
    tail.append("(b)'s symmetry bound max(10 s_V, 1e-5): missed by the W variants " +
                ("; ".join(f"{v} ({', '.join(s)})" for v, s in sorted(tested["missed"].items())) or "none") +
                "; above it among the V variants (noted, the bound binds the W variants) " +
                ("; ".join(f"{v} ({', '.join(s)})" for v, s in sorted(tested["noted"].items())) or "none"))
    text += "\n" + "\n".join(tail)
    print(text)
    if args.out:
        Path(args.out).write_text(text + "\n", encoding="utf-8")
    return 0


# ------------------------------------------------------------------------------------------------------- the invariants

def check_invariants(run_dir, legacy=None, capped_max=0.001):
    """section 3.3, from the run's files; a rule whose columns the run does not have reads "not recorded" (ok None), a row recorded
    and not bounded (the landing's capped steps) ok None, an A15 counter above 1.2x ok "finding" (section 3.3 as amended: not a FAIL by
    itself). A reader that folds the rows' ok with all() must treat "finding" (and None) as not False, as cmd_invariants does.
    capped_max: the capped steps' largest share (0.1 % on the glide, 0.5 % on teaser.json), over the flight when the run's
    check_glide.json ends on a landing ("NO" when no ledger step lies over that flight: the bound unread)"""
    run_dir = Path(run_dir)
    L = read_csv(run_dir / "ledger.csv")
    S = read_csv(run_dir / "stats.csv") if (run_dir / "stats.csv").exists() else {}
    log_text = (run_dir / "aero_run.log").read_text(encoding="utf-8", errors="replace") if (run_dir / "aero_run.log").exists() else ""
    out = []

    def rule(name, ok, detail):
        out.append(dict(name=name, ok=ok, detail=detail))

    def first(mask):
        idx = np.flatnonzero(mask)
        return f"step {int(L['step'][idx[0]])} (and {len(idx) - 1} more)" if len(idx) else ""

    pen = "pairs violate the minimum separation" in log_text
    mp = np.asarray(S.get("max_penetration", np.array([-1e30])), float)
    rule("no penetration", not pen and bool(np.all(mp <= 0)), "a penetration line in the log" if pen else first(mp > 0))
    rule("no pocket", bool(np.all(L["n_pockets"] == 0)), first(L["n_pockets"] != 0))
    leak = (L["leak_sum_m3"] != 0) | (L["leak_max_m3"] != 0)
    rule("no leak", not leak.any(), first(leak))
    bad = (L["capped"] == 0) & (L["mom_err"] > L["mom_err_bound"])
    rule("momentum", not bad.any(), first(bad))
    capped = np.asarray(L["capped"], float) != 0
    cg = v7.read_json(run_dir / "check_glide.json") if (run_dir / "check_glide.json").exists() else None
    if cg and cg.get("end_reason") == "landing":
        # section 3.3 as amended on 2026-10-26 (the ruling of 2026-10-23 05:40; S7 phase 2 Task 12's M1): the bound reads over the
        # flight, release to touchdown (check_glide.json's t_from and end_t_run; E4's flight from its launch, t_from 0), and the capped
        # steps from the touchdown on are recorded beside it, not bounded; the steps before the release (the hand's hold) are named apart
        t = np.asarray(L["t"], float)
        t_from = float(cg.get("t_from", 0.0))
        touch = float(cg.get("end_t_run", t_from + float(cg.get("end_t", 0.0))))
        pre, fl, after = t < t_from - 1e-12, (t >= t_from - 1e-12) & (t < touch), t >= touch

        def part(mask):
            return int(np.sum(capped & mask)), int(np.sum(mask))

        (kf, mf), (ka, ma), (kb, mb) = part(fl), part(after), part(pre)
        whole = f"the whole run {int(capped.sum())} of {len(capped)} ({100 * float(np.mean(capped)):.3f} %)"
        if mf == 0:
            # Task 13's review M4: a landing with no ledger step over [t_from, end_t_run) (the touchdown at or before the release, or a
            # ledger that begins after it) leaves the flight's bound unread; the gate does not pass what it cannot read
            rule("capped steps", False, f"no step over the flight [{t_from:.3f}, {touch:.3f}) s: check_glide.json and the ledger "
                 f"disagree, the bound unread; {whole}")
        else:
            share = kf / mf
            detail = (f"{kf} of {mf} steps over the flight [{t_from:.3f}, {touch:.3f}) s ({100 * share:.3f} %, at most "
                      f"{100 * capped_max:g} %); {whole}")
            rule("capped steps", share <= capped_max, detail + (f"; before the release {kb} of {mb}" if mb else "") + "; "
                 + first(capped & fl))
        rule("capped steps after the touchdown", None,
             f"{ka} of {ma} steps from {touch:.3f} s ({100 * ka / ma if ma else 0.0:.3f} %): recorded, not bounded (section 3.3 as "
             "amended); " + first(capped & after))
    else:
        cap = float(np.mean(capped))
        rule("capped steps", cap <= capped_max, f"{100 * cap:.3f} % of {len(L['step'])} steps (at most {100 * capped_max:g} %); "
             + first(capped))
    others = {}
    for name in ("air_ledger.csv", "sheet.csv"):      # section 3.3's "finite" names all four files
        if (run_dir / name).exists():
            others[name] = read_csv(run_dir / name)
    finite = all(np.all(np.isfinite(v)) for v in L.values()) and all(np.all(np.isfinite(v)) for k, v in S.items()
                                                                      if k != "max_penetration") \
        and all(np.all(np.isfinite(v)) for T in others.values() for v in T.values())
    rule("finite", finite, ("ledger.csv, stats.csv, " + ", ".join(others)) if finite else "a value that is not finite")
    rule("no guard stop", not (run_dir / "guard_stop.txt").exists(), (run_dir / "guard_stop.txt").read_text(encoding="utf-8")
         if (run_dir / "guard_stop.txt").exists() else "")
    rf = (L["redo"] != 0) | (L["flagged"] != 0) | (L["wall_move_cells"] > 0.5)
    rule("no redo, no flag", not rf.any(), first(rf) + f" (wall_move_cells at most {float(np.max(L['wall_move_cells'])):.4f})")
    # S7 phase 2 Task 3 (section 3.3: "the commit's residual <= 1e-6; each Robin solve's <= its own tolerance (robin_tol_max)"; Annex C's
    # Review Focus 8): every step's largest residual within the larger of its largest Robin tolerance and the commit's 1e-6 (a ledger
    # without robin_tol_max reads 1e-6: phase 1's runs), and no per-solve warning in the log (each solve against its own tolerance: the only
    # check that sees a regular sweep's solve above its 1e-5 when sweep 0's 1e-4 is the step's largest)
    conv = "MGPCG did not converge" not in log_text
    tol = np.maximum(np.asarray(L["robin_tol_max"], float), 1e-6) if "robin_tol_max" in L else np.full(len(L["step"]), 1e-6)
    over = ~(np.asarray(L["poisson_resid_max"], float) <= tol * (1 + 1e-9))
    rule("every Poisson solve converged", conv and not over.any(),
         (f"poisson_resid_max at most {float(np.max(L['poisson_resid_max'])):.3g} against the step's largest tolerance; " + first(over))
         if conv else "MGPCG did not converge in the log (a solve above its own tolerance)")
    if "cfl" in L:
        rule("the step's CFL number", bool(np.all(L["cfl"] <= 1.0)), f"largest {float(np.max(L['cfl'])):.3f}; " + first(L["cfl"] > 1))
    else:
        rule("the step's CFL number", None, "not recorded (no cfl column)")
    # section 3.3 "the step": under the cfl and h0 policies (step_policy 1, 2) h is the run's fixed step at every step but in a frame that
    # holds a redo (the redo's h / 2 and the frame's landing steps after it); the legacy policy (0) varies h by design
    if "step_policy" in L and np.any(L["step_policy"] != 0):
        dt = resolved_dt(run_dir)
        frame = np.floor((L["t"] + 1e-9 * dt) / dt).astype(int)
        h_run = float(np.median(L["h"]))
        off = (np.abs(L["h"] - h_run) > 1e-9 * h_run) & ~np.isin(frame, frame[L["redo"] > 0])
        rule("the step", not off.any(), f"h {h_run:.6g} s at every step but in the frames with a redo; " + first(off))
    else:
        rule("the step", None, "not recorded, or the legacy policy")
    hc = np.asarray(S.get("hit_cap", np.zeros(1)), float)
    unf = np.asarray(L.get("pcg_unfused_solves", np.zeros(1)), float)
    rule("the shell's solves", "PCG hit the cap" not in log_text and bool(np.all(hc == 0)) and bool(np.all(unf == 0)),
         first(unf > 0) if "pcg_unfused_solves" in L else "pcg_unfused_solves not recorded")
    if legacy is not None and (Path(legacy) / "air_ledger.csv").exists() and (run_dir / "air_ledger.csv").exists():
        A, B = read_csv(run_dir / "air_ledger.csv"), read_csv(Path(legacy) / "air_ledger.csv")
        # section 3.3's A15 row as amended on 2026-10-24 (S7 phase 2 Task 12's M2): a particle counter's level below 1e-4 of the run's
        # mean particle count per simulated second counts as that floor (not 1e-4 of the summed particle-steps, which decided nothing);
        # the NFM counters per sample taken, the floor 1e-4; a counter above 1.2x is "a finding" with both runs' absolute numbers over
        # the whole run, ruled by the controller, not a FAIL by itself (ok "finding": the exit code does not count it)
        floor = 1e-4 * float(np.mean(np.asarray(A["n_particles"], float))) if "n_particles" in A else 0.0
        for c in ("particles_erased_level", "particles_erased_outside", "particles_removed_at_walls"):
            if c in A and c in B:
                sa, sb = float(np.sum(A[c])), float(np.sum(B[c]))
                a, rb = sa / float(L["t"][-1] + L["h"][-1]), sb / float(B["t"][-1] + B["h"][-1])
                b = max(rb, floor)
                rule(f"A15 {c}", True if a <= 1.2 * b else "finding",
                     f"{a:.4g} against the legacy run's {rb:.4g} per simulated second ({sa:.0f} against {sb:.0f} over the runs; the floor "
                     f"{floor:.4g} per simulated second, 1e-4 of the run's mean particle count): {a / b if b > 0 else 0.0:.3g}x")
        for c in ("nfm_samples_unresolved", "nfm_samples_coarser"):
            if c in A and c in B and "nfm_samples" in A and "nfm_samples" in B:
                a = float(np.sum(A[c])) / max(float(np.sum(A["nfm_samples"])), 1.0)
                rb = float(np.sum(B[c])) / max(float(np.sum(B["nfm_samples"])), 1.0)
                b = max(rb, 1e-4)
                rule(f"A15 {c}", True if a <= 1.2 * b else "finding",
                     f"{a:.4g} against the legacy run's {rb:.4g} per sample ({float(np.sum(A[c])):.0f} against {float(np.sum(B[c])):.0f}; "
                     f"the floor 1e-4): {a / b:.3g}x")
    return out


def cmd_invariants(args):
    d = OUT / args.run
    capped_max = args.capped_max
    if capped_max is None:
        info = v7.read_json(d / "run.json") or {}
        capped_max = 0.005 if Path(str(info.get("scene", ""))).name == "teaser.json" else 0.001
    rows = check_invariants(d, OUT / args.legacy if args.legacy else None, capped_max)
    word = {True: "yes", False: "NO", None: "–", "finding": "a finding (A15 above 1.2x: the controller's to rule, not a FAIL by itself)"}
    print(v7.table(["invariant", "holds", "detail"], [[r["name"], word[r["ok"]], r["detail"]] for r in rows]))
    return 1 if any(r["ok"] is False for r in rows) else 0


# ------------------------------------------------------------------------------------------------------- the V4 order test

def split_orders(e, hs, times=SPLIT_TIMES, band=SPLIT_BAND):
    """e[h]["dx"|"dv"][t]: |x_c(k1) - x_c(k8)| and |v_c(k1) - v_c(k8)| at time t for each forced step h (descending). The neighbour
    orders log2(e(h) / e(h/2)) per quantity and time, and the verdict: every order within band."""
    out = {"dx": {}, "dv": {}}
    ok = True
    for q in ("dx", "dv"):
        for t in times:
            orders = [math.log2(e[a][q][t] / e[b][q][t]) if e[a][q][t] > 0 and e[b][q][t] > 0 else float("nan")
                      for a, b in zip(hs[:-1], hs[1:])]
            out[q][t] = orders
            ok = ok and all(band[0] <= o <= band[1] for o in orders)
    out["pass"] = ok
    return out


def split_phase_root(tag):
    """True when the tag names a later phase's root itself (p2/<T>, p3/<T>, ...: any p<digits>/ but phase 1's): its runs live below
    output/s7/<tag> (S7 phase 2 Task 12, P2-RC17: the gate's order test under output/s7/p2/gate/v4split)"""
    head, sep, _ = str(tag).replace("\\", "/").strip("/").partition("/")
    return bool(sep) and re.fullmatch(r"p\d+", head) is not None and head != SPLIT_ROOT


def split_tag(tag):
    """the tag as split names its runs: without a leading "p1/" (phase 1's runs live below output/s7/p1/<tag>, so a tag given as p1/<T>
    means <T>, never output/s7/p1/p1/<T>); a later phase's tag (p2/<T>, split_phase_root) as it is"""
    tag = str(tag).replace("\\", "/").strip("/")
    return tag[len(SPLIT_ROOT) + 1:] if tag.startswith(SPLIT_ROOT + "/") else tag


def split_run(tag, h, k):
    """the order test's k<k> run at the forced step h, as a run name below output/s7: the one convention of its writer (cmd_split's
    run_one) and its readers (split_errors, missing_split_runs); output/s7/p1/<tag>/v4split/... for phase 1's tags, output/s7/<tag>/
    v4split/... for a later phase's (p2/gate -> p2/gate/v4split/...)"""
    tag = split_tag(tag)
    root = tag if split_phase_root(tag) else f"{SPLIT_ROOT}/{tag}"
    return f"{root}/v4split/h{h * 1e6:g}_k{k}"


def missing_split_runs(tag, hs):
    """[(run, why)] of the order test's runs that are not there (no sheet.csv) or that failed (run.json's exit not 0)"""
    out = []
    for h in hs:
        for k in (1, 8):
            r = split_run(tag, h, k)
            if not (OUT / r / "sheet.csv").exists():
                out.append((r, "no sheet.csv"))
                continue
            info = v7.read_json(OUT / r / "run.json")
            if info is not None and info.get("exit") not in (0, None):
                out.append((r, f"exit {info.get('exit')}"))
    return out


def sheet_row_at(S, t, h):
    """the index of sheet.csv's row at time t (its first row is the state at t = 0, then one row a step): the row whose t is nearest,
    which must lie within h / 100 of t"""
    i = int(np.argmin(np.abs(np.asarray(S["t"], float) - t)))
    if abs(float(S["t"][i]) - t) > 0.01 * h:
        raise ValueError(f"no sheet.csv row at t = {t:g} s (the nearest at {float(S['t'][i]):g} s)")
    return i


def split_times(tag, hs):
    """{t: the time it is read at}: each of SPLIT_TIMES at the nearest multiple of the coarsest run's step (its k1 sheet.csv's h, as
    the h0 policy took it: dt / ceil(dt / h)), where every run of the ladder has a row. On the C = 1.0 ladder (2.5e-4 s) each time is
    one already; the fallback ladders of section 5.8 item 4 (dt / 26 at C = 0.75, dt / 39 at C = 0.5, and their halvings) put 1 ms
    between steps (S7 phase-1 Task 3)"""
    S = read_csv(OUT / split_run(tag, max(hs), 1) / "sheet.csv")
    h = float(np.median(np.asarray(S["h"], float)[1:]))
    return {t: round(t / h) * h for t in SPLIT_TIMES}


def split_errors(tag, hs):
    """e of split_orders from the k1/k8 runs' sheet.csv below output/s7 per split_run (output/s7/p1/<tag>/v4split/h<us>_k<k>, or
    output/s7/<tag>/v4split/h<us>_k<k> for a later phase's tag), each time read where split_times puts it"""
    e = {}
    at = split_times(tag, hs)
    for h in hs:
        a = read_csv(OUT / split_run(tag, h, 1) / "sheet.csv")
        b = read_csv(OUT / split_run(tag, h, 8) / "sheet.csv")
        e[h] = {"dx": {}, "dv": {}}
        for t in SPLIT_TIMES:
            ia, ib = sheet_row_at(a, at[t], h), sheet_row_at(b, at[t], h)
            xa = np.array([a[c][ia] for c in ("x_c", "y_c", "z_c")]); xb = np.array([b[c][ib] for c in ("x_c", "y_c", "z_c")])
            va = np.array([a[c][ia] for c in ("vx_c", "vy_c", "vz_c")]); vb = np.array([b[c][ib] for c in ("vx_c", "vy_c", "vz_c")])
            e[h]["dx"][t] = float(np.linalg.norm(xa - xb))
            e[h]["dv"][t] = float(np.linalg.norm(va - vb))
    return e


def cmd_split(args):
    """without --k-runs: make the six k1/k8 runs (3 frames each, the h0 policy at each h; an untimed run already made is kept unless
    --force) and compute the orders; with --k-runs: compute the orders of the runs already made, an absent or failed run reported by
    name (exit 2)"""
    hs = sorted((float(h) for h in args.h), reverse=True)
    tag = split_tag(args.tag)
    if not args.k_runs:
        for h in hs:
            for k in (1, 8):
                scene = ROOT / "app/config/aero" / f"v4_split_sigma_30_h100_k{k}.json"
                rc = run_one(split_run(tag, h, k), scene, 3, args.binary or AERO_RUN,
                             ["--set", "acceleration.step_policy=h0", "--set", f"coupling.h0={h:g}"], untimed=True, force=args.force)
                if rc != 0:
                    print(f"aero_s7 split: output/s7/{split_run(tag, h, k)}: exit {rc}", file=sys.stderr)
                    return rc
    missing = missing_split_runs(tag, hs)
    if missing:
        print("aero_s7 split: the order test's runs are not all there: " + "; ".join(f"output/s7/{r}: {w}" for r, w in missing)
              + (" (`split` without --k-runs makes them)" if args.k_runs else ""), file=sys.stderr)
        return 2
    e = split_errors(tag, hs)
    at = split_times(tag, hs)
    out = split_orders(e, hs)
    for q in ("dx", "dv"):
        for t in SPLIT_TIMES:
            where = f" (read at {1e3 * at[t]:.6g} ms)" if abs(at[t] - t) > 1e-9 * t else ""
            print(f"{q} at {1e3 * t:g} ms{where}: |k1 - k8| " + ", ".join(f"{e[h][q][t]:.4g}" for h in hs) + "; neighbour orders "
                  + ", ".join(f"{o:.3f}" for o in out[q][t]))
    print(f"V4's order test at forced steps {', '.join(f'{h:g}' for h in hs)} s: {'PASS' if out['pass'] else 'FAIL'} "
          f"(every order within [{SPLIT_BAND[0]}, {SPLIT_BAND[1]}]; the magnitudes reported, not gated)")
    return 0 if out["pass"] else 1


# ------------------------------------------------------------------------------------------------------- nsys

def range_fractions(nvtx_csv, kern_csv):
    """{range: {wall_ms, instances, kernel_ms, gpu_busy, kernels: {name: ms}}} from nsys stats' nvtx_sum and nvtx_kern_sum CSVs (the
    range names as nsys prints them, a leading ':' or 'S7:' domain prefix removed; another domain's, e.g. CUB's "CCCL:", kept)"""
    def name(s):
        d, sep, r = s.partition(":")
        return r if sep and d in ("", "S7") else s
    out = {}
    with open(nvtx_csv, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            out[name(r["Range"])] = dict(wall_ms=float(r["Total Time (ns)"]) / 1e6, instances=int(r["Instances"]), kernel_ms=0.0,
                                         kernels={})
    with open(kern_csv, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            n = name(r["NVTX Range"])
            if n in out:
                ms = float(r["Total Time (ns)"]) / 1e6
                out[n]["kernel_ms"] += ms
                k = r.get("Kernel Name", r.get("Kern Name"))     # nsys 2024.4 writes "Kernel Name"
                out[n]["kernels"][k] = out[n]["kernels"].get(k, 0.0) + ms
    for v in out.values():
        v["gpu_busy"] = v["kernel_ms"] / v["wall_ms"] if v["wall_ms"] > 0 else float("nan")
    return out


def api_counts(api_csv, steps):
    """the runtime API calls of section 4.5 a step from nsys stats' cuda_api_sum CSV (P-R17: the totals over the profiled frames
    divided by their steps): {kind: calls a step} and {call: total} of the calls counted"""
    calls = {}
    with open(api_csv, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            nm = api_name(r["Name"])
            calls[nm] = calls.get(nm, 0) + int(float(r["Num Calls"]))
    per = {k: sum(calls.get(c, 0) for c in names) / steps for k, names in API_KINDS.items()}
    return per, {c: calls[c] for names in API_KINDS.values() for c in names if c in calls}


# the trace (nsys stats' SQLite export, <prefix>.sqlite): times in ns there, in ms here
PCG_KERNEL = "k_pcg_fused"          # the shell's fused PCG kernel (demangled "void k_pcg_fused<...>(...)")
SM89 = dict(threads=1536, warps=48, blocks=24, regs=65536, reg_unit=256, smem=102400, smem_unit=128, smem_reserved=1024)
# an sm_89 SM (RTX 4090), the occupancy calculator's limits: threads, warps, blocks, registers (allocated 256 a warp), shared memory
# (allocated in 128-byte units, 1 KB reserved a block)


def interval_union(iv):
    """the disjoint, sorted union of intervals iv (n x 2): (starts, ends)"""
    iv = np.asarray(iv, float).reshape(-1, 2)
    if len(iv) == 0:
        return np.zeros(0), np.zeros(0)
    iv = iv[np.argsort(iv[:, 0], kind="stable")]
    s, e = iv[:, 0], np.maximum.accumulate(iv[:, 1])
    new = np.ones(len(s), bool)
    new[1:] = s[1:] > e[:-1]
    idx = np.flatnonzero(new)
    return s[idx], np.append(e[idx[1:] - 1], e[-1])


def covered(union, a, b):
    """the length of each [a, b] covered by a disjoint sorted union (starts, ends)"""
    starts, ends = union
    a, b = np.asarray(a, float), np.asarray(b, float)
    if len(starts) == 0:
        return np.zeros(np.broadcast(a, b).shape)
    cum = np.concatenate([[0.0], np.cumsum(ends - starts)])

    def upto(x):
        i = np.searchsorted(starts, x, side="right")
        last = ends[np.maximum(i - 1, 0)]
        return cum[i] - np.where((i > 0) & (last > x), last - x, 0.0)
    return upto(b) - upto(a)


def inside(union, x):
    """a boolean per x: inside the disjoint sorted union"""
    starts, ends = union
    x = np.asarray(x, float)
    if len(starts) == 0:
        return np.zeros(x.shape, bool)
    i = np.searchsorted(starts, x, side="right") - 1
    return (i >= 0) & (x <= ends[np.maximum(i, 0)])


def theoretical_occupancy(threads, regs, smem, sm=SM89):
    """(blocks an SM, occupancy as a fraction of the SM's warps, the limiter) of a launch shape, as CUDA's occupancy calculator
    computes them"""
    warps = -(-int(threads) // 32)
    regs_warp = -(-max(int(regs), 1) * 32 // sm["reg_unit"]) * sm["reg_unit"]
    lim = {"warps": sm["warps"] // warps, "blocks": sm["blocks"], "registers": sm["regs"] // (regs_warp * warps)}
    if smem > 0:
        per_block = -(-(int(smem) + sm["smem_reserved"]) // sm["smem_unit"]) * sm["smem_unit"]
        lim["shared memory"] = sm["smem"] // per_block
    blocks = min(lim.values())
    return blocks, blocks * warps / sm["warps"], min(lim, key=lim.get)


def api_name(name):
    """a runtime API call's name without the per-thread default stream's suffix (_ptsz, _ptds: the air library on
    --default-stream per-thread, spec v0.4 P3) and the version suffix (_v7000), as API_KINDS lists it"""
    return re.sub(r"(_ptsz|_ptds)?(_v\d+)?$", "", str(name))


def api_kind(name):
    nm = api_name(name)
    return next((k for k, names in API_KINDS.items() if nm in names), None)


def trace_report(sqlite_path):
    import sqlite3   # only here: the nsys export; a machine whose policy blocks the module keeps the rest of the tool
    """from nsys's SQLite export: per NVTX range name (the S7 domain's bare, another's "<domain>:<name>") its instances, the union of
    its instance windows (wall_ms: nested same-named instances counted once), the GPU's busy time inside them (busy_ms, the union of
    every kernel, memcpy and memset interval; gpu_busy = busy / wall), the GPU work launched from inside them (work_ms), the busy
    time of work launched before a window began (queued_other_ms), and for "pcg" the PCG kernel's own time inside it
    (pcg_kernel_ms); the runtime API calls a step inside the "step" ranges (api_in_steps) and in the whole trace (api_total); the
    trace window's GPU-busy fraction (its first to its last GPU activity); per kernel name its launches, time and launch shape with
    the theoretical occupancy and its limiter"""
    con = sqlite3.connect(str(sqlite_path))

    def q(sql):
        return con.execute(sql).fetchall()
    tables = {r[0] for r in q("select name from sqlite_master where type='table'")}
    strings = dict(q("select id, value from StringIds")) if "StringIds" in tables else {}
    gpu = []                                                   # (start, end, correlationId, kind, name id)
    if "CUPTI_ACTIVITY_KIND_KERNEL" in tables:
        gpu += [(a, b, c, "kernel", n) for a, b, c, n in
                q("select start, end, correlationId, demangledName from CUPTI_ACTIVITY_KIND_KERNEL")]
    for t, kind in (("CUPTI_ACTIVITY_KIND_MEMCPY", "memcpy"), ("CUPTI_ACTIVITY_KIND_MEMSET", "memset"),
                    ("CUPTI_ACTIVITY_KIND_GRAPH_TRACE", "graph")):   # a graph-level trace: a graph's execution, its span counted busy
        if t in tables:
            gpu += [(a, b, c, kind, None) for a, b, c in q(f"select start, end, correlationId from {t}")]
    G = np.array([(a, b) for a, b, *_ in gpu], float).reshape(-1, 2)
    gu = interval_union(G)
    rt = q("select start, correlationId, nameId from CUPTI_ACTIVITY_KIND_RUNTIME") if "CUPTI_ACTIVITY_KIND_RUNTIME" in tables else []
    launch_at = {int(c): float(t0) for t0, c, _ in rt}
    graph_calls = np.array(sorted(float(t0) for t0, _, nid in rt if api_name(strings.get(nid, "")) == "cudaGraphLaunch"), float)
    L = np.array([launch_at.get(int(c), np.nan) for _, _, c, *_ in gpu], float)
    is_pcg = np.array([k == "kernel" and PCG_KERNEL in str(strings.get(n, "")) for _, _, _, k, n in gpu], bool)
    ranges, by = {}, {}
    if "NVTX_EVENTS" in tables:
        domains = dict(q("select domainId, text from NVTX_EVENTS where eventType = 75"))
        for a, b, text, dom in q("select n.start, n.end, coalesce(n.text, s.value), n.domainId from NVTX_EVENTS n left join StringIds s "
                                 "on n.textId = s.id where n.eventType = 59 and n.end is not null"):
            d = domains.get(dom)
            by.setdefault(text if d in (None, "", "S7") else f"{d}:{text}", []).append((a, b))
        for name, iv in by.items():
            w = interval_union(iv)
            wall = float(np.sum(w[1] - w[0]))
            busy = float(np.sum(covered(gu, w[0], w[1])))
            ins = inside(w, L)
            work = float(np.sum((G[:, 1] - G[:, 0])[ins])) if len(G) else 0.0
            inside_busy = float(np.sum(covered(interval_union(G[ins]), w[0], w[1]))) if ins.any() else 0.0
            r = dict(instances=len(iv), wall_ms=wall / 1e6, busy_ms=busy / 1e6, gpu_busy=busy / wall if wall > 0 else float("nan"),
                     work_ms=work / 1e6, queued_other_ms=(busy - inside_busy) / 1e6,
                     graph_launches=int(np.sum(inside(w, graph_calls))) if len(graph_calls) else 0)
            if name == "pcg":
                r["pcg_kernel_ms"] = float(np.sum(covered(interval_union(G[ins & is_pcg]), w[0], w[1]))) / 1e6
            ranges[name] = r
    total = {k: 0 for k in API_KINDS}
    in_steps = {k: 0 for k in API_KINDS}
    sw = interval_union(by["step"]) if "step" in by else None
    for t0, _, nid in rt:
        k = api_kind(str(strings.get(nid, "")))
        if k:
            total[k] += 1
            if sw is not None and inside(sw, [float(t0)])[0]:
                in_steps[k] += 1
    n_steps = len(by["step"]) if "step" in by else 0
    api_in_steps = dict(steps=n_steps, **{k: v / n_steps for k, v in in_steps.items()}) if n_steps else None
    span = (float(G[:, 0].min()), float(G[:, 1].max())) if len(G) else (0.0, 0.0)
    busy_all = float(np.sum(gu[1] - gu[0]))
    kern = []
    if "CUPTI_ACTIVITY_KIND_KERNEL" in tables:
        for name, n, tot, regs, bx, by_, bz, grid, ssm, dsm in q(
                "select demangledName, count(*), sum(end - start), max(registersPerThread), max(blockX), max(blockY), max(blockZ), "
                "avg(gridX * gridY * gridZ), max(staticSharedMemory), max(dynamicSharedMemory) from CUPTI_ACTIVITY_KIND_KERNEL "
                "group by demangledName"):
            nm = str(strings.get(name, name))
            smem = int(ssm or 0) + int(dsm or 0)
            blocks, occ, limiter = theoretical_occupancy(int(bx) * int(by_) * int(bz), int(regs or 1), smem)
            kern.append(dict(name=nm, launches=n, total_ms=tot / 1e6, mean_us=tot / n / 1e3, registers=regs,
                             block=int(bx) * int(by_) * int(bz), grid_mean=float(grid), smem=smem, blocks_per_sm=blocks,
                             occupancy=occ, limiter=limiter))
    con.close()
    return dict(ranges=ranges, api_in_steps=api_in_steps, api_total=total,
                window=dict(span_ms=(span[1] - span[0]) / 1e6, busy_ms=busy_all / 1e6,
                            gpu_busy=busy_all / (span[1] - span[0]) if span[1] > span[0] else float("nan")),
                kernels=sorted(kern, key=lambda x: -x["total_ms"]))


# ------------------------------------------------------------------ Task 19: the Poisson iteration on the right period, the waits
# The gate "the Poisson iteration's GPU-busy fraction >= 0.85" (spec 4.6) by the method of Task 7b (the ledger, 2026-10-22 23:35;
# measurements 2.6): the kernels of the CG graph's WHILE body come from a node-level trace (--cuda-graph-trace=node), the period from
# a graph-level trace (--cuda-graph-trace=graph: each graph execution's GPU span) and from the Robin solves' interval events (their GPU
# timestamps), never from the node-level trace itself, which adds about 95 us of GPU idle at every launch of a conditional node's body.
# The runs (the same binary, scene and frames) execute the same solves in the same order wherever their ledgers agree on a step's
# counts (the sweeps, the Robin and the commit iterations: E4's runs agree step for step over their first frames), so the launches are
# paired one to one within those steps. Measured on E4 (Task 19, 2026-10-24): the node-level trace also stretches the kernels inside a
# graph (its body's kernels an iteration exceed the graph-level span an iteration, while the direct kernels of the two runs agree to
# 0.3 %), so the iteration's kernel time comes from the plain loop's direct launches (acceleration.air_cg_graph=false: the same
# kernels, inputs and order, A4) and the fraction is a lower bound: the direct kernels an iteration over the graph's span an iteration.
# A fit of each launch's idle on its iterations is ill-conditioned there (25 or 26 iterations in nearly every Robin solve), and the
# events' GPU timestamps are absent from the export (CUPTI_ACTIVITY_KIND_CUDA_EVENT reads 0): the events enter through the ledger's
# robin_ms, an untraced run's against the graph-level run's (poisson_report's trace cost).

def _tables(con):
    return {r[0] for r in con.execute("select name from sqlite_master where type='table'")}


def _columns(con, table):
    return {r[1] for r in con.execute(f"pragma table_info({table})")}


def _strings(con, tables):
    return dict(con.execute("select id, value from StringIds").fetchall()) if "StringIds" in tables else {}


def nvtx_windows(con, tables=None):
    """{range name: [(start, end), ...]} of a trace's NVTX push/pop ranges: the S7 domain's bare, another domain's "<domain>:<name>"
    (trace_report's naming)"""
    tables = tables if tables is not None else _tables(con)
    by = {}
    if "NVTX_EVENTS" not in tables:
        return by
    domains = dict(con.execute("select domainId, text from NVTX_EVENTS where eventType = 75").fetchall())
    for a, b, text, dom in con.execute("select n.start, n.end, coalesce(n.text, s.value), n.domainId from NVTX_EVENTS n left join "
                                       "StringIds s on n.textId = s.id where n.eventType = 59 and n.end is not null").fetchall():
        d = domains.get(dom)
        by.setdefault(text if d in (None, "", "S7") else f"{d}:{text}", []).append((float(a), float(b)))
    return by


def _step_index(steps, t):
    """the index of the `step` window (sorted by start) holding each time of t, -1 outside every step"""
    if not steps:
        return np.full(np.shape(t), -1)
    s = np.array([a for a, _ in steps], float)
    e = np.array([b for _, b in steps], float)
    t = np.asarray(t, float)
    i = np.searchsorted(s, t, side="right") - 1
    ok = (i >= 0) & (t <= e[np.maximum(i, 0)])
    return np.where(ok, i, -1)


def _union_len(iv):
    starts, ends = interval_union(iv)
    return float(np.sum(ends - starts))


def _runtime(con, tables, strings, call):
    """[(api start, api end, correlationId, the raw name)] of the runtime calls named `call` (api_name's form), in time order"""
    if "CUPTI_ACTIVITY_KIND_RUNTIME" not in tables:
        return []
    ids = {i for i, v in strings.items() if api_name(v) == call}
    rows = con.execute("select start, end, correlationId, nameId from CUPTI_ACTIVITY_KIND_RUNTIME").fetchall()
    return sorted((float(a), float(b), int(c), strings.get(n, "")) for a, b, c, n in rows if n in ids)


def _launches_in(con, tables, strings, windows, range_name, first=0):
    """the cudaGraphLaunch calls inside the windows of range_name in the steps from `first`: [(step, k, correlationId, api start)], k the
    launch's place in its step"""
    w = interval_union(windows.get(range_name, []))
    steps = sorted(windows.get("step", []))
    calls = [c for c in _runtime(con, tables, strings, "cudaGraphLaunch") if inside(w, [c[0]])[0]]
    idx = _step_index(steps, [c[0] for c in calls])
    out, k = [], {}
    for (t0, _, corr, _), s in zip(calls, idx):
        if s < first:
            continue
        k[int(s)] = k.get(int(s), -1) + 1
        out.append((int(s), k[int(s)], corr, t0))
    return out


def while_bodies(sqlite_path, range_name="solve", first=0):
    """a node-level trace's CG graphs (the launches of cudaGraphLaunch inside the windows of range_name, from step `first`): per launch
    its WHILE body's iterations N (the count of the graph nodes that ran more than once: every body node runs once an iteration; 0 when
    CUPTI recorded no body, as it does not for most launches, Task 7), the GPU busy time of the body (the union of its kernels, copies
    and sets) and of the nodes that ran once (the prologue and the epilogue), and the span from the body's first node's first start to
    its last; over the launches with a body: the busy time an iteration (busy_us), the trace's own period (node_period_us: the span
    over N - 1 periods), which holds nsys's idle at every body launch (Task 7b) and is not the GPU's, the body's kernels by name (their
    launches an iteration) and the iteration's marker (the body's first kernel that runs once an iteration and never in the prologue)"""
    import sqlite3
    con = sqlite3.connect(str(sqlite_path))
    tables = _tables(con)
    strings = _strings(con, tables)
    windows = nvtx_windows(con, tables)
    launches = _launches_in(con, tables, strings, windows, range_name, first)
    want = {corr for _, _, corr, _ in launches}
    rows = {}
    for t in ("CUPTI_ACTIVITY_KIND_KERNEL", "CUPTI_ACTIVITY_KIND_MEMCPY", "CUPTI_ACTIVITY_KIND_MEMSET"):
        if t in tables and "graphNodeId" in _columns(con, t):
            name = "shortName" if t == "CUPTI_ACTIVITY_KIND_KERNEL" else "null"
            for a, b, c, nid, nm in con.execute(f"select start, end, correlationId, graphNodeId, {name} from {t} "
                                                "where graphNodeId is not null"):
                if int(c) in want:
                    rows.setdefault(int(c), []).append((float(a), float(b), int(nid), strings.get(nm) if nm is not None else None))
    con.close()
    per, names, once_names, marker = [], None, set(), None
    for s, k, corr, t0 in launches:
        r = sorted(rows.get(corr, []), key=lambda x: x[:3])
        cnt = {}
        for _, _, n, _ in r:
            cnt[n] = cnt.get(n, 0) + 1
        N = max(cnt.values()) if cnt else 0
        N = N if N >= 2 else 0
        body = [x for x in r if N and cnt[x[2]] >= 2]
        once = [x for x in r if not N or cnt[x[2]] < 2]
        once_names |= {x[3] for x in once if x[3]}
        span = 0.0
        if N:
            head = body[0][2]
            st = [x[0] for x in body if x[2] == head]
            span = st[-1] - st[0]
            N = len(st)
            if names is None:              # the body's kernels by name, in the order of its first iteration
                names = {}
                for x in body:
                    if x[3]:
                        names[x[3]] = names.get(x[3], 0) + 1
                names = {n: c // N for n, c in names.items()}
                order = [x[3] for x in body[:len({y[2] for y in body})]]
        per.append(dict(step=s, k=k, corr=corr, N=N, busy_us=_union_len([(x[0], x[1]) for x in body]) / 1e3,
                        once_busy_us=_union_len([(x[0], x[1]) for x in once]) / 1e3, span_us=span / 1e3))
    if names:
        marker = next((n for n in order if n and names.get(n) == 1 and n not in once_names), None)
    withb = [p for p in per if p["N"]]
    iters = sum(p["N"] for p in withb)
    busy = sum(p["busy_us"] for p in withb) / iters if iters else float("nan")
    gaps = sum(p["N"] - 1 for p in withb)
    period = sum(p["span_us"] for p in withb) / gaps if gaps else float("nan")
    return dict(range=range_name, launches=len(per), with_body=len(withb), iterations=iters, busy_us=busy, node_period_us=period,
                node_fraction=busy / period if gaps else float("nan"), body_names=names or {}, marker=marker, per_launch=per)


def graph_spans(sqlite_path, range_name="solve", first=0):
    """a graph-level trace's CG graphs (the cudaGraphLaunch calls inside the windows of range_name, from step `first`): per launch its
    execution's GPU span (CUPTI_ACTIVITY_KIND_GRAPH_TRACE, the prologue, the WHILE node's iterations and the epilogue: the trace adds
    no idle at the body's launches, Task 7b)"""
    import sqlite3
    con = sqlite3.connect(str(sqlite_path))
    tables = _tables(con)
    strings = _strings(con, tables)
    windows = nvtx_windows(con, tables)
    launches = _launches_in(con, tables, strings, windows, range_name, first)
    spans = {}
    if "CUPTI_ACTIVITY_KIND_GRAPH_TRACE" in tables:
        spans = {int(c): (float(a), float(b)) for a, b, c in
                 con.execute("select start, end, correlationId from CUPTI_ACTIVITY_KIND_GRAPH_TRACE").fetchall()}
    con.close()
    return [dict(step=s, k=k, corr=corr, span_us=(spans[corr][1] - spans[corr][0]) / 1e3 if corr in spans else None)
            for s, k, corr, _ in launches]


def loop_iterations(sqlite_path, marker, range_name="solve", first=0):
    """the plain loop's CG (acceleration.air_cg_graph=false: the graph's kernels, inputs and order as direct launches, A4) in a trace:
    per window of range_name from step `first`, the kernels launched inside it in their GPU order; an iteration runs from one launch of
    `marker` (a kernel the body runs once an iteration, while_bodies' marker) to the next, so the N - 1 whole iterations' busy time
    (the union of their kernels) and span give the iteration's kernel time as direct launches (busy_us: no graph node for a trace to
    stretch) and the loop's own period (loop_period_us: its host round trip each iteration); per step (steps) the sums"""
    import sqlite3
    con = sqlite3.connect(str(sqlite_path))
    tables = _tables(con)
    strings = _strings(con, tables)
    windows = nvtx_windows(con, tables)
    rt = {int(c): float(a) for a, b, c, n in con.execute("select start, end, correlationId, nameId from CUPTI_ACTIVITY_KIND_RUNTIME")} \
        if "CUPTI_ACTIVITY_KIND_RUNTIME" in tables else {}
    kern = con.execute("select start, end, correlationId, shortName from CUPTI_ACTIVITY_KIND_KERNEL").fetchall() \
        if "CUPTI_ACTIVITY_KIND_KERNEL" in tables else []
    con.close()
    steps = sorted(windows.get("step", []))
    win = sorted(windows.get(range_name, []))
    ws = np.array([a for a, _ in win], float)
    we = np.array([b for _, b in win], float)
    by = {}
    for a, b, c, nm in kern:
        t0 = rt.get(int(c))
        if t0 is None or not len(ws):
            continue
        i = int(np.searchsorted(ws, t0, side="right")) - 1
        if i >= 0 and t0 <= we[i]:
            by.setdefault(i, []).append((float(a), float(b), strings.get(nm, "")))
    sidx = _step_index(steps, ws) if len(ws) else []
    per, solves = {}, 0
    for i, ks in by.items():
        s = int(sidx[i])
        if s < first:
            continue
        ks.sort()
        mk = [a for a, _, n in ks if n == marker]
        solves += 1
        d = per.setdefault(s, dict(iterations=0, gaps=0, busy_us=0.0, span_us=0.0))
        d["iterations"] += len(mk)
        if len(mk) >= 2:
            d["gaps"] += len(mk) - 1
            d["span_us"] += (mk[-1] - mk[0]) / 1e3
            d["busy_us"] += float(np.sum(covered(interval_union([(a, b) for a, b, _ in ks]), [mk[0]], [mk[-1]]))) / 1e3
    gaps = sum(d["gaps"] for d in per.values())
    return dict(range=range_name, marker=marker, solves=solves, iterations=sum(d["iterations"] for d in per.values()),
                busy_us=sum(d["busy_us"] for d in per.values()) / gaps if gaps else float("nan"),
                loop_period_us=sum(d["span_us"] for d in per.values()) / gaps if gaps else float("nan"), steps=per)


def _step_keys(L, s):
    return tuple(float(np.asarray(L[c], float)[s]) for c in ("sweeps", "poisson_iters_mean", "commit_iters") if c in L)


GATE_POISSON = 0.85            # spec 4.6, phase 1: the Poisson iteration's GPU-busy fraction
TRACE_COST_MAX = 0.05          # Task 7b's review M-3: a graph-level run further than this from an untraced one calls for device stamps


def poisson_gate(node_db, node_L=None, graph_db=None, graph_L=None, loop_db=None, loop_L=None, first=10, range_name="solve"):
    """the Poisson iteration's GPU-busy fraction on the right period (the note above): the graph-level run's CG graph spans over their
    iterations (each launch paired with the node-level run's, whose body gives N) - the iteration's period with the prologue and the
    epilogue spread over the iterations, so an upper bound - and the iteration's kernel time from the plain loop's direct launches over
    the same steps (the node-level trace stretches the kernels of a graph: its kernel time can exceed the graph's whole span), so that
    `fraction` is a lower bound; the node-level trace's own period and fraction, and its kernel time over the right period, beside it.
    The steps paired are those whose counts the runs' ledgers agree on; `fraction` None without the graph-level trace or the loop"""
    nb = while_bodies(node_db, range_name, first)
    out = dict(range=range_name, first_step=first, launches=nb["launches"], with_body=nb["with_body"], iterations=nb["iterations"],
               busy_us=nb["busy_us"], node_period_us=nb["node_period_us"], node_fraction=nb["node_fraction"], marker=nb["marker"],
               paired=0, paired_iterations=0, graph_period_us=None, node_on_graph=None, loop=None, loop_busy_us=None, fraction=None,
               gate="not measured (no graph-level trace)")
    if graph_db is None:
        return out
    gs = graph_spans(graph_db, range_name, first)
    by_step = lambda per: {s: [p for p in per if p["step"] == s] for s in sorted({p["step"] for p in per})}
    nbs, gss = by_step(nb["per_launch"]), by_step(gs)
    pairs, steps = [], []
    for s in sorted(set(nbs) & set(gss)):
        if node_L is not None and graph_L is not None and _step_keys(node_L, s) != _step_keys(graph_L, s):
            continue
        if len(nbs[s]) != len(gss[s]):
            continue
        got = [(a, b) for a, b in zip(nbs[s], gss[s]) if a["N"] and b["span_us"] is not None]
        if got:
            pairs += got
            steps.append(s)
    out["paired"] = len(pairs)
    if not pairs:
        out["gate"] = "not measured (no launch paired)"
        return out
    iters = sum(a["N"] for a, _ in pairs)
    K = sum(a["busy_us"] for a, _ in pairs) / iters
    P = sum(b["span_us"] for _, b in pairs) / iters
    out.update(busy_us=K, paired_iterations=iters, graph_period_us=P, node_on_graph=K / P, paired_steps=len(steps))
    if loop_db is None or not nb["marker"]:
        out["gate"] = "not measured (no run of the plain loop, acceleration.air_cg_graph=false, for the iteration's kernel time)"
        return out
    lo = loop_iterations(loop_db, nb["marker"], range_name, first)
    keep = [s for s in steps if s in lo["steps"] and (loop_L is None or graph_L is None or _step_keys(loop_L, s) == _step_keys(graph_L, s))]
    gaps = sum(lo["steps"][s]["gaps"] for s in keep)
    if not gaps:
        out["gate"] = "not measured (the loop's run has none of the paired steps)"
        return out
    Kl = sum(lo["steps"][s]["busy_us"] for s in keep) / gaps
    out.update(loop=dict(steps=len(keep), iterations=gaps, busy_us=Kl,
                         loop_period_us=sum(lo["steps"][s]["span_us"] for s in keep) / gaps), loop_busy_us=Kl, fraction=Kl / P)
    out["gate"] = "met" if out["fraction"] >= GATE_POISSON else "missed"
    return out


def poisson_lines(g):
    """poisson_gate's reading as text: the node-level trace's own period (not the GPU's) and the right one"""
    what = {"solve": "the Robin solves' CG graph", "commit.air": "the commit's CG graph"}.get(g["range"], f"the `{g['range']}` graphs")
    out = [f"the Poisson iteration ({what}, the WHILE body; the steps from the {g['first_step']}th): the node-level trace "
           f"{g['busy_us']:.1f} µs of GPU work an iteration ({g['iterations']} iterations of {g['with_body']} launches with their bodies "
           f"recorded, of {g['launches']})",
           f"  the node-level trace's own period {g['node_period_us']:.1f} µs: not the GPU's (nsys adds about 95 µs of idle at every "
           f"body launch, Task 7b), the fraction {g['node_fraction']:.3f} on it"]
    if g["graph_period_us"] is not None:
        out.append(f"  the period from the graph-level trace: {g['graph_period_us']:.1f} µs an iteration, the CG graphs' GPU spans over "
                   f"their iterations ({g['paired']} launches, {g['paired_iterations']} iterations, paired with the node-level run's over "
                   f"{g['paired_steps']} steps whose counts both ledgers agree on; the prologue and epilogue spread over the iterations: "
                   f"an upper bound); the node-level kernels over it {g['node_on_graph']:.3f}"
                   + (" - above 1: the node-level trace stretches a graph's kernels" if g["node_on_graph"] > 1 else ""))
    if g["loop"]:
        lo = g["loop"]
        out.append(f"  the iteration's kernels as direct launches (the plain loop, acceleration.air_cg_graph=false, {lo['iterations']} "
                   f"iterations from marker {g['marker']} to the next, {lo['steps']} steps): {lo['busy_us']:.1f} µs (the loop's own "
                   f"period {lo['loop_period_us']:.1f} µs with its host round trip)")
        out.append(f"  the Poisson iteration's GPU-busy fraction >= {g['fraction']:.3f} (the direct kernels over the graph-level period; "
                   f"spec 4.6: >= {GATE_POISSON}): {g['gate']}")
    else:
        out.append(f"  the gate: {g['gate']}")
    return out


# the counter's synchronising calls (section 4.5, app/aero_run/api_counts.cpp) by what the host does in them
WAIT_GROUPS = (("air.robin", "air.robin"), ("commit.air", "commit.air"), ("air.probe", "air.begin"), ("air.begin", "air.begin"),
               ("shell.solve", "shell.solve"), ("commit.shell", "commit.shell"), ("sheet_state", "sheet_state"))
WAIT_GROUP_NAMES = {"air.begin": "the air's begin_step (+ probe, warm start)", "air.robin": "the air's Robin solves",
                    "shell.solve": "the shell's solves", "commit.air": "the air's commit", "commit.shell": "the shell's commit",
                    "sheet_state": "the sheet state", "driver": "the driver (the rest of the step)"}
# the sub-ranges of a part (spec 4.4), the innermost first: where in the part a call sits
SUB_RANGES = ("pcg", "line_search", "newton", "ccd", "air.probe", "reseed", "particles", "adapt", "p2g", "nfm", "walls", "label",
              "gauge", "datum", "divergence", "solve", "readout")
BLOCKING_US = 50.0
COPY_DEVICE = (8, 10, 13)      # nsys's copy kinds (ENUM_CUDA_MEMCPY_OPER) device to device, peer to peer, unified device to device:
                               # the runtime returns before they end
MEMSET_HOST = (0, 1)           # nsys's memory kinds (ENUM_CUDA_MEM_KIND) pageable and pinned: a memset of host memory is the host's


def _enum_ids(con, tables, table, labels, default):
    """the ids of an nsys enum table whose label is one of `labels` (the export's own numbering); `default` without the table"""
    if table not in tables:
        return tuple(default)
    return tuple(int(i) for i, lab in con.execute(f"select id, label from {table}").fetchall() if lab in labels)


def api_classes(sqlite_path, first=10, threshold_us=BLOCKING_US):
    """the counter's synchronising calls a step (section 4.5: cudaDeviceSynchronize, cudaStreamSynchronize, cudaEventSynchronize and the
    synchronous cudaMemcpy and cudaMemset) inside the `step` ranges from the `first`, from a trace's runtime-API rows, each classed:
    not_waits (a memset of device memory, a device-to-device copy: the runtime returns after the enqueue, the host never waits),
    round_trips (the synchronisations and the D2H and H2D copies: the host waits for the device) and blocking (the round trips whose
    host duration is threshold_us or more: the device was busy), by the part of the step whose range holds the call (WAIT_GROUPS, the
    driver's otherwise) and by call; the round trips' host time a step (ms)"""
    import sqlite3
    con = sqlite3.connect(str(sqlite_path))
    tables = _tables(con)
    strings = _strings(con, tables)
    windows = nvtx_windows(con, tables)
    copy_kind, mem_kind = {}, {}
    copy_device = _enum_ids(con, tables, "ENUM_CUDA_MEMCPY_OPER", ("Device-to-Device", "Peer-to-Peer", "Unified Device-to-Device"),
                            COPY_DEVICE)
    memset_host = _enum_ids(con, tables, "ENUM_CUDA_MEM_KIND", ("Pageable", "Pinned"), MEMSET_HOST)
    if "CUPTI_ACTIVITY_KIND_MEMCPY" in tables:
        copy_kind = {int(c): int(k) for c, k in con.execute("select correlationId, copyKind from CUPTI_ACTIVITY_KIND_MEMCPY")}
    if "CUPTI_ACTIVITY_KIND_MEMSET" in tables and "memKind" in _columns(con, "CUPTI_ACTIVITY_KIND_MEMSET"):
        mem_kind = {int(c): int(k) for c, k in con.execute("select correlationId, memKind from CUPTI_ACTIVITY_KIND_MEMSET")}
    rows = con.execute("select start, end, correlationId, nameId from CUPTI_ACTIVITY_KIND_RUNTIME").fetchall() \
        if "CUPTI_ACTIVITY_KIND_RUNTIME" in tables else []
    con.close()
    steps = sorted(windows.get("step", []))[first:]
    n = len(steps)
    zero = lambda: dict(counted=0.0, not_waits=0.0, round_trips=0.0, blocking=0.0)
    groups = {g: zero() for g in list(WAIT_GROUP_NAMES)}
    apis, subs, ms = {}, {}, {g: 0.0 for g in groups}
    total = zero()
    if not n:
        return dict(steps=0, groups=groups, apis=apis, subgroups=subs, total=total, round_trip_ms=ms, threshold_us=threshold_us)
    sw = interval_union(steps)
    unions = {r: interval_union(windows.get(r, [])) for r, _ in WAIT_GROUPS}
    sub_unions = {r: interval_union(windows.get(r, [])) for r in SUB_RANGES}
    syncs = set(API_KINDS["syncs"])
    for a, b, corr, nid in rows:
        raw = strings.get(nid, "")
        nm = api_name(raw)
        if nm not in syncs or not inside(sw, [float(a)])[0]:
            continue
        corr = int(corr)
        if nm == "cudaMemset":
            wait, label = mem_kind.get(corr) in memset_host, "cudaMemset"
        elif nm == "cudaMemcpy":
            k = copy_kind.get(corr)
            wait = k not in copy_device
            label = "cudaMemcpy " + {1: "H2D", 2: "D2H", 8: "D2D", 10: "P2P"}.get(k, "other")
        else:
            wait = True
            label = nm + ((" (the air's stream)" if "_ptsz" in raw else " (the legacy and blocking streams)")
                          if nm == "cudaStreamSynchronize" else "")
        group = next((g for r, g in WAIT_GROUPS if inside(unions[r], [float(a)])[0]), "driver")
        inner = next((r for r in SUB_RANGES if r != group and inside(sub_unions[r], [float(a)])[0]), None)
        part = f"{group} > {inner}" if inner else f"{group} (the rest)"
        block = wait and (float(b) - float(a)) >= threshold_us * 1e3
        for d in (groups[group], apis.setdefault(label, zero()), subs.setdefault(part, zero()), total):
            d["counted"] += 1
            d["not_waits"] += 0 if wait else 1
            d["round_trips"] += 1 if wait else 0
            d["blocking"] += 1 if block else 0
        if wait:
            ms[group] += (float(b) - float(a)) / 1e6
    per = lambda d: {k: v / n for k, v in d.items()}
    return dict(steps=n, groups={g: per(d) for g, d in groups.items()}, apis={k: per(d) for k, d in sorted(apis.items())},
                subgroups={k: per(d) for k, d in sorted(subs.items(), key=lambda x: -x[1]["counted"])}, total=per(total),
                round_trip_ms={g: v / n for g, v in ms.items()}, threshold_us=threshold_us)


def api_lines(a):
    """api_classes as two markdown tables (by part of the step, by call)"""
    thr = f"{a['threshold_us']:g} µs"
    head = ["a step", "counted (section 4.5)", "memsets and device copies (not waits)", "host round trips",
            f"of which blocking {thr} or more", "round trips' host time (ms)"]
    rows = [[WAIT_GROUP_NAMES[g], f"{d['counted']:.2f}", f"{d['not_waits']:.2f}", f"{d['round_trips']:.2f}", f"{d['blocking']:.2f}",
             f"{a['round_trip_ms'][g]:.2f}"] for g, d in a["groups"].items() if d["counted"]]
    t = a["total"]
    rows.append(["**total**", f"**{t['counted']:.2f}**", f"{t['not_waits']:.2f}", f"**{t['round_trips']:.2f}**",
                 f"**{t['blocking']:.2f}**", f"{sum(a['round_trip_ms'].values()):.2f}"])
    out = [f"the counter's synchronising calls a step over {a['steps']} steps: {t['counted']:.2f} counted, {t['round_trips']:.2f} host "
           f"round trips, {t['blocking']:.2f} blocking {thr} or more"]
    out += v7.table(head, rows).splitlines()
    rows = [[k, f"{d['counted']:.2f}", f"{d['not_waits']:.2f}", f"{d['round_trips']:.2f}", f"{d['blocking']:.2f}"] for k, d in a["apis"].items()]
    out += v7.table(["the call", "counted", "not waits", "host round trips", f"blocking {thr} or more"], rows).splitlines()
    rows = [[k, f"{d['counted']:.2f}", f"{d['not_waits']:.2f}", f"{d['round_trips']:.2f}", f"{d['blocking']:.2f}"]
            for k, d in a.get("subgroups", {}).items()]
    out += v7.table(["the part > its sub-range (the decision points)", "counted", "not waits", "host round trips",
                     f"blocking {thr} or more"], rows).splitlines()
    return out


def poisson_report(node_prefix, graph_prefix=None, untraced=None, first=10, loop_prefix=None):
    """poisson_gate for the Robin solves and the commit on a profile's three runs (node-level, graph-level, the plain loop; each
    prefix's run directory holds its ledger), with,
    given an untraced run of the same scene and build, the graph-level trace's cost on the Robin solves' event time (robin_ms) over
    the steps whose counts both ledgers agree on"""
    def ledger(prefix):
        f = Path(prefix) / "ledger.csv"
        return read_csv(f) if f.exists() else None
    Ln = ledger(node_prefix)
    gdb = str(graph_prefix) + ".sqlite" if graph_prefix and os.path.exists(str(graph_prefix) + ".sqlite") else None
    Lg = ledger(graph_prefix) if gdb else None
    ldb = str(loop_prefix) + ".sqlite" if loop_prefix and os.path.exists(str(loop_prefix) + ".sqlite") else None
    Ll = ledger(loop_prefix) if ldb else None
    out = {}
    for rng in ("solve", "commit.air"):
        g = poisson_gate(str(node_prefix) + ".sqlite", Ln, gdb, Lg, ldb, Ll, first=first, range_name=rng)
        out[rng] = g
        for ln in poisson_lines(g):
            print(ln)
    if untraced and Lg is not None:
        Lu = read_csv(OUT / untraced / "ledger.csv")
        n = min(len(Lu["step"]), len(Lg["step"]))
        ok = [s for s in range(first, n) if _step_keys(Lu, s) == _step_keys(Lg, s)]
        if ok:
            tr, un = float(np.sum(np.asarray(Lg["robin_ms"], float)[ok])), float(np.sum(np.asarray(Lu["robin_ms"], float)[ok]))
            out["tracing_cost"] = dict(steps=len(ok), traced_ms=tr / len(ok), untraced_ms=un / len(ok), ratio=tr / un,
                                       within=bool(abs(tr / un - 1) <= TRACE_COST_MAX))
            print(f"the graph-level trace's cost on the Robin solves (robin_ms, CUDA events, {len(ok)} steps whose counts agree with "
                  f"{untraced}): {tr / len(ok):.2f} against {un / len(ok):.2f} ms a step untraced ({100 * (tr / un - 1):+.1f} %)")
    return out


def has_rows(path):
    """a CSV export with a header and at least one row (nsys stats writes none, or only its header, for an empty report)"""
    try:
        with open(path, newline="", encoding="utf-8") as f:
            return sum(1 for ln in f if ln.strip()) >= 2
    except OSError:
        return False


def profile_report(prefix, steps=None):
    """the profile's numbers from an nsys stats export `prefix` (`prefix`_nvtx_sum.csv, _nvtx_kern_sum.csv, _cuda_api_sum.csv)"""
    prefix = str(prefix)
    f = {}
    if has_rows(prefix + "_nvtx_sum.csv") and has_rows(prefix + "_nvtx_kern_sum.csv"):
        f = range_fractions(prefix + "_nvtx_sum.csv", prefix + "_nvtx_kern_sum.csv")
        rows = [[k, str(v["instances"]), f"{v['wall_ms']:.1f}", f"{v['kernel_ms']:.1f}", f"{v['gpu_busy']:.3f}",
                 ", ".join(f"{n[:60]} {ms:.1f}" for n, ms in sorted(v["kernels"].items(), key=lambda x: -x[1])[:3])]
                for k, v in sorted(f.items(), key=lambda x: -x[1]["wall_ms"])]
        print(v7.table(["range", "instances", "wall ms", "kernel ms", "GPU-busy fraction", "the three largest kernels (ms)"], rows))
    else:
        print(f"{prefix}: no NVTX ranges (a build without the instrument: the profile's totals only)")
    out = dict(ranges=f)
    if steps and os.path.exists(prefix + "_cuda_api_sum.csv"):
        per, calls = api_counts(prefix + "_cuda_api_sum.csv", steps)
        print(f"the runtime API a step over {steps} steps (P-R17: the profile's totals / steps): "
              + ", ".join(f"{k} {v:.1f}" for k, v in per.items()))
        print("  the calls counted: " + ", ".join(f"{c} {n}" for c, n in calls.items()))
        out.update(api_per_step=per, api_calls=calls, steps=steps)
    if os.path.exists(prefix + ".sqlite"):
        t = trace_report(prefix + ".sqlite")
        out["trace"] = t
        w = t["window"]
        print(f"the trace: {w['span_ms']:.0f} ms from the first to the last GPU activity, the GPU busy {w['busy_ms']:.0f} ms of it "
              f"({w['gpu_busy']:.3f})")
        if t["api_in_steps"]:
            a = t["api_in_steps"]
            print(f"the runtime API a step inside the {a['steps']} step ranges: " + ", ".join(f"{k} {a[k]:.1f}" for k in API_KINDS))
        S7 = {k: v for k, v in t["ranges"].items() if ":" not in k}
        if S7:
            rows = [[k, str(v["instances"]), f"{v['wall_ms']:.1f}", f"{v['busy_ms']:.1f}", f"{v['gpu_busy']:.3f}", f"{v['work_ms']:.1f}",
                     f"{v['queued_other_ms']:.1f}"] for k, v in sorted(S7.items(), key=lambda x: -x[1]["wall_ms"])]
            print(v7.table(["range (S7)", "instances", "wall ms (union)", "GPU busy ms", "GPU-busy fraction", "GPU work launched inside ms",
                            "busy with work launched before ms"], rows))
            if "solve" in S7:
                g = S7["solve"].get("graph_launches", 0)
                print(f"the Robin solves' ranges (solve): GPU-busy fraction {S7['solve']['gpu_busy']:.3f}"
                      + (f" - not the Poisson iteration's: the ranges hold {g} graph launches, whose WHILE bodies a node-level trace "
                         "records for some launches only and with nsys's idle at every body launch, a graph-level trace as one span "
                         "(Task 7b): the iteration's fraction is poisson_gate's" if g else
                         f", the Poisson iteration's latency share {1 - S7['solve']['gpu_busy']:.3f}"))
            if "pcg" in S7:
                g = S7["pcg"]
                print(f"the pcg ranges: wall {g['wall_ms']:.1f} ms, the PCG kernel {g['pcg_kernel_ms']:.1f} ms "
                      f"({g['pcg_kernel_ms'] / g['wall_ms']:.3f}), work queued before the range {g['queued_other_ms']:.1f} ms "
                      f"({g['queued_other_ms'] / g['wall_ms']:.3f}: ms_pcg's queued non-PCG share), idle "
                      f"{g['wall_ms'] - g['busy_ms']:.1f} ms")
        a = api_classes(prefix + ".sqlite")
        out["api_classes"] = a
        for ln in api_lines(a):
            print(ln)
    return out


def _totals(path, count_col, name_col="Name"):
    out = {}
    if os.path.exists(path):
        with open(path, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                out[r[name_col]] = out.get(r[name_col], 0) + int(float(r[count_col]))
    return out


def profile_totals_diff(prefix_a, prefix_b):
    """two nsys stats exports' totals compared: {call: (a, b)} of the runtime API calls and {kernel: (a, b)} of the kernels' instances
    that differ, and whether each set is equal (B3r against B3: the NVTX ranges add no CUDA call and no kernel)"""
    out = {}
    for key, suffix, col in (("api", "_cuda_api_sum.csv", "Num Calls"), ("kernels", "_cuda_gpu_kern_sum.csv", "Instances")):
        a, b = _totals(str(prefix_a) + suffix, col), _totals(str(prefix_b) + suffix, col)
        out[key] = {k: (a.get(k, 0), b.get(k, 0)) for k in sorted(set(a) | set(b)) if a.get(k, 0) != b.get(k, 0)}
        out[key + "_equal"] = not out[key]
    return out


LEDGER_COUNTS = ("sweeps", "shell_solves", "shell_newton", "shell_pcg_iters", "poisson_iters_mean", "commit_iters", "probe", "n_walls")


def ledger_counts(run_dir):
    """the counts of a run's ledger that decide its CUDA calls: steps and the sums of LEDGER_COUNTS (poisson_iters_mean times the
    Robin solves: the Robin solves' iterations)"""
    L = read_csv(Path(run_dir) / "ledger.csv")
    out = {"steps": len(L["step"])}
    for c in LEDGER_COUNTS:
        if c in L:
            out[c] = float(np.sum(L[c]))
    if "poisson_iters_mean" in L:
        out["poisson_iters_robin"] = float(np.sum(L["poisson_iters_mean"] * np.where(L["n_walls"] > 0, L["sweeps"] + 1, 0)))
    return out


def cmd_profile(args):
    prefix = args.report
    run_sub = f"prof/{args.tag}_e4"
    if prefix is None:
        nsys = nsys_exe()
        if not nsys:
            sys.exit("aero_s7 profile: no nsys (Nsight Systems) on PATH or under C:/Program Files/NVIDIA Corporation")
        binary = exe(args.binary or RELWITHDEBINFO / "aero_run.exe")
        prefix = str(OUT / run_sub)
        Path(prefix).parent.mkdir(parents=True, exist_ok=True)   # the tag may hold a path (p1/t7): its directories too
        if affinity() is None:
            sys.exit("aero_s7 profile: no output/s7/affinity.json: choose the measurement CCD first (`aero_s7.py ccd`)")
        if wait_for_gpu(f"profile {args.tag}", args.poll_s, args.wait_h, own_hold=hold_path(args.hold) if args.hold else None) is None:
            return 3
        trace = "cuda,nvtx" if os.name == "nt" else "cuda,nvtx,osrt"     # Windows nsys has no OS runtime trace
        modes = {"node": ["node"], "graph": ["graph"], "both": ["node", "graph"], "all": ["node", "graph", "loop"],
                 "loop": ["loop"]}[args.graph_mode]
        for mode in modes:
            sub_m = run_sub if mode == "node" else run_sub + "_" + mode
            pre = str(OUT / sub_m)
            # loop: the air's CG as the plain loop (the graph's kernels as direct launches: their time without a graph node to stretch)
            extra = ["--set", "acceleration.air_cg_graph=false"] if mode == "loop" else []
            cmd = [nsys, "profile", "-o", pre, "--force-overwrite=true", f"--trace={trace}",
                   f"--cuda-graph-trace={'node' if mode == 'node' else 'graph'}", "--sample=none", "--cpuctxsw=none", str(binary), E4,
                   "--frames", str(args.frames), "--output", f"s7/{sub_m}", "--quiet"] + extra
            log(f"profile {args.tag}: {' '.join(cmd)}")
            with open(pre + "_nsys.log", "w", encoding="utf-8") as lg:
                rc = run_pinned(cmd, lg)            # nsys pinned to the measurement CCD: the aero_run it starts inherits the mask
            if rc != 0:
                print(f"aero_s7 profile: nsys profile exit {rc} (see {pre}_nsys.log)", file=sys.stderr)
                return rc
            cmd = [nsys, "stats", "--report", "nvtx_sum,nvtx_kern_sum,cuda_gpu_kern_sum,cuda_api_sum", "--format", "csv",
                   "--force-export=true", "--output", pre, pre + ".nsys-rep"]
            with open(pre + "_stats.log", "w", encoding="utf-8") as lg:
                rc = subprocess.run(cmd, stdout=lg, stderr=subprocess.STDOUT, cwd=str(ROOT), env=child_env()).returncode
            if rc != 0:
                print(f"aero_s7 profile: nsys stats exit {rc} (see {pre}_stats.log)", file=sys.stderr)
                return rc
        if "node" not in modes:
            run_sub, prefix = run_sub + "_" + modes[0], prefix + "_" + modes[0]
    ledger = OUT / run_sub / "ledger.csv"
    steps = len(read_csv(ledger)["step"]) if ledger.exists() else None
    out = profile_report(prefix, steps)
    graph_prefix = args.graph or (prefix + "_graph" if os.path.exists(prefix + "_graph.sqlite") else None)
    loop_prefix = args.loop or (prefix + "_loop" if os.path.exists(prefix + "_loop.sqlite") else None)
    for name, pre in (("graph_trace", graph_prefix), ("loop_trace", loop_prefix)):
        if pre and pre != prefix:
            print(f"the run {pre}:")
            out[name] = profile_report(pre)
    if os.path.exists(prefix + ".sqlite") and not prefix.endswith(("_graph", "_loop")):
        out["poisson"] = poisson_report(prefix, graph_prefix, args.untraced, loop_prefix=loop_prefix)
    out["gpu_driver"] = gpu_driver()
    out["affinity"] = affinity()
    if args.against:
        d = profile_totals_diff(args.against, prefix)
        out["against"] = dict(prefix=args.against, **d)
        print(f"the totals against {args.against}: API calls {'equal' if d['api_equal'] else 'DIFFERENT'}, kernel instances "
              f"{'equal' if d['kernels_equal'] else 'DIFFERENT'}")
        for k, (a, b) in list(d["api"].items()) + list(d["kernels"].items())[:40]:
            print(f"  {k[:110]}: {a} against {b} ({b - a:+d})")
        runs = {}
        for name, p in (("against", args.against), ("this", prefix)):
            run_dir = OUT / "prof" / Path(p).name
            if (run_dir / "ledger.csv").exists():
                runs[name] = ledger_counts(run_dir)
        if runs:
            out["ledger_counts"] = runs
            for name, c in runs.items():
                print(f"  the ledger of {name}: " + ", ".join(f"{k} {v:g}" for k, v in c.items()))
    with open(prefix + "_report.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, default=str)
    return 0


# ------------------------------------------------------------------------------------------------------- ncu

def cmd_ncu(args):
    ncu = ncu_exe()
    if not ncu:
        sys.exit("aero_s7 ncu: no ncu (Nsight Compute) on PATH or under C:/Program Files/NVIDIA Corporation")
    prefix = OUT / "prof" / f"ncu_{args.range}_{args.skip}"
    prefix.parent.mkdir(parents=True, exist_ok=True)
    if not args.import_only:
        if wait_for_gpu(f"ncu {args.range} {args.skip}", args.poll_s, args.wait_h, own_hold=hold_path(args.hold) if args.hold else None) is None:
            return 3
        cmd = [ncu, "--nvtx", "--nvtx-include", f"S7@{args.range}/", "-k", f"regex:{args.kernel}", "--launch-skip", str(args.skip),
               "--launch-count", "1", "--set", "full", "--import-source", "yes", "--kill", "yes", "-f", "-o", str(prefix),
               str(exe(args.binary)), E4, "--frames", str(args.frames), "--output", f"s7/prof/ncu_{args.range}_{args.skip}", "--quiet"]
        log(f"ncu: {' '.join(cmd)}")
        with open(str(prefix) + "_ncu.log", "w", encoding="utf-8") as lg:
            rc = run_pinned(cmd, lg)
        log(f"ncu {args.range} {args.skip}: exit {rc}")
    rep = str(prefix) + ".ncu-rep"
    if not os.path.exists(rep):
        print(f"aero_s7 ncu: no {rep} (see {prefix}_ncu.log)", file=sys.stderr)
        return 1
    for page, extra in (("details", []), ("raw", []), ("source", ["--print-source", "cuda"])):
        with open(f"{prefix}_{page}.csv", "w", encoding="utf-8") as f:
            subprocess.run([ncu, "--import", rep, "--page", page, "--csv"] + extra, stdout=f, stderr=subprocess.STDOUT, cwd=str(ROOT),
                           env=child_env())
    row = ncu_row(f"{prefix}_details.csv", f"{prefix}_raw.csv", f"{prefix}_source.csv")
    row.update(range=args.range, skip=args.skip, kernel=args.kernel)
    with open(f"{prefix}_row.json", "w", encoding="utf-8") as f:
        json.dump(row, f, indent=1)
    print(json.dumps(row, indent=1))
    return 0


def _csv_rows(path):
    """the rows of an ncu CSV export (the lines before the header, e.g. ==PROF== notes, skipped)"""
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        lines = [ln for ln in f if ln.startswith('"')]
    return list(csv.DictReader(lines))


def ncu_row(details_csv, raw_csv, source_csv, hash_lines=(225, 242), hash_file="HAAccessor.h"):
    """the table row of section 4.4 from one profiled launch: the kernel, its duration, DRAM and L2 throughput (and the DRAM
    bandwidth), the achieved and theoretical occupancy with the block limits, the top three warp-stall reasons (raw page: the
    smsp__average_warps_issue_stalled_* ratios), and the hash-lookup share: HAAccessor.h lines 225-242's executed instructions and
    warp-stall samples over the kernel's (source page)"""
    out = {}
    det = {}
    for r in _csv_rows(details_csv):
        det[(r.get("Section Name", ""), r.get("Metric Name", ""))] = (r.get("Metric Value", ""), r.get("Metric Unit", ""))
        out.setdefault("kernel", r.get("Kernel Name"))
        out.setdefault("grid", r.get("Grid Size"))
        out.setdefault("block", r.get("Block Size"))
    out["details"] = {f"{s}: {m}": f"{v} {u}".strip() for (s, m), (v, u) in det.items()}
    raw = _csv_rows(raw_csv)
    if raw:
        units = raw[0]
        vals = raw[1] if len(raw) > 1 else {}
        stalls = {}
        for k, v in vals.items():
            if k and k.startswith("smsp__average_warps_issue_stalled_") and k.endswith("_per_issue_active.ratio"):
                try:
                    stalls[k[len("smsp__average_warps_issue_stalled_"):-len("_per_issue_active.ratio")]] = float(v.replace(",", ""))
                except ValueError:
                    pass
        out["stalls_top3"] = sorted(stalls.items(), key=lambda x: -x[1])[:3]
        for key in ("dram__bytes.sum.per_second", "lts__t_bytes.sum.per_second", "sm__warps_active.avg.pct_of_peak_sustained_active",
                    "gpu__time_duration.sum", "launch__occupancy_limit_registers", "launch__occupancy_limit_shared_mem",
                    "launch__occupancy_limit_warps", "launch__occupancy_limit_blocks", "launch__registers_per_thread",
                    "sm__maximum_warps_per_active_cycle_pct"):
            if key in vals:
                out[key] = f"{vals[key]} {units.get(key, '')}".strip()
    out["hash_share"] = source_share(source_csv, hash_file, hash_lines)
    return out


def source_share(source_csv, file_name, lines):
    """{metric: share} of the source rows of `file_name` lines [a, b] against all the kernel's source rows, for the executed
    instructions and the warp-stall samples (ncu --page source --csv --print-source cuda: one file section after another, each
    row a source line with its counters); None when the export has no such rows"""
    try:
        with open(source_csv, newline="", encoding="utf-8", errors="replace") as f:
            text = f.read().splitlines()
    except OSError:
        return None
    cur_file, header, tot, sel = None, None, {}, {}
    keys = ("Instructions Executed", "Warp Stall Sampling (All Samples)", "Warp Stall Sampling (Not-issued Samples)")
    for ln in text:
        if not ln.strip():
            continue
        if not ln.startswith('"'):
            cur_file = ln.strip()                       # a file section's title line
            header = None
            continue
        row = next(csv.reader([ln]))
        if header is None or row[0] in ("#", "Line", "# Address", "# Line"):
            header = row
            continue
        d = dict(zip(header, row))
        try:
            line_no = int(d.get(header[0], "") or -1)
        except ValueError:
            line_no = -1
        for k in keys:
            if k in d:
                try:
                    v = float(d[k].replace(",", "") or 0)
                except ValueError:
                    continue
                tot[k] = tot.get(k, 0.0) + v
                if cur_file and file_name in cur_file and lines[0] <= line_no <= lines[1]:
                    sel[k] = sel.get(k, 0.0) + v
    if not tot:
        return None
    return {k: (sel.get(k, 0.0) / tot[k] if tot[k] > 0 else None) for k in tot}


# ------------------------------------------------------------------------------------------------------- the runs

def canary_once(mask=None):
    """the canary once, pinned to `mask` (default: the measurement CCD, affinity.json): its three measures, or None"""
    p = subprocess.Popen([str(CANARY), "--root", str(ROOT)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, encoding="utf-8",
                         errors="replace", cwd=str(ROOT), env=child_env())
    if pin(p, mask) is None and (mask or affinity()):
        p.kill()                                    # our own child: a canary off the measurement CCD measures nothing S7 compares
        p.communicate()
        log(f"canary: could not be pinned to {hex(mask or affinity()['mask'])} (SetProcessAffinityMask): no result")
        return None
    try:
        out, err = p.communicate(timeout=600)
    except subprocess.TimeoutExpired:
        p.kill()                                    # our own child
        p.communicate()
        log("canary: no result in 600 s")
        return None
    if p.returncode != 0:
        log(f"canary: exit {p.returncode}: {(err or '').strip()[-300:]}")
        return None
    try:
        return v7.parse_canary(out)
    except ValueError as e:
        log(f"canary: {e}")
        return None


def holds(own=None):
    """the hold files present: output/s7/HOLD (any task's) and output/s7/HOLD.<who>, less the caller's own"""
    return [p for p in sorted(OUT.glob("HOLD*")) if p.is_file() and p != own]


def hold_path(who):
    """output/s7/HOLD.<who>; who a plain name (letters, digits, _ and -)"""
    if not re.fullmatch(r"[A-Za-z0-9_-]+", str(who)):
        raise ValueError(f"a hold's owner is a plain name (letters, digits, _ and -), not {who!r}")
    return OUT / f"HOLD.{who}"


def take_hold(who, note="", poll_s=POLL_S, wait_h=WAIT_H):
    """the hold convention (the module's docstring): wait while another hold file exists, then create output/s7/HOLD.<who> by
    exclusive create (two callers of one name cannot both take it) and look again: when another owner's hold appeared meanwhile,
    give this one back and wait again after a random pause of 1-5 s (two owners who looked at once both back off). Returns the path,
    or None after wait_h hours. Raises FileExistsError when HOLD.<who> exists already (an owner does not take its hold twice)."""
    own = hold_path(who)
    OUT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    while time.time() - t0 <= wait_h * 3600:
        if holds(own):
            time.sleep(poll_s)
            continue
        fd = os.open(own, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(f"{now()} {who}: {note}\n")
        if not holds(own):
            return own
        own.unlink(missing_ok=True)
        time.sleep(random.uniform(1.0, 5.0))
    return None


def release_hold(who):
    """delete output/s7/HOLD.<who>, the caller's own hold, and nothing else"""
    hold_path(who).unlink(missing_ok=True)


def cmd_hold(args):
    try:
        own = take_hold(args.who, args.note, args.poll_s, args.wait_h)
    except FileExistsError:
        print(f"aero_s7 hold: {rel(hold_path(args.who))} exists already", file=sys.stderr)
        return 1
    if own is None:
        print(f"aero_s7 hold: another hold file stayed for {args.wait_h:g} h: {', '.join(p.name for p in holds())}", file=sys.stderr)
        return 3
    log(f"hold: {own.name} taken ({args.note})")
    print(own)
    return 0


def cmd_release(args):
    release_hold(args.who)
    log(f"release: HOLD.{args.who}")
    return 0


def wait_for_gpu(label, poll_s=POLL_S, wait_h=WAIT_H, own_hold=None):
    """until the protocol's start condition holds (no other simulation process, the GPU below 5 %, no hold file but the caller's
    own): (seconds waited, [what was seen]), or None after wait_h hours of waiting — the time held is not counted. A waiting line
    goes to the log when what it says changes (the processes seen, held, a busy GPU) or every LOG_EVERY_S, not at every poll."""
    t0, seen, held = time.time(), set(), 0.0
    last = [None, -math.inf]                        # the last logged state and its time

    def say(state, text):
        if state != last[0] or time.time() - last[1] >= LOG_EVERY_S:
            log(f"{label}: {text}")
            last[0], last[1] = state, time.time()

    while time.time() - t0 - held <= wait_h * 3600:
        held_by = holds(own_hold)
        if held_by:
            say("held", f"held ({', '.join(str(p) for p in held_by)} exists; not counted toward the {wait_h:g} h)")
            s = time.time()
            time.sleep(poll_s)
            held += time.time() - s
            continue
        procs, gpu = v7.other_processes(), v7.gpu_state()
        if v7.is_idle(procs, gpu):
            if seen:
                log(f"{label}: the GPU is free after {(time.time() - t0) / 60:.1f} min ({v7.gpu_text(gpu)})")
            return time.time() - t0, sorted(seen)
        names = sorted(f"{n} {p}" for n, p in (procs or []))
        seen.update(names)
        if not procs:
            seen.add("GPU busy without a simulation process")
        say(tuple(names) or "busy", f"waiting ({', '.join(names) or 'GPU ' + v7.gpu_text(gpu)})")
        time.sleep(poll_s if procs else BUSY_RECHECK_S)
    log(f"{label}: the GPU not free after {wait_h:g} h of waiting: stopping")
    return None


def run_pinned(cmd, log):
    """a child to its end, its output into log, pinned to the measurement CCD; its exit code"""
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=str(ROOT), env=child_env())
    pin(proc)
    return proc.wait()


def launch(cmd, log):
    """the run's process, its output into log, from the repository root, pinned to the measurement CCD (the tests replace it with
    a stand-in)"""
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=str(ROOT), env=child_env())
    proc.pinned = pin(proc)
    return proc


def file_sha256(path):
    """the SHA-256 (hex) of a file's bytes; None when it cannot be read (a stand-in binary of the tests)"""
    try:
        h = hashlib.sha256()
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


def run_txt(info):
    keys = ["run", "command", "binary_sha256", "scene", "scene_blob", "scene_status", "head", "status", "gpu_driver", "affinity",
            "pinned", "start", "end",
            "wall_s", "exit",
            "waited_s", "waited_for", "gpu_before", "gpu_after", "gpu_util_max", "gpu_samples", "proc_polls", "canary_idle",
            "canary_before", "canary_after", "shared_from_step", "verdict", "why"]
    note = f" ({info['verdict_note']})" if info.get("verdict_note") else ""
    return "".join(f"{k}: {info[k]}{note if k == 'verdict' else ''}\n" for k in keys if k in info)


def run_window_check(L):
    """the in-run window check of a ledger (dict of arrays) under the ruling of 2026-10-25 20:05 (v7.whole_run_check)"""
    solves = np.where(np.asarray(L["n_walls"], float) > 0, np.asarray(L["sweeps"], float) + 1, 0)
    return v7.whole_run_check(L["robin_ms"], np.asarray(L["poisson_iters_mean"], float) * solves, L["shell_ms"], L["shell_pcg_iters"],
                              L.get("shell_newton"))


def rejudge(run):
    """a kept timed run judged again under the final rules (the controller's rulings of 2026-10-25 20:05), its record written into
    run.json's "rejudged" field beside the verdict at the time, which is not touched: the whole-run check from its ledger, the canaries
    under the bands, judged only where the run recorded the medians of three (a single canary where the rule takes three reads
    "undetermined (one canary where the rule takes three)", inside its band or not: the re-review's R-3), the process list as
    recorded; a run without a ledger "no ledger: not judged"; the whole-run check's fallback marked on the verdict. Returns the field"""
    d = OUT / run
    info = v7.read_json(d / "run.json") or {}
    idle = json.loads(IDLE.read_text(encoding="utf-8"))
    out = dict(time=now(), rules="the controller's rulings of 2026-10-25 20:05 (Task 19's fix round 1): the bands launch 10 %, PCG 5 %, "
                                 "air 10 %, before and after; the canaries the median of three; the whole-run check from step 1,000",
               verdict_at_the_time=info.get("verdict"))
    out["window_check"] = run_window_check(read_csv(d / "ledger.csv")) if (d / "ledger.csv").exists() else "no ledger: not judged"
    for when in ("before", "after"):
        c = info.get(f"canary_{when}")
        samples = info.get(f"canary_{when}_samples")
        if c is None:
            out[f"canary_{when}"] = "none recorded"
            continue
        ok = all(v7.canary_in_band(k, c[k], idle[k], when) for k in v7.CANARY_KEYS)   # the launch one-sided before and after a run (2026-10-27)
        dev = ", ".join(f"{k} {100 * (c[k] / idle[k] - 1):+.1f} %" for k in v7.CANARY_KEYS)
        if samples and len(samples) >= CANARY_SAMPLES:
            out[f"canary_{when}"] = ("within" if ok else "outside") + f" its bands, the median of {len(samples)} ({dev})"
        else:                                     # one canary where the rule takes three: never "within" (the re-review's R-3)
            out[f"canary_{when}"] = (f"undetermined (one canary where the rule takes three; it read {dev}"
                                     + ("" if ok else ", outside its band") + ")")
    others = [w for w in info.get("why", []) if w.startswith("another simulation process")]
    wc = out["window_check"] if isinstance(out["window_check"], dict) else None
    mark = f" ({v7.FALLBACK_RULE})" if wc and wc.get("rule") == v7.FALLBACK_RULE else ""
    if wc is None:
        out["verdict"] = ("untimed: " if info.get("verdict") == "untimed" else "") + out["window_check"]
    elif info.get("verdict") == "untimed":
        out["verdict"] = "untimed (the window check " + ("within)" if wc.get("first_out") is None else f"off from step {wc['first_out']})")
    elif others:
        out["verdict"] = "shared (" + others[0] + ")"
    elif wc.get("first_out") is not None:
        out["verdict"] = f"shared (the in-run window check, {wc['rule']}, from step {wc['first_out']})"
    elif any(str(out[f"canary_{w}"]).startswith(("undetermined", "outside")) for w in ("before", "after")):
        out["verdict"] = ("undetermined (one canary where the rule takes three)"
                          if any(str(out[f"canary_{w}"]).startswith("undetermined") for w in ("before", "after"))
                          else "shared (the canary " + "; ".join(w + " " + str(out[f"canary_{w}"]) for w in ("before", "after")
                                                                 if str(out[f"canary_{w}"]).startswith("outside")) + ")")
    else:
        out["verdict"] = "idle under the final rules"
    out["verdict"] += mark if wc and not out["verdict"].startswith("untimed") else ""
    info["rejudged"] = out
    (d / "run.json").write_text(json.dumps(info, indent=1) + "\n", encoding="utf-8")
    return out


def cmd_rejudge(args):
    for run in args.runs:
        r = rejudge(run)
        wc = r["window_check"] if isinstance(r["window_check"], dict) else {}
        print(f"{run}: at the time {r['verdict_at_the_time']}; now {r['verdict']} (the window check {wc.get('rule')}: "
              f"{'within' if wc.get('first_out') is None else 'from step ' + str(wc.get('first_out'))}, the worst {wc.get('worst')}; "
              f"the canary before {r['canary_before']}; after {r['canary_after']})")
    return 0


def canary_samples(n=None, gap_s=None):
    """the canary before or after a run under the ruling of 2026-10-25 20:05: n (CANARY_SAMPLES) canaries gap_s (CANARY_SAMPLE_GAP_S)
    apart and their median per measure: (median or None when one failed, the samples)"""
    n = CANARY_SAMPLES if n is None else n
    gap_s = CANARY_SAMPLE_GAP_S if gap_s is None else gap_s
    out = []
    for k in range(n):
        if k:
            time.sleep(gap_s)
        out.append(canary_once())
    return v7.canary_median(out), out


def canary_gate(name, idle, poll_s=POLL_S, wait_h=WAIT_H, tries=None):
    """the canary before a timed run, under the start condition: (the canary, the GPU's state before it, its samples) once it lies
    within its bands (v7.canary_tol: the launch round trip and the air step 10 %, the PCG 5 %; the launch from above only, v7.canary_in_band,
    the ruling of 2026-10-27 06:45, a pass below it logged) of the idle values on all three
    measures, each try the median of CANARY_SAMPLES canaries CANARY_SAMPLE_GAP_S apart (the ruling of 2026-10-25 20:05); None after
    `tries` (CANARY_TRIES, three) failed ones; GATE_TIMEOUT when the start condition did not return between two tries. A failed try is
    logged and tried again after CANARY_RETRY_S and the start condition; the run is never launched on a failed one"""
    tries = CANARY_TRIES if tries is None else tries
    for k in range(tries):
        g0 = v7.gpu_state()                         # the GPU at the start condition, before the canary's own load
        c, samples = canary_samples()
        ok, why = v7.canary_within(c, c, idle)
        if ok:
            fast = v7.canary_fast_before(c, idle)   # the one-sided launch band before a run (the ruling of 2026-10-27 06:45): logged
            if fast:
                log(f"{name}: canary before the run: {fast}")
            return c, g0, samples
        if k + 1 == tries:
            log(f"{name}: {why}: not started (try {k + 1} of {tries})")
            break
        log(f"{name}: {why}: not started (try {k + 1} of {tries}); the canary again after {CANARY_RETRY_S:g} s")
        time.sleep(CANARY_RETRY_S)
        if wait_for_gpu(name, poll_s, wait_h) is None:
            log(f"{name}: the GPU was not free again within {wait_h:g} h after a failed canary: the run is not started")
            return GATE_TIMEOUT
    log(f"{name}: the canary before the run did not pass in {tries} tries: the run is not started")
    return None


GATE_TIMEOUT = "timeout"                            # canary_gate: the start condition did not return (run_one's exit 3)


def run_one(name, scene, frames, binary, extra, untimed=False, guard=False, repeats=2, force=False, poll_s=POLL_S, wait_h=WAIT_H,
            own_hold=None):
    """one run under section 4.1 into output/s7/<name> (the module's docstring); exit codes: the run's own, 3 the GPU never free,
    5 shared after its repeats, 6 the canary before it never passed (nothing launched)"""
    out = OUT / name
    idle = json.loads(IDLE.read_text(encoding="utf-8")) if IDLE.exists() and not untimed else None
    if not untimed and idle is None:
        sys.exit("aero_s7: no output/s7/canary_idle.json: run `aero_s7.py canary --write-idle` on the idle machine first")
    aff = affinity()
    if not untimed and aff is None:
        sys.exit("aero_s7: no output/s7/affinity.json: choose the measurement CCD first (`aero_s7.py ccd`)")
    if idle is not None and aff is not None and idle.get("affinity", {}).get("mask", aff["mask"]) != aff["mask"]:
        sys.exit(f"aero_s7: output/s7/canary_idle.json was measured on logical processors {idle['affinity'].get('cpus')}, the "
                 f"measurement CCD is {aff['cpus']}: measure the idle values again")
    if idle is not None:
        drv = gpu_driver()
        if "gpu_driver" not in idle:
            log(f"{name}: the idle values name no driver (recorded before the field existed); this run's is {drv}")
        elif idle["gpu_driver"] != drv:
            sys.exit(f"aero_s7: output/s7/canary_idle.json was measured on {idle['gpu_driver']}, this machine has {drv}: measure the "
                     "idle values again (`aero_s7.py canary --write-idle`)")
    kept = v7.read_json(out / "run.json")
    if kept and kept.get("verdict") in ("idle", "untimed") and kept.get("exit") == 0 and not force:
        log(f"{name}: kept ({kept['verdict']}, exit 0, run.json exists; --force runs it again)")
        return 0
    binary = exe(binary)
    binary_sha256 = file_sha256(binary)   # the binary the run measures, bound to its record (S7 phase 2 Task 1's fix round 1)
    rel_scene = rel(scene)
    if own_hold and not untimed:
        sys.exit(f"aero_s7 run {name}: a timed run waits on every hold, its caller's too: release HOLD.{own_hold} first (env.md)")
    for attempt in range(repeats + 1):
        waited = wait_for_gpu(name, poll_s, wait_h, own_hold=hold_path(own_hold) if untimed and own_hold else None)
        if waited is None:
            return 3
        g0, before, before_samples, after_samples = v7.gpu_state(), None, None, None
        if not untimed:
            gate = canary_gate(name, idle, poll_s, wait_h)
            if gate == GATE_TIMEOUT:
                return 3
            if gate is None:
                return 6
            before, g0, before_samples = gate
        if out.exists():
            k = 1
            while (out.parent / f"{out.name}_shared{k}").exists() or (out.parent / f"{out.name}_old{k}").exists():
                k += 1
            prev = v7.read_json(out / "run.json") or {}
            dest = out.parent / (f"{out.name}_shared{k}" if prev.get("verdict") in ("shared", "unpinned") else f"{out.name}_old{k}")
            shutil.move(str(out), str(dest))
            log(f"{name}: the previous {out.name} moved to {dest.name}")
        out.mkdir(parents=True)
        cmd = [str(binary), rel_scene, "--output", f"s7/{name}", "--quiet"] + (["--frames", str(frames)] if frames else []) + extra
        st = v7.git("status", "--porcelain", "--", rel_scene)
        info = dict(run=name, command=" ".join(c.replace("\\", "/") for c in cmd), binary_sha256=binary_sha256, scene=rel_scene,
                    scene_blob=v7.git("hash-object", rel_scene),
                    scene_status="tracked, unmodified" if not st else ("untracked" if st.startswith("??") else "modified: " + st),
                    head=v7.git("rev-parse", "HEAD"), status=v7.git("status", "--porcelain", "--", "src", "app") or "clean",
                    gpu_driver=gpu_driver(),
                    affinity=(f"{hex(aff['mask'])} (logical processors {aff['cpus']}, {aff.get('ccd', '?')})" if aff else "none"),
                    start=now(), waited_s=round(waited[0], 1), waited_for=waited[1], canary_idle=idle)
        shared, t0, polls, samples, util_max = set(), time.time(), 0, 0, 0.0
        info["gpu_before"] = v7.gpu_text(g0)
        marker = OUT / "TIMED_RUN_IN_PROGRESS"   # the day/night rule (env.md): no build and no GPU test beside a timed run; raised
        if not untimed:                           # by every timed run of this tool, from the launch to the canary after it
            marker.write_text(f"{now()} {name}\n", encoding="utf-8")
        try:
            with open(out / "aero_run.log", "w", encoding="utf-8") as lg, open(out / "procs.log", "w", encoding="utf-8") as pl, \
                    open(out / "gpu.csv", "w", encoding="utf-8", newline="") as gl:
                gl.write("time,elapsed_s,utilization_pct,memory_used_mib\n")
                proc = launch(cmd, lg)
                pl.write(f"{now()}  started {binary.name} pid {proc.pid}\n")
                pinned = getattr(proc, "pinned", None)
                info["pinned"] = hex(pinned) if pinned else "no"
                if not untimed and not pinned:
                    log(f"{name}: the run could not be pinned to the measurement CCD (SetProcessAffinityMask failed)")
                gproc = None
                if guard:
                    gproc = subprocess.Popen(["uv", "run", "--frozen", "--project", "tool/plane", "python", "tool/plane/run_guard.py",
                                              str(out), "--poll", "30", "--pattern", f"s7/{name}"], cwd=str(ROOT),
                                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=child_env())
                next_gpu = time.time()
                while proc.poll() is None:
                    try:
                        proc.wait(timeout=PROC_POLL_S)
                    except subprocess.TimeoutExpired:
                        pass
                    procs = v7.other_processes(exclude=(proc.pid,))
                    polls += 1
                    shared.update(f"{n} {p}" for n, p in (procs or []))
                    pl.write(f"{now()}  {', '.join(f'{n} {p}' for n, p in (procs or [])) or ('none' if procs is not None else 'tasklist failed')}\n")
                    pl.flush()
                    if (out / "guard_stop.txt").exists() and proc.poll() is None:
                        proc.terminate()          # our own child only (the guard stops processes named aero_run.exe; a copy is not)
                    if time.time() >= next_gpu:
                        g = v7.gpu_state()
                        if g:
                            samples += 1
                            util_max = max(util_max, g[0])
                            gl.write(f"{now()},{time.time() - t0:.1f},{g[0]:g},{g[1]:g}\n")
                            gl.flush()
                        next_gpu += GPU_POLL_S
                if gproc is not None and gproc.poll() is None:
                    gproc.terminate()             # our own child
                pl.write(f"{now()}  {binary.name} ended, exit {proc.returncode}\n")
            info.update(end=now(), wall_s=round(time.time() - t0, 1), exit=proc.returncode, gpu_samples=samples, proc_polls=polls,
                        gpu_util_max=util_max)
            info["gpu_after"] = v7.gpu_text(v7.gpu_state())   # before the canary after the run
            after, after_samples = (None, None) if untimed else canary_samples()
        finally:
            if not untimed:
                marker.unlink(missing_ok=True)
        info.update(canary_before=before, canary_after=after, canary_before_samples=before_samples, canary_after_samples=after_samples)
        why = []
        if shared:
            why.append("another simulation process: " + ", ".join(sorted(shared)))
        unpinned = not untimed and not pinned   # a timed run the measurement set did not hold is no idle sample (final review, item 7)
        if unpinned:
            why.append("the run could not be pinned to the measurement CCD (SetProcessAffinityMask failed)")
        if not untimed:
            ok, w = v7.canary_within(before, after, idle)
            if not ok:
                why.append(w)
            elif v7.canary_fast_notes(before, after, idle):   # the one-sided launch band before and after (2026-10-27): named
                info["verdict_note"] = v7.canary_fast_notes(before, after, idle)
            if (out / "ledger.csv").exists():
                L = read_csv(out / "ledger.csv")
                if len(L.get("step", [])):
                    w = run_window_check(L)
                    info["window_check"] = w
                    if w["rule"] == v7.FALLBACK_RULE:     # the fallback marked beside the verdict (the re-review's R-2)
                        info["verdict_note"] = "; ".join(x for x in (info.get("verdict_note"), f"the in-run check: {v7.FALLBACK_RULE}")
                                                         if x)
                    if w["first_out"] is not None:
                        why.append(f"the in-run window check ({w['rule']}): the window from step {w['first_out']} is off the median by "
                                   "more than 15 %")
                        info["shared_from_step"] = w["first_out"]
        for nm, c in (("canary_before.json", before), ("canary_after.json", after)):
            (out / nm).write_text(json.dumps(c) + "\n", encoding="utf-8")
        info["verdict"] = "untimed" if untimed else ("unpinned" if unpinned else ("shared" if why else "idle"))
        info["why"] = why
        (out / "run.json").write_text(json.dumps(info, indent=1) + "\n", encoding="utf-8")
        (out / "run.txt").write_text(run_txt(info), encoding="utf-8")
        note = f" ({info['verdict_note']})" if info.get("verdict_note") else ""
        log(f"{name}: exit {proc.returncode}, {info['wall_s']:.0f} s, {info['verdict']}{note}{': ' + '; '.join(why) if why else ''}")
        again = info["verdict"] in ("shared", "unpinned")
        if not again or attempt == repeats:
            return 5 if again else proc.returncode
        log(f"{name}: {info['verdict']}: repeated ({attempt + 1} of {repeats})")
    return 5


def cmd_canary(args):
    if not CANARY.exists():
        sys.exit(f"aero_s7 canary: no {CANARY} (cmake --build --preset win-release-double --target aero_canary)")
    if args.write_idle and wait_for_gpu("canary --write-idle", args.poll_s, args.wait_h) is None:
        return 3
    aff = affinity()          # after the wait: `aero_s7.py ccd` holds output/s7/HOLD.ccd until it has written affinity.json
    if args.write_idle and aff is None:
        sys.exit("aero_s7 canary: no output/s7/affinity.json: choose the measurement CCD first (`aero_s7.py ccd`)")
    gpu0 = v7.gpu_text(v7.gpu_state())               # the GPU before the first canary (after it, it shows the canary's own load)
    n = args.repeats
    budget = max(n, args.budget) if args.write_idle else n
    vals = []
    for k in range(budget):
        if args.write_idle and k > 0 and wait_for_gpu(f"canary --write-idle, repeat {k + 1}", args.poll_s, args.wait_h) is None:
            return 3      # each repeat starts under the protocol's start condition (a desktop blip at 5 % waits 30 s)
        c = canary_once()
        if c is None:
            print("aero_s7 canary: the canary failed", file=sys.stderr)
            return 1
        print(json.dumps(c), flush=True)
        vals.append(c)
        if not args.write_idle or len(vals) < n:
            continue
        med, spread = canary_stats(vals[-n:])
        if all(s < v7.IDLE_AGREE_TOL for s in spread.values()):   # S7 4.1 item 2: n consecutive repeats that agree within 5 % on every measure
            print(f"median of repeats {len(vals) - n + 1}-{len(vals)} " + json.dumps(med) + "; spread (max - min) / median "
                  + ", ".join(f"{q} {100 * s:.2f} %" for q, s in spread.items()))
            IDLE.parent.mkdir(parents=True, exist_ok=True)
            IDLE.write_text(json.dumps({**med, "repeats": vals[-n:], "spread": spread, "tried": vals, "time": now(),
                                        "head": v7.git("rev-parse", "HEAD"), "canary": str(CANARY), "gpu": gpu0,
                                        "gpu_driver": gpu_driver(), "affinity": {k: aff[k] for k in ("mask", "cpus", "ccd")
                                                                                if k in aff}},
                                       indent=1) + "\n", encoding="utf-8")
            log(f"canary: the idle values written to {rel(IDLE)} (repeats {len(vals) - n + 1}-{len(vals)} of {len(vals)}): "
                f"{json.dumps(med)}")
            return 0
    med, spread = canary_stats(vals[-n:] if args.write_idle else vals)
    print("median " + json.dumps(med) + "; spread (max - min) / median " + ", ".join(f"{q} {100 * s:.2f} %" for q, s in spread.items()))
    if args.write_idle:
        bands = f"{100 * v7.IDLE_AGREE_TOL:g} % on every measure"
        print(f"aero_s7 canary: no {n} consecutive repeats of {len(vals)} agree within {bands}: the "
              "machine was not idle (repeat later); no idle values written", file=sys.stderr)
        log(f"canary: no {n} consecutive repeats of {len(vals)} agree within the bands ({bands}): no idle values written")
        return 5
    return 0


def choose_ccd(results):
    """results {ccd: [canary results]}: (the chosen ccd, {ccd: (medians, spreads)}). The measurement CCD is the one whose launch
    round trip is steady (spread under CANARY_TOL) and lowest; when none is steady, the lowest"""
    stats = {k: canary_stats(v) for k, v in results.items()}
    steady = [k for k, (_, s) in stats.items() if s["launch_us"] < v7.CANARY_TOL] or list(stats)
    return min(steady, key=lambda k: (stats[k][0]["launch_us"], stats[k][1]["launch_us"])), stats


def ccd_candidates():
    """[{ccd, mask, cpus, l3_mb}]: one per L3 (a CCD on a Ryzen); with one L3, one per processor efficiency class (a hybrid Intel
    part's P-cores, named "P", and its E-cores, "E", the one L3 shared: the i7-12700F of 2026-10-22 has its P-cores on logical
    processors 0-15 and its E-cores on 16-19); else the two halves of the logical processors"""
    groups = l3_groups()
    if len(groups) >= 2:
        return [dict(ccd=f"CCD{i}", mask=m, cpus=cpus_of(m), l3_mb=size >> 20) for i, (size, m) in enumerate(groups)]
    l3_mb = (groups[0][0] >> 20) if groups else 0
    classes = core_classes()
    if len(classes) >= 2:
        names = {max(classes): "P", min(classes): "E"}
        return [dict(ccd=names.get(c, f"class{c}"), mask=m, cpus=cpus_of(m), l3_mb=l3_mb) for c, m in sorted(classes.items(), reverse=True)]
    n = os.cpu_count() or 2
    halves = [(1 << (n // 2)) - 1, ((1 << n) - 1) ^ ((1 << (n // 2)) - 1)]
    return [dict(ccd=f"CCD{i}", mask=m, cpus=cpus_of(m), l3_mb=l3_mb) for i, m in enumerate(halves)]


def cmd_ccd(args):
    """S7's measurement CCD (the controller's ruling of 2026-10-15, spec R30): `repeats` canaries pinned to each CCD, alternating,
    each under the start condition (output/s7/HOLD.ccd holds the other measurements meanwhile); the chosen CCD and both CCDs'
    repeats into output/s7/affinity.json"""
    if affinity() is not None and not args.force:
        sys.exit(f"aero_s7 ccd: {rel(AFFINITY)} exists (the measurement CCD is S7-wide; --force chooses it again)")
    cands = ccd_candidates()
    own = take_hold("ccd", "aero_s7.py ccd: the CCD measurement", args.poll_s, args.wait_h)
    if own is None:
        return 3
    results = {c["ccd"]: [] for c in cands}
    try:
        for r in range(args.repeats):
            for c in (cands if r % 2 == 0 else cands[::-1]):
                if wait_for_gpu(f"ccd {c['ccd']}, repeat {r + 1}", args.poll_s, args.wait_h, own_hold=own) is None:
                    return 3
                x = canary_once(mask=c["mask"])
                if x is None:
                    print(f"aero_s7 ccd: the canary failed on {c['ccd']}", file=sys.stderr)
                    return 1
                print(json.dumps({"ccd": c["ccd"], **x}), flush=True)
                results[c["ccd"]].append(x)
        best, stats = choose_ccd(results)
        chosen = next(c for c in cands if c["ccd"] == best)
        AFFINITY.write_text(json.dumps({**chosen, "why": "the steady CCD with the lower launch round trip (choose_ccd)", "time": now(),
                                        "gpu_driver": gpu_driver(), "canary": str(CANARY), "candidates": cands, "repeats": results,
                                        "stats": {k: {"median": m, "spread": s} for k, (m, s) in stats.items()}}, indent=1) + "\n",
                            encoding="utf-8")       # before the hold goes: a queue waiting on HOLD.ccd finds the CCD chosen
    finally:
        own.unlink(missing_ok=True)
    rows = [[c["ccd"], c["cpus"], hex(c["mask"]), f"{c['l3_mb']} MB"] + [f"{stats[c['ccd']][0][k]:.4g} ({100 * stats[c['ccd']][1][k]:.1f} %)"
                                                                   for k in v7.CANARY_KEYS] for c in cands]
    print(v7.table(["CCD", "logical processors", "mask", "L3", "launch µs (spread)", "PCG µs/it (spread)", "air ms (spread)"], rows))
    log(f"ccd: the measurement CCD is {best} (logical processors {chosen['cpus']}, mask {hex(chosen['mask'])}): launch "
        + ", ".join(f"{k} {stats[k][0]['launch_us']:.2f} µs" for k in stats))
    return 0


def canary_stats(vals):
    """the per-measure median of canary results and their spread, (max - min) / median"""
    med = {k: statistics.median(c[k] for c in vals) for k in v7.CANARY_KEYS}
    return med, {k: (max(c[k] for c in vals) - min(c[k] for c in vals)) / med[k] for k in v7.CANARY_KEYS}


def cmd_run(args):
    extra = []
    for kv in args.set or []:
        extra += ["--set", kv]
    if args.profile:
        extra += ["--profile", args.profile]
    if args.api_counts:
        extra.append("--api-counts")
    scene = Path(args.scene)
    scene = scene if scene.is_absolute() else ROOT / scene
    if not scene.exists():
        sys.exit(f"aero_s7 run: no scene {args.scene}")
    if args.hold and not args.untimed:
        sys.exit(f"aero_s7 run {args.name}: --hold is for an untimed run (a timed run waits on every hold: release HOLD.{args.hold} "
                 "first, env.md)")
    return run_one(args.name, scene, args.frames, args.binary or AERO_RUN, extra, untimed=args.untimed, guard=args.guard,
                   repeats=args.repeats, force=args.force, poll_s=args.poll_s, wait_h=args.wait_h, own_hold=args.hold)


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):      # a redirected stdout takes the locale's code page (GBK here), which has no µ or ×
        try:
            stream.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("\n", 2)[2])
    sub = ap.add_subparsers(dest="command", required=True)

    def waits(p):
        p.add_argument("--poll-s", type=float, default=POLL_S, help="seconds between looks while waiting (default %(default)g)")
        p.add_argument("--wait-h", type=float, default=WAIT_H, help="the longest wait, hours (default %(default)g)")

    p = sub.add_parser("canary")
    p.add_argument("--repeats", type=int, default=5)
    p.add_argument("--write-idle", action="store_true")
    p.add_argument("--budget", type=int, default=CANARY_BUDGET,
                   help="--write-idle: repeats tried for --repeats consecutive ones within 5 %% (default %(default)d)")
    waits(p)
    p.set_defaults(fn=cmd_canary)

    p = sub.add_parser("ccd", help="choose S7's measurement CCD: pinned canaries on each, into output/s7/affinity.json")
    p.add_argument("--repeats", type=int, default=5)
    p.add_argument("--force", action="store_true", help="choose again although affinity.json exists")
    waits(p)
    p.set_defaults(fn=cmd_ccd)

    p = sub.add_parser("run")
    p.add_argument("name")
    p.add_argument("--scene", required=True)
    p.add_argument("--frames", type=int, default=None)
    p.add_argument("--binary", default=None)
    p.add_argument("--set", action="append", default=[])
    p.add_argument("--profile", default=None)
    p.add_argument("--api-counts", action="store_true")
    p.add_argument("--untimed", action="store_true")
    p.add_argument("--guard", action="store_true")
    p.add_argument("--repeats", type=int, default=2)
    p.add_argument("--force", action="store_true")
    p.add_argument("--hold", default=None, help="--untimed: the caller's own hold (output/s7/HOLD.<WHO>), which the wait ignores")
    waits(p)
    p.set_defaults(fn=cmd_run)

    for nm, fn in (("uncoupled", cmd_uncoupled), ("demos", cmd_demos)):
        p = sub.add_parser(nm)
        p.add_argument("--tag", required=True)
        p.add_argument("--cs-run", default=str(CS_RUN))
        p.add_argument("--ref", default=None)
        p.set_defaults(fn=fn)

    p = sub.add_parser("report")
    p.add_argument("runs", nargs="+")
    p.add_argument("--baseline", default=None)
    p.add_argument("--baseline-of", action="append", default=[], metavar="RUN=BASE",
                   help="RUN's own baseline (repeatable); --baseline stays every other run's")
    p.add_argument("--phase2", action="store_true", help="a second table: section 3.2's counts row of every run, without its change column")
    p.set_defaults(fn=cmd_report)

    p = sub.add_parser("rejudge", help="kept timed runs judged again under the final rules (run.json's 'rejudged'; the verdict kept)")
    p.add_argument("runs", nargs="+")
    p.set_defaults(fn=cmd_rejudge)

    p = sub.add_parser("items")
    p.add_argument("--task", required=True)
    p.add_argument("--run", required=True)
    p.add_argument("--counts", default=None)
    p.add_argument("--before", default=None)
    p.set_defaults(fn=cmd_items)

    p = sub.add_parser("sweepcheck", help="S7 phase 2 Task 1: the sweep crosscheck's rows (sweep_crosscheck.csv) of each run, one "
                                          "line a run; exit 1 when a row is over a tolerance")
    p.add_argument("runs", nargs="+")
    p.set_defaults(fn=cmd_sweepcheck)

    p = sub.add_parser("factorcheck", help="S7 phase 2 Task 7: the factor crosscheck's rows (factor_crosscheck.csv) of each run, one line a "
                                           "run with the gate's verdict at 0.67; exit 1 on a miss")
    p.add_argument("runs", nargs="+")
    p.set_defaults(fn=cmd_factorcheck)

    p = sub.add_parser("matrix", help="S7 phase 2 Task 2: the relax x anderson matrix's runs under output/s7/TAG, their table and "
                                      "P2-RC9's decision; exit 4 with a repeat line on a tie, 2 on a mislabelled cell")
    p.add_argument("--tag", required=True)
    p.add_argument("--json", default=None)
    p.add_argument("--oracle-failed", action="append", default=[], help="ALPHA,M: a cell where test_couple_oracles (c) failed")
    p.set_defaults(fn=cmd_matrix)

    p = sub.add_parser("probe-overlap", help="S7 phase 2 Task 5b (spec 7.5's measured option): the probed steps' cost of two windows, "
                                             "in place and on the probe's stream, and the decision")
    p.add_argument("--runs", nargs=2, required=True, metavar=("INPLACE", "STREAM"))
    p.set_defaults(fn=cmd_probe_overlap)

    p = sub.add_parser("robin-calib", help="S7 phase 2 Task 3 (spec 7.3 (ii)): the Robin tolerance's calibration runs under output/s7/TAG "
                                           "(cal_e4_<v>, cal_v4_<sigma>_<v>, cal_e4_1e-6b, cal_e4_cold), their table and the decision")
    p.add_argument("--tag", required=True)
    p.add_argument("--out", help="the table and the decision as markdown")
    p.set_defaults(fn=cmd_robin_calib)

    p = sub.add_parser("mg-table", help="S7 phase 2 Task 4 (spec 7.3 (iii)): the multigrid variants' screen (--screen-only: the variants to "
                                        "time) and table of their timed windows, the least-squares fits, the adoption")
    p.add_argument("--runs", nargs="+", required=True, help="the timed E4 windows, the (1, V, 10) reference among them")
    p.add_argument("--screen", nargs="*", default=[], help="the screen's 2-frame untimed E4 runs")
    p.add_argument("--test-log", required=True, help="test_air_multigrid's output: (e)'s us an iteration, (a)'s body nodes, (b)'s misses")
    p.add_argument("--out", help="the table and the decision as markdown")
    p.add_argument("--screen-only", action="store_true", help="the screen's verdicts and a TIME <variant> line per variant to time")
    p.set_defaults(fn=cmd_mg_table)

    p = sub.add_parser("invariants")
    p.add_argument("run")
    p.add_argument("--legacy", default=None)
    p.add_argument("--capped-max", type=float, default=None,
                   help="the capped steps' largest share (default 0.005 for teaser.json, else 0.001: section 3.3)")
    p.set_defaults(fn=cmd_invariants)

    p = sub.add_parser("split")
    p.add_argument("--tag", required=True)
    p.add_argument("--h", nargs="+", required=True)
    p.add_argument("--k-runs", action="store_true", help="the k1/k8 runs exist: only the orders")
    p.add_argument("--binary", default=None)
    p.add_argument("--force", action="store_true")
    p.set_defaults(fn=cmd_split)

    p = sub.add_parser("profile")
    p.add_argument("--tag", required=True)
    p.add_argument("--binary", default=None)
    p.add_argument("--frames", type=int, default=4)
    p.add_argument("--report", default=None)
    p.add_argument("--against", default=None, help="another export's prefix: its totals compared call by call (B3r against B3)")
    p.add_argument("--graph-mode", choices=("node", "graph", "both", "all", "loop"), default="node",
                   help="nsys's --cuda-graph-trace: node (default), graph, both (the second run into <prefix>_graph) or all (both and a "
                        "graph-level run of the plain loop CG, acceleration.air_cg_graph=false, into <prefix>_loop); loop: that one alone")
    p.add_argument("--graph", default=None, help="--report: the graph-level run's prefix (default <prefix>_graph when it exists)")
    p.add_argument("--loop", default=None, help="--report: the plain loop's run's prefix (default <prefix>_loop when it exists)")
    p.add_argument("--untraced", default=None, help="an untraced run (output/s7/RUN) of the same scene and build: the trace's cost")
    p.add_argument("--hold", default=None, help="the caller's own hold (output/s7/HOLD.<WHO>), which the wait ignores (env.md)")
    waits(p)
    p.set_defaults(fn=cmd_profile)

    p = sub.add_parser("ncu")
    p.add_argument("--tag", required=True)
    p.add_argument("--binary", default=str(RELWITHDEBINFO / "aero_run.exe"))
    p.add_argument("--range", required=True)
    p.add_argument("--kernel", required=True)
    p.add_argument("--skip", type=int, required=True)
    p.add_argument("--frames", type=int, default=50)
    p.add_argument("--import-only", action="store_true", help="the report exists: only the exports and the row")
    p.add_argument("--hold", default=None, help="the caller's own hold (output/s7/HOLD.<WHO>), which the wait ignores (env.md)")
    waits(p)
    p.set_defaults(fn=cmd_ncu)

    p = sub.add_parser("hold", help="take output/s7/HOLD.<who> under the hold convention (exclusive create)")
    p.add_argument("who")
    p.add_argument("--note", default="")
    waits(p)
    p.set_defaults(fn=cmd_hold)

    p = sub.add_parser("release", help="delete output/s7/HOLD.<who>")
    p.add_argument("who")
    p.set_defaults(fn=cmd_release)

    a = ap.parse_args(argv)
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
