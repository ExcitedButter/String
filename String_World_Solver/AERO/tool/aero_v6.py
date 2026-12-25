"""V5 and V6: the falling cards and contact inside the coupled step, their runs and their analysis (doc/aero-s3-spec.md
section 7 tests 10-11; doc/aero-s3-measurements.md sections 3-4).

usage: python tool/aero_v6.py run [NAME ...] [--force] [--poll-s 600] [--wait-h 12] [--grace-s 660] [--frames N]
                                  [--scene FILE --out DIR]
           run V5's and V6's scenes (tool/gen_aero_scenes.py v5, v6: all of RUN_ORDER, or the named ones, e.g. v6a_landing)
           one after the other, each as
               build/win-release-double/Release/aero_run.exe app/config/aero/<NAME>.json
           into its simulation.output_dir (output/s3/v5/<card_...>, output/s3/v6/<a_landing, ...>), with aero_run's output in
           aero_run.log and run.json (the command, the exit code, the wall time, the start and end, the wait before it and
           the other simulation processes seen during it); a run whose run.json exists is skipped unless --force. The GPU
           rule (Task 9): before each run the process list (tasklist) is polled for another aero_run, cs_run, air_run,
           test_air* or test_couple* process; while one runs the tool waits, polling every --poll-s seconds (default 600) for
           up to --wait-h hours (default 12; then it stops, exit 3), and records each wait in output/s3/task9/waits.log;
           while the file output/s3/task9/HOLD exists it starts nothing (the controller's hold, polled the same way); after
           a run of its own it leaves the GPU free for --grace-s seconds (default 660, longer than S4's 10-minute poll)
           before the next run's check, so that a stream waiting for the GPU gets it first.
           --frames N runs the first N frames only (aero_run --frames), --scene FILE --out DIR a scene file of one's own (the
           debug sweep's cost probe: a copy of a scene with logging.debug_check_penetration false) into output/s3/<DIR>.
       python tool/aero_v6.py report [NAME ...] [--json FILE] [--no-dumps]
           the tables of doc/aero-s3-measurements.md sections 3 and 4 from the kept runs (each run's ledger.csv, stats.csv,
           sheet.csv, air_ledger.csv, aero_run.log, run.json, surface_<n>.bgeo and the air's dumps: V6(a)'s pressure under
           the sheet, V6(b)'s pockets, V6(c)'s runaway against the air alone's (air_run's ledgers and dumps in
           output/s3/task9/diag/v6c_air_only*/); --no-dumps skips the dumps, the slowest part)
       python tool/aero_v6.py probe-cost RUN_ON RUN_OFF
           the debug penetration sweep's cost: the step's shell time and total time with the sweep (RUN_ON) and without
           (RUN_OFF), two runs of the same scene and frames (output/s3/<RUN>)

What the report computes (src/couple/ledger.h, coupled_run.h, src/air/air_ledger.h and src/solver/stepper.cu define the columns):
  every run: steps, simulated time, exit code, wall time (informal: the GPU is shared); sweeps per step (mean, max, the steps
    with 1, 2, 3 to 5 and 6 to 8) and the capped steps; mom_err / mom_err_bound on the converged steps (max, mean, the count
    above 1) and on the capped steps, and mom_err_rel; the exit residuals over the tolerance eps_a + eps_r dv; redo and
    flagged; walls; pockets and the leak (the ledger's leak_sum_m3 and leak_max_m3); the air ledger's trace counters
    (trace_no_predecessor, trace_shared_face: 0 at flowmap_stride 1, every step a phase-0 step that traces nothing); the
    median cost per step (total, shell, air, Robin, commit); the shell's contact set at the end of each step (stats.csv:
    pairs_pt, pairs_ee, pairs_ph, the committed attempt's last solve) and the pairs removed and found (removed, hits, summed
    over the step's solves); penetration: the shell's debug sweep (logging.debug_check_penetration: the vertex-triangle pairs
    closer than their offset after each committed step, logged by Stepper::commit as "frame <step>: <n> pairs violate the
    minimum separation", from S7 Task 13 on "frame <step> (step <step>): <n> pairs ..." (both forms are read); stats.csv's
    max_penetration is 0 in a coupled run, see below), and from every frame's surface the
    floor's clearance (the lowest vertex above the floor less its offset) and, for several layers or bodies, the closest
    non-incident vertex-triangle and edge-edge pairs within 1 mm less their pair offset (tool/plane/panel_mesh.near_pairs;
    the bgeo's float32 positions);
  V5: the card's pitch (its chord, from the x- edge to the x+ edge of the mesh, against the horizontal in the x-z plane,
    unwrapped; -10 degrees at t = 0), its roll (the span's tilt) and yaw (the span's horizontal direction) per frame; the
    turning points of the pitch; the centre's path (sheet.csv, every step): the horizontal excursion, the reversals of vx_c,
    the descent speed; the regime:
    "tumble" when the pitch has turned through 180 degrees or more one way, "flutter" when it swings back and forth (two or
    more turning points) while vx_c reverses, else "transient"; APW05's dimensionless moment of inertia I* = sigma_s /
    (rho l) on the chord l and a nominal Reynolds number U l / nu (nu = 1.5e-5 m^2/s; the air here is inviscid); the
    release (V5 and V6(a)): after 10 steps the centre's descent speed over g t against the rigid plate's m / (m + m_a), m_a
    the probe's (the ledger's m_a_trace at step 0);
  V6(a): the landing (the first step with a vertex-plane pair, pairs_ph > 0), the gap (the centre's height above the floor),
    the step the walls vanish (a sheet within half a cell of the floor closes no face), the pockets and the leak; the
    pressure difference across the sheet per frame from the sheet's momentum (J_z = m (dv_z,c + g h) on the steps without a
    floor pair) against the squeeze-film estimate 1/2 rho (v c / (2 g))^2 (c = 0.21 m, v the descent speed, g the gap: S2's
    estimate, aero-s2-measurements.md 5.3); the pressure under the sheet from the air's dumps (p = -rho pc / h, h the frame's
    last step, over the INTERIOR cells between the floor and the sheet within its footprint) less the slab above it, and over
    the frame's estimate; both by the centre's gap in the windows 10 to 6, 6 to 0.55 and 0.55 to 0.4 cells; the
    resolve_warm comparison (v6a_landing against v6a_landing_nowarm): the first step whose sheet.csv rows differ, and over
    the landing (from 5 ms before the first floor pair): sweeps, capped, outer iterations per shell solve, the pairs removed
    and found, the floor pairs, the shell's and the step's time, and the removal and re-find cycle (the steps with removals
    and with finds, the steps from a removal to the next find, the largest vertex speed on the find steps and the others);
  V6(b): the plane's creases per frame (tool/plane/check_creases.py's hinges and angles: each crease's largest |change| from
    its rest angle and its local kink, per 0.1 s window, and the largest change of any crease between two frames: S3
    follow-up F2's one-step collapse would show there), the layers' contact (the pairs per step and the closest pairs per
    frame), self-intersections per frame, the centre's path in the jet; the phases and the 10 ms timeline (pockets, the
    capped share, r_p / dv, sum |J| / h, the pairs), the steps with and without a pocket; the pockets from the dumps
    (dump_pockets) in the plane's frame, classed by the centroid's |y| (keel-keel below 3 mm, keel top 3 to 8 mm,
    wing-flap from 8 mm);
  V6(c): per frame each card's centre and the gaps between neighbouring cards (the difference of their mean heights), the
    first frame a gap exceeds 1 mm and one L_b 5 cell, each card's travel along the jet; the interface vertices per step
    (the ledger's n_interface: the cards the air sees); the runaway (v6c_runaway: the air's growth per step, the cards'
    speed before and after it reaches them, the clock) and the air alone's (v6c_air: the same air without the cards,
    air_run on output/s3/task9/diag/v6c_air_only.json and v6c_air_only_dumps.json: its runaway, and where it runs away,
    from its dumps and the coupled run's).
"""
import argparse
import csv
import json
import math
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "tool" / "plane"))
import gen_aero_scenes as gen  # noqa: E402  (the scenes, the meshes and their numbers: one source)

AERO_RUN = ROOT / "build" / "win-release-double" / "Release" / "aero_run.exe"
CONFIG = ROOT / "app" / "config" / "aero"
OUT = ROOT / "output" / "s3"
TASK_DIR = OUT / "task9"
WAITS_LOG = TASK_DIR / "waits.log"
HOLD_FILE = TASK_DIR / "HOLD"         # while it exists, run starts nothing (the controller's hold)
RUN_ORDER = ["v6a_landing", "v6a_landing_nowarm", "v6b_folded_jet", "v6c_stack", "v5_card_1p6", "v5_card_1", "v5_card_2p5"]
OTHER = ("aero_run", "cs_run", "air_run", "test_air", "test_couple")   # the simulation processes of the GPU rule
G = 9.81
RHO = 1.2
NU_AIR = 1.5e-5
EPS_A, EPS_R = 1e-6, 1e-2
NEAR_RADIUS = 1e-3           # m: the per-frame closest-pair search


# ------------------------------------------------------------------------------------------------------------- the GPU rule

def other_processes(exclude=()):
    """[(image name, pid)] of the simulation processes running now (tasklist), other than the pids in exclude."""
    try:
        text = subprocess.run(["tasklist", "/FO", "CSV", "/NH"], capture_output=True, text=True, timeout=60).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    out = []
    for row in csv.reader(text.splitlines()):
        if len(row) < 2 or not row[1].isdigit():
            continue
        if row[0].lower().startswith(OTHER) and int(row[1]) not in exclude:
            out.append((row[0], int(row[1])))
    return out


def gpu_state():
    try:
        return subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader"],
                              capture_output=True, text=True, timeout=60).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return "?"


def log_wait(text):
    TASK_DIR.mkdir(parents=True, exist_ok=True)
    line = f"{datetime.now().isoformat(timespec='seconds')}  {text}"
    with open(WAITS_LOG, "a") as f:
        f.write(line + "\n")
    print(line, flush=True)


def wait_for_gpu(label, poll_s, wait_h):
    """Wait while another simulation process runs, or while the hold file output/s3/task9/HOLD exists (the controller's hold:
    nothing of this task starts until it is removed); returns (seconds waited, [the processes seen]) or None after wait_h."""
    t0 = time.time()
    seen = set()
    while True:
        if HOLD_FILE.exists():
            if time.time() - t0 > wait_h * 3600:
                log_wait(f"{label}: still held after {wait_h:g} h ({HOLD_FILE.relative_to(ROOT).as_posix()}): stopping")
                return None
            log_wait(f"{label}: held ({HOLD_FILE.relative_to(ROOT).as_posix()} exists); next look in {poll_s} s")
            seen.add("hold file")
            time.sleep(poll_s)
            continue
        procs = other_processes()
        if not procs:
            waited = time.time() - t0
            if seen:
                log_wait(f"{label}: the GPU is free after {waited / 60:.1f} min ({gpu_state()})")
            return waited, sorted(seen)
        seen.update(f"{n} {p}" for n, p in procs)
        if time.time() - t0 > wait_h * 3600:
            log_wait(f"{label}: still busy after {wait_h:g} h ({', '.join(f'{n} {p}' for n, p in procs)}): stopping")
            return None
        log_wait(f"{label}: waiting for {', '.join(f'{n} {p}' for n, p in procs)} ({gpu_state()}); next poll in "
                 f"{poll_s} s")
        time.sleep(poll_s)


# ---------------------------------------------------------------------------------------------------------------- the runs

def scene_of(name):
    path = CONFIG / f"{name}.json"
    with open(path) as f:
        return path, json.load(f)


def run_dir(name):
    _, sc = scene_of(name)
    return OUT / sc["simulation"]["output_dir"][len("s3/"):]


def run_one(scene_path, out_dir, label, args, output_arg=None):
    if (out_dir / "run.json").exists() and not args.force:
        print(f"{label}: kept (run.json exists)")
        return 0
    waited = wait_for_gpu(label, args.poll_s, args.wait_h)
    if waited is None:
        return 3
    out_dir.mkdir(parents=True, exist_ok=True)
    cmd = [str(AERO_RUN), str(scene_path)]
    if args.frames:
        cmd += ["--frames", str(args.frames)]
    if output_arg:
        cmd += ["--output", output_arg]
    start = datetime.now().isoformat(timespec="seconds")
    gpu_before = gpu_state()
    t0 = time.time()
    shared = set()
    with open(out_dir / "aero_run.log", "w") as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=str(ROOT))
        while proc.poll() is None:
            shared.update(f"{n} {p}" for n, p in other_processes(exclude=(proc.pid,)))
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                pass
    wall = time.time() - t0
    info = {"command": " ".join(cmd), "exit_code": proc.returncode, "wall_s": wall, "start": start,
            "end": datetime.now().isoformat(timespec="seconds"), "gpu_before": gpu_before,
            "waited_s": waited[0], "waited_for": waited[1], "shared_with": sorted(shared)}
    (out_dir / "run.json").write_text(json.dumps(info, indent=2) + "\n")
    print(f"{label}: exit {proc.returncode}, {wall:.0f} s{' (shared with ' + ', '.join(sorted(shared)) + ')' if shared else ''}",
          flush=True)
    return proc.returncode


def cmd_run(args):
    if args.scene:
        if not args.out:
            sys.exit("aero_v6: --scene needs --out DIR (below output/s3)")
        return run_one(Path(args.scene).resolve(), OUT / args.out, args.out, args, output_arg="s3/" + args.out)
    names = args.names or RUN_ORDER
    for name in names:
        if not (CONFIG / f"{name}.json").exists():
            sys.exit(f"aero_v6: no scene app/config/aero/{name}.json")
    rc = 0
    ran = False
    for name in names:
        if ran and args.grace_s > 0 and not (run_dir(name) / "run.json").exists():
            # after a run of ours, give the other streams' pollers (S4's every 10 minutes) a look at the free GPU before
            # this task takes it again: a run that ends and the next that starts at once would win every race
            log_wait(f"{name}: a grace of {args.grace_s} s after the previous run before the GPU check")
            time.sleep(args.grace_s)
        before = (run_dir(name) / "run.json").exists()
        rc = run_one(CONFIG / f"{name}.json", run_dir(name), name, args) or rc
        ran = ran or (not before and (run_dir(name) / "run.json").exists())
        if rc == 3:
            return 3
    return rc


# ------------------------------------------------------------------------------------------------------------- reading

def read_csv(path):
    """{column: np.array} of a CSV written by cs::CsvWriter or the air's ledger ('#' lines skipped, a row of names first)."""
    names, rows = None, []
    with open(path, newline="") as f:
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


VIOLATION = re.compile(r"frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation")
FRAME_LINE = re.compile(r"\[info\] frame +(\d+) +t ([0-9.]+) +steps +(\d+) +sweeps mean ([0-9.]+) max (\d+) +capped (\d+) +"
                        r"flagged (\d+) +redo (\d+) +walls (\d+) +([0-9.]+) ms")


def read_log(path):
    """The shell's debug sweep's violations [(step, pairs)] and the runner's frame lines [(frame, steps, ms)]."""
    viol, frames = [], []
    if not path.exists():
        return viol, frames
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = VIOLATION.search(line)
            if m:
                viol.append((int(m.group(1)), int(m.group(2))))
            m = FRAME_LINE.search(line)
            if m:
                frames.append((int(m.group(1)), int(m.group(3)), float(m.group(10))))
    return viol, frames


class Run:
    """A kept run: its scene, ledger, shell stats, sheet record, air ledger, log and run.json."""

    def __init__(self, name, directory=None):
        self.name = name
        self.dir = Path(directory) if directory else run_dir(name)
        cfg_path = self.dir / "resolved_config.json"
        self.scene = scene_of(name)[1] if (CONFIG / f"{name}.json").exists() else json.loads(cfg_path.read_text())
        self.L = read_csv(self.dir / "ledger.csv")
        self.S = read_csv(self.dir / "stats.csv")
        sh = read_csv(self.dir / "sheet.csv")
        self.SH = {k: v[1:] for k, v in sh.items()}            # after every step
        self.SH0 = {k: v[0] for k, v in sh.items()}            # step -1, the initial state
        self.A = read_csv(self.dir / "air_ledger.csv") if (self.dir / "air_ledger.csv").exists() else None
        self.violations, self.frame_lines = read_log(self.dir / "aero_run.log")
        rj = self.dir / "run.json"
        self.info = json.loads(rj.read_text()) if rj.exists() else {}
        self.n = len(self.L["step"])
        self.t_end = float(self.L["t"][-1] + self.L["h"][-1]) if self.n else 0.0

    def frames(self):
        from bgeo import frames as bgeo_frames
        return bgeo_frames(str(self.dir))

    def frame(self, f):
        from bgeo import read_frame
        return read_frame(str(self.dir), f)[0]


# ------------------------------------------------------------------------------------------------------------ statistics

def med(x):
    return float(np.median(x)) if len(x) else float("nan")


def window(run, t0=None, t1=None):
    """The steps whose start lies in [t0, t1)."""
    t = run.L["t"]
    sel = np.ones(run.n, bool)
    if t0 is not None:
        sel &= t >= t0 - 1e-12
    if t1 is not None:
        sel &= t < t1 - 1e-12
    return sel


def coupling_stats(run, sel=None):
    L = run.L
    sel = np.ones(run.n, bool) if sel is None else sel
    sw = L["sweeps"][sel]
    capped = L["capped"][sel] > 0
    bound = L["mom_err_bound"][sel]
    err = L["mom_err"][sel]
    conv = ~capped & (bound > 0)
    ratio = np.where(bound > 0, err / np.where(bound > 0, bound, 1), np.nan)
    tol = EPS_A + EPS_R * L["dv"][sel]
    res = np.maximum(L["r_p"][sel], L["r_d"][sel]) / tol
    return {
        "steps": int(sel.sum()),
        "sweeps_mean": float(sw.mean()) if len(sw) else float("nan"),
        "sweeps_max": int(sw.max()) if len(sw) else 0,
        "sweeps_hist": [int((sw == 1).sum()), int((sw == 2).sum()), int(((sw >= 3) & (sw <= 5)).sum()), int((sw >= 6).sum())],
        "capped": int(capped.sum()),
        "mom_ratio_conv_max": float(np.nanmax(ratio[conv])) if conv.any() else float("nan"),
        "mom_ratio_conv_mean": float(np.nanmean(ratio[conv])) if conv.any() else float("nan"),
        "mom_ratio_conv_above_1": int((ratio[conv] > 1).sum()) if conv.any() else 0,
        "mom_ratio_capped_max": float(np.nanmax(ratio[capped])) if capped.any() else float("nan"),
        "mom_rel_capped_max": float(L["mom_err_rel"][sel][capped].max()) if capped.any() else float("nan"),
        "mom_err_max": float(err.max()) if len(err) else float("nan"),
        "res_median": med(res),
        "res_max_conv": float(res[~capped].max()) if (~capped).any() else float("nan"),
        "redo": int(L["redo"][sel].sum()),
        "flagged": int(L["flagged"][sel].sum()),
        "wall_move_max": float(L["wall_move_cells"][sel].max()) if sel.any() else float("nan"),
        "walls_min": int(L["n_walls"][sel].min()) if sel.any() else 0,
        "walls_max": int(L["n_walls"][sel].max()) if sel.any() else 0,
        "interface_min": int(L["n_interface"][sel].min()) if sel.any() else 0,
        "interface_max": int(L["n_interface"][sel].max()) if sel.any() else 0,
        "pockets_max": int(L["n_pockets"][sel].max()) if sel.any() else 0,
        "pocket_steps": int((L["n_pockets"][sel] > 0).sum()),
        "leak_sum_max": float(L["leak_sum_m3"][sel].max()) if sel.any() else 0.0,
        "leak_max_max": float(L["leak_max_m3"][sel].max()) if sel.any() else 0.0,
        "poisson_mean": float(L["poisson_iters_mean"][sel].mean()) if sel.any() else float("nan"),
        "commit_iters_mean": float(L["commit_iters"][sel].mean()) if sel.any() else float("nan"),
        "ms_total": med(L["total_ms"][sel]), "ms_shell": med(L["shell_ms"][sel]), "ms_air": med(L["air_ms"][sel]),
        "ms_robin": med(L["robin_ms"][sel]), "ms_commit": med(L["commit_ms"][sel]),
        "ms_total_mean": float(L["total_ms"][sel].mean()) if sel.any() else float("nan"),
        "outer_per_solve": float((L["shell_outer_iters"][sel] / np.maximum(L["shell_solves"][sel], 1)).mean())
        if sel.any() else float("nan"),
    }


def shell_stats(run, sel=None):
    S = run.S
    sel = np.ones(run.n, bool) if sel is None else sel
    pt, ee, ph = S["pairs_pt"][sel], S["pairs_ee"][sel], S["pairs_ph"][sel]
    return {"pairs_pt_max": int(pt.max()) if len(pt) else 0, "pairs_ee_max": int(ee.max()) if len(ee) else 0,
            "pairs_ph_max": int(ph.max()) if len(ph) else 0,
            "steps_with_pairs": int(((pt + ee + ph) > 0).sum()),
            "steps_with_self_pairs": int(((pt + ee) > 0).sum()),
            "removed": int(S["removed"][sel].sum()), "hits": int(S["hits"][sel].sum()), "kept": int(S["kept"][sel].sum()),
            "outer_iters": int(S["outer_iters"][sel].sum()), "pcg_iters": int(S["pcg_iters_total"][sel].sum()),
            "max_penetration_column": float(S["max_penetration"][sel].max()) if len(pt) else 0.0}


def air_stats(run):
    A = run.A
    if A is None:
        return {}
    zero = np.zeros(1)
    return {"trace_no_predecessor_sum": int(A.get("trace_no_predecessor", zero).sum()) if "trace_no_predecessor" in A else None,
            "trace_shared_face_sum": int(A.get("trace_shared_face", zero).sum()) if "trace_shared_face" in A else None,
            "phases": sorted(set(int(p) for p in A["phase"])),
            "leaf_cells_max": int(A["n_leaf_cells"].max()), "particles_max": int(A["n_particles"].max()),
            "max_speed_max": float(A["max_speed"].max())}


def run_summary(run):
    c = coupling_stats(run)
    s = shell_stats(run)
    v = run.violations
    out = {"name": run.name, "steps": run.n, "t_end": run.t_end, "exit": run.info.get("exit_code"),
           "wall_s": run.info.get("wall_s"), "shared_with": run.info.get("shared_with", []),
           "waited_s": run.info.get("waited_s"), "coupling": c, "shell": s, "air": air_stats(run),
           "violations": {"steps": len(v), "pairs_max": max((p for _, p in v), default=0),
                          "first": v[0] if v else None}}
    if run.info.get("wall_s") and run.t_end > 0:
        out["wall_h_per_sim_s"] = run.info["wall_s"] / 3600.0 / run.t_end
    return out


# ------------------------------------------------------------------------------------------------------------ geometry

def body_ranges(run):
    """[(name, first vertex, count)] of the scene's cloth bodies in the bgeo's numbering (every vertex here is free)."""
    out, first = [], 0
    for b in run.scene["bodies"]:
        mesh = Path(b["file"]).name
        if mesh in gen.MESHES:
            lx, ly, nx, ny = gen.MESHES[mesh]
            n = (nx + 1) * (ny + 1)
        else:
            with open(ROOT / b["file"]) as f:
                n = sum(1 for line in f if line.startswith("v "))
        out.append((b["name"], first, n))
        first += n
    return out


def floor_clearance(run, frames=None):
    """[(frame, min over vertices of z - plane - the body's offset)] against the scene's floor plane."""
    planes = run.scene.get("planes", [])
    if not planes:
        return []
    zp = float(planes[0]["point"][2])
    offs = []
    for (_, first, n), b in zip(body_ranges(run), run.scene["bodies"]):
        offs.append(np.full(n, float(b["thickness"])))
    off = np.concatenate(offs)
    out = []
    for f in (frames if frames is not None else run.frames()):
        P = run.frame(f)
        out.append((f, float((P[:len(off), 2] - zp - off).min())))
    return out


def tris_of(run):
    """The bodies' triangles in the bgeo's numbering (the bgeo's own topology; the colliders none here)."""
    from bgeo import read_frame
    _, T = read_frame(str(run.dir), 0)
    return T


def closest_pairs(run, frames, pair_offset):
    """[(frame, min vertex-triangle distance - xi, min edge-edge distance - xi, pairs within xi)] over the non-incident pairs
    within NEAR_RADIUS (tool/plane/panel_mesh.near_pairs on the frame's surface)."""
    import panel_mesh as pm
    T = tris_of(run)
    out = []
    for f in frames:
        P = run.frame(f)
        (v, t, dvt), (ea, eb, dee) = pm.near_pairs(P, T, NEAR_RADIUS)
        out.append((f, float(dvt.min()) - pair_offset if len(dvt) else float("nan"),
                    float(dee.min()) - pair_offset if len(dee) else float("nan"),
                    int((dvt < pair_offset).sum() + (dee < pair_offset).sum())))
    return out


# ----------------------------------------------------------------------------------------------------------------- V5

def turning_points(t, y, hyst):
    """The extrema of y(t) between which it moves by more than hyst: [(t, y)] in order (a hysteresis: a wiggle smaller than
    hyst is no turn)."""
    turns = []
    direction, lo, hi, ext = 0, 0, 0, 0
    for i in range(1, len(y)):
        if direction == 0:
            lo = i if y[i] < y[lo] else lo
            hi = i if y[i] > y[hi] else hi
            if y[hi] - y[lo] > hyst:
                direction = 1 if hi > lo else -1         # the later extreme sets the direction
                ext = hi if direction == 1 else lo
        elif direction == 1:
            if y[i] > y[ext]:
                ext = i
            elif y[ext] - y[i] > hyst:
                turns.append((float(t[ext]), float(y[ext])))
                direction, ext = -1, i
        else:
            if y[i] < y[ext]:
                ext = i
            elif y[i] - y[ext] > hyst:
                turns.append((float(t[ext]), float(y[ext])))
                direction, ext = 1, i
    return turns


def release(run, mass, steps=10):
    """The release from rest: after `steps` steps (sheet.csv's row then) the centre's descent speed over the vacuum's g t,
    against the rigid plate's m / (m + m_a) with the probe's added mass (the ledger's m_a_trace at step 0)."""
    SH = run.SH
    k = steps - 1
    ratio = float(-SH["vz_c"][k] / (G * SH["t"][k]))
    m_a = float(run.L["m_a_trace"][0])
    rigid = mass / (mass + m_a)
    return {"steps": steps, "t": float(SH["t"][k]), "ratio": ratio, "mass": mass, "m_a": m_a, "m_a_over_m": m_a / mass,
            "rigid": rigid, "over_rigid": ratio / rigid - 1}


def v5(run):
    tag = run.name[len("v5_card_"):]
    span = next(s for t, s, _ in gen.V5_CARDS if t == tag)
    mesh = next(m for t, _, m in gen.V5_CARDS if t == tag)
    lx, ly, nx, ny = gen.MESHES[mesh]
    m = ny + 1
    idx = np.arange((nx + 1) * m).reshape(nx + 1, m)
    fr = run.frames()
    dt = float(run.scene["simulation"]["dt"])
    pitch, roll, yaw, ts = [], [], [], []
    for f in fr:
        P = run.frame(f)[:(nx + 1) * m]
        chord = P[idx[-1]].mean(0) - P[idx[0]].mean(0)
        sp = P[idx[:, -1]].mean(0) - P[idx[:, 0]].mean(0)
        pitch.append(math.degrees(math.atan2(chord[2], chord[0])))
        # the yaw from the span's horizontal direction (the chord's is undefined while the chord passes the vertical)
        yaw.append(math.degrees(math.atan2(sp[0], sp[1])))
        roll.append(math.degrees(math.atan2(sp[2], math.hypot(sp[0], sp[1]))))
        ts.append(f * dt)
    pitch = np.degrees(np.unwrap(np.radians(pitch)))
    ts = np.array(ts)
    turns = turning_points(ts, pitch, 2.0)
    SH = run.SH
    t = SH["t"]
    vx = SH["vx_c"]
    # reversals of the drift: sign changes of vx_c among the steps where |vx_c| > 1 cm/s
    sgn = np.sign(vx[np.abs(vx) > 0.01])
    reversals = int((np.diff(sgn) != 0).sum()) if len(sgn) > 1 else 0
    last = t >= t[-1] - 0.1
    U = float(-SH["vz_c"][last].mean())
    turned = float(pitch.max() - pitch.min())
    net = float(pitch[-1] - pitch[0])
    if abs(net) >= 180.0:
        regime = "tumble"
    elif len(turns) >= 2 and reversals >= 1:
        regime = "flutter"
    else:
        regime = "transient"
    sigma = gen.SIGMA_CARD / 1000.0
    return {
        "aspect": span / gen.CARD_CHORD, "span_m": span, "frames": len(fr), "release": release(run, sigma * lx * ly),
        "pitch_deg": [float(x) for x in pitch], "roll_deg": [float(x) for x in roll], "yaw_deg": [float(x) for x in yaw],
        "t": [float(x) for x in ts],
        "pitch_start": float(pitch[0]), "pitch_end": float(pitch[-1]), "pitch_min": float(pitch.min()),
        "pitch_max": float(pitch.max()), "pitch_net": net, "pitch_range": turned, "turns": turns,
        "roll_max_abs": float(np.abs(roll).max()), "yaw_max_abs": float(np.abs(yaw).max()),
        "x_range": [float(SH["x_c"].min()), float(SH["x_c"].max())], "x_end": float(SH["x_c"][-1]),
        "x_start": float(run.SH0["x_c"]), "y_drift": float(SH["y_c"][-1] - run.SH0["y_c"]),
        "fall": float(run.SH0["z_c"] - SH["z_c"][-1]), "vx_reversals": reversals,
        "vx_range": [float(vx.min()), float(vx.max())], "descent_last_0p1s": U,
        "speed_max": float(SH["speed_max"].max()),
        "I_star": sigma / (RHO * gen.CARD_CHORD), "Re_nominal": U * gen.CARD_CHORD / NU_AIR, "regime": regime,
    }


# ----------------------------------------------------------------------------------------------------------------- V6(a)

def v6a(run):
    floor = gen.FLOOR_Z
    lx, ly, nx, ny = gen.MESHES["a4_flat.obj"]
    area = lx * ly
    mat = run.scene["materials"]["paper"]
    mass = mat["density"] * mat["thickness"] * area
    L, S, SH = run.L, run.S, run.SH
    t, h = L["t"], L["h"]
    gap = SH["z_c"] - floor                                   # after each step
    ph = S["pairs_ph"]
    land = int(np.argmax(ph > 0)) if (ph > 0).any() else None
    walls_gone = int(np.argmax(L["n_walls"] == 0)) if (L["n_walls"] == 0).any() else None
    # the air's impulse from the sheet's momentum on the steps without a floor pair: J_z = m (v_z(n+1) - v_z(n)) + m g h
    vz = np.r_[run.SH0["vz_c"], SH["vz_c"]]
    Jz = mass * (vz[1:] - vz[:-1]) + mass * G * h
    free = ph == 0
    dt = float(run.scene["simulation"]["dt"])
    frame_of = np.floor((t + 0.5 * h) / dt + 1e-9).astype(int)
    per_frame = []
    for f in sorted(set(frame_of)):
        sel = (frame_of == f) & free & (L["n_walls"] > 0)
        if not sel.any():
            continue
        g_mid = float(np.mean(gap[sel]))
        v_mid = float(-np.mean(SH["vz_c"][sel]))
        dp = float(Jz[sel].sum() / (h[sel].sum() * area))
        est = 0.5 * RHO * (v_mid * ly / (2 * g_mid)) ** 2 if g_mid > 0 else float("nan")
        per_frame.append({"frame": int(f), "t": float((f + 0.5) * dt), "gap_cells": g_mid / gen.DX_B, "v": v_mid, "dp_J": dp,
                          "squeeze": est, "ratio": dp / est if est > 0 else float("nan"),
                          "walls": int(np.median(L["n_walls"][sel])), "pockets": int(L["n_pockets"][sel].max())})
    out = {"mass": mass, "area": area, "steps": run.n, "per_frame": per_frame, "release": release(run, mass),
           "landing_step": land, "landing_t": float(t[land] + h[land]) if land is not None else None,
           "landing_gap_mm": float(gap[land] * 1e3) if land is not None else None,
           "walls_gone_step": walls_gone,
           "walls_gone_t": float(t[walls_gone]) if walls_gone is not None else None,
           "walls_gone_gap_cells": float(gap[walls_gone - 1] / gen.DX_B) if walls_gone else None,
           "vz_before_landing": float(SH["vz_c"][land - 1]) if land else None,
           "vz_max_up_after": float(SH["vz_c"][land:].max()) if land is not None else None,
           "speed_max_end": float(SH["speed_max"][-1]), "z_end_mm": float(gap[-1] * 1e3),
           "pockets_max": int(L["n_pockets"].max()), "pocket_steps": int((L["n_pockets"] > 0).sum()),
           "leak_sum_max": float(L["leak_sum_m3"].max()), "leak_max_max": float(L["leak_max_m3"].max()),
           "ph_pairs_max": int(ph.max())}
    return out


def v6a_dumps(run, every=1):
    """The pressure under the sheet per dump: p = -rho pc / h (h the frame's last step), the mean over the INTERIOR cells
    whose centre lies within the sheet's footprint between the floor and the sheet (its height there from the frame's
    surface), less the mean over the slab above it as thick as the gap (two cells at least)."""
    from air_v3 import Cells, INTERIOR
    from scipy.interpolate import LinearNDInterpolator
    floor = gen.FLOOR_Z
    L = run.L
    ends = L["t"] + L["h"]
    dt = float(run.scene["simulation"]["dt"])
    out = []
    fr = sorted(int(p.stem[5:]) for p in run.dir.glob("fluid*.airdump") if p.stem[5:].isdigit())
    for f in fr[::every]:
        if f == 0:
            continue
        te = f * dt
        i = int(np.argmin(np.abs(ends - te)))
        if abs(ends[i] - te) > 1e-9:
            continue
        P = run.frame(f)
        zfun = LinearNDInterpolator(P[:, :2], P[:, 2])
        cells = Cells(run.dir / f"fluid{f:04d}.airdump")
        ctr = cells.centre
        interior = cells.type == INTERIOR
        zs = zfun(ctr[:, 0], ctr[:, 1])
        inside = interior & np.isfinite(zs)
        g = float(np.nanmean(P[:, 2]) - floor)
        under = inside & (ctr[:, 2] > floor) & (ctr[:, 2] < zs)
        above = inside & (ctr[:, 2] > zs) & (ctr[:, 2] < zs + max(g, 2 * gen.DX_B))
        p = -RHO * cells.ch["pc"] / L["h"][i]
        row = {"frame": f, "t": te, "gap_cells": g / gen.DX_B, "under": int(under.sum()), "above": int(above.sum())}
        if under.any() and above.any():
            row.update(p_under=float(p[under].mean()), p_above=float(p[above].mean()),
                       dp=float(p[under].mean() - p[above].mean()))
        out.append(row)
    return out


def squeeze_windows(per_frame, dumps, bands=((10, 6), (6, 0.55), (0.55, 0.4))):
    """V6(a)'s squeeze film by the centre's gap: per band of cells [hi, lo) the frames of v6a's per-frame rows in it, their
    gap, the pressure difference from the momentum, the estimate and their ratio (min, max, median), and the dumps' dp and
    dp / estimate (the ratio set in the report's dumps table) of the same frames."""
    out = []
    for hi, lo in bands:
        rows = [r for r in per_frame if lo <= r["gap_cells"] < hi]
        if not rows:
            continue
        fr = {r["frame"] for r in rows}
        ds = [x for x in dumps if x["frame"] in fr and "dp" in x]

        def rng(v):
            v = [x for x in v if x == x]
            return [min(v), max(v), float(np.median(v))] if v else [float("nan")] * 3
        out.append({"band": [hi, lo], "frames": [rows[0]["frame"], rows[-1]["frame"]],
                    "gap": [rows[0]["gap_cells"], rows[-1]["gap_cells"]], "dp_J": rng([r["dp_J"] for r in rows]),
                    "squeeze": rng([r["squeeze"] for r in rows]), "ratio": rng([r["ratio"] for r in rows]),
                    "dump_dp": rng([x["dp"] for x in ds]), "dump_ratio": rng([x.get("ratio", float("nan")) for x in ds])})
    return out


def compare_warm(warm, cold):
    """The resolve_warm pair: the first step whose sheet.csv rows differ, and per run over the landing."""
    n = min(warm.n, cold.n)
    keys = ["x_c", "y_c", "z_c", "vx_c", "vy_c", "vz_c"]
    diff = None
    for i in range(n):
        if any(warm.SH[k][i] != cold.SH[k][i] for k in keys):
            diff = i
            break
    lw = v6a(warm)["landing_step"]
    out = {"first_differing_step": diff,
           "first_differing_t": float(warm.L["t"][diff]) if diff is not None else None,
           "landing_step_warm": lw, "landing_step_cold": v6a(cold)["landing_step"]}
    if lw is not None:
        t0 = float(warm.L["t"][lw]) - 0.005
        for tag, r in (("warm", warm), ("cold", cold)):
            sel = window(r, t0)
            c = coupling_stats(r, sel)
            s = shell_stats(r, sel)
            # the remove and re-find cycle: steps with removals and with CCD finds, the gap from a removal to the next find,
            # and the largest vertex speed on the find steps (the push to the offset plus d_hat) against the others
            idx = np.flatnonzero(sel)
            rem, hit = r.S["removed"][idx] > 0, r.S["hits"][idx] > 0
            hit_steps = idx[hit]
            gaps = [int(hit_steps[hit_steps > k][0] - k) for k in idx[rem] if (hit_steps > k).any()]
            sp = r.SH["speed_max"][idx]
            cycle = {"steps_with_removals": int(rem.sum()), "steps_with_finds": int(hit.sum()),
                     "gap_median": float(np.median(gaps)) if gaps else float("nan"),
                     "speed_on_finds": float(np.median(sp[hit])) if hit.any() else float("nan"),
                     "speed_otherwise": float(np.median(sp[~hit])) if (~hit).any() else float("nan")}
            out[tag] = {"steps": c["steps"], "sweeps_mean": c["sweeps_mean"], "sweeps_max": c["sweeps_max"], "cycle": cycle,
                        "capped": c["capped"], "outer_per_solve": c["outer_per_solve"],
                        "outer_iters": s["outer_iters"], "pcg_iters": s["pcg_iters"], "removed": s["removed"],
                        "hits": s["hits"], "ph_mean": float(r.S["pairs_ph"][sel].mean()), "ph_max": s["pairs_ph_max"],
                        "ms_shell": c["ms_shell"], "ms_total": c["ms_total"],
                        "shell_ms_sum_s": float(r.L["shell_ms"][sel].sum() / 1e3),
                        "total_ms_sum_s": float(r.L["total_ms"][sel].sum() / 1e3),
                        "mom_ratio_conv_max": c["mom_ratio_conv_max"]}
    m = min(warm.n, cold.n) - 1
    out["end_dx_c"] = float(math.dist([warm.SH[k][m] for k in keys[:3]], [cold.SH[k][m] for k in keys[:3]]))
    out["end_dv_c"] = float(math.dist([warm.SH[k][m] for k in keys[3:]], [cold.SH[k][m] for k in keys[3:]]))
    return out


# ----------------------------------------------------------------------------------------------------------------- V6(b)

def v6b(run, windows=((0.0, 0.1), (0.1, 0.2), (0.2, 0.3), (0.3, 0.4), (0.4, 0.5))):
    import check_creases as cc
    import panel_mesh as pm
    V, F, rec = cc.load_plane()
    n = len(V)
    creases, interior = cc.crease_hinges(F, rec)
    rest = {k: np.degrees(pm.hinge_angles(V, H)) for k, H in creases.items()}
    fr = run.frames()
    dt = float(run.scene["simulation"]["dt"])
    change = {k: [] for k in creases}
    kink = {k: [] for k in creases}
    signed = {k: [] for k in creases}
    inter = []
    selfx = []
    for f in fr:
        X = run.frame(f)[:n]
        for k, H in creases.items():
            ch = cc.wrap_deg(np.degrees(pm.hinge_angles(X, H)) - rest[k])
            mx, kk = cc.crease_change(ch)
            change[k].append(mx)
            kink[k].append(kk)
            signed[k].append(ch)
        inter.append(max(float(np.abs(np.degrees(pm.hinge_angles(X, H))).max()) if len(H) else 0.0
                         for H in interior.values()))
        selfx.append(len(pm.self_intersections(X, F, np.arange(len(F)))))
    ts = np.array(fr) * dt
    per_window = []
    for t0, t1 in windows:
        sel = np.flatnonzero((ts >= t0 - 1e-9) & (ts <= t1 + 1e-9))
        if not len(sel):
            continue
        worst = max(creases, key=lambda k: max(change[k][i] for i in sel))
        wk = max(creases, key=lambda k: max(kink[k][i] for i in sel))
        per_window.append({"t0": t0, "t1": t1, "worst_crease": worst,
                           "max_abs_change_deg": float(max(change[worst][i] for i in sel)),
                           "worst_kink_crease": wk, "kink_deg": float(max(kink[wk][i] for i in sel)),
                           "creases": {k: float(max(change[k][i] for i in sel)) for k in creases}})
    # the largest change of a hinge's angle between two frames (a one-step collapse, S3 follow-up F2, would show here)
    jump = {}
    for k in creases:
        a = np.array(signed[k])                               # frames x hinges
        d = np.abs(cc.wrap_deg(np.diff(a, axis=0))) if len(a) > 1 else np.zeros((0, a.shape[1]))
        if d.size:
            i, j = np.unravel_index(int(np.argmax(d)), d.shape)
            jump[k] = {"deg": float(d[i, j]), "between_frames": [int(fr[i]), int(fr[i + 1])]}
    worst_jump = max(jump, key=lambda k: jump[k]["deg"]) if jump else None
    return {"frames": len(fr), "per_window": per_window,
            "crease_last": {k: float(change[k][-1]) for k in creases},
            "crease_max": {k: float(max(change[k])) for k in creases},
            "frame_jump": jump, "worst_jump_crease": worst_jump,
            "interior_dihedral_max_deg": float(max(inter)), "self_intersections_max": int(max(selfx)),
            "rest_deg": {k: float(np.median(np.abs(rest[k]))) for k in creases}}


def timeline(run, width=0.01):
    """Per window of `width` s: the steps; n_pockets (mean, max); the capped share; sweeps (mean); r_p / dv (median, max: the
    exit residual against the step's velocity scale); the force sum_f |J_c,f| / h (N: J_norm / h, median and max); the contact
    pairs at the step's end (pairs_pt + pairs_ee: the layers' or the bodies' contact; pairs_ph: the floor; max); the steps of the
    first pocket, the first self or body pair and the first capped step (S4's round-1 finding in the teaser: pockets sealed between
    the plane's layers once they touched, the force 45-60 N, every step capped)."""
    L, S = run.L, run.S
    t = L["t"]
    ratio = L["r_p"] / np.where(L["dv"] > 0, L["dv"], np.nan)
    force = L["J_norm"] / L["h"]
    pairs = S["pairs_pt"] + S["pairs_ee"]
    rows = []
    for k in range(int(math.ceil(run.t_end / width - 1e-9))):
        sel = (t >= k * width - 1e-12) & (t < (k + 1) * width - 1e-12)
        if not sel.any():
            continue
        rows.append({"t0": k * width, "t1": (k + 1) * width, "steps": int(sel.sum()),
                     "pockets_mean": float(L["n_pockets"][sel].mean()), "pockets_max": int(L["n_pockets"][sel].max()),
                     "capped_share": float((L["capped"][sel] > 0).mean()), "sweeps_mean": float(L["sweeps"][sel].mean()),
                     "rp_dv_median": float(np.nanmedian(ratio[sel])), "rp_dv_max": float(np.nanmax(ratio[sel])),
                     "force_median": float(np.median(force[sel])), "force_max": float(force[sel].max()),
                     "pairs_max": int(pairs[sel].max()), "ph_max": int(S["pairs_ph"][sel].max()),
                     "walls_median": float(np.median(L["n_walls"][sel])), "leak_max": float(L["leak_max_m3"][sel].max())})

    def first(cond):
        i = np.flatnonzero(cond)
        return (int(i[0]), float(t[i[0]])) if len(i) else None

    return {"windows": rows, "first_pocket": first(L["n_pockets"] > 0), "first_pair": first(pairs > 0),
            "first_capped": first(L["capped"] > 0), "pocket_steps": int((L["n_pockets"] > 0).sum()),
            "pockets_max": int(L["n_pockets"].max()), "capped_share": float((L["capped"] > 0).mean()),
            "force_max": float(force.max()), "pair_steps": int((pairs > 0).sum()), "pairs_max": int(pairs.max())}


def print_timeline(d, every=1):
    print(f"first pocket {d['first_pocket']}, first self or body pair {d['first_pair']}, first capped step {d['first_capped']} "
          f"((step, t)); pockets on {d['pocket_steps']} steps (at most {d['pockets_max']}); capped share {d['capped_share']:.3f}; "
          f"sum |J| / h at most {d['force_max']:.4g} N; pairs on {d['pair_steps']} steps (at most {d['pairs_max']})")
    print("| t (s) | steps | pockets: mean, max | capped share | sweeps | r_p / dv: median, max | sum \\|J\\| / h (N): median, max | "
          "pairs pt+ee, ph (max) | walls (median) | leak max (m^3) |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for i, w in enumerate(d["windows"]):
        if i % every and w["pockets_max"] == 0 and w["pairs_max"] == 0:
            continue
        print(f"| {w['t0']:.3f} to {w['t1']:.3f} | {w['steps']} | {w['pockets_mean']:.2f}, {w['pockets_max']} | {w['capped_share']:.3f} | "
              f"{w['sweeps_mean']:.2f} | {w['rp_dv_median']:.3g}, {w['rp_dv_max']:.3g} | {w['force_median']:.4g}, "
              f"{w['force_max']:.4g} | {w['pairs_max']}, {w['ph_max']} | {w['walls_median']:.0f} | {w['leak_max']:.3g} |")


def dump_pockets(path, fine_level=gen.FINE_LEVEL):
    """The sealed pockets of a dump, found again from its cells: the INTERIOR leaf cells of fine_level joined across their
    faces that carry no wall bit (a wall separates; the walls lie between leaf cells of fine_level), a component open when one of
    its cells has a face without a wall to a cell that is not a fine leaf (a coarser leaf: the far field) or to a DIRICHLET cell,
    closed by NEUMANN cells (solids, the floor). Returns [{cells, volume (m^3), centroid (m)}] of the components that are not
    open, the largest first (S2's pockets are the components without a DIRICHLET cell; the far field here is one open component).
    A neighbour that is not a fine leaf counts as open, a coarse NEUMANN cell included: near the band the floor's and the solids'
    cells are fine leaves (the band's grading), and the counts equal the ledger's n_pockets at every dump of V6(a)'s pocket frames
    and of V6(b) (doc/aero-s3-measurements.md sections 4.2, 4.3)."""
    from air_v3 import Cells, INTERIOR, DIRICHLET
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    c = Cells(path)
    leaf = np.flatnonzero(c.level == fine_level)
    gl = c.g[leaf]

    def key(g):
        return (g[:, 0].astype(np.int64) << 42) | (g[:, 1].astype(np.int64) << 21) | g[:, 2].astype(np.int64)

    kl = key(gl)
    order = np.argsort(kl)
    sk = kl[order]

    def find(g):
        k = key(g)
        pos = np.minimum(np.searchsorted(sk, k), len(sk) - 1)
        return np.where(sk[pos] == k, leaf[order[pos]], -1)

    inter = leaf[c.type[leaf] == INTERIOR]
    pos_of = np.full(len(c.type), -1, np.int64)
    pos_of[inter] = np.arange(len(inter))
    gi = c.g[inter]
    rows, cols = [], []
    is_open = np.zeros(len(inter), bool)
    for a in range(3):
        for step in (1, -1):
            g2 = gi.copy()
            g2[:, a] += step
            nb = find(g2)                                       # the fine leaf beside it, -1 when that cell is coarser
            upper = np.where(step == 1, nb, inter)              # the face is the upper cell's lower face along a
            wall = np.zeros(len(inter), bool)
            have = upper >= 0
            wall[have] = ((c.walls[upper[have]] >> a) & 1).astype(bool)
            coarse = nb < 0
            is_open |= coarse & ~wall
            nbt = np.where(nb >= 0, c.type[np.maximum(nb, 0)], 0)
            is_open |= (nb >= 0) & (nbt == DIRICHLET) & ~wall
            link = (nb >= 0) & (nbt == INTERIOR) & ~wall
            rows.append(np.flatnonzero(link))
            cols.append(pos_of[nb[link]])
    rows, cols = np.concatenate(rows), np.concatenate(cols)
    n = len(inter)
    m = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(n, n))
    ncomp, lab = connected_components(m, directed=False)
    open_comp = np.zeros(ncomp, bool)
    np.logical_or.at(open_comp, lab, is_open)
    out = []
    dx = c.dx[inter]
    for comp in np.flatnonzero(~open_comp):
        sel = lab == comp
        w = dx[sel] ** 3
        vol = float(w.sum())
        centroid = (c.centre[inter][sel] * w[:, None]).sum(0) / vol
        out.append({"cells": int(sel.sum()), "volume_m3": vol, "centroid_m": centroid.tolist()})
    return sorted(out, key=lambda p: -p["cells"])


def plane_closest(run, frames, pair_offset):
    """V6(b): per frame the closest non-incident vertex-triangle and edge-edge pairs of the plane within NEAR_RADIUS less the
    pair offset, the pairs inside it, and the panels of the closest vertex-triangle pair (plane_a4.json's panels: the vertex's by
    a triangle it belongs to, the triangle's own): which layers come nearest."""
    import check_creases as cc
    import panel_mesh as pm
    V, F, rec = cc.load_plane()
    names = [p["name"] for p in rec["panels"]]
    tp = cc.triangle_panels(rec, len(F))
    vert_tri = np.full(len(V), -1, np.int64)
    vert_tri[F[:, 0]] = np.arange(len(F))
    vert_tri[F[:, 1]] = np.arange(len(F))
    vert_tri[F[:, 2]] = np.arange(len(F))
    out = []
    for f in frames:
        X = run.frame(f)[:len(V)]
        (v, t, dvt), (ea, eb, dee) = pm.near_pairs(X, F, NEAR_RADIUS)
        row = {"frame": int(f), "vt_m": float(dvt.min()) - pair_offset if len(dvt) else None,
               "ee_m": float(dee.min()) - pair_offset if len(dee) else None,
               "inside": int((dvt < pair_offset).sum() + (dee < pair_offset).sum()),
               "within_dhat": int((dvt < pair_offset + gen.D_HAT).sum() + (dee < pair_offset + gen.D_HAT).sum())}
        if len(dvt):
            k = int(np.argmin(dvt))
            row["vt_panels"] = [names[tp[vert_tri[v[k]]]], names[tp[t[k]]]]
        out.append(row)
    return out


def rigid_frame(X0, X):
    """(R, c0, c) of the rigid motion closest to taking the rest points X0 to X (Kabsch): X ~ R (X0 - c0) + c."""
    c0, c = X0.mean(0), X.mean(0)
    U, _, Vt = np.linalg.svd((X0 - c0).T @ (X - c))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T, c0, c


def plane_pockets(run, every=1):
    """V6(b): the pockets of every `every`-th dump located in the plane's own frame (plane_a4.json: x along the keel from the
    tail, y = 0 the symmetry plane, z up from the keel's bottom edge; the frame's rigid fit of the rest shape), each classed by its
    centroid's distance from the symmetry plane: keel-keel (|y| < 3 mm: between the keel's two layers, 6 mm apart at their top),
    wing-flap (|y| >= 8 mm: under the wings, where the flaps fold) or keel top (3 mm <= |y| < 8 mm: at the keel's top edges and
    the wing roots, where the two classes meet)."""
    import check_creases as cc
    V, F, rec = cc.load_plane()
    n = len(V)
    fr = sorted(int(p.stem[5:]) for p in run.dir.glob("fluid*.airdump") if p.stem[5:].isdigit())
    L = run.L
    ends = L["t"] + L["h"]
    dt = float(run.scene["simulation"]["dt"])
    out = []
    for f in fr[::every]:
        if f == 0:
            continue
        i = int(np.argmin(np.abs(ends - f * dt)))
        X = run.frame(f)[:n]
        R, c0, c = rigid_frame(V, X)
        pk = dump_pockets(run.dir / f"fluid{f:04d}.airdump")
        kinds = {"keel-keel": 0, "keel top": 0, "wing-flap": 0}
        for p in pk:
            loc = R.T @ (np.asarray(p["centroid_m"]) - c) + c0
            p["local_m"] = loc.tolist()
            kind = "keel-keel" if abs(loc[1]) < 0.003 else "wing-flap" if abs(loc[1]) >= 0.008 else "keel top"
            p["kind"] = kind
            kinds[kind] += 1
        out.append({"frame": f, "t": f * dt, "ledger_pockets": int(L["n_pockets"][i]), "found": len(pk), "kinds": kinds,
                    "pockets": pk})
    return out


def phase_row(run, name, sel):
    """One row of a phase table: the coupling and contact statistics of the steps sel."""
    L, S = run.L, run.S
    c = coupling_stats(run, sel)
    s = shell_stats(run, sel)
    cap = sel & (L["capped"] > 0)
    ratio = L["mom_err"] / np.where(L["mom_err_bound"] > 0, L["mom_err_bound"], np.nan)
    force = L["J_norm"] / L["h"]
    return {"phase": name, "t0": float(L["t"][sel][0]), "t1": float(L["t"][sel][-1] + L["h"][sel][-1]), "steps": int(sel.sum()),
            "sweeps": c["sweeps_mean"], "hist": c["sweeps_hist"], "capped": c["capped"],
            "pockets_mean": float(L["n_pockets"][sel].mean()), "pockets_max": int(L["n_pockets"][sel].max()),
            "rp_dv": float(np.median(L["r_p"][sel] / L["dv"][sel])), "force_median": float(np.median(force[sel])),
            "force_max": float(force[sel].max()), "pairs_max": int((S["pairs_pt"] + S["pairs_ee"])[sel].max()),
            "ph_max": s["pairs_ph_max"], "removed": s["removed"], "hits": s["hits"],
            "mom_conv_max": c["mom_ratio_conv_max"],
            "mom_capped_median": float(np.nanmedian(ratio[cap])) if cap.any() else float("nan"),
            "mom_capped_above1": int((ratio[cap] > 1).sum()),
            "rel_capped_median": float(np.median(L["mom_err_rel"][cap])) if cap.any() else float("nan"),
            "rel_capped_max": float(L["mom_err_rel"][cap].max()) if cap.any() else float("nan"),
            "robin_iters": float(L["poisson_iters_mean"][sel].mean()), "commit_iters": float(L["commit_iters"][sel].mean()),
            "walls_min": c["walls_min"], "walls_max": c["walls_max"], "outer_per_solve": c["outer_per_solve"],
            "ms_total": c["ms_total"], "ms_shell": c["ms_shell"], "ms_robin": c["ms_robin"], "ms_air": c["ms_air"],
            "ms_commit": c["ms_commit"]}


def v6a_phases(run):
    """V6(a)'s phases by the centre's height above the floor: free fall (above 10 cells), the approach (to the first floor pair),
    the touchdown (to the step the walls first vanish) and after; and the whole run."""
    L, S, SH = run.L, run.S, run.SH
    idx = np.arange(run.n)
    gap = SH["z_c"] - gen.FLOOR_Z
    first_ph = int(np.argmax(S["pairs_ph"] > 0)) if (S["pairs_ph"] > 0).any() else run.n
    gone = int(np.argmax(L["n_walls"] == 0)) if (L["n_walls"] == 0).any() else run.n
    free = gap > 10 * gen.DX_B
    return [phase_row(run, "free fall (gap > 10 cells)", free),
            phase_row(run, "approach (to the first floor pair)", ~free & (idx < first_ph)),
            phase_row(run, "touchdown (to the walls' vanishing)", (idx >= first_ph) & (idx < gone)),
            phase_row(run, "after", idx >= gone),
            phase_row(run, "the run", np.ones(run.n, bool))]


def v6b_phases(run):
    """V6(b)'s phases: the dryer's ramp (to 0.1 s), the jet before the layers' first contact pair, the event (from three steps
    before that pair to ten after) and after it."""
    L, S = run.L, run.S
    idx = np.arange(run.n)
    pairs = S["pairs_pt"] + S["pairs_ee"]
    first = int(np.argmax(pairs > 0)) if (pairs > 0).any() else run.n
    ramp = L["t"] < 0.1 - 1e-12
    return [phase_row(run, "the dryer's ramp", ramp),
            phase_row(run, "the jet, no contact", ~ramp & (idx < first - 3)),
            phase_row(run, "the event", (idx >= first - 3) & (idx <= first + 10)),
            phase_row(run, "after it", idx > first + 10)]


def pocket_leak(run):
    """The pockets' leak (the ledger's leak_sum_m3 over all pockets and leak_max_m3 for the largest, h |Q_P| before the
    commit's correction) over the steps with a pocket: medians, the largest of each and its step, the largest leak_max_m3 as
    a share of an L_b 5 cell; and the largest of each after V6(b)'s event (v6b_phases: from ten steps after the layers'
    first contact pair)."""
    L, S = run.L, run.S
    pk = L["n_pockets"] > 0
    if not pk.any():
        return None
    pairs = S["pairs_pt"] + S["pairs_ee"]
    first = int(np.argmax(pairs > 0)) if (pairs > 0).any() else run.n
    after = np.arange(run.n) > first + 10
    ls, lm = L["leak_sum_m3"], L["leak_max_m3"]
    i, j = int(np.argmax(ls)), int(np.argmax(lm))
    return {"pocket_steps": int(pk.sum()), "sum_median": float(np.median(ls[pk])), "max_median": float(np.median(lm[pk])),
            "sum_max": float(ls[i]), "sum_max_step": i, "max_max": float(lm[j]), "max_max_step": j,
            "max_max_cell_share": float(lm[j] / gen.DX_B ** 3),
            "after_event_sum_max": float(ls[after].max()) if after.any() else float("nan"),
            "after_event_max_max": float(lm[after].max()) if after.any() else float("nan")}


def pocket_split(run):
    """The capped share and the residuals of the steps with and without a sealed pocket, before and after 0.1 s; and the first
    step from which 99.5 % of the steps are capped."""
    L = run.L
    t = L["t"]
    pk = L["n_pockets"] > 0
    out = []
    for name, sel in (("t >= 0.1 s, a pocket", (t >= 0.1) & pk), ("t >= 0.1 s, no pocket", (t >= 0.1) & ~pk),
                      ("t < 0.1 s, a pocket", (t < 0.1) & pk), ("t < 0.1 s, no pocket", (t < 0.1) & ~pk)):
        if sel.any():
            out.append({"steps": name, "n": int(sel.sum()), "capped": float((L["capped"][sel] > 0).mean()),
                        "rp_dv": float(np.median(L["r_p"][sel] / L["dv"][sel])),
                        "rd_dv": float(np.median(L["r_d"][sel] / L["dv"][sel]))})
    capped = (L["capped"] > 0).astype(float)
    tail = np.cumsum(capped[::-1])[::-1] / np.arange(run.n, 0, -1)    # the capped share from each step to the end
    i995 = int(np.argmax(tail >= 0.995)) if (tail >= 0.995).any() else None
    return {"split": out, "from_995": (i995, float(t[i995])) if i995 is not None else None,
            "ramp_pocket_share": float(pk[t < 0.1].mean())}


def print_phases(rows):
    print("| phase | t (s) | steps | sweeps (1, 2, 3-5, 6-8) | capped | pockets: mean, max | r_p / dv | sum \\|J\\|/h (N): median, max | "
          "pairs pt+ee, ph (max) | pairs removed, found | mom_err / bound: converged (max); capped (median, above 1) | mom_err_rel, "
          "capped: median, max | Poisson: Robin, commit | outer per solve | ms: total, shell, Robin, air, commit | walls |")
    print("| " + " | ".join(["---"] * 16) + " |")
    for p in rows:
        print(f"| {p['phase']} | {p['t0']:.4f} to {p['t1']:.4f} | {p['steps']} | {p['sweeps']:.2f} ({', '.join(str(x) for x in p['hist'])}) | "
              f"{p['capped']} | {p['pockets_mean']:.2f}, {p['pockets_max']} | {p['rp_dv']:.3g} | {p['force_median']:.3g}, "
              f"{p['force_max']:.4g} | {p['pairs_max']}, {p['ph_max']} | {p['removed']}, {p['hits']} | {fmt(p['mom_conv_max'])}; "
              f"{fmt(p['mom_capped_median'])}, {p['mom_capped_above1']} | {fmt(p['rel_capped_median'])}, {fmt(p['rel_capped_max'])} | "
              f"{p['robin_iters']:.1f}, {p['commit_iters']:.1f} | {p['outer_per_solve']:.2f} | {p['ms_total']:.0f}, {p['ms_shell']:.0f}, "
              f"{p['ms_robin']:.0f}, {p['ms_air']:.0f}, {p['ms_commit']:.0f} | {p['walls_min']} to {p['walls_max']} |")


def v6c_stages(run):
    """V6(c)'s stages: the first contact (the step its pairs enter, the centre's height and velocity either side) and the air's
    runaway (the first steps whose largest air speed passes 15, 20, 100 and 1000 m/s, the smallest step, the end)."""
    L, S, SH, A = run.L, run.S, run.SH, run.A
    pairs = S["pairs_pt"] + S["pairs_ee"] + S["pairs_ph"]
    i = int(np.argmax(pairs > 0))
    ms = A["max_speed"]
    first = {thr: (int(np.argmax(ms > thr)), float(A["t"][int(np.argmax(ms > thr))])) for thr in (15, 20, 100, 1000)
             if (ms > thr).any()}
    return {"first_contact_step": i, "t": float(L["t"][i]), "pairs": [int(S["pairs_pt"][i]), int(S["pairs_ee"][i]),
                                                                        int(S["pairs_ph"][i])], "hits": int(S["hits"][i]),
            "z_c_before": float(SH["z_c"][i - 1]), "z_c_after": float(SH["z_c"][i]), "vz_before": float(SH["vz_c"][i - 1]),
            "vz_after": float(SH["vz_c"][i]), "speed_after": float(SH["speed_max"][i:i + 3].max()),
            "air_speed_first_above": first, "h_min": float(L["h"].min()), "t_end": run.t_end,
            "speed_max_first_5ms": float(SH["speed_max"][: i].max())}


def trajectory(run):
    SH = run.SH
    return {"start": [float(run.SH0[k]) for k in ("x_c", "y_c", "z_c")],
            "end": [float(SH[k][-1]) for k in ("x_c", "y_c", "z_c")],
            "v_end": [float(SH[k][-1]) for k in ("vx_c", "vy_c", "vz_c")],
            "vx_max": float(SH["vx_c"].max()), "speed_max": float(SH["speed_max"].max()),
            "z_min": float(SH["z_c"].min())}


# ----------------------------------------------------------------------------------------------------------------- V6(c)

def v6c(run):
    ranges = body_ranges(run)
    fr = run.frames()
    dt = float(run.scene["simulation"]["dt"])
    zc, xc = [], []
    for f in fr:
        P = run.frame(f)
        zc.append([float(P[a:a + n, 2].mean()) for _, a, n in ranges])
        xc.append([float(P[a:a + n, 0].mean()) for _, a, n in ranges])
    zc, xc = np.array(zc), np.array(xc)
    gaps = np.diff(zc, axis=1)                                 # frames x (cards - 1): card k+1 over card k
    ts = np.array(fr) * dt
    spacing = 2 * gen.V6C_THICKNESS + gen.D_HAT

    def first(cond):
        i = np.flatnonzero(cond)
        return float(ts[i[0]]) if len(i) else None

    support = float(run.scene["planes"][0]["point"][2])
    return {"cards": len(ranges), "frames": len(fr), "t": [float(x) for x in ts],
            "z_mean": zc.tolist(), "x_mean": xc.tolist(), "gaps": gaps.tolist(),
            "gap_initial_mm": (gaps[0] * 1e3).tolist(), "gap_end_mm": (gaps[-1] * 1e3).tolist(),
            "gap_max_mm": (gaps.max(axis=0) * 1e3).tolist(),
            "first_gap_above_1mm_t": first((gaps > 1e-3).any(axis=1)),
            "first_gap_above_cell_t": first((gaps > gen.DX_B).any(axis=1)),
            "x_travel_mm": ((xc[-1] - xc[0]) * 1e3).tolist(), "z_rise_mm": ((zc[-1] - zc[0]) * 1e3).tolist(),
            "z_rise_max_mm": ((zc.max(axis=0) - zc[0]) * 1e3).tolist(),
            "support_z": support, "spacing_m": spacing,
            "interface": sorted(set(int(x) for x in run.L["n_interface"]))[:12]}


def growth_start(speed, rel=0.01):
    """A runaway in a speed series (one value per step): the first step from which the speed grows by more than rel at
    every step up to its largest finite value, that step, and the growth per step (nan at step 0)."""
    j = int(np.argmax(np.where(np.isfinite(speed), speed, -np.inf)))
    g = np.full(len(speed), np.nan)
    g[1:] = speed[1:] / speed[:-1] - 1
    return int(np.flatnonzero(~(g[:j + 1] > rel))[-1] + 1), j, g


def step_ranges(steps):
    """[a, b, c, d, e] -> "a-c, e" for runs of consecutive steps."""
    out = []
    for x in (int(s) for s in steps):
        if out and x == out[-1][1] + 1:
            out[-1][1] = x
        else:
            out.append([x, x])
    return ", ".join(f"{a}" if a == b else f"{a}-{b}" for a, b in out)


def v6c_runaway(run, cards_band=0.9, marks=(10, 50, 1e3, 1e6, 1e12)):
    """V6(c)'s runaway; times are the steps' ends (the air ledger's max_speed and sheet.csv are the state after the step).
    The air: the first step from which its largest speed grows by more than 1 % at every step to the end (growth_start), the
    growth per step from there to 15, 20, 100 and 1000 m/s and after. The cards: the step from which their largest vertex
    speed grows at every step to the end; before it (from the air's start) that speed's median and range and the steps above
    cards_band m/s; the steps a contact pair enters the active set (pairs at a step's end, none at the step before) after
    0.05 s; after it the first steps above the marks (50 m/s: V4's --stop-speed), the end, how far the fastest vertex can have
    moved (its speed times h, per step and summed), the centre's speed, J_norm and J_norm / h, and the clock from there to the
    end."""
    L, A, SH, S = run.L, run.A, run.SH, run.S
    end = L["t"] + L["h"]
    ms = A["max_speed"]
    i0, _, g = growth_start(ms)
    cuts = [i0] + [c for c in (int(np.argmax(ms > x)) for x in (15, 20, 100, 1000) if (ms > x).any()) if c > i0] + [run.n]
    air = [{"steps": [a, b - 1], "end_t": [float(end[a]), float(end[b - 1])], "speed": [float(ms[a]), float(ms[b - 1])],
            "growth_pct": [float(100 * g[a:b].min()), float(100 * g[a:b].max()), float(100 * np.median(g[a:b]))]}
           for a, b in zip(cuts[:-1], cuts[1:])]
    v = SH["speed_max"]
    k = min(int(np.flatnonzero(np.diff(v) <= 0)[-1] + 2), run.n - 1)   # v grows at every step from k to the end
    pairs = S["pairs_pt"] + S["pairs_ee"] + S["pairs_ph"]
    entries = [int(i) for i in np.flatnonzero((pairs[1:] > 0) & (pairs[:-1] == 0)) + 1]
    before = np.arange(i0, k)
    centre = np.sqrt(SH["vx_c"] ** 2 + SH["vy_c"] ** 2 + SH["vz_c"] ** 2)
    jh = L["J_norm"] / L["h"]
    return {"air_start": i0, "air_start_t": float(end[i0]), "air_start_speed": [float(ms[i0 - 1]), float(ms[i0])],
            "air_growth_pct": [float(100 * g[i0:].min()), float(100 * g[i0:].max()), float(100 * np.median(g[i0:]))],
            "air_windows": air, "cards_start": k, "cards_start_t": float(end[k]), "cards_start_air": float(ms[k]),
            "cards_start_h": float(L["h"][k]), "clock_steps": run.n - k, "clock_s": float(run.t_end - L["t"][k]),
            "before_steps": len(before), "before_median": float(np.median(v[before])),
            "before_min": float(v[before].min()), "before_max": float(v[before].max()),
            "before_max_step": int(before[np.argmax(v[before])]),
            "before_above_band": step_ranges(before[v[before] > cards_band]),
            "pair_entries": [{"step": i, "end_t": float(end[i]), "h": float(L["h"][i]),
                              "pairs": [int(S["pairs_pt"][i]), int(S["pairs_ee"][i]), int(S["pairs_ph"][i])],
                              "speed_max": float(v[i])} for i in entries if end[i] > 0.05],
            "cards_first_above": {f"{x:g}": int(k + np.argmax(v[k:] > x)) for x in marks if (v[k:] > x).any()},
            "cards_end": float(v[-1]), "cards_move_step_max": float((v[k:] * L["h"][k:]).max()),
            "cards_move_sum": float((v[k:] * L["h"][k:]).sum()), "centre_first_above_1": int(k + np.argmax(centre[k:] > 1.0)),
            "centre_end": float(centre[-1]), "J_norm_max": float(L["J_norm"].max()),
            "J_norm_max_step": int(np.argmax(L["J_norm"])), "J_over_h_max": float(jh.max()),
            "sheet_finite": bool((SH["finite"] == 1).all())}


def lower_faces(cells, types):
    """The lower faces of the cells of the given types: (cell, axis, velocity, the face's position)."""
    idx = np.flatnonzero(np.isin(cells.type, types))
    cell = np.tile(idx, 3)
    axis = np.repeat(np.arange(3), len(idx))
    vel = np.concatenate([cells.ch[c][idx] for c in "uvw"])
    pos = cells.centre[cell].copy()
    pos[np.arange(len(cell)), axis] -= 0.5 * cells.dx[cell]
    return cell, axis, vel, pos


def face_values(cells, keys, kind):
    """The velocities of the faces keys [(level, g, axis)] in another dump, nan where no cell of that kind is there."""
    out = []
    for lev, g, a in keys:
        i = cells.find(np.array([lev]), np.array([g]))[0]
        out.append(float(cells.ch["uvw"[a]][i]) if i >= 0 and cells.type[i] == kind else float("nan"))
    return np.array(out)


def v6c_air(run, diag=TASK_DIR / "diag", fast=80.0):
    """V6(c)'s air against the air alone (air_run on diag/v6c_air_only.json and v6c_air_only_dumps.json: the scene's air
    section without the cards; None when they are not there). Velocities are the dumps' face values, as the ledger's
    max_speed is (the largest |face velocity| over the INTERIOR cells). Per air-alone ledger: the runaway's start
    (growth_start), the growth per step from there to the largest finite speed, the speeds at the steps ending nearest the
    coupled run's runaway start and end, the largest finite speed, the smallest step, the end. Per dump of the dumps run's
    last three (air_run's frame F ends at (F + 1) / fps; aero_run's frame f at f dt): the time, the ledger's max_speed at the
    step ending there, the share of cells with finite velocities, the largest INTERIOR face. At the first of them with
    INTERIOR faces above `fast` m/s: those faces (the spot: their axes, speeds, the faces' x, the cells' y and z), the
    DIRICHLET faces above `fast` m/s; then the spot's faces in the air alone's earlier dumps and in the coupled run's last
    three dumps (with the largest INTERIOR face of each and where it is)."""
    from air_v3 import Cells, INTERIOR, DIRICHLET, dump_time
    runs = {n: diag / n for n in ("v6c_air_only", "v6c_air_only_dumps")}
    if not all((d / "ledger.csv").exists() for d in runs.values()):
        return None
    t_marks = (v6c_runaway(run)["air_start_t"], run.t_end)
    out = {"ledgers": {}, "dumps": []}
    for n, d in runs.items():
        A = read_csv(d / "ledger.csv")
        end = A["t"] + A["h"]
        i0, j, g = growth_start(A["max_speed"])
        near = [int(np.argmin(abs(end - x))) for x in t_marks]
        out["ledgers"][n] = {"start": i0, "start_t": float(end[i0]), "start_speed": float(A["max_speed"][i0]),
                             "growth_pct": [float(100 * np.nanmin(g[i0:j + 1])), float(100 * np.nanmax(g[i0:j + 1])),
                                            float(100 * np.nanmedian(g[i0:j + 1]))],
                             "at": [[float(end[i]), float(A["max_speed"][i])] for i in near],
                             "largest": float(A["max_speed"][j]), "largest_t": float(end[j]),
                             "h_min": float(A["h"].min()), "t_end": float(end[-1])}
    d = runs["v6c_air_only_dumps"]
    fps = float(json.loads((diag / "v6c_air_only_dumps.json").read_text())["driver"]["fps"])
    A = read_csv(d / "ledger.csv")
    end = A["t"] + A["h"]
    keys, spot = None, None
    frames = sorted(int(x.stem[5:]) for x in d.glob("fluid*.airdump"))
    for F in frames[-3:]:
        c = Cells(d / f"fluid{F:04d}.airdump")
        te = dump_time(F, fps)
        i = int(np.argmin(abs(end - te)))
        fin = np.isfinite(np.stack([c.ch[x] for x in "uvw"], axis=1)).all(axis=1)
        cell, axis, vel, pos = lower_faces(c, (INTERIOR,))
        ok = np.isfinite(vel)
        m = int(np.argmax(np.where(ok, np.abs(vel), -1.0)))
        out["dumps"].append({"frame": F, "t": te, "ledger_end": float(end[i]), "ledger_max_speed": float(A["max_speed"][i]),
                             "finite_share": float(fin.mean()),
                             "interior_max": float(abs(vel[m])) if ok.any() else float("nan"),
                             "interior_max_at": [float(x) for x in pos[m]] if ok.any() else None})
        sel = ok & (np.abs(vel) > fast)
        if keys is None and sel.any():
            keys = [(int(c.level[a]), tuple(int(x) for x in c.g[a]), int(b)) for a, b in zip(cell[sel], axis[sel])]
            _, _, dvel, dpos = lower_faces(c, (DIRICHLET,))
            dsel = np.isfinite(dvel) & (np.abs(dvel) > fast)
            spot = {"frame": F, "t": te, "faces": int(sel.sum()), "axes": sorted(set(int(x) for x in axis[sel])),
                    "speed": [float(np.abs(vel[sel]).min()), float(np.abs(vel[sel]).max())],
                    "face_x": sorted(set(round(float(x), 5) for x in pos[sel, 0])),
                    "cell_y": [float(c.centre[cell[sel], 1].min()), float(c.centre[cell[sel], 1].max())],
                    "cell_z": [float(c.centre[cell[sel], 2].min()), float(c.centre[cell[sel], 2].max())],
                    "dirichlet_faces": int(dsel.sum()),
                    "dirichlet_max": float(np.abs(dvel[dsel]).max()) if dsel.any() else float("nan"),
                    "dirichlet_x": [float(dpos[dsel, 0].min()), float(dpos[dsel, 0].max())] if dsel.any() else None}
    out["spot"] = spot
    if keys is None:
        return out
    out["spot_alone"] = []
    for F in [x for x in frames if x < spot["frame"]][-2:]:
        v = np.abs(face_values(Cells(d / f"fluid{F:04d}.airdump"), keys, INTERIOR))
        out["spot_alone"].append({"t": dump_time(F, fps), "spot": [float(np.nanmin(v)), float(np.nanmax(v))]})
    dt = float(run.scene["simulation"]["dt"])
    out["spot_coupled"] = []
    for f in sorted(int(x.stem[5:]) for x in run.dir.glob("fluid*.airdump"))[-3:]:
        c = Cells(run.dir / f"fluid{f:04d}.airdump")
        _, _, vel, pos = lower_faces(c, (INTERIOR,))
        m = int(np.nanargmax(np.abs(vel)))
        v = np.abs(face_values(c, keys, INTERIOR))
        out["spot_coupled"].append({"t": f * dt, "spot": [float(np.nanmin(v)), float(np.nanmax(v))],
                                    "largest": float(abs(vel[m])), "largest_at": [float(x) for x in pos[m]]})
    return out


# ------------------------------------------------------------------------------------------------------------- the report

def fmt(x, spec=".3g"):
    if x is None:
        return "-"
    if isinstance(x, float) and math.isnan(x):
        return "-"
    return format(x, spec)


def print_common(rows):
    print("| run | steps | t (s) | exit | sweeps: mean, max | steps with 1, 2, 3-5, 6-8 sweeps | capped | mom_err / bound, "
          "converged: max, mean (above 1) | capped: max ratio, max mom_err_rel | redo, flagged | walls | pockets (steps) | "
          "leak max (m^3) | trace counters | ms a step: total, shell, air, Robin, commit | wall (h), shared |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    for r in rows:
        c, a = r["coupling"], r["air"]
        print(f"| {r['name']} | {r['steps']} | {r['t_end']:.4f} | {r['exit']} | {c['sweeps_mean']:.3f}, {c['sweeps_max']} | "
              f"{', '.join(str(x) for x in c['sweeps_hist'])} | {c['capped']} | {fmt(c['mom_ratio_conv_max'])}, "
              f"{fmt(c['mom_ratio_conv_mean'])} ({c['mom_ratio_conv_above_1']}) | {fmt(c['mom_ratio_capped_max'])}, "
              f"{fmt(c['mom_rel_capped_max'])} | {c['redo']}, {c['flagged']} | {c['walls_min']} to {c['walls_max']} | "
              f"{c['pockets_max']} ({c['pocket_steps']}) | {fmt(c['leak_max_max'])} | "
              f"{a.get('trace_no_predecessor_sum', '-')}, {a.get('trace_shared_face_sum', '-')} | "
              f"{c['ms_total']:.0f}, {c['ms_shell']:.0f}, {c['ms_air']:.0f}, {c['ms_robin']:.0f}, {c['ms_commit']:.0f} | "
              f"{fmt((r['wall_s'] or 0) / 3600, '.2f')}, {'yes' if r['shared_with'] else 'no'} |")


def print_contact(rows):
    print("| run | contact pairs at a step's end: pt, ee, ph (max) | steps with pairs (self or between bodies) | pairs "
          "removed, found (summed) | debug sweep: steps with violations, most pairs | stats.csv max_penetration (max) |")
    print("| --- | --- | --- | --- | --- | --- |")
    for r in rows:
        s, v = r["shell"], r["violations"]
        print(f"| {r['name']} | {s['pairs_pt_max']}, {s['pairs_ee_max']}, {s['pairs_ph_max']} | {s['steps_with_pairs']} "
              f"({s['steps_with_self_pairs']}) | {s['removed']}, {s['hits']} | {v['steps']}, {v['pairs_max']} | "
              f"{s['max_penetration_column']:g} |")


def cmd_report(args):
    names = args.names or RUN_ORDER
    kept = [n for n in names if (run_dir(n) / "ledger.csv").exists()]
    missing = [n for n in names if n not in kept]
    runs = {n: Run(n) for n in kept}
    out = {"runs": {}, "missing": missing}
    print("# V5 and V6 (tool/aero_v6.py report)\n")
    if missing:
        print(f"missing runs: {', '.join(missing)}\n")
    rows = [run_summary(runs[n]) for n in kept]
    for r in rows:
        out["runs"][r["name"]] = r
    print("## Every run: the coupling\n")
    print_common(rows)
    print("\n## Every run: contact and penetration\n")
    print_contact(rows)
    # V5
    v5s = [n for n in kept if n.startswith("v5_")]
    if v5s:
        print("\n## V5: the falling cards\n")
        print("| card | aspect | I* | pitch: start, min, max, end (deg) | net turn (deg) | turning points (t s: deg) | roll, yaw max "
              "(deg) | x_c range (m) | vx_c reversals | fall (m) | descent, last 0.1 s (m/s) | Re (nominal) | regime |")
        print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
        for n in sorted(v5s, key=lambda x: next(s for t, s, _ in gen.V5_CARDS if "v5_card_" + t == x)):
            d = v5(runs[n])
            out["runs"][n]["v5"] = d
            tp = "; ".join(f"{t:.3f}: {a:.1f}" for t, a in d["turns"][:8]) or "none"
            print(f"| {n} | {d['aspect']:g} | {d['I_star']:.2f} | {d['pitch_start']:.1f}, {d['pitch_min']:.1f}, "
                  f"{d['pitch_max']:.1f}, {d['pitch_end']:.1f} | {d['pitch_net']:.1f} | {tp} | {d['roll_max_abs']:.1f}, "
                  f"{d['yaw_max_abs']:.1f} | {d['x_range'][0]:.4f} to {d['x_range'][1]:.4f} | {d['vx_reversals']} | "
                  f"{d['fall']:.4f} | {d['descent_last_0p1s']:.3f} | {d['Re_nominal']:.0f} | {d['regime']} |")
        print("\nthe release (after 10 steps): the centre's descent speed over g t; the probe's m_a / m; the rigid plate's m / (m + "
              "m_a); the first over the last less 1")
        for n in v5s:
            q = out["runs"][n]["v5"]["release"]
            print(f"- {n}: {q['ratio']:.4f}; {q['m_a_over_m']:.4f} (m {q['mass'] * 1e3:.3f} g, m_a {q['m_a'] * 1e3:.4f} g); "
                  f"{q['rigid']:.4f}; {100 * q['over_rigid']:+.1f} %")
        print("\npitch every 25 ms (deg):")
        for n in v5s:
            d = out["runs"][n]["v5"]
            print(f"  {n}: " + ", ".join(f"{d['pitch_deg'][i]:.1f}" for i in range(0, len(d["pitch_deg"]), 5)))
    # V6(a)
    if "v6a_landing" in runs:
        print("\n## V6(a): the landing\n")
        for n in ("v6a_landing", "v6a_landing_nowarm"):
            if n not in runs:
                continue
            d = v6a(runs[n])
            out["runs"][n]["v6a"] = d
            print(f"{n}: mass {d['mass'] * 1e3:.3f} g; the first floor pair at step {d['landing_step']} (t = "
                  f"{fmt(d['landing_t'], '.5f')} s, the centre {fmt(d['landing_gap_mm'], '.3f')} mm above the floor, v_z,c "
                  f"{fmt(d['vz_before_landing'], '.4f')} m/s before); the walls vanish at step {d['walls_gone_step']} (t = "
                  f"{fmt(d['walls_gone_t'], '.5f')} s, the gap {fmt(d['walls_gone_gap_cells'], '.3f')} cells before); "
                  f"pockets: max {d['pockets_max']} on {d['pocket_steps']} steps, leak_sum max {d['leak_sum_max']:.3e} m^3; "
                  f"the largest upward v_z,c after it {fmt(d['vz_max_up_after'], '.4f')} m/s; at the end the centre "
                  f"{d['z_end_mm']:.3f} mm above the floor, the largest vertex speed {d['speed_max_end']:.2e} m/s")
            q = d["release"]
            print(f"  the release (after {q['steps']} steps): the centre's descent speed {q['ratio']:.4f} of g t; the probe's m_a "
                  f"{q['m_a'] * 1e3:.3f} g, m_a / m {q['m_a_over_m']:.3f}; the rigid plate's m / (m + m_a) {q['rigid']:.4f}; "
                  f"{100 * q['over_rigid']:+.1f} %")
        ph = v6a_phases(runs["v6a_landing"])
        out["runs"]["v6a_landing"]["phases"] = ph
        print("\nv6a_landing's phases (the gap is the centre's height above the floor):")
        print_phases(ph)
        d = out["runs"]["v6a_landing"]["v6a"]
        print("\nper frame (the steps without a floor pair and with walls): gap (cells), descent speed, the walls, the "
              "pressure difference from the sheet's momentum, the squeeze-film estimate, their ratio")
        print("| frame | t (s) | gap (cells) | v (m/s) | walls | pockets | dp from J (Pa) | estimate (Pa) | ratio |")
        print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
        for r in d["per_frame"]:
            if r["frame"] % 10 == 0 or r["gap_cells"] < 10:
                print(f"| {r['frame']} | {r['t']:.4f} | {r['gap_cells']:.2f} | {r['v']:.4f} | {r['walls']} | {r['pockets']} | "
                      f"{r['dp_J']:.3f} | {r['squeeze']:.3f} | {r['ratio']:.3f} |")
        if not args.no_dumps:
            dumps = v6a_dumps(runs["v6a_landing"])
            out["runs"]["v6a_landing"]["dumps"] = dumps
            est = {r["frame"]: r["squeeze"] for r in d["per_frame"]}
            print("\nfrom the dumps: the pressure under the sheet less the slab above it (p = -rho pc / h), and dp over the "
                  "squeeze-film estimate of the same frame's row above")
            print("| frame | t (s) | gap (cells) | cells under | p under (Pa) | p above (Pa) | dp (Pa) | dp / estimate |")
            print("| --- | --- | --- | --- | --- | --- | --- | --- |")
            for r in dumps:
                if "dp" in r and r["frame"] in est:
                    r["ratio"] = r["dp"] / est[r["frame"]] if est[r["frame"]] > 0 else float("nan")
                if "dp" in r and (r["frame"] % 10 == 0 or r["gap_cells"] < 10):
                    print(f"| {r['frame']} | {r['t']:.3f} | {r['gap_cells']:.2f} | {r['under']} | {r['p_under']:.3f} | "
                          f"{r['p_above']:.3f} | {r['dp']:.3f} | {fmt(r.get('ratio'), '.3f')} |")
            sq = squeeze_windows(d["per_frame"], dumps)
            out["runs"]["v6a_landing"]["squeeze_windows"] = sq
            print("\nthe squeeze by the centre's gap (frames; the sheet's momentum: dp, the estimate, their ratio; the dumps: dp, "
                  "dp / estimate; min to max, median):")
            for w in sq:
                print(f"- {w['band'][0]:g} to {w['band'][1]:g} cells: frames {w['frames'][0]} to {w['frames'][1]} (gap "
                      f"{w['gap'][0]:.2f} to {w['gap'][1]:.2f} cells); momentum dp {w['dp_J'][0]:.3f} to {w['dp_J'][1]:.3f} Pa, "
                      f"estimate {w['squeeze'][0]:.3f} to {w['squeeze'][1]:.3f} Pa, ratio {w['ratio'][0]:.3f} to "
                      f"{w['ratio'][1]:.3f} ({w['ratio'][2]:.3f}); dumps dp {fmt(w['dump_dp'][0], '.3f')} to "
                      f"{fmt(w['dump_dp'][1], '.3f')} Pa, dp / estimate {fmt(w['dump_ratio'][0], '.3f')} to "
                      f"{fmt(w['dump_ratio'][1], '.3f')} ({fmt(w['dump_ratio'][2], '.3f')})")
        if "v6a_landing_nowarm" in runs:
            w = compare_warm(runs["v6a_landing"], runs["v6a_landing_nowarm"])
            out["warm_vs_cold"] = w
            print(f"\nresolve_warm true against false: the first differing step {w['first_differing_step']} (t = "
                  f"{fmt(w['first_differing_t'], '.5f')} s); the landing at steps {w['landing_step_warm']} and "
                  f"{w['landing_step_cold']}; at the end |dx_c| {w['end_dx_c']:.3e} m, |dv_c| {w['end_dv_c']:.3e} m/s")
            if "warm" in w:
                print("| resolve_warm | steps | sweeps mean, max | capped | outer iterations per solve | outer, PCG iterations "
                      "(sum) | pairs removed, found | floor pairs: mean, max | shell, step ms (median) | shell, step s (sum) | "
                      "mom_err / bound (max) |")
                print("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |")
                for tag in ("warm", "cold"):
                    x = w[tag]
                    print(f"| {'true' if tag == 'warm' else 'false'} | {x['steps']} | {x['sweeps_mean']:.3f}, {x['sweeps_max']} | "
                          f"{x['capped']} | {x['outer_per_solve']:.2f} | {x['outer_iters']}, {x['pcg_iters']} | {x['removed']}, "
                          f"{x['hits']} | {x['ph_mean']:.1f}, {x['ph_max']} | {x['ms_shell']:.0f}, {x['ms_total']:.0f} | "
                          f"{x['shell_ms_sum_s']:.1f}, {x['total_ms_sum_s']:.1f} | {fmt(x['mom_ratio_conv_max'])} |")
                for tag in ("warm", "cold"):
                    y = w[tag]["cycle"]
                    print(f"resolve_warm {'true' if tag == 'warm' else 'false'}: steps with removals {y['steps_with_removals']}, with "
                          f"finds {y['steps_with_finds']}; from a removal to the next find {y['gap_median']:.0f} steps (median); the "
                          f"largest vertex speed {y['speed_on_finds']:.3f} m/s on find steps, {y['speed_otherwise']:.3f} m/s on the "
                          f"others (medians)")
        for n in ("v6a_landing", "v6a_landing_nowarm"):
            if n in runs:
                tl = timeline(runs[n], 0.02)
                out["runs"][n]["timeline"] = tl
                print(f"\n{n}: the coupling over time (20 ms windows; every fifth, and every window with a pocket or a pair):")
                print_timeline(tl, every=5)
        for n in ("v6a_landing", "v6a_landing_nowarm"):
            if n in runs:
                fc = floor_clearance(runs[n])
                out["runs"][n]["floor_clearance"] = fc
                worst = min(fc, key=lambda x: x[1])
                print(f"{n}: the floor's clearance (the lowest vertex above the plane less its offset) over "
                      f"{len(fc)} frames: min {worst[1] * 1e3:.4f} mm at frame {worst[0]}")
    # V6(b)
    if "v6b_folded_jet" in runs:
        r = runs["v6b_folded_jet"]
        print("\n## V6(b): the plane in the jet\n")
        d = v6b(r)
        out["runs"]["v6b_folded_jet"]["v6b"] = d
        tr = trajectory(r)
        out["runs"]["v6b_folded_jet"]["trajectory"] = tr
        print(f"the centre from ({', '.join(f'{x:.4f}' for x in tr['start'])}) to ({', '.join(f'{x:.4f}' for x in tr['end'])}) m, "
              f"v at the end ({', '.join(f'{x:.3f}' for x in tr['v_end'])}) m/s, vx_c max {tr['vx_max']:.3f}, the largest vertex "
              f"speed {tr['speed_max']:.3f} m/s")
        print("| window (s) | worst crease, max abs change (deg) | worst kink (deg) |")
        print("| --- | --- | --- |")
        for w in d["per_window"]:
            print(f"| {w['t0']:.1f} to {w['t1']:.1f} | {w['worst_crease']} {w['max_abs_change_deg']:.2f} | "
                  f"{w['worst_kink_crease']} {w['kink_deg']:.2f} |")
        print("creases, max |change| over the run (deg): " + ", ".join(f"{k} {v:.2f}" for k, v in d["crease_max"].items()))
        if d["worst_jump_crease"]:
            j = d["frame_jump"][d["worst_jump_crease"]]
            print(f"the largest change of a hinge between two frames: {d['worst_jump_crease']} {j['deg']:.2f} deg (frames "
                  f"{j['between_frames']})")
        print(f"self-intersections at any frame: {d['self_intersections_max']}; panels' interior |dihedral| max "
              f"{d['interior_dihedral_max_deg']:.2f} deg")
        ph = v6b_phases(r)
        out["runs"]["v6b_folded_jet"]["phases"] = ph
        print("\nthe phases:")
        print_phases(ph)
        lk = pocket_leak(r)
        out["runs"]["v6b_folded_jet"]["pocket_leak"] = lk
        if lk:
            print(f"\nthe pockets' leak over the {lk['pocket_steps']} steps with a pocket (leak_sum_m3, all pockets; leak_max_m3, the "
                  f"largest): median {lk['sum_median']:.3g}, {lk['max_median']:.3g} m^3; at most {lk['sum_max']:.3g} m^3 (step "
                  f"{lk['sum_max_step']}), {lk['max_max']:.3g} m^3 (step {lk['max_max_step']}, {100 * lk['max_max_cell_share']:.1f} % "
                  f"of an L_b 5 cell); after the event at most {lk['after_event_sum_max']:.3g}, {lk['after_event_max_max']:.3g} m^3")
        ps = pocket_split(r)
        out["runs"]["v6b_folded_jet"]["pocket_split"] = ps
        print(f"\nthe steps with and without a sealed pocket (a pocket at {ps['ramp_pocket_share']:.3f} of the ramp's steps; from step "
              f"{ps['from_995'][0] if ps['from_995'] else '-'} (t = {fmt(ps['from_995'][1] if ps['from_995'] else None, '.4f')} s) on "
              f"99.5 % of the steps capped):")
        for q in ps["split"]:
            print(f"  {q['steps']}: {q['n']} steps, capped {q['capped']:.4f} ({round(q['capped'] * q['n'])}), r_p / dv median "
                  f"{q['rp_dv']:.3g}, r_d / dv median {q['rd_dv']:.3g}")
        tl = timeline(r, 0.01)
        out["runs"]["v6b_folded_jet"]["timeline"] = tl
        print("\nthe coupling over time (10 ms windows):")
        print_timeline(tl)
        pp = [] if args.no_dumps else plane_pockets(r)
        out["runs"]["v6b_folded_jet"]["dump_pockets"] = pp
        if args.no_dumps:
            print("\nthe pockets of the dumps: skipped (--no-dumps)")
        else:
            print("\nthe pockets of the dumps (found again from the cells, tool's dump_pockets), located in the plane's frame:")
            print("| frame | t (s) | n_pockets (the ledger, the frame's last step) | found | keel-keel, keel top, wing-flap | the largest "
                  "three (cells; local x, y, z in mm) |")
            print("| --- | --- | --- | --- | --- | --- |")
            for p in pp:
                big = "; ".join(f"{q['cells']}: {q['local_m'][0] * 1e3:.0f}, {q['local_m'][1] * 1e3:.1f}, {q['local_m'][2] * 1e3:.1f}"
                                for q in p["pockets"][:3]) or "-"
                k = p["kinds"]
                print(f"| {p['frame']} | {p['t']:.3f} | {p['ledger_pockets']} | {p['found']} | {k['keel-keel']}, {k['keel top']}, "
                      f"{k['wing-flap']} | {big} |")
            allp = [(p["t"], q) for p in pp for q in p["pockets"]]
            print(f"the {len(allp)} pockets of the dumps by class (the centroid's |y| from the symmetry plane: keel-keel < 3 mm, keel top "
                  f"3 to 8 mm, wing-flap >= 8 mm):")
            for kind in ("keel-keel", "keel top", "wing-flap"):
                sel = [(t, q) for t, q in allp if q["kind"] == kind]
                if not sel:
                    print(f"  {kind}: none")
                    continue
                loc = np.array([q["local_m"] for _, q in sel]) * 1e3
                cells = [q["cells"] for _, q in sel]
                print(f"  {kind}: {len(sel)}, from t = {min(t for t, _ in sel):.2f} s; x {loc[:, 0].min():.0f} to {loc[:, 0].max():.0f} mm, "
                      f"|y| {np.abs(loc[:, 1]).min():.1f} to {np.abs(loc[:, 1]).max():.1f} mm, z {loc[:, 2].min():.1f} to "
                      f"{loc[:, 2].max():.1f} mm; {min(cells)} to {max(cells)} cells")
        fr = r.frames()
        sel = sorted(set(fr[::5]) | {f for f in fr if 42 <= f <= 46})      # every 25 ms and the frames around the event
        cp = plane_closest(r, sel, 2 * float(r.scene["bodies"][0]["thickness"]))
        out["runs"]["v6b_folded_jet"]["closest_pairs"] = cp
        vt = min((c["vt_m"], c["frame"]) for c in cp if c["vt_m"] is not None)
        ee = min((c["ee_m"], c["frame"]) for c in cp if c["ee_m"] is not None)
        print(f"closest non-incident pairs within 1 mm less the pair offset ({len(cp)} frames: every 25 ms and 42 to 46): vertex-"
              f"triangle {vt[0] * 1e3:.4f} mm (frame {vt[1]}) to {max(c['vt_m'] for c in cp) * 1e3:.4f}, edge-edge {ee[0] * 1e3:.4f} mm "
              f"(frame {ee[1]}) to {max(c['ee_m'] for c in cp) * 1e3:.4f}; pairs inside the offset {sum(c['inside'] for c in cp)}; "
              f"the closest vertex-triangle pair's panels {sorted(set(tuple(c['vt_panels']) for c in cp if 'vt_panels' in c))}")
        print("per frame (frame: VT, EE in mm; pairs inside): " + "; ".join(
            f"{c['frame']}: {c['vt_m'] * 1e3:.4f}, {c['ee_m'] * 1e3:.4f} ({c['inside']})" for c in cp))
        fc = floor_clearance(r, fr[::5])
        out["runs"]["v6b_folded_jet"]["floor_clearance"] = fc
        print(f"the floor's clearance every 25 ms: min {min(x[1] for x in fc) * 1e3:.2f} mm")
    # V6(c)
    if "v6c_stack" in runs:
        r = runs["v6c_stack"]
        print("\n## V6(c): the stack in the jet\n")
        st = v6c_stages(r)
        out["runs"]["v6c_stack"]["stages"] = st
        print(f"the first contact: step {st['first_contact_step']} (t = {st['t']:.5f} s), pairs pt/ee/ph {st['pairs']}, CCD hits "
              f"{st['hits']}; the centre z_c {st['z_c_before']:.6f} -> {st['z_c_after']:.6f} m, v_z,c {st['vz_before']:.4f} -> "
              f"{st['vz_after']:.4f} m/s, the largest vertex speed {st['speed_max_first_5ms']:.4f} m/s before and "
              f"{st['speed_after']:.4f} m/s in the next steps; the air's largest speed first above "
              + ", ".join(f"{k} m/s at step {v[0]} (t = {v[1]:.5f} s)" for k, v in st["air_speed_first_above"].items())
              + f"; the smallest step {st['h_min']:.3g} s; the run ends at t = {st['t_end']:.7f} s")
        ru = v6c_runaway(r)
        out["runs"]["v6c_stack"]["runaway"] = ru
        print("\nthe runaway (times are the steps' ends: the air ledger's max_speed and sheet.csv are the state after the step):")
        print(f"- the air's largest speed grows by more than 1 % at every step from step {ru['air_start']} (t = "
              f"{ru['air_start_t']:.6f} s, {ru['air_start_speed'][0]:.4g} -> {ru['air_start_speed'][1]:.4g} m/s) to the end: "
              f"{ru['air_growth_pct'][0]:.2f} to {ru['air_growth_pct'][1]:.2f} % a step, median {ru['air_growth_pct'][2]:.2f} %; the "
              "growth per step (min, max, median) by the speed reached: "
              + "; ".join(f"steps {w['steps'][0]}-{w['steps'][1]} (t {w['end_t'][0]:.6f} to {w['end_t'][1]:.7f} s, "
                          f"{w['speed'][0]:.4g} to {w['speed'][1]:.4g} m/s): {w['growth_pct'][0]:.2f}, {w['growth_pct'][1]:.2f}, "
                          f"{w['growth_pct'][2]:.2f} % ({w['steps'][1] - w['steps'][0] + 1} steps)" for w in ru["air_windows"]))
        print(f"- the cards' largest vertex speed grows at every step from step {ru['cards_start']} to the end (t = "
              f"{ru['cards_start_t']:.9f} s; the air then at {ru['cards_start_air']:.3g} m/s, h {ru['cards_start_h']:.3g} s): "
              f"{ru['clock_steps']} steps in {ru['clock_s']:.3g} s to the end; before it, over the {ru['before_steps']} steps from "
              f"the air's start: median {ru['before_median']:.4f}, min {ru['before_min']:.4f}, max {ru['before_max']:.4f} m/s (step "
              f"{ru['before_max_step']}), above 0.9 m/s at steps {ru['before_above_band'] or 'none'}")
        print("- the steps a contact pair enters the active set after 0.05 s (step: t s, h s, pairs pt/ee/ph, the largest vertex "
              "speed m/s): " + "; ".join(f"{e['step']}: {e['end_t']:.6f}, {e['h']:.4g}, {e['pairs']}, {e['speed_max']:.4f}"
                                         for e in ru["pair_entries"]))
        print("- after it the cards' largest vertex speed first above "
              + ", ".join(f"{k} m/s at step {v}" for k, v in ru["cards_first_above"].items())
              + f", {ru['cards_end']:.4g} m/s at the end (the largest vertex speed times h: at most {ru['cards_move_step_max']:.3g} m "
              f"a step, {ru['cards_move_sum']:.3g} m summed); the centre's speed first above 1 m/s at step "
              f"{ru['centre_first_above_1']}, {ru['centre_end']:.4g} m/s at the end; J_norm at most {ru['J_norm_max']:.4g} kg m/s "
              f"(step {ru['J_norm_max_step']}), J_norm / h at most {ru['J_over_h_max']:.4g} N; sheet.csv finite at every step: "
              f"{ru['sheet_finite']}")
        aa = None if args.no_dumps else v6c_air(r)
        out["runs"]["v6c_stack"]["air_alone"] = aa
        if aa is None:
            print("- the air alone: skipped (--no-dumps) or output/s3/task9/diag/v6c_air_only*/ not there")
        else:
            for n, x in aa["ledgers"].items():
                print(f"- the air alone, {n}: the runaway from t = {x['start_t']:.6f} s ({x['start_speed']:.4g} m/s), growth per "
                      f"step to the largest {x['growth_pct'][0]:.2f} to {x['growth_pct'][1]:.2f} %, median {x['growth_pct'][2]:.2f} %; "
                      + ", ".join(f"{v:.4g} m/s at t = {t:.6f} s" for t, v in x["at"])
                      + f"; the largest finite {x['largest']:.3g} m/s at t = {x['largest_t']:.6f} s; the smallest step "
                      f"{x['h_min']:.3g} s; the end t = {x['t_end']:.6f} s")
            print("- the air alone's dumps (v6c_air_only_dumps): "
                  + "; ".join(f"frame {x['frame']} (t = {x['t']:.3f} s; the ledger's max_speed {x['ledger_max_speed']:.4g} m/s at "
                              f"the step ending {x['ledger_end']:.6f} s): finite cells {100 * x['finite_share']:.1f} %, the largest "
                              f"INTERIOR face {x['interior_max']:.4g} m/s at "
                              f"({', '.join(f'{c:.4f}' for c in x['interior_max_at'] or [])})" for x in aa["dumps"]))
            sp = aa["spot"]
            if sp:
                print(f"- the spot (the INTERIOR faces above 80 m/s at t = {sp['t']:.3f} s): {sp['faces']} faces along axes "
                      f"{sp['axes']}, {sp['speed'][0]:.4g} to {sp['speed'][1]:.4g} m/s, at x = {sp['face_x']} m (the faces), cells' "
                      f"y {sp['cell_y'][0]:.4f} to {sp['cell_y'][1]:.4f} m and z {sp['cell_z'][0]:.4f} to {sp['cell_z'][1]:.4f} m; "
                      f"DIRICHLET faces above 80 m/s: {sp['dirichlet_faces']}, at most {sp['dirichlet_max']:.4g} m/s, x "
                      f"{fmt(sp['dirichlet_x'] and sp['dirichlet_x'][0], '.4f')} to "
                      f"{fmt(sp['dirichlet_x'] and sp['dirichlet_x'][1], '.4f')} m")
                print("- the spot's faces in the air alone's earlier dumps: "
                      + "; ".join(f"t = {x['t']:.3f} s: {x['spot'][0]:.3g} to {x['spot'][1]:.3g} m/s" for x in aa["spot_alone"]))
                print("- the spot's faces in the coupled run's dumps: "
                      + "; ".join(f"t = {x['t']:.3f} s: {x['spot'][0]:.3g} to {x['spot'][1]:.3g} m/s (the largest INTERIOR face "
                                  f"{x['largest']:.4g} m/s at ({', '.join(f'{c:.4f}' for c in x['largest_at'])}))"
                                  for x in aa["spot_coupled"]))
        print()
        d = v6c(r)
        out["runs"]["v6c_stack"]["v6c"] = d
        print(f"support plane at z = {d['support_z']:.10g} m; spacing {d['spacing_m'] * 1e3:.3f} mm; interface vertices per "
              f"step (distinct values) {d['interface']}")
        print(f"gaps between neighbouring cards (mm; card k+1's mean height less card k's): initial "
              f"{', '.join(f'{x:.3f}' for x in d['gap_initial_mm'])}; max {', '.join(f'{x:.3f}' for x in d['gap_max_mm'])}; end "
              f"{', '.join(f'{x:.3f}' for x in d['gap_end_mm'])}")
        print(f"first gap above 1 mm at t = {fmt(d['first_gap_above_1mm_t'], '.3f')} s, above a cell at t = "
              f"{fmt(d['first_gap_above_cell_t'], '.3f')} s; travel along x (mm) {', '.join(f'{x:.2f}' for x in d['x_travel_mm'])}; "
              f"rise (mm, end) {', '.join(f'{x:.2f}' for x in d['z_rise_mm'])}, (max) {', '.join(f'{x:.2f}' for x in d['z_rise_max_mm'])}")
        fr = r.frames()
        cp = closest_pairs(r, fr[::5], 2 * gen.V6C_THICKNESS)
        out["runs"]["v6c_stack"]["closest_pairs"] = cp
        print("closest non-incident pairs within 1 mm less the pair offset, every 25 ms (frame: VT, EE in mm; pairs inside): "
              + "; ".join(f"{f}: {a * 1e3:.4f}, {b * 1e3:.4f} ({k})" for f, a, b, k in cp))
        fc = floor_clearance(r)
        out["runs"]["v6c_stack"]["floor_clearance"] = fc
        print(f"the support's clearance over {len(fc)} frames: min {min(x[1] for x in fc) * 1e3:.4f} mm")
        tl = timeline(r, 0.01)
        out["runs"]["v6c_stack"]["timeline"] = tl
        print("\nthe coupling over time (10 ms windows):")
        print_timeline(tl)
    if args.json:
        Path(args.json).write_text(json.dumps(out, indent=1, default=float) + "\n")
    return 0


def cmd_probe_cost(args):
    on, off = Run(args.run_on, OUT / args.run_on), Run(args.run_off, OUT / args.run_off)
    n = min(on.n, off.n)
    print(f"debug sweep on: {on.dir} ({on.n} steps), off: {off.dir} ({off.n} steps); the first {n} steps")
    for tag, r in (("on", on), ("off", off)):
        L = r.L
        print(f"  {tag}: shell_ms median {med(L['shell_ms'][:n]):.2f}, mean {L['shell_ms'][:n].mean():.2f}; total_ms median "
              f"{med(L['total_ms'][:n]):.2f}, mean {L['total_ms'][:n].mean():.2f}; sweeps mean {L['sweeps'][:n].mean():.3f}; "
              f"shell solves {int(L['shell_solves'][:n].sum())}")
    d_shell = med(on.L["shell_ms"][:n]) - med(off.L["shell_ms"][:n])
    d_pair = med(on.L["shell_ms"][:n] - off.L["shell_ms"][:n])
    d_tot = on.L["total_ms"][:n].mean() - off.L["total_ms"][:n].mean()
    print(f"  difference: shell_ms, the median of the paired per-step differences {d_pair:.2f} ms "
          f"({d_pair / med(on.L['total_ms'][:n]) * 100:.2f} % "
          f"of the step's median), the difference of the medians {d_shell:.2f} ms; total_ms mean {d_tot:.2f} ms "
          f"({d_tot / on.L['total_ms'][:n].mean() * 100:.2f} %)")
    same = all(np.array_equal(on.SH[k][:n], off.SH[k][:n]) for k in on.SH)
    print(f"  the two runs' sheet.csv agree bit for bit over the steps (every column): {same}")
    diff = [k for k in on.L if not k.endswith("_ms") and not np.array_equal(on.L[k][:n], off.L[k][:n])]
    print(f"  the two runs' ledger.csv columns that differ, the timers (*_ms) aside: {', '.join(diff) or 'none'}")
    return 0


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("names", nargs="*")
    r.add_argument("--force", action="store_true")
    r.add_argument("--poll-s", type=int, default=600)
    r.add_argument("--wait-h", type=float, default=12.0)
    r.add_argument("--grace-s", type=int, default=660,
                   help="seconds to leave the GPU free after a run of ours before the next one's check (default 660: "
                        "longer than S4's 10-minute poll)")
    r.add_argument("--frames", type=int, default=None)
    r.add_argument("--scene", default=None)
    r.add_argument("--out", default=None)
    q = sub.add_parser("report")
    q.add_argument("names", nargs="*")
    q.add_argument("--json", default=None)
    q.add_argument("--no-dumps", action="store_true", help="skip the air's dumps (the slowest part)")
    c = sub.add_parser("probe-cost")
    c.add_argument("run_on")
    c.add_argument("run_off")
    a = p.parse_args()
    return {"run": cmd_run, "report": cmd_report, "probe-cost": cmd_probe_cost}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
