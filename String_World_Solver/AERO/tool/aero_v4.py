"""V4's runs and their analysis (doc/aero-s3-spec.md section 7 test 9; doc/aero-s3-measurements.md section 2).

usage: python tool/aero_v4.py run [NAME ...] [--force]
           run V4's scenes (tool/gen_aero_scenes.py v4: all of them in the generator's order, or the named ones, e.g.
           v4_sigma_10_k0) one after the other, each as
               build/win-release-double/Release/aero_run.exe app/config/aero/<NAME>.json --stop-speed 50
           (the blow-up rule below ends a diverging run) into output/s3/v4/<NAME without v4_>/ (the scene's output_dir), with
           aero_run's output in aero_run.log and run.json (the command, the exit code, the wall time in s); a run whose run.json
           exists is skipped unless --force
       python tool/aero_v4.py report [--json FILE] [--full]
           the tables of doc/aero-s3-measurements.md section 2, and the numbers its prose quotes (the last section), from the
           kept runs (each run's ledger.csv, sheet.csv and run.json; src/couple/ledger.h and coupled_run.h define their
           columns), each run cut at its scene's duration (frames x dt: a run made while the scene was longer holds the shorter
           run exactly); --full analyses every run to its end instead; --json also writes every run's numbers

What the report computes, per run:
  - steps, the simulated time reached, the exit code (0 done, 4 stopped by the blow-up rule, 1 failed);
  - sweeps per step (the ledger's regular sweeps): mean, max and histogram; the capped steps (no stop test passed);
  - mom_err / mom_err_bound over the steps with a bound (> 0; a run with the stop test off has none), for the converged steps
    and the capped steps separately: max, mean, the count above 1. For a run with the stop test off (k8) the reference is the
    bound the default stop test (eps_a 1e-6, eps_r 1e-2) would give at the run's own dv, 2 B (eps_a + eps_r dv), with the
    bound's mass B = sum_f (beta_f + m_a,f) of the same step of the tol run at the same sigma_s and air (else the still air's at
    L_b 5) (B = its mom_err_bound / (2 (eps_a + eps_r dv))), only when the two runs take the same steps (the same h at every
    step; the splitting runs' fixed h do not, and get none);
  - the exit residuals r_p, r_d (max) and max(r_p, r_d) over the default tolerance eps_a + eps_r dv (max, median);
  - redo and flagged counts (S3 section 4.6), the walls' range, the largest wall_move_cells, the drift along x;
  - the fall: the centre of mass (sheet.csv's z_c, over the lumped masses) against the vacuum's implicit Euler fall at the
    run's own steps (v += h g, z -= h v), after 10 steps, after the first frame (5 ms) and at the end, against the rigid
    plate's added-mass prediction m / (m + m_a), m = sigma_s 0.01 m^2 and m_a the probe's (the ledger's m_a_trace at step 0);
    none for a run that blew up (its fall is its oscillation's);
  - blow-up (the controller's rule): the first step after which the sheet has a vertex faster than 50 m/s (sheet.csv's
    speed_max) or a state that is not finite (sheet.csv's finite), or a ledger value that is not finite; its time, the last
    complete frame before it, and the growth of speed_max per step (the geometric mean of the ratios over the steps of h0 among
    the 20 before it, from step 2 on);
  - for the staggered runs (k0) the alternation factor: the centre's velocity increments over the first steps of h0, their
    differences d_k, and the geometric mean of |d_(k+1) / d_k| over the leading ratios whose d alternate in sign: the
    amplification per step of the alternating mode (|b / a| in the scalar model, S3 section 7 test 9), growth or decay;
  - the step's cost (informal: a shared GPU): the median of the ledger's total_ms, shell_ms, air_ms, robin_ms, commit_ms;
  - the layer changes: the steps whose force J_norm / h exceeds 3 times its median over the 21 steps around it (a stiff flat
    sheet's walls all moving to the next layer of cells in one step) and the steps whose wall count differs from the run's most
    common one (a soft sheet straddling a plane of cell centres);
  - the flow-map phase pattern of the step's impulse: the force J_norm / h over its centred 5-step moving average, its mean per
    phase (the ledger's air_phase; at flowmap_stride 1, where every step is phase 0, per step mod 5 instead), from step 20 on,
    the layer changes and the two steps either side of each left out.
And across runs: the sweeps to tolerance against sigma_s and the beta rule (R4 against R0 bit for bit), the one-pass run
against the converged run at the end of each pair, and the splitting error. At each fixed step h (the v4_split scenes) the
one-pass run (k1) against the converged run (k8) at T: |x_c(k1) - x_c(k8)|, |v_c(k1) - v_c(k8)| and
|sum J_norm(k1) - sum J_norm(k8)| (the impulse exchanged over the run), the order log2(e(2h) / e(h)) between neighbours and the
least-squares slope of log e against log h, at T and at earlier times; and the floors the differences must exceed: S2's float
floor (J's relative error 1.243e-7, doc/aero-s2-measurements.md section 2.6) on the air's share of the centre's velocity,
|g t - |v_c,z(t)|| (and that times t for the position), the shell's rel_tol (1e-8 of the velocity g T), and the k8 run's own
distance from convergence, the sum over its steps of max(r_p, r_d) (m/s of wall speed: as if every step's largest residual
added up) and the random walk sqrt(N) times its median; at each time the smallest of the three differences over the float and
sqrt(N) floors (the margins), a row with a difference below both reading "below the floor" instead of an order.
"""
import argparse
import csv
import json
import math
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_aero_scenes as gen  # noqa: E402  (the scene list, sigma_s and the variants: one source)

AERO_RUN = ROOT / "build" / "win-release-double" / "Release" / "aero_run.exe"
OUT = ROOT / "output" / "s3" / "v4"
BLOWUP_SPEED = 50.0     # m/s (the controller's rule)
G = 9.81
EPS_A, EPS_R = 1e-6, 1e-2   # the default stop test
FLOAT_FLOOR = 1.243e-7       # S2's float floor of J, relative (doc/aero-s2-measurements.md section 2.6)
REL_TOL = 1e-8               # the shell's linear_solver.rel_tol
FULL = False                 # report --full: every run to its end (no cut at the scene's duration)


# ---------------------------------------------------------------------------------------------------------------- scenes

def scenes():
    """[(name, meta)] in the generator's order; meta: sigma (g/m^2), variant, air file, h0, frames."""
    out = []
    for fname, obj in gen.v4_files().items():
        if fname.startswith("v4_air_"):
            continue
        name = fname[:-len(".json")]
        c = obj["coupling"]
        key = (c["k_max"], c["eps_r"] > 0, c["beta"]["rule"], c["beta"]["alpha"])
        variant = next(v for v, d in gen.COUPLINGS.items() if (d["k_max"], d["stop_test"], d["rule"], d["alpha"]) == key)
        sigma = round(obj["materials"]["paper"]["density"] * obj["materials"]["paper"]["thickness"] * 1000.0, 6)
        out.append((name, {"sigma": sigma, "variant": variant, "air": obj["air"]["scene"], "h0": c["h0"],
                           "frames": obj["simulation"]["frames"], "dt": obj["simulation"]["dt"]}))
    return out


def run_dir(name):
    return OUT / name[len("v4_"):]


# ------------------------------------------------------------------------------------------------------------------- run

def cmd_run(names, force):
    known = dict(scenes())
    todo = names or list(known)
    for name in todo:
        if name not in known:
            sys.exit(f"aero_v4: unknown scene {name}")
    for name in todo:
        d = run_dir(name)
        if (d / "run.json").exists() and not force:
            print(f"{name}: kept (run.json exists)")
            continue
        d.mkdir(parents=True, exist_ok=True)
        scene = ROOT / "app" / "config" / "aero" / (name + ".json")
        cmd = [str(AERO_RUN), str(scene), "--stop-speed", str(BLOWUP_SPEED)]
        t0 = time.time()
        with open(d / "aero_run.log", "w") as log:
            rc = subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=str(ROOT))
        wall = time.time() - t0
        (d / "run.json").write_text(json.dumps({"command": " ".join(cmd), "exit_code": rc, "wall_s": wall}, indent=2) + "\n")
        print(f"{name}: exit {rc}, {wall:.0f} s", flush=True)


# ---------------------------------------------------------------------------------------------------------------- reading

def read_csv(path):
    """{column: np.array} of a CSV written by cs::CsvWriter (a row of names, then rows of numbers; '#' lines skipped)."""
    names, rows = None, []
    with open(path, newline="") as f:
        for line in csv.reader(f):
            if not line or line[0].startswith("#"):
                continue
            if names is None:
                names = [x.strip() for x in line]
                continue
            rows.append([float(x) for x in line])
    a = np.array(rows, dtype=float).reshape(-1, len(names))
    return {n: a[:, i] for i, n in enumerate(names)}


class Run:
    def __init__(self, name, meta):
        self.name, self.meta = name, meta
        d = run_dir(name)
        self.dir = d
        self.ok = (d / "ledger.csv").exists() and (d / "sheet.csv").exists()
        if not self.ok:
            return
        self.L = read_csv(d / "ledger.csv")
        self.S = read_csv(d / "sheet.csv")
        self.info = json.loads((d / "run.json").read_text()) if (d / "run.json").exists() else {}
        self.n = len(self.L["step"])
        assert len(self.S["step"]) == self.n + 1, f"{name}: sheet.csv has {len(self.S['step'])} rows for {self.n} steps"
        assert np.all(self.S["step"][1:] == self.L["step"]), f"{name}: sheet.csv and the ledger disagree on the steps"
        # the analysis covers the scene's duration (frames x dt): a run made when the scene was longer (V4's first runs, at 0.1 s,
        # before the matrix went to 0.05 s) holds the shorter run exactly (the same frames, a deterministic run) and is cut there
        self.n_full = self.n
        if not FULL:
            T = meta["frames"] * meta["dt"]
            keep = int(np.sum(self.S["t"][1:] <= T * (1.0 + 1e-12)))
            if keep < self.n:
                self.L = {c: v[:keep] for c, v in self.L.items()}
                self.S = {c: v[:keep + 1] for c, v in self.S.items()}
                self.n = keep


# --------------------------------------------------------------------------------------------------------------- analysis

def blowup(r):
    """(index of the first bad step or None, why)"""
    S, L = r.S, r.L
    bad = (S["speed_max"][1:] > BLOWUP_SPEED) | (S["finite"][1:] == 0)
    for col in ("r_p", "r_d", "dv", "J_norm", "mom_err"):
        bad |= ~np.isfinite(L[col])
    idx = np.flatnonzero(bad)
    if idx.size == 0:
        return None, ""
    i = int(idx[0])
    why = "not finite" if (S["finite"][i + 1] == 0 or not np.isfinite(S["speed_max"][i + 1])) else f"{S['speed_max'][i + 1]:.3g} m/s"
    return i, why


def fall(r):
    """(coupled fall, vacuum fall) after every step (arrays of n)"""
    h = r.L["h"]
    v = np.cumsum(h * G)
    vac = np.cumsum(h * v)
    return r.S["z_c"][0] - r.S["z_c"][1:], vac


def summarize(r, tol_run=None):
    m, L, S = r.meta, r.L, r.S
    out = {"name": r.name, "sigma": m["sigma"], "variant": m["variant"], "air": m["air"], "steps": r.n,
           "t_end": float(S["t"][-1]), "exit": r.info.get("exit_code"), "wall_s": r.info.get("wall_s")}
    sw = L["sweeps"].astype(int)
    out["sweeps_mean"] = float(sw.mean())
    out["sweeps_max"] = int(sw.max())
    out["sweeps_hist"] = dict(sorted(Counter(sw.tolist()).items()))
    out["capped"] = int(L["capped"].sum())
    out["redo"] = int(L["redo"].sum())
    out["flagged"] = int(L["flagged"].sum())
    out["walls_min"] = int(L["n_walls"].min())
    out["walls_max"] = int(L["n_walls"].max())
    out["wall_move_max"] = float(np.nanmax(L["wall_move_cells"]))
    out["vx_end"] = float(S["vx_c"][-1])
    out["x_drift"] = float(S["x_c"][-1] - S["x_c"][0])
    # mom_err against its bound
    bound, me, cap = L["mom_err_bound"], L["mom_err"], L["capped"]
    for key, sel in (("conv", (bound > 0) & (cap == 0)), ("capped", (bound > 0) & (cap == 1))):
        if sel.any():
            q = me[sel] / bound[sel]
            out[f"ratio_{key}_max"] = float(np.max(q))
            out[f"ratio_{key}_mean"] = float(np.mean(q))
            out[f"ratio_{key}_over1"] = int(np.sum(q > 1.0))
            out[f"ratio_{key}_n"] = int(sel.sum())
    out["mom_err_max"] = float(np.nanmax(me)) if me.size else 0.0
    out["mom_err_rel_max"] = float(np.nanmax(L["mom_err_rel"])) if me.size else 0.0
    out["r_p_max"] = float(np.nanmax(L["r_p"]))
    out["r_d_max"] = float(np.nanmax(L["r_d"]))
    tol = EPS_A + EPS_R * L["dv"]
    out["resid_over_tol_max"] = float(np.nanmax(np.maximum(L["r_p"], L["r_d"]) / tol))
    out["resid_over_tol_median"] = float(np.nanmedian(np.maximum(L["r_p"], L["r_d"]) / tol))
    if tol_run is not None and tol_run.ok:
        # the reference needs the tol run's step k to be this run's step k (the same h at every step): otherwise (the splitting
        # runs' fixed h against the tol run's h0) there is none, and ref_same_h says why
        n = min(r.n, tol_run.n)
        same_h = bool(np.all(L["h"][:n] == tol_run.L["h"][:n]))
        out["ref_same_h"] = same_h
        if same_h:
            B = tol_run.L["mom_err_bound"][:n] / (2.0 * (EPS_A + EPS_R * tol_run.L["dv"][:n]))
            ref = 2.0 * B * (EPS_A + EPS_R * L["dv"][:n])
            q = me[:n] / ref
            out["ref_ratio_max"] = float(np.nanmax(q))
            out["ref_ratio_mean"] = float(np.nanmean(q))
            out["ref_steps"] = n
    # the fall
    fc, fv = fall(r)
    mass = m["sigma"] / 1000.0 * 0.01
    m_a = float(L["m_a_trace"][0])
    out["m"] = mass
    out["m_a"] = m_a
    out["ratio_ma_m"] = m_a / mass
    out["pred"] = mass / (mass + m_a)
    bi, why = blowup(r)
    good = r.n if bi is None else bi   # steps before the blow-up
    def at(k):   # a diverged run's fall is its oscillation's: none
        return float(fc[k] / fv[k]) if bi is None and 0 <= k < good else None
    out["fall_ratio_10"] = at(9)
    t_end = S["t"][1:]
    k1 = np.flatnonzero(np.abs(t_end - m["dt"]) <= 1e-12)
    out["fall_ratio_frame1"] = at(int(k1[0])) if k1.size else None
    out["fall_ratio_end"] = at(good - 1)
    out["fall_end"] = float(fc[good - 1]) if good > 0 else None
    out["vz_end"] = float(S["vz_c"][good]) if good > 0 else None
    out["speed_max"] = float(np.nanmax(S["speed_max"][1:good + 1])) if good > 0 else None
    # blow-up
    if bi is not None:
        out["blowup_step"] = int(L["step"][bi])
        out["blowup_t"] = float(S["t"][bi + 1])
        out["blowup_why"] = why
        t_good = float(S["t"][bi])   # the end of the last good step
        out["last_good_frame"] = int(math.floor(t_good / m["dt"] + 1e-9))
        # speed_max's growth per step: the geometric mean of sp[k] / sp[k - 1] over the 20 steps before the blow-up (and
        # through it) that keep the step h0 (a shrunken step, the a-priori bound's or a redo's, changes the impulse per step),
        # from step 2 on (the first step from rest is a transient)
        sp, h = S["speed_max"][1:], L["h"]
        h0 = m["h0"]
        ks = [k for k in range(max(2, bi - 19), bi + 1)
              if h[k] == h0 and h[k - 1] == h0 and sp[k - 1] > 0 and np.isfinite(sp[k])]
        if ks:
            out["growth_per_step"] = float(np.exp(np.mean([math.log(sp[k] / sp[k - 1]) for k in ks])))
            out["growth_steps"] = len(ks)
    # the alternation factor: the centre's velocity increments dv_k = vz_c(k) - vz_c(k - 1) over the leading steps of h0 (at
    # most the first eight), their differences d_k = dv_(k+1) - dv_k (a smooth fall's are tiny, an alternating mode's (1 + r)
    # times its size), and the geometric mean of |d_(k+1) / d_k| over the leading ratios whose d alternate in sign: the
    # staggered scheme's amplification per step of its alternating mode (|b / a| in the scalar model), decay below 1 and growth
    # above (k0 only: the one-pass and converged runs have no alternating mode, their second differences are the phase pattern's)
    vz = S["vz_c"]
    n0 = 0
    while n0 < min(r.n, 8) and L["h"][n0] == m["h0"]:
        n0 += 1
    if m["variant"] == "k0" and n0 >= 4:
        dvz = np.diff(vz[:n0 + 1])
        d = np.diff(dvz)
        # the leading ratios whose differences alternate in sign: once a decaying mode falls below the flow-map phase's kink
        # (about 1 % of a step's velocity change at phase 0) the pattern ends and so does the estimate
        q = []
        for k in range(len(d) - 1):
            if not (d[k] != 0 and np.isfinite(d[k + 1]) and d[k] * d[k + 1] < 0):
                break
            q.append(abs(d[k + 1] / d[k]))
        if q:
            out["alternation"] = float(np.exp(np.mean(np.log(q))))
            out["alternation_ratios"] = len(q)
    # cost (informal)
    for col in ("total_ms", "shell_ms", "air_ms", "robin_ms", "commit_ms"):
        out[f"median_{col}"] = float(np.median(L[col]))
    out["shell_solves_mean"] = float(np.mean(L["shell_solves"]))
    # the phase pattern of the force J_norm / h, and the layer changes
    out["phase"] = phase_pattern(r)
    kicks, wall_steps = layer_changes(r)
    f = L["J_norm"] / L["h"]
    out["kicks"] = [(int(L["step"][k]), float(S["t"][k + 1]), float(S["z_c"][0] - S["z_c"][k + 1]),
                     float(f[k] / np.median(f[max(0, k - 10):k + 11]))) for k in kicks]
    out["wall_change_steps"] = len(wall_steps)
    return out


def layer_changes(r):
    """(kicks, wall steps): the steps whose force J_norm / h exceeds 3 times its median over the 21 steps around it (the sheet's
    walls moving to the next layer of cells in one step: a stiff flat sheet crossing a plane of cell centres keeps its wall
    count) and the steps whose wall count differs from the run's most common one (a soft sheet straddling the plane)"""
    L = r.L
    f = L["J_norm"] / L["h"]
    walls = L["n_walls"].astype(int)
    vals, counts = np.unique(walls, return_counts=True)
    mode = vals[np.argmax(counts)] if vals.size else 0
    kicks = [k for k in range(r.n) if np.isfinite(f[k]) and f[k] > 3.0 * np.median(f[max(0, k - 10):k + 11])]
    wall_steps = [k for k in range(r.n) if walls[k] != mode]
    return kicks, wall_steps


def phase_pattern(r, start=20):
    """the force J_norm / h over its centred 5-step mean, averaged per flow-map phase (per step mod 5 at stride 1), from step
    `start` on, leaving out the layer changes and the two steps either side of each (their kick enters the neighbours' mean)"""
    L = r.L
    if r.n < start + 10:
        return None
    f = L["J_norm"] / L["h"]
    stride1 = bool(np.all(L["air_phase"] == 0))
    key = (L["step"].astype(int) % 5) if stride1 else L["air_phase"].astype(int)
    smooth = np.convolve(f, np.ones(5) / 5.0, mode="same")
    sel = np.arange(r.n)
    sel = sel[(sel >= max(start, 2)) & (sel < r.n - 2)]
    bi, _ = blowup(r)
    if bi is not None:
        sel = sel[sel < bi - 2]
    kicks, wall_steps = layer_changes(r)
    out = set()
    for k in kicks + wall_steps:
        out.update(range(k - 2, k + 3))
    sel = np.array([k for k in sel if k not in out], dtype=int)
    if sel.size < 10:
        return None
    q = f[sel] / smooth[sel]
    per = {int(k): float(np.mean(q[key[sel] == k])) for k in range(5) if np.any(key[sel] == k)}
    rest = [per[k] for k in range(1, 5) if k in per]
    return {"by": "step mod 5" if stride1 else "air_phase", "per": per,
            "p0_over_rest": per.get(0, float("nan")) / (sum(rest) / len(rest)) if rest else None,
            "spread": max(per.values()) - min(per.values()), "steps": int(sel.size), "left_out": len(out)}


# ------------------------------------------------------------------------------------------------------------------- report

def fmt(x, spec=".3g"):
    if x is None:
        return "-"
    if isinstance(x, float) and not math.isfinite(x):
        return str(x)
    return format(x, spec)


def hist(h):
    return " ".join(f"{k}:{v}" for k, v in h.items())


def report(json_out):
    runs = {name: Run(name, meta) for name, meta in scenes()}
    # the k8 runs' reference bound: the tol run of the same sigma_s and air, else (L_b 6, the splitting runs) the still air's at
    # L_b 5 (the bound's mass B is the sheet's plus the probe's added mass, nearly the same; the steps are checked to match)
    tol_of = {}
    for name, r in runs.items():
        if r.meta["variant"] == "tol" and r.ok:
            tol_of[(r.meta["sigma"], r.meta["air"])] = r
    S = {}
    for name, r in runs.items():
        if not r.ok:
            continue
        ref = None
        if r.meta["variant"] == "k8":
            ref = tol_of.get((r.meta["sigma"], r.meta["air"])) or tol_of.get((r.meta["sigma"], "v4_air_still.json"))
        S[name] = summarize(r, ref)
        if ref is not None:
            S[name]["ref_run"] = ref.name
    missing = [n for n, r in runs.items() if not r.ok]

    print("# V4 report (tool/aero_v4.py)\n")
    if missing:
        print(f"Not run (no ledger): {', '.join(missing)}\n")

    # the matrix: one table per coupling variant, rows sigma_s
    for air, title in (("v4_air_still.json", "still air, L_b 5, flowmap_stride 5"), ("v4_air_stream.json", "the 6 m/s stream, L_b 5")):
        for v in gen.COUPLINGS:
            rows = [s for n, s in S.items() if s["air"] == air and s["variant"] == v and not n.startswith("v4_split")]
            if not rows:
                continue
            print(f"## {v} ({gen.COUPLING_TEXT[v]}), {title}\n")
            print("| sigma_s (g/m^2) | m_a/m | exit | steps | t (s) | sweeps mean, max | histogram | capped | redo, flagged | "
                  "mom_err/bound max (conv; capped) | ref. ratio max (k8) | fall/vacuum: 10 steps, 5 ms, end | m/(m+m_a) | "
                  "max speed (m/s) | alternation (steps 1-8) | blow-up: step, t (s), last good frame, growth/step | ms/step (median) |")
            print("| --- " * 17 + "|")
            for s in sorted(rows, key=lambda s: s["sigma"]):
                conv = fmt(s.get("ratio_conv_max"))
                capd = fmt(s.get("ratio_capped_max"))
                bu = "-" if "blowup_step" not in s else (f"{s['blowup_step']}, {s['blowup_t']:.5f}, {s['last_good_frame']}, "
                                                          f"{fmt(s.get('growth_per_step'), '.3f')} ({s['blowup_why']})")
                print(f"| {s['sigma']:g} | {s['ratio_ma_m']:.3g} | {s['exit']} | {s['steps']} | {s['t_end']:.5f} | "
                      f"{s['sweeps_mean']:.3f}, {s['sweeps_max']} | {hist(s['sweeps_hist'])} | {s['capped']} | "
                      f"{s['redo']}, {s['flagged']} | {conv}; {capd} | {fmt(s.get('ref_ratio_max'))} | "
                      f"{fmt(s['fall_ratio_10'], '.4f')}, {fmt(s['fall_ratio_frame1'], '.4f')}, {fmt(s['fall_ratio_end'], '.4f')} | "
                      f"{s['pred']:.4f} | {fmt(s['speed_max'])} | {fmt(s.get('alternation'), '.3f')} | {bu} | {s['median_total_ms']:.0f} |")
            print()

    # the stream: the sheet's drift along it, its walls and the wall check
    rows = [s for n, s in S.items() if s["air"] == "v4_air_stream.json"]
    if rows:
        print("## The stream runs: drift, walls, wall check\n")
        print("| run | steps | t (s) | x drift (m) | vx_c at the end (m/s) | vz_c at the end (m/s) | walls min, max | "
              "wall_move_cells max | redo, flagged | sweeps mean | capped |")
        print("| --- " * 11 + "|")
        for s in rows:
            print(f"| {s['name']} | {s['steps']} | {s['t_end']:.5f} | {s['x_drift']:.3e} | {s['vx_end']:.3e} | {fmt(s['vz_end'])} | "
                  f"{s['walls_min']}, {s['walls_max']} | {s['wall_move_max']:.3f} | {s['redo']}, {s['flagged']} | "
                  f"{s['sweeps_mean']:.3f} | {s['capped']} |")
        print()

    # residuals at exit
    print("## Exit residuals (max over steps; ratio to the default tolerance eps_a + eps_r dv: max, median)\n")
    print("| run | r_p max | r_d max | max(r_p, r_d)/tol: max, median | mom_err max (kg m/s) | mom_err_rel max |")
    print("| --- | --- | --- | --- | --- | --- |")
    for n, s in S.items():
        print(f"| {n} | {s['r_p_max']:.3g} | {s['r_d_max']:.3g} | {s['resid_over_tol_max']:.3g}, {s['resid_over_tol_median']:.3g} | "
              f"{s['mom_err_max']:.3g} | {s['mom_err_rel_max']:.3g} |")
    print()

    # the stride column and the L_b 6 twin
    print("## The stride column (k8, tol and k1 at flowmap_stride 5 and 1, still air and the stream) and the L_b 6 twin\n")
    print("| run | steps | sweeps | mom_err max | ref. ratio max, mean (same h) | fall/vacuum: 10 steps, 5 ms, end | "
          "phase pattern (force / 5-step mean) | phase 0 / phases 1-4 | ms/step: total, shell, air, Robin, commit |")
    print("| --- " * 9 + "|")
    for n in ("v4_sigma_55_k8", "v4_sigma_55_k8_stride1", "v4_sigma_55_k8_l6", "v4_sigma_300_k8", "v4_sigma_300_k8_stride1",
              "v4_sigma_55_tol", "v4_sigma_55_tol_stride1", "v4_sigma_300_tol", "v4_sigma_300_tol_stride1",
              "v4_sigma_55_k1", "v4_sigma_55_k1_stride1", "v4_sigma_300_k1", "v4_sigma_300_k1_stride1",
              "v4_stream_sigma_30_tol", "v4_stream_sigma_30_tol_stride1", "v4_stream_sigma_300_tol",
              "v4_stream_sigma_300_tol_stride1", "v4_stream_sigma_300_k1", "v4_stream_sigma_300_k1_stride1",
              "v4_stream_sigma_300_k8", "v4_stream_sigma_300_k8_stride1"):
        if n not in S:
            print(f"| {n} | not run |" + " |" * 7)
            continue
        s = S[n]
        ph = s["phase"]
        pp = "-" if ph is None else (f"by {ph['by']}: " + ", ".join(f"{k}: {v:.3f}" for k, v in ph["per"].items()))
        p0 = "-" if ph is None or ph["p0_over_rest"] is None else f"{ph['p0_over_rest']:.3f}"
        print(f"| {n} | {s['steps']} | {s['sweeps_mean']:.2f} | {s['mom_err_max']:.3g} | {fmt(s.get('ref_ratio_max'))}, "
              f"{fmt(s.get('ref_ratio_mean'))} ({s.get('ref_same_h')}) | {fmt(s['fall_ratio_10'], '.4f')}, "
              f"{fmt(s['fall_ratio_frame1'], '.4f')}, {fmt(s['fall_ratio_end'], '.4f')} | {pp} | {p0} | "
              f"{s['median_total_ms']:.0f}, {s['median_shell_ms']:.0f}, {s['median_air_ms']:.0f}, {s['median_robin_ms']:.0f}, "
              f"{s['median_commit_ms']:.0f} |")
    print()

    # one-pass against converged in the matrix (h0 4.9e-5 s): the expected size of the splitting error
    print("## One-pass (k1) against converged (k8) in the matrix, at the end (the same steps)\n")
    print("| sigma_s | t (s) | same h | \\|x_c(k1) - x_c(k8)\\| (m) | \\|v_c(k1) - v_c(k8)\\| (m/s) | \\|v_c(k8)\\| | "
          "\\|v_c(k1) - v_c(k8)\\| / \\|v_c(k8)\\| | fall (k8) (m) |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- |")
    pairs = [(f"{sg}", f"v4_sigma_{sg}_k1", f"v4_sigma_{sg}_k8") for sg in gen.SIGMAS]
    pairs += [(f"{sg}, stride 1", f"v4_sigma_{sg}_k1_stride1", f"v4_sigma_{sg}_k8_stride1") for sg in gen.STRIDE1_SIGMAS]
    pairs += [(f"{sg}, stream", f"v4_stream_sigma_{sg}_k1", f"v4_stream_sigma_{sg}_k8") for sg in gen.STREAM_SIGMAS]
    pairs += [("300, stream, stride 1", "v4_stream_sigma_300_k1_stride1", "v4_stream_sigma_300_k8_stride1")]
    for label, an, bn in pairs:
        a, b = runs.get(an), runs.get(bn)
        if not (a and b and a.ok and b.ok):
            continue
        n = min(a.n, b.n)
        same = bool(np.all(a.L["h"][:n] == b.L["h"][:n]))
        dx, dv = diff_state(a, b, n)
        vb = float(np.linalg.norm(state(b, n)[1]))
        print(f"| {label} | {b.S['t'][n]:.5f} | {same} | {dx:.3e} | {dv:.3e} | {vb:.4e} | {dv / vb:.2e} | "
              f"{b.S['z_c'][0] - b.S['z_c'][n]:.4e} |")
    print()

    doc_tables(S, runs)
    sweeps_table(S, runs)
    split = splitting(runs)
    prose_numbers(S, runs, split)
    if json_out:
        Path(json_out).write_text(json.dumps({"runs": S, "splitting": split}, indent=1, default=float) + "\n")


RULES = [("tol", "R0 m_f"), ("tol_r2", "R2 m_f + m_a,f"), ("tol_r3", "R3 sqrt(m_f m_a,f)"), ("tol_r1a05", "R1 0.5 m_f"),
         ("tol_r1a2", "R1 2 m_f"), ("tol_r4", "R4 contact-aware")]


def sweeps_table(S, runs):
    """doc/aero-s3-measurements.md section 2.4: the sweeps to tolerance (the default stop test) against sigma_s and the beta
    rule: per run the mean, the first step's (no warm start) and the max, the steps by sweep count, the capped steps,
    mom_err / mom_err_bound on the converged steps, the fall after 10 steps (the converged run's beside it)."""
    print("## Sweeps to tolerance (k_max 8, the default stop test) against sigma_s and the beta rule\n")
    print("| sigma_s (g/m^2) | m_a / m | rule | sweeps: mean, first step, max | steps with 1, 2, 3 to 5, 6 to 8 sweeps | capped | "
          "mom_err / bound, converged steps (max) | fall / vacuum after 10 steps (k8: the converged run's) | ms a step |")
    print("| --- " * 9 + "|")
    for sg in gen.SIGMAS:
        k8 = S.get(f"v4_sigma_{sg}_k8")
        for v, label in RULES:
            n = f"v4_sigma_{sg}_{v}"
            if n not in S:
                continue
            s, L = S[n], runs[n].L
            sw = L["sweeps"].astype(int)
            b = [int(np.sum(sw == 1)), int(np.sum(sw == 2)), int(np.sum((sw >= 3) & (sw <= 5))), int(np.sum(sw >= 6))]
            print(f"| {sg} | {s['ratio_ma_m']:.3g} | {label} | {sw.mean():.3f}, {sw[0]}, {sw.max()} | {b[0]}, {b[1]}, {b[2]}, "
                  f"{b[3]} | {s['capped']} | {fmt(s.get('ratio_conv_max'), '.2g')} | {fmt(s['fall_ratio_10'], '.4f')} "
                  f"({fmt(k8['fall_ratio_10'] if k8 else None, '.4f')}) | {s['median_total_ms']:.0f} |")
    print()
    # R4 is R0 on this sheet (no contact pair, no known vertex): the same numbers but for the rule's code
    a, b = runs.get("v4_sigma_55_tol"), runs.get("v4_sigma_55_tol_r4")
    if a and b and a.ok and b.ok:
        timing = {"shell_ms", "air_ms", "robin_ms", "commit_ms", "total_ms", "beta_rule"}
        cols = [c for c in a.L if c not in timing]
        same_ledger = a.n == b.n and all(np.array_equal(a.L[c], b.L[c], equal_nan=True) for c in cols)
        same_sheet = a.n == b.n and all(np.array_equal(a.S[c], b.S[c], equal_nan=True) for c in a.S)
        print(f"R4 against R0 at 55 g/m^2: {a.n} and {b.n} steps; the ledgers' {len(cols)} non-timing columns but beta_rule "
              f"identical: {same_ledger}; sheet.csv identical: {same_sheet}\n")


def resid_median(r):
    """the median over the steps of max(r_p, r_d) over the default tolerance eps_a + eps_r dv"""
    L = r.L
    return float(np.median(np.maximum(L["r_p"], L["r_d"]) / (EPS_A + EPS_R * L["dv"])))


def doc_tables(S, runs):
    """doc/aero-s3-measurements.md sections 2.2, 2.3, 2.5, 2.6 and 2.7 in their own layouts, from the same summaries"""
    def get(n):
        return (S.get(n), runs[n] if n in runs and runs[n].ok else None)

    print("## Section 2.2: the staggered scheme\n")
    print("| sigma_s (g/m^2) | m_a / m | exit | steps | blown up: step, t (ms), speed | last good frame | alternation factor (ratios) "
          "| growth of speed_max per step (steps) | factor / (m_a / m) |")
    print("| --- " * 9 + "|")
    for sg in gen.SIGMAS:
        s, r = get(f"v4_sigma_{sg}_k0")
        if s is None:
            continue
        frames = r.meta["frames"]
        bu = (f"{s['blowup_step']}, {s['blowup_t'] * 1e3:.3g}, {s['blowup_why']}" if "blowup_step" in s
              else f"none (largest speed {s['speed_max']:.3g} m/s)")
        last = s["last_good_frame"] if "blowup_step" in s else frames
        alt = s.get("alternation")
        gr = f"{s['growth_per_step']:.3f} ({s['growth_steps']})" if "growth_per_step" in s else ""
        print(f"| {sg} | {s['ratio_ma_m']:.4g} | {s['exit']} | {s['steps']} | {bu} | {last} | "
              f"{fmt(alt, '.3f')} ({s.get('alternation_ratios', '-')}) | {gr} | {fmt(alt / s['ratio_ma_m'] if alt else None, '.3f')} |")
    print()

    print("## Section 2.3: one pass and converged\n")
    print("| sigma_s (g/m^2) | k1: capped steps | k1: mom_err / bound, converged steps; capped steps (max) | k1: max(r_p, r_d) / tol, "
          "median; max | k8: max(r_p, r_d) / tol, median; max | k8: median r_p, r_d (m/s) | k8: mom_err / default bound (max, mean) "
          "| largest speed (m/s) |")
    print("| --- " * 8 + "|")
    for sg in gen.SIGMAS:
        (s1, r1), (s8, r8) = get(f"v4_sigma_{sg}_k1"), get(f"v4_sigma_{sg}_k8")
        if s1 is None or s8 is None:
            continue
        print(f"| {sg} | {s1['capped']} | {fmt(s1.get('ratio_conv_max'), '.2g')}; {fmt(s1.get('ratio_capped_max'), '.2g')} | "
              f"{s1['resid_over_tol_median']:.2g}; {s1['resid_over_tol_max']:.4g} | {s8['resid_over_tol_median']:.2g}; "
              f"{s8['resid_over_tol_max']:.2g} | {np.median(r8.L['r_p']):.1e}, {np.median(r8.L['r_d']):.1e} | "
              f"{fmt(s8.get('ref_ratio_max'), '.2g')}, {fmt(s8.get('ref_ratio_mean'), '.1g')} | {max(s1['speed_max'], s8['speed_max']):.3f} |")
    print()
    print("| sigma_s (g/m^2) | m / (m + m_a) | k8: after 10 steps | k8: after 5 ms | k8: at the end | k1: after 10 steps, at the end | "
          "k8 - k1 at the end: \\|dx_c\\| (m), \\|dv_c\\| (m/s) | the fall at the end (mm) |")
    print("| --- " * 8 + "|")
    for sg in gen.SIGMAS:
        (s1, r1), (s8, r8) = get(f"v4_sigma_{sg}_k1"), get(f"v4_sigma_{sg}_k8")
        if s1 is None or s8 is None:
            continue
        n = min(r1.n, r8.n)
        dx, dv = diff_state(r1, r8, n)
        print(f"| {sg} | {s8['pred']:.4f} | {s8['fall_ratio_10']:.4f} ({100 * (s8['fall_ratio_10'] / s8['pred'] - 1):+.1f} %) | "
              f"{s8['fall_ratio_frame1']:.4f} | {s8['fall_ratio_end']:.4f} | {s1['fall_ratio_10']:.4f}, {s1['fall_ratio_end']:.4f} | "
              f"{dx:.1e}, {dv:.1e} | {(r8.S['z_c'][0] - r8.S['z_c'][n]) * 1e3:.3f} |")
    print()

    print("## Section 2.5: the phase pattern and the coupling at flowmap_stride 5 and 1\n")
    print("| run | phases 0, 1, 2, 3, 4 | phase 0 / phases 1 to 4 | steps averaged |")
    print("| --- | --- | --- | --- |")
    for n in ("v4_sigma_55_k8", "v4_sigma_55_k8_stride1", "v4_sigma_300_k8", "v4_sigma_300_k8_stride1", "v4_stream_sigma_30_k8",
              "v4_stream_sigma_300_k8", "v4_stream_sigma_300_k8_stride1"):
        s = S.get(n)
        if s is None or s["phase"] is None:
            continue
        ph = s["phase"]
        print(f"| {n} | " + ", ".join(f"{v:.3f}" for v in ph["per"].values()) + f" | {ph['p0_over_rest']:.3f} | {ph['steps']} |")
    print()
    print("| air, sigma_s (g/m^2) | stride | tol: sweeps (steps with one), capped, residual | k1: capped, residual | k8: residual | "
          "tol: mom_err max (kg m/s); / bound, max (converged steps) | k1: mom_err max (kg m/s); / bound, max (converged; capped) | "
          "k8: mom_err max (kg m/s); / default bound, max | k1 - k8 at the end: \\|dx_c\\| (m), \\|dv_c\\| (m/s) | "
          "tol: fall / vacuum, v_z,c at the end | tol: ms a step, of it the air's step |")
    print("| --- " * 11 + "|")
    for label, base in (("still, 55", "v4_sigma_55"), ("still, 300", "v4_sigma_300"), ("stream, 30", "v4_stream_sigma_30"),
                        ("stream, 300", "v4_stream_sigma_300")):
        for st, suf in (("5", ""), ("1", "_stride1")):
            (st_, rt), (s1, r1), (s8, r8) = get(base + "_tol" + suf), get(base + "_k1" + suf), get(base + "_k8" + suf)
            if st_ is None:
                continue
            gap = "-"
            if r1 is not None and r8 is not None:
                n = min(r1.n, r8.n)
                gap = "{:.1e}, {:.1e}".format(*diff_state(r1, r8, n))
            k1s = "-" if s1 is None else f"{s1['capped']}, {resid_median(r1):.3f}"
            k8s = "-" if s8 is None else f"{resid_median(r8):.4f}"
            # momentum (ruling 3): mom_err's max and its ratio to the bound, the run's own (tol, k1) or, with the stop test off
            # (k8), the default stop test's at the same steps (summarize's reference)
            tm = f"{st_['mom_err_max']:.2g}; {fmt(st_.get('ratio_conv_max'), '.2g')}"
            k1m = ("-" if s1 is None else f"{s1['mom_err_max']:.2g}; {fmt(s1.get('ratio_conv_max'), '.2g')}; "
                   f"{fmt(s1.get('ratio_capped_max'), '.2g')}")
            k8m = "-" if s8 is None else f"{s8['mom_err_max']:.2g}; {fmt(s8.get('ref_ratio_max'), '.2g')}"
            print(f"| {label} | {st} | {rt.L['sweeps'].mean():.3f} ({int(np.sum(rt.L['sweeps'] == 1))}), {st_['capped']}, "
                  f"{resid_median(rt):.3f} | {k1s} | {k8s} | {tm} | {k1m} | {k8m} | {gap} | {st_['fall_ratio_end']:.4f}, "
                  f"{st_['vz_end']:+.4f} | {st_['median_total_ms']:.0f}, {st_['median_air_ms']:.0f} |")
    print()

    a5, a6 = S.get("v4_sigma_55_k8"), S.get("v4_sigma_55_k8_l6")
    if a5 and a6:
        r5, r6 = runs["v4_sigma_55_k8"], runs["v4_sigma_55_k8_l6"]
        print("## Section 2.6: the L_b 6 twin\n")
        print("| | L_b 5 | L_b 6 |")
        print("| --- | --- | --- |")
        rows = [("walls (median)", lambda s, r: f"{np.median(r.L['n_walls']):.0f}"),
                ("m_a (the probe, step 0) (kg)", lambda s, r: f"{s['m_a']:.4e}"),
                ("m / (m + m_a)", lambda s, r: f"{s['pred']:.4f}"),
                ("fall / vacuum: after 10 steps, 5 ms, the end", lambda s, r: f"{s['fall_ratio_10']:.4f}, {s['fall_ratio_frame1']:.4f}, "
                                                                          f"{s['fall_ratio_end']:.4f}"),
                ("v_z,c at the end (m/s)", lambda s, r: f"{s['vz_end']:.4f}"),
                ("layer changes: steps off the flat wall count; single-step kicks (fall at them, mm)",
                 lambda s, r: f"{s['wall_change_steps']}; " + (f"{len(s['kicks'])} (" + ", ".join(f"{k[2] * 1e3:.2f}" for k in s["kicks"])
                                                               + ")" if s["kicks"] else "none")),
                ("median r_p, r_d after 8 sweeps (m/s)", lambda s, r: f"{np.median(r.L['r_p']):.1e}, {np.median(r.L['r_d']):.1e}"),
                ("max(r_p, r_d) / tol: median, max", lambda s, r: f"{s['resid_over_tol_median']:.2g}, {s['resid_over_tol_max']:.3g}"),
                ("mom_err max (kg m/s); against the default bound, max",
                 lambda s, r: f"{s['mom_err_max']:.2g}; {fmt(s.get('ref_ratio_max'), '.2g')}"),
                ("Poisson iterations: Robin solve (mean), commit",
                 lambda s, r: f"{np.median(r.L['poisson_iters_mean']):.0f}, {np.median(r.L['commit_iters']):.0f}"),
                ("ms a step (median, informal): total, shell, air, Robin, commit",
                 lambda s, r: ", ".join(f"{s['median_' + c]:.0f}" for c in ("total_ms", "shell_ms", "air_ms", "robin_ms", "commit_ms"))),
                ("phase pattern: phase 0 / phases 1 to 4", lambda s, r: f"{s['phase']['p0_over_rest']:.3f}")]
        for label, f in rows:
            print(f"| {label} | {f(a5, r5)} | {f(a6, r6)} |")
        print()

    print("## Section 2.7: the 6 m/s stream\n")
    print("| sigma_s (g/m^2) | coupling | exit | steps | blown up (step, ms; growth / step) or alternation | capped steps | "
          "max(r_p, r_d) / tol: median; phase 0, phases 1 to 4 | fall / vacuum: 10 steps, 5 ms, the end | v_z,c, v_x,c at the end "
          "(m/s) | walls |")
    print("| --- " * 10 + "|")
    for sg in gen.STREAM_SIGMAS:
        for v in ("k0", "k1", "k8"):
            s, r = get(f"v4_stream_sigma_{sg}_{v}")
            if s is None:
                continue
            L = r.L
            res = np.maximum(L["r_p"], L["r_d"]) / (EPS_A + EPS_R * L["dv"])
            ph = L["air_phase"].astype(int)
            per = [float(np.median(res[ph == k])) for k in range(5)]
            bu = (f"{s['blowup_step']}, {s['blowup_t'] * 1e3:.2f}; {fmt(s.get('growth_per_step'), '.3f')}" if "blowup_step" in s
                  else (f"alternation {s['alternation']:.3f}" if "alternation" in s else ""))
            fall_ = ("" if s["fall_ratio_10"] is None else
                     f"{s['fall_ratio_10']:.4f}, {s['fall_ratio_frame1']:.4f}, {s['fall_ratio_end']:.4f}")
            vel = "" if "blowup_step" in s else f"{s['vz_end']:+.4f}, {s['vx_end']:.4f}"
            print(f"| {sg} | {v} | {s['exit']} | {s['steps']} | {bu} | {s['capped']} | {np.median(res):.3g}; {per[0]:.3g}, "
                  f"{min(per[1:]):.3g} to {max(per[1:]):.3g} | {fall_} | {vel} | {s['walls_min']} to {s['walls_max']} |")
    print()


def sign_changes(a, b, h, t_max):
    """the times (s) at which v_z,c(k1) - v_z,c(k8) changes sign up to t_max, the pair a, b at the fixed step h"""
    out, prev = [], None
    for k in range(1, min(a.n, b.n, int(round(t_max / h))) + 1):
        s = a.S["vz_c"][k] - b.S["vz_c"][k] > 0
        if prev is not None and s != prev:
            out.append(float(b.S["t"][k]))
        prev = s
    return out


def prose_numbers(S, runs, split):
    """the numbers doc/aero-s3-measurements.md section 2 quotes from the runs beyond its tables, from the same runs (the probe of
    section 2.1 aside: its logs are in output/s3/task8/probe/)"""
    def get(n):
        return runs[n] if n in runs and runs[n].ok else None

    print("## The prose's numbers (doc/aero-s3-measurements.md section 2)\n")
    # 2.1: the probe's added mass at the first step, per air
    for air in sorted({s["air"] for s in S.values()}):
        vals = sorted({float(f"{s['m_a']:.7g}") for s in S.values() if s["air"] == air})
        print(f"- 2.1 m_a at the first step, {air}: " + ", ".join(f"{v:.7g}" for v in vals) + " kg")
    # 2.1: the cost of the dearest runs over their whole records (v4_sigma_10_k8 and v4_sigma_30_k1 were made at 0.1 s, before
    # the matrix went to 0.05 s: their ledgers are read in full here) with their wall times (run.json), and the matrix's step
    # cost (the medians of its tables)
    for n, cut in (("v4_sigma_10_k8", 1500), ("v4_sigma_30_k1", None), ("v4_sigma_30_k8", None),
                   (f"v4_split_sigma_{gen.SPLIT_SIGMA}_h25_k8", None)):
        r = get(n)
        if r is None:
            continue
        t = read_csv(run_dir(n) / "ledger.csv")["total_ms"]
        segs = [(0, t.size)] if cut is None else [(0, cut), (cut, t.size)]
        print(f"- 2.1 {n}: {t.size} steps in {r.info.get('wall_s', float('nan')):.0f} s (run.json); total_ms "
              + "; ".join(f"steps {a} to {b - 1} median {np.median(t[a:b]):.0f}, mean {np.mean(t[a:b]):.0f}" for a, b in segs))
    for v in ("k1", "k8"):
        ms = [S[f"v4_sigma_{sg}_{v}"]["median_total_ms"] for sg in gen.SIGMAS if f"v4_sigma_{sg}_{v}" in S]
        if ms:
            print(f"- 2.1 the still-air matrix's {v} runs: median total_ms {min(ms):.0f} to {max(ms):.0f} a step")
    # 2.2: the blown-up staggered runs: the centre's first velocities, and the largest vertex speed over the centre's during the
    # growth (the 10 steps before the blow-up)
    for sg in gen.SIGMAS:
        s, r = S.get(f"v4_sigma_{sg}_k0"), get(f"v4_sigma_{sg}_k0")
        if s is None or "blowup_step" not in s:
            continue
        bi = int(np.flatnonzero(r.L["step"] == s["blowup_step"])[0])
        vz = r.S["vz_c"][1:bi + 1]
        q = (r.S["speed_max"][1:bi + 1] / np.abs(vz))[max(2, bi - 10):bi]
        print(f"- 2.2 v4_sigma_{sg}_k0: v_z,c after steps 0 to {min(bi, 7) - 1}: " + ", ".join(f"{x:+.2e}" for x in vz[:min(bi, 7)])
              + f"; speed_max / |v_z,c| over the 10 steps before the blow-up (from step 2 on) {q.min():.2f} to {q.max():.2f}")
    # 2.3: the one-pass and converged runs' redo, flagged and wall check; their median r_d
    names = [f"v4_sigma_{sg}_{v}" for sg in gen.SIGMAS for v in ("k1", "k8") if f"v4_sigma_{sg}_{v}" in S]
    if names:
        print(f"- 2.3 the still-air k1 and k8 runs: redo {sum(S[n]['redo'] for n in names)}, flagged "
              f"{sum(S[n]['flagged'] for n in names)}, wall_move_cells max {max(S[n]['wall_move_max'] for n in names):.3f}")
        print("- 2.3 median r_d (m/s), k1 and k8: " + "; ".join(
            f"{sg}: {np.median(get(f'v4_sigma_{sg}_k1').L['r_d']):.2e}, {np.median(get(f'v4_sigma_{sg}_k8').L['r_d']):.2e}"
            for sg in gen.SIGMAS if get(f"v4_sigma_{sg}_k1") is not None and get(f"v4_sigma_{sg}_k8") is not None))
    # 2.3, 2.4: the layer changes: the kicks (single steps whose force exceeds 3 times the local median; a stiff flat sheet
    # crosses a plane of cell centres in one step) with the change of the centre's speed |v_z,c| over the kick's step, the kicks
    # within 2 steps of each other taken as one crossing (the change over all its steps), and the soft sheets' crossings (steps
    # off the flat wall count)
    for sg in gen.SIGMAS:
        s, r = S.get(f"v4_sigma_{sg}_k8"), get(f"v4_sigma_{sg}_k8")
        if s is None:
            continue
        parts, groups = [], []
        for (step, t_, fall_, factor) in s["kicks"]:
            k = int(np.flatnonzero(r.L["step"] == step)[0])
            vb, va = r.S["vz_c"][k], r.S["vz_c"][k + 1]
            parts.append(f"step {step} (fall {fall_ * 1e3:.2f} mm, {factor:.0f} x the local force): |v_z,c| "
                         f"{100 * (abs(va) - abs(vb)) / abs(vb):+.2f} %")
            if groups and step - groups[-1][-1] <= 2:
                groups[-1].append(step)
            else:
                groups.append([step])
        cross = []
        for g in groups:
            k0 = int(np.flatnonzero(r.L["step"] == g[0])[0])
            k1 = int(np.flatnonzero(r.L["step"] == g[-1])[0])
            vb, va = r.S["vz_c"][k0], r.S["vz_c"][k1 + 1]
            cross.append(f"steps {g[0]} to {g[-1]} {100 * (abs(va) - abs(vb)) / abs(vb):+.2f} %")
        print(f"- 2.3 v4_sigma_{sg}_k8: {s['wall_change_steps']} steps off the flat wall count; kicks: "
              + ("; ".join(parts) if parts else "none") + ("; per crossing: " + ", ".join(cross) if cross else ""))
    # 2.4: the tol runs' steps of 3 or more sweeps (from step 1 on): how many have a wall count off the run's most common one,
    # their flow-map phases, and how many are probe steps
    for sg in gen.SIGMAS:
        r = get(f"v4_sigma_{sg}_tol")
        if r is None:
            continue
        L = r.L
        walls = L["n_walls"].astype(int)
        vals, counts = np.unique(walls, return_counts=True)
        mode = vals[np.argmax(counts)]
        sel = np.flatnonzero(L["sweeps"][1:] >= 3) + 1
        ph = Counter(L["air_phase"][sel].astype(int).tolist())
        print(f"- 2.4 v4_sigma_{sg}_tol: steps with 3 or more sweeps {sel.size}, of them off the flat wall count "
              f"{int(np.sum(walls[sel] != mode))}, at the phases {dict(sorted(ph.items()))}, probe steps "
              f"{int(np.sum(L['probe'][sel] == 1))}")
    # 2.4, 2.9: momentum on the steps that passed the stop test, over every run that has such steps
    conv = [(n, s) for n, s in S.items() if s.get("ratio_conv_n")]
    if conv:
        worst = max(conv, key=lambda x: x[1]["ratio_conv_max"])
        print(f"- 2.4 runs with steps that passed the stop test: {len(conv)} ({sum(1 for n, s in conv if s['variant'] == 'k1')} "
              f"one-pass, {sum(1 for n, s in conv if s['variant'].startswith('tol'))} tol); such steps with mom_err > "
              f"mom_err_bound: {sum(s['ratio_conv_over1'] for n, s in conv)}; the largest mom_err / bound "
              f"{worst[1]['ratio_conv_max']:.3g} ({worst[0]})")
    # 2.5: the stream tol runs' sweeps per flow-map phase (stride 5)
    for sg in gen.STREAM_SIGMAS:
        r = get(f"v4_stream_sigma_{sg}_tol")
        if r is None:
            continue
        ph = r.L["air_phase"].astype(int)
        print(f"- 2.5 v4_stream_sigma_{sg}_tol: sweeps per phase 0 to 4 "
              + ", ".join(f"{np.mean(r.L['sweeps'][ph == k]):.2f}" for k in range(5)))
    # 2.7: the stream pairs: the converged run's first layer change (its first step off the flat sheet's 676 walls, and its
    # first kick), the first time the two runs' v_z,c differ by more than 1e-5 m/s, and the converged run's largest speed jump
    # (over 20 steps)
    for sg in gen.STREAM_SIGMAS:
        s8, a, b = S.get(f"v4_stream_sigma_{sg}_k8"), get(f"v4_stream_sigma_{sg}_k1"), get(f"v4_stream_sigma_{sg}_k8")
        if a is None or b is None:
            continue
        kw = np.flatnonzero(b.L["n_walls"].astype(int) != 676)
        first = (f"step {int(b.L['step'][kw[0]])}, {b.S['t'][kw[0] + 1] * 1e3:.2f} ms, the centre's fall "
                 f"{(b.S['z_c'][0] - b.S['z_c'][kw[0] + 1]) * 1e3:.2f} mm" if kw.size else "none")
        kick = (f"step {s8['kicks'][0][0]}, {s8['kicks'][0][1] * 1e3:.2f} ms, {s8['kicks'][0][3]:.0f} x the local force"
                if s8["kicks"] else "none")
        n = min(a.n, b.n)
        dv = np.abs(a.S["vz_c"][1:n + 1] - b.S["vz_c"][1:n + 1])
        k = np.flatnonzero(dv > 1e-5)
        sp = b.S["speed_max"][1:n + 1]
        k10 = int(np.searchsorted(b.S["t"][1:n + 1], 0.01))   # from 10 ms on: the start's own rise is the fall's
        rise = sp[k10 + 20:] - sp[k10:-20]
        kj = k10 + int(np.argmax(rise))
        print(f"- 2.7 v4_stream_sigma_{sg}: k8's first step off 676 walls: {first}; its first kick: {kick}; "
              f"|v_z,c(k1) - v_z,c(k8)| first above 1e-5 m/s at t = "
              f"{(b.S['t'][k[0] + 1] * 1e3 if k.size else float('nan')):.1f} ms, before it at most "
              f"{dv[:k[0]].max() if k.size else dv.max():.1e} m/s; the converged run's largest rise of speed_max over 20 steps "
              f"from 10 ms on: {sp[kj]:.3f} -> {sp[kj + 20]:.3f} m/s from {b.S['t'][kj + 1] * 1e3:.1f} to "
              f"{b.S['t'][kj + 21] * 1e3:.1f} ms")
    # 2.8: the expected size, the matrix's own one-pass difference at h0 over the first 25 ms (before its first layer change)
    a, b = get(f"v4_sigma_{gen.SPLIT_SIGMA}_k1"), get(f"v4_sigma_{gen.SPLIT_SIGMA}_k8")
    if a is not None and b is not None:
        d = [diff_state(a, b, k) for k in range(1, min(a.n, b.n) + 1) if b.S["t"][k] <= 0.025 * (1.0 + 1e-12)]
        print(f"- 2.8 the expected size: v4_sigma_{gen.SPLIT_SIGMA}_k1 against v4_sigma_{gen.SPLIT_SIGMA}_k8 (h0 "
              f"{a.meta['h0']:g} s) over the first 25 ms: \\|dv_c\\| at most {max(x[1] for x in d):.2e} m/s (median "
              f"{np.median([x[1] for x in d]):.2e}), \\|dx_c\\| at most {max(x[0] for x in d):.2e} m")
    # 2.8: the splitting runs
    pair, starts = {}, []
    for h_us in gen.SPLIT_STEPS_US:
        a, b = get(f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k1"), get(f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k8")
        if a is None or b is None:
            continue
        pair[h_us] = (a, b)
        h = h_us / 1e6
        walls = b.L["n_walls"].astype(int)
        res1 = np.maximum(a.L["r_p"], a.L["r_d"]) / (EPS_A + EPS_R * a.L["dv"])
        res8 = np.maximum(b.L["r_p"], b.L["r_d"]) / (EPS_A + EPS_R * b.L["dv"])
        f1 = a.L["J_norm"] / a.L["h"]
        windows, start = [], None
        for k in range(b.n):
            if walls[k] != 676 and start is None:
                start = k
            if walls[k] == 676 and start is not None:
                windows.append((start, k - 1))
                start = None
        if windows:
            starts.append(float(b.S["t"][windows[0][0] + 1]))
        # the first crossing: |v_c(k1) - v_c(k8)| at the first window's start (the end of the step before it), at its end (the
        # end of its last step) and its largest within it
        jump = ""
        if windows:
            w0, w1 = windows[0]
            before, after = diff_state(a, b, w0)[1], diff_state(a, b, w1 + 1)[1]
            inside = max(diff_state(a, b, k + 1)[1] for k in range(w0, w1 + 1))
            jump = (f"; \\|dv_c\\| at the first window's start {before:.2e} m/s, at its end {after:.2e} m/s, its largest within "
                    f"it {inside:.2e} m/s")
        h0_kept = float(json.loads((run_dir(f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k8") / "resolved_config.json").read_text())
                        ["coupling"]["h0"])
        dev = float(max(np.max(np.abs(a.L["h"] - h0_kept)), np.max(np.abs(b.L["h"] - h0_kept))) / h0_kept)
        sa, sb = S[a.name], S[b.name]
        print(f"- 2.8 h = {h_us} us: the kept runs' h0 {h0_kept!r} s, h = h0 to {dev:.1e} relative; redo, flagged "
              f"{sa['redo'] + sb['redo']}, {sa['flagged'] + sb['flagged']}; the largest vertex speed "
              f"{max(sa['speed_max'], sb['speed_max']):.3f} m/s; \\|dv_c\\| after the first step {diff_state(a, b, 1)[1]:.2e} m/s; "
              f"k1 capped {int(a.L['capped'].sum())}, of them off the flat wall count "
              f"{int(np.sum((a.L['capped'] == 1) & (a.L['n_walls'] != 676)))}; k1 residual / tol max {res1.max():.0f}; k1 force "
              f"J_norm / h max over its median {f1.max() / np.median(f1):.1f}; k8 residual / tol median {np.median(res8):.2e}, "
              f"steps over 1 {int(np.sum(res8 > 1))} (max {res8.max():.2f}); layer-change windows (ms) "
              + ", ".join(f"{b.S['t'][x + 1] * 1e3:.1f} to {b.S['t'][y + 1] * 1e3:.1f}" for x, y in windows)
              + jump + "; v_z,c(k1) - v_z,c(k8) changes sign up to 30 ms at (ms) "
              + ", ".join(f"{x * 1e3:.2f}" for x in sign_changes(a, b, h, 0.03)))
    if split and starts and len(pair) == 3:
        t_cross = min(starts)
        hist_ = split["history"]
        # the margins at the table's times: before the first layer change (rows not below the floor), the rows below the floor,
        # the differences below one floor after it, and at T
        pre = [q for q in hist_ if q["t"] < t_cross]
        for key, name in (("v", "dv"), ("x", "dx")):
            ok = [q for q in pre if not q[f"below_{key}"]]
            lo_f = min(ok, key=lambda q: q[f"margin_{key}"][0])
            lo_r = min(ok, key=lambda q: q[f"margin_{key}"][1])
            below = [f"{q['t'] * 1e3:g} ms" for q in hist_ if q[f"below_{key}"]]
            one = [f"{q['t'] * 1e3:g} ms (float {q[f'margin_{key}'][0]:.3g}, sqrt(N) {q[f'margin_{key}'][1]:.3g})"
                   for q in hist_ if not q[f"below_{key}"] and min(q[f"margin_{key}"]) < 1.0]
            last = hist_[-1]
            print(f"- 2.8 {name} over its floors (the smallest over the three h, the table's times): before the first layer change "
                  f"({t_cross * 1e3:.1f} ms), the rows not below the floor: float {lo_f[f'margin_{key}'][0]:.3g} "
                  f"({lo_f['t'] * 1e3:g} ms), sqrt(N) {lo_r[f'margin_{key}'][1]:.3g} ({lo_r['t'] * 1e3:g} ms); below the floor "
                  f"(below every floor): {', '.join(below) or 'none'}; below one floor: {', '.join(one) or 'none'}; at T: float "
                  f"{last[f'margin_{key}'][0]:.3g}, sqrt(N) {last[f'margin_{key}'][1]:.3g}")
        # the orders on a 0.5 ms grid up to the first layer change, and between the first two sign changes of v_z,c(k1) -
        # v_z,c(k8) (the grid points at least 0.5 ms from every step's sign changes): the pairs, and a first-order error with a
        # second-order part, e = a h + b h^2 through the 50 and 25 us differences: b h / a at 100 us, and its e(100 us) over
        # the measured one
        hs = sorted(pair, reverse=True)
        grid = [0.0005 * j for j in range(1, int(t_cross / 0.0005) + 1) if 0.0005 * j < t_cross]

        def diffs(t):
            out = []
            for h_us in hs:
                a, b = pair[h_us]
                out.append(diff_state(a, b, int(round(t / (h_us / 1e6)))))
            return out
        rows_v, rows_x = [], []
        for t in grid:
            d = diffs(t)
            rows_v.append([math.log2(d[i][1] / d[i + 1][1]) for i in range(2)])
            rows_x.append([math.log2(d[i][0] / d[i + 1][0]) for i in range(2)])
        print("- 2.8 the pairs' orders (100/50, 50/25 us) every 0.5 ms before the first layer change, dv: "
              + ", ".join(f"{t * 1e3:g}: {o[0]:.2f}/{o[1]:.2f}" for t, o in zip(grid, rows_v)))
        print(f"- 2.8 the same, dx: from {min(min(o) for o in rows_x):.2f} to {max(max(o) for o in rows_x):.2f}")
        sc = {h_us: sign_changes(pair[h_us][0], pair[h_us][1], h_us / 1e6, t_cross) for h_us in hs}
        if all(len(v) >= 2 for v in sc.values()):
            # the first two sign changes common to every step: those of the coarsest step (the finest flickers near 15 ms)
            c1, c2 = sc[hs[0]][0], sc[hs[0]][1]
            near = [x for v in sc.values() for x in v]
            lobe = [t for t in grid if c1 < t < c2 and min(abs(t - x) for x in near) >= 0.0005 - 1e-12]
            pv = [o for t, o in zip(grid, rows_v) if t in lobe]
            fits = []
            for t in lobe:
                d = diffs(t)
                e100, e50, e25 = d[0][1], d[1][1], d[2][1]
                bb = (e50 - 2.0 * e25) / 1250.0          # per us^2
                aa = (e25 - 625.0 * bb) / 25.0           # per us
                fits.append((bb * 100.0 / aa, (100.0 * aa + 1e4 * bb) / e100))
            print(f"- 2.8 between the first two sign changes at h = {hs[0]} us ({c1 * 1e3:.2f} and {c2 * 1e3:.2f} ms), every 0.5 ms "
                  f"from {lobe[0] * 1e3:g} to {lobe[-1] * 1e3:g} ms: dv pairs {min(o[0] for o in pv):.2f} to {max(o[0] for o in pv):.2f} "
                  f"(100/50) and {min(o[1] for o in pv):.2f} to {max(o[1] for o in pv):.2f} (50/25); e = a h + b h^2 through the "
                  f"50 and 25 us differences: b h / a at 100 us {min(f[0] for f in fits):.2f} to {max(f[0] for f in fits):.2f}, its "
                  f"e(100 us) over the measured {min(f[1] for f in fits):.3f} to {max(f[1] for f in fits):.3f}")
    print()


def state(r, k):
    """(x_c, v_c) after k steps (sheet.csv row k)"""
    S = r.S
    return (np.array([S["x_c"][k], S["y_c"][k], S["z_c"][k]]), np.array([S["vx_c"][k], S["vy_c"][k], S["vz_c"][k]]))


def diff_state(a, b, k):
    xa, va = state(a, k)
    xb, vb = state(b, k)
    return float(np.linalg.norm(xa - xb)), float(np.linalg.norm(va - vb))


def splitting(runs):
    print("## The splitting error at a fixed step (one-pass k1 against converged k8, the same h)\n")
    rows = []
    for h_us in gen.SPLIT_STEPS_US:
        a = runs.get(f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k1")
        b = runs.get(f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k8")
        if not (a and b and a.ok and b.ok):
            print(f"h = {h_us} us: not run\n")
            continue
        h = h_us / 1e6
        T = gen.SPLIT_FRAMES * gen.DT
        done = abs(a.S["t"][-1] - T) <= 1e-12 * T and abs(b.S["t"][-1] - T) <= 1e-12 * T and a.n == b.n
        off_h = int(np.sum(np.abs(a.L["h"] - h) > 1e-6 * h) + np.sum(np.abs(b.L["h"] - h) > 1e-6 * h))
        dx, dv = diff_state(a, b, a.n) if done else (float("nan"), float("nan"))
        dJ = abs(float(np.sum(a.L["J_norm"]) - np.sum(b.L["J_norm"])))
        xb, vb = state(b, b.n)
        v_vac = G * T
        air_share = abs(v_vac - abs(vb[2]))
        floor_float_v = FLOAT_FLOOR * air_share
        floor_float_x = floor_float_v * T
        floor_rel = REL_TOL * v_vac
        res = np.maximum(b.L["r_p"], b.L["r_d"])
        conv = float(np.sum(res))                                  # coherent: every step's largest wall residual adds up
        conv_rw = float(math.sqrt(b.n) * np.median(res))           # a random walk of the median residual
        rows.append({"h_us": h_us, "h": h, "steps": a.n, "done": done, "off_h_steps": off_h, "dx": dx, "dv": dv, "dJ": dJ,
                     "sumJ": float(np.sum(b.L["J_norm"])), "vz": float(vb[2]), "fall": float(b.S["z_c"][0] - xb[2]),
                     "floor_float_v": floor_float_v, "floor_float_x": floor_float_x, "floor_rel_v": floor_rel,
                     "k8_resid_sum": conv, "k8_resid_rw": conv_rw, "k8_resid_max": float(np.max(res)),
                     "k1_sweeps_hist": dict(Counter(a.L["sweeps"].astype(int).tolist())),
                     "a_priori_binds": int(np.sum(a.L["h"] < h * (1 - 1e-6)) + np.sum(b.L["h"] < h * (1 - 1e-6)))})
    if not rows:
        return None
    print("| h (us) | steps | completed at T | steps with h != h0 | \\|dx_c\\| (m) | \\|dv_c\\| (m/s) | \\|d sum J_norm\\| (kg m/s) | "
          "float floor: v, x | rel_tol floor (v) | k8 residual: sum, sqrt(N) median, max | v_c,z (k8) | fall (k8) | sum J_norm (k8) |")
    print("| --- " * 13 + "|")
    for q in rows:
        print(f"| {q['h_us']} | {q['steps']} | {q['done']} | {q['off_h_steps']} | {q['dx']:.4e} | {q['dv']:.4e} | {q['dJ']:.4e} | "
              f"{q['floor_float_v']:.2e}, {q['floor_float_x']:.2e} | {q['floor_rel_v']:.1e} | {q['k8_resid_sum']:.2e}, "
              f"{q['k8_resid_rw']:.2e}, {q['k8_resid_max']:.2e} | {q['vz']:.6f} | {q['fall']:.6e} | {q['sumJ']:.6e} |")
    print()
    orders = {}
    for key in ("dx", "dv", "dJ"):
        e = [q[key] for q in rows]
        hs = [q["h"] for q in rows]
        orders[key] = order_of(hs, e)
        print(f"order of {key} at T: neighbours " + ", ".join(f"{p:.3f}" for p in orders[key]["pairs"]) +
              f"; least squares {orders[key]['slope']:.3f}")
    print()
    # the same at earlier times (sheet.csv has every step; t a whole number of the three steps)
    # the floors at each time, at the finest step (the most steps): S2's float floor on the air's share of the centre's
    # velocity, 1.243e-7 |g t - |v_c,z(t)||, and the converged run's residual as a random walk, sqrt(k) median max(r_p, r_d)
    times = [0.001, 0.0025, 0.005, 0.01, 0.015, 0.02, 0.025, 0.03, 0.035, 0.04, 0.05, 0.075, 0.1]
    # the margins: the smallest difference over the three h against each floor; a row with a difference below every floor reads
    # "below the floor" (the brief), not an order
    print("| t (s) | " + " | ".join(f"\\|dv_c\\|, h = {q['h_us']} us" for q in rows) + " | order dv (pairs; slope) | " +
          " | ".join(f"\\|dx_c\\|, h = {q['h_us']} us" for q in rows) + " | order dx (pairs; slope) | "
          "floor dv: float; k8 sqrt(N) (finest h) | floor dx: the same times t | smallest difference / floor: dv (float, "
          "sqrt(N)); dx (float, sqrt(N)) |")
    print("| --- " * (6 + 2 * len(rows)) + "|")
    history = []
    for t in times:
        ev, ex = [], []
        floor_float = floor_rw = float("nan")
        for h_us in [q["h_us"] for q in rows]:
            a = runs[f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k1"]
            b = runs[f"v4_split_sigma_{gen.SPLIT_SIGMA}_h{h_us}_k8"]
            k = int(round(t / (h_us / 1e6)))
            ok = k <= min(a.n, b.n) and abs(a.S["t"][k] - t) <= 1e-9 and abs(b.S["t"][k] - t) <= 1e-9
            dx, dv = diff_state(a, b, k) if ok else (float("nan"), float("nan"))
            ev.append(dv)
            ex.append(dx)
            if ok:   # the last (finest) step's floors are kept
                floor_float = FLOAT_FLOOR * abs(G * t - abs(b.S["vz_c"][k]))
                floor_rw = math.sqrt(k) * float(np.median(np.maximum(b.L["r_p"][:k], b.L["r_d"][:k])))
        hs = [q["h"] for q in rows]
        ov, ox = order_of(hs, ev), order_of(hs, ex)
        mv = (min(ev) / floor_float, min(ev) / floor_rw)
        mx = (min(ex) / (floor_float * t), min(ex) / (floor_rw * t))
        below_v, below_x = max(mv) < 1.0, max(mx) < 1.0
        history.append({"t": t, "dv": ev, "dx": ex, "order_dv": ov, "order_dx": ox, "floor_float_v": floor_float,
                        "floor_rw_v": floor_rw, "margin_v": mv, "margin_x": mx, "below_v": below_v, "below_x": below_x})

        def order_cell(o, below):
            return "below the floor" if below else f"{', '.join(f'{p:.2f}' for p in o['pairs'])}; {o['slope']:.2f}"
        print(f"| {t:g} | " + " | ".join(f"{x:.3e}" for x in ev) + f" | {order_cell(ov, below_v)} | " +
              " | ".join(f"{x:.3e}" for x in ex) + f" | {order_cell(ox, below_x)} | "
              f"{floor_float:.1e}; {floor_rw:.1e} | {floor_float * t:.1e}; {floor_rw * t:.1e} | "
              f"{margin(mv[0])}, {margin(mv[1])}; {margin(mx[0])}, {margin(mx[1])} |")
    print()
    return {"rows": rows, "orders": orders, "history": history}


def margin(x):
    """a difference over a floor, as the doc prints it: two digits below 10, whole numbers above"""
    return f"{x:#.2g}" if x < 10 else f"{x:.0f}"


def order_of(hs, e):
    """log2 of the error ratio between neighbouring steps (h, h/2) and the least-squares slope of log e against log h"""
    pair = [math.log2(e[i] / e[i + 1]) if e[i] > 0 and e[i + 1] > 0 else float("nan") for i in range(len(e) - 1)]
    ok = len(e) >= 2 and all(x > 0 and math.isfinite(x) for x in e)
    slope = float(np.polyfit(np.log(hs), np.log(e), 1)[0]) if ok else float("nan")
    return {"pairs": pair, "slope": slope}


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    pr = sub.add_parser("run")
    pr.add_argument("names", nargs="*")
    pr.add_argument("--force", action="store_true")
    pp = sub.add_parser("report")
    pp.add_argument("--json")
    pp.add_argument("--full", action="store_true", help="every run to its end, not cut at its scene's duration")
    a = p.parse_args()
    if a.cmd == "run":
        cmd_run(a.names, a.force)
    else:
        global FULL
        FULL = a.full
        report(a.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
