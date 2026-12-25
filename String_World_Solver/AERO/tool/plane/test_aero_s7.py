"""Tests of tool/aero_s7.py (S7 section 4): the directory comparison of the byte checks, the cost row (section 4.3), the per-item
row, the invariants of section 3.3, the V4 order test (section 5.8 item 3) and the nsys range fractions, on hand-made files; the run
driver with a stand-in for aero_run. No GPU, no aero_run."""
from __future__ import annotations

import csv
import json
import os
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

TOOL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if TOOL not in sys.path:
    sys.path.insert(0, TOOL)
import aero_s7 as s7  # noqa: E402


def write_csv(path, cols, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            w.writerow(r)


def test_read_csv_drops_a_last_row_cut_short(tmp_path, capsys):
    p = tmp_path / "ledger.csv"
    p.write_bytes(b"step,t,h\n0,0,0.001\n1,0.001,0.001\n2,0.0")   # a run killed while a row was half written
    L = s7.read_csv(p)
    assert list(L["step"]) == [0, 1] and list(L["h"]) == [0.001, 0.001]
    assert "the last row is cut short (5 bytes without a newline): dropped" in capsys.readouterr().err
    p.write_bytes(b"step,t,h\n0,0,0.001\n")                    # a whole file: read as it is, no warning
    assert list(s7.read_csv(p)["step"]) == [0] and capsys.readouterr().err == ""


def test_read_csv_no_header_names_the_callers_path(tmp_path, capsys):
    p = tmp_path / "ledger.csv"
    p.write_bytes(b"step,t,h")                                 # no newline at all: no header (Task 17's re-review N-4)
    with pytest.raises(ValueError) as e:
        s7.read_csv(p)
    assert str(p) in str(e.value) and "no header" in str(e.value)


def test_compare_run_dirs_counts_bgeo_and_stats(tmp_path):
    ref, new = tmp_path / "ref", tmp_path / "new"
    for d in (ref, new):
        d.mkdir()
        (d / "surface_0.bgeo").write_bytes(b"abc")
        (d / "surface_1.bgeo").write_bytes(b"def")
    (new / "surface_1.bgeo").write_bytes(b"deX")
    cols = ["frame", "energy", "time_ms", "gpu_mem_mb"]
    write_csv(ref / "stats.csv", cols, [[0, 1.5, 3.0, 10], [1, 2.5, 4.0, 10]])
    write_csv(new / "stats.csv", cols, [[0, 1.5, 9.0, 11], [1, 2.5000001, 4.0, 10]])
    out = s7.compare_run_dirs(ref, new)
    assert (out["ref_files"], out["identical"], out["differ"], out["missing"]) == (2, 1, 1, 0)
    assert out["stats_cells_differ"] == 1        # energy differs; time_ms and gpu_mem_mb are timing columns


def test_cost_row_from_a_ledger(tmp_path):
    n = 40   # 2 frames of 20 steps of 2.5e-4 s
    h = np.full(n, 2.5e-4)
    t = np.concatenate([[0.0], np.cumsum(h)])[:-1]
    L = {"step": np.arange(n), "t": t, "h": h, "sweeps": np.full(n, 4), "shell_solves": np.full(n, 5),
         "shell_newton": np.full(n, 28), "shell_pcg_iters": np.full(n, 4000), "poisson_iters_mean": np.full(n, 23.0),
         "commit_iters": np.full(n, 28), "shell_ms": np.full(n, 200.0), "air_ms": np.full(n, 60.0), "robin_ms": np.full(n, 60.0),
         "commit_ms": np.full(n, 20.0), "total_ms": np.full(n, 341.0), "n_walls": np.full(n, 3500)}
    row = s7.cost_row(L, dt=5e-3)
    assert row["steps"] == 40 and row["steps_per_frame"] == 20
    assert row["ms_mean"] == pytest.approx(341.0) and row["driver_ms"] == pytest.approx(1.0)
    assert row["min_per_sim_s"] == pytest.approx(341.0 * 4000 / 1000 / 60)
    assert row["poisson_robin"] == pytest.approx(23.0) and row["robin_solves"] == pytest.approx(5.0)


def test_cost_row_reads_the_adaptation_passes():
    """section 4.3's adaptation passes a step: the air ledger's adapt_passes (Task 8's column) averaged over the steps; None without it"""
    n = 40
    h = np.full(n, 2.5e-4)
    t = np.concatenate([[0.0], np.cumsum(h)])[:-1]
    L = {"step": np.arange(n), "t": t, "h": h, "sweeps": np.full(n, 4), "shell_solves": np.full(n, 5),
         "shell_newton": np.full(n, 28), "shell_pcg_iters": np.full(n, 4000), "poisson_iters_mean": np.full(n, 23.0),
         "commit_iters": np.full(n, 28), "shell_ms": np.full(n, 200.0), "air_ms": np.full(n, 60.0), "robin_ms": np.full(n, 60.0),
         "commit_ms": np.full(n, 20.0), "total_ms": np.full(n, 341.0), "n_walls": np.full(n, 3500)}
    A = {"step": np.arange(n), "adapt_passes": np.array([2, 4] * (n // 2))}
    assert s7.cost_row(L, dt=5e-3, A=A)["adapt_passes"] == pytest.approx(3.0)
    assert s7.cost_row(L, dt=5e-3)["adapt_passes"] is None
    assert s7.cost_row(L, dt=5e-3, A={"step": np.arange(n)})["adapt_passes"] is None   # an air ledger from before Task 8


def test_invariants_flag_each_rule(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    n = 10
    cols = ["step", "t", "h", "redo", "flagged", "wall_move_cells", "n_pockets", "capped", "mom_err", "mom_err_bound", "leak_sum_m3",
            "leak_max_m3", "poisson_resid_max", "r_p"]
    rows = [[i, i * 2.5e-4, 2.5e-4, 0, 0, 0.3, 0, 0, 1e-9, 1e-8, 0, 0, 5e-7, 1e-7] for i in range(n)]
    rows[4][6] = 1                                  # a pocket at step 4
    rows[7][8] = 1e-7                               # mom_err above its bound on a converged step
    write_csv(run / "ledger.csv", cols, rows)
    write_csv(run / "stats.csv", ["frame", "max_penetration", "hit_cap"], [[i, -1e30, 0] for i in range(n)])
    (run / "aero_run.log").write_text("frame 1 ...\n", encoding="utf-8")
    got = {r["name"]: r for r in s7.check_invariants(run)}
    assert not got["no pocket"]["ok"] and "step 4" in got["no pocket"]["detail"]
    assert not got["momentum"]["ok"] and "step 7" in got["momentum"]["detail"]
    assert got["no penetration"]["ok"] and got["no leak"]["ok"] and got["no redo, no flag"]["ok"]
    assert got["the step's CFL number"]["detail"].startswith("not recorded")   # no cfl column before Task 2


def test_invariants_read_the_robin_tolerance(tmp_path):
    """S7 phase 2 Task 3 (section 3.3's Poisson row: "the commit's residual <= 1e-6; each Robin solve's <= its own tolerance
    (robin_tol_max)"; Annex C's Review Focus 8): poisson_resid_max <= max(robin_tol_max, 1e-6) (1 + 1e-9) at every step, and no
    per-solve warning in the log (the only check that sees a regular sweep's solve above its own tolerance when sweep 0's 1e-4 is the
    step's largest); a ledger without the column reads 1e-6 (phase 1's runs unchanged)"""
    run = tmp_path / "run"
    run.mkdir()
    n = 10
    cols = ["step", "t", "h", "redo", "flagged", "wall_move_cells", "n_pockets", "capped", "mom_err", "mom_err_bound", "leak_sum_m3",
            "leak_max_m3", "poisson_resid_max", "r_p", "robin_tol_max"]
    rows = [[i, i * 2.5e-4, 2.5e-4, 0, 0, 0.3, 0, 0, 1e-9, 1e-8, 0, 0, 5e-7, 1e-7, 1e-6] for i in range(n)]
    rows[3][14], rows[3][12] = 1e-4, 5e-5                     # step 3: a Robin solve at 1e-4 with its residual 5e-5
    write_csv(run / "ledger.csv", cols, rows)
    write_csv(run / "stats.csv", ["frame", "max_penetration", "hit_cap"], [[i, -1e30, 0] for i in range(n)])
    (run / "aero_run.log").write_text("frame 1 ...\n", encoding="utf-8")
    name = "every Poisson solve converged"
    assert {r["name"]: r for r in s7.check_invariants(run)}[name]["ok"] is True
    rows[3][12] = 2e-4                                         # above the step's largest tolerance
    write_csv(run / "ledger.csv", cols, rows)
    got = {r["name"]: r for r in s7.check_invariants(run)}[name]
    assert got["ok"] is False and "step 3" in got["detail"]
    rows[3][12] = 5e-5                                         # within the maximum, but a solve above its own tolerance in the log
    write_csv(run / "ledger.csv", cols, rows)
    (run / "aero_run.log").write_text("frame 1 ...\n[warning] MGPCG did not converge: relative residual 2.0e-05 after 31 iterations, "
                                      "tolerance 1.0e-05\n", encoding="utf-8")
    got = {r["name"]: r for r in s7.check_invariants(run)}[name]
    assert got["ok"] is False and "MGPCG did not converge" in got["detail"]
    (run / "aero_run.log").write_text("frame 1 ...\n", encoding="utf-8")
    cols_old = cols[:-1]                                       # a phase-1 ledger: no robin_tol_max, read as 1e-6
    rows_old = [r[:-1] for r in rows]
    write_csv(run / "ledger.csv", cols_old, rows_old)
    got = {r["name"]: r for r in s7.check_invariants(run)}[name]
    assert got["ok"] is False and "step 3" in got["detail"]     # 5e-5 > 1e-6
    rows_old[3][12] = 5e-7
    write_csv(run / "ledger.csv", cols_old, rows_old)
    assert {r["name"]: r for r in s7.check_invariants(run)}[name]["ok"] is True


def test_invariants_the_step_is_constant_but_in_a_redo_frame(tmp_path):
    """section 3.3 "the step": under the cfl and h0 policies h is the run's step at every step but in a frame that holds a redo (the redo's
    h / 2 and the frame's landing after it); the legacy policy is not judged (S7 phase-1 plan, Task 3)"""
    run = tmp_path / "run"
    run.mkdir()
    (run / "resolved_config.json").write_text(json.dumps({"simulation": {"dt": 5e-3}}), encoding="utf-8")
    cols = ["step", "t", "h", "redo", "flagged", "wall_move_cells", "n_pockets", "capped", "mom_err", "mom_err_bound", "leak_sum_m3",
            "leak_max_m3", "poisson_resid_max", "r_p", "step_policy"]
    h = 2.5e-4
    rows = [[i, i * h, h, 0, 0, 0.3, 0, 0, 1e-9, 1e-8, 0, 0, 5e-7, 1e-7, 1] for i in range(60)]   # 3 frames of 20 steps
    rows[25][2], rows[25][3] = h / 2, 1                                                            # a redo in frame 1: allowed there
    write_csv(run / "ledger.csv", cols, rows)
    write_csv(run / "stats.csv", ["frame", "max_penetration", "hit_cap"], [[i, -1e30, 0] for i in range(60)])
    (run / "aero_run.log").write_text("", encoding="utf-8")
    got = {r["name"]: r for r in s7.check_invariants(run)}
    assert got["the step"]["ok"] is True
    rows[45][2] = 1.9e-4                                                                           # frame 2 holds no redo
    write_csv(run / "ledger.csv", cols, rows)
    got = {r["name"]: r for r in s7.check_invariants(run)}
    assert got["the step"]["ok"] is False and "step 45" in got["the step"]["detail"]
    for r in rows:                                                                                 # the legacy policy: not judged
        r[14] = 0
    write_csv(run / "ledger.csv", cols, rows)
    got = {r["name"]: r for r in s7.check_invariants(run)}
    assert got["the step"]["ok"] is None


INV_COLS = ["step", "t", "h", "redo", "flagged", "wall_move_cells", "n_pockets", "capped", "mom_err", "mom_err_bound", "leak_sum_m3",
            "leak_max_m3", "poisson_resid_max", "r_p"]


def inv_run(run, n, h):
    """a run of n healthy steps of h (section 3.3's ledger columns, stats.csv, the log): its ledger rows, to change and write again"""
    run.mkdir(parents=True, exist_ok=True)
    rows = [[i, i * h, h, 0, 0, 0.3, 0, 0, 1e-9, 1e-8, 0, 0, 5e-7, 1e-7] for i in range(n)]
    write_csv(run / "ledger.csv", INV_COLS, rows)
    write_csv(run / "stats.csv", ["frame", "max_penetration", "hit_cap"], [[i, -1e30, 0] for i in range(4)])
    (run / "aero_run.log").write_text("frame 1 ...\n", encoding="utf-8")
    return rows


def test_invariants_read_the_capped_bound_over_the_flight(tmp_path):
    """section 3.3's capped row as amended on 2026-10-26 (Task 12's M1): with check_glide.json's landing beside the run, the bound reads
    over the flight, release (t_from) to touchdown (end_t_run), and the capped steps from the touchdown on are recorded beside it, not
    bounded (E4's gate run: 0 of 8,307 over the flight, 89 of 2,849 after the landing, 0.798 % of the whole run, which read "NO");
    without a landing in check_glide.json, the whole run as before"""
    run = tmp_path / "run"
    h = 2.0 ** -12                                             # dyadic: the release and the touchdown fall on a step exactly
    rows = inv_run(run, 2000, h)
    for i in range(1700, 1710):                                # 10 capped steps after the touchdown at step 1,600
        rows[i][7] = 1
    write_csv(run / "ledger.csv", INV_COLS, rows)
    got = {r["name"]: r for r in s7.check_invariants(run)}
    assert got["capped steps"]["ok"] is False                  # the whole run: 10 of 2,000 = 0.5 % > 0.1 %
    assert "capped steps after the touchdown" not in got
    (run / "check_glide.json").write_text(json.dumps({"end_reason": "landing", "t_from": 200 * h, "end_t_run": 1600 * h}))
    got = {r["name"]: r for r in s7.check_invariants(run)}
    cap, land = got["capped steps"], got["capped steps after the touchdown"]
    assert cap["ok"] is True and "0 of 1400 steps over the flight" in cap["detail"] and "10 of 2000" in cap["detail"]
    assert land["ok"] is None and "10 of 400" in land["detail"] and "step 1700" in land["detail"]
    rows[1000][7] = rows[1001][7] = 1                          # 2 of 1,400 over the flight: 0.143 % > 0.1 %
    write_csv(run / "ledger.csv", INV_COLS, rows)
    cap = {r["name"]: r for r in s7.check_invariants(run)}["capped steps"]
    assert cap["ok"] is False and "2 of 1400" in cap["detail"] and "step 1000" in cap["detail"]
    rows[1001][7] = 0                                          # 1 of 1,400: 0.071 %, within
    rows[100][7] = 1                                           # before the release (the hand's hold): not the flight's
    write_csv(run / "ledger.csv", INV_COLS, rows)
    cap = {r["name"]: r for r in s7.check_invariants(run)}["capped steps"]
    assert cap["ok"] is True and "1 of 1400" in cap["detail"] and "before the release 1 of 200" in cap["detail"]
    assert {r["name"]: r for r in s7.check_invariants(run, capped_max=0.0005)}["capped steps"]["ok"] is False
    (run / "check_glide.json").write_text(json.dumps({"end_reason": "pitch", "t_from": 200 * h, "end_t": 0.1}))
    got = {r["name"]: r for r in s7.check_invariants(run)}     # no landing: the whole run, 12 of 2,000
    assert got["capped steps"]["ok"] is False and "capped steps after the touchdown" not in got


def test_invariants_an_empty_flight_does_not_pass_the_capped_bound(tmp_path):
    """Task 13's review M4: a landing in check_glide.json with no step of the ledger over [t_from, end_t_run) (the touchdown at or
    before the release, or a ledger that begins after it) leaves section 3.3's flight bound unread: "NO" naming the empty flight, not
    a pass on 0 of 0; the steps from the touchdown on recorded as before"""
    run = tmp_path / "run"
    h = 2.0 ** -12
    inv_run(run, 400, h)
    for t_from, touch in ((100 * h, 100 * h), (100 * h, 50 * h)):
        (run / "check_glide.json").write_text(json.dumps({"end_reason": "landing", "t_from": t_from, "end_t_run": touch}))
        got = {r["name"]: r for r in s7.check_invariants(run)}
        cap = got["capped steps"]
        assert cap["ok"] is False and "no step over the flight" in cap["detail"] and "0 of 400" in cap["detail"]
        assert got["capped steps after the touchdown"]["ok"] is None


def test_invariants_a15_floor_is_the_runs_mean_particle_count(tmp_path):
    """section 3.3's A15 row as amended on 2026-10-24 (Task 12's M2): a particle counter's level below 1e-4 of the run's mean particle
    count per simulated second counts as that floor, not 1e-4 of the summed particle-steps (1e-4 x 1e6 x 1,000 steps here: every counter
    within, deciding nothing); each at most 1.2x the legacy-step run's; the NFM counters per sample with the floor 1e-4"""
    run, leg = tmp_path / "run", tmp_path / "legacy"
    n, h = 1000, 2.0 ** -10
    inv_run(run, n, h)
    inv_run(leg, n, h)
    cols = ["step", "t", "h", "n_particles", "particles_erased_level", "particles_erased_outside", "particles_removed_at_walls",
            "nfm_samples", "nfm_samples_unresolved", "nfm_samples_coarser"]

    def air(d, level, outside, walls, unresolved):
        rows = [[i, i * h, h, 1e6, 0, 0, 0, 1000, 0, 0] for i in range(n)]
        rows[500][4:7] = [level, outside, walls]
        rows[500][8] = unresolved
        write_csv(d / "air_ledger.csv", cols, rows)

    T = n * h                                                  # the simulated seconds of each run
    air(leg, level=1000 * T, outside=0, walls=500 * T, unresolved=26)   # 1000/s, 0/s, 500/s; 2.6e-5 a sample
    air(run, level=1100 * T, outside=110 * T, walls=500 * T, unresolved=30)
    got = {r["name"]: r for r in s7.check_invariants(run, legacy=leg)}
    assert got["A15 particles_erased_level"]["ok"] is True     # 1.1x the legacy run's
    assert got["A15 particles_erased_outside"]["ok"] is True   # 110/s against the floor, 1e-4 x 1e6 = 100/s: 1.1x
    assert "the floor 100 " in got["A15 particles_erased_outside"]["detail"]
    assert got["A15 nfm_samples_unresolved"]["ok"] is True     # 3.0e-5 a sample against the floor 1e-4
    air(run, level=1300 * T, outside=150 * T, walls=500 * T, unresolved=30)
    got = {r["name"]: r for r in s7.check_invariants(run, legacy=leg)}
    assert got["A15 particles_erased_level"]["ok"] == "finding"     # 1.3x the legacy run's 1000/s
    assert got["A15 particles_erased_outside"]["ok"] == "finding"   # 1.5x the floor (the summed particle-steps' floor read "yes")
    assert f"{150 * T:.0f} against 0 over the runs" in got["A15 particles_erased_outside"]["detail"]   # both runs' numbers
    assert got["A15 particles_removed_at_walls"]["ok"] is True
    assert not any(r["ok"] is False for r in got.values())          # a finding, ruled by the controller: not a FAIL by itself


def test_split_orders_of_a_first_order_error():
    # e(h) = a h at every time: neighbour orders exactly 1
    hs = [2.5e-4, 1.25e-4, 6.25e-5]
    e = {h: {"dx": {0.001: 3.0 * h, 0.0025: 5.0 * h, 0.005: 7.0 * h, 0.01: 9.0 * h},
             "dv": {0.001: 4.0 * h, 0.0025: 6.0 * h, 0.005: 8.0 * h, 0.01: 10.0 * h}} for h in hs}
    out = s7.split_orders(e, hs)
    for t in (0.001, 0.0025, 0.005, 0.01):
        assert out["dx"][t] == pytest.approx([1.0, 1.0]) and out["dv"][t] == pytest.approx([1.0, 1.0])
    assert out["pass"]
    e[6.25e-5]["dv"][0.005] *= 2.0                   # one neighbour order 0 at 5 ms: outside [0.85, 1.35]
    assert not s7.split_orders(e, hs)["pass"]


def test_range_fractions_from_nsys_csv(tmp_path):
    nvtx = tmp_path / "x_nvtx_sum.csv"
    write_csv(nvtx, ["Time (%)", "Total Time (ns)", "Instances", "Range"], [[50, 1000000, 10, ":solve"], [50, 4000000, 2, ":pcg"]])
    kern = tmp_path / "x_nvtx_kern_sum.csv"
    write_csv(kern, ["NVTX Range", "Kernel Name", "Total Time (ns)"], [[":solve", "k1", 300000], [":solve", "k2", 200000],
                                                                     [":pcg", "k_pcg_fused", 3000000]])
    f = s7.range_fractions(nvtx, kern)
    assert f["solve"]["gpu_busy"] == pytest.approx(0.5) and f["pcg"]["gpu_busy"] == pytest.approx(0.75)
    assert f["pcg"]["kernels"]["k_pcg_fused"] == pytest.approx(3.0)   # ms


# ------------------------------------------------------------------------------------------------ the run driver
IDLE = {"launch_us": 20.0, "pcg_us_per_iter": 25.0, "air_ms_per_step": 40.0}


class FakeRun:
    """aero_run's stand-in (aero_s7.launch): 'runs' for `polls` process polls, writes a line to its log and a 3,000-step ledger
    into its output directory (Robin twice as slow a Poisson iteration from `slow_from`), ends with `code`."""
    polls, code, started, slow_from, marker_at_launch = 3, 0, [], None, []

    def __init__(self, cmd, log):
        FakeRun.started.append(cmd)
        FakeRun.marker_at_launch.append((s7.OUT / "TIMED_RUN_IN_PROGRESS").exists())
        self.pid, self.returncode, self.left, self.pinned = 4242, None, FakeRun.polls, 0xFFFF
        log.write("[info] fake aero_run\n")
        out = s7.OUT / cmd[cmd.index("--output") + 1].split("/", 1)[1]
        n = 3000
        robin = np.full(n, 23.0 * 5 * 0.77)
        if FakeRun.slow_from is not None:
            robin[FakeRun.slow_from:] *= 2.0
        cols = ["step", "n_walls", "sweeps", "robin_ms", "poisson_iters_mean", "shell_ms", "shell_pcg_iters", "shell_newton"]
        write_csv(out / "ledger.csv", cols, [[i, 3500, 4, robin[i], 23.0, 4114 * 0.0258, 4114, 28] for i in range(n)])

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.left > 0:
            self.left -= 1
            raise s7.subprocess.TimeoutExpired("aero_run", timeout)
        self.returncode = FakeRun.code
        return self.returncode


CCD0 = {"mask": 0xFFFF, "cpus": "0-15", "ccd": "CCD0"}


@pytest.fixture
def sandbox(tmp_path, monkeypatch):
    """aero_s7's output in tmp_path with its idle canary values, a scene, no sleeping, no git, the GPU idle, no other process;
    the canary returns `canaries` in turn (the idle values once they run out)"""
    out = tmp_path / "s7"
    out.mkdir()
    (out / "canary_idle.json").write_text(json.dumps(IDLE))
    (out / "affinity.json").write_text(json.dumps(CCD0))
    (tmp_path / "x.json").write_text("{}" + chr(10))
    for k, v in dict(OUT=out, IDLE=out / "canary_idle.json", WAITS=out / "waits.log", HOLD=out / "HOLD", AFFINITY=out / "affinity.json",
                     PROC_POLL_S=0.0, GPU_POLL_S=0.0, launch=FakeRun).items():
        monkeypatch.setattr(s7, k, v)
    monkeypatch.setattr(s7.time, "sleep", lambda s: None)
    monkeypatch.setattr(s7.v7, "gpu_state", lambda: (0.0, 1000.0, 23028.0))
    monkeypatch.setattr(s7.v7, "other_processes", lambda exclude=(): [])
    monkeypatch.setattr(s7.v7, "git", lambda *a: "x")
    monkeypatch.setattr(s7, "gpu_driver", lambda: "RTX, driver 1")
    canaries = []
    monkeypatch.setattr(s7, "canary_once", lambda mask=None: canaries.pop(0) if canaries else dict(IDLE))
    FakeRun.polls, FakeRun.code, FakeRun.started, FakeRun.slow_from, FakeRun.marker_at_launch = 3, 0, [], None, []
    return SimpleSandbox(tmp_path, out, canaries)


class SimpleSandbox:
    def __init__(self, root, out, canaries):
        self.root, self.out, self.canaries = root, out, canaries


def test_run_idle_then_kept(sandbox):
    assert s7.run_one("b/x", sandbox.root / "x.json", 40, sandbox.root / "aero_run_83a5db6.exe", []) == 0
    d = sandbox.out / "b" / "x"
    info = json.loads((d / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "idle" and info["why"] == [] and info["exit"] == 0 and info["proc_polls"] == 4   # 3 waits and one after the end
    assert info["command"].endswith("x.json --output s7/b/x --quiet --frames 40")
    assert json.loads((d / "canary_before.json").read_text()) == IDLE and "verdict: idle" in (d / "run.txt").read_text()
    assert (d / "procs.log").read_text().count("  none") == 4 and (d / "aero_run.log").read_text() == "[info] fake aero_run\n"
    assert (d / "gpu.csv").read_text().splitlines()[0] == "time,elapsed_s,utilization_pct,memory_used_mib"
    assert s7.run_one("b/x", sandbox.root / "x.json", 40, sandbox.root / "aero_run_83a5db6.exe", []) == 0
    assert len(FakeRun.started) == 1                                   # kept: run.json says idle


def test_run_shared_by_the_canary_is_moved_aside_and_repeated(sandbox):
    sandbox.canaries += [dict(IDLE)] * 3 + [{**IDLE, "air_ms_per_step": 46.0}] * 2   # the first run's canary after it, the median of
    # three: +15 % (the after-run band 10 %); the repeat's are the idle values
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0
    assert len(FakeRun.started) == 2
    first = json.loads((sandbox.out / "x_shared1" / "run.json").read_text(encoding="utf-8"))
    assert first["verdict"] == "shared" and "canary after the run: air_ms_per_step" in first["why"][0]
    assert json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))["verdict"] == "idle"
    assert "moved to x_shared1" in (sandbox.out / "waits.log").read_text(encoding="utf-8")


def test_run_unpinned_is_moved_aside_and_repeated(sandbox, monkeypatch):
    """final review, item 7: a timed run whose child could not be pinned is no idle sample: verdict "unpinned", handled as a shared
    attempt (moved aside, repeated once); run.json keeps pinned "no"; an untimed run is unaffected"""
    pins = [None, 0xFFFF]                  # the first attempt's child not pinned, the repeat's pinned

    class Unpinned(FakeRun):
        def __init__(self, cmd, log):
            super().__init__(cmd, log)
            self.pinned = pins.pop(0)
    monkeypatch.setattr(s7, "launch", Unpinned)
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0
    assert len(FakeRun.started) == 2
    first = json.loads((sandbox.out / "x_shared1" / "run.json").read_text(encoding="utf-8"))
    assert first["verdict"] == "unpinned" and first["pinned"] == "no" and "could not be pinned" in first["why"][0]
    again = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert again["verdict"] == "idle" and again["pinned"] == "0xffff"
    pins[:] = [None]                       # untimed: no verdict change
    sandbox.canaries.append(None)
    assert s7.run_one("u", sandbox.root / "x.json", 2, "aero_run.exe", [], untimed=True) == 0
    info = json.loads((sandbox.out / "u" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "untimed" and info["pinned"] == "no"


def test_run_shared_by_the_window_check(sandbox):
    FakeRun.slow_from = 2500             # a 3,000-step run: the whole-run check from step 1,000 (a flat ledger: the fit is rank 1)
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 5
    info = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "shared" and info["shared_from_step"] == 2000 and "window check" in info["why"][0]
    assert info["window_check"]["rule"] == "median after start-up (the fit ill-conditioned)" and info["window_check"]["from_step"] == 1000


def test_run_untimed_needs_no_canary(sandbox):
    sandbox.out.joinpath("canary_idle.json").unlink()
    with pytest.raises(SystemExit):
        s7.run_one("x", sandbox.root / "x.json", 2, "aero_run.exe", [])
    sandbox.canaries.append(None)                                       # a canary call would return None and fail the run
    assert s7.run_one("x", sandbox.root / "x.json", 2, "aero_run.exe", ["--api-counts"], untimed=True) == 0
    info = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "untimed" and info["canary_before"] is None and sandbox.canaries == [None]


# ------------------------------------------------------------------- the order test's runs and the counting runs' names
def write_sheet(path, h, x_of_t):
    """a sheet.csv of a run at the constant step h over 15 ms: the row at t = 0, then one row a step; the centre x_of_t(t)"""
    path.mkdir(parents=True, exist_ok=True)
    n = int(round(0.015 / h))
    rows = [[-1, 0.0, 0.0, x_of_t(0.0), 0, 0, x_of_t(0.0), 0, 0, 0, 1]]
    rows += [[k - 1, k * h, h, x_of_t(k * h), 0, 0, x_of_t(k * h), 0, 0, 0, 1] for k in range(1, n + 1)]
    write_csv(path / "sheet.csv", ["step", "t", "h", "x_c", "y_c", "z_c", "vx_c", "vy_c", "vz_c", "speed_max", "finite"], rows)


def test_split_writer_and_reader_share_one_convention(sandbox, monkeypatch):
    hs = [2.5e-4, 1.25e-4, 6.25e-5]
    assert s7.split_tag("p1/gate") == "gate" and s7.split_tag("t3") == "t3"
    assert s7.split_run("p1/gate", 2.5e-4, 8) == s7.split_run("gate", 2.5e-4, 8) == "p1/gate/v4split/h250_k8"
    assert s7.split_tag("p2/gate") == "p2/gate"                                  # a phase-2 tag keeps its root (P2-RC17)
    assert s7.split_run("p2/gate", 2.5e-4, 8) == "p2/gate/v4split/h250_k8"
    made = []

    def fake_run(name, scene, frames, binary, extra, **kw):     # what split's run_one would write: k8 off k1 by 3 h (first order)
        made.append((name, frames, extra))
        h = float(extra[-1].split("=")[1])
        write_sheet(s7.OUT / name, h, (lambda t: t) if name.endswith("_k1") else (lambda t: t + 3.0 * h * t))
        return 0
    monkeypatch.setattr(s7, "run_one", fake_run)
    args = SimpleNamespace(tag="p1/gate", h=[str(h) for h in hs], k_runs=False, binary=None, force=False)
    assert s7.cmd_split(args) == 0
    assert [m[0] for m in made] == [s7.split_run("gate", h, k) for h in hs for k in (1, 8)] and made[0][1] == 3
    assert made[0][2] == ["--set", "acceleration.step_policy=h0", "--set", "coupling.h0=0.00025"]
    assert all((sandbox.out / "p1" / "gate" / "v4split" / f"h{h * 1e6:g}_k{k}" / "sheet.csv").exists() for h in hs for k in (1, 8))
    e = s7.split_errors("gate", hs)
    assert e[1.25e-4]["dx"][0.005] == pytest.approx(3.0 * 1.25e-4 * 0.005)
    assert s7.split_times("gate", hs) == {t: pytest.approx(t) for t in s7.SPLIT_TIMES}   # on the C = 1.0 ladder: the times themselves


def test_split_times_on_a_fallback_ladder(sandbox):
    """C = 0.75's ladder (S7 5.8 item 4): dt / 26, dt / 52, dt / 104 put 1 ms between steps: every time is read at the nearest multiple
    of the coarsest step, where all three runs have a row (S7 phase-1 Task 3)"""
    hs = [5e-3 / 26, 5e-3 / 52, 5e-3 / 104]
    for h in hs:
        for k, f in ((1, lambda t: t), (8, lambda t, h=h: t + 3.0 * h * t)):
            write_sheet(s7.OUT / s7.split_run("t3c075", h, k), h, f)
    at = s7.split_times("t3c075", hs)
    assert at[0.001] == pytest.approx(5 * hs[0]) and at[0.0025] == pytest.approx(13 * hs[0]) and at[0.01] == pytest.approx(0.01)
    e = s7.split_errors("t3c075", hs)
    assert e[hs[2]]["dx"][0.001] == pytest.approx(3.0 * hs[2] * 5 * hs[0])
    assert s7.split_orders(e, hs)["pass"]


def test_split_k_runs_reports_absent_runs(sandbox, monkeypatch, capsys):
    monkeypatch.setattr(s7, "run_one", lambda *a, **k: pytest.fail("--k-runs makes no run"))
    args = SimpleNamespace(tag="t3", h=["2.5e-4", "1.25e-4", "6.25e-5"], k_runs=True, binary=None, force=False)
    assert s7.cmd_split(args) == 2
    err = capsys.readouterr().err
    assert "output/s7/p1/t3/v4split/h250_k1: no sheet.csv" in err and "h62.5_k8" in err and "without --k-runs" in err


def test_counting_run_names_of_the_plan(sandbox):
    assert s7.counts_runs_for("p1/t5/e4_40f")[:3] == ["p1/t5/e4_40f_counts", "p1/t5/e4_40f_2f_counts", "p1/t5/e4_2f_counts"]
    assert "baseline/b2_counts" in s7.counts_runs_for("baseline/b2_e4_40f")
    assert "p1/gate/glide3_counts" in s7.counts_runs_for("p1/gate/glide3_s7_1")
    (sandbox.out / "p1" / "t5" / "e4_2f_counts").mkdir(parents=True)
    write_csv(sandbox.out / "p1" / "t5" / "e4_2f_counts" / "ledger.csv", ["step", "api_launches"], [[0, 5]])
    assert s7.find_counts_run("p1/t5/e4_40f") == "p1/t5/e4_2f_counts" and s7.find_counts_run("p1/t6/e4_40f") is None


# ------------------------------------------------------------------------------------- the nsys trace (its SQLite export)
def make_trace(path):
    """a hand-made nsys SQLite export: one thread; domain S7 (id 2) and CCCL (id 1); ranges step [0, 100] with pcg [10, 50] inside,
    a nested commit.shell [60, 80] in [55, 90]; kernels: a queued k_assemble launched at 5 runs [8, 30], k_pcg_fused launched at 12
    runs [30, 45], k_tail launched at 70 runs [72, 76]; a memcpy launched at 46 runs [46, 49]; runtime calls with their names"""
    import sqlite3
    c = sqlite3.connect(path)
    c.executescript("""
        create table StringIds (id integer, value text);
        create table NVTX_EVENTS (start integer, end integer, eventType integer, text text, globalTid integer, textId integer,
                                  domainId integer);
        create table CUPTI_ACTIVITY_KIND_KERNEL (start integer, end integer, correlationId integer, demangledName integer,
                                                shortName integer, registersPerThread integer, blockX integer, blockY integer,
                                                blockZ integer, gridX integer, gridY integer, gridZ integer,
                                                staticSharedMemory integer, dynamicSharedMemory integer);
        create table CUPTI_ACTIVITY_KIND_MEMCPY (start integer, end integer, correlationId integer, bytes integer, copyKind integer);
        create table CUPTI_ACTIVITY_KIND_MEMSET (start integer, end integer, correlationId integer, bytes integer);
        create table CUPTI_ACTIVITY_KIND_RUNTIME (start integer, end integer, globalTid integer, correlationId integer, nameId integer);
    """)
    names = {1: "k_assemble", 2: "void k_pcg_fused<false>(int)", 3: "k_tail", 10: "cudaLaunchKernel", 11: "cudaMemcpy",
             12: "cudaStreamSynchronize", 13: "cudaMalloc", 14: "cudaLaunchCooperativeKernel"}
    c.executemany("insert into StringIds values (?, ?)", names.items())
    c.executemany("insert into NVTX_EVENTS values (?, ?, ?, ?, ?, ?, ?)", [
        (0, None, 75, "CCCL", 7, None, 1), (0, None, 75, "S7", 7, None, 2),
        (0, 100, 59, "step", 7, None, 2), (10, 50, 59, "pcg", 7, None, 2), (55, 90, 59, "commit.shell", 7, None, 2),
        (60, 80, 59, "commit.shell", 7, None, 2), (20, 21, 59, "cub::DeviceReduce::Sum", 7, None, 1)])
    c.executemany("insert into CUPTI_ACTIVITY_KIND_KERNEL values (?, ?, ?, ?, ?, 32, 256, 1, 1, 186, 1, 1, 0, 0)", [
        (8, 30, 101, 1, 1), (30, 45, 102, 2, 2), (72, 76, 104, 3, 3)])
    c.execute("insert into CUPTI_ACTIVITY_KIND_MEMCPY values (46, 49, 103, 8, 2)")
    c.executemany("insert into CUPTI_ACTIVITY_KIND_RUNTIME values (?, ?, 7, ?, ?)", [
        (5, 6, 101, 10), (12, 13, 102, 14), (46, 49, 103, 11), (70, 71, 104, 10), (77, 78, 105, 12), (95, 96, 106, 13),
        (120, 121, 107, 10)])
    c.commit()
    c.close()


def test_trace_report_from_the_sqlite_export(tmp_path):
    db = tmp_path / "x.sqlite"
    make_trace(db)
    t = s7.trace_report(db)
    r = t["ranges"]
    assert r["step"]["instances"] == 1 and r["step"]["wall_ms"] == pytest.approx(100e-6)
    assert r["commit.shell"]["instances"] == 2 and r["commit.shell"]["wall_ms"] == pytest.approx(35e-6)   # the union of the windows
    assert r["pcg"]["busy_ms"] == pytest.approx(38e-6)               # [10, 50] busy: assemble 10-30, pcg 30-45, memcpy 46-49
    assert r["pcg"]["gpu_busy"] == pytest.approx(38 / 40)
    assert r["pcg"]["work_ms"] == pytest.approx(18e-6)                # launched inside: the PCG kernel (15) and the memcpy (3)
    assert r["pcg"]["pcg_kernel_ms"] == pytest.approx(15e-6) and r["pcg"]["queued_other_ms"] == pytest.approx(20e-6)
    assert "CCCL:cub::DeviceReduce::Sum" in r and "cub::DeviceReduce::Sum" not in r
    api = t["api_in_steps"]
    assert api["steps"] == 1 and api["launches"] == pytest.approx(3.0) and api["syncs"] == pytest.approx(2.0)
    assert api["allocs"] == pytest.approx(1.0)                        # the cudaLaunchKernel at 120 lies outside every step
    assert t["api_total"]["launches"] == 4 and t["window"]["busy_ms"] == pytest.approx(44e-6)   # 8-45, 46-49, 72-76
    k = {x["name"]: x for x in t["kernels"]}
    assert k["k_tail"]["launches"] == 1 and k["k_tail"]["registers"] == 32 and k["k_tail"]["block"] == 256


def test_profile_totals_compared_call_by_call(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    write_csv(str(a) + "_cuda_api_sum.csv", ["Num Calls", "Name"], [[100, "cudaLaunchKernel"], [7, "cudaMemcpy"], [2, "cudaMalloc"]])
    write_csv(str(b) + "_cuda_api_sum.csv", ["Num Calls", "Name"], [[100, "cudaLaunchKernel"], [8, "cudaMemcpy"]])
    write_csv(str(a) + "_cuda_gpu_kern_sum.csv", ["Instances", "Name"], [[60, "k1"], [40, "k2"]])
    write_csv(str(b) + "_cuda_gpu_kern_sum.csv", ["Instances", "Name"], [[60, "k1"], [40, "k2"]])
    out = s7.profile_totals_diff(a, b)
    assert out["api"] == {"cudaMemcpy": (7, 8), "cudaMalloc": (2, 0)} and out["kernels"] == {}
    assert out["api_equal"] is False and out["kernels_equal"] is True


# ------------------------------------------------------------------------- fix round 1: the canary gate, the idle values, the waits
BAD = {**IDLE, "launch_us": 30.0}                  # +50 %: the GPU shared


def test_a_timed_run_starts_only_after_a_passing_canary(sandbox):
    sandbox.canaries += [dict(BAD), dict(BAD), dict(IDLE)]              # the first try's median of three fails, the second passes
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0
    assert len(FakeRun.started) == 1
    log = (sandbox.out / "waits.log").read_text(encoding="utf-8")
    assert "canary before the run: launch_us 30 against idle 20" in log and "not started (try 1 of 3)" in log
    info = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert info["canary_before"] == IDLE and len(info["canary_before_samples"]) == 3 and len(info["canary_after_samples"]) == 3


def test_no_run_without_a_passing_canary(sandbox, monkeypatch):
    monkeypatch.setattr(s7, "canary_once", lambda: dict(BAD))
    assert s7.CANARY_TRIES == 3                                          # the ruling of 2026-10-25 20:05: at most three tries
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 6
    assert FakeRun.started == [] and not (sandbox.out / "x").exists()
    assert "did not pass in 3 tries: the run is not started" in (sandbox.out / "waits.log").read_text(encoding="utf-8")


def test_the_canary_gate_neither_waits_after_its_last_try_nor_hides_a_timeout(sandbox, monkeypatch):
    sleeps, waits = [], []
    monkeypatch.setattr(s7.time, "sleep", lambda s: sleeps.append(s))
    monkeypatch.setattr(s7, "canary_once", lambda: dict(BAD))
    real_wait = s7.wait_for_gpu
    monkeypatch.setattr(s7, "wait_for_gpu", lambda *a, **k: waits.append(a) or real_wait(*a, **k))
    assert s7.canary_gate("x", IDLE, tries=3) is None
    assert sleeps.count(s7.CANARY_RETRY_S) == 2 and len(waits) == 2          # two waits between three tries, none after the last
    monkeypatch.setattr(s7, "wait_for_gpu", lambda *a, **k: None if a[0] == "x" and waits.append(1) is None and len(waits) > 3
                        else (0.0, []))
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 3    # the GPU not free again after a failed canary
    assert "not free again within" in (sandbox.out / "waits.log").read_text(encoding="utf-8") and FakeRun.started == []


def test_idle_values_of_another_driver_are_refused(sandbox):
    (sandbox.out / "canary_idle.json").write_text(json.dumps({**IDLE, "gpu_driver": "RTX, driver 0"}))
    with pytest.raises(SystemExit, match="measured on RTX, driver 0, this machine has RTX, driver 1"):
        s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", [])
    assert FakeRun.started == []


def test_a_failed_run_is_not_kept(sandbox):
    d = sandbox.out / "x"
    d.mkdir()
    (d / "run.json").write_text(json.dumps({"verdict": "idle", "exit": 3}))
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0
    assert len(FakeRun.started) == 1 and (sandbox.out / "x_old1" / "run.json").exists()
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0 and len(FakeRun.started) == 1   # exit 0: kept


def canary_args(**kw):
    return SimpleNamespace(**{**dict(repeats=5, write_idle=True, budget=15, poll_s=0.0, wait_h=1.0), **kw})


def test_idle_values_from_the_first_window_that_agrees(sandbox, monkeypatch):
    monkeypatch.setattr(s7, "CANARY", sandbox.root / "x.json")            # exists
    (sandbox.out / "canary_idle.json").unlink()
    sandbox.canaries += [dict(IDLE), {**IDLE, "pcg_us_per_iter": 29.0}] + [dict(IDLE)] * 5   # one outlier, then five that agree
    assert s7.cmd_canary(canary_args()) == 0
    rec = json.loads((sandbox.out / "canary_idle.json").read_text(encoding="utf-8"))
    assert rec["pcg_us_per_iter"] == pytest.approx(25.0) and len(rec["repeats"]) == 5 and len(rec["tried"]) == 7
    assert rec["gpu_driver"] == "RTX, driver 1" and rec["gpu"].startswith("0 %")


def test_no_idle_values_when_no_window_agrees(sandbox, monkeypatch):
    monkeypatch.setattr(s7, "CANARY", sandbox.root / "x.json")
    (sandbox.out / "canary_idle.json").unlink()
    sandbox.canaries += [{**IDLE, "launch_us": 20.0 * (1.0 + 0.12 * (k % 2))} for k in range(8)]   # alternating 12 % (the launch band is 10 %): no five agree
    assert s7.cmd_canary(canary_args(budget=8)) == 5
    assert not (sandbox.out / "canary_idle.json").exists()


class Clock:
    """time.time and time.sleep for wait_for_gpu: sleeping advances the clock; on_sleep(t) runs after each sleep"""
    def __init__(self, on_sleep=None):
        self.t, self.on_sleep = 1000.0, on_sleep

    def time(self):
        return self.t

    def sleep(self, s):
        self.t += s
        if self.on_sleep:
            self.on_sleep(self.t)


def test_wait_for_gpu_does_not_count_held_time(sandbox, monkeypatch):
    hold = sandbox.out / "HOLD"
    hold.write_text("")

    def release(t):
        if t > 1000 + 3 * 3600 and hold.exists():
            hold.unlink()
    clock = Clock(release)
    monkeypatch.setattr(s7.time, "time", clock.time)
    monkeypatch.setattr(s7.time, "sleep", clock.sleep)
    got = s7.wait_for_gpu("x", poll_s=60.0, wait_h=1.0)                 # held 3 h, waits 1 h at most: still returns
    assert got is not None and got[0] > 3 * 3600
    held = [ln for ln in (sandbox.out / "waits.log").read_text(encoding="utf-8").splitlines() if "held" in ln]
    assert 1 <= len(held) <= 20                                          # once every 10 minutes, not at each of the 180 polls


def test_wait_for_gpu_logs_a_change_and_times_out(sandbox, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(s7.time, "time", clock.time)
    monkeypatch.setattr(s7.time, "sleep", clock.sleep)
    calls = {"n": 0}

    def procs(exclude=()):
        calls["n"] += 1
        return [("cs_run.exe", 9)] if calls["n"] <= 5 else []
    monkeypatch.setattr(s7.v7, "other_processes", procs)
    got = s7.wait_for_gpu("x", poll_s=60.0, wait_h=1.0)
    assert got == (300.0, ["cs_run.exe 9"])
    lines = (sandbox.out / "waits.log").read_text(encoding="utf-8").splitlines()
    assert sum("waiting (cs_run.exe 9)" in ln for ln in lines) == 1 and "free after 5.0 min" in lines[-1]
    monkeypatch.setattr(s7.v7, "other_processes", lambda exclude=(): [("cs_run.exe", 9)])
    assert s7.wait_for_gpu("y", poll_s=60.0, wait_h=0.1) is None


# ------------------------------------------------------------------------------- the counters' names and the untested helpers
def test_api_names_of_the_per_thread_stream(tmp_path):
    for n in ("cudaLaunchKernel_ptsz_v7000", "cudaLaunchKernel_v7000", "cudaMemcpy_ptds", "cudaStreamSynchronize_ptsz"):
        assert s7.api_kind(n) in ("launches", "syncs")
    assert s7.api_kind("cudaMemcpyAsync_ptsz") is None and s7.api_name("cudaMalloc_v3020") == "cudaMalloc"
    p = tmp_path / "x_cuda_api_sum.csv"
    write_csv(p, ["Num Calls", "Name"], [[300, "cudaLaunchKernel_ptsz_v7000"], [100, "cudaLaunchKernel"], [20, "cudaMemcpy_ptds"],
                                         [10, "cudaStreamSynchronize_ptsz"], [4, "cudaMalloc"], [4, "cudaFree"], [7, "cudaMemcpyAsync"]])
    per, calls = s7.api_counts(p, steps=10)
    assert per == {"launches": 40.0, "graph_launches": 0.0, "syncs": 3.0, "allocs": 0.8}
    assert calls["cudaLaunchKernel"] == 400 and calls["cudaMemcpy"] == 20


def test_theoretical_occupancy_of_the_unit_kernels():
    assert s7.theoretical_occupancy(128, 254, 0) == (2, pytest.approx(1 / 6), "registers")           # the NFM candidate
    assert s7.theoretical_occupancy(128, 72, 33535) == (2, pytest.approx(1 / 6), "shared memory")    # P2G
    assert s7.theoretical_occupancy(256, 106, 2048) == (2, pytest.approx(1 / 3), "registers")        # k_pcg_fused
    assert s7.theoretical_occupancy(512, 32, 0) == (3, pytest.approx(1.0), "warps")


def cost_ledger(n=40, total=341.0, api=False):
    h = np.full(n, 2.5e-4)
    t = np.concatenate([[0.0], np.cumsum(h)])[:-1]
    cols = {"step": np.arange(n), "t": t, "h": h, "sweeps": np.full(n, 4), "shell_solves": np.full(n, 5),
            "shell_newton": np.full(n, 28), "shell_pcg_iters": np.full(n, 4000), "poisson_iters_mean": np.full(n, 23.0),
            "commit_iters": np.full(n, 28), "shell_ms": np.full(n, 200.0), "air_ms": np.full(n, 60.0), "robin_ms": np.full(n, 60.0),
            "commit_ms": np.full(n, 20.0), "total_ms": np.full(n, total), "n_walls": np.full(n, 3500), "probe": np.zeros(n)}
    if api:
        cols.update(api_launches=np.full(n, 2900.0), api_graph_launches=np.full(n, 3.0), api_syncs=np.full(n, 60.0),
                    api_allocs=np.zeros(n))
    return cols


def write_ledger(d, cols, dt=5e-3, verdict=None):
    d.mkdir(parents=True, exist_ok=True)
    write_csv(d / "ledger.csv", list(cols), np.column_stack([cols[c] for c in cols]).tolist())
    (d / "resolved_config.json").write_text(json.dumps({"simulation": {"dt": dt}}))
    if verdict:
        (d / "run.json").write_text(json.dumps({"verdict": verdict}))


def test_items_row_and_ledger_counts(sandbox):
    write_ledger(sandbox.out / "p1/t5/e4_40f", cost_ledger(total=341.0), verdict="idle")
    write_ledger(sandbox.out / "p1/t5/e4_2f_counts", cost_ledger(n=20, api=True))
    write_ledger(sandbox.out / "p1/t3/e4_40f", cost_ledger(total=682.0))
    row = s7.items_row(5, "p1/t5/e4_40f", "p1/t5/e4_2f_counts", "p1/t3/e4_40f")
    assert row == "| 5 | idle | 341.0 | 200.0 | 60.0 | 60.0 | 20.0 | 1.0 | 60 | 2900 | 3 | 0.00 | 2.00\u00d7 |"
    c = s7.ledger_counts(sandbox.out / "p1/t5/e4_40f")
    assert c["steps"] == 40 and c["shell_pcg_iters"] == 160000 and c["poisson_iters_robin"] == pytest.approx(40 * 23.0 * 5)


def test_items_counts_row(sandbox):
    """S7 phase 2 (the plan's Task 0): section 3.2's counts row - K, the capped steps, the shell solves a step, the Newton steps a
    shell solve and the PCG iterations a Newton step (ratios of the window's sums), the Poisson iterations a Robin solve and a commit
    (cost_row's means), the phase-2 ledger columns (relax's mean, anderson_accepted a step, robin_tol_max's largest, poisson_warm a
    step, the share of steps on a factor: factor_age >= 0), and against the run before the factors of K, Newton a solve and Poisson a
    Robin solve; a column the ledger lacks reads a dash"""
    cols = cost_ledger(total=341.0)
    n = len(cols["step"])
    cols.update(capped=np.array([0] * (n - 1) + [1]), relax=np.full(n, 1.5), anderson_accepted=np.full(n, 2),
                robin_tol_max=np.full(n, 1e-4), poisson_warm=np.full(n, 3), factor_age=np.array([-1] * (n // 2) + [4] * (n - n // 2)))
    write_ledger(sandbox.out / "p2/t2/e4_40f", cols, verdict="idle")
    before = cost_ledger(total=341.0)
    before["sweeps"] = np.full(n, 5)
    before["poisson_iters_mean"] = np.full(n, 46.0)
    write_ledger(sandbox.out / "p2/ref/e4_40f", before)
    row = s7.items_counts_row(2, "p2/t2/e4_40f", "p2/ref/e4_40f")
    assert row == ("| 2 | idle | 4.000 | 1 | 5.000 | 5.60 | 142.9 | 23.00 | 28.00 | 1.500 | 2.00 | 1e-04 | 3.00 | 0.50 | "
                   "0.800× K, 1.000× Newton, 0.500× Poisson |")
    write_ledger(sandbox.out / "p1/t5/e4_40f", cost_ledger(total=341.0), verdict="idle")   # before phase 1's Task 2: no such columns
    assert s7.items_counts_row(5, "p1/t5/e4_40f").endswith("| – | – | – | – | – | – |")


def test_ncu_row_from_canned_exports(tmp_path):
    """the parsing of ncu's three exports, on files in the layout aero_s7 expects (to be checked against real exports when the
    counter permission lets Step 16 run)"""
    det = tmp_path / "d.csv"
    det.write_text('==PROF== a note\n"ID","Kernel Name","Block Size","Grid Size","Section Name","Metric Name","Metric Unit",'
                   '"Metric Value"\n"0","k_nfm","(128, 1, 1)","(3215, 1, 1)","GPU Speed Of Light Throughput","DRAM Throughput","%",'
                   '"41.5"\n"0","k_nfm","(128, 1, 1)","(3215, 1, 1)","Occupancy","Achieved Occupancy","%","15.9"\n', encoding="utf-8")
    stall = "smsp__average_warps_issue_stalled_{}_per_issue_active.ratio"
    raw = tmp_path / "r.csv"
    names = ["dram__bytes.sum.per_second"] + [stall.format(s) for s in ("long_scoreboard", "wait", "barrier", "math_pipe_throttle")]
    raw.write_text('"Kernel Name",' + ",".join(f'"{n}"' for n in names) + '\n"","Gbyte/second","","","",""\n'
                   '"k_nfm","412.5","7.25","1.5","0.5","2.0"\n', encoding="utf-8")
    src = tmp_path / "s.csv"
    src.write_text('File: E:/x/HAAccessor.h\n"#","Source","Instructions Executed","Warp Stall Sampling (All Samples)"\n'
                   '"225","a","100","50"\n"230","b","100","30"\n"300","c","800","20"\n'
                   'File: E:/x/FlowMap.cu\n"#","Source","Instructions Executed","Warp Stall Sampling (All Samples)"\n'
                   '"10","d","1000","100"\n', encoding="utf-8")
    assert len(s7._csv_rows(det)) == 2
    row = s7.ncu_row(det, raw, src)
    assert row["kernel"] == "k_nfm" and row["details"]["Occupancy: Achieved Occupancy"] == "15.9 %"
    assert [s for s, _ in row["stalls_top3"]] == ["long_scoreboard", "math_pipe_throttle", "wait"]
    assert row["dram__bytes.sum.per_second"] == "412.5 Gbyte/second"
    share = row["hash_share"]
    assert share["Instructions Executed"] == pytest.approx(0.1) and share["Warp Stall Sampling (All Samples)"] == pytest.approx(0.4)


# ------------------------------------------------------------------------------- the measurement CCD (the ruling of 2026-10-15, R30)
def test_cpus_of_a_mask():
    assert s7.cpus_of(0xFFFF) == "0-15" and s7.cpus_of(0xFFFF0000) == "16-31" and s7.cpus_of(0b1011) == "0-1,3"


def test_the_steady_ccd_with_the_lower_launch_is_chosen():
    fast_unsteady = [{**IDLE, "launch_us": v} for v in (5.8, 9.2, 5.9, 5.9, 5.8)]
    slow_steady = [{**IDLE, "launch_us": v} for v in (9.2, 9.1, 9.3, 9.2, 9.2)]
    fast_steady = [{**IDLE, "launch_us": v} for v in (5.9, 5.8, 5.9, 6.0, 5.9)]
    assert s7.choose_ccd({"CCD0": fast_unsteady, "CCD1": slow_steady})[0] == "CCD1"     # steadiness first
    assert s7.choose_ccd({"CCD0": slow_steady, "CCD1": fast_steady})[0] == "CCD1"       # then the lower launch
    best, stats = s7.choose_ccd({"CCD0": fast_unsteady, "CCD1": [{**IDLE, "launch_us": v} for v in (9.0, 6.0, 9.0, 9.0, 9.0)]})
    assert best == "CCD0" and stats["CCD0"][0]["launch_us"] == pytest.approx(5.9)      # none steady: the lower


def test_the_ccd_measurement_alternates_pinned_canaries_and_writes_affinity(sandbox, monkeypatch):
    (sandbox.out / "affinity.json").unlink()
    cands = [dict(ccd="CCD0", mask=0xFFFF, cpus="0-15", l3_mb=96), dict(ccd="CCD1", mask=0xFFFF0000, cpus="16-31", l3_mb=32)]
    monkeypatch.setattr(s7, "ccd_candidates", lambda: [dict(c) for c in cands])
    order, held = [], []

    def canary(mask=None):
        order.append(mask)
        held.append(sorted(p.name for p in sandbox.out.glob("HOLD*")))
        return {**IDLE, "launch_us": 6.0 if mask == 0xFFFF else 9.2}
    monkeypatch.setattr(s7, "canary_once", canary)
    monkeypatch.setattr(s7, "gpu_driver", lambda: "RTX, driver 1")
    args = SimpleNamespace(repeats=5, force=False, poll_s=0.0, wait_h=1.0)
    assert s7.cmd_ccd(args) == 0
    assert order == [0xFFFF, 0xFFFF0000, 0xFFFF0000, 0xFFFF] * 2 + [0xFFFF, 0xFFFF0000]      # alternating: each CCD first in turn
    assert all(h == ["HOLD.ccd"] for h in held) and not (sandbox.out / "HOLD.ccd").exists()
    a = json.loads((sandbox.out / "affinity.json").read_text(encoding="utf-8"))
    assert a["mask"] == 0xFFFF and a["cpus"] == "0-15" and a["ccd"] == "CCD0" and a["gpu_driver"] == "RTX, driver 1"
    assert len(a["repeats"]["CCD0"]) == len(a["repeats"]["CCD1"]) == 5 and a["stats"]["CCD1"]["median"]["launch_us"] == 9.2
    assert s7.affinity()["mask"] == 0xFFFF
    with pytest.raises(SystemExit, match="exists"):                    # S7-wide: chosen once
        s7.cmd_ccd(args)


def test_a_hold_file_of_another_owner_holds(sandbox):
    own = sandbox.out / "HOLD.ccd"
    own.write_text("")
    assert s7.holds(own) == [] and s7.holds() == [own]
    (sandbox.out / "HOLD").write_text("")
    assert s7.holds(own) == [sandbox.out / "HOLD"]


def test_a_hold_is_taken_by_exclusive_create_and_released_by_its_owner(sandbox, monkeypatch):
    """the hold convention (the module's docstring; the controller's rulings of 2026-10-15): HOLD.<who> by exclusive create after the
    others are gone, never twice, given back when another owner took one meanwhile; release deletes only the owner's own"""
    own = s7.take_hold("t3", "a build")
    assert own == sandbox.out / "HOLD.t3" and own.read_text(encoding="utf-8").strip().endswith("t3: a build")
    with pytest.raises(FileExistsError):
        s7.take_hold("t3")
    (sandbox.out / "HOLD.t2").write_text("")
    s7.release_hold("t3")
    assert not own.exists() and (sandbox.out / "HOLD.t2").exists()       # only the owner's own
    assert s7.take_hold("t3", wait_h=1e-6) is None and not own.exists()   # another owner's hold: waited for, not taken
    (sandbox.out / "HOLD.t2").unlink()
    seen = iter([[], [sandbox.out / "HOLD.t2"], [], []])                  # another owner took one between the look and the create
    created = []
    real_holds = s7.holds
    monkeypatch.setattr(s7, "holds", lambda own=None: (created.append(own.exists() if own else None), next(seen))[1])
    assert s7.take_hold("t3") == own and own.exists()
    assert created == [False, True, False, True]                         # created, given back, created again and kept
    monkeypatch.setattr(s7, "holds", real_holds)
    with pytest.raises(ValueError):
        s7.hold_path("../x")
    assert s7.main(["release", "t3"]) == 0 and not own.exists()


def test_a_timed_run_needs_the_measurement_ccd_and_records_it(sandbox):
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0
    info = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert info["affinity"].startswith("0xffff (logical processors 0-15, CCD0)") and info["pinned"] == "0xffff"
    assert "affinity: 0xffff" in (sandbox.out / "x" / "run.txt").read_text(encoding="utf-8")
    (sandbox.out / "affinity.json").unlink()
    with pytest.raises(SystemExit, match="choose the measurement CCD first"):
        s7.run_one("y", sandbox.root / "x.json", 40, "aero_run.exe", [])
    assert s7.run_one("z", sandbox.root / "x.json", 40, "aero_run.exe", [], untimed=True) == 0    # untimed: no CCD needed


def test_idle_values_of_another_ccd_are_refused(sandbox):
    (sandbox.out / "canary_idle.json").write_text(json.dumps({**IDLE, "affinity": {"mask": 0xFFFF0000, "cpus": "16-31"}}))
    with pytest.raises(SystemExit, match="measured on logical processors 16-31"):
        s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", [])
    assert FakeRun.started == []


def test_the_idle_values_record_the_ccd(sandbox, monkeypatch):
    monkeypatch.setattr(s7, "CANARY", sandbox.root / "x.json")
    (sandbox.out / "canary_idle.json").unlink()
    assert s7.cmd_canary(canary_args()) == 0
    rec = json.loads((sandbox.out / "canary_idle.json").read_text(encoding="utf-8"))
    assert rec["affinity"] == CCD0


def test_pin_applies_the_measurement_ccd(sandbox, monkeypatch):
    got = []
    monkeypatch.setattr(s7, "set_affinity", lambda pid, mask: got.append((pid, mask)) or True)
    assert s7.pin(SimpleNamespace(pid=7)) == 0xFFFF and s7.pin(SimpleNamespace(pid=8), 0xF0) == 0xF0
    assert got == [(7, 0xFFFF), (8, 0xF0)]
    monkeypatch.setattr(s7, "set_affinity", lambda pid, mask: False)
    assert s7.pin(SimpleNamespace(pid=9)) is None


@pytest.mark.skipif(os.name != "nt", reason="SetProcessAffinityMask is Windows'")
def test_set_affinity_on_a_child_of_our_own():
    import subprocess
    child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        assert s7.set_affinity(child.pid, 0b11) and s7._process_affinity(child.pid) == 0b11
    finally:
        child.kill()                                                       # our own child
        child.wait()


def test_ccd_candidates_on_one_l3_are_the_efficiency_classes(monkeypatch):
    """one L3 (a hybrid Intel part, 2026-10-22's i7-12700F): the candidates are the P-cores and the E-cores, the higher class first,
    both with the one L3; two L3s stay the CCDs; one L3 and one class fall back to the two halves (S7 phase-1 Task 3's machine
    change)"""
    monkeypatch.setattr(s7, "l3_groups", lambda: [(25 << 20, 0xFFFFF)])
    monkeypatch.setattr(s7, "core_classes", lambda: {1: 0xFFFF, 0: 0xF0000})
    cands = s7.ccd_candidates()
    assert [(c["ccd"], c["cpus"], c["mask"], c["l3_mb"]) for c in cands] == [("P", "0-15", 0xFFFF, 25), ("E", "16-19", 0xF0000, 25)]
    monkeypatch.setattr(s7, "l3_groups", lambda: [(96 << 20, 0xFFFF), (32 << 20, 0xFFFF0000)])
    assert [(c["ccd"], c["cpus"]) for c in s7.ccd_candidates()] == [("CCD0", "0-15"), ("CCD1", "16-31")]
    monkeypatch.setattr(s7, "l3_groups", lambda: [(25 << 20, 0xFFFFF)])
    monkeypatch.setattr(s7, "core_classes", lambda: {0: 0xFFFFF})
    monkeypatch.setattr(s7.os, "cpu_count", lambda: 20)
    assert [(c["ccd"], c["cpus"]) for c in s7.ccd_candidates()] == [("CCD0", "0-9"), ("CCD1", "10-19")]


def test_the_uncoupled_scenes_travelled_with_the_hand_off():
    """MIGRATION.md 4.1: the five S3 baseline scenes are handoff/baseline_scenes/ (card_shuffle_20.json and supp/), not the old
    machine's worktree"""
    assert s7.S3_BASELINE == s7.ROOT / "handoff" / "baseline_scenes"
    assert [n for n, _ in s7.UNCOUPLED] == ["card_shuffle_20", "card_shuffle_probe2", "cube_on_slope", "sphere_in_sphere", "two_cubes_momentum"]
    assert all(p.exists() for _, p in s7.UNCOUPLED)


def test_a_timed_run_raises_the_marker_while_it_runs(sandbox):
    """the day/night rule's marker (env.md, 2026-10-22): output/s7/TIMED_RUN_IN_PROGRESS exists from a timed run's launch to its
    canary after, and not after; an untimed run raises none"""
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", []) == 0
    assert FakeRun.marker_at_launch == [True] and not (sandbox.out / "TIMED_RUN_IN_PROGRESS").exists()
    assert s7.run_one("y", sandbox.root / "x.json", 40, "aero_run.exe", [], untimed=True) == 0
    assert FakeRun.marker_at_launch == [True, False] and not (sandbox.out / "TIMED_RUN_IN_PROGRESS").exists()


# ------------------------------------------------------------------------- Task 19: the report's columns, the gates' corrected method
FRAME_LOG = (
    "[2026-10-24 04:30:54.705] [info] step policy cfl: 39 steps a frame\n"
    "[2026-10-24 04:31:03.721] [info] frame    1  t 0.005000  steps   20  sweeps mean 3.26 max 4  capped 0  flagged 0  redo 0  walls 3538"
    "     6830.0 ms\n"
    "[2026-10-24 04:31:13.468] [info] frame    2  t 0.010000  steps   20  sweeps mean 3.72 max 5  capped 0  flagged 0  redo 0  walls 3505"
    "     6834.0 ms\n")


def test_frame_clock_from_the_runner_log(tmp_path):
    """D6's time lies outside the ledger's step clock (Task 17): the runner's frame lines give each frame's wall clock and steps"""
    log = tmp_path / "aero_run.log"
    log.write_text(FRAME_LOG + "[2026-10-24 04:31:23.000] [info] frame    3  t 0.0150", encoding="utf-8")   # a line cut short: skipped
    assert s7.frame_clock(log) == [(1, 20, 6830.0), (2, 20, 6834.0)]
    assert s7.frame_clock(tmp_path / "none.log") == []
    w = s7.wall_row({"total_ms": np.full(40, 341.0)}, s7.frame_clock(log))
    assert w["frame_ms"] == pytest.approx((6830.0 + 6834.0) / 40) and w["outside_ms"] == pytest.approx(0.6)
    assert s7.wall_row({"total_ms": np.full(40, 341.0)}, []) is None


def test_report_row_has_the_adaptation_passes_and_the_frame_clock(sandbox):
    d = sandbox.out / "p1/cost/b2_e4_40f"
    write_ledger(d, cost_ledger(total=341.0), verdict="idle")
    (d / "aero_run.log").write_text(FRAME_LOG, encoding="utf-8")
    cells, r = s7.report_row("p1/cost/b2_e4_40f")
    head = s7.REPORT_HEAD
    assert len(cells) == len(head) and head.index("adaptation passes") == head.index("Poisson a commit") + 1
    assert cells[head.index("adaptation passes")] == "–" and r["adapt_passes"] is None           # no air ledger
    assert cells[head.index("frame clock")] == "341.6" and cells[head.index("outside the step")] == "0.60"
    write_csv(d / "air_ledger.csv", ["step", "adapt_passes"], [[i, 2 + 2 * (i % 2)] for i in range(40)])
    cells, r = s7.report_row("p1/cost/b2_e4_40f")
    assert cells[head.index("adaptation passes")] == "3.00"
    (d / "aero_run.log").unlink()
    cells, _ = s7.report_row("p1/cost/b2_e4_40f")
    assert cells[head.index("frame clock")] == "–" and cells[head.index("outside the step")] == "–"


def test_report_takes_a_baseline_per_run_and_the_phase2_table(sandbox, capsys):
    """S7 phase 2 Task 13 (section 4.3's table, each scene against its own baseline): report's --baseline-of RUN=BASE, repeatable,
    gives a run its own "against" column, --baseline staying every other run's; --phase2 adds a second table of section 3.2's counts
    row for every run (items_counts_row's cells without the change column); a malformed --baseline-of exits 2 naming it"""
    write_ledger(sandbox.out / "a", cost_ledger(total=341.0), verdict="idle")
    write_ledger(sandbox.out / "b", cost_ledger(total=682.0), verdict="idle")
    write_ledger(sandbox.out / "base_a", cost_ledger(total=682.0))
    write_ledger(sandbox.out / "base_b", cost_ledger(total=341.0))

    def rows(out, run):
        return [ln for ln in out.splitlines() if ln.startswith(f"| {run} |")]

    assert s7.main(["report", "a", "b", "--baseline", "base_b", "--baseline-of", "a=base_a"]) == 0
    out = capsys.readouterr().out
    assert "2.00× faster" in rows(out, "a")[0]                 # against base_a (base_b would read 1.00×)
    assert "0.50× faster" in rows(out, "b")[0]                 # against base_b (base_a would read 1.00×)
    assert "on a factor" not in out                            # no --phase2: the cost table alone
    assert s7.main(["report", "a", "b", "--baseline-of", "a=base_a", "--baseline-of", "b=base_a"]) == 0
    out = capsys.readouterr().out
    assert "2.00× faster" in rows(out, "a")[0] and "1.00× faster" in rows(out, "b")[0]
    assert s7.main(["report", "a", "b", "--baseline-of", "a=base_a"]) == 0     # no --baseline: b's column a dash
    out = capsys.readouterr().out
    assert rows(out, "b")[0].split(" | ")[s7.REPORT_HEAD.index("against the baseline")] == "–"

    assert s7.main(["report", "a", "b", "--baseline", "base_b", "--phase2"]) == 0
    out = capsys.readouterr().out
    head = [ln for ln in out.splitlines() if ln.startswith("| run |") and "on a factor" in ln]
    assert len(head) == 1
    for word in ("K", "Newton a solve", "PCG a Newton step", "relax", "anderson a step", "robin_tol_max", "poisson_warm a step",
                 "on a factor"):
        assert f"| {word} |" in head[0]
    assert len(rows(out, "a")) == 2 and len(rows(out, "b")) == 2                # one row a run in each table
    assert rows(out, "a")[1] == s7.items_counts_row("a", "a").rsplit(" | ", 1)[0] + " |"   # the counts row without its change column
    assert rows(out, "a")[1].count(" | ") == head[0].count(" | ")

    assert s7.main(["report", "a", "--baseline-of", "a"]) == 2
    err = capsys.readouterr().err
    assert "--baseline-of" in err and "'a'" in err


US = 1000   # ns a µs: nsys's times are ns


def make_cg_trace(path, mode, drop_body=(), extra=False):
    """a hand-made nsys SQLite export of 3 steps with 2 Robin solves each, every solve inside the `solve` part of an `air.robin` range,
    with N CG iterations (the steps' N below). The GPU's truth: an iteration's two kernels 38 + 38 µs and 8 µs of idle (the period
    84 µs), a prologue of 20 µs of kernels and 30 µs of idle. mode "node" (--cuda-graph-trace=node): one CG graph launch a solve, its
    kernels with their graphNodeId and the launch's correlationId, stretched to 40 + 40 µs and 10 + 10 µs by the trace and the body
    launched every 180 µs (nsys's idle at each body launch, Task 7b); drop_body: the (step, solve) whose body CUPTI did not record (its
    prologue only). mode "graph" (--cuda-graph-trace=graph): one CUPTI_ACTIVITY_KIND_GRAPH_TRACE row a launch, 50 + 84 N µs, and no
    kernel of the graph. mode "loop" (acceleration.air_cg_graph=false, the same kernels as direct launches): the prologue, then each
    iteration's k_body_a (the iteration's first, once an iteration) and k_body_b, 38 + 38 µs, and the host's readback, 226 µs
    marker to marker"""
    import sqlite3
    c = sqlite3.connect(path)
    c.executescript("""
        create table StringIds (id integer, value text);
        create table NVTX_EVENTS (start integer, end integer, eventType integer, text text, globalTid integer, textId integer,
                                  domainId integer);
        create table CUPTI_ACTIVITY_KIND_KERNEL (start integer, end integer, correlationId integer, demangledName integer,
                                                shortName integer, registersPerThread integer, blockX integer, blockY integer,
                                                blockZ integer, gridX integer, gridY integer, gridZ integer,
                                                staticSharedMemory integer, dynamicSharedMemory integer, graphNodeId integer,
                                                graphId integer);
        create table CUPTI_ACTIVITY_KIND_MEMCPY (start integer, end integer, correlationId integer, bytes integer, copyKind integer,
                                                graphNodeId integer);
        create table CUPTI_ACTIVITY_KIND_MEMSET (start integer, end integer, correlationId integer, bytes integer, memKind integer,
                                                graphNodeId integer);
        create table CUPTI_ACTIVITY_KIND_RUNTIME (start integer, end integer, globalTid integer, correlationId integer, nameId integer);
        create table CUPTI_ACTIVITY_KIND_GRAPH_TRACE (start integer, end integer, correlationId integer, graphId integer,
                                                     graphExecId integer);
    """)
    c.executemany("insert into StringIds values (?, ?)", {1: "k_prologue", 2: "k_body_a", 3: "k_body_b", 4: "k_datum", 5: "k_readout",
                                                          10: "cudaLaunchKernel", 11: "cudaGraphLaunch_v10000"}.items())
    nvtx = [(0, None, 75, "S7", 7, None, 2)]
    kern, rt, gt = [], [], []
    corr = [100]

    def call(t, name):
        corr[0] += 1
        rt.append((t, t + 1, 7, corr[0], name))
        return corr[0]
    Ns = [[20, 25], [30, 22], [26, 24]]
    for s, row in enumerate(Ns):
        nvtx.append((s * 10000 * US, s * 10000 * US + 9000 * US, 59, "step", 7, None, 2))
        for k, N in enumerate(row):
            b = s * 10000 * US + k * 4000 * US + 10 * US
            nvtx.append((b, b + 3900 * US, 59, "air.robin", 7, None, 2))
            nvtx.append((b + 300, b + 3800 * US, 59, "solve", 7, None, 2))
            kern.append((b + 1 * US, b + 51 * US, call(b + 200, 10), 4, 4, None))          # the datum, outside the solve's range
            g0 = b + 60 * US
            if mode in ("node", "graph"):
                gc = call(b + 400, 11)
                if mode == "node":
                    kern += [(g0, g0 + 10 * US, gc, 1, 1, 1), (g0 + 10 * US, g0 + 20 * US, gc, 1, 1, 2)]
                    if (s, k) not in drop_body:
                        for i in range(N):
                            t = g0 + 35 * US + i * 180 * US
                            kern += [(t, t + 40 * US, gc, 2, 2, 3), (t + 40 * US, t + 80 * US, gc, 3, 3, 4)]
                else:
                    gt.append((g0, g0 + (50 + 84 * N) * US, gc, 9, 9))
            else:
                kern.append((g0, g0 + 20 * US, call(b + 400, 10), 1, 1, None))
                for i in range(N):
                    t = g0 + 50 * US + i * 226 * US
                    kern += [(t, t + 38 * US, call(b + 500 + 3 * i, 10), 2, 2, None),
                             (t + 38 * US, t + 76 * US, call(b + 501 + 3 * i, 10), 3, 3, None)]
    if extra:   # a graph launched outside every `solve` range (the commit's, a Newton graph's): not the Robin solves'
        gc = call(29500 * US, 11)
        if mode == "graph":
            gt.append((29600 * US, 29900 * US, gc, 8, 8))
    c.executemany("insert into NVTX_EVENTS values (?, ?, ?, ?, ?, ?, ?)", nvtx)
    c.executemany("insert into CUPTI_ACTIVITY_KIND_KERNEL values (?, ?, ?, ?, ?, 32, 128, 1, 1, 100, 1, 1, 0, 0, ?, 1)", kern)
    c.executemany("insert into CUPTI_ACTIVITY_KIND_RUNTIME values (?, ?, ?, ?, ?)", rt)
    c.executemany("insert into CUPTI_ACTIVITY_KIND_GRAPH_TRACE values (?, ?, ?, ?, ?)", gt)
    c.commit()
    c.close()
    n = len(Ns)
    return {"step": np.arange(n), "sweeps": np.ones(n), "n_walls": np.full(n, 100.0),
            "poisson_iters_mean": np.array([np.mean(r) for r in Ns]), "commit_iters": np.zeros(n)}


def test_while_bodies_of_a_node_level_trace(tmp_path):
    """the node-level trace's WHILE bodies: N the count of the nodes that ran more than once, the body's busy time an iteration, the
    trace's own period (the body's first node, start to start), which holds nsys's idle at every body launch, and the body's kernels
    by name (the marker of an iteration: a kernel the body runs once and the prologue never)"""
    db = tmp_path / "node.sqlite"
    make_cg_trace(db, "node", drop_body={(2, 1)})
    b = s7.while_bodies(db, "solve")
    assert b["launches"] == 6 and b["with_body"] == 5 and b["iterations"] == 20 + 25 + 30 + 22 + 26
    assert b["busy_us"] == pytest.approx(80.0) and b["node_period_us"] == pytest.approx(180.0)
    assert b["node_fraction"] == pytest.approx(80 / 180)
    assert b["body_names"] == {"k_body_a": 1, "k_body_b": 1} and b["marker"] == "k_body_a"
    per = b["per_launch"]
    assert [(p["step"], p["N"]) for p in per] == [(0, 20), (0, 25), (1, 30), (1, 22), (2, 26), (2, 0)]
    assert per[0]["once_busy_us"] == pytest.approx(20.0) and per[-1]["N"] == 0   # the launch without its body recorded


def test_loop_iterations_between_the_markers(tmp_path):
    """the plain loop's iterations (direct launches): each iteration's kernels from one marker launch to the next"""
    db = tmp_path / "loop.sqlite"
    make_cg_trace(db, "loop")
    lo = s7.loop_iterations(db, "k_body_a", "solve")
    assert lo["solves"] == 6 and lo["iterations"] == 20 + 25 + 30 + 22 + 26 + 24
    assert lo["busy_us"] == pytest.approx(76.0) and lo["loop_period_us"] == pytest.approx(226.0)


def test_poisson_iteration_on_the_right_period(tmp_path):
    """the gate's method (Task 7b, the ledger 2026-10-22 23:35; Task 19): the graph-level trace's span of each CG graph over its
    iterations (from the paired node-level launch) is the iteration's period with the prologue's time spread over the iterations, an
    upper bound; the iteration's kernel time comes from the direct launches of the plain loop (the node-level trace stretches the
    kernels of a graph), so the fraction on the right period is a lower bound; the node-level reading beside it"""
    node, graph, loop = tmp_path / "node.sqlite", tmp_path / "graph.sqlite", tmp_path / "loop.sqlite"
    Ln = make_cg_trace(node, "node", drop_body={(2, 1)})
    Lg = make_cg_trace(graph, "graph", extra=True)
    Ll = make_cg_trace(loop, "loop")
    g = s7.poisson_gate(node, Ln, graph, Lg, loop, Ll, first=0)
    N = 20 + 25 + 30 + 22 + 26
    assert g["paired"] == 5 and g["busy_us"] == pytest.approx(80.0) and g["marker"] == "k_body_a"
    assert g["node_period_us"] == pytest.approx(180.0) and g["node_fraction"] == pytest.approx(80 / 180)
    assert g["graph_period_us"] == pytest.approx((5 * 50 + 84 * N) / N)
    assert g["loop_busy_us"] == pytest.approx(76.0)
    assert g["fraction"] == pytest.approx(76 / ((5 * 50 + 84 * N) / N)) and g["gate"] == "met"
    assert g["node_on_graph"] == pytest.approx(80 / ((5 * 50 + 84 * N) / N))     # the stretched kernels over the right period
    Lg2 = dict(Lg, poisson_iters_mean=Lg["poisson_iters_mean"] + np.array([0.0, 0.5, 0.0]))   # step 1's counts differ: not paired
    assert s7.poisson_gate(node, Ln, graph, Lg2, loop, Ll, first=0)["paired"] == 3
    only = s7.poisson_gate(node, Ln, first=0)              # the node-level trace alone: its own period, no gate reading
    assert only["fraction"] is None and only["gate"] == "not measured (no graph-level trace)"
    no_loop = s7.poisson_gate(node, Ln, graph, Lg, first=0)
    assert no_loop["fraction"] is None and no_loop["gate"].startswith("not measured (no run of the plain loop")
    lines = s7.poisson_lines(g)
    assert any("not the GPU's" in ln for ln in lines) and any(f"{g['fraction']:.3f}" in ln for ln in lines)


def make_api_trace(path):
    """two steps, each with the counter's synchronising calls in each part of the step (the S7 ranges) and the calls it does not count"""
    import sqlite3
    c = sqlite3.connect(path)
    c.executescript("""
        create table StringIds (id integer, value text);
        create table NVTX_EVENTS (start integer, end integer, eventType integer, text text, globalTid integer, textId integer,
                                  domainId integer);
        create table CUPTI_ACTIVITY_KIND_MEMCPY (start integer, end integer, correlationId integer, bytes integer, copyKind integer,
                                                graphNodeId integer);
        create table CUPTI_ACTIVITY_KIND_MEMSET (start integer, end integer, correlationId integer, bytes integer, memKind integer,
                                                graphNodeId integer);
        create table CUPTI_ACTIVITY_KIND_RUNTIME (start integer, end integer, globalTid integer, correlationId integer, nameId integer);
        create table ENUM_CUDA_MEM_KIND (id integer, name text, label text);
        create table ENUM_CUDA_MEMCPY_OPER (id integer, name text, label text);
        insert into ENUM_CUDA_MEM_KIND values (0, 'K_PAGEABLE', 'Pageable'), (1, 'K_PINNED', 'Pinned'), (2, 'K_DEVICE', 'Device');
        insert into ENUM_CUDA_MEMCPY_OPER values (1, 'K_HTOD', 'Host-to-Device'), (2, 'K_DTOH', 'Device-to-Host'),
                                                 (8, 'K_DTOD', 'Device-to-Device');
    """)
    names = {1: "cudaStreamSynchronize_ptsz_v7000", 2: "cudaMemset_ptds_v7000", 3: "cudaMemcpy_v3020", 4: "cudaMemcpyAsync_v3020",
             5: "cudaLaunchKernel_v7000", 6: "cudaStreamSynchronize_v3020", 7: "cudaDeviceSynchronize_v3020", 8: "cudaEventSynchronize"}
    c.executemany("insert into StringIds values (?, ?)", names.items())
    nvtx, rt, cp, ms = [(0, None, 75, "S7", 7, None, 2)], [], [], []
    corr = [0]

    def call(t, dur_us, name, copy=None, memset=None):
        corr[0] += 1
        rt.append((t, t + int(dur_us * US), 7, corr[0], name))
        if copy is not None:
            cp.append((t, t + 1, corr[0], 8, copy, None))
        if memset is not None:
            ms.append((t, t + 1, corr[0], 8, memset, None))
    for s in range(2):
        o = s * 1000 * US
        nvtx += [(o, o + 990 * US, 59, "step", 7, None, 2), (o + 10 * US, o + 200 * US, 59, "air.begin", 7, None, 2),
                 (o + 200 * US, o + 600 * US, 59, "sweep 0", 7, None, 2), (o + 210 * US, o + 400 * US, 59, "shell.solve", 7, None, 2),
                 (o + 215 * US, o + 250 * US, 59, "ccd", 7, None, 2),
                 (o + 410 * US, o + 590 * US, 59, "air.robin", 7, None, 2), (o + 600 * US, o + 800 * US, 59, "commit.shell", 7, None, 2),
                 (o + 650 * US, o + 750 * US, 59, "commit.air", 7, None, 2), (o + 810 * US, o + 820 * US, 59, "sheet_state", 7, None, 2)]
        call(o + 20 * US, 120, 1)                       # air.begin: a stream synchronisation of the air's stream, 120 µs
        call(o + 150 * US, 2, 2, memset=2)              # air.begin: a memset of device memory (nsys's kind 2: not a wait)
        call(o + 220 * US, 60, 3, copy=2)               # shell.solve: a D2H copy, 60 µs
        call(o + 300 * US, 5, 3, copy=1)                # shell.solve: an H2D copy
        call(o + 310 * US, 3, 3, copy=8)                # shell.solve: a D2D copy (not a wait)
        call(o + 320 * US, 1, 4, copy=2)                # cudaMemcpyAsync: not counted
        call(o + 330 * US, 1, 5)                        # a launch: not counted
        call(o + 420 * US, 10, 6)                       # air.robin: a stream synchronisation, 10 µs
        call(o + 610 * US, 1, 7)                        # commit.shell (outside commit.air): a device synchronisation
        call(o + 700 * US, 55, 6)                       # commit.air: 55 µs
        call(o + 815 * US, 2, 3, copy=1)                # sheet_state: an H2D copy
        call(o + 900 * US, 50, 8)                       # the driver (no part): an event synchronisation, 50 µs (blocking: >= 50)
        call(o + 950 * US, 1, 2, memset=1)              # the driver: a memset of pinned host memory (the host's: a round trip)
    call(3000 * US, 500, 6)                             # outside every step: not a step's
    c.executemany("insert into NVTX_EVENTS values (?, ?, ?, ?, ?, ?, ?)", nvtx)
    c.executemany("insert into CUPTI_ACTIVITY_KIND_RUNTIME values (?, ?, ?, ?, ?)", rt)
    c.executemany("insert into CUPTI_ACTIVITY_KIND_MEMCPY values (?, ?, ?, ?, ?, ?)", cp)
    c.executemany("insert into CUPTI_ACTIVITY_KIND_MEMSET values (?, ?, ?, ?, ?, ?)", ms)
    c.commit()
    c.close()


def test_api_classes_of_the_synchronising_calls(tmp_path):
    """the synchronisation gate on blocking calls (the ledger 2026-10-24 02:45, Task 16's review I-1): the counter's calls a step split
    into memsets and device-to-device copies (not waits), host round trips (synchronisations, D2H and H2D copies) and the round trips
    whose host duration is 50 µs or more, by the part of the step that makes them"""
    db = tmp_path / "api.sqlite"
    make_api_trace(db)
    a = s7.api_classes(db, first=0)
    assert a["steps"] == 2
    assert a["total"] == dict(counted=11.0, not_waits=2.0, round_trips=9.0, blocking=4.0)
    G = a["groups"]
    assert G["air.begin"] == dict(counted=2.0, not_waits=1.0, round_trips=1.0, blocking=1.0)
    assert G["shell.solve"] == dict(counted=3.0, not_waits=1.0, round_trips=2.0, blocking=1.0)
    assert G["air.robin"]["round_trips"] == 1.0 and G["air.robin"]["blocking"] == 0.0
    assert G["commit.air"]["blocking"] == 1.0 and G["commit.shell"]["round_trips"] == 1.0 and G["commit.shell"]["blocking"] == 0.0
    assert G["sheet_state"]["round_trips"] == 1.0 and G["driver"] == dict(counted=2.0, not_waits=0.0, round_trips=2.0, blocking=1.0)
    A = a["apis"]
    assert A["cudaMemcpy D2D"]["not_waits"] == 1.0 and A["cudaMemset"] == dict(counted=2.0, not_waits=1.0, round_trips=1.0, blocking=0.0)
    assert A["cudaStreamSynchronize (the air's stream)"]["blocking"] == 1.0 and A["cudaMemcpy D2H"]["blocking"] == 1.0
    S = a["subgroups"]                                  # the decision points by the innermost sub-range of their part
    assert S["shell.solve > ccd"] == dict(counted=1.0, not_waits=0.0, round_trips=1.0, blocking=1.0)
    assert S["shell.solve (the rest)"] == dict(counted=2.0, not_waits=1.0, round_trips=1.0, blocking=0.0)
    assert sum(d["counted"] for d in S.values()) == pytest.approx(a["total"]["counted"])
    assert s7.api_classes(db, first=1)["steps"] == 1
    text = "\n".join(s7.api_lines(a))
    assert "round trips" in text and "50 µs" in text


def test_an_untimed_run_under_the_callers_own_hold(sandbox):
    """env.md: an untimed trace of an implementer's is GPU work under its own hold; the run's wait ignores the caller's hold only"""
    (sandbox.out / "HOLD.t19").write_text("t19")
    assert s7.run_one("u", sandbox.root / "x.json", 2, "aero_run.exe", [], untimed=True, own_hold="t19") == 0
    assert s7.run_one("v", sandbox.root / "x.json", 2, "aero_run.exe", [], untimed=True, wait_h=1e-5) == 3   # another's hold waits
    with pytest.raises(SystemExit):
        s7.main(["run", "w", "--scene", str(sandbox.root / "x.json"), "--hold", "t19"])   # a timed run: release the hold first



# ------------------------------------------------------------------------------------- Task 19 fix round 1 (the rulings of 20:05)
def test_the_canaries_before_and_after_are_medians_of_three(sandbox, monkeypatch):
    """a single out-of-band canary decides nothing: the median of three, before and after the run, each sample 60 s apart"""
    sleeps = []
    monkeypatch.setattr(s7.time, "sleep", lambda s: sleeps.append(s))
    sandbox.canaries += [dict(BAD), dict(IDLE), dict(IDLE)] + [{**IDLE, "air_ms_per_step": 50.0}, dict(IDLE), dict(IDLE)]
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 0
    info = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "idle" and info["canary_before"] == IDLE and info["canary_after"] == IDLE
    assert info["canary_before_samples"][0] == BAD and info["canary_after_samples"][0]["air_ms_per_step"] == 50.0
    assert sleeps.count(s7.CANARY_SAMPLE_GAP_S) == 4 and s7.CANARY_SAMPLE_GAP_S == 60.0   # two gaps before, two after


def whole_run(n=5000):
    """a whole run's columns at a steady state with the work varying step to step (test_aero_v7.py's, at 5,000 steps)"""
    robin, iters = np.full(n, 23.2 * 0.77), np.full(n, 23.2)
    nw = np.full(n, 28.0) * (1 + 0.1 * np.sin(np.arange(n) / 50.0))
    pc = np.full(n, 6000.0) * (1 + 0.2 * np.cos(np.arange(n) / 70.0))
    return robin, iters, nw, pc


def test_rejudge_records_the_final_rule_beside_the_verdict_at_the_time(sandbox):
    """the re-judgement of a kept run under the final rules (the whole-run check from its ledger; the canaries under the bands,
    "undetermined" when the run has one canary after where the rule takes three): a new run.json field, the verdict untouched"""
    d = sandbox.out / "p1/gate/g"
    d.mkdir(parents=True)
    robin, iters, nw, pc = whole_run(n=5000)
    robin[:1000] *= 0.83
    cols = {"step": np.arange(5000), "n_walls": np.full(5000, 3500), "sweeps": np.full(5000, 4), "robin_ms": robin * 5,
            "poisson_iters_mean": iters, "shell_ms": 1.0 * nw + 0.025 * pc, "shell_pcg_iters": pc, "shell_newton": nw}
    write_csv(d / "ledger.csv", list(cols), np.column_stack([cols[c] for c in cols]).tolist())
    run = {"verdict": "shared", "why": ["canary after the run: air_ms_per_step", "the in-run window check: the window from step 0"],
           "canary_before": IDLE, "canary_after": {**IDLE, "air_ms_per_step": 46.0}, "exit": 0}
    (d / "run.json").write_text(json.dumps(run))
    assert s7.main(["rejudge", "p1/gate/g"]) == 0
    info = json.loads((d / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "shared" and info["why"] == run["why"]                  # the verdict at the time kept
    r = info["rejudged"]
    assert r["window_check"]["first_out"] is None and r["window_check"]["rule"] == "whole run"
    assert r["canary_after"].startswith("undetermined (one canary where the rule takes three")
    assert r["verdict"].startswith("undetermined (one canary where the rule takes three")
    run["canary_after"] = dict(IDLE)                  # a single canary within its band: still undetermined (the re-review's R-3)
    (d / "run.json").write_text(json.dumps(run))
    assert s7.main(["rejudge", "p1/gate/g"]) == 0
    r = json.loads((d / "run.json").read_text(encoding="utf-8"))["rejudged"]
    assert r["canary_after"].startswith("undetermined (one canary where the rule takes three") and "within" not in r["canary_after"]
    assert r["verdict"].startswith("undetermined (one canary where the rule takes three")
    run.update(canary_before_samples=[dict(IDLE)] * 3, canary_after_samples=[dict(IDLE)] * 3)   # the medians of three: judged
    (d / "run.json").write_text(json.dumps(run))
    assert s7.main(["rejudge", "p1/gate/g"]) == 0
    assert json.loads((d / "run.json").read_text(encoding="utf-8"))["rejudged"]["verdict"] == "idle under the final rules"
    (d / "ledger.csv").unlink()                       # no ledger: not judged
    assert s7.main(["rejudge", "p1/gate/g"]) == 0
    r = json.loads((d / "run.json").read_text(encoding="utf-8"))["rejudged"]
    assert r["window_check"] == "no ledger: not judged" and r["verdict"] == "no ledger: not judged"
    write_csv(d / "ledger.csv", list(cols), np.column_stack([cols[c] for c in cols]).tolist())
    (d / "run.json").write_text(json.dumps({"verdict": "untimed", "why": [], "exit": 0}))      # an untimed run: the window check only
    assert s7.main(["rejudge", "p1/gate/g"]) == 0
    assert json.loads((d / "run.json").read_text(encoding="utf-8"))["rejudged"]["verdict"] == "untimed (the window check within)"


def test_poisson_report_compares_the_trace_with_an_untraced_run(sandbox, tmp_path, capsys):
    """the graph-level trace's cost on the Robin solves: the ledgers' robin_ms over the steps whose counts agree (M-11)"""
    node, graph = tmp_path / "pr", tmp_path / "pr_graph"
    for pre, L, mode in ((node, None, "node"), (graph, None, "graph")):
        pre.mkdir()
        Lx = make_cg_trace(str(pre) + ".sqlite", mode, extra=mode == "graph")
        Lx["robin_ms"] = np.array([1.015, 1.015, 1.015]) if mode == "graph" else np.ones(3)
        write_csv(pre / "ledger.csv", list(Lx), np.column_stack([Lx[c] for c in Lx]).tolist())
    u = sandbox.out / "unt"
    u.mkdir()
    Lu = {**make_cg_trace(str(tmp_path / "u.sqlite"), "node"), "robin_ms": np.ones(3)}
    write_csv(u / "ledger.csv", list(Lu), np.column_stack([Lu[c] for c in Lu]).tolist())
    out = s7.poisson_report(node, graph, untraced="unt", first=0)
    tc = out["tracing_cost"]
    assert tc["steps"] == 3 and tc["ratio"] == pytest.approx(1.015) and tc["within"] is True
    assert "+1.5 %" in capsys.readouterr().out


def test_items_prints_the_frame_clock(sandbox, capsys):
    """cmd_items' D6 line beside the row (M-11)"""
    write_ledger(sandbox.out / "p1/t5/e4_40f", cost_ledger(total=341.0), verdict="idle")
    (sandbox.out / "p1/t5/e4_40f/aero_run.log").write_text(FRAME_LOG, encoding="utf-8")
    assert s7.main(["items", "--task", "5", "--run", "p1/t5/e4_40f"]) == 0
    assert "the frames' wall clock 341.60 ms a step over 40 steps, outside the step clock 0.600 ms a step" in capsys.readouterr().out


def test_profile_and_ncu_take_the_callers_hold(monkeypatch):
    """`profile --hold WHO` and `ncu --hold WHO` reach their commands (M-11)"""
    seen = []
    monkeypatch.setattr(s7, "cmd_profile", lambda a: seen.append(("profile", a.hold)) or 0)
    monkeypatch.setattr(s7, "cmd_ncu", lambda a: seen.append(("ncu", a.hold)) or 0)
    assert s7.main(["profile", "--tag", "t", "--hold", "t19"]) == 0
    assert s7.main(["ncu", "--tag", "t", "--range", "nfm", "--kernel", "k", "--skip", "2", "--hold", "t19"]) == 0
    assert seen == [("profile", "t19"), ("ncu", "t19")]



def test_the_fallback_is_marked_on_the_verdict(sandbox):
    """the re-review's R-2: a run judged by the whole-run check's fallback carries the mark beside its verdict (run.json's verdict_note,
    run.txt's verdict line), not only in window_check.rule; the verdict keyword itself stays (the keep logic reads it)"""
    assert s7.run_one("x", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 0   # a flat 3,000-step ledger: rank 1
    info = json.loads((sandbox.out / "x" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "idle" and "median after start-up (the fit ill-conditioned)" in info["verdict_note"]
    assert "verdict: idle (the in-run check: median after start-up (the fit ill-conditioned))" in (sandbox.out / "x" / "run.txt").read_text()
    s7.main(["rejudge", "x"])
    assert "median after start-up (the fit ill-conditioned)" in json.loads((sandbox.out / "x" / "run.json").read_text())["rejudged"]["verdict"]


def test_idle_values_need_five_percent_agreement_on_every_measure(sandbox, monkeypatch):
    """the re-review's R-5: five canaries within the gate's 10 % on the air step but spread 7 % write no idle values"""
    monkeypatch.setattr(s7, "CANARY", sandbox.root / "x.json")
    (sandbox.out / "canary_idle.json").unlink()
    sandbox.canaries += [{**IDLE, "air_ms_per_step": 40.0 * (1.0 + 0.07 * (k % 2))} for k in range(6)]   # alternating 7 %
    assert s7.cmd_canary(canary_args(budget=6)) == 5 and not (sandbox.out / "canary_idle.json").exists()


SWEEP_COLS = ["step", "t", "h", "sweep", "d_warm_cold", "d_cold_inner", "d_cold_pcg", "d_cold_path", "tol_state", "e_warm", "e_cold", "de",
              "tol_energy", "newton_warm", "newton_cold", "pcg_warm", "pcg_cold"]


def sweep_row(step, sweep, d, tol, de=0.0, tol_e=1e-12, nw=1, nc=3):
    return [step, 1e-4 * step, 1e-4, sweep, d, 0.0, tol / 3.0, 2e-9, tol, 1.0, 1.0, de, tol_e, nw, nc, 200 * nw, 200 * nc]


def test_sweepcheck_counts_the_rows_over_a_tolerance(sandbox, capsys):
    """S7 phase 2 Task 1 (P2-RA2): sweepcheck reads sweep_crosscheck.csv; three rows, one over the state tolerance, give S 1 and exit 1;
    a clean run exits 0; a run without the CSV exits 2"""
    for name, rows in (("bad", [sweep_row(0, 1, 1e-10, 1e-9), sweep_row(0, 2, 3e-9, 1e-9), sweep_row(1, 1, 5e-10, 1e-9, de=5e-13)]),
                       ("clean", [sweep_row(0, 1, 1e-10, 1e-9), sweep_row(1, 1, 2e-10, 1e-9)])):
        (sandbox.out / name).mkdir()
        write_csv(sandbox.out / name / "sweep_crosscheck.csv", SWEEP_COLS, rows)
    s = s7.sweepcheck_summary(sandbox.out / "bad" / "sweep_crosscheck.csv")
    assert s["solves"] == 3 and s["over_state"] == 1 and s["over_energy"] == 0
    assert s["worst_step"] == 0 and s["worst_sweep"] == 2 and abs(s["worst_ratio"] - 3.0) < 1e-12
    assert abs(s["worst_energy_ratio"] - 0.5) < 1e-12 and s["newton_warm"] == 1.0 and s["newton_cold"] == 3.0
    assert s7.main(["sweepcheck", "bad"]) == 1
    out = capsys.readouterr().out
    assert "bad: 3 later solves, 1 over the state tolerance, 0 over the energy tolerance; the largest d/tol 3 at step 0 sweep 2" in out
    assert s7.main(["sweepcheck", "clean"]) == 0
    assert "clean: 2 later solves, 0 over the state tolerance, 0 over the energy tolerance" in capsys.readouterr().out
    assert s7.main(["sweepcheck", "clean", "absent"]) == 2
    (sandbox.out / "nan").mkdir()   # a value that is not finite counts as over
    write_csv(sandbox.out / "nan" / "sweep_crosscheck.csv", SWEEP_COLS, [sweep_row(0, 1, 1e-10, 1e-9, de=float("nan"))])
    assert s7.sweepcheck_summary(sandbox.out / "nan" / "sweep_crosscheck.csv")["over_energy"] == 1


FACTOR_COLS = ["step", "solve", "newton", "on_factor", "factor_age", "stale", "iters_run", "iters_bj", "conv_run", "conv_bj", "ms_run",
               "ms_bj", "rd_ratio_run", "rd_ratio_bj"]


def factor_row(step, on, stale, it_r, it_b, ms_r, ms_b):
    return [step, 0, 0, on, (step - 0) if on else -1, stale, it_r, it_b, 1, 1, ms_r, ms_b, 9e-5, 9.5e-5]


def test_factorcheck_reads_the_gate_at_067(sandbox, capsys):
    """S7 phase 2 Task 7 (P2-RA14): factorcheck sums T_run and T_bj over factor_crosscheck.csv's Newton steps, the absent and stale ones
    included: a run at 0.6 of block-Jacobi passes (exit 0), one at 0.7 misses (exit 1), a run without the CSV exits 2"""
    passing = [factor_row(0, 0, 0, 200, 200, 5.0, 5.0), factor_row(3, 1, 0, 2, 200, 2.0, 5.0), factor_row(4, 1, 1, 3, 200, 2.0, 5.0),
               factor_row(5, 1, 0, 2, 200, 3.0, 5.0)]           # T_run 12 / T_bj 20 = 0.6
    missing = [factor_row(0, 0, 0, 200, 200, 5.0, 5.0), factor_row(3, 1, 0, 3, 200, 4.0, 5.0), factor_row(4, 1, 1, 3, 200, 3.0, 5.0),
               factor_row(5, 1, 0, 2, 200, 2.0, 5.0)]           # T_run 14 / T_bj 20 = 0.7
    for name, rows in (("pass", passing), ("miss", missing)):
        (sandbox.out / name).mkdir()
        write_csv(sandbox.out / name / "factor_crosscheck.csv", FACTOR_COLS, rows)
    s = s7.factorcheck_summary(sandbox.out / "pass" / "factor_crosscheck.csv")
    assert s["newton"] == 4 and abs(s["on_factor"] - 0.75) < 1e-12 and abs(s["absent"] - 0.25) < 1e-12 and abs(s["stale"] - 0.25) < 1e-12
    assert abs(s["ratio"] - 0.6) < 1e-12 and s["passed"] and abs(s["ms_run"] - 3.0) < 1e-12 and abs(s["ms_bj"] - 5.0) < 1e-12
    assert abs(s["it_run"] - 51.75) < 1e-12 and abs(s["us_run"] - 1000.0 * 12.0 / 207.0) < 1e-9
    assert s7.main(["factorcheck", "pass"]) == 0
    out = capsys.readouterr().out
    assert "pass: 4 Newton steps, 75.0 % on the factor (25.0 % absent, 25.0 % stale)" in out and "T_run / T_bj = 0.6000: the gate at 0.67 PASSED" in out
    m = s7.factorcheck_summary(sandbox.out / "miss" / "factor_crosscheck.csv")
    assert abs(m["ratio"] - 0.7) < 1e-12 and not m["passed"]
    assert s7.main(["factorcheck", "miss"]) == 1
    assert "T_run / T_bj = 0.7000: the gate at 0.67 MISSED" in capsys.readouterr().out
    assert s7.main(["factorcheck", "pass", "absent"]) == 2


def test_run_records_the_binarys_sha256(sandbox):
    """S7 phase 2 Task 1's fix round 1: run.json and run.txt name the SHA-256 of the binary the run launched (timed and untimed); a
    binary that cannot be read records None"""
    import hashlib
    exe_bytes = b"MZ a stand-in runner\x00\x01\x02" * 1000
    b = sandbox.root / "aero_run_x.exe"
    b.write_bytes(exe_bytes)
    want = hashlib.sha256(exe_bytes).hexdigest()
    assert s7.file_sha256(b) == want and s7.file_sha256(sandbox.root / "absent.exe") is None
    for name, untimed in (("t", False), ("u", True)):
        assert s7.run_one(name, sandbox.root / "x.json", 40, b, [], untimed=untimed) == 0
        info = json.loads((sandbox.out / name / "run.json").read_text(encoding="utf-8"))
        assert info["binary_sha256"] == want and info["verdict"] == ("untimed" if untimed else "idle")
        assert f"binary_sha256: {want}\n" in (sandbox.out / name / "run.txt").read_text(encoding="utf-8")
    assert s7.run_one("n", sandbox.root / "x.json", 40, sandbox.root / "absent.exe", [], untimed=True) == 0
    assert json.loads((sandbox.out / "n" / "run.json").read_text(encoding="utf-8"))["binary_sha256"] is None


# ------------------------------------------------------------------------------------------------ S7 phase 2 Task 2: the matrix

SWEEPS_CSV_COLS = ["step", "k", "r_p", "r_d", "dv", "tol"]


def matrix_run(out, name, alpha, m, K, capped=0, n=40, mom_bad=0, q=0.5, accel=None):  # noqa: PLR0913
    """a synthetic matrix run output/s7/<out>/<name>: a ledger of n steps whose mean sweeps is K (two sweep counts mixed), `capped`
    capped steps, `mom_bad` converged steps with mom_err above the bound; resolved_config.json's acceleration block (relax, anderson,
    or `accel`); sweeps.csv with the per-sweep contraction q (each step's sweeps 1.. with max(r_p, r_d) = q^(k-1))"""
    lo = int(np.floor(K))
    n_hi = int(round((K - lo) * n))
    sweeps = np.array([lo + 1] * n_hi + [lo] * (n - n_hi))
    cap = np.zeros(n)
    cap[:capped] = 1
    mom_err = np.full(n, 1e-9)
    bound = np.full(n, 1e-8)
    idx = [i for i in range(n) if not cap[i]][:mom_bad]
    mom_err[idx] = 1e-7
    cols = cost_ledger(n=n)
    cols.update(sweeps=sweeps, capped=cap, mom_err=mom_err, mom_err_bound=bound, relax=np.full(n, alpha),
                anderson_accepted=np.zeros(n))
    d = out / name
    write_ledger(d, cols)
    rc = {"simulation": {"dt": 5e-3}, "acceleration": accel or {"profile": "s7", "relax": alpha, "anderson": m}}
    (d / "resolved_config.json").write_text(json.dumps(rc))
    rows = []
    for s in range(n):
        for k in range(1, int(sweeps[s]) + 1):
            v = q ** (k - 1)
            rows.append([s, k, v, 0.5 * v, 1.0, 1e-3])
    write_csv(d / "sweeps.csv", SWEEPS_CSV_COLS, rows)


V4_REF = {10: (1.58, 2), 55: (1.21, 0), 300: (1.04, 3)}   # (1.0, 0)'s V4 mean sweeps and capped steps, beside S3M's


E4_K = {(1.0, 0): 4.70, (1.0, 3): 4.60, (1.3, 0): 3.90, (1.3, 3): 3.80, (1.5, 0): 3.20, (1.5, 3): 3.50, (1.7, 0): 3.40,
        (1.7, 3): 3.00}   # the synthetic matrix's K on E4: (1.7, 3) the least, then (1.5, 0), then (1.7, 0)


def matrix_cells(out, e4=None, v4=None):
    """the eight E4 cells and twenty-four V4 cells of the matrix under output/s7/<out> (E4_K; V4 a little under (1.0, 0)'s with its
    capped steps); the reference (1.0, 0) twice; e4 / v4: {(alpha, m): K} and {(sigma_s, alpha, m): (K, capped)} overrides"""
    for a in (1.0, 1.3, 1.5, 1.7):
        for m in (0, 3):
            matrix_run(out, f"e4_a{a:.1f}_m{m}", a, m, (e4 or {}).get((a, m), E4_K[(a, m)]))
            for s, (k0, c0) in V4_REF.items():
                spec = (v4 or {}).get((s, a, m), (k0 - 0.01 * (a - 1.0), c0))
                matrix_run(out, f"v4_{s}_a{a:.1f}_m{m}", a, m, spec[0], capped=spec[1], n=200)
    matrix_run(out, "e4_a1.0_m0_rep1", 1.0, 0, 4.7 + 0.001)


def test_matrix_reads_the_cells_and_decides(sandbox, capsys):
    """P2-RC9: (1.7, 3) has the least K but one more V4 capped step than (1.0, 0) at sigma_s 300: refused (i); the next admissible cell
    is adopted; a variant where that cell's V4 mean sweeps at sigma_s 55 are 1.240 (above S3M's 1.215 + 0.02, clause (v)) moves the
    decision on, and one where they exceed (1.0, 0)'s by more than max(3 delta_K, 0.015) does too"""
    out = sandbox.out / "p2/t2/matrix"
    matrix_cells(out, v4={(300, 1.7, 3): (1.03, 4)})
    row = s7.matrix_row(out / "e4_a1.5_m0")
    assert row["steps"] == 40 and abs(row["K"] - 3.2) < 1e-9 and row["capped"] == 0 and row["mom_viol"] == 0
    assert abs(row["q_median"] - 0.5) < 1e-12 and row["q_share_ge1"] == 0.0 and row["relax"] == 1.5 and row["anderson"] == 0
    assert s7.main(["matrix", "--tag", "p2/t2/matrix", "--json", str(out / "matrix.json")]) == 0
    txt = capsys.readouterr().out
    assert "adopted: relax 1.5, anderson 0" in txt
    assert "(1.7, 3)" in txt and "V4 capped at 300: 4 > 3" in txt
    d = json.loads((out / "matrix.json").read_text(encoding="utf-8"))
    assert d["adopted"] == [1.5, 0] and abs(d["delta_K"] - 0.005) < 1e-12   # |K1 - K2| = 0.001, floored at 0.005
    # (v): the next cell (1.5, 0) at sigma_s 55 above S3M's 1.215 + 0.02 -> refused; (1.7, 0) adopted
    out2 = sandbox.out / "p2/t2/matrix2"
    matrix_cells(out2, v4={(300, 1.7, 3): (1.03, 4), (55, 1.5, 0): (1.24, 0)})
    assert s7.main(["matrix", "--tag", "p2/t2/matrix2"]) == 0
    txt = capsys.readouterr().out
    assert "adopted: relax 1.7, anderson 0" in txt and "V4 sweeps at 55: 1.240 > S3M's 1.215 + 0.02" in txt
    # (v): more sweeps than (1.0, 0)'s + max(3 delta_K, 0.015) at sigma_s 10 (1.58 + 0.015 < 1.60 < 1.606) -> refused
    out3 = sandbox.out / "p2/t2/matrix3"
    matrix_cells(out3, v4={(300, 1.7, 3): (1.03, 4), (10, 1.5, 0): (1.60, 2)})
    assert s7.main(["matrix", "--tag", "p2/t2/matrix3"]) == 0
    txt = capsys.readouterr().out
    assert "adopted: relax 1.7, anderson 0" in txt and "V4 sweeps at 10: 1.600 > (1.0, 0)'s 1.580 + 0.015" in txt


def test_matrix_asks_for_repeats_on_a_tie(sandbox, capsys):
    """two admissible cells within max(3 delta_K, 0.015) with one E4 run each: exit 4 and a repeat line naming both; with three runs
    each and still tied: the incumbent (1.5, 0) taken"""
    out = sandbox.out / "p2/t2/tie"
    matrix_cells(out, e4={(1.5, 0): 3.000, (1.7, 0): 3.005, (1.5, 3): 3.5, (1.7, 3): 3.3})
    assert s7.main(["matrix", "--tag", "p2/t2/tie"]) == 4
    txt = capsys.readouterr().out
    line = next(x for x in txt.splitlines() if x.startswith("repeat:"))
    assert sorted(line.split(":", 1)[1].split()) == ["e4_a1.5_m0", "e4_a1.7_m0"]
    for name, a, K in (("e4_a1.5_m0", 1.5, 3.002), ("e4_a1.7_m0", 1.7, 2.999)):
        for k in (1, 2):
            matrix_run(out, f"{name}_rep{k}", a, 0, K)
    assert s7.main(["matrix", "--tag", "p2/t2/tie"]) == 0
    assert "adopted: relax 1.5, anderson 0" in capsys.readouterr().out


def test_matrix_refuses_a_mislabelled_cell(sandbox, capsys):
    """a run named e4_a1.3_m0 whose resolved acceleration block says relax 1.5: exit 2 naming it (a --set not applied)"""
    out = sandbox.out / "p2/t2/bad"
    matrix_cells(out)
    matrix_run(out, "e4_a1.3_m0", 1.3, 0, 4.25, accel={"profile": "s7", "relax": 1.5, "anderson": 0})
    assert s7.main(["matrix", "--tag", "p2/t2/bad"]) == 2
    assert "e4_a1.3_m0" in capsys.readouterr().err


def test_the_launch_band_is_one_sided_before_and_after_a_run(sandbox):
    """the controller's rulings of 2026-10-27 04:15 (after a run) and 06:45 (before it): the canary passes a launch round trip below
    the idle value by any amount (-32 %: idle, the verdict naming the fast mode, before, after or both) and refuses one above it by more
    than 10 % (+12 % after: shared; +12 % before: three tries refused, the run not started); the PCG and the air step keep their
    symmetric bands"""
    fast = {**IDLE, "launch_us": IDLE["launch_us"] * 0.68}
    slow = {**IDLE, "launch_us": IDLE["launch_us"] * 1.12}
    assert s7.v7.canary_within(IDLE, fast, IDLE)[0] and not s7.v7.canary_within(IDLE, slow, IDLE)[0]
    assert s7.v7.canary_within(fast, IDLE, IDLE)[0] and not s7.v7.canary_within(slow, IDLE, IDLE)[0]
    assert not s7.v7.canary_within(IDLE, {**fast, "air_ms_per_step": IDLE["air_ms_per_step"] * 0.85}, IDLE)[0]
    assert not s7.v7.canary_within({**fast, "pcg_us_per_iter": IDLE["pcg_us_per_iter"] * 0.94}, IDLE, IDLE)[0]
    sandbox.canaries += [dict(IDLE)] * 3 + [dict(fast)] * 3
    assert s7.run_one("f", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 0
    info = json.loads((sandbox.out / "f" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "idle" and "the launch after 14 µs against the idle 20, -32 %: the fast mode after a run, passed by the " \
        "ruling of 2026-10-27" in info["verdict_note"] and "before" not in info["verdict_note"]
    assert "passed by the ruling of 2026-10-27" in (sandbox.out / "f" / "run.txt").read_text(encoding="utf-8")
    sandbox.canaries += [dict(IDLE)] * 3 + [dict(slow)] * 3
    assert s7.run_one("s", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 5
    info = json.loads((sandbox.out / "s" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "shared" and "launch_us 22.4 against idle 20 (+12.0 %, the band 10 % above)" in info["why"][0]
    FakeRun.started.clear()
    sandbox.canaries += [dict(fast)] * 3 + [dict(IDLE)] * 3   # -32 % before the run: started, and named
    assert s7.run_one("b", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 0 and len(FakeRun.started) == 1
    info = json.loads((sandbox.out / "b" / "run.json").read_text(encoding="utf-8"))
    assert info["verdict"] == "idle" and info["verdict_note"].startswith(
        "the launch before 14 µs against the idle 20, -32 %: the fast mode before the run, passed by the ruling of 2026-10-27 06:45")
    assert "canary before the run: the launch before 14 µs against the idle 20, -32 %: the fast mode before the run, passed by the ruling" \
        in (sandbox.out / "waits.log").read_text(encoding="utf-8")
    sandbox.canaries += [dict(fast)] * 6                    # fast before and after: both named
    assert s7.run_one("ba", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 0
    note = json.loads((sandbox.out / "ba" / "run.json").read_text(encoding="utf-8"))["verdict_note"]
    assert "the fast mode before the run" in note and "the fast mode after a run" in note
    FakeRun.started.clear()
    sandbox.canaries += [dict(slow)] * 9                    # three tries of three, each +12 % before the run: refused, not started
    assert s7.run_one("sb", sandbox.root / "x.json", 40, "aero_run.exe", [], repeats=0) == 6 and FakeRun.started == []
    assert "canary before the run: launch_us 22.4 against idle 20 (+12.0 %, the band 10 % above): not started (try 3 of 3)" in \
        (sandbox.out / "waits.log").read_text(encoding="utf-8")


# S7 phase 2 Task 5 (Task 10's review M4): the ledger comparers of tool/aero_ledger_compare.py, on hand-made ledgers
def _import_ledger_compare():
    import aero_ledger_compare as lc
    return lc


def _air_run(tmp_path, name, rows):
    d = tmp_path / name
    d.mkdir()
    cols = ["step", "t", "J_norm", "m_a_trace", "commit_ms", "growth_calls"]
    write_csv(d / "air_ledger.csv", cols, rows)
    text = (d / "air_ledger.csv").read_text(encoding="utf-8")
    (d / "air_ledger.csv").write_text("# air ledger\n# fine_level 5\n" + text, encoding="utf-8")   # the '#' header lines
    return d


def test_air_ledger_compare_equal_differing_and_ignored_columns(tmp_path, capsys):
    lc = _import_ledger_compare()
    ref = _air_run(tmp_path, "ref", [[0, 0, "1.5", "0.25", "20.1", 3], [1, 0.005, "1.75", "0.5", "20.3", 3]])
    same = _air_run(tmp_path, "same", [[0, 0, "1.5", "0.25", "99.9", 7], [1, 0.005, "1.75", "0.5", "1.0", 8]])   # only the clock and growth_calls
    assert lc.main(["air", str(same), str(ref)]) == 0 and "AIR LEDGER VERDICT: EQUAL" in capsys.readouterr().out
    one = _air_run(tmp_path, "one", [[0, 0, "1.5", "0.25", "20.1", 3], [1, 0.005, "1.7500001", "0.5", "20.3", 3]])   # one cell differs
    assert lc.main(["air", str(one), str(ref)]) == 1
    out = capsys.readouterr().out
    assert "J_norm: 1 rows differ (UNEXPECTED), the first at row 1" in out and "DIFFERENT" in out
    assert lc.main(["air", str(one), str(ref), "--expect", "J_norm"]) == 0   # named as differing by design
    short = _air_run(tmp_path, "short", [[0, 0, "1.5", "0.25", "20.1", 3]])
    assert lc.main(["air", str(short), str(ref)]) == 1   # the rows' counts differ


def _coupled_run(tmp_path, name, rows):
    d = tmp_path / name
    d.mkdir()
    write_csv(d / "ledger.csv", ["step", "J_norm", "m_a_trace", "mom_err_bound", "sweeps", "api_syncs", "sweep_ms"], rows)
    return d


def test_mom_compare_bounds_the_two_columns_relatively(tmp_path, capsys):
    lc = _import_ledger_compare()
    ref = _coupled_run(tmp_path, "ref", [[0, "2.5", "0.5", "0", 8, 10, 3.0], [1, "2.5", "0.25", "1e-13", 8, 10, 3.1]])
    near = _coupled_run(tmp_path, "near", [[0, "2.5", "0.50003", "0", 8, 99, 9.0], [1, "2.5", "0.25", "1.00005e-13", 8, 11, 1.0]])
    assert lc.main(["mom", str(near), str(ref)]) == 0
    out = capsys.readouterr().out
    assert "m_a_trace: the largest relative difference" in out and "V4 MOM VERDICT: OK" in out
    far = _coupled_run(tmp_path, "far", [[0, "2.5", "0.5002", "0", 8, 10, 3.0], [1, "2.5", "0.25", "1e-13", 8, 10, 3.1]])   # 4e-4 relative
    assert lc.main(["mom", str(far), str(ref)]) == 1 and "V4 MOM VERDICT: NOT OK" in capsys.readouterr().out
    other = _coupled_run(tmp_path, "other", [[0, "2.5000001", "0.5", "0", 8, 10, 3.0], [1, "2.5", "0.25", "1e-13", 8, 10, 3.1]])   # another column
    assert lc.main(["mom", str(other), str(ref)]) == 1 and "J_norm: 1 rows differ" in capsys.readouterr().out
    zero = _coupled_run(tmp_path, "zero", [[0, "2.5", "0.5", "1e-20", 8, 10, 3.0], [1, "2.5", "0.25", "1e-13", 8, 10, 3.1]])   # 0 against a nonzero
    assert lc.main(["mom", str(zero), str(ref)]) == 1


# S7 phase 2 Task 5b (spec 7.5's measured option): probe-overlap on two hand-made windows
def _overlap_run(out, name, probed_ms, verdict="idle", sha="aa", stream=False, steps=60, stride=20):
    """a window of `steps` steps probed every `stride` from step 0: total_ms 100 a step, 101 on the unprobed steps next to a probed one,
    probed_ms on a probed step and 1000 on step 0 (before the 10th step: not counted); the air ledger's probe_ms 35 on a probed step"""
    d = out / name
    d.mkdir(parents=True)
    rows, air = [], []
    for s in range(steps):
        p = s % stride == 0
        near = min(abs(s - k) for k in range(0, steps, stride)) <= 3
        total = 1000.0 if s == 0 else (probed_ms if p else (101.0 if near else 100.0))
        rows.append([s, int(p), total])
        air.append([s + 1, int(p), 35.0 if p else 0.0])
    write_csv(d / "ledger.csv", ["step", "probe", "total_ms"], rows)
    write_csv(d / "air_ledger.csv", ["step", "probe", "probe_ms"], air)
    (d / "run.json").write_text(json.dumps({"verdict": verdict, "binary_sha256": sha}), encoding="utf-8")
    (d / "resolved_config.json").write_text(json.dumps({"acceleration": {"probe_stream": stream}}), encoding="utf-8")
    return d


def test_probe_overlap_reads_the_probed_steps_against_their_neighbours(sandbox, capsys):
    """per window delta = the probed steps' mean total_ms (from the 10th step: steps 20 and 40) minus the unprobed steps' within +-3 of
    one (17-19, 21-23, 37-39, 41-43: 101 ms each); adopted when delta_stream <= 0.5 delta_inplace and both windows idle; exit 2 for two
    binaries or a probe_stream not false, true"""
    _overlap_run(sandbox.out / "p", "inplace", 136.0)
    _overlap_run(sandbox.out / "p", "stream", 111.0, stream=True)
    o = s7.probe_overlap(sandbox.out / "p" / "inplace")
    assert o["probed"] == 2 and o["neighbours"] == 12 and o["steps"] == 51
    assert o["probed_ms"] == 136.0 and o["neighbour_ms"] == 101.0 and o["delta"] == 35.0 and o["probe_ms"] == 35.0
    assert o["verdict"] == "idle" and o["probe_stream"] is False
    assert s7.main(["probe-overlap", "--runs", "p/inplace", "p/stream"]) == 0
    out = capsys.readouterr().out
    assert "p/inplace: idle, probe_stream false, binary aa; delta 35.000 ms a probed step (2 probed steps at 136.000 ms, 12 unprobed " \
        "neighbours within +-3 at 101.000 ms; the steps from 9, 51 of them); the air ledger's probe_ms 35.000 a probed step" in out
    assert "delta_inplace 35.000 ms, delta_stream 10.000 ms a probed step: the ratio 0.286 (the rule: <= 0.5, both windows idle): " \
        "ADOPTED" in out
    _overlap_run(sandbox.out / "p", "half", 119.0, stream=True)      # 18 ms of 35: more than half left
    assert s7.main(["probe-overlap", "--runs", "p/inplace", "p/half"]) == 0
    assert "NOT ADOPTED (delta_stream / delta_inplace 0.514 > 0.5)" in capsys.readouterr().out
    _overlap_run(sandbox.out / "p", "shared", 111.0, verdict="shared", stream=True)
    assert s7.main(["probe-overlap", "--runs", "p/inplace", "p/shared"]) == 0
    assert "NOT ADOPTED (the stream window is shared, not idle)" in capsys.readouterr().out
    _overlap_run(sandbox.out / "p", "other", 111.0, sha="bb", stream=True)
    assert s7.main(["probe-overlap", "--runs", "p/inplace", "p/other"]) == 2
    assert "different binaries" in capsys.readouterr().err
    assert s7.main(["probe-overlap", "--runs", "p/stream", "p/inplace"]) == 2   # the roles swapped
    assert "expected false, true" in capsys.readouterr().err
    assert s7.main(["probe-overlap", "--runs", "p/inplace", "p/absent"]) == 2


# ------------------------------------------------------------------------------------ the Robin tolerance's calibration (phase 2 Task 3)

def _calib_run(root, variant, scene, sweeps, poisson_robin=20.0, commit=10, capped=0, ratio=0.01, jc_rel=0.0, refuse_at=None, jn_rel=None):
    """a synthetic calibration run output/s7/<root>/cal_<scene>_<variant>: one step per entry of sweeps (each with walls), the air ledger's
    poisson_iters = commit + poisson_robin (sweeps + 1), the per-sweep rows (ratio on every one; refuse_at = (step, k): that sweep's
    tol_ok 0 with the next sweep's r_p_prev and r_d_prev below the stop test, a refusal), the steps' rows (J_norm 1 + 0.5 jn_rel, jn_rel
    jc_rel when not given; I = (0, 0, 1)) and three walls a step (J_c = (0.5, -0.25, 0.25) times (1 + jc_rel) on the first)"""
    d = root / f"cal_{scene}_{variant}"
    d.mkdir(parents=True)
    tol = "adaptive" if variant == "adaptive" else (1e-6 if variant in ("1e-6b", "cold") else float(variant))
    (d / "resolved_config.json").write_text(json.dumps({"acceleration": {"robin_tol": tol, "robin_warm": variant != "cold",
                                                                         "step_policy": "cfl" if scene == "e4" else "legacy"},
                                                        "coupling": {"eps_a": 1e-6, "eps_r": 1e-2}}), encoding="utf-8")
    n = len(sweeps)
    write_csv(d / "ledger.csv", ["step", "sweeps", "capped", "n_walls"], [[i, sweeps[i], 1 if i < capped else 0, 3] for i in range(n)])
    write_csv(d / "air_ledger.csv", ["step", "poisson_iters", "commit_iters"],
              [[i, commit + poisson_robin * (sweeps[i] + 1), commit] for i in range(n)])
    rows = []
    for i in range(n):
        for k in range(1, sweeps[i] + 1):
            ok = 0 if refuse_at == (i, k) else 1
            r_prev = 1e-9 if refuse_at == (i, k - 1) else 1e-3
            rows.append([i, k, 1e-5, ok, 7, 9, r_prev, r_prev, 1.0, 1e-2, ratio * r_prev, ratio])
    write_csv(d / "robin_calibration.csv", ["step", "k", "tol", "tol_ok", "iters", "ref_iters", "r_p_prev", "r_d_prev", "S_sigma", "dv", "dnu",
                                            "ratio"], rows)
    write_csv(d / "robin_calibration_steps.csv", ["step", "sweeps", "capped", "J_norm", "I_x", "I_y", "I_z", "sweep0_iters", "robin_iters",
                                                  "commit_iters"],
              [[i, sweeps[i], 0, 1.0 + 0.5 * (jc_rel if jn_rel is None else jn_rel), 0, 0, 1, 11, poisson_robin * (sweeps[i] + 1), commit]
               for i in range(n)])
    rec = np.dtype([("ids", "<i4", (4,)), ("J", "<f8")])
    with open(d / "robin_calibration_jc.bin", "wb") as f:
        for i in range(n):
            a = np.zeros(3, rec)
            a["ids"] = [[0, 1, 2, 2], [1, 1, 3, 2], [2, 5, 7, 2]]
            a["J"] = [0.5 * (1 + jc_rel), -0.25, 0.25]
            f.write(np.array([i, 3], "<i4").tobytes() + a.tobytes())
    return d


def _calib_set(root, overrides=None):
    """every run of the calibration (the five variants on E4 and the three V4 scenes, E4's second 1e-6 run and its cold run), the
    defaults of _calib_run with overrides {(variant, scene): kwargs}"""
    P = {"1e-6": 30.0, "1e-5": 25.0, "1e-4": 20.1, "1e-3": 18.0, "adaptive": 20.0, "1e-6b": 30.0, "cold": 33.0}
    base = {"e4": [4, 4, 4, 4, 4], "v4_10": [2, 2, 1, 1, 2], "v4_55": [1, 1, 1, 1, 2], "v4_300": [1, 1, 1, 1, 1]}
    for v in s7.ROBIN_VARIANTS + ("1e-6b", "cold"):
        for s in s7.ROBIN_SCENES:
            if v in ("1e-6b", "cold") and s != "e4":
                continue
            kw = dict(sweeps=base[s], poisson_robin=P[v] / 5.0)
            kw.update((overrides or {}).get((v, s), {}))
            _calib_run(root, v, s, **kw)


def test_robin_calib_decides_by_the_rule(sandbox, capsys):
    """the plan's Step 9 rule on synthetic runs: C by the sweeps (+0.05 of the 1e-6 run's), the capped steps, section 3.5's tol row on V4,
    the J_c deviation (< 0.01, both measures) and the ratio (<= eta on every sweep); the pick the fewest Poisson iterations a step on E4,
    a fixed tolerance within (1 + max(0.01, 2 delta_P)) of the rule's winning (P-RB9), without the rule the loosest fixed one in C, C = {1e-6}
    keeping 1e-6; the refusals counted; a mislabelled run refused (exit 2), a missing one named (exit 3)"""
    root = sandbox.out / "p2" / "t3"
    # 1e-3: E4's sweeps +0.2 (out of C); 1e-4 within 1 % of the rule: P-RB9 picks 1e-4 over "adaptive"
    _calib_set(root, {("1e-3", "e4"): dict(sweeps=[4, 4, 4, 5, 4]), ("adaptive", "e4"): dict(sweeps=[4, 4, 4, 4, 4], refuse_at=(1, 3))})
    assert s7.main(["robin-calib", "--tag", "p2/t3", "--out", str(sandbox.out / "cal.md")]) == 0
    out = capsys.readouterr().out
    assert "1e-3: not in C: e4: mean sweeps 4.2000 > 1e-6's 4.0000 + 0.05" in out
    assert "C = {1e-6, 1e-5, 1e-4, adaptive}" in out
    assert ("the decision: the rule has the fewest (30.000); the loosest fixed f in C within (1 + max(0.01, 2 delta_P) = 1.0100) x 30.000 = "
            "30.300: 1e-4 (30.100), P-RB9 -> robin_tol 1e-4") in out
    rows, bad = s7.robin_calib_rows(root)
    assert not bad and rows[("adaptive", "e4")]["refusals"] == 1 and rows[("adaptive", "e4")]["tol_ok0"] == 1
    assert rows[("1e-4", "e4")]["poisson_robin"] == pytest.approx(20.1 / 5) and rows[("1e-4", "e4")]["poisson_step"] == pytest.approx(10 + 20.1)
    assert (sandbox.out / "cal.md").read_text(encoding="utf-8").strip().endswith("-> robin_tol 1e-4")
    # the rule's ratio above eta on one V4 scene: the rule out of C, the loosest fixed tolerance in C
    root2 = sandbox.out / "p2" / "t3b"
    _calib_set(root2, {("1e-3", "e4"): dict(sweeps=[4, 4, 4, 5, 4]), ("adaptive", "v4_55"): dict(sweeps=[1, 1, 1, 1, 2], ratio=0.2)})
    assert s7.main(["robin-calib", "--tag", "p2/t3b"]) == 0
    out = capsys.readouterr().out
    assert "adaptive: not in C: v4_55: the ratio up to 0.2 > eta = 0.1" in out
    assert "is not in C: the loosest fixed tolerance in C, 1e-4 -> robin_tol 1e-4" in out
    # every looser variant out (the J_c deviation 2 %, section 3.5's capped steps on V4 300): C = {1e-6}
    root3 = sandbox.out / "p2" / "t3c"
    _calib_set(root3, {("1e-5", "e4"): dict(jc_rel=0.04), ("1e-4", "v4_300"): dict(sweeps=[1, 1, 1, 1, 1], capped=4),
                       ("1e-3", "v4_10"): dict(sweeps=[2, 2, 2, 2, 2]), ("adaptive", "v4_55"): dict(sweeps=[1, 1, 1, 1, 2], jc_rel=0.03)})
    assert s7.main(["robin-calib", "--tag", "p2/t3c"]) == 0
    out = capsys.readouterr().out
    assert "1e-5: not in C: e4: J_c deviation 0.02 per wall (< 0.01); e4: J_norm deviation 0.02 per step (< 0.01; the repeat's floor 0)" in out
    assert "e4: the repeat's per-step J_norm floor 0 < 0.01: the per-step measure a criterion" in out
    assert "1e-4: not in C: v4_300: capped 4 > 1e-6's 0; v4_300: capped 4 > S3M's 3" in out
    assert "1e-3: not in C: v4_10: mean sweeps 2.0000 > 1e-6's 1.6000 + 0.05; v4_10: mean sweeps 2.0000 > S3M's + 0.02 = 1.606" in out
    assert "C = {1e-6}" in out and "-> robin_tol 1e-6" in out
    # a run whose resolved settings are not its name's; a missing run
    cfg = json.loads((root3 / "cal_e4_1e-5" / "resolved_config.json").read_text(encoding="utf-8"))
    cfg["acceleration"]["robin_tol"] = 1e-4
    (root3 / "cal_e4_1e-5" / "resolved_config.json").write_text(json.dumps(cfg), encoding="utf-8")
    assert s7.main(["robin-calib", "--tag", "p2/t3c"]) == 2
    assert "a mislabelled run: cal_e4_1e-5 (resolved robin_tol 0.0001" in capsys.readouterr().err
    import shutil
    shutil.rmtree(root / "cal_v4_55_1e-5")
    assert s7.main(["robin-calib", "--tag", "p2/t3"]) == 3
    assert "missing runs: cal_v4_55_1e-5" in capsys.readouterr().err


def test_robin_calib_jnorm_floor(sandbox, capsys):
    """the controller's ruling on Task 3's hand-back: on a scene with a repeat run at 1e-6 (E4's 1e-6b) the per-step |dJ_norm| / J_norm is a
    criterion only when the repeat's floor (the same measure of the repeat against the 1e-6 run) is below 0.01, else it is reported with the
    floor named and excludes nothing; the per-wall measure stays a criterion on every scene"""
    # a floor above the limit (the repeat's J_norm 2 % off): 1e-5's 2 % per step is reported, not a reason; 1e-4's per-wall 2 % still is
    root = sandbox.out / "p2" / "t3f"
    _calib_set(root, {("1e-6b", "e4"): dict(jn_rel=0.04), ("1e-5", "e4"): dict(jn_rel=0.04), ("1e-4", "e4"): dict(jc_rel=0.04, jn_rel=0.0),
                      ("1e-3", "e4"): dict(sweeps=[4, 4, 4, 5, 4]), ("adaptive", "e4"): dict(sweeps=[4, 4, 4, 5, 4])})
    assert s7.main(["robin-calib", "--tag", "p2/t3f"]) == 0
    out = capsys.readouterr().out
    assert "e4: the repeat's per-step J_norm floor 0.02 >= 0.01: the per-step measure reported, not a criterion" in out
    assert ("1e-5: in C; reported: e4: J_norm deviation 0.02 per step (the repeat's floor 0.02 >= 0.01: not a criterion)") in out
    assert "1e-4: not in C: e4: J_c deviation 0.02 per wall (< 0.01)" in out
    assert "C = {1e-6, 1e-5}" in out and "-> robin_tol 1e-5" in out
    # the same J_norm deviation under a floor below the limit (the repeat equal to the 1e-6 run): the measure applied, 1e-5 out of C
    root2 = sandbox.out / "p2" / "t3g"
    _calib_set(root2, {("1e-6b", "e4"): dict(jn_rel=0.004), ("1e-5", "e4"): dict(jn_rel=0.04), ("1e-4", "e4"): dict(jc_rel=0.04, jn_rel=0.0),
                       ("1e-3", "e4"): dict(sweeps=[4, 4, 4, 5, 4]), ("adaptive", "e4"): dict(sweeps=[4, 4, 4, 5, 4])})
    assert s7.main(["robin-calib", "--tag", "p2/t3g"]) == 0
    out = capsys.readouterr().out
    assert "e4: the repeat's per-step J_norm floor 0.002 < 0.01: the per-step measure a criterion" in out
    assert "1e-5: not in C: e4: J_norm deviation 0.02 per step (< 0.01; the repeat's floor 0.002)" in out
    assert "C = {1e-6}" in out and "-> robin_tol 1e-6" in out


def test_read_jc_bin_drops_a_record_cut_short(tmp_path):
    rec = np.dtype([("ids", "<i4", (4,)), ("J", "<f8")])
    a = np.zeros(2, rec)
    a["ids"] = [[1, 2, 3, 0], [4, 5, 6, 1]]
    a["J"] = [1.5, -2.5]
    body = np.array([7, 2], "<i4").tobytes() + a.tobytes()
    (tmp_path / "jc.bin").write_bytes(body + np.array([8, 2], "<i4").tobytes() + a.tobytes()[:30])
    got = s7.read_jc_bin(tmp_path / "jc.bin")
    assert list(got) == [7] and got[7][0].tolist() == [[1, 2, 3, 0], [4, 5, 6, 1]] and got[7][1].tolist() == [1.5, -2.5]


# ------------------------------------------------------------------------------- the multigrid's cycle variants (phase 2 Task 4)

def _mg_run(root, name, variant, a=0.5, b=0.4, c=0.3, d=0.4, scale=1.0, n=40, verdict="idle", sha="aa", noise=0.0):
    """a synthetic E4 window (or screen run) output/s7/<root>/<name> of n steps (the step column from 0): sweeps 3, 4, 5 in turn (with walls,
    so S = sweeps + 1), the Robin solves' Poisson iterations I = round(scale (10 + step % 7)) S and the commit's C = 4 + step % 3 in the air
    ledger (poisson_iters = I + C, its comment line first), robin_ms = a S + b I and commit_ms = c + d C (+ noise (-1)^step on robin_ms),
    total_ms = both + 100; the variant's settings in resolved_config.json ("<nu><V|W><c>"); run.json's verdict and binary. Returns the arrays
    from the 10th step"""
    m = re.fullmatch(r"(\d+)([VW])(\d+)", variant)
    dd = root / name
    dd.mkdir(parents=True)
    step = np.arange(n)
    sweeps = 3 + step % 3
    S = sweeps + 1.0
    I = np.round(scale * (10 + step % 7)) * S
    C = 4.0 + step % 3
    robin = a * S + b * I + noise * (-1.0) ** step
    commit = c + d * C
    write_csv(dd / "ledger.csv", ["step", "sweeps", "n_walls", "robin_ms", "commit_ms", "total_ms"],
              np.column_stack([step, sweeps, np.full(n, 3500), robin, commit, robin + commit + 100.0]).tolist())
    with open(dd / "air_ledger.csv", "w", newline="", encoding="utf-8") as f:
        f.write("# air ledger (synthetic)\n")
        w = csv.writer(f)
        w.writerow(["step", "poisson_iters", "commit_iters"])
        for k in range(n):
            w.writerow([k + 1, I[k] + C[k], C[k]])
    (dd / "resolved_config.json").write_text(json.dumps({"simulation": {"dt": 5e-3}, "acceleration": {
        "mg_level_iters": int(m.group(1)), "mg_cycle": m.group(2), "mg_coarsest_iters": int(m.group(3))}}))
    (dd / "run.json").write_text(json.dumps({"verdict": verdict, "binary_sha256": sha}))
    keep = step >= 10
    return dict(S=S[keep], I=I[keep], C=C[keep], rc=(robin + commit)[keep])


MG_LOG = """(a) PlateScene M 4 variant 1V10: body 64 nodes (the cycle's 43 launches, the rest 21)
(a) V6bAirMoving M 5 variant 1V10: body 72 nodes (the cycle's 51 launches, the rest 21)
(a) V6bAirMoving M 5 variant 2V10: body 92 nodes, 1V10's 72, the difference 20, the formula's 20 (the cycle's 71 launches)
(a) V6bAirMoving M 5 variant 1V20: body 92 nodes, 1V10's 72, the difference 20, the formula's 20 (the cycle's 71 launches)
(a) V6bAirMoving M 5 variant 1W10: body 941 nodes, 1V10's 72, the difference 869, the formula's 869 (the cycle's 920 launches)
(b) V6bAirMoving variant 1V10: s max 1.0000e-07 over 8 pairs, (r, M r) min 1.000000e+00 over 16 vectors
(b) V6bAirMoving variant 1V20: s max 1.2000e-05 over 8 pairs, (r, M r) min 1.000000e+00 over 16 vectors; the bound max(10 s_V, 1e-5) = 1.0000e-05: MISSED
(b) PlateScene variant 1W10: s max 3.0000e-05 over 8 pairs, (r, M r) min 1.000000e+00 over 16 vectors; the bound max(10 s_V, 1e-5) = 1.0000e-05: MISSED
(b) V6bAirMoving variant 1W10: s max 2.0000e-07 over 8 pairs, (r, M r) min 1.000000e+00 over 16 vectors; the bound max(10 s_V, 1e-5) = 1.0000e-05: within
(e) PlateScene variant 1V10: 100.00 us an iteration (60 iterations at the second count)
(e) V6bAirMoving variant 1V10: 400.00 us an iteration (60 iterations at the second count)
(e) V6bAirMoving variant 2V10: 660.00 us an iteration (60 iterations at the second count)
(e) V6bAirMoving variant 1V20: 430.00 us an iteration (60 iterations at the second count)
(e) V6bAirMoving variant 1W10: 1500.00 us an iteration (60 iterations at the second count)
"""


def test_mg_table_fits_screen_and_adoption(sandbox, capsys):
    """S7 phase 2 Task 4 (the plan's Step 6): per window robin_ms = a S + b I (no intercept) and commit_ms = c + d C by least squares from the
    10th step with R^2; the screen's robin_ms + commit_ms = P x (e)'s us / 1000 + S x (1, V, 10)'s a, the variants within 10 % of the best
    screened timed; the adoption at >= 2 % below (1, V, 10)'s mean robin_ms + commit_ms, idle, not a W variant that missed (b)'s bound"""
    root = sandbox.out / "p2" / "t4"
    log = sandbox.root / "test_air_multigrid.log"
    log.write_text(MG_LOG, encoding="utf-8")
    ref = _mg_run(root, "e4_40f_1V10", "1V10")
    r = s7.mg_row(root / "e4_40f_1V10")
    assert r["variant"] == "1V10" and r["steps"] == 30
    assert r["a"] == pytest.approx(0.5) and r["b"] == pytest.approx(0.4) and r["c"] == pytest.approx(0.3) and r["d"] == pytest.approx(0.4)
    assert r["r2_robin"] == pytest.approx(1.0) and r["r2_commit"] == pytest.approx(1.0)
    assert r["r2u_robin"] == pytest.approx(1.0) and r["r2u_commit"] == pytest.approx(1.0)
    assert r["poisson_robin"] == pytest.approx(ref["I"].sum() / ref["S"].sum()) and r["poisson_commit"] == pytest.approx(ref["C"].mean())
    assert r["robin_solve_ms"] == pytest.approx(0.5 + 0.4 * r["poisson_robin"]) and r["rc_ms"] == pytest.approx(ref["rc"].mean())
    _mg_run(root, "e4_40f_noisy", "1V10", noise=0.5)   # R^2 below 1 with noise, the fit near the truth
    q = s7.mg_row(root / "e4_40f_noisy")
    assert 0.5 < q["r2_robin"] < 1.0 and q["b"] == pytest.approx(0.4, abs=0.02)
    # S7 phase 2 Task 6 (Task 4's review M3): the no-intercept fit's uncentred R^2 (1 - SS_res / sum y^2) is at least its centred one
    assert q["r2_robin"] < q["r2u_robin"] < 1.0
    # by hand: y = (1, 1) on x = (1, 2) through the origin: beta 3/5, SS_res 0.4^2 + 0.2^2 = 0.2, sum y^2 = 2: uncentred 0.9; centred nan
    beta, r2c, r2u = s7.lstsq_fit(np.array([[1.0], [2.0]]), np.array([1.0, 1.0]))
    assert beta[0] == pytest.approx(0.6) and np.isnan(r2c) and r2u == pytest.approx(0.9)
    t = s7.mg_test_log(log)
    assert t["M"] == 5 and t["body"] == {"1V10": 72, "2V10": 92, "1V20": 92, "1W10": 941}
    assert t["us"] == {"1V10": 400.0, "2V10": 660.0, "1V20": 430.0, "1W10": 1500.0} and list(t["missed"]) == ["1W10"]
    assert t["noted"] == {"1V20": ["V6bAirMoving s 1.2e-05"]}   # a V variant above the number: noted, not excluded
    # the screen: 2V10 halves the iterations at 660 us (within 10 %), 1V20 a few fewer at 430 us, 1W10 a third at 1500 us (out)
    for v, sc in (("1V10", 1.0), ("2V10", 0.5), ("1V20", 0.9), ("1W10", 0.3)):
        _mg_run(root, f"screen_{v}", v, scale=sc, n=78, verdict="untimed")
    s = s7.mg_screen_row(root / "screen_2V10", 660.0, 0.5)
    k = np.arange(10, 78)
    P = np.mean(np.round(0.5 * (10 + k % 7)) * (4.0 + k % 3) + 4.0 + k % 3)
    assert s["poisson_step"] == pytest.approx(P) and s["screened_ms"] == pytest.approx(P * 0.66 + s["robin_solves"] * 0.5)
    screen_args = ["--screen"] + [f"p2/t4/screen_{v}" for v in ("1V10", "2V10", "1V20", "1W10")]
    assert s7.main(["mg-table", "--runs", "p2/t4/e4_40f_1V10", "--test-log", str(log), "--screen-only"] + screen_args) == 0
    out = capsys.readouterr().out
    assert "TIME 2V10" in out and "TIME 1V20" in out and "TIME 1W10" not in out and "TIME 1V10" not in out
    assert "screen 1W10:" in out and "screened out" in out
    # the windows: 2V10 below (1, V, 10) by more than 2 %: adopted; the table with the screened-out 1W10 row
    _mg_run(root, "e4_40f_2V10", "2V10", b=0.66, scale=0.5)
    _mg_run(root, "e4_40f_1V20", "1V20", b=0.43, scale=0.95)
    md = sandbox.out / "table.md"
    assert s7.main(["mg-table", "--runs", "p2/t4/e4_40f_1V10", "p2/t4/e4_40f_2V10", "p2/t4/e4_40f_1V20", "--test-log", str(log),
                    "--out", str(md)] + screen_args) == 0
    out = capsys.readouterr().out
    rows = {v: s7.mg_row(root / f"e4_40f_{v}") for v in ("1V10", "2V10", "1V20")}
    assert rows["2V10"]["rc_ms"] < 0.98 * rows["1V10"]["rc_ms"] < rows["1V20"]["rc_ms"]
    assert "above it among the V variants (noted, the bound binds the W variants) 1V20 (V6bAirMoving s 1.2e-05)" in out
    assert "2V10 ADOPTED" in out and md.read_text(encoding="utf-8").strip().splitlines()[0].startswith("| (ν, cycle, c) |")
    assert "I (R^2 uncentred 1.0000 (centred 1.0000)), commit_ms" in out and "C (R^2 centred 1.0000 (uncentred 1.0000))" in out   # M3
    assert "| (1, W, 10) | 941 |" in out and "screened out" in out and "| (2, V, 10) | 92 |" in out
    assert "missed (b)'s symmetry bound" not in out   # 1W10 has no window: nothing to exclude
    # 2V10 only 1 % below: (1, V, 10) stays; a shared 2V10 window and a W variant that missed (b): stays, the reasons named
    root2 = sandbox.out / "p2" / "t4b"
    _mg_run(root2, "e4_40f_1V10", "1V10")
    _mg_run(root2, "e4_40f_2V10", "2V10", b=0.395)
    assert s7.main(["mg-table", "--runs", "p2/t4b/e4_40f_1V10", "p2/t4b/e4_40f_2V10", "--test-log", str(log)]) == 0
    out = capsys.readouterr().out
    assert "1V10 STAYS" in out and "less than 2 %" in out
    root3 = sandbox.out / "p2" / "t4c"
    _mg_run(root3, "e4_40f_1V10", "1V10")
    _mg_run(root3, "e4_40f_2V10", "2V10", b=0.66, scale=0.5, verdict="shared")
    _mg_run(root3, "e4_40f_1W10", "1W10", b=1.5, scale=0.2)   # the cheapest, but it missed (b)'s bound
    assert s7.main(["mg-table", "--runs", "p2/t4c/e4_40f_1V10", "p2/t4c/e4_40f_2V10", "p2/t4c/e4_40f_1W10", "--test-log", str(log)]) == 0
    out = capsys.readouterr().out
    assert "1V10 STAYS" in out and "2V10's window is shared, not idle" in out
    assert "1W10 missed (b)'s symmetry bound (PlateScene s 3e-05): listed, not adopted" in out
    # refusals: another binary, no (1, V, 10) window, a screen variant without an (e) line
    _mg_run(root3, "e4_40f_1V20", "1V20", sha="bb")
    assert s7.main(["mg-table", "--runs", "p2/t4c/e4_40f_1V10", "p2/t4c/e4_40f_1V20", "--test-log", str(log)]) == 2
    assert "another binary" in capsys.readouterr().err
    assert s7.main(["mg-table", "--runs", "p2/t4c/e4_40f_2V10", "--test-log", str(log)]) == 2
    assert "no 1V10 window" in capsys.readouterr().err
    _mg_run(root3, "screen_2W20", "2W20", verdict="untimed")
    assert s7.main(["mg-table", "--runs", "p2/t4c/e4_40f_1V10", "--screen", "p2/t4c/screen_2W20", "--test-log", str(log)]) == 2
    assert "no (e) line on V6bAirMoving for 2W20" in capsys.readouterr().err
