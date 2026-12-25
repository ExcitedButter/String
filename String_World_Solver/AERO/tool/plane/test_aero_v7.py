"""Tests of tool/aero_v7.py (S3 Task 10, V7): the GPU rule's parsing (tasklist, nvidia-smi) and its start condition, the run
driver's bookkeeping with a stand-in for aero_run (run.json, run.txt, procs.log, gpu.csv; a shared run moved aside and
repeated), the step kinds (at h0, the frame landings, below h0 otherwise), the hours per simulated second, the line fit, the
analysis of a small hand-made ledger, the ledger's section-6 row (capped, converged, the bound's ratio, non-finite steps, the
cut at a scene's duration), the kept runs' order, S4's cross-check and the tables, the numbers section 5's prose quotes (the
report's last section and the JSON's "prose" key: run_extras, prose_numbers, prose_section) and the report's notes on stderr for
a run or an S4 ledger that is not there. No GPU, no aero_run.

    uv run --project tool/plane python -m pytest tool/plane/test_aero_v7.py
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

TOOL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if TOOL not in sys.path:
    sys.path.insert(0, TOOL)
import aero_v7 as v7  # noqa: E402


# ---------------------------------------------------------------------------------------------------- the GPU rule
TASKLIST = "\n".join([
    '"System Idle Process","0","Services","0","8 K"',
    '"aero_run.exe","41624","Console","1","1,201,516 K"',
    '"cs_run.exe","100","Console","1","10 K"',
    '"AIR_RUN.EXE","101","Console","1","10 K"',
    '"test_couple_redo.exe","102","Console","1","10 K"',
    '"test_aero_facade.exe","103","Console","1","10 K"',
    '"test_air_open_sides.exe","104","Console","1","10 K"',
    '"aero_view.exe","105","Console","1","10 K"',
    '"python.exe","106","Console","1","10 K"',
    '"Code.exe","107","Console","1","10 K"',
    'INFO: a line that is not a process',
])


def test_parse_tasklist_finds_the_simulation_processes():
    got = v7.parse_tasklist(TASKLIST)
    assert got == [("aero_run.exe", 41624), ("cs_run.exe", 100), ("AIR_RUN.EXE", 101), ("test_couple_redo.exe", 102),
                   ("test_aero_facade.exe", 103), ("test_air_open_sides.exe", 104)]
    # the viewer and python are not simulation processes; a run's own pid is excluded
    assert ("aero_view.exe", 105) not in got and ("python.exe", 106) not in got
    assert ("aero_run.exe", 41624) not in v7.parse_tasklist(TASKLIST, exclude=(41624,))
    assert v7.parse_tasklist("") == []


def test_parse_gpu():
    assert v7.parse_gpu("0, 2672, 23028\n") == (0.0, 2672.0, 23028.0)
    assert v7.parse_gpu("77, 4737, 23028") == (77.0, 4737.0, 23028.0)
    assert v7.parse_gpu("[N/A], 1, 2") is None
    assert v7.parse_gpu("") is None


@pytest.mark.parametrize("procs, gpu, idle", [
    ([], (0.0, 2672.0, 23028.0), True),
    ([], (4.9, 2672.0, 23028.0), True),
    ([], (5.0, 2672.0, 23028.0), False),                       # utilization at or above 5 %
    ([("cs_run.exe", 1)], (0.0, 2672.0, 23028.0), False),      # another simulation process
    (None, (0.0, 2672.0, 23028.0), False),                     # tasklist unknown
    ([], None, False),                                         # nvidia-smi unknown
])
def test_is_idle(procs, gpu, idle):
    assert v7.is_idle(procs, gpu) is idle


# ---------------------------------------------------------------------------------------------------- S7 section 4.1
CANARY_OUT = "\n".join([
    "[info] aero_canary: launches, the fused PCG, the air",
    '{"launch_us": 21.5, "pcg_us_per_iter": 25.0, "air_ms_per_step": 40.0}',
])
IDLE = {"launch_us": 20.0, "pcg_us_per_iter": 25.0, "air_ms_per_step": 40.0}


def test_other_names_the_duo_tests():
    got = v7.parse_tasklist('"test_duo_admm.exe","7","Console","1","10 K"\n')
    assert got == [("test_duo_admm.exe", 7)]


def test_parse_canary_takes_the_last_json_line():
    assert v7.parse_canary(CANARY_OUT) == {"launch_us": 21.5, "pcg_us_per_iter": 25.0, "air_ms_per_step": 40.0}
    with pytest.raises(ValueError):
        v7.parse_canary("no json here\n{\"launch_us\": 1}\n")


def test_canary_within_five_percent_before_and_after():
    ok, why = v7.canary_within(IDLE, {**IDLE, "launch_us": 20.9}, IDLE)
    assert ok, why
    ok, why = v7.canary_within({**IDLE, "pcg_us_per_iter": 26.5}, IDLE, IDLE)   # +6 %
    assert not ok and "before" in why and "pcg_us_per_iter" in why and "band 5 %" in why
    ok, why = v7.canary_within(IDLE, None, IDLE)
    assert not ok and "after" in why


def test_canary_launch_band_is_ten_percent_and_the_gpu_bands_five():
    """the ruling of 2026-10-25 03:15: the host launch round trip's band is 10 % (its 0.1 us resolution and day-to-day drift); the PCG
    keeps 5 %; the air step's 10 % since the ruling of 20:05 (below); a float tol applies to every measure"""
    assert v7.canary_tol("launch_us") == 0.10 and v7.canary_tol("pcg_us_per_iter") == 0.05 and v7.canary_tol("air_ms_per_step") == 0.10
    assert v7.canary_tol("launch_us", 0.05) == 0.05
    ok, why = v7.canary_within(IDLE, {**IDLE, "launch_us": IDLE["launch_us"] * 1.065}, IDLE)   # +6.5 %: within the launch band
    assert ok, why
    ok, why = v7.canary_within(IDLE, {**IDLE, "launch_us": IDLE["launch_us"] * 1.11}, IDLE)    # +11 %: outside it
    assert not ok and "launch_us" in why and "band 10 %" in why
    ok, why = v7.canary_within({**IDLE, "pcg_us_per_iter": IDLE["pcg_us_per_iter"] * 1.065}, IDLE, IDLE)   # +6.5 % on the PCG before: outside
    assert not ok and "pcg_us_per_iter" in why and "band 5 %" in why
    ok, why = v7.canary_within(IDLE, {**IDLE, "launch_us": IDLE["launch_us"] * 1.065}, IDLE, tol=0.05)   # the old rule on request
    assert not ok and "launch_us" in why


def test_canary_air_band_after_the_run_is_ten_percent():
    """the ruling of 2026-10-25 06:15: the after-run band of the air measure is 10 %; the ruling of 20:05 (Task 19's canary study: the
    quiet machine's air step a median 6 % above the idle values, no recovery after a run) gives it 10 % before the run too; the PCG
    keeps 5 % both times; the two tables stay (the record of the two rulings), now equal"""
    assert v7.canary_tol("air_ms_per_step") == 0.10 and v7.canary_tol("air_ms_per_step", when="after") == 0.10
    assert v7.CANARY_TOL_AFTER_BY_KEY == v7.CANARY_TOL_BY_KEY
    assert v7.canary_tol("pcg_us_per_iter", when="after") == 0.05 and v7.canary_tol("launch_us", when="after") == 0.10
    hot = {**IDLE, "air_ms_per_step": IDLE["air_ms_per_step"] * 1.09}
    ok, why = v7.canary_within(IDLE, hot, IDLE)      # +9 % after: within
    assert ok, why
    ok, why = v7.canary_within(hot, IDLE, IDLE)      # +9 % before: within (the ruling of 20:05)
    assert ok, why
    ok, why = v7.canary_within({**IDLE, "air_ms_per_step": IDLE["air_ms_per_step"] * 1.11}, IDLE, IDLE)   # +11 % before: outside
    assert not ok and "before" in why and "air_ms_per_step" in why and "band 10 %" in why
    ok, why = v7.canary_within(IDLE, {**IDLE, "air_ms_per_step": IDLE["air_ms_per_step"] * 1.11}, IDLE)   # +11 % after: outside
    assert not ok and "after" in why and "band 10 %" in why


def test_window_check_finds_the_first_shared_window():
    n = 3000
    robin = np.full(n, 23.2 * 0.77)        # ms: 23.2 Poisson iterations at 0.77 ms
    iters = np.full(n, 23.2)
    shell = np.full(n, 4114 * 0.0258)      # ms: 4,114 PCG iterations at 25.8 us
    pcg = np.full(n, 4114.0)
    assert v7.window_check(robin, iters, shell, pcg) is None
    robin[2000:] *= 2.0                    # glide3's bimodal 0.77 against 1.5 ms per iteration from step 2000
    assert v7.window_check(robin, iters, shell, pcg) == 2000
    shell[1000:1500] *= 1.2                # half a window 20 % slower: that window's median moves 10 %, within 15 %
    assert v7.window_check(robin, iters, shell, pcg) == 2000
    shell[1000:2000] *= 1.2                # now the whole window (the first half 44 % slower, the second 20 %): flagged first
    assert v7.window_check(robin, iters, shell, pcg) == 1000
    pcg[:] = 0                             # no PCG iteration: that quantity is left out, the Robin one remains
    assert v7.window_check(robin, iters, shell, pcg) == 2000


# ------------------------------------------------------------------------------------------------ the run driver
class FakePopen:
    """aero_run's stand-in (aero_v7.launch): 'runs' for `polls` process polls, writes a line to its log, ends with `code`."""
    polls = 3
    code = 0
    started = []

    def __init__(self, cmd, log):
        FakePopen.started.append(cmd)
        self.pid = 4242
        self.returncode = None
        self.left = FakePopen.polls
        log.write("[info] fake aero_run\n")

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.left > 0:
            self.left -= 1
            raise subprocess.TimeoutExpired("aero_run", timeout)
        self.returncode = FakePopen.code
        return self.returncode


@pytest.fixture
def sandbox(tmp_path, monkeypatch):
    """aero_v7's directories in tmp_path, a scene there, no sleeping, the GPU idle at 0 % and 1000 MiB."""
    cfg = tmp_path / "config"
    cfg.mkdir()
    (cfg / "x.json").write_text("{}\n")
    v7dir = tmp_path / "v7"
    monkeypatch.setattr(v7, "CONFIG", cfg)
    monkeypatch.setattr(v7, "V7_DIR", v7dir)
    monkeypatch.setattr(v7, "WAITS_LOG", v7dir / "waits.log")
    monkeypatch.setattr(v7, "HOLD_FILE", v7dir / "HOLD")
    monkeypatch.setattr(v7, "RUNS", {"X": ("x.json", "a test run")})
    monkeypatch.setattr(v7, "PROC_POLL_S", 0.0)
    monkeypatch.setattr(v7, "GPU_POLL_S", 0.0)
    monkeypatch.setattr(v7.time, "sleep", lambda s: None)
    monkeypatch.setattr(v7, "gpu_state", lambda: (0.0, 1000.0, 23028.0))
    monkeypatch.setattr(v7, "launch", FakePopen)
    FakePopen.started = []
    FakePopen.polls, FakePopen.code = 3, 0
    return tmp_path


def args(**kw):
    a = dict(force=False, poll_s=600.0, wait_h=12.0, repeats=2, frames=40, names=[])
    a.update(kw)
    return SimpleNamespace(**a)


def test_run_idle(sandbox, monkeypatch):
    monkeypatch.setattr(v7, "other_processes", lambda exclude=(): [])
    assert v7.run_one("X", args()) == 0
    d = sandbox / "v7" / "X"
    info = json.loads((d / "run.json").read_text())
    assert info["exit_code"] == 0 and info["shared_with"] == [] and info["frames"] == 40
    assert info["command"].endswith("x.json --frames 40 --output s3/v7/X")
    assert info["proc_polls"] == 3 and info["gpu_samples"] >= 2 and info["mem_peak_mib"] == 1000.0
    assert info["mem_peak_over_before_mib"] == 0.0
    assert "GPU: idle" in (d / "run.txt").read_text()
    plog = (d / "procs.log").read_text().splitlines()
    assert "before: no other simulation process" in plog[0] and plog[1].endswith("started aero_run pid 4242")
    assert sum(line.endswith("  none") for line in plog) == 3 and plog[-1].endswith("aero_run ended, exit 0")
    gpu = (d / "gpu.csv").read_text().splitlines()
    assert gpu[0] == "time,elapsed_s,utilization_pct,memory_used_mib,memory_total_mib" and len(gpu) >= 3
    assert (d / "aero_run.log").read_text() == "[info] fake aero_run\n"
    # kept: a second call runs nothing
    assert v7.run_one("X", args()) == 0 and len(FakePopen.started) == 1


def test_run_shared_is_moved_aside_and_repeated(sandbox, monkeypatch):
    def procs(exclude=()):
        # free before each run; a foreign cs_run appears during the first run only
        return [("cs_run.exe", 777)] if exclude and len(FakePopen.started) == 1 else []
    monkeypatch.setattr(v7, "other_processes", procs)
    assert v7.run_one("X", args()) == 0
    assert len(FakePopen.started) == 2
    first = json.loads((sandbox / "v7" / "X_shared1" / "run.json").read_text())
    assert first["shared_with"] == ["cs_run.exe 777"]
    assert "GPU: SHARED with cs_run.exe 777" in (sandbox / "v7" / "X_shared1" / "run.txt").read_text()
    assert "cs_run.exe 777" in (sandbox / "v7" / "X_shared1" / "procs.log").read_text()
    second = json.loads((sandbox / "v7" / "X" / "run.json").read_text())
    assert second["shared_with"] == []
    log = (sandbox / "v7" / "waits.log").read_text()
    assert "shared: repeated (1 of 2)" in log and "moved to X_shared1" in log


def test_run_waits_for_another_process(sandbox, monkeypatch):
    calls = {"n": 0}

    def procs(exclude=()):
        calls["n"] += 1
        return [("air_run.exe", 5)] if calls["n"] <= 2 and not exclude else []
    monkeypatch.setattr(v7, "other_processes", procs)
    assert v7.run_one("X", args()) == 0
    info = json.loads((sandbox / "v7" / "X" / "run.json").read_text())
    assert info["waited_for"] == ["air_run.exe 5"] and info["shared_with"] == []
    assert "waiting for air_run.exe 5" in (sandbox / "v7" / "waits.log").read_text()


def test_run_gives_up_after_wait_h(sandbox, monkeypatch):
    monkeypatch.setattr(v7, "other_processes", lambda exclude=(): [("cs_run.exe", 9)])
    assert v7.run_one("X", args(wait_h=0.0)) == 3
    assert not (sandbox / "v7" / "X" / "run.json").exists()


# ----------------------------------------------------------------------------------------------------- statistics
def frame_steps(h0, dt=0.005, frames=2):
    """(t, h) of the runner's steps: h0 until one full step would leave less than another, then the rest halved or landed."""
    t, ts, hs = 0.0, [], []
    for f in range(frames):
        stop = (f + 1) * dt
        while stop - t > 1e-12 * stop:
            h = h0
            rest = stop - t
            if rest <= h * (1 + 1e-6):
                h = rest
            elif 2 * h >= rest:
                h = 0.5 * rest
            ts.append(t)
            hs.append(h)
            t += h
    return np.array(ts), np.array(hs)


def test_step_kinds_at_h0_and_the_frame_landings():
    t, h = frame_steps(4.9e-5)
    assert len(t) == 2 * 103                      # 101 steps of h0 and two halves of 5.1e-5 a frame: 20,600 a second
    at, land, lim = v7.step_kinds(t, h, 4.9e-5, 0.005)
    assert at.sum() == 202 and land.sum() == 4 and lim.sum() == 0
    t, h = frame_steps(1.95e-4)
    assert len(t) == 2 * 26                       # 24 steps of h0 and two halves of 1.6e-4: 5,200 a second
    at, land, lim = v7.step_kinds(t, h, 1.95e-4, 0.005)
    assert at.sum() == 48 and land.sum() == 4 and lim.sum() == 0


def test_step_kinds_a_cfl_limited_step():
    t = np.array([0.0, 4.9e-5, 4.9e-5 + 3.4e-6])
    h = np.array([4.9e-5, 3.4e-6, 4.9e-5])
    at, land, lim = v7.step_kinds(t, h, 4.9e-5, 0.005)
    assert list(at) == [True, False, True] and list(lim) == [False, True, False] and not land.any()


def test_hours():
    assert v7.hours(1000 * 500.0, 0.05) == pytest.approx(500.0 / 0.05 / 3600.0)
    assert np.isnan(v7.hours(1.0, 0.0))


def test_fit_line():
    x = np.array([2, 3, 4, 9, 9, 5], float)
    a, b, r2 = v7.fit_line(x, 3.0 + 31.5 * x)
    assert a == pytest.approx(3.0) and b == pytest.approx(31.5) and r2 == pytest.approx(1.0)
    assert v7.fit_line(np.full(4, 9.0), np.arange(4.0)) is None


def ledger(n=8, **cols):
    """A hand-made ledger of n steps of h0 4.9e-5 (every column analyse() and ledger_row() read)."""
    base = {
        "step": np.arange(n, dtype=float), "t": np.arange(n) * 4.9e-5, "h": np.full(n, 4.9e-5),
        "total_ms": np.full(n, 500.0), "shell_ms": np.full(n, 270.0), "robin_ms": np.full(n, 90.0),
        "air_ms": np.full(n, 100.0), "commit_ms": np.full(n, 38.0), "sweeps": np.array([1, 2, 8, 8, 8, 8, 1, 8][:n], float),
        "capped": np.array([0, 0, 1, 1, 1, 1, 0, 1][:n], float), "n_pockets": np.array([0, 0, 2, 3, 0, 1, 0, 4][:n], float),
        "n_walls": np.full(n, 4000.0), "poisson_iters_mean": np.full(n, 26.0), "commit_iters": np.full(n, 55.0),
        "probe": np.array([1, 0, 0, 0, 0, 0, 0, 0][:n], float), "redo": np.zeros(n), "flagged": np.zeros(n),
        "mom_err": np.full(n, 1e-9), "mom_err_bound": np.full(n, 1e-7), "leak_sum_m3": np.zeros(n), "leak_max_m3": np.zeros(n),
        "poisson_resid_max": np.full(n, 8e-7),
    }
    base["shell_solves"] = base["sweeps"] + 1
    base["shell_outer_iters"] = 6 * base["shell_solves"]
    base["shell_newton"] = 8 * base["shell_solves"]
    base["shell_pcg_iters"] = 850 * base["shell_solves"]
    base.update(cols)
    return base


def test_analyse_split_and_per_solve():
    L = ledger()
    L["air_ms"][0] = 236.0                         # the probed step
    r = v7.analyse(L)
    assert r["steps"] == 8 and r["T"] == pytest.approx(8 * 4.9e-5)
    assert r["other_ms"]["mean"] == pytest.approx(500.0 - 270 - 90 - 38 - np.mean(L["air_ms"]))
    assert r["air_commit_ms"]["mean"] == pytest.approx(np.mean(L["air_ms"]) + 38.0)
    solves = L["sweeps"] + 1
    assert r["shell_per_solve_ms"] == pytest.approx(270.0 * 8 / solves.sum())
    assert r["robin_per_solve_ms"] == pytest.approx(90.0 * 8 / solves.sum())   # K + 1 Robin solves a step with walls
    assert r["outer_per_solve"] == pytest.approx(6.0) and r["pcg_per_solve"] == pytest.approx(850.0)
    assert r["poisson_per_solve"] == pytest.approx(26.0)
    assert r["sweeps"]["mean"] == pytest.approx(np.mean(L["sweeps"])) and r["sweeps"]["share_1"] == pytest.approx(0.25)
    assert r["capped"] == 5 and r["capped_share"] == pytest.approx(5 / 8)
    assert r["pocket_steps"] == 4 and r["capped_share_pocket"] == pytest.approx(1.0)
    assert r["capped_share_no_pocket"] == pytest.approx(1 / 4)
    assert r["air_ms_probe"] == 236.0 and r["air_ms_no_probe"] == 100.0
    assert r["probe_amortized_ms"] == pytest.approx(136.0 / 8)
    assert r["h_per_s"] == pytest.approx(8 * 500.0 / r["T"] / 3.6e6)
    assert r["h_2s"] == pytest.approx(2 * r["h_per_s"])
    assert r["windows"][0]["steps"] == 8 and len(r["windows"]) == 1     # all inside the dryer's ramp (t < 0.1 s)
    assert r["walls_first"] == 4000


def test_analyse_robin_solves_need_walls():
    L = ledger(n=2, n_walls=np.array([0.0, 4000.0]))
    r = v7.analyse(L)
    assert r["robin_solves"] == 3                  # none on the step without walls, K + 1 = 3 on the other
    assert r["robin_per_solve_ms"] == pytest.approx(180.0 / 3)


def test_analyse_with_settings_and_the_air_ledger():
    L = ledger()
    cfg = {"coupling": {"h0": 4.9e-5, "k_max": 8, "probe_stride": 20}, "contact": {"K_min": 6},
           "linear_solver": {"rel_tol": 1e-8}, "simulation": {"dt": 0.005}, "air": {"scene": {"fine_level": 5}}}
    n = 8
    A = {c: np.zeros(n) for c in ("step", "reseeding_ms", "particle_advection_ms", "adaptive_ms", "p2g_ms", "nfm_ms",
                                  "walls_ms", "components_ms", "robin_ms", "probe_ms", "commit_ms", "probe", "n_leaf_cells",
                                  "n_particles", "snapshot_ms", "restore_ms", "trace_no_predecessor", "trace_shared_face")}
    A["adaptive_ms"][:] = 40.0
    A["nfm_ms"][:] = 20.0
    A["n_leaf_cells"][:] = 1.6e6
    A["snapshot_ms"][3] = 12.5
    info = {"wall_s": 10.0, "exit_code": 0, "shared_with": []}
    gpu = [("t0", 0.0, 0.0, 2672.0, 23028.0), ("t1", 10.0, 78.0, 4777.0, 23028.0)]
    S = {"pairs_pt": np.zeros(n), "pairs_ee": np.zeros(n), "pairs_ph": np.zeros(n)}
    S["pairs_ee"][5], S["pairs_pt"][5], S["pairs_ph"][6] = 7, 1, 2
    r = v7.analyse(L, A, cfg, info, gpu, S)
    assert r["contact_pairs_max"] == 8 and r["contact_steps"] == 2
    assert r["settings"]["fine_level"] == 5 and r["steps_at_h0"] == 8
    assert r["h_per_s_nominal"] == pytest.approx(500.0 / 4.9e-5 / 3.6e6)
    assert r["s2_air_alone_ms"] == 130.2 and r["overhead_vs_s2_ms"] == pytest.approx(500.0 - 130.2)
    assert r["air_timers"]["advect"] == pytest.approx(60.0) and r["leaf_cells_max"] == 1600000
    assert r["snapshots"] == {"count": 1, "mean_ms": 12.5, "max_ms": 12.5} and r["restores"]["count"] == 0
    assert r["mem_over_mib"] == pytest.approx(2105.0) and r["mem_peak_mib"] == 4777.0
    assert r["outside_steps_s"] == pytest.approx(10.0 - 4.0)


def test_shell_line_over_the_ramp():
    L = ledger()
    L["shell_ms"] = 3.0 + 31.5 * L["shell_solves"]
    r = v7.analyse(L)
    assert r["shell_fit"]["per_solve_ms"] == pytest.approx(31.5) and r["shell_fit"]["fixed_ms"] == pytest.approx(3.0)


# ------------------------------------------------------------------------------------------------- section 6's row
def test_ledger_row():
    L = ledger()
    L["mom_err"][1] = 5e-8                          # a converged step at half its bound
    L["mom_err"][2] = 9e-7                          # a capped step above its bound: not in the converged ratio
    L["leak_sum_m3"][5] = 2.8e-11
    L["poisson_resid_max"][4] = 3e-6                # a solve stopped above the MGPCG's tolerance
    L["r_p"] = np.zeros(8)
    L["r_p"][7] = np.nan                            # a non-finite ledger value
    S = {"finite": np.array([1, 1, 1, 1, 0, 1, 1, 1, 1], float)}    # step -1, then a non-finite sheet after step 3
    A = {"step": np.arange(8.0), "trace_no_predecessor": np.zeros(8), "trace_shared_face": np.array([0, 0, 1, 0, 0, 0, 0, 0.])}
    r = v7.ledger_row(L, A, S, {"exit_code": 0})
    assert r["steps"] == 8 and r["capped"] == 5 and r["converged"] == 3
    assert r["ratio_conv_max"] == pytest.approx(0.5) and r["mom_err_max"] == pytest.approx(9e-7)
    assert r["leak_sum_max"] == pytest.approx(2.8e-11)
    assert r["poisson_resid_max"] == pytest.approx(3e-6) and r["poisson_resid_over_tol"] == 1
    assert r["nonfinite_steps"] == 2 and r["trace_shared_face"] == 1 and r["exit"] == 0


def test_ledger_row_cut_at_the_scene_duration():
    L = ledger()
    r = v7.ledger_row(L, T_cut=4 * 4.9e-5)
    assert r["steps"] == 4 and r["T"] == pytest.approx(4 * 4.9e-5)


def test_ledger_row_without_converged_steps():
    L = ledger(capped=np.ones(8))
    assert v7.ledger_row(L)["ratio_conv_max"] is None


def write_csv(path, cols):
    names = list(cols)
    rows = zip(*[cols[c] for c in names])
    path.write_text("# a comment line, as the air's ledger has\n" + ",".join(names) + "\n"
                    + "".join(",".join(repr(float(x)) for x in r) + "\n" for r in rows))


def test_read_csv_skips_comments(tmp_path):
    write_csv(tmp_path / "a.csv", {"step": [1, 2], "x": [0.5, 1e-9]})
    got = v7.read_csv(tmp_path / "a.csv")
    assert list(got) == ["step", "x"] and got["x"][1] == 1e-9


def test_kept_runs_order_and_cut(tmp_path, monkeypatch):
    out, cfg = tmp_path / "s3", tmp_path / "config"
    cfg.mkdir()
    for d in ("v4/sigma_100_k1", "v4/sigma_10_k1", "v4/split_sigma_30_h25_k8", "v5/card_1", "v6/a_landing",
              "v6/a_landing_0p6s_stopped_at_0p28s", "v7/L5", "v7/L4_teaser"):
        (out / d).mkdir(parents=True)
        (out / d / "ledger.csv").write_text("step\n")
    (cfg / "v4_sigma_10_k1.json").write_text(json.dumps({"simulation": {"frames": 10, "dt": 0.005}}))
    monkeypatch.setattr(v7, "OUT", out)
    monkeypatch.setattr(v7, "V7_DIR", out / "v7")
    monkeypatch.setattr(v7, "CONFIG", cfg)
    got = [(s, n, T) for s, n, d, T in v7.kept_runs()]
    assert got == [("§2 V4", "sigma_10_k1", pytest.approx(0.05)), ("§2 V4", "sigma_100_k1", None),
                   ("§2 V4", "split_sigma_30_h25_k8", None), ("§3 V5", "card_1", None), ("§4 V6", "a_landing", None),
                   ("§5 V7", "L4_teaser", None), ("§5 V7", "L5", None)]


def test_s4_crosscheck(tmp_path):
    n = 60
    h = np.full(n, 1.95e-4)
    t = np.arange(n) * 1.95e-4
    write_csv(tmp_path / "ledger.csv", {"step": np.arange(n), "t": t, "h": h, "total_ms": np.full(n, 480.0),
                                        "n_walls": np.full(n, 855.0), "sweeps": np.full(n, 4.0), "capped": np.zeros(n)})
    r = v7.s4_crosscheck(tmp_path, window=0.005)
    assert r["steps"] == n and r["walls_first"] == 855 and r["total_mean"] == pytest.approx(480.0)
    assert r["h_per_s"] == pytest.approx(n * 480.0 / (n * 1.95e-4) / 3.6e6)
    assert r["first"]["steps"] == 26                # t < 0.005 s


def test_contact_split():
    L = ledger()
    L["shell_ms"][5:] = 700.0
    S = {"pairs_pt": np.zeros(8), "pairs_ee": np.zeros(8), "pairs_ph": np.zeros(8)}
    S["pairs_ee"][5:] = 3
    c = v7.contact_split(L, S)
    solves = L["shell_solves"]
    assert c["with pairs"]["steps"] == 3 and c["without"]["steps"] == 5
    assert c["with pairs"]["ms_per_solve"] == pytest.approx(2100.0 / solves[5:].sum())
    assert c["with pairs"]["t0"] == pytest.approx(5 * 4.9e-5) and c["without"]["pcg_per_solve"] == pytest.approx(850.0)


def test_run_extras():
    L = ledger(r_p=np.full(8, 4e-5), r_d=np.full(8, 2e-5), dv=np.full(8, 1e-3))   # tol = 1e-6 + 1e-2 dv = 1.1e-5
    SH = {"step": np.arange(-1, 8.0), "z_c": np.linspace(1.0, 0.92, 9), "vx_c": np.full(9, 0.5), "vz_c": np.full(9, -0.6),
          "speed_max": np.array([0.0, 1, 2, 3.1, 1, 1, 1, 1, 1])}
    cfg = {"coupling": {"h0": 4.9e-5, "k_max": 8, "probe_stride": 20, "c_s": 2.0, "eps_a": 1e-6, "eps_r": 1e-2},
           "contact": {"K_min": 6}, "linear_solver": {"rel_tol": 1e-8}, "simulation": {"dt": 0.005},
           "air": {"scene": {"fine_level": 5}}}
    x = v7.run_extras(L, SH, cfg, {"proc_polls": 406, "gpu_before": "0 %"})
    # the capped steps are 2 to 5 and 7; of them only step 4 has no pocket
    assert x["capped_no_pocket"] == 1
    assert x["rp_tol_median"] == pytest.approx(4e-5 / 1.1e-5) and x["rd_tol_median"] == pytest.approx(2e-5 / 1.1e-5)
    assert x["fall_cm"] == pytest.approx(8.0) and x["vx_end"] == 0.5 and x["vz_end"] == -0.6 and x["vertex_speed_max"] == 3.1
    assert x["snapshot_bound_speed"] == pytest.approx(0.5 / 256 / (2 * 4.9e-5))      # 19.9 m/s at L_b 5
    assert x["proc_polls"] == 406


def prose_inputs():
    cfg = {"coupling": {"h0": 4.9e-5, "k_max": 8, "probe_stride": 20}, "contact": {"K_min": 6},
           "linear_solver": {"rel_tol": 1e-8}, "simulation": {"dt": 0.005}, "air": {"scene": {"fine_level": 5}}}
    R = {}
    for n, ms, lb in (("L4_teaser", 540.0, 4), ("L4", 420.0, 4), ("L5", 530.0, 5), ("L6", 840.0, 6)):
        c = json.loads(json.dumps(cfg))
        c["air"]["scene"]["fine_level"] = lb
        if n == "L4_teaser":
            c["coupling"]["h0"] = 1.95e-4
        L = ledger(total_ms=np.full(8, ms))
        L["air_ms"][0] = 236.0
        R[n] = v7.analyse(L, cfg=c)
    return R


def test_prose_numbers():
    R = prose_inputs()
    P = v7.prose_numbers(R, {n: {} for n in R})
    q = P["ratios"]
    assert q["level_L5_L4"]["step"] == pytest.approx(530.0 / 420.0)
    assert q["level_L5_L4"]["per_s"] == pytest.approx(R["L5"]["h_per_s"] / R["L4"]["h_per_s"])
    assert q["settings_L4_L4teaser"]["per_s"] == pytest.approx(R["L4"]["h_per_s"] / R["L4_teaser"]["h_per_s"])
    assert q["L5_L4teaser_per_s"] == pytest.approx(q["level_L5_L4"]["per_s"] * q["settings_L4_L4teaser"]["per_s"])
    r = R["L5"]
    k1 = r["air_commit_ms"]["mean"] + 2 * (r["shell_per_solve_ms"] + r["robin_per_solve_ms"]) + r["other_ms"]["mean"]
    assert P["runs"]["L5"]["one_sweep_ms"] == pytest.approx(k1)
    assert P["runs"]["L5"]["step_over_one_sweep"] == pytest.approx(530.0 / k1)
    assert P["runs"]["L5"]["probe_extra_ms"] == pytest.approx(136.0)
    assert P["model"]["L5"]["ms"] == 815.0 and P["model"]["L6"]["ms"] == 1160.0
    assert P["model"]["L5"]["h_per_s"] == pytest.approx(815.0 / 4.9e-5 / 3.6e6)
    s4 = {"teaser_r3": {"first": {"total_mean": 352.0}}, "teaser_cost": {"total_mean": 535.8}}
    P = v7.prose_numbers(R, {}, s4, {"L5": {"total_mean_probe": 354.3, "total_mean_main": 349.7}})
    assert P["ratios"]["L4teaser_over_r3_first"] == pytest.approx(540.0 / 352.0)
    assert P["ratios"]["L5_vs_teaser_cost"] == pytest.approx(530.0 / 535.8 - 1)
    assert P["probe_step_excess_ms"]["L5"] == pytest.approx(4.6)
    text = v7.prose_section(P)
    assert text.startswith("\n### The numbers section 5's prose quotes beyond the tables\n")
    assert "- the level at the same settings: L5 / L4 1.262 a step" in text


def test_report_notes_missing_runs(tmp_path, monkeypatch, capsys):
    """Without the runs or S4's worktree the report still prints its tables and says on stderr what it left out."""
    monkeypatch.setattr(v7, "V7_DIR", tmp_path / "v7")
    monkeypatch.setattr(v7, "V6B_DIR", tmp_path / "v6b")
    a = SimpleNamespace(json=None, s4_root=str(tmp_path / "nothing"))
    assert v7.cmd_report(a) == 0
    cap = capsys.readouterr()
    assert "(no run L5)" in cap.err and "(no S4 run teaser_r3 in" in cap.err and "--s4-root" in cap.err
    assert "### 5.2 The runs" in cap.out and "### 5.9" not in cap.out


def test_analyse_probe():
    n = 6
    L = ledger(n=n)
    A = {"step": np.arange(n, dtype=float), "snapshot_ms": np.array([0.0, 0.0, 3.0, 4.0, 5.0, 6.0]),
         "n_particles": np.array([1e4, 1e5, 2e5, 3e5, 4e5, 5e5]), "restore_ms": np.zeros(n)}
    main = ledger(n=8, total_ms=np.full(8, 480.0))
    p = v7.analyse_probe(L, A, main, particles_at=8e5)
    assert p["snapshots"] == 4 and p["restores"] == 0 and p["max_ms"] == 6.0 and p["particles_max"] == 500000
    assert p["fit"]["ms_per_M"] == pytest.approx(10.0) and p["fit"]["ms"] == pytest.approx(1.0)
    assert p["ms_at"] == pytest.approx(9.0)
    assert p["total_mean_probe"] == 500.0 and p["total_mean_main"] == 480.0
    # a line that fits nothing (the fixed cost dominates) is not extrapolated
    A["snapshot_ms"] = np.array([0.0, 0.0, 1.3, 1.2, 1.4, 1.25])
    p = v7.analyse_probe(L, A, main, particles_at=8e5)
    assert p["fit"]["r2"] < v7.PROBE_FIT_R2 and "ms_at" not in p and p["mean_ms"] == pytest.approx(1.2875)


def test_probe_scene(tmp_path, monkeypatch):
    cfg = tmp_path / "config"
    cfg.mkdir()
    (cfg / "x.json").write_text(json.dumps({"_comment": "c", "simulation": {"output_dir": "s3/v7/X"},
                                            "coupling": {"snapshot": "when_needed", "h0": 4.9e-5}}))
    monkeypatch.setattr(v7, "CONFIG", cfg)
    monkeypatch.setattr(v7, "V7_DIR", tmp_path / "v7")
    monkeypatch.setattr(v7, "RUNS", {"X": ("x.json", "a test run")})
    path = v7.probe_scene("X")
    s = json.loads(path.read_text())
    assert path == tmp_path / "v7" / "snapshot_probe" / "scenes" / "X.json"
    assert s["coupling"] == {"snapshot": "always", "h0": 4.9e-5}
    assert s["simulation"]["output_dir"] == "s3/v7/snapshot_probe/X" and "snapshot always" in s["_comment"]


# ------------------------------------------------------------------------------- the window of possible host contention
LOG = "\n".join([
    "#     Total 2.9092M cells, MGPCG speed 78.626 M c[2026-10-07 08:55:14.668] [info] frame    1  t 0.005000  steps  4  sweeps "
    "mean 3.35 max 7  capped 0  flagged 0  redo 0  walls 18036    51656.4 ms",
    "[2026-10-07 08:56:08.453] [info] frame    2  t 0.010000  steps  4  sweeps mean 3.83 max 8  capped 5  flagged 0  redo 0  "
    "walls 18128    53784.4 ms",
    "[2026-10-07 08:56:09.000] [info] something else",
])


def test_frame_clock(tmp_path):
    (tmp_path / "aero_run.log").write_text(LOG + "\n")
    c = v7.frame_clock(tmp_path / "aero_run.log")
    assert sorted(c) == [1, 2] and c[2].isoformat() == "2026-10-07T08:56:08.453000"


def test_per_frame():
    L = ledger(t=np.arange(8) * 0.00125)          # 4 steps a 5 ms frame
    L["shell_ms"][4:] = 300.0
    F = v7.per_frame(L, 0.005)
    assert sorted(F) == [1, 2] and F[1]["steps"] == 4
    solves = L["shell_solves"]
    assert F[2]["shell_per_solve"] == pytest.approx(1200.0 / solves[4:].sum())
    assert F[1]["shell_per_pcg"] == pytest.approx(1 / 850 * 270.0 * 4 / solves[:4].sum())
    assert F[1]["robin_per_iter"] == pytest.approx(360.0 / (26.0 * solves[:4].sum()))


def test_overlap(tmp_path, monkeypatch):
    monkeypatch.setattr(v7, "V7_DIR", tmp_path)
    for run, shell in (("A", 270.0), ("R", 250.0)):
        d = tmp_path / run
        d.mkdir()
        L = ledger(t=np.arange(8) * 0.00125, shell_ms=np.full(8, shell))
        write_csv(d / "ledger.csv", L)
        (d / "resolved_config.json").write_text(json.dumps({"simulation": {"dt": 0.005}}))
        (d / "aero_run.log").write_text(LOG + "\n")
        (d / "run.json").write_text(json.dumps({"start": "2026-10-07T08:54:22"}))
    from datetime import datetime
    o = v7.overlap("A", "R", datetime(2026, 10, 7, 8, 55, 30), datetime(2026, 10, 7, 9, 12))
    assert o["frames"]["in the window"]["frames"] == [2, 2] and o["frames"]["outside it"]["frames"] == [1, 1]
    assert o["frames"]["in the window"]["shell_per_solve"] == pytest.approx(270.0 / 250.0)
    assert "| in the window | 2 to 2 (1) |" in v7.overlap_table(o)


# ------------------------------------------------------------------------------------------- the committed twin scenes
TWINS = {
    "v6b_folded_jet_L6.json": ("L6", 6, None),
    "v6b_folded_jet_L4.json": ("L4", 4, None),
    "v6b_folded_jet_L4_teaser.json": ("L4_teaser", 4, (2, 1e-4, 1.95e-4)),
}


@pytest.mark.parametrize("name", sorted(TWINS))
def test_twin_scenes_differ_from_v6b_only_where_stated(name):
    """The V7 twins are hand-derived from v6b_folded_jet.json (the generator has no set for them): every key equal but the
    comment, the output directories, the air's fine_level and, for the teaser's, contact.K_min, linear_solver.rel_tol and
    coupling.h0; the comment says so."""
    base = json.loads((v7.CONFIG / "v6b_folded_jet.json").read_text(encoding="utf-8"))
    twin = json.loads((v7.CONFIG / name).read_text(encoding="utf-8"))
    run, level, teaser = TWINS[name]
    assert v7.RUNS[run][0] == name
    assert "hand-derived from v6b_folded_jet.json" in twin["_comment"] and f"--output s3/v7/{run}" in twin["_comment"]
    assert twin["simulation"]["output_dir"] == f"s3/v7/{run}"
    assert twin["air"]["driver"]["output_base_dir"] == f"output/s3/v7/{run}"
    assert twin["air"]["scene"]["fine_level"] == level
    if teaser:
        assert (twin["contact"]["K_min"], twin["linear_solver"]["rel_tol"], twin["coupling"]["h0"]) == teaser
    for s in (base, twin):
        del s["_comment"], s["simulation"]["output_dir"], s["air"]["driver"]["output_base_dir"], s["air"]["scene"]["fine_level"]
        if teaser:
            del s["contact"]["K_min"], s["linear_solver"]["rel_tol"], s["coupling"]["h0"]
    assert twin == base


# ------------------------------------------------------------------------------------------------------- the tables
def test_report_tables_and_ledger_tables():
    cfg = {"coupling": {"h0": 4.9e-5, "k_max": 8, "probe_stride": 20}, "contact": {"K_min": 6},
           "linear_solver": {"rel_tol": 1e-8}, "simulation": {"dt": 0.005}, "air": {"scene": {"fine_level": 5}}}
    r = v7.analyse(ledger(), cfg=cfg, info={"wall_s": 5.0, "exit_code": 0, "shared_with": ["cs_run.exe 1"]})
    text = v7.report_tables({"L5": r})
    for head in ("### 5.2 The runs", "### 5.3", "### 5.4", "### 5.5", "### 5.6", "### 5.7"):
        assert head in text
    assert "L5: L_b 5, K_min 6, rel_tol 1e-8, h0 4.9e-5 s" in text and "shared with cs_run.exe 1" in text
    rows = [("§5 V7", "L5", v7.ledger_row(ledger(), info={"exit_code": 4}))]
    lt = v7.ledger_tables(rows)
    assert lt.splitlines()[0].startswith("| section | run | steps |") and "4 (stopped: the blow-up rule)" in lt


def test_sci():
    assert [v7.sci(x) for x in (1e-4, 1.95e-4, 4.9e-5, 1e-8, 2.55e-5)] == ["1e-4", "1.95e-4", "4.9e-5", "1e-8", "2.55e-5"]
    assert v7.sci(None) == "–"


def test_natural_key():
    names = ["sigma_100_k1", "sigma_10_k1", "sigma_1000_k1", "sigma_30_k1"]
    assert sorted(names, key=v7.natural_key) == ["sigma_10_k1", "sigma_30_k1", "sigma_100_k1", "sigma_1000_k1"]


def test_rel():
    assert v7.rel(v7.ROOT / "app" / "config" / "aero" / "x.json") == "app/config/aero/x.json"
    assert v7.rel(Path("C:/elsewhere/x.json")).endswith("elsewhere/x.json")


def test_window_check_joins_a_stub_last_window():
    n = 2080                               # B2's 40 frames: an 80-step last window
    robin, iters = np.full(n, 23.2 * 0.77), np.full(n, 23.2)
    shell, pcg = np.full(n, 4114 * 0.0258), np.full(n, 4114.0)
    robin[2000:] *= 1.5                    # the stub alone would be 50 % off
    assert v7.window_check(robin, iters, shell, pcg) is None
    n = 2600                               # a last window of 600 steps stays a window of its own
    robin, iters = np.full(n, 23.2 * 0.77), np.full(n, 23.2)
    shell, pcg = np.full(n, 4114 * 0.0258), np.full(n, 4114.0)
    robin[2000:] *= 1.5
    assert v7.window_check(robin, iters, shell, pcg) == 2000


def test_canary_median_of_three_per_measure():
    """the rulings of 2026-10-25 20:05: the canary before a run and after it are each the median of three canaries, per measure"""
    a, b, c = dict(IDLE), {**IDLE, "launch_us": 30.0}, {**IDLE, "air_ms_per_step": 60.0, "launch_us": 21.0}
    m = v7.canary_median([a, b, c])
    assert m == {"launch_us": 21.0, "pcg_us_per_iter": 25.0, "air_ms_per_step": 40.0}
    assert v7.canary_median([a, None, c]) is None and v7.canary_median([]) is None


def whole_run(n=6000, newton=28.0, pcg=6000.0):
    """a whole run's ledger columns at a steady state: the Robin solves 23.2 iterations at 0.77 ms, the shell 1.0 ms a Newton step and
    25 us a PCG iteration"""
    robin, iters = np.full(n, 23.2 * 0.77), np.full(n, 23.2)
    nw, pc = np.full(n, newton), np.full(n, pcg)
    nw = nw * (1 + 0.1 * np.sin(np.arange(n) / 50.0))      # the work varies step to step (a fit needs it)
    pc = pc * (1 + 0.2 * np.cos(np.arange(n) / 70.0))
    return robin, iters, nw, pc


def test_whole_run_check_from_the_start_up_with_the_work_mix():
    """the ruling of 2026-10-25 20:05 on Task 19's I-2: runs of 2,000 steps or more are checked from step 1,000 (steps 0-999 are left to
    the canary and the process list), the shell's quantity against a run-wide fit on the Newton steps and the PCG iterations with
    non-negative coefficients, the 15 % tolerance kept; a shorter run keeps the median check"""
    robin, iters, nw, pc = whole_run()
    robin[:1000] *= 0.83                                   # the air's start-up: 0.83x a Poisson iteration
    pc[5000:] *= 0.5                                       # the landing: half the PCG iterations a Newton step
    shell = 1.0 * nw + 0.025 * pc
    assert v7.window_check(robin, iters, shell, pc) == 0   # the median check flags the start-up (and would the landing)
    w = v7.whole_run_check(robin, iters, shell, pc, nw)
    assert w["first_out"] is None and w["rule"] == "whole run" and w["from_step"] == 1000
    assert w["coef"] == pytest.approx([1.0, 0.025], rel=1e-6) and "canary and the process list" in w["note"]
    robin[3000:4000] *= 1.3                                # a sharer over one window after the start-up
    assert v7.whole_run_check(robin, iters, shell, pc, nw)["first_out"] == 3000
    s2 = shell.copy()
    s2[4000:5000] *= 1.25                                  # the shell 25 % slower over one window, the work the same
    robin[3000:4000] /= 1.3
    assert v7.whole_run_check(robin, iters, s2, pc, nw)["first_out"] == 4000
    short = v7.whole_run_check(robin[:1560], iters[:1560], shell[:1560], pc[:1560], nw[:1560])   # a 40-frame window
    assert short["rule"] == "median" and short["first_out"] == v7.window_check(robin[:1560], iters[:1560], shell[:1560], pc[:1560])


def test_whole_run_check_marks_an_ill_conditioned_fit():
    """a negative coefficient, collinear columns or no Newton column: the median rule over the steps after 1,000, the verdict marked"""
    robin, iters, nw, pc = whole_run()
    shell = 2.0 * nw - 0.004 * pc                          # the shell falls with the PCG iterations: a negative coefficient
    w = v7.whole_run_check(robin, iters, shell, pc, nw)
    assert w["rule"] == "median after start-up (the fit ill-conditioned)" and w["coef"][1] < 0 and w["first_out"] is None
    flat = v7.whole_run_check(robin, iters, np.full(6000, 50.0), np.full(6000, 5000.0), np.full(6000, 25.0))   # collinear: rank 1
    assert flat["rule"] == "median after start-up (the fit ill-conditioned)"
    none = v7.whole_run_check(robin, iters, 1.0 * nw + 0.025 * pc, pc, None)
    assert none["rule"] == "median after start-up (the fit ill-conditioned)" and "no Newton" in none["why_fallback"]
    robin[2000:3000] *= 2.0                                # the fallback still judges: a sharer over the window from step 2000
    assert v7.whole_run_check(robin, iters, shell, pc, nw)["first_out"] == 2000


def test_whole_run_check_needs_two_windows_after_the_start_up():
    """the re-review's R-1, ruled 2026-10-25: from step 1,000 a run of under 3,000 steps would leave one window against its own median;
    such a run keeps the median check, a run of 3,000 steps or more takes the whole-run check"""
    assert v7.WHOLE_RUN_STEPS == 3000
    robin, iters, nw, pc = whole_run(n=3000)
    shell = 1.0 * nw + 0.025 * pc
    for n in (2000, 2499, 2999):
        r, i, s_, p_, w_ = robin[:n].copy(), iters[:n], shell[:n], pc[:n], nw[:n]
        r[1500:] *= 1.5                                      # a 50 % sharer from step 1,500 to the end
        w = v7.whole_run_check(r, i, s_, p_, w_)
        assert w["rule"] == "median" and w["first_out"] == v7.window_check(r, i, s_, p_) and w["first_out"] is not None
    w = v7.whole_run_check(robin, iters, shell, pc, nw)
    assert w["rule"] == "whole run" and w["first_out"] is None


def test_idle_values_agree_within_five_percent_on_every_measure():
    """the re-review's R-5, ruled 2026-10-25: the five-repeat agreement of the idle values is a spread under 5 % on every measure, apart
    from the gate's bands (10 % on the launch and the air step)"""
    assert v7.IDLE_AGREE_TOL == 0.05
