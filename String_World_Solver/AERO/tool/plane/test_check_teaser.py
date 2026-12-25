"""Tests of the coupled teaser's check (tool/plane/check_teaser.py) without a run: the ledgers' reader (a row cut short by
a running writer is dropped), the frame-end steps, the motion's phases, the attitude from the best rigid motion, the
ledger's statistics on a synthetic ledger (the mom_err ratio on converged steps, the capped steps against the stop test,
the leak, a J spike, the shell's Newton loop from the ledger's sums, the stop criteria's runs), the paired cost of two
runs, the log's sweep lines, and the frames' verdicts on synthetic trajectories (a ballistic release is not carried by
the jet though its speed rises above the thrust speed; a release pushed along x is; a rocking landing is landed, not at
rest; the frame table's force other than gravity), the refusals (the console log absent while the penetration sweep
is on; a --baseline directory without its check_throw.json), the exit status (a log that reports a penetration fails a run
whose ledger passes) and --watch's --log. No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_check_teaser.py
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_teaser as cte  # noqa: E402

H0, DT = 4.9e-5, 0.005
COLUMNS = ["step", "t", "h", "h_prev", "redo", "flagged", "wall_move_cells", "n_walls", "n_interface", "n_components",
           "n_pockets", "sweeps", "capped", "r_p", "r_d", "dv", "J_norm", "mom_err", "mom_err_rel", "mom_err_bound",
           "mom_tan", "leak_sum_m3", "leak_max_m3", "beta_rule", "m_a_trace", "probe", "poisson_iters_min",
           "poisson_iters_mean", "poisson_iters_max", "poisson_resid_max", "commit_iters", "shell_solves",
           "shell_outer_iters", "shell_newton", "shell_pcg_iters", "shell_ms", "air_ms", "robin_ms", "commit_ms",
           "total_ms", "air_phase", "increment_velocity_tol", "rel_tol", "K_min"]
CFG = {"coupling": {"h0": H0, "k_max": 8, "eps_r": 1e-2, "eps_a": 1e-6, "ledger_csv": "ledger.csv"},
       "air": {"driver": {"cfl": 0.5}, "scene": {"fine_level": 5, "dump_stride": 4}},
       "logging": {"stats_csv": "stats.csv", "debug_check_penetration": True},
       "simulation": {"dt": DT, "frames": 2, "save_every": 1}}


def frame_times(frames):
    """The coupled steps' (t, h) over `frames` frames of DT at H0: 101 steps of H0, then the rest in two halves."""
    t, h = [], []
    for f in range(frames):
        t0 = f * DT
        for k in range(101):
            t.append(t0 + k * H0)
            h.append(H0)
        rest = (f + 1) * DT - (t0 + 101 * H0)
        t += [t0 + 101 * H0, t0 + 101 * H0 + rest / 2]
        h += [rest / 2, rest / 2]
    return np.array(t), np.array(h)


def synthetic_ledger(frames=2, seed=0):
    rng = np.random.default_rng(seed)
    t, h = frame_times(frames)
    n = len(t)
    L = {c: np.zeros(n) for c in COLUMNS}
    L["step"], L["t"], L["h"] = np.arange(n, dtype=float), t, h
    L["n_walls"] = 4000 + rng.integers(-3, 4, n)
    L["sweeps"] = np.full(n, 3.0)
    L["dv"] = np.full(n, 1e-3)                                   # the stop threshold 1e-6 + 1e-2 x 1e-3 = 1.1e-5
    L["r_p"] = L["r_d"] = np.full(n, 5e-6)
    L["J_norm"] = 0.02 * h * (1 + 0.01 * rng.standard_normal(n))     # a force of 0.02 N
    L["mom_err_bound"] = np.full(n, 1e-7)
    L["mom_err"] = np.full(n, 1e-10)
    L["n_components"] = np.ones(n)
    for c, v in (("shell_ms", 100.0), ("air_ms", 60.0), ("robin_ms", 50.0), ("commit_ms", 30.0)):
        L[c] = np.full(n, v)
    L["total_ms"] = L["shell_ms"] + L["air_ms"] + L["robin_ms"] + L["commit_ms"] + 2.0
    L["shell_solves"] = L["sweeps"] + 1
    # a capped step (8 sweeps, residuals 3 x the threshold, mom_err above its bound: not judged), a leak with a pocket,
    # a J spike
    L["capped"][50], L["sweeps"][50], L["r_p"][50], L["mom_err"][50], L["mom_err_rel"][50] = 1, 8, 3.3e-5, 5e-7, 0.01
    L["leak_sum_m3"][60], L["leak_max_m3"][60], L["n_pockets"][60], L["n_components"][60] = 1e-11, 1e-11, 1, 2
    L["J_norm"][70] *= 5.0
    return L


def write_csv(path, L, comments=()):
    with open(path, "w", newline="\n") as f:
        for c in comments:
            f.write(f"# {c}\n")
        f.write(",".join(L) + "\n")
        for i in range(len(L["t"])):
            f.write(",".join(repr(float(L[c][i])) for c in L) + "\n")


def test_read_table_skips_comments_and_a_cut_row(tmp_path):
    L = synthetic_ledger(1)
    p = tmp_path / "ledger.csv"
    write_csv(p, L, comments=("air ledger", "fine_level 5"))
    with open(p, "a") as f:
        f.write("103,0.005,4.9e-05,4.9")                          # a row the writer has not finished
    T = cte.read_table(str(p))
    assert cte.table_len(T) == 103 and list(T) == COLUMNS
    np.testing.assert_array_equal(T["t"], L["t"])


def test_frame_end_steps_are_the_two_halves():
    t, h = frame_times(3)
    fe = cte.frame_end_steps(t, h, DT)
    assert fe.sum() == 6
    assert np.all(fe[[101, 102, 204, 205, 307, 308]])
    assert np.isclose(t[-1] + h[-1], 3 * DT)


def test_phase_of_takes_the_upper_end():
    phases = [("reach", 0.0, 0.5), ("hold", 0.5, 0.7), ("after", 0.7, 2.0)]
    np.testing.assert_array_equal(cte.phase_of(np.array([0.0, 0.25, 0.5, 0.5 + 1e-9, 0.7, 1.9]), phases),
                                  [0, 0, 0, 1, 1, 2])


def rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    i, j = {"x": (1, 2), "y": (2, 0), "z": (0, 1)}[axis]
    R = np.eye(3)
    R[i, i], R[i, j], R[j, i], R[j, j] = c, -s, s, c
    return R


@pytest.mark.parametrize("yaw, pitch, roll", [(0, 10, 0), (20, -5, 0), (0, 0, 15), (30, 12, -8)])
def test_attitude_from_the_rigid_fit(yaw, pitch, roll):
    """The plane's frame (nose +x, side +y, up +z) turned by roll about x, then pitch nose-up, then yaw about z."""
    rng = np.random.default_rng(1)
    X0 = rng.normal(size=(50, 3)) * [0.15, 0.05, 0.02]
    R = rot("z", yaw) @ rot("y", -pitch) @ rot("x", roll)   # nose-up pitch: a rotation about -y
    X = (X0 - X0.mean(0)) @ R.T + [1.0, 2.0, 0.5]
    Rf, _, _ = cte.kabsch(X0, X)
    p, y, r = cte.attitude(Rf)
    assert (round(p, 9), round(y, 9), round(r, 9)) == pytest.approx((pitch, yaw, roll), abs=1e-6)


def test_ledger_stats_on_a_synthetic_ledger():
    L = synthetic_ledger(2)
    phases = [("a", 0.0, 0.005), ("b", 0.005, 0.01)]
    out, per = cte.ledger_stats(L, {}, {}, CFG, phases, DT)
    assert out["steps"] == 206 and out["h"]["frame_end_split"] == 4 and out["h"]["shorter_than_h0_elsewhere"] == 0
    assert out["capped"] == 1 and out["sweeps"]["histogram"][8] == 1 and out["sweeps"]["histogram"][3] == 205
    # the capped step's mom_err (5e-7 > its bound) is not judged; the converged steps' ratio is 1e-3
    assert out["mom_err"]["converged_steps"] == 205 and out["mom_err"]["ratio_max"] == pytest.approx(1e-3)
    assert out["passed_mom_err"] and out["mom_err"]["capped_ratio_max"] == pytest.approx(5.0)
    cd = out["capped_detail"]
    assert cd["residual_over_threshold_max"] == pytest.approx(3.0) and cd["mom_err_rel_max"] == pytest.approx(0.01)
    assert cd["converged_residual_over_threshold_max"] == pytest.approx(5e-6 / 1.1e-5)
    assert out["leak"]["steps_nonzero"] == 1 and out["leak"]["pockets_max"] == 1 and out["leak"]["components_max"] == 2
    assert out["J"]["spikes"] == 1 and out["J"]["spike_top"][0]["step"] == 70
    assert out["J"]["spike_top"][0]["ratio"] == pytest.approx(5.0, rel=0.05)
    assert out["air_phase"] == [0] and not out["nonfinite"]
    assert out["cost"]["total_ms_mean"] == pytest.approx(242.0) and out["cost"]["other_ms_mean"] == pytest.approx(2.0)
    assert out["cost"]["hours_per_sim_s"] == pytest.approx(206 * 0.242 / 3600 / 0.01)
    assert [r["steps"] for r in out["phases"]] == [103, 103]


def test_paired_cost(tmp_path):
    a, b = tmp_path / "with", tmp_path / "without"
    for d, extra in ((a, 1.5), (b, 0.0)):
        os.makedirs(d)
        L = synthetic_ledger(1)
        L["shell_ms"] = L["shell_ms"] + extra
        L["total_ms"] = L["total_ms"] + extra
        write_csv(d / "ledger.csv", L)
        with open(d / "resolved_config.json", "w") as f:
            json.dump(CFG, f)
    out = cte.paired_cost(str(a), str(b), log=lambda *x: None)
    assert out["steps"] == 103 and out["steps_same_solves"] == 103 and out["same_times"]
    assert out["d_shell_ms_median"] == pytest.approx(1.5) and out["share_of_step"] == pytest.approx(1.5 / 243.5)


def test_log_violations_are_coupled_steps(tmp_path):
    p = tmp_path / "aero_run.log"
    p.write_text("x [error] frame 1234: 3 pairs violate the minimum separation\nNFM advection: 3ms\n"
                 "[2026] [error] frame 7: 1 pairs violate the minimum separation\n")
    assert cte.log_violations(str(p)) == {1234: 3, 7: 1}
    c = cte.log_counts(str(p))
    assert c["error"] == 2 and c["fatal"] == 0


def test_log_violations_read_the_line_with_its_step(tmp_path):
    """S7 Task 13 (R8): the stepper's line names the step, 'frame N (step N): K pairs ...'; it is read as the old one, and a
    log with both forms (a recorded S4/S5 log beside a new one) gives both."""
    p = tmp_path / "aero_run.log"
    p.write_text("[2026-10-22 18:17:30.802] [error] frame 40 (step 40): 3 pairs violate the minimum separation\n"
                 "x [error] frame 1234: 2 pairs violate the minimum separation\n")
    assert cte.log_violations(str(p)) == {40: 3, 1234: 2}


def test_newton_loop_and_stop_criteria_on_a_synthetic_ledger():
    """The Newton loop from the ledger's per-step sums (N Newton steps over O outer iterations, an inner loop 1 to 8
    steps): a step forces a capped inner loop when N > 7 O and allows one when N >= O + 7; the stop criteria's runs."""
    L = synthetic_ledger(2)
    L["shell_solves"][:], L["shell_outer_iters"][:], L["shell_newton"][:] = 3, 6, 12      # 2 Newton steps per outer
    L["shell_newton"][10] = 43          # > 7 x 6: one inner loop at least reached the cap
    L["shell_newton"][11] = 13          # = 6 + 7: one loop may have reached it, none must
    L["n_pockets"][20:120] = 6          # 100 consecutive steps above 5 pockets: the criterion reached at step 119's end
    L["J_norm"][130:180] = 6.0 * L["h"][130:180]      # 50 consecutive steps above 5 N: not reached
    L["capped"][185:188] = 1
    phases = [("a", 0.0, 0.005), ("b", 0.005, 0.01)]
    out, _ = cte.ledger_stats(L, {}, {}, dict(CFG, newton={"inner_max_iters": 8}), phases, DT)
    nw = out["newton"]
    assert nw["inner_max_iters"] == 8 and nw["outer_per_solve"] == pytest.approx(2.0)
    assert nw["steps_forcing_a_capped_inner_loop"] == 1 and nw["steps_allowing_a_capped_inner_loop"] == 2
    assert nw["newton_per_outer_step_max"] == pytest.approx(43 / 6) and nw["first_forcing_t"] == pytest.approx(L["t"][10])
    assert [p["newton"]["steps_forcing_a_capped_inner_loop"] for p in out["phases"]] == [1, 0]
    sc = out["stop_criteria"]
    assert sc["pockets"]["longest_run"] == 100
    assert sc["pockets"]["reaches_run_at_t"] == pytest.approx(L["t"][119] + L["h"][119])
    assert sc["J_over_h"]["longest_run"] == 50 and sc["J_over_h"]["reaches_run_at_t"] is None
    assert sc["capped"]["longest_run"] == 3


# ------------------------------------------------------------------------------------------- the frames' verdicts
G_DT, T_R, Z0 = 0.005, 0.95, 1.0


def trajectory(t, accel_x=0.0):
    """The centre of mass of a plane carried at 1.5 m/s along x until T_R, then ballistic, pushed along x by accel_x."""
    tau = max(t - T_R, 0.0)
    return np.array([1.2 + 1.5 * (t - T_R) + 0.5 * accel_x * tau ** 2, 1.0, Z0 - 0.5 * 9.81 * tau ** 2])


def rows_from(coms, floor_gaps=None, table_gaps=None):
    """check_teaser.geometry's per-frame rows from the centre of mass per frame (the hand far after T_R); table_gaps: the
    plane's gap to the table's top per frame (None where no vertex is over its footprint), for a scene with a table."""
    rows = []
    for f, c in enumerate(coms):
        t = f * G_DT
        r = dict(frame=f, t=t, finite=True, com=c.tolist(), lo=(c - 0.1).tolist(), hi=(c + 0.1).tolist(), z_min=c[2] - 0.02,
                 floor_gap=float(c[2] - 0.0625 - 0.02 if floor_gaps is None else floor_gaps[f]), pitch=0.0, yaw=0.0,
                 roll=0.0, deform_max=0.0, hand_dist=0.0018 if t <= T_R + 1e-9 else 0.05,
                 hand_gap=0.0017 if t <= T_R + 1e-9 else 0.05, hand_kind="vf", hand_link="thumb", plane_panel="keel",
                 self_x=0)
        if table_gaps is not None:
            r["table_gap"] = table_gaps[f]
        if t <= T_R + 1e-9:
            r["strip_err"] = 0.0
        if f:
            v = (c - coms[f - 1]) / G_DT
            r.update(v_com=v.tolist(), speed=float(np.linalg.norm(v)), v_max=float(np.linalg.norm(v)))
        rows.append(r)
    return rows


def G_of(rows, table=False):
    return dict(dt=G_DT, t_r=T_R, xi_hand=5e-5, xi_plane=5e-5, d_hat=1e-4, floor_z=0.0625, rows=rows, mass=0.005,
                gravity=[0.0, 0.0, -9.81], has_table=table)


NO_AIR = {round(k * 0.0025, 9): trajectory(round(k * 0.0025, 9)) for k in range(0, 481)}    # the no-air throw's 2.5 ms frames


def test_a_ballistic_release_is_not_carried():
    """A ballistic release keeps its v_x: not carried, against its own v_x at t_r and against the no-air throw, though its
    speed rises above the thrust speed (as worded: gravity's, as the no-air throw's does on every frame of the window)."""
    rows = rows_from([trajectory(f * G_DT) for f in range(231)])
    W = cte.flight(G_of(rows), NO_AIR)["release"]["window"]
    assert W["n"] == 19 and W["frames"] == [192, 210] and W["v_x_at_t_r"] == pytest.approx(1.5)
    assert abs(W["v_x_gain_end"]) < 1e-9 and not W["carried_v_x_vs_release"]
    assert abs(W["v_x_vs_no_air_end"]) < 1e-9 and not W["carried_v_x_vs_no_air"] and not W["speed_above_no_air"]
    assert W["frames_speed_above_no_air"] == 0 and W["speed_below_no_air_from_t"] is None
    assert W["speed_above_thrust_as_worded"] and W["frames_speed_above_thrust"] == 19
    assert W["no_air_frames_speed_above_thrust"] == 19


def test_a_release_pushed_along_x_is_carried():
    """2 m/s^2 along x after the release: v_x at the window's end 0.195 m/s above t_r's and the no-air throw's."""
    rows = rows_from([trajectory(f * G_DT, accel_x=2.0) for f in range(231)])
    fl = cte.flight(G_of(rows), NO_AIR)
    W = fl["release"]["window"]
    assert W["v_x_gain_end"] == pytest.approx(2.0 * (0.1 - G_DT / 2)) and W["carried_v_x_vs_release"]
    assert W["v_x_vs_no_air_end"] == pytest.approx(0.195) and W["carried_v_x_vs_no_air"] and W["speed_above_no_air"]
    # the frame table: the force other than gravity, m (a - g), is the push (0.005 kg x 2 m/s^2) along x and 0 otherwise
    tab = {x["frame"]: x for x in cte.frame_table(G_of(rows), NO_AIR, 200, 202)}
    assert tab[201]["F_N"] == pytest.approx([0.01, 0.0, 0.0], abs=1e-9)
    assert tab[201]["v_no_air"] == pytest.approx([1.5, 0.0, -9.81 * (0.055 - G_DT / 2)], abs=1e-9)
    rows0 = rows_from([trajectory(f * G_DT) for f in range(231)])
    assert cte.frame_table(G_of(rows0), None, 201, 201)[0]["F_N"] == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)


def test_a_rocking_landing_is_landed_not_at_rest():
    """On the floor from frame 290 (within d_hat), bouncing up to 2 mm and off the floor at the last frame, the centre of
    mass rocking at about 0.1 m/s: landed (on the floor at a frame, never below the offset), not on the floor at the last
    frame, not at rest. One frame below the offset: not landed."""
    coms, gaps = [], []
    for f in range(401):
        t = f * G_DT
        if f < 290:
            c, gap = trajectory(t), 0.3
        else:
            c = np.array([1.9, 0.8, 0.1 + 0.001 * np.sin(2 * np.pi * t / 0.05)])
            gap = [1e-4, 1e-4, 4e-4, 2e-3, 1e-4][f % 5]
        coms.append(c)
        gaps.append(gap)
    gaps[400] = 4e-4
    L = cte.flight(G_of(rows_from(coms, gaps)), None)["landing"]
    assert L["first_contact_frame"] == 290 and L["passed"] and L["passed_never_below"]
    assert not L["on_floor_at_last_frame"] and not L["at_rest"]
    assert L["bounce_max_m"] == pytest.approx(2e-3) and L["frames_from_first_contact"] == 111
    gaps[350] = -1e-5
    L = cte.flight(G_of(rows_from(coms, gaps)), None)["landing"]
    assert not L["passed"] and not L["passed_never_below"]



def test_a_missing_log_is_refused_when_the_sweep_is_on(tmp_path, capsys):
    """The penetration sweep reports only in the run's console log, which aero_run does not write itself: without it the
    check refuses (exit 2, the reason on stderr) rather than report no violation (Task 6 review I1)."""
    run = tmp_path / "run"
    os.makedirs(run)
    with open(run / "resolved_config.json", "w") as f:
        json.dump(CFG, f)                                      # logging.debug_check_penetration on
    with pytest.raises(cte.MissingInput, match="aero_run.log: no such file"):
        cte.analyse(str(run), geometry_on=False, log=lambda *x: None)
    assert cte.main([str(run), "--no-geometry"]) == 2
    err = capsys.readouterr().err
    assert err.startswith("check_teaser.py: FAIL: ") and "debug_check_penetration" in err and "tee" in err
    assert cte.main([str(run), "--no-geometry", "--log", str(tmp_path / "elsewhere.log")]) == 2
    assert "elsewhere.log: no such file" in capsys.readouterr().err
    assert cte.main([str(run), "--watch"]) == 2
    assert "aero_run.log: no such file" in capsys.readouterr().err
    # the log present (empty: no report), or the sweep off: no refusal, the check goes on (to the ledger, absent here)
    (run / "aero_run.log").write_text("")
    with pytest.raises(FileNotFoundError):
        cte.analyse(str(run), geometry_on=False, log=lambda *x: None)
    os.remove(run / "aero_run.log")
    cfg = json.loads(json.dumps(CFG))
    cfg["logging"]["debug_check_penetration"] = False
    with open(run / "resolved_config.json", "w") as f:
        json.dump(cfg, f)
    with pytest.raises(FileNotFoundError):
        cte.analyse(str(run), geometry_on=False, log=lambda *x: None)


def test_a_baseline_without_its_check_is_refused(tmp_path, capsys):
    """--baseline reads the no-air throw's check_throw.json: a directory without it is refused (exit 2), not ignored."""
    run, base = tmp_path / "run", tmp_path / "teaser_shell_only"
    os.makedirs(run)
    os.makedirs(base)
    with open(run / "resolved_config.json", "w") as f:
        json.dump(CFG, f)
    (run / "aero_run.log").write_text("")
    assert cte.main([str(run), "--baseline", str(base)]) == 2
    err = capsys.readouterr().err
    assert err.startswith("check_teaser.py: FAIL: ") and "check_throw.json: no such file" in err
    # --no-geometry reads no baseline; with the check present the check goes on (to the ledger, absent here)
    with pytest.raises(FileNotFoundError):
        cte.analyse(str(run), geometry_on=False, baseline_dir=str(base), log=lambda *x: None)
    (base / "check_throw.json").write_text(json.dumps({"per_frame": []}))
    with pytest.raises(FileNotFoundError):
        cte.analyse(str(run), geometry_on=True, baseline_dir=str(base), log=lambda *x: None)


def ledger_only_run(tmp_path, air=False, name="run"):
    """A run directory the ledger-only checks read: resolved_config.json (the sweep on), the synthetic ledger (every check
    of it passes), an empty stats.csv, and with air=True the two columns of the air's ledger that --watch reads. No frames,
    no console log yet."""
    run = tmp_path / name
    os.makedirs(run)
    with open(run / "resolved_config.json", "w") as f:
        json.dump(CFG, f)
    write_csv(run / "ledger.csv", synthetic_ledger(2))
    (run / "stats.csv").write_text("")
    if air:
        write_csv(run / "air_ledger.csv", {"t": np.array([0.0, 0.005]), "n_leaf_cells": np.array([1.0e6, 1.2e6]),
                                           "max_speed": np.array([5.0, 6.0])})
    return run


def test_the_exit_status_includes_the_sweeps_reports(tmp_path, capsys):
    """The exit status judges the log's penetration reports (final review M8): a run whose ledger passes but whose log
    holds a 'pairs violate the minimum separation' line exits 1, not 0, with the log beside the run or named with --log;
    with a clean log it exits 0. The tool's own JSON keeps the count."""
    run = ledger_only_run(tmp_path)
    log = run / "aero_run.log"
    log.write_text("[x] [info] frame 3: outer 2\n")
    assert cte.main([str(run), "--no-geometry", "--json", str(tmp_path / "clean.json")]) == 0
    clean = json.loads((tmp_path / "clean.json").read_text())["verdicts"]
    assert clean["sweep_reports"] == 0 and clean["mom_err"] and clean["nonfinite"]
    log.write_text("[x] [info] frame 3: outer 2\n[x] [error] frame 7: 3 pairs violate the minimum separation\n")
    assert cte.main([str(run), "--no-geometry", "--json", str(tmp_path / "bad.json")]) == 1
    bad = json.loads((tmp_path / "bad.json").read_text())
    assert bad["verdicts"]["sweep_reports"] == 1 and bad["verdicts"]["mom_err"] and bad["verdicts"]["nonfinite"]
    assert bad["sweep_violations"]["steps"] == 1 and bad["sweep_violations"]["pairs_max"] == 3
    elsewhere = tmp_path / "elsewhere.log"
    elsewhere.write_text("[x] [error] frame 9: 1 pairs violate the minimum separation\n")
    log.write_text("")                                                  # the log beside the run is clean ...
    assert cte.main([str(run), "--no-geometry"]) == 0
    assert cte.main([str(run), "--no-geometry", "--log", str(elsewhere)]) == 1     # ... the named one is judged
    capsys.readouterr()


def test_watch_honours_the_log_option(tmp_path, capsys):
    """--watch reads the log --log names (final review M9): the refusal's own advice, 'or name it with --log', held for the
    full check alone. A log elsewhere is read and its report counted; a named log that is absent is refused (exit 2) even
    with <run>/aero_run.log present; without --log the default log is the one read."""
    run = ledger_only_run(tmp_path, air=True)
    assert cte.main([str(run), "--watch"]) == 2                          # no <run>/aero_run.log, no --log
    assert "aero_run.log: no such file" in capsys.readouterr().err
    elsewhere = tmp_path / "elsewhere.log"
    elsewhere.write_text("[x] [error] frame 7: 3 pairs violate the minimum separation\n")
    assert cte.main([str(run), "--watch", "--log", str(elsewhere)]) == 0
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert out["sweep_violations"] == 1 and out["steps"] == 206 and out["air_rows"] == 2
    (run / "aero_run.log").write_text("")                               # present and clean: the default read
    assert cte.main([str(run), "--watch", "--log", str(tmp_path / "none.log")]) == 2
    assert "none.log: no such file" in capsys.readouterr().err
    assert cte.main([str(run), "--watch"]) == 0
    assert json.loads(capsys.readouterr().out.strip().splitlines()[-1])["sweep_violations"] == 0


# ------------------------------------------------------------------------- the table (S5; T1 review M2)
def table_landing_rows(slide_off=False):
    """A plane carried and released as in the tests above, coming down on the table's top at frame 240 and resting there
    (or, slide_off, teetering on its edge until frame 290 and landing on the floor from frame 330)."""
    coms, floor_gaps, table_gaps = [], [], []
    for f in range(401):
        t = f * G_DT
        if f < 240:
            c, fg, tg = trajectory(t), 0.8, (0.3 if f >= 200 else None)
        elif not slide_off or f < 290:
            c, fg, tg = np.array([1.5, 1.0, 0.43]), 0.34, 1e-4
        elif f < 330:
            c, fg, tg = np.array([1.75, 1.0, 0.3]), 0.2, None                # off the edge, falling
        else:
            c, fg, tg = np.array([1.8, 1.0, 0.09]), 1e-4, None
        coms.append(c)
        floor_gaps.append(fg)
        table_gaps.append(tg)
    return coms, floor_gaps, table_gaps


def test_a_plane_resting_on_the_table_has_landed_on_it():
    """With a table in the scene a plane that comes down on its top (its lowest vertex over the footprint within d_hat at
    the end, never below it) has landed: landed_on "table", though the floor is 0.34 m under it; the frames it rests on the
    table are not free flight (no force other than gravity is inferred from them: the table's support would read as an
    upward 'air force' of its weight); without the table in the scene the same rows are not landed."""
    coms, fg, tg = table_landing_rows()
    fl = cte.flight(G_of(rows_from(coms, fg, tg), table=True), None)
    L = fl["landing"]
    assert L["passed"] and L["landed_on"] == "table" and L["first_contact_frame"] is None
    assert L["table"]["on_table"] and L["table"]["first_contact_frame"] == 240 and L["table"]["min_gap_m"] == pytest.approx(1e-4)
    af = fl["release"]["air_force"]
    assert af["t"][1] < 240 * G_DT                                                  # only the flight before the table
    assert af["mean_N"][2] == pytest.approx(0.0, abs=1e-9)                          # ballistic: no force but gravity
    L0 = cte.flight(G_of(rows_from(coms, fg), table=False), None)["landing"]       # blind to the table, as before M2
    assert not L0["passed"] and L0["landed_on"] is None and "table" not in L0


def test_a_plane_that_teeters_on_the_table_and_lands_on_the_floor_landed_on_the_floor():
    """The S4 throw on the stage: the plane touches the table's edge, slides off and comes down on the floor: the floor's
    verdict; the table's contact is reported."""
    coms, fg, tg = table_landing_rows(slide_off=True)
    L = cte.flight(G_of(rows_from(coms, fg, tg), table=True), None)["landing"]
    assert L["passed"] and L["landed_on"] == "floor" and L["first_contact_frame"] == 330
    assert L["table"]["first_contact_frame"] == 240 and not L["table"]["on_table"] and L["table"]["last_gap_m"] is None


# ------------------------------------------------------------------------------------------- the throw's phases follow the run (S5 Task 4)
def test_the_phases_follow_the_runs_throw():
    """A run's ledger is tabled per phase of ITS throw: the strip's key file in the config names the bake's record (check_throw's
    rule), hand_meta.json for S4's plane_held_kf.npy (the phases S4's tables always had) and hand_meta_glide.json for the glide
    throw's plane_held_glide_kf.npy (reach 0-0.5, hold 0.5-0.7, thrust 0.7-1.05, follow-through 1.05-1.1, retract 1.1-1.5 s); no
    keyed strip, or no record beside the key file, is S4's."""
    cfg = lambda name: {"bodies": [{"dirichlet": [{"motion": {"file": os.path.join(cte.ASSET, name)}}]}]}
    s4 = cte.motion_phases(2.0, cte.throw_meta_path(cfg("plane_held_kf.npy")))
    assert s4 == cte.motion_phases(2.0) and s4[0][0] == "reach" and s4[-1] == ("after the motion", s4[-2][2], 2.0)
    gl = cte.motion_phases(2.4, cte.throw_meta_path(cfg("plane_held_glide_kf.npy")))
    assert [p[0] for p in gl] == ["reach", "hold", "thrust", "follow-through", "retract", "after the motion"]
    assert [(p[1], p[2]) for p in gl] == [(0.0, 0.5), (0.5, 0.7), (0.7, 1.05), (1.05, 1.1), (1.1, 1.5), (1.5, 2.4)]
    assert gl != s4
    assert cte.throw_meta_path({"bodies": [{}]}) is None and cte.throw_meta_path({}) is None
    assert cte.throw_meta_path(cfg("plane_held_nothing_kf.npy")) is None            # hand_meta_nothing.json does not exist
    assert cte.motion_phases(1.0, None) == cte.motion_phases(1.0)
