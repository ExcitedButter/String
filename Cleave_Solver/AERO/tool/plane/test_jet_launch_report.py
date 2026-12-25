"""Tests of S8 phase 0's report tool (tool/plane/jet_launch_report.py): synthetic sheet.csv and check_glide.json files for each of the
plan's three words and the undetermined case, a missing tag, an unreadable one, and the table's cells by hand. No GPU, no real run.

    uv run --project tool/plane python -m pytest tool/plane/test_jet_launch_report.py
"""
from __future__ import annotations

import json
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import jet_launch_report as jr  # noqa: E402

DT = 0.005
T_R = 0.5
HEADER = "step,t,h,x_c,y_c,z_c,vx_c,vy_c,vz_c,speed_max,finite"


def write_sheet(root, tag, fx, fz, vxf, vzf, t_end=2.0, bad_tail=False):
    """<root>/<tag>/sheet.csv: a step -1 row at t = 0, then a row every DT up to t_end; the centre (x_c(t), 1, z_c(t)) and its velocity
    (vx(t), 0, vz(t)) from the functions; the sheet's t is the run's clock (the release at T_R)."""
    d = os.path.join(root, tag)
    os.makedirs(d, exist_ok=True)
    lines = ["# a comment line", HEADER, f"-1,0.0,0.0,{fx(0.0)},1.0,{fz(0.0)},0.0,0.0,0.0,0.0,1"]
    n = int(round(t_end / DT))
    for k in range(1, n + 1):
        t = k * DT
        lines.append(f"{k - 1},{t!r},1e-4,{fx(t)!r},1.0,{fz(t)!r},{vxf(t)!r},0.0,{vzf(t)!r},{abs(vxf(t))!r},1")
    if bad_tail:
        lines.append(f"{n},{(n + 1) * DT!r},1e-4,nan,1.0,0.0,nan,0.0,0.0,nan,0")      # a row that is not finite: dropped
    with open(os.path.join(d, "sheet.csv"), "w") as f:
        f.write("\n".join(lines) + "\n")


def write_glide(root, tag, pitch_of_tau, end_t=1.0, end_reason="last frame", verdict="FAIL", ratio=None, t_from=T_R, traj_to=None):
    # as check_glide.py writes it: the trajectory runs to the run's last frame (1.0 s of flight time for a 300-frame run read from
    # 0.5 s), past a landing; only end_t says where the flight ended
    traj_to = max(end_t, 1.0) if traj_to is None else traj_to
    traj = [dict(t=round(k * 0.05, 6), pitch=pitch_of_tau(k * 0.05)) for k in range(int(round(traj_to / 0.05)) + 1)]
    with open(os.path.join(root, tag, "check_glide.json"), "w") as f:
        json.dump(dict(t_from=t_from, trajectory=traj, end_t=end_t, end_reason=end_reason, verdict=verdict, glide_ratio=ratio,
                       flight_s=end_t), f)


def ramp(vmax, tau_full):
    """v(t) = vmax * min(tau / tau_full, 1) after the release, 0 before."""
    return lambda t: 0.0 if t <= T_R else vmax * min((t - T_R) / tau_full, 1.0)


def travelled(vmax, tau_full):
    """x(t) for ramp(vmax, tau_full) from x = 0.95 at the release."""
    def x(t):
        tau = t - T_R
        if tau <= 0:
            return 0.95
        if tau <= tau_full:
            return 0.95 + 0.5 * vmax * tau * tau / tau_full
        return 0.95 + 0.5 * vmax * tau_full + vmax * (tau - tau_full)
    return x


@pytest.fixture
def root(tmp_path):
    return str(tmp_path)


def test_launched(root):
    write_sheet(root, "p10", travelled(2.5, 0.5), lambda t: 1.0, ramp(2.5, 0.5), lambda t: 0.0)
    write_glide(root, "p10", lambda tau: 10.0 + 5.0 * tau)
    r = jr.analyse_tag(root, "p10")
    assert r["state"] == "ok" and r["word"] == "launched", r["reason"]
    assert "2.50" in r["reason"] and "within" in r["reason"]


def test_blown(root):
    write_sheet(root, "p20", travelled(1.5, 0.5), lambda t: 1.0, ramp(1.5, 0.5), lambda t: 0.0)
    write_glide(root, "p20", lambda tau: 20.0 + 150.0 * tau)         # 20 -> 95 deg at 0.5 s: out of the band at tau = 0.2
    r = jr.analyse_tag(root, "p20")
    assert r["word"] == "blown", r["reason"]
    assert r["pitch_dev_window"] == pytest.approx(75.0) and "tumble" in r["reason"]


def test_blown_wins_over_a_fall(root):
    """The order launched, blown, fell: a tumbling plane that reaches the floor is blown."""
    def zf(t):
        return 1.0 if t <= T_R else max(1.0 - 4.0 * (t - T_R), 0.05)
    write_sheet(root, "p20", travelled(1.5, 0.5), zf, ramp(1.5, 0.5), lambda t: 0.0 if t <= T_R else -4.0)
    write_glide(root, "p20", lambda tau: 20.0 + 150.0 * tau, end_t=0.3, end_reason="landing")
    assert jr.analyse_tag(root, "p20")["word"] == "blown"


def test_fell(root):
    def zf(t):
        return 0.5 if t <= T_R else max(0.5 - (0.5 - 0.07) * (t - T_R) / 0.4, 0.07)
    write_sheet(root, "p0", lambda t: 0.95 + 0.2 * max(t - T_R, 0.0), zf, lambda t: 0.0 if t <= T_R else 0.2,
                lambda t: 0.0 if t <= T_R or t > T_R + 0.4 else -1.075)
    r = jr.analyse_tag(root, "p0")                                   # no check_glide.json: the floor from the sheet
    assert r["word"] == "fell", r["reason"]
    assert r["floor_tau"] == pytest.approx(0.4 * (0.5 - 0.0825) / 0.43, abs=0.006)
    assert r["floor_src"].startswith("z_c <=") and r["pitch"] == {} and r["glide_note"] == "no check_glide.json"


def test_fell_uses_check_glides_landing(root):
    write_sheet(root, "p0", lambda t: 0.95, lambda t: 0.5, lambda t: 0.0, lambda t: 0.0)
    write_glide(root, "p0", lambda tau: 0.0, end_t=0.45, end_reason="landing")
    r = jr.analyse_tag(root, "p0")
    assert r["word"] == "fell" and r["floor_tau"] == pytest.approx(0.45) and r["floor_src"] == "check_glide's landing"


def test_undetermined(root):
    """v_x 1.5 m/s: not launched (needs 2), the pitch in the band so not blown, no floor contact: none fits."""
    write_sheet(root, "p10z", travelled(1.5, 0.5), lambda t: 1.0, ramp(1.5, 0.5), lambda t: 0.0)
    write_glide(root, "p10z", lambda tau: 10.0)
    r = jr.analyse_tag(root, "p10z")
    assert r["word"] == "undetermined" and "none of the three rules fits" in r["reason"]


def test_undetermined_without_the_pitch(root):
    """Fast enough to be launched, but without check_glide.json the pitch is unknown: undetermined, saying so."""
    write_sheet(root, "p0", travelled(2.5, 0.5), lambda t: 1.0, ramp(2.5, 0.5), lambda t: 0.0)
    r = jr.analyse_tag(root, "p0")
    assert r["word"] == "undetermined" and "no pitch" in r["reason"]


def test_a_run_that_ends_before_the_release(root):
    write_sheet(root, "p0", lambda t: 0.95, lambda t: 1.0, lambda t: 0.0, lambda t: 0.0, t_end=0.3)
    r = jr.analyse_tag(root, "p0")
    assert r["word"] == "undetermined" and "before the release" in r["reason"]
    assert "| p0 | undetermined |" in jr.markdown([r], T_R)


def test_missing_and_unreadable_tags(root):
    r = jr.analyse_tag(root, "p20")
    assert r["state"] == "missing" and "sheet.csv" in r["reason"]
    os.makedirs(os.path.join(root, "p0"))
    with open(os.path.join(root, "p0", "sheet.csv"), "w") as f:
        f.write("a,b\n1,2\n")
    r2 = jr.analyse_tag(root, "p0")
    assert r2["state"] == "unreadable" and "no column" in r2["reason"]
    text = jr.markdown([r, r2], T_R)
    assert "run missing" in text and "unreadable" in text


def test_the_cells_by_hand(root):
    """v_x = 5 tau up to 2.5 m/s at tau = 0.5, then constant; v_z = -0.1 tau; z_c = 1 - 0.05 tau^2: at tau 0.1, 0.25, 0.5, 1.0 v_x is
    0.5, 1.25, 2.5, 2.5; x travelled is 2.5 tau^2 = 0.625 at 0.5, then 2.5 per s: 1.875 at 1.0; the sheet ends at t = 2.0 (tau 1.5) with
    the peak speed there; the pitch is 10 + 4 tau."""
    def vz(t):
        return 0.0 if t <= T_R else -0.1 * (t - T_R)

    def zf(t):
        return 1.0 if t <= T_R else 1.0 - 0.05 * (t - T_R) ** 2
    write_sheet(root, "p10", travelled(2.5, 0.5), zf, ramp(2.5, 0.5), vz, bad_tail=True)
    write_glide(root, "p10", lambda tau: 10.0 + 4.0 * tau, verdict="FAIL", ratio=1.5, end_t=1.0)
    r = jr.analyse_tag(root, "p10")
    at = r["at"]
    assert at[0.1]["vx"] == pytest.approx(0.5, abs=1e-9) and at[0.25]["vx"] == pytest.approx(1.25, abs=1e-9)
    assert at[0.5]["vx"] == pytest.approx(2.5, abs=1e-9) and at[1.0]["vx"] == pytest.approx(2.5, abs=1e-9)
    assert at[0.5]["vz"] == pytest.approx(-0.05, abs=1e-9)
    assert at[0.5]["speed"] == pytest.approx((2.5 ** 2 + 0.05 ** 2) ** 0.5, abs=1e-9)
    assert at[1.0]["z"] == pytest.approx(1.0 - 0.05, abs=1e-9)
    assert r["x_travelled"][0.5] == pytest.approx(0.625, abs=1e-9) and r["x_travelled"][1.0] == pytest.approx(1.875, abs=1e-9)
    assert r["peak_t"] == pytest.approx(2.0) and r["peak_speed"] == pytest.approx((2.5 ** 2 + 0.15 ** 2) ** 0.5, abs=1e-9)
    assert r["pitch"][0.0] == 10.0 and r["pitch"][0.1] == pytest.approx(10.4) and r["pitch"][1.0] == pytest.approx(14.0)
    assert len(r["pitch"]) == 11 and r["pitch_dev_max"] == pytest.approx(4.0)
    assert r["glide"]["verdict"] == "FAIL" and r["glide"]["ratio"] == 1.5
    assert r["word"] == "launched"
    text = jr.markdown([r], T_R)
    assert "| p10 | 0.500 | -0.010 | 0.500 | 0.9995 | 1.250 |" in text
    assert "FAIL (ratio 1.50" in text and "+14.0" in text and "| p10 | launched |" in text
    assert "no such column" in text


def test_a_stale_check_glide_json_is_refused(root):
    write_sheet(root, "p0", travelled(2.5, 0.5), lambda t: 1.0, ramp(2.5, 0.5), lambda t: 0.0)
    write_glide(root, "p0", lambda tau: 0.0, t_from=0.0)
    r = jr.analyse_tag(root, "p0")
    assert r["word"] == "undetermined" and "check_glide.json unusable" in r["glide_note"]


def test_the_command_line(root, tmp_path, capsys):
    write_sheet(root, "p10", travelled(2.5, 0.5), lambda t: 1.0, ramp(2.5, 0.5), lambda t: 0.0)
    write_glide(root, "p10", lambda tau: 10.0)
    out, js = str(tmp_path / "r.md"), str(tmp_path / "r.json")
    assert jr.main([root, "--tags", "p10,p0", "--out", out, "--json", js]) == 0
    text = open(out, encoding="utf-8").read()
    assert text.strip() == capsys.readouterr().out.strip()
    assert "| p10 | launched |" in text and "| p0 | missing |" in text
    data = json.load(open(js))
    assert [d["tag"] for d in data] == ["p10", "p0"] and data[0]["word"] == "launched" and data[1]["state"] == "missing"


def test_a_flop_after_the_landing_is_not_a_tumble(root):
    # the review of Task 1, Important 1: check_glide.json's trajectory runs past the landing; the plane falls with v_x under 1 m/s,
    # lands at 0.45 s (check_glide's landing) and then flops on the floor (the pitch 0 -> 80 deg after the landing): "fell", the
    # pitch samples ending at the landing, not "blown"
    def zf(t):
        tau = max(0.0, t - T_R)
        return max(1.0 - 4.905 * tau * tau, 0.0625)
    write_sheet(root, "p0", fx=lambda t: 0.95, fz=zf, vxf=lambda t: 0.0, vzf=lambda t: -9.81 * max(0.0, t - T_R))
    write_glide(root, "p0", lambda tau: 0.0 if tau <= 0.45 + 1e-9 else 80.0, end_t=0.45, end_reason="landing")
    r = jr.analyse_tag(root, "p0")
    assert r["word"] == "fell", r["reason"]
    assert r["pitch_samples_to"] == pytest.approx(0.45)
    assert r["pitch_dev_window"] == pytest.approx(0.0) and r["pitch_reaches_window"] is False
    assert max(r["pitch"]) <= 0.45 + 1e-9
