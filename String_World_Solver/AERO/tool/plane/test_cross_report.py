"""Tests of S8 phase 1's report tool (tool/plane/cross_report.py): synthetic sheet.csv and check_glide.json files in the real formats,
written to a temporary directory, for each of R12's words (tumbles, dives by the pitch and by the landing, dips, passes, undetermined),
for no crossing, a missing tag, an unreadable one and a release other than 1.05 s; a synthetic reference path whose rotation and
translation are worked out by hand; the table's cells by hand. No GPU, no real run.

    uv run --project tool/plane python -m pytest tool/plane/test_cross_report.py
"""
from __future__ import annotations

import json
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import cross_report as cr  # noqa: E402

DT = 0.005
HEADING = 20.0
C20, S20 = math.cos(math.radians(HEADING)), math.sin(math.radians(HEADING))
RELEASE = (1.470, 0.820, 1.100)       # the synthetic runs' release point
SPEED = 2.0                           # m/s along the heading, level at the release; z falls 1 m/s (as the reference does)
HEADER = "step,t,h,x_c,y_c,z_c,vx_c,vy_c,vz_c,speed_max,finite"


def write_ref(path):
    """A reference glide in check_glide.json's form: the centre at (0.5 + 2 tau, 0.2, 1.0 - tau) every 0.05 s for 1 s, release.v (2, 0, -1)
    (heading 0 deg), release.com its first point."""
    traj = [dict(t=round(k * 0.05, 6), com=[0.5 + 2.0 * k * 0.05, 0.2, 1.0 - k * 0.05], speed=2.236, pitch=0.0, roll=0.0, yaw=0.0)
            for k in range(21)]
    with open(path, "w") as f:
        json.dump(dict(trajectory=traj, release=dict(com=[0.5, 0.2, 1.0], v=[2.0, 0.0, -1.0], pitch_deg=5.0), end_t=1.0,
                       end_reason="last frame"), f)
    return cr.load_reference(str(path))


@pytest.fixture(scope="module")
def ref(tmp_path_factory):
    return write_ref(tmp_path_factory.mktemp("ref") / "ref.json")


def write_run(root, tag, t_r=1.05, vy_scale=1.0, drop=lambda tau: 0.0, t_end_after=1.5, bad_tail=False):
    """<root>/<tag>/sheet.csv: a row every DT from t = 0 (step -1) to t_r + t_end_after; the centre at RELEASE + (2 cos20 tau, 2 sin20 tau
    vy_scale, -tau - drop(tau)) for tau >= 0 (still at RELEASE before the release) and its velocity by differentiation."""
    d = os.path.join(root, tag)
    os.makedirs(d, exist_ok=True)
    lines = ["# a comment line", HEADER]
    n = int(round((t_r + t_end_after) / DT))
    for k in range(0, n + 1):
        t = k * DT
        tau = max(t - t_r, 0.0)
        x, y, z = RELEASE[0] + SPEED * C20 * tau, RELEASE[1] + SPEED * S20 * vy_scale * tau, RELEASE[2] - tau - drop(tau)
        moving = t > t_r
        vx, vy = (SPEED * C20, SPEED * S20 * vy_scale) if moving else (0.0, 0.0)
        vz = (-1.0 - (drop(tau + 1e-6) - drop(tau)) / 1e-6) if moving else 0.0
        if not moving and abs(t - t_r) < 1e-9:
            vx, vy = SPEED * C20, SPEED * S20 * vy_scale          # the release row carries the release velocity
        lines.append(f"{k - 1},{t!r},1e-4,{x!r},{y!r},{z!r},{vx!r},{vy!r},{vz!r},{SPEED!r},1")
    if bad_tail:
        lines.append(f"{n},{(n + 1) * DT!r},1e-4,nan,1.0,0.0,nan,0.0,0.0,nan,0")
    with open(os.path.join(d, "sheet.csv"), "w") as f:
        f.write("\n".join(lines) + "\n")


def write_glide(root, tag, pitch=lambda tau: 5.0, roll=lambda tau: 0.0, end_t=1.2, end_reason="last frame", t_from=1.05, run_to=1.5,
                verdict="PASS", ratio=3.0, complete=True):
    """check_glide.json as check_glide.py writes it: the trajectory every 0.05 s from t_from to the run's last frame (run_to s of flight,
    past a landing), release.pitch_deg 5, end_t / end_reason, the verdict."""
    traj = [dict(t=round(k * 0.05, 6), com=[0.0, 0.0, 0.0], speed=SPEED, pitch=pitch(k * 0.05), roll=roll(k * 0.05), yaw=0.0)
            for k in range(int(round(run_to / 0.05)) + 1)]
    with open(os.path.join(root, tag, "check_glide.json"), "w") as f:
        json.dump(dict(t_from=t_from, trajectory=traj, end_t=end_t, end_reason=end_reason, verdict=verdict, glide_ratio=ratio,
                       flight_s=end_t, complete=complete, release=dict(com=list(RELEASE), pitch_deg=5.0, v=[SPEED * C20, SPEED * S20, -1.0])), f)


def analyse(root, tag, ref, t_r=1.05):
    return cr.analyse_tag(str(root), tag, ref, HEADING, t_r)


# the crossing of the synthetic runs: y_c = 0.82 + 2 sin20 tau >= 1 first on the 5 ms grid at tau = 0.265 (tau = 0.18 / 0.68404 = 0.26315)
TAU_X = 0.265


def test_the_reference_is_rotated_about_the_vertical_through_its_release_point_and_moved(ref):
    # the reference's release point (0.5, 0.2, 1.0) goes to (1.47, 0.82, 1.10); its path direction (2, 0, -1) is turned by 20 deg:
    # at tau = 0.4 the point is (1.47 + 0.8 cos20, 0.82 + 0.8 sin20, 1.10 - 0.4)
    path = cr.reference_path(ref, HEADING, RELEASE)
    k = 8                                                           # tau = 0.4
    assert ref["t"][k] == pytest.approx(0.4)
    assert path[k] == pytest.approx([1.47 + 0.8 * C20, 0.82 + 0.8 * S20, 0.70], abs=1e-12)
    assert path[0] == pytest.approx(list(RELEASE), abs=1e-12)
    # a rotation about the vertical through the release point: horizontal distances from it are kept, heights shift by a constant
    for p, q in zip(ref["com"], path):
        assert math.hypot(p[0] - 0.5, p[1] - 0.2) == pytest.approx(math.hypot(q[0] - RELEASE[0], q[1] - RELEASE[1]), abs=1e-12)
        assert q[2] - p[2] == pytest.approx(0.10, abs=1e-12)
    # a quarter turn by hand: the point 1 m ahead (+x) of the centre goes to 1 m to its +y side
    assert cr.rotate_about_vertical([2.0, 1.0, 0.7], [1.0, 1.0, 0.0], math.pi / 2) == pytest.approx([1.0, 2.0, 0.7], abs=1e-12)


def test_the_references_heading_change_follows_a_turning_path(tmp_path):
    # a path whose heading grows 10 deg per second from 5 deg: the chord of each 0.05 s interval has the heading at the interval's midpoint
    rate, h0, dt = 10.0, 5.0, 0.05
    com, x, y = [[0.0, 0.0, 1.0]], 0.0, 0.0
    steps = 20
    for i in range(steps):          # integrate the heading exactly over each interval (the chord of an arc is at its mid heading)
        mid = math.radians(h0 + rate * (i + 0.5) * dt)
        x, y = x + math.cos(mid) * dt * 2.0, y + math.sin(mid) * dt * 2.0
        com.append([x, y, 1.0])
    traj = [dict(t=round(i * dt, 6), com=c, pitch=0.0, roll=0.0, yaw=0.0) for i, c in enumerate(com)]
    p = tmp_path / "turn.json"
    p.write_text(json.dumps(dict(trajectory=traj, release=dict(com=com[0], v=[2 * math.cos(math.radians(h0)), 2 * math.sin(math.radians(h0)), 0.0]))))
    ref = cr.load_reference(str(p))
    assert ref["release_heading_deg"] == pytest.approx(5.0)
    for tau in (0.0, 0.3, 0.55, 0.73):
        want = rate * tau if tau > 0.025 else 0.0
        if tau > 0.025:
            assert cr.reference_heading_change(ref, tau) == pytest.approx(want, abs=1e-6)
    assert cr.reference_heading_change(ref, 5.0) is None
    assert cr.wrap_deg(190.0) == pytest.approx(-170.0) and cr.wrap_deg(-180.0) == 180.0 and cr.wrap_deg(20.0) == 20.0


def test_a_plane_that_passes(tmp_path, ref):
    write_run(tmp_path, "pass")
    write_glide(tmp_path, "pass", pitch=lambda tau: 5.0 - 10.0 * tau, end_t=1.2)       # pitch departure -10 deg at tau = 1 only
    r = analyse(tmp_path, "pass", ref)
    assert r["state"] == "ok" and r["word"] == "passes", r["reason"]
    c = r["crossing"]
    assert c["tau_x"] == pytest.approx(TAU_X, abs=1e-9) and c["t_x"] == pytest.approx(1.05 + TAU_X, abs=1e-9)
    # the centre at t_x by hand: RELEASE + (2 cos20, 2 sin20, -1) 0.265
    assert c["centre"] == pytest.approx([1.47 + 2 * C20 * 0.265, 0.82 + 2 * S20 * 0.265, 1.10 - 0.265], abs=1e-9)
    assert c["centre"][1] >= 1.0 and 1.0 - c["centre"][1] > -0.005
    s = {x["offset"]: x for x in r["samples"]}
    assert set(s) == {0.0, 0.1, 0.2, 0.3, 0.5}
    assert s[0.3]["centre"] == pytest.approx([1.47 + 2 * C20 * 0.565, 0.82 + 2 * S20 * 0.565, 1.10 - 0.565], abs=1e-9)
    assert s[0.3]["speed"] == pytest.approx(math.sqrt(SPEED ** 2 + 1.0), abs=1e-9)
    assert s[0.3]["heading"] == pytest.approx(HEADING, abs=1e-9) and s[0.3]["heading_change"] == pytest.approx(0.0, abs=1e-9)
    assert s[0.3]["ref_heading_change"] == pytest.approx(0.0, abs=1e-9)
    assert s[0.3]["dz"] == pytest.approx(0.0, abs=1e-9)                       # on the reference path: the rotated, moved copy of the glide
    # the attitude: the nearest 0.05 s sample (tau = 0.265 -> 0.25; 0.565 -> 0.55; 0.765 -> 0.75): pitch 5 - 10 tau
    assert s[0.0]["pitch"] == pytest.approx(5.0 - 10.0 * 0.25) and s[0.3]["pitch"] == pytest.approx(5.0 - 10.0 * 0.55)
    assert s[0.5]["pitch"] == pytest.approx(5.0 - 10.0 * 0.75)
    # the window [0.265, 0.765]: samples 0.25 .. 0.75 (within half a step of its ends): departures -2.5 .. -7.5, no roll
    assert r["window_samples"] == 11
    assert r["pitch_dev_min"] == pytest.approx(-7.5) and r["pitch_dev_max"] == pytest.approx(-2.5) and r["roll_abs_max"] == 0.0
    assert r["glide"]["verdict"] == "PASS" and r["end_t"] == 1.2 and r["end_reason"] == "last frame"


def test_a_plane_that_tumbles_by_roll_and_by_pitch(tmp_path, ref):
    write_run(tmp_path, "roll")
    write_glide(tmp_path, "roll", roll=lambda tau: 0.0 if tau < 0.5 else 70.0)
    r = analyse(tmp_path, "roll", ref)
    assert r["word"] == "tumbles" and r["roll_abs_max"] == pytest.approx(70.0)
    write_run(tmp_path, "up")
    write_glide(tmp_path, "up", pitch=lambda tau: 5.0 if tau < 0.5 else 5.0 + 65.0)         # nose-up departure +65
    r = analyse(tmp_path, "up", ref)
    assert r["word"] == "tumbles" and r["pitch_dev_extreme"] == pytest.approx(65.0)
    # a roll of 59.9 and a departure of -59.9 are not a tumble (they are a dive)
    write_run(tmp_path, "edge")
    write_glide(tmp_path, "edge", roll=lambda tau: 59.9, pitch=lambda tau: 5.0 - 59.9)
    r = analyse(tmp_path, "edge", ref)
    assert r["word"] == "dives"


def test_a_plane_that_dives_by_pitch_and_by_landing(tmp_path, ref):
    write_run(tmp_path, "dive")
    write_glide(tmp_path, "dive", pitch=lambda tau: 5.0 if tau < 0.4 else 5.0 - 35.0)       # departure -35 in the window
    r = analyse(tmp_path, "dive", ref)
    assert r["word"] == "dives" and r["pitch_dev_min"] == pytest.approx(-35.0)
    # a landing 0.6 s after the crossing: tau_x + 0.6 = 0.865; a landing at 0.85 is a dive, one at 0.9 with the pitch kept is not
    write_run(tmp_path, "land")
    write_glide(tmp_path, "land", end_t=0.85, end_reason="landing")
    r = analyse(tmp_path, "land", ref)
    assert r["word"] == "dives" and "landing" in r["reason"]
    write_run(tmp_path, "late")
    write_glide(tmp_path, "late", end_t=0.9, end_reason="landing")
    r = analyse(tmp_path, "late", ref)
    assert r["word"] == "passes", r["reason"]
    # the pitch after a landing is not the flight's: -35 deg at tau 1.0 (after a landing at 0.9) does not make a dive of it, and the
    # trajectory samples past end_t are dropped
    write_run(tmp_path, "flop")
    write_glide(tmp_path, "flop", end_t=0.9, end_reason="landing", pitch=lambda tau: 5.0 if tau < 0.95 else -30.0)
    assert analyse(tmp_path, "flop", ref)["word"] == "passes"


def test_a_plane_that_dips(tmp_path, ref):
    drop = lambda tau: 0.3 * max(0.0, tau - 0.2)         # at tau = 0.565: 0.1095 m under the reference path
    write_run(tmp_path, "dip", drop=drop)
    write_glide(tmp_path, "dip")
    r = analyse(tmp_path, "dip", ref)
    assert r["word"] == "dips", r["reason"]
    assert r["dz_at_0.3"] == pytest.approx(-0.3 * (0.565 - 0.2), abs=1e-6)
    # a drop of 0.05 m at tau_x + 0.3 is not a dip
    write_run(tmp_path, "sag", drop=lambda tau: 0.05 / 0.365 * max(0.0, tau - 0.2))
    write_glide(tmp_path, "sag")
    r = analyse(tmp_path, "sag", ref)
    assert r["word"] == "passes" and r["dz_at_0.3"] == pytest.approx(-0.05, abs=1e-6)


def test_the_order_of_the_words(tmp_path, ref):
    # a plane that rolls 80 deg, pitches -40 deg and sinks 0.11 m is a tumble, the first that fits; without the roll a dive; without the
    # pitch a dip
    drop = lambda tau: 0.3 * max(0.0, tau - 0.2)
    write_run(tmp_path, "all", drop=drop)
    write_glide(tmp_path, "all", roll=lambda tau: 80.0, pitch=lambda tau: -35.0)
    assert analyse(tmp_path, "all", ref)["word"] == "tumbles"
    write_glide(tmp_path, "all", pitch=lambda tau: -35.0)
    assert analyse(tmp_path, "all", ref)["word"] == "dives"
    write_glide(tmp_path, "all")
    assert analyse(tmp_path, "all", ref)["word"] == "dips"


def test_undetermined_when_the_run_ends_inside_the_window(tmp_path, ref):
    write_run(tmp_path, "short", t_end_after=0.6)
    write_glide(tmp_path, "short", end_t=0.6, end_reason="last frame", run_to=0.6)          # the window runs to 0.765 s: the run ends at 0.6
    r = analyse(tmp_path, "short", ref)
    assert r["word"] == "undetermined" and "inside the window" in r["reason"]
    # no check_glide.json at all
    write_run(tmp_path, "nocg")
    r = analyse(tmp_path, "nocg", ref)
    assert r["word"] == "undetermined" and "no check_glide.json" in r["reason"] and r["crossing"]["tau_x"] == pytest.approx(TAU_X, abs=1e-9)
    # a check_glide.json made from another release
    write_run(tmp_path, "wrongfrom")
    write_glide(tmp_path, "wrongfrom", t_from=0.5)
    r = analyse(tmp_path, "wrongfrom", ref)
    assert r["word"] == "undetermined" and "t_from" in r["reason"]


def test_no_crossing(tmp_path, ref):
    write_run(tmp_path, "wide", vy_scale=0.0)                       # y_c stays at 0.82 m
    write_glide(tmp_path, "wide", end_t=1.2, end_reason="last frame")
    r = analyse(tmp_path, "wide", ref)
    assert r["word"] == "no crossing" and r["crossing"] is None and "0.820" in r["reason"]
    # a plane that crosses only after its landing did not cross: the landing at tau = 0.2, the crossing at 0.265
    write_run(tmp_path, "late")
    write_glide(tmp_path, "late", end_t=0.2, end_reason="landing")
    assert analyse(tmp_path, "late", ref)["word"] == "no crossing"
    # a short run that is not complete, without a landing, has not decided: undetermined
    write_run(tmp_path, "cut", vy_scale=0.0, t_end_after=0.3)
    write_glide(tmp_path, "cut", end_t=0.3, end_reason="last frame", run_to=0.3, complete=False)
    assert analyse(tmp_path, "cut", ref)["word"] == "undetermined"


def test_a_release_other_than_1_05(tmp_path, ref):
    write_run(tmp_path, "slow", t_r=1.65, t_end_after=1.5)
    write_glide(tmp_path, "slow", t_from=1.65)
    r = analyse(tmp_path, "slow", ref, t_r=1.65)
    assert r["word"] == "passes" and r["t_r"] == 1.65
    assert r["crossing"]["t_x"] == pytest.approx(1.65 + TAU_X, abs=1e-9) and r["crossing"]["tau_x"] == pytest.approx(TAU_X, abs=1e-9)
    assert r["release_point"] == pytest.approx(list(RELEASE), abs=1e-9)
    # read at 1.05 instead, the same run is a plane at rest: the release heading is undefined (0 deg) and the check_glide t_from refused
    r = analyse(tmp_path, "slow", ref, t_r=1.05)
    assert r["word"] == "undetermined"
    assert cr.parse_release(["slow=1.65"], ["slow", "x"]) == {"slow": 1.65}
    with pytest.raises(ValueError):
        cr.parse_release(["other=1.65"], ["slow"])


def test_a_missing_run_and_an_unreadable_one(tmp_path, ref):
    r = analyse(tmp_path, "nothere", ref)
    assert r["state"] == "missing" and r["word"] == "missing"
    os.makedirs(tmp_path / "bad")
    (tmp_path / "bad" / "sheet.csv").write_text("a,b\n1,2\n")
    r = analyse(tmp_path, "bad", ref)
    assert r["state"] == "unreadable"
    write_run(tmp_path, "nan", bad_tail=True)                       # a non-finite last row is dropped
    write_glide(tmp_path, "nan")
    assert analyse(tmp_path, "nan", ref)["word"] == "passes"


def test_the_command_line_writes_the_table_and_the_json(tmp_path, ref, capsys):
    write_run(tmp_path, "h100")
    write_glide(tmp_path, "h100")
    write_run(tmp_path, "h100_u6", t_r=1.65)
    write_glide(tmp_path, "h100_u6", t_from=1.65, pitch=lambda tau: 5.0 if tau < 0.4 else -40.0)
    refp = tmp_path / "ref.json"
    write_ref(refp)
    out, js = tmp_path / "report.md", tmp_path / "report.json"
    rc = cr.main([str(tmp_path), "--tags", "h100,h103,h100_u6", "--reference", str(refp), "--heading", "20", "--release", "h100_u6=1.65",
                  "--out", str(out), "--json", str(js)])
    assert rc == 0
    text = out.read_text(encoding="utf-8")
    assert text.strip() == capsys.readouterr().out.strip()
    rows = {r["tag"]: r for r in json.loads(js.read_text())}
    assert [rows[t]["word"] for t in ("h100", "h103", "h100_u6")] == ["passes", "missing", "dives"]
    assert "| h100 | passes |" in text and "| h103 | missing |" in text and "| h100_u6 | dives |" in text
    # the table's cells by hand: t_r 1.05, t_x 1.315, tau_x 0.265, the centre (1.47 + 1.87939 * 0.265, 0.82 + 0.68404 * 0.265, 0.835)
    assert "| h100 | 1.05 | 1.315 | 0.265 | (1.968, 1.001, 0.835) |" in text
    assert "| h100_u6 | 1.65 | 1.915 | 0.265 |" in text
    assert "run missing" in text
    with pytest.raises(SystemExit):
        cr.main([str(tmp_path), "--tags", "h100", "--reference", str(refp), "--heading", "20", "--release", "zzz=1.0"])


# the review's minors (S8 Task 4 review, fixed by the controller): the Markdown cell and the release row's tolerance
def test_a_pipe_in_the_reason_does_not_split_the_markdown_cell(tmp_path, ref):
    write_run(tmp_path, "pipe")
    write_glide(tmp_path, "pipe")
    r = analyse(tmp_path, "pipe", ref)
    assert r["word"] == "passes" and "|roll|" in r["reason"]                 # the real reason text carries the pipes
    table = cr.markdown([r], HEADING, "ref.json")
    lines = table.splitlines() if isinstance(table, str) else list(table)
    line = next(l for l in lines if l.startswith("| pipe |"))
    assert line.count("|") == 4 and "&#124;roll&#124;" in line            # tag, word, reason: four pipes, the reason's escaped


def test_a_sheet_with_no_row_near_the_release_is_undetermined(tmp_path, ref):
    write_run(tmp_path, "gap")
    write_glide(tmp_path, "gap")
    p = os.path.join(tmp_path, "gap", "sheet.csv")
    with open(p) as f:
        lines = f.read().splitlines()
    kept = [l for l in lines if l.startswith("#") or l == HEADER or not (1.0 <= float(l.split(",")[1]) <= 1.1)]
    with open(p, "w") as f:
        f.write("\n".join(kept) + "\n")
    r = analyse(tmp_path, "gap", ref)
    assert r["word"] == "undetermined" and "no row within" in r["reason"]
