"""Tests of the run guard (tool/plane/run_guard.py: the stop rules of a running aero_run, S5 Task 2 cleaned for reuse) on synthetic run
directories -- the ledger, sheet and stats CSVs, the console log, the frames, run.txt -- with no GPU and no process stopped: pockets,
non-finite values, a penetration report, the centre-of-mass speed, and the air box read from the run's config (the 4 m launch box
and a 6 m one: the centre, a vertex, the nose estimate); the poll loop's exits; the wrapper's syntax.

    uv run --project tool/plane python -m pytest tool/plane/test_run_guard.py
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_glide as cg  # noqa: E402
import run_guard as rg  # noqa: E402

PLANE_OBJ = os.path.join(HERE, "..", "..", "asset", "aero", "plane_a4.obj")
LEDGER_HEAD = "step,t,h,n_pockets"
SHEET_HEAD = "step,t,h,x_c,y_c,z_c,vx_c,vy_c,vz_c,speed_max,finite"


def air_cfg(tiles):
    return {"scene": {"coarse_level": 1, "fine_level": 5,
                      "box": {"domain_tiles": [tiles, 2, 2], "band_cells": 2, "boundary": {"x+": "open", "z-": "neumann"}}}}


def make_run(tmp_path, tiles=4, name="run"):
    run = tmp_path / name
    run.mkdir()
    cfg = {"bodies": [{"file": os.path.abspath(PLANE_OBJ)}], "air": air_cfg(tiles)}
    (run / "resolved_config.json").write_text(json.dumps(cfg))
    return run


def write_ledger(run, pockets, h=1e-4):
    rows = [LEDGER_HEAD] + [f"{k},{k * h},{h},{p}" for k, p in enumerate(pockets)]
    (run / "ledger.csv").write_text("\n".join(rows) + "\n")


def write_sheet(run, centres, v=(2.8, 0.0, 0.0)):
    rows = [SHEET_HEAD] + [f"{k},{1e-4 * k},1e-4,{c[0]},{c[1]},{c[2]},{v[0]},{v[1]},{v[2]},{max(map(abs, v))},1"
                           for k, c in enumerate(centres)]
    (run / "sheet.csv").write_text("\n".join(rows) + "\n")


def fake_frames(monkeypatch, nose_x, n=None):
    """The plane's frames: its OBJ's vertices moved along +x so that the largest x is nose_x[k] at frame k."""
    V, _ = cg.read_obj(PLANE_OBJ)
    frames = [V + np.array([nx - V[:, 0].max(), 0.0, 0.0]) for nx in nose_x]
    monkeypatch.setattr(rg, "run_frames", lambda d: list(range(len(frames))))
    monkeypatch.setattr(rg, "read_frame", lambda d, k: (frames[k], None))


def test_tail_reads_only_complete_rows(tmp_path):
    p = tmp_path / "a.csv"
    p.write_text("# a comment\na,b\n1,2\n3,4\n5")
    t = rg.Tail(str(p))
    assert t.rows() == [[1.0, 2.0], [3.0, 4.0]]
    with open(p, "a") as f:
        f.write(",6\nnan,x\n7,-nan(ind)\n8\n")
    assert t.rows() == [[5.0, 6.0], None, None, None]       # a value that is not a number, MSVC's NaN, a short row: None
    assert rg.Tail(str(tmp_path / "missing.csv")).rows() == []


def test_pockets_on_100_consecutive_steps(tmp_path):
    run = make_run(tmp_path)
    write_ledger(run, [6] * 99)
    g = rg.Guard(str(run))
    assert g.poll() == [] and g.st["best_p"] == 99
    write_ledger(run, [6] * 99 + [0] + [6] * 99)               # a step with no pockets breaks the run
    g = rg.Guard(str(run))
    assert g.poll() == [] and g.st["best_p"] == 99 and g.st["pockets_max"] == 6
    write_ledger(run, [5] * 200)                               # 5 is not more than 5
    assert rg.Guard(str(run)).poll() == []
    write_ledger(run, [0] * 10 + [6] * 100)
    fired = rg.Guard(str(run)).poll()
    assert len(fired) == 1 and "n_pockets > 5 on 100 consecutive steps" in fired[0]


def test_values_that_are_not_finite(tmp_path):
    run = make_run(tmp_path)
    (run / "ledger.csv").write_text(LEDGER_HEAD + "\n0,0,1e-4,0\n1,1e-4,1e-4,-nan(ind)\n")
    fired = rg.Guard(str(run)).poll()
    assert len(fired) == 1 and "not finite" in fired[0] and "ledger row 2" in fired[0]
    run = make_run(tmp_path, name="sheet")
    (run / "sheet.csv").write_text(SHEET_HEAD + "\n0,0,0,1,1,1,0,0,0,0,1\n1,1e-4,1e-4,nan,1,1,0,0,0,0,1\n")
    assert "sheet row" in rg.Guard(str(run)).poll()[0]
    run = make_run(tmp_path, name="stats")
    (run / "stats.csv").write_text("frame,energy\n0,1.0\n1,inf\n")
    assert "stats row" in rg.Guard(str(run)).poll()[0]
    run = make_run(tmp_path, name="frame")
    V, _ = cg.read_obj(PLANE_OBJ)
    bad = V.copy()
    bad[3, 1] = np.nan
    from_monkey = pytest.MonkeyPatch()
    try:
        from_monkey.setattr(rg, "run_frames", lambda d: [0])
        from_monkey.setattr(rg, "read_frame", lambda d, k: (bad, None))
        assert "frame 0" in rg.Guard(str(run)).poll()[0]
    finally:
        from_monkey.undo()


def test_a_penetration_report_in_the_log(tmp_path):
    run = make_run(tmp_path)
    (run / "aero_run.log").write_text("[info] frame 10 t 0.05 steps 51\n[warning] frame 11: 3 pairs violate the minimum separation\n")
    fired = rg.Guard(str(run)).poll()
    assert len(fired) == 1 and "penetration report" in fired[0]
    run = make_run(tmp_path, name="clean")
    (run / "aero_run.log").write_text("[info] frame 10 t 0.05 steps 51\n[error] some other error\n")
    g = rg.Guard(str(run))
    assert g.poll() == [] and g.st["errors"] == 1


def test_the_centre_of_mass_speed(tmp_path):
    run = make_run(tmp_path)
    write_sheet(run, [(1.0, 1.0, 1.0), (1.1, 1.0, 1.0)], v=(5.0, 0.0, 6.2))        # 7.96 m/s
    assert rg.Guard(str(run)).poll() == []
    write_sheet(run, [(1.0, 1.0, 1.0), (1.1, 1.0, 1.0)], v=(5.0, 0.0, 6.5))        # 8.20 m/s
    fired = rg.Guard(str(run)).poll()
    assert len(fired) == 1 and "|v_com| 8.2" in fired[0]


# ------------------------------------------------------------------------------------------- the air box, read from the run
def box_case(tmp_path, monkeypatch, centre, tiles=4, nose=(1.12,), box_x_end=None, name="box"):
    """A run whose sheet.csv starts at (1, 1, 1) (the initial state, step -1) and whose last row is `centre`, with frames whose nose is
    at x = nose[k] (frame 0's: 0.12 m ahead of the first centre); the guard's reasons."""
    run = make_run(tmp_path, tiles, name)
    write_sheet(run, [(1.0, 1.0, 1.0), centre])
    fake_frames(monkeypatch, list(nose))
    return rg.Guard(str(run), box_x_end).poll()


def test_the_centre_leaves_the_box(tmp_path, monkeypatch):
    """The 4 m launch box: the centre beyond x = 3.9 m, within 0.1 m of a y side, above z = 1.9 m has left it; low z is the floor's."""
    n = [0]

    def case(centre, **kw):
        n[0] += 1
        return box_case(tmp_path, monkeypatch, centre, name=f"c{n[0]}", **kw)

    assert case((3.80, 1.0, 1.0)) == []                        # the nose estimate 3.92 m is under the vertex limit 3.9297 m
    assert case((1.0, 1.89, 1.0)) == [] and case((1.0, 0.11, 1.0)) == [] and case((1.0, 1.0, 0.05)) == []
    assert case((1.0, 1.0, 1.89)) == []
    for centre in ((1.0, 1.95, 1.0), (1.0, 0.05, 1.0), (1.0, 1.0, 1.95), (0.05, 1.0, 1.0)):
        fired = case(centre)
        assert len(fired) == 1 and "left the air box" in fired[0], centre
    fired = case((3.95, 1.0, 1.0))
    assert any("left the air box" in f for f in fired) and any("the nose, estimated" in f for f in fired)


def test_the_nose_and_the_vertex_limit(tmp_path, monkeypatch):
    """The air refuses a sheet whose band reaches the open layer: a vertex beyond end - 0.0625 - 0.0078 = 3.9297 m is out; the nose,
    estimated from the centre and frame 0's offset (0.12 m) at every coupled step, is out when that estimate passes the limit."""
    assert box_case(tmp_path, monkeypatch, (3.80, 1.0, 1.0), nose=(1.12,), name="a") == []         # 3.92 is under 3.9297
    fired = box_case(tmp_path, monkeypatch, (3.81, 1.0, 1.0), nose=(1.12,), name="b")             # 3.93 is over it
    assert len(fired) == 1 and "the nose, estimated at x = 3.9300" in fired[0] and "3.9297" in fired[0]
    fired = box_case(tmp_path, monkeypatch, (1.5, 1.0, 1.0), nose=(1.12, 3.95), name="c")         # a vertex in a frame
    assert len(fired) == 1 and "a vertex at x = 3.9500" in fired[0]
    assert box_case(tmp_path, monkeypatch, (1.5, 1.0, 1.0), nose=(1.12, 3.92), name="d") == []


def test_a_longer_box_and_the_override(tmp_path, monkeypatch):
    """The same centre and nose that stop a run in the 4 m box are inside a 6 m box, and the config's end can be overridden."""
    c = (3.95, 1.0, 1.0)
    assert box_case(tmp_path, monkeypatch, c, tiles=6, name="six") == []
    assert box_case(tmp_path, monkeypatch, c, tiles=4, box_x_end=6.0, name="over") == []
    assert box_case(tmp_path, monkeypatch, c, tiles=4, name="four") != []
    assert box_case(tmp_path, monkeypatch, (5.80, 1.0, 1.0), tiles=6, name="end0") == []
    fired = box_case(tmp_path, monkeypatch, (5.82, 1.0, 1.0), tiles=6, name="end")
    assert len(fired) == 1 and "the nose, estimated at x = 5.9400" in fired[0] and "5.9297" in fired[0]
    g = rg.Guard(str(make_run(tmp_path, 4, "g")), box_x_end=6.0)
    g.poll()
    assert g.limits["x_end"] == 6.0 and g.domain[0] == 6.0 and g.domain[1:] == [2.0, 2.0] and g.n_plane == len(cg.read_obj(PLANE_OBJ)[0])


def test_the_config_may_come_late(tmp_path):
    run = tmp_path / "late"
    run.mkdir()
    write_sheet(run, [(1.0, 1.0, 1.0), (3.95, 1.0, 1.0)])
    g = rg.Guard(str(run))
    assert g.poll() == [] and g.limits is None                  # no config yet: no box rule
    (run / "resolved_config.json").write_text(json.dumps({"bodies": [{"file": os.path.abspath(PLANE_OBJ)}], "air": air_cfg(4)}))
    assert "left the air box" in g.poll()[0] and g.limits["x_end"] == 4.0


# ------------------------------------------------------------------------------------------- the loop, and the wrapper
def test_main_ends_with_the_run(tmp_path):
    run = make_run(tmp_path)
    write_ledger(run, [0, 0])
    (run / "run.txt").write_text("command: x\nstart: y\nend: z\nexit: 0\nwall_s: 5\n")
    assert rg.main([str(run), "--poll", "0.01"]) == 0
    log = (run / "guard.log").read_text()
    assert "the run has ended" in log and "status" in log and not (run / "guard_stop.txt").exists()


def test_main_stops_the_run_for_a_rule(tmp_path, monkeypatch):
    run = tmp_path / "output" / "s5" / "launch" / "E9"
    run.mkdir(parents=True)
    (run / "resolved_config.json").write_text(json.dumps({"bodies": [{"file": os.path.abspath(PLANE_OBJ)}], "air": air_cfg(4)}))
    write_ledger(run, [0] * 10 + [9] * 100)
    seen = []
    monkeypatch.setattr(rg, "stop_process", lambda pattern: seen.append(pattern) or ["4242"])
    assert rg.main([str(run), "--poll", "0.01"]) == 3
    assert seen == ["s5/launch/E9"]                             # the aero_run of this run only
    text = (run / "guard_stop.txt").read_text()
    assert "stopped by the guard: n_pockets > 5 on 100 consecutive steps" in text and "pids ['4242']" in text
    assert "STOP:" in (run / "guard.log").read_text()


def _git_for_windows_bash():
    """Git for Windows' bin/bash.exe (the project's shell: every command runs from the repository root in Git Bash), found from the git on
    the PATH (<root>/cmd/git.exe from PowerShell, <root>/mingw64/bin/git.exe from Git Bash: up to <root>), from EXEPATH, and in the usual
    places. bin/bash.exe, not usr/bin/bash.exe: started from PowerShell the latter has no /usr/bin on its PATH (no dirname, no cut)."""
    roots = []
    git = shutil.which("git")
    if git:
        d = os.path.dirname(os.path.realpath(git))
        for _ in range(3):
            roots.append(d)
            d = os.path.dirname(d)
    for var in ("EXEPATH", "GIT_INSTALL_ROOT"):
        if os.environ.get(var):
            roots.append(os.environ[var])
    for var in ("ProgramFiles", "ProgramW6432", "ProgramFiles(x86)"):
        if os.environ.get(var):
            roots.append(os.path.join(os.environ[var], "Git"))
    if os.environ.get("LOCALAPPDATA"):
        roots.append(os.path.join(os.environ["LOCALAPPDATA"], "Programs", "Git"))
    for root in roots:
        p = os.path.join(root, "bin", "bash.exe")
        if os.path.isfile(p):
            return p
    return None


def find_bash():
    """A bash that can read a script by its path, or None. Not shutil.which("bash") on Windows: from PowerShell that is the WSL stub
    (.../WindowsApps/bash.exe), which cannot open a Windows path (rc 127, "No such file or directory"), so Git for Windows' own is looked for
    first; a bash found on the PATH is taken there only if it is not a WSL launcher (an MSYS2 or Cygwin one is fine)."""
    found = shutil.which("bash")
    if os.name != "nt":
        return found
    bash = _git_for_windows_bash()
    if bash is None and found and not any(w in found.lower() for w in ("windowsapps", "system32")):
        bash = found
    return bash


BASH = find_bash()
NO_BASH = "no bash that reads a script by its path (on Windows: Git for Windows' bin/bash.exe; the WSL stub in WindowsApps cannot)"


@pytest.mark.skipif(BASH is None, reason=NO_BASH)
def test_find_bash_is_not_the_wsl_stub():
    assert os.path.isfile(BASH)
    assert "windowsapps" not in BASH.lower() and "system32" not in BASH.lower(), BASH


@pytest.mark.skipif(BASH is None, reason=NO_BASH)
def test_the_wrapper_parses_and_wants_its_arguments():
    path = os.path.join(HERE, "run_guarded.sh")
    r = subprocess.run([BASH, "-n", path], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    text = open(path).read()
    for said in ("run_guard.py", "--check", "run.txt", "gpu.csv", "guard_stop.txt", "AERO_RUN", "--no-wait", "--wait-max"):
        assert said in text, said
    r = subprocess.run([BASH, path], capture_output=True, text=True)
    assert r.returncode != 0 and "usage" in r.stderr
