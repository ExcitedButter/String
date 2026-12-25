"""Tests of aero_view's command line (S4 Task 6, the carried viewer minors): --view-box and the camera file read and checked
by the parser; S5 Task 5: --follow. The viewer's binary is run on a run directory that does not exist: an argument its parser
refuses exits with status 2 and the reason, before the run is read and before any window exists (no polyscope line in the
output); an accepted one passes the parser and fails on the run directory, status 1. --follow is also run on two scratch run
directories, one that holds no surface and one whose scene cannot be rebuilt (its resolved_config.json names an asset that is
not there): the checks that follow the parser fail before the window is created. Skipped when the GUI
build's binary is absent (the preset win-release-gui-double, app/aero_view/README.md: Build); AERO_VIEW_EXE names another
binary. No GPU, no window.

    uv run --project tool/plane python -m pytest tool/plane/test_aero_view_cli.py
"""
from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
EXE = Path(os.environ.get("AERO_VIEW_EXE", str(ROOT / "build" / "win-release-gui" / "Release" / "aero_view.exe")))
pytestmark = pytest.mark.skipif(not EXE.is_file(), reason=f"no aero_view binary at {EXE} (the GUI build)")


def run_on(run_dir: Path, *args: str) -> tuple[int, str]:
    p = subprocess.run([str(EXE), str(run_dir), *args], capture_output=True, text=True, timeout=60)
    return p.returncode, p.stdout + p.stderr


def run(tmp_path: Path, *args: str) -> tuple[int, str]:
    return run_on(tmp_path / "no_such_run", *args)


def refused(tmp_path: Path, *args: str) -> str:
    code, out = run(tmp_path, *args)
    assert code == 2, out
    assert "usage: aero_view" in out and "[polyscope]" not in out and "no_such_run" not in out
    return out


def accepted(tmp_path: Path, *args: str) -> None:
    code, out = run(tmp_path, *args)
    assert code == 1, out                                  # the parser passed; the run directory does not exist
    assert "not a directory" in out and "usage: aero_view" not in out and "[polyscope]" not in out


@pytest.mark.parametrize("box, reason", [
    ("0,0,0,1,1", "6 comma-separated numbers expected"),
    ("0,0,0,1,1,1,2", "6 comma-separated numbers expected"),
    ("0,0,0,1,1,x", "is not a number"),
    ("1,0,0,0,1,1", "xmin < xmax, ymin < ymax and zmin < zmax expected"),
    ("0,1,0,1,1,1", "xmin < xmax, ymin < ymax and zmin < zmax expected"),
    ("0,0,0,1,1,nan", "is not a number"),
])
def test_view_box_refused(tmp_path, box, reason):
    out = refused(tmp_path, "--view-box", box)
    assert "--view-box" in out and reason in out


def test_view_box_accepted(tmp_path):
    accepted(tmp_path, "--view-box", "0.45,0.6,0.05,2.15,1.4,1.15")
    accepted(tmp_path, "--view-box", "0,0,0,1,1,1", "--camera", "three_quarter", "--view-box", "-1,-1,-1,0,0,0")   # the last wins


def test_follow_accepted(tmp_path):
    accepted(tmp_path, "--follow", "plane")
    accepted(tmp_path, "--follow", "plane", "--camera", "side", "--view-box", "0.2,0.5,0,1.9,2.1,1.5", "--frames", "0:481:4")
    accepted(tmp_path, "--camera", "three_quarter", "--follow", "plane", "--follow", "plane")   # repeated: the same


@pytest.mark.parametrize("value", ["dryer", "arm", "Plane", "plane2", "plane,dryer", ""])
def test_follow_refused(tmp_path, value):
    out = refused(tmp_path, "--follow", value)
    assert f"--follow: plane expected, got '{value}'" in out


def test_follow_needs_a_value(tmp_path):
    out = refused(tmp_path, "--follow")
    assert "--follow: a value expected" in out


def test_follow_in_the_usage(tmp_path):
    assert "[--follow plane]" in refused(tmp_path, "--follow", "nothing")


def scratch_run_without_surface(tmp_path: Path) -> Path:
    """A run directory the loader accepts and the viewer cannot draw: the time step and one (empty) dump file, no surface."""
    d = tmp_path / "dump_only_run"
    d.mkdir()
    (d / "resolved_config.json").write_text('{"simulation": {"dt": 0.005}}', encoding="utf-8")
    (d / "fluid0000.airdump").write_bytes(b"")
    return d


def test_follow_refuses_a_run_without_a_shell(tmp_path):
    code, out = run_on(scratch_run_without_surface(tmp_path), "--follow", "plane")
    assert code == 1, out
    assert "--follow plane: the run has no shell" in out and "[polyscope]" not in out and "usage: aero_view" not in out


def test_without_follow_the_shell_check_is_not_made(tmp_path):
    # the same run without --follow is not asked for a shell: it passes that check and stops at the next one, the empty dump
    # (read for the colour range before any window exists). (The camera arithmetic itself needs a window and has no test here.)
    code, out = run_on(scratch_run_without_surface(tmp_path))
    assert code == 1, out
    assert "the run has no shell" not in out and "--follow" not in out      # (the run directory's name holds the test's, "follow" among it)
    assert "shorter than a dump's header" in out and "[polyscope]" not in out


def scratch_run_with_a_missing_asset(tmp_path: Path) -> Path:
    """A run directory whose surface the loader reads and whose scene it cannot rebuild: resolved_config.json names the plane's mesh,
    which is not there (the assets of a worktree that is gone), so the surface cannot be told into the plane and the colliders and
    all of it would be taken for the shell."""
    from test_check_tools import write_bgeo     # the tool tests' bgeo writer
    d = tmp_path / "moved_assets_run"
    d.mkdir()
    cfg = {"simulation": {"dt": 0.005, "frames": 1, "gravity": [0.0, 0.0, -9.81]},
           "materials": {"paper": {"model": "cloth_stvk", "mu_mem": 1.3e5, "nu": 0.3, "density": 800.0, "thickness": 1e-4,
                                    "k_bend": 1.6e-4}},
           "bodies": [{"name": "plane", "type": "cloth", "file": "aero/no_such_plane.obj", "material": "paper",
                       "thickness": 1e-4, "friction": 0.3}]}
    (d / "resolved_config.json").write_text(json.dumps(cfg), encoding="utf-8")
    write_bgeo(d / "surface_0.bgeo", [[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2]])
    return d


def test_follow_refuses_a_run_whose_scene_cannot_be_rebuilt(tmp_path):
    # without the scene the colliders cannot be told from the bodies, the whole surface would be the shell and the camera would follow
    # the mean of every point: refused before the window, with the reason (the run is not asked for a shell without --follow, and goes
    # on to open a window, so only the refusal is run here)
    code, out = run_on(scratch_run_with_a_missing_asset(tmp_path), "--follow", "plane")
    assert code == 1, out
    assert "--follow plane: the scene could not be rebuilt" in out and "the plane cannot be told from the colliders" in out
    assert "no_such_plane.obj" in out and "[polyscope]" not in out and "usage: aero_view" not in out


def write(tmp_path: Path, name: str, text: str) -> str:
    p = tmp_path / name
    p.write_text(text, encoding="utf-8")
    return str(p)


VIEW = [1.0, 0, 0, -2.0, 0, 0, 1, -1.0, 0, -1, 0, -3.0, 0, 0, 0, 1]   # 16 numbers, row-major, as polyscope writes viewMat


@pytest.mark.parametrize("text, reason", [
    (None, "cannot open"),
    ("not json", "not JSON"),
    ("[1, 2, 3]", "a JSON object expected"),
    ('{"position": [2, -1.852, 1]}', "neither polyscope's view (viewMat, fov) nor position and target"),
    ('{"position": [2, -1.852], "target": [2, 1, 1]}', "position needs 3 numbers"),
    ('{"position": [2, -1.852, "a"], "target": [2, 1, 1]}', "position is not a number"),
    ('{"position": [2, 1, 1], "target": [2, 1, 1]}', "position and target coincide"),
    ('{"position": [2, -1.852, 1], "target": [2, 1, 1], "up": [0, 1, 0]}', "up is zero or along the view direction"),
    ('{"position": [2, -1.852, 1], "target": [2, 1, 1], "up": [0, 0, 0]}', "up is zero or along the view direction"),
    ('{"position": [2, -1.852, 1], "target": [2, 1, 1], "fov": 180}', "fov must lie between 0 and 180 degrees"),
    ('{"viewMat": [1, 0, 0, 0], "fov": 45}', "viewMat needs 16 numbers"),
    (json.dumps({"viewMat": VIEW, "fov": 45, "nearClipRatio": 0}), "nearClipRatio must be > 0"),
])
def test_camera_file_refused_at_parse_time(tmp_path, text, reason):
    path = str(tmp_path / "missing.json") if text is None else write(tmp_path, "camera.json", text)
    out = refused(tmp_path, "--camera", path)
    assert f"--camera {path}: " in out and reason in out


def test_camera_accepted(tmp_path):
    accepted(tmp_path, "--camera", "side")
    accepted(tmp_path, "--camera", "three_quarter")
    accepted(tmp_path, "--camera", write(tmp_path, "pt.json", '{"position": [2.0, -1.852, 1.0], "target": [2.0, 1.0, 1.0]}'))
    accepted(tmp_path, "--camera", write(tmp_path, "full.json", '{"position": [2, -1.852, 1], "target": [2, 1, 1], "up": [0, 0, 1], '
                                                                 '"fov": 30}'))
    polyscope_view = {"farClipRatio": 20.0, "fov": 45.0, "nearClipRatio": 0.005, "projectionMode": "Perspective",
                      "viewMat": VIEW, "windowHeight": 1080, "windowWidth": 1920}   # the panel's "save camera" writes this
    accepted(tmp_path, "--camera", write(tmp_path, "view.json", json.dumps(polyscope_view)))
