"""Tests of the plane's relative wind (tool/plane/air_relwind.py): the probes, the relative velocity and the effective angle of attack against hand values on a
synthetic dump and synthetic frames (the plane moving rigidly at a known velocity and pitch through a known air), the +y probe is the left wing's, a probe with
no cell is None, and the command line. No GPU, no run: the dump and the frames are fed in place of the readers.

    uv run --project tool/plane python -m pytest tool/plane/test_air_relwind.py
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import air_relwind as ar  # noqa: E402
import check_glide as cg  # noqa: E402
import gen_teaser_scene as gts  # noqa: E402

DT = 0.005
FRAME0 = 212
CENTRE = np.array([1.0, 1.0, 1.0])            # the plane's centre of mass at FRAME0
V_PLANE = np.array([2.8, 0.0, -0.5])
PITCH = 5.0                                   # deg nose up


def rot_y(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def synthetic_dump(field, lo=(0.7, 0.7, 0.7), hi=(1.5, 1.5, 1.5), level=3, h0=0.125):
    """An AIRDUMP2 as air_dump.read_dump returns it: INTERIOR cells of one level covering the box lo..hi (whole tiles), channels u, v, w, dye, with
    (u, v, w) = field(x, y, z) at the cells' centres."""
    dx = h0 / 2 ** level
    tile = 8 * dx
    idx = np.arange(512)
    ci, cj, ck = idx // 64, (idx // 8) % 8, idx % 8
    tiles = {}
    for i in range(int(lo[0] / tile), int(math.ceil(hi[0] / tile))):
        for j in range(int(lo[1] / tile), int(math.ceil(hi[1] / tile))):
            for k in range(int(lo[2] / tile), int(math.ceil(hi[2] / tile))):
                x, y, z = (i * 8 + ci + 0.5) * dx, (j * 8 + cj + 0.5) * dx, (k * 8 + ck + 0.5) * dx
                u, v, w = field(x, y, z)
                data = np.zeros((4, 512), np.float32)
                data[0], data[1], data[2] = u, v, w
                tiles[(level, i, j, k)] = {"type": np.full(512, 2, np.uint8), "data": data}
    return {"format": 2, "h0": h0, "max_level": level, "channels": ["u", "v", "w", "dye"], "tiles": tiles}


def uniform(ux):
    return lambda x, y, z: (np.full_like(x, ux), np.zeros_like(x), np.zeros_like(x))


@pytest.fixture(scope="module")
def plane():
    rec, _ = gts.load_records()
    V, F = cg.read_obj(os.path.join(gts.ASSET, rec["obj"]))
    return rec, V, F


@pytest.fixture
def setup(tmp_path, monkeypatch, plane):
    """A run directory (the config the check reads), the loaded run, and a function that installs a dump and the plane's frames: the plane's centre of mass
    follows CENTRE + V_PLANE (n - FRAME0) dt with its nose PITCH deg up."""
    rec, V, F = plane
    run = tmp_path / "run"
    run.mkdir()
    cfg = {"simulation": {"dt": DT, "frames": 400, "gravity": [0.0, 0.0, -9.81], "save_every": 1}, "contact": {"d_hat": 1e-4},
           "materials": {"paper": {"density": 800.0, "thickness": 1e-4}},
           "bodies": [{"file": os.path.join(gts.ASSET, rec["obj"]), "material": "paper", "thickness": 5e-5, "initial_velocity": [0.0, 0.0, 0.0]}],
           "planes": [{"point": [0.0, 0.0, 0.0625], "normal": [0.0, 0.0, 1.0], "friction": 0.5}]}
    (run / "resolved_config.json").write_text(json.dumps(cfg))
    cache = cg.load_run(str(run))
    mv = cache[4]
    local = (mv / mv.sum()) @ V
    R = rot_y(-PITCH)

    def frame(_run, n):
        return (V - local) @ R.T + CENTRE + V_PLANE * (n - FRAME0) * DT, None

    def install(dump):
        monkeypatch.setattr(ar, "read_frame", frame)
        monkeypatch.setattr(ar, "read_dump", lambda path: dump)

    return str(run), cache, install


def test_a_uniform_stream_gives_the_hand_values(setup):
    """Air at rest relative to the ground but for a uniform 1.2 m/s ahead: every probe reads it; the plane's velocity is its central difference; the relative wind
    is (1.6, 0, -0.5) and the effective angle of attack the angle of that flow to the chord of a plane pitched 5 deg: atan2(-v.up, v.nose); the ground-frame angle
    is the pitch less the path's elevation; no sideslip; the tailwind is the 1.2 m/s."""
    run, cache, install = setup
    install(synthetic_dump(uniform(1.2)))
    r = ar.analyse(run, FRAME0, cache)
    assert r["com"] == pytest.approx(CENTRE, abs=1e-9) and r["v"] == pytest.approx(V_PLANE, abs=1e-9)
    assert r["pitch"] == pytest.approx(PITCH, abs=1e-6) and r["roll"] == pytest.approx(0.0, abs=1e-6)
    for key in ("u_centre", "u_centre_near", "u_tip_left", "u_tip_right", "u_nose", "u_tail", "u_far"):
        assert r[key] == pytest.approx([1.2, 0.0, 0.0], rel=1e-6, abs=1e-6), key
    assert min(r["cells"].values()) > 50
    v_rel = V_PLANE - np.array([1.2, 0.0, 0.0])
    p = math.radians(PITCH)
    nose, up = np.array([math.cos(p), 0.0, math.sin(p)]), np.array([-math.sin(p), 0.0, math.cos(p)])
    alpha = math.degrees(math.atan2(-(v_rel @ up), v_rel @ nose))
    assert alpha == pytest.approx(22.35, abs=0.01)                      # by hand: atan2(0.6376, 1.5503)
    assert r["v_rel_speed"] == pytest.approx(np.linalg.norm(v_rel), rel=1e-6) and r["alpha_eff"] == pytest.approx(alpha, abs=1e-4)
    assert r["v_rel_near_speed"] == pytest.approx(r["v_rel_speed"], rel=1e-9) and r["alpha_eff_far"] == pytest.approx(alpha, abs=1e-4)
    assert r["sideslip"] == pytest.approx(0.0, abs=1e-4)
    gamma = math.degrees(math.atan2(-0.5, 2.8))
    assert r["path_below_horizon"] == pytest.approx(-gamma, abs=1e-9) and r["alpha_ground"] == pytest.approx(PITCH - gamma, abs=1e-6)
    assert r["tailwind"] == pytest.approx(1.2, rel=1e-6) and r["height_above_axis"] == pytest.approx(0.0, abs=1e-9)
    assert r["jet_axis_u_at_x"] == pytest.approx(1.2, rel=1e-6)


def test_the_plus_y_probe_is_the_left_wing(setup, plane):
    """The tip probes sit 0.04 m outboard of the wing tips: in air whose u_x grows 2 m/s per metre of y, the +y one reads more than the -y one by about 2 x the
    0.2546 m between them, and the +y one is the LEFT wing's (plane_a4.obj's wing_left has y > 0, wing_right y < 0: the probes are named by the wing, review M5
    of S5 Task 4); the centre probe, symmetric about the plane, reads the field's value there."""
    rec, V, F = plane
    mean_y = {}
    for p in rec["panels"]:
        if p["name"] in ("wing_left", "wing_right"):
            tri = F[p["first_triangle"]:p["first_triangle"] + p["n_triangles"]]
            mean_y[p["name"]] = float(V[np.unique(tri), 1].mean())
    assert mean_y["wing_left"] > 0.03 > -0.03 > mean_y["wing_right"]
    run, cache, install = setup
    install(synthetic_dump(lambda x, y, z: (1.2 + 2.0 * (y - 1.0), np.zeros_like(x), np.zeros_like(x))))
    r = ar.analyse(run, FRAME0, cache)
    half_span = float(V[:, 1].max())
    gap = 2.0 * (half_span + ar.TIP_OUT_M)
    assert r["u_tip_left"][0] - r["u_tip_right"][0] == pytest.approx(2.0 * gap, abs=0.15)
    assert r["u_tip_left"][0] > r["u_centre"][0] > r["u_tip_right"][0]
    assert r["u_centre"][0] == pytest.approx(1.2, abs=0.03)


def test_a_probe_without_a_cell_is_none(setup):
    """A dump that stops short of the 0.20 m probe ahead of the nose has no air there: the probe and the numbers that need it are None, the rest is as before."""
    run, cache, install = setup
    install(synthetic_dump(uniform(1.2), hi=(1.25, 1.5, 1.5)))
    r = ar.analyse(run, FRAME0, cache)
    assert r["u_far"] is None and r["v_rel_far_speed"] is None and r["alpha_eff_far"] is None and r["cells"]["far"] == 0
    assert r["u_centre"] == pytest.approx([1.2, 0.0, 0.0], rel=1e-6, abs=1e-6) and r["alpha_eff"] is not None
    assert "n/a" in ar.report_line(r)


def test_the_command_line(setup, tmp_path, capsys):
    run, cache, install = setup
    install(synthetic_dump(uniform(1.2)))
    out = tmp_path / "relwind.json"
    assert ar.main([run, str(FRAME0), str(FRAME0 + 1), "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert f"frame {FRAME0} " in text and f"frame {FRAME0 + 1} " in text and "left tip" in text and "relative wind" in text
    rows = json.loads(out.read_text())
    assert [x["frame"] for x in rows] == [FRAME0, FRAME0 + 1] and rows[1]["com"][0] == pytest.approx(CENTRE[0] + 2.8 * DT, abs=1e-9)
