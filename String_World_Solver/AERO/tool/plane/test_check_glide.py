"""Tests of the glide check (tool/plane/check_glide.py): the attitude and the fit, the lumped masses with the nose clip against hand
values, the flight and Ruling 3's verdict on synthetic paths (a glider, a ballistic tumbler, a pitch that leaves its band, a
plane that climbs, one that leaves the air box), the air's force from a path, and a whole run (the plane's OBJ moved along a
prescribed path, written as a resolved config and fed through the bgeo reader's place) from the config to the exit status. No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_check_glide.py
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
import check_glide as cg  # noqa: E402
import check_teaser as ctz  # noqa: E402
import gen_teaser_scene as gts  # noqa: E402

DT = 0.005
G = np.array([0.0, 0.0, -9.81])
BOX4 = dict(box_x=3.9, box_vertex_x=3.9296875)       # the launch scenes' 4 m box (box_x_limits of its config)


def rot_y(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def air_cfg(tiles, coarse=1, fine=5, band=2, x_plus="open"):
    """The air section of a resolved config as the launch scenes have it (src/air/README.md's box scene), `tiles` m long."""
    return {"air": {"scene": {"coarse_level": coarse, "fine_level": fine,
                              "box": {"domain_tiles": [tiles, 2, 2], "band_cells": band,
                                      "boundary": {"x-": "open", "x+": x_plus, "y-": "open", "y+": "open", "z-": "neumann",
                                                   "z+": "open"}}}}}


def rot_x(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


def rot_z(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


# ------------------------------------------------------------------------------------------- geometry
def test_attitude_is_check_teasers_and_reads_the_angles():
    """pitch = the nose's elevation (+ up: a rotation about y by -p), yaw = its heading from +x toward +y, roll = the bank; the
    same numbers as check_teaser.attitude for any rotation."""
    assert cg.attitude(np.eye(3)) == (0.0, 0.0, 0.0)
    pitch, yaw, roll = cg.attitude(rot_y(-12.0))
    assert (pitch, yaw, roll) == pytest.approx((12.0, 0.0, 0.0), abs=1e-12)
    assert cg.attitude(rot_z(30.0))[1] == pytest.approx(30.0)
    assert cg.attitude(rot_x(25.0))[2] == pytest.approx(25.0)
    rng = np.random.default_rng(3)
    for _ in range(5):
        a, b, c = rng.uniform(-80, 80, 3)
        R = rot_z(2 * a) @ rot_y(b) @ rot_x(2 * c)
        assert cg.attitude(R) == pytest.approx(ctz.attitude(R), abs=1e-12)


def test_kabsch_recovers_a_rigid_motion():
    rng = np.random.default_rng(1)
    X0 = rng.normal(size=(40, 3))
    R0 = rot_z(40.0) @ rot_y(-15.0) @ rot_x(10.0)
    X = X0 @ R0.T + np.array([1.0, 2.0, 3.0])
    R, c0, c = cg.kabsch(X0, X)
    assert np.abs(R - R0).max() < 1e-12 and np.abs(R @ (X0[3] - c0) + c - X[3]).max() < 1e-12


def test_lumped_masses_with_the_clip_against_hand_values():
    """The C++ test's body (test_scene_build 8): three triangles of areas 1, 1, 2 with sigma_s 0.08 and mass_scale [[0, 1, 4],
    [2, 1, 0.25]]: vertex masses 0.32/3, 0.4/3, 0.04, 0.44/3, 0.04/3 kg, total 0.44 kg, centre of mass (9/11, 17/33, 0)."""
    V = np.array([[0, 0, 0], [2, 0, 0], [2, 1, 0], [0, 1, 0], [1, 3, 0]], float)
    F = np.array([[0, 1, 3], [1, 2, 3], [3, 2, 4]])
    m = cg.lumped_masses(V, F, 0.08 * np.array([4.0, 1.0, 0.25]))
    assert m == pytest.approx([0.32 / 3, 0.4 / 3, 0.04, 0.44 / 3, 0.04 / 3], rel=1e-12)
    assert m.sum() == pytest.approx(0.44, rel=1e-12)
    assert (m[:, None] * V).sum(0) / m.sum() == pytest.approx([9 / 11, 17 / 33, 0.0], abs=1e-12)


def path(v, T=1.5, z0=1.0, x0=1.0, accel_z=0.0):
    t = np.arange(0.0, T + 1e-9, DT)
    com = np.column_stack([x0 + v[0] * t, 1.0 + v[1] * t, z0 + v[2] * t + 0.5 * accel_z * t ** 2])
    return t, com


# ------------------------------------------------------------------------------------------- the flight and the verdict
def test_a_glider_passes():
    """2.8 m/s forward at 0.7 m/s down (a glide ratio of 4), the pitch constant at 5 deg: it leaves the box at x = 3.9 m after
    1.036 s with 2.9 m covered for 0.725 m lost: ratio 4.0, the pitch held for the whole flight."""
    t, com = path([2.8, 0.0, -0.7])
    out = cg.analyse_flight(t, com, np.full(len(t), 5.0), com[:, 2] - 0.0625 - 0.03, 1e-4, box_x=BOX4["box_x"])
    assert out["end_reason"] == "box" and out["end_t"] == pytest.approx(1.04, abs=DT)
    assert out["horizontal_m"] == pytest.approx(2.9, abs=0.03) and out["glide_ratio"] == pytest.approx(4.0, abs=0.05)
    assert out["pitch_hold_s"] == pytest.approx(out["flight_s"]) and out["pitch_exit_t"] is None
    assert out["glide_ratio_ok"] and out["pitch_in_band"] and out["flight_ok"] and out["verdict"] == "PASS"
    assert out["pitch_hold_ok"] and out["verdict_letter"] == "PASS"


def test_a_ballistic_plane_tumbles_and_fails():
    """The plane of S4: forward 2.8 m/s, up 0.24 m/s, no lift, tumbling at 300 deg/s: it lands after 0.45 s with a glide ratio
    near 1.3 and the pitch outside its band after 0.1 s: both criteria fail, the flight ends by the landing."""
    t, com = path([2.8, 0.0, 0.244], accel_z=-9.81)
    out = cg.analyse_flight(t, com, 5.0 - 300.0 * t, com[:, 2] - 0.0625 - 0.03, 1e-4)
    assert out["end_reason"] == "landing" and 0.4 < out["end_t"] < 0.5
    assert out["glide_ratio"] < 1.5 and not out["glide_ratio_ok"]
    assert out["pitch_exit_t"] == pytest.approx(0.105) and out["pitch_hold_s"] == pytest.approx(0.1)   # 300 deg/s: 30 deg at 0.1 s
    assert not out["pitch_hold_ok"] and not out["pitch_in_band"] and out["verdict"] == "FAIL" and out["verdict_letter"] == "FAIL"


def test_the_pitch_band_decides_alone():
    """A good glide ratio does not save a pitch that leaves +-30 deg of the release attitude during the flight (it leaves the band at
    0.8 s). A flight that ends by a landing is judged on the whole of it: inside the band to the landing at 0.9 s is the amended
    PASS (0.9 s is the least flight) though the letter, 1 s of pitch held, is FAIL; a landing at 0.8 s is FAIL both ways; one at
    1.0 s PASS both ways."""
    t, com = path([2.8, 0.0, -0.2])
    out = cg.analyse_flight(t, com, np.where(t < 0.8, 5.0, 40.0), np.full(len(t), 1.0), 1e-4)
    assert out["glide_ratio_ok"] and out["pitch_exit_t"] == pytest.approx(0.8) and out["pitch_hold_s"] == pytest.approx(0.795)
    assert out["verdict"] == "FAIL" and not out["pitch_in_band"] and out["pitch_at_exit_deg"] == 40.0
    flat = np.full(len(t), 5.0)
    for landing, verdict, letter in ((0.8, "FAIL", "FAIL"), (0.9, "PASS", "FAIL"), (1.0, "PASS", "PASS")):
        out = cg.analyse_flight(t, com, flat, np.where(t < landing, 1.0, 0.0), 1e-4)
        assert out["end_reason"] == "landing" and out["flight_s"] == pytest.approx(landing)
        assert (out["verdict"], out["verdict_letter"]) == (verdict, letter), landing
    # the pitch leaves the band late, after the 1 s of the letter but before the landing at 1.4 s: the letter passes it, the whole flight does not
    t2, com2 = path([1.5, 0.0, -0.2])                  # slow enough that the box does not end it first
    late = cg.analyse_flight(t2, com2, np.where(t2 < 1.2, 5.0, 40.0), np.where(t2 < 1.4, 1.0, 0.0), 1e-4)
    assert late["verdict_letter"] == "PASS" and late["verdict"] == "FAIL" and late["end_reason"] == "landing"


def test_a_plane_that_does_not_sink_has_no_finite_ratio():
    """Climbing or level, no height lost: the ratio is not a number (None, no_height_lost), and passes the ratio test."""
    t, com = path([2.0, 0.0, 0.1], T=1.2)
    out = cg.analyse_flight(t, com, np.full(len(t), 5.0), np.full(len(t), 1.0), 1e-4)
    assert out["glide_ratio"] is None and out["no_height_lost"] and out["glide_ratio_ok"] and out["verdict"] == "PASS"
    json.dumps(out)       # JSON-safe: no infinity
    t, com = path([0.0, 0.0, 0.0], T=0.5)
    still = cg.analyse_flight(t, com, np.zeros(len(t)), np.full(len(t), 1.0), 1e-4)
    assert still["glide_ratio"] == 0.0 and still["no_height_lost"] and not still["glide_ratio_ok"] and still["verdict"] == "FAIL"


def test_the_box_exit_by_the_nose():
    """The air box ends at x = 4 m, its open layer at 3.9375 m: a vertex beyond the vertex limit (3.9297 m) ends the flight before the
    centre reaches its own (3.9 m)."""
    t, com = path([2.8, 0.0, -0.5], T=1.2)
    out = cg.analyse_flight(t, com, np.full(len(t), 5.0), np.full(len(t), 1.0), 1e-4, com[:, 0] + 0.155, **BOX4)
    assert out["end_reason"] == "box" and com[out["end_frame"], 0] == pytest.approx(BOX4["box_vertex_x"] - 0.155, abs=0.02)
    assert com[out["end_frame"], 0] < BOX4["box_x"]


def test_the_rulings_numbers():
    """Ruling 3 as amended (2026-10-08): glide ratio >= 3, the pitch within +-30 deg of the release attitude over the whole flight,
    the flight at least 0.9 s; the letter's 1 s kept; the box ends at 4 m."""
    assert (cg.RATIO_MIN, cg.PITCH_BAND_DEG, cg.HOLD_S, cg.FLIGHT_MIN_S) == (3.0, 30.0, 1.0, 0.9)
    assert (cg.TILE_M, cg.CELL0_M, cg.CENTRE_MARGIN_M) == (1.0, 0.125, 0.1)       # the box itself is read from the run (box_x_limits)
    for vz, verdict in ((-0.95, "FAIL"), (-0.9, "PASS")):      # ratio 2.95 against 3.0 fails, 3.11 passes
        t, com = path([2.8, 0.0, vz], T=1.04)
        out = cg.analyse_flight(t, com, np.full(len(t), 5.0), np.full(len(t), 1.0), 1e-4)
        assert out["verdict"] == verdict, vz


def test_the_air_force_from_a_path():
    """m (a - g): zero for a free fall, +0.5 m g vertical for a plane that falls at 0.5 g, and the drag along the velocity for
    a plane slowing down."""
    t = np.arange(0.0, 1.0 + 1e-9, DT)
    m = 5e-3
    one = np.ones_like(t)
    fall = np.column_stack([1.0 + 2.8 * t, one, 1.0 - 0.5 * 9.81 * t ** 2])
    for w in cg.air_force_windows(t, fall, m, G, 1.0):
        assert np.abs(w["F_N"]).max() < 1e-12 and abs(w["lift_over_weight"]) < 1e-9
    held = np.column_stack([1.0 + 2.8 * t, one, 1.0 - 0.5 * 0.5 * 9.81 * t ** 2])
    ws = cg.air_force_windows(t, held, m, G, 1.0)
    assert len(ws) == 10 and all(w["lift_over_weight"] == pytest.approx(0.5, abs=1e-9) for w in ws)
    slow = np.column_stack([1.0 + 2.8 * t - 0.5 * 0.4 * t ** 2, one, 1.0 - 0.5 * 9.81 * t ** 2])
    for w in cg.air_force_windows(t, slow, m, G, 1.0):
        assert w["F_N"][0] == pytest.approx(-m * 0.4, rel=1e-6) and w["F_along_v_N"] < 0


# ------------------------------------------------------------------------------------------- a whole run
@pytest.fixture(scope="module")
def records():
    plane, _ = gts.load_records()
    V, F = cg.read_obj(os.path.join(gts.ASSET, plane["obj"]))
    return plane, V, F


def make_run(tmp_path, monkeypatch, records, t, com, pitch, clip_grams=0.0, name="run", tiles=4, log=None, planned=None,
             release_time=None):
    """A run directory for the check: a resolved config (the plane's OBJ, its material, the clip's mass_scale, the floor) and
    frames read from the plane's OBJ moved rigidly so that its centre of mass (with the clip) follows `com` and its nose
    `pitch` deg above the horizon -- fed to the check where the bgeo reader would be. The config has the teaser's air box,
    `tiles` m long (None: no air section); `log` is the console log's text; `planned` the config's frames (default: all).
    `release_time` makes it a staged run (S5 Task 4): the plane's body has a held region released then and no initial velocity."""
    plane, V, F = records
    ranges = gts.nose_clip(plane, clip_grams)["ranges"] if clip_grams else []
    run = tmp_path / name
    run.mkdir()
    body = {"file": os.path.join(gts.ASSET, plane["obj"]), "material": "paper", "thickness": 5e-5,
            "initial_velocity": [2.7893, 0.0, 0.244]}
    if ranges:
        body["mass_scale"] = ranges
    if release_time is not None:
        body["initial_velocity"] = [0.0, 0.0, 0.0]
        body["dirichlet"] = [{"select": [0, 1, 2], "release_time": release_time,
                              "motion": {"type": "keyframes", "file": "aero/plane_held_glide_kf.npy", "substeps": 1}}]
    cfg = {"simulation": {"dt": DT, "frames": len(t) - 1 if planned is None else planned, "gravity": [0.0, 0.0, -9.81], "save_every": 1},
           "contact": {"d_hat": 1e-4}, "materials": {"paper": {"density": 800.0, "thickness": 1e-4}}, "bodies": [body],
           "planes": [{"point": [0.0, 0.0, 0.0625], "normal": [0.0, 0.0, 1.0], "friction": 0.5}]}
    if tiles is not None:
        cfg.update(air_cfg(tiles))
    (run / "resolved_config.json").write_text(json.dumps(cfg))
    if log is not None:
        (run / "aero_run.log").write_text(log)
    _, _, _, _, mv = cg.load_run(str(run))
    local = (mv / mv.sum()) @ V
    frames = []
    for k in range(len(t)):
        R = rot_y(-pitch[k])
        frames.append(V @ R.T + (com[k] - R @ local))
    monkeypatch.setattr(cg, "run_frames", lambda d: list(range(len(frames))))
    monkeypatch.setattr(cg, "read_frame", lambda d, n: (frames[n], None))
    return str(run), local


def test_a_whole_run_with_the_clip(tmp_path, monkeypatch, records, capsys):
    """The plane with the 1.94 g clip, its centre following a glider's path with its pitch at 5 deg: the centre the check
    rebuilds is the clip's mass-weighted one (not the sheet's centroid), the path and the attitude come back, the verdict is PASS
    and the exit status 0 with the JSON written; the same plane tumbling ballistically is FAIL, status 1."""
    plane, V, F = records
    t, com = path([2.8, 0.0, -0.7])
    run, local = make_run(tmp_path, monkeypatch, records, t, com, np.full(len(t), 5.0), clip_grams=1.94)
    clip = gts.nose_clip(plane, 1.94)
    assert local == pytest.approx(clip["com_after_m"], abs=1e-12)
    A, C = gts.triangle_areas_centroids(V, F)
    assert (A[:, None] * C).sum(0)[0] / A.sum() < local[0] - 0.03       # the clip moved the centre 3.6 cm toward the nose
    res = cg.analyse(run)
    assert res["mass_kg"] == pytest.approx(1e-3 * clip["mass_after_g"], rel=1e-12) and res["mass_scale_ranges"] == 60
    assert res["trajectory"][0]["com"] == pytest.approx(com[0], abs=1e-5) and res["release"]["pitch_deg"] == pytest.approx(5.0)
    assert res["end_reason"] == "box" and res["glide_ratio"] == pytest.approx(4.0, abs=0.05) and res["verdict"] == "PASS"
    assert res["complete"] and res["roll_max_deg"] == pytest.approx(0.0, abs=1e-9) and res["deform_max_mm"] < 1e-6
    out = tmp_path / "glide.json"
    assert cg.main([run, "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "VERDICT PASS" in text and json.loads(out.read_text())["verdict"] == "PASS"
    t, com = path([2.8, 0.0, 0.244], accel_z=-9.81, T=0.6)
    run2, _ = make_run(tmp_path, monkeypatch, records, t, com, 5.0 - 300.0 * t, clip_grams=1.94, name="tumble")
    assert cg.main([run2, "--json", str(tmp_path / "tumble.json")]) == 1
    assert "VERDICT FAIL" in capsys.readouterr().out
    assert json.loads((tmp_path / "tumble.json").read_text())["end_reason"] == "landing"


def test_a_run_without_a_config_is_a_missing_input(tmp_path, capsys):
    assert cg.main([str(tmp_path)]) == 2
    assert "resolved_config.json" in capsys.readouterr().err


def test_the_amended_verdict_against_the_letter():
    """The air box ends the flight when the nose reaches x = 3.93 m (the centre at about 3.8 m): 2.76 m from the release at 3 m/s is
    0.92 s, short of the letter's 1 s whatever the plane does. A clean glide so cut is PASS (the amended verdict: the ratio, the
    pitch inside the band at every frame, 0.9 s of flight) and FAIL by the letter; a pitch that leaves its band, a ratio under 3 and
    a flight under 0.9 s are FAIL both ways; a flight the box ends after 1 s passes both; a landing short of 0.9 s fails both."""
    flat, gap = lambda t: np.full(len(t), 5.0), lambda t: np.full(len(t), 1.0)       # noqa: E731
    t, com = path([3.0, 0.0, -0.6], x0=1.036)
    out = cg.analyse_flight(t, com, flat(t), gap(t), 1e-4, com[:, 0] + 0.155, **BOX4)
    assert out["end_reason"] == "box" and out["flight_s"] == pytest.approx(0.92, abs=0.011) and out["glide_ratio"] == pytest.approx(5.0, abs=0.1)
    assert out["verdict"] == "PASS" and out["flight_ok"] and out["pitch_in_band"]
    assert out["verdict_letter"] == "FAIL" and not out["pitch_hold_ok"]
    assert json.loads(json.dumps(out))["verdict_letter"] == "FAIL"
    leaves = cg.analyse_flight(t, com, np.where(t < 0.5, 5.0, 40.0), gap(t), 1e-4, com[:, 0] + 0.155, **BOX4)
    assert leaves["verdict"] == "FAIL" and leaves["verdict_letter"] == "FAIL"
    t2, com2 = path([3.0, 0.0, -1.2], x0=1.036)                                      # ratio 2.5
    steep = cg.analyse_flight(t2, com2, flat(t2), gap(t2), 1e-4, com2[:, 0] + 0.155, **BOX4)
    assert not steep["glide_ratio_ok"] and steep["verdict"] == "FAIL" and steep["verdict_letter"] == "FAIL"
    t3, com3 = path([3.0, 0.0, -0.6], x0=3.3)                                        # 0.1 s of flight
    brief = cg.analyse_flight(t3, com3, flat(t3), gap(t3), 1e-4, com3[:, 0] + 0.155, **BOX4)
    assert brief["flight_s"] < 0.9 and not brief["flight_ok"] and brief["verdict"] == "FAIL" and brief["verdict_letter"] == "FAIL"
    t4, com4 = path([2.0, 0.0, -0.4], x0=1.036)                                      # 1.38 s to the box
    slow = cg.analyse_flight(t4, com4, flat(t4), gap(t4), 1e-4, com4[:, 0] + 0.155, **BOX4)
    assert slow["end_reason"] == "box" and slow["flight_s"] > 1.0
    assert slow["verdict"] == slow["verdict_letter"] == "PASS"
    t5, com5 = path([2.8, 0.0, 0.244], accel_z=-9.81)
    landed = cg.analyse_flight(t5, com5, flat(t5), com5[:, 2] - 0.0625 - 0.03, 1e-4)
    assert landed["end_reason"] == "landing" and landed["flight_s"] < 0.9 and landed["verdict"] == landed["verdict_letter"] == "FAIL"


def test_the_pitching_moment_and_where_the_lift_sits():
    """A rigid plane of mass 5 g and pitch inertia 30 mg m^2 whose centre is pushed up by 8 m/s^2 against free fall (a vertical air force of
    40 mN) while its pitch accelerates nose up at 4 rad/s^2: each window has the force, the pitch acceleration, the moment I alpha =
    120 uN m, the normal force F cos(pitch) and the distance M / F_n ahead of the centre of mass at which it acts."""
    t = np.arange(0.0, 1.0 + 1e-9, DT)
    m, inertia, alpha = 5e-3, 30e-6, 4.0
    com = np.column_stack([1.0 + 2.8 * t, np.ones_like(t), 1.0 - 0.5 * 9.81 * t ** 2 + 0.5 * 8.0 * t ** 2])
    pitch = 5.0 + np.degrees(0.5 * alpha * t ** 2)
    ws = cg.air_force_windows(t, com, m, G, 1.0, pitch=pitch, yaw=np.zeros_like(t), inertia=inertia)
    assert len(ws) == 10
    for w in ws:
        th = math.radians(w["pitch_deg"])
        assert w["F_N"][2] == pytest.approx(m * 8.0, rel=1e-9) and w["pitch_accel_rad_s2"] == pytest.approx(alpha, rel=1e-9)
        assert w["moment_Nm"] == pytest.approx(inertia * alpha, rel=1e-9) and w["normal_force_N"] == pytest.approx(m * 8.0 * math.cos(th), rel=1e-9)
        assert w["cp_ahead_of_com_m"] == pytest.approx(inertia * alpha / (m * 8.0 * math.cos(th)), rel=1e-9)
    assert ws[0]["cp_ahead_of_com_m"] == pytest.approx(3e-3, rel=0.01)                  # 120 uN m / 40 mN: 3 mm
    no_lift = np.column_stack([1.0 + 2.8 * t, np.ones_like(t), 1.0 - 0.5 * 9.81 * t ** 2])
    assert cg.air_force_windows(t, no_lift, m, G, 1.0, pitch=pitch, yaw=np.zeros_like(t), inertia=inertia)[0]["cp_ahead_of_com_m"] is None
    assert "moment_Nm" not in cg.air_force_windows(t, com, m, G, 1.0)[0]


# ------------------------------------------------------------------------------------------- the air box, read from the run (fix round 1, review I-3)
REFUSAL = ("[2026-10-08 05:36:31.972] [error] fatal in frame 188 (coupled step 9765, t = 0.939018 s): air: the wall build at step 9766 "
           "(t = 0.939018 s): the sheet reaches an open side's layer: the candidate face at (3.9375, 1.2832, 0.228516) m (axis x, level 5) "
           "has a DIRICHLET (open) cell; keep the sheet band_cells cells inside the open layers")


def test_the_box_is_read_from_the_config():
    """box_x_limits: the end along +x is domain_tiles[0] tiles of 1 m; a vertex's limit is the end less the open layer (one coarse
    cell: 0.0625 m at coarse_level 1) less the band's margin (band_cells cells of fine_level: 7.8125 mm at L_b 5), the centre's the end
    less 0.1 m. The launch scenes' 4 m box: 3.9297 m and 3.9 m; a 6 m box: 5.9297 m and 5.9 m."""
    b4 = cg.box_x_limits(air_cfg(4))
    assert (b4["x_end"], b4["layer"], b4["margin"]) == (4.0, 0.0625, 0.0078125)
    assert (b4["vertex_x"], b4["centre_x"]) == (BOX4["box_vertex_x"], BOX4["box_x"]) == (3.9296875, 3.9)
    assert "domain_tiles [4, 2, 2]" in b4["source"] and "coarse_level 1" in b4["source"]
    b6 = cg.box_x_limits(air_cfg(6))
    assert (b6["x_end"], b6["vertex_x"], b6["centre_x"]) == (6.0, 5.9296875, pytest.approx(5.9))
    assert cg.box_x_limits(air_cfg(4, coarse=2))["layer"] == 0.03125
    assert cg.box_x_limits(air_cfg(4, fine=6))["margin"] == 2 * 0.125 / 64
    assert cg.box_x_limits(air_cfg(4, band=3))["margin"] == 3 * 0.125 / 32
    w = cg.box_x_limits(air_cfg(4, x_plus="neumann"))              # a wall at the end: no open layer, the band's margin only
    assert w["layer"] == 0.0 and w["vertex_x"] == pytest.approx(4.0 - 0.0078125)


def test_the_box_end_can_be_given_and_a_run_without_air_has_none():
    """x_end replaces the config's end and keeps its layer and margin; without an air section there is no box rule, unless x_end is
    given (then the teaser box's layer and margin)."""
    b = cg.box_x_limits(air_cfg(4), x_end=6.0)
    assert b["x_end"] == 6.0 and b["vertex_x"] == pytest.approx(5.9296875) and "--box-x-end 6" in b["source"]
    b = cg.box_x_limits(air_cfg(4, fine=6), x_end=6.0)
    assert b["vertex_x"] == pytest.approx(6.0 - 0.0625 - 2 * 0.125 / 64)
    assert cg.box_x_limits({}) is None and cg.box_x_limits({"air": {}}) is None and cg.box_x_limits({"air": {"scene": {}}}) is None
    d = cg.box_x_limits({}, x_end=5.0)
    assert d["vertex_x"] == pytest.approx(5.0 - 0.0625 - 0.0078125) and d["centre_x"] == pytest.approx(4.9) and "--box-x-end 5" in d["source"]


def test_the_air_refusal_is_found_in_the_log():
    """The air's fatal 'the sheet reaches an open side's layer' (E2 of S5 Task 2, exit 1) is the box's end; another fatal error of
    the air, or a log without any, is not."""
    tail = "#     Total 1.6035M cells, MGPCG speed 12.43 M cells /s at 35 iters\n" + REFUSAL + "\n[2026-10-08 05:36:32.039] [error] fatal: air: ...\n"
    assert cg.air_open_layer_time(tail) == "0.939018"
    assert cg.air_open_layer_time("[info] frame 187 t 0.935 steps 26 sweeps mean 4.9\n") is None
    other = "[error] fatal in frame 3 (coupled step 5, t = 0.01 s): air: the wall build at step 6 (t = 0.01 s): a pocket of air\n"
    assert cg.air_open_layer_time(other) is None


def test_a_longer_box_moves_the_flights_end(tmp_path, monkeypatch, records, capsys):
    """The same glide is ended by the box at the centre's x about 3.8 m in the 4 m box (a vertex beyond 3.9297 m: the clip plane's
    nose is 0.12 m ahead of its centre) and at about 5.8 m in a 6 m box read from the config; --box-x-end 5 puts it at about 4.8 m;
    a config with no air section has no box (the flight goes on to the last frame) unless --box-x-end gives one. The report
    prints the limits used."""
    t, com = path([2.8, 0.0, -0.1], T=2.0)
    pitch = np.full(len(t), 5.0)
    ends = {}
    for tiles in (4, 6, None):
        run, _ = make_run(tmp_path, monkeypatch, records, t, com, pitch, clip_grams=1.94, name=f"box{tiles}", tiles=tiles)
        res = cg.analyse(run)
        ends[tiles] = (res["end_reason"], com[res["end_frame"], 0], res["box"])
    assert ends[4][0] == "box" and 3.7 < ends[4][1] < 3.85 and ends[4][2]["x_end"] == 4.0
    assert ends[6][0] == "box" and 5.7 < ends[6][1] < 5.85 and ends[6][2]["x_end"] == 6.0
    assert ends[None][0] == "last frame" and ends[None][2] is None
    run4 = str(tmp_path / "box4")
    over = cg.analyse(run4, box_x_end=5.0)
    assert over["end_reason"] == "box" and 4.7 < com[over["end_frame"], 0] < 4.85 and over["box"]["x_end"] == 5.0
    given = cg.analyse(str(tmp_path / "boxNone"), box_x_end=6.0)
    assert given["end_frame"] == cg.analyse(str(tmp_path / "box6"))["end_frame"]
    assert cg.main([run4, "--box-x-end", "6"]) in (0, 1)
    text = capsys.readouterr().out
    assert "x ends at 6 m" in text and "x = 5.9297 m" in text and "--box-x-end 6" in text and "per 0.1 s window" in text
    assert cg.main([run4]) in (0, 1)
    assert "x ends at 4 m" in capsys.readouterr().out
    assert cg.main([str(tmp_path / "boxNone")]) in (0, 1)
    assert "no box rule" in capsys.readouterr().out


def test_the_air_refusal_ends_a_run_by_the_box(tmp_path, monkeypatch, records):
    """E2's case: the last frame is short of every limit (the nose at 3.92 m, the centre at 3.81 m), the run ended with the air's
    refusal (exit 1); the flight is ended by the box and the run is complete. The same frames without the log line end at the last
    frame, and are incomplete when the config planned more."""
    t, com = path([2.8, 0.0, -0.7], T=0.8)
    pitch = np.full(len(t), 5.0)
    run, _ = make_run(tmp_path, monkeypatch, records, t, com, pitch, name="refused", planned=300, log="[info] x\n" + REFUSAL + "\n")
    res = cg.analyse(run)
    assert res["end_reason"] == "box" and res["run_info"]["air_open_layer_t"] == "0.939018" and res["complete"]
    assert res["end_frame"] == len(t) - 1 and res["box"]["vertex_x"] == 3.9296875
    run, _ = make_run(tmp_path, monkeypatch, records, t, com, pitch, name="plain", planned=300, log="[info] x\n")
    res = cg.analyse(run)
    assert res["end_reason"] == "last frame" and not res["complete"] and "air_open_layer_t" not in res["run_info"]


# ------------------------------------------------------------------------------------------- the flight as it flies there (fix round 1, review I-2)
def test_the_local_flight_per_window():
    """A glide at 3 m/s forward and 0.75 m/s down with the pitch at -6 deg: every 0.1 s window has the local ratio 4.0, the path
    14.04 deg below the horizon, the angle of attack -6 + 14.04 = 8.04 deg and the speed 3.09 m/s. A climbing window has no ratio
    (it lost no height) and a negative 'below the horizon'; a window past the end of the flight is not given; the velocity at the
    end of the flight does not look at the frames after it."""
    t, com = path([3.0, 0.0, -0.75], T=1.0)
    ws = cg.local_flight_windows(t, com, np.full(len(t), -6.0), 1.0)
    gamma = math.degrees(math.atan2(0.75, 3.0))
    assert len(ws) == 10 and [round(w["t1"], 6) for w in ws] == [round(0.1 * k, 6) for k in range(1, 11)]
    for w in ws:
        assert w["local_ratio"] == pytest.approx(4.0) and w["horizontal_m"] == pytest.approx(0.3) and w["lost_m"] == pytest.approx(0.075)
        assert w["path_below_horizon_deg"] == pytest.approx(gamma, abs=1e-9) and w["aoa_deg"] == pytest.approx(-6.0 + gamma, abs=1e-9)
        assert w["speed_m_s"] == pytest.approx(math.hypot(3.0, 0.75))
    t2, com2 = path([2.0, 0.0, 0.5], T=0.5)
    w2 = cg.local_flight_windows(t2, com2, np.zeros(len(t2)), 0.5)
    assert len(w2) == 5 and all(w["local_ratio"] is None and w["path_below_horizon_deg"] < 0 for w in w2)
    assert len(cg.local_flight_windows(t, com, np.zeros(len(t)), 0.55)) == 5
    # the velocity jumps after t = 0.5: the last window of a flight that ends there is the old velocity's, not a blend with the new
    t3 = np.arange(0.0, 1.0 + 1e-9, DT)
    z3 = np.where(t3 <= 0.5, 1.0 - 0.75 * t3, 1.0 - 0.375 - 3.0 * (t3 - 0.5))
    com3 = np.column_stack([1.0 + 3.0 * t3, np.ones_like(t3), z3])
    last = cg.local_flight_windows(t3, com3, np.zeros(len(t3)), 0.5)[-1]
    assert last["t1"] == pytest.approx(0.5) and last["path_below_horizon_deg"] == pytest.approx(gamma, abs=1e-9)
    assert cg.local_flight_windows(t3, com3, np.zeros(len(t3)), 0.6)[-1]["path_below_horizon_deg"] > gamma + 1.0


# ------------------------------------------------------------------------------------------- a staged run, from its release (S5 Task 4)
T_R = 1.05                  # the glide throw's release time (the frame 210 at 5 ms)


def staged_path(vz=-0.7, T=2.6):
    """A staged run's centre: the hand carries the plane at 2.8 m/s to the release point (1.35, 1.0, 1.10) at t_r = 1.05 s, then a
    glider's straight path (2.8 m/s forward, `vz` m/s down), the pitch 5 deg throughout."""
    t = np.arange(0.0, T + 1e-9, DT)
    tau = t - T_R
    x = 1.35 + 2.8 * tau                      # 2.8 m/s all the way: the hand's, then the plane's
    z = np.where(t <= T_R, 1.10, 1.10 + vz * tau)
    return t, np.column_stack([x, np.ones_like(t), z])


def test_a_staged_run_is_judged_from_its_release(tmp_path, monkeypatch, records, capsys):
    """The same glider as a launch from frame 0 and as a staged run from the frame at t_r: the flight, the ratio, the windows and the
    forces are the same numbers (the staged run's times are flight times); the release velocity is the centre's backward difference
    at that frame (the staged body's initial velocity is zero); the clock of the run and the frames are reported; without the start
    the whole run is the flight from the hand's first frame."""
    tl = np.arange(0.0, 1.55 + 1e-9, DT)          # the staged run's 2.6 s less the release at 1.05 s
    coml = np.column_stack([1.35 + 2.8 * tl, np.ones_like(tl), 1.10 - 0.7 * tl])
    launch, _ = make_run(tmp_path, monkeypatch, records, tl, coml, np.full(len(tl), 5.0), clip_grams=1.94, name="launch", tiles=7)
    a = cg.analyse(launch)
    t, com = staged_path()
    staged, _ = make_run(tmp_path, monkeypatch, records, t, com, np.full(len(t), 5.0), clip_grams=1.94, name="staged", tiles=7,
                         release_time=T_R, planned=len(t) - 1)
    b = cg.analyse(staged, from_t=T_R)
    assert a["end_reason"] == b["end_reason"] == "landing" and b["verdict"] == a["verdict"] == "PASS"
    assert b["from_frame"] == 210 and b["t_from"] == pytest.approx(1.05) and a["from_frame"] == 0 and a["t_from"] == 0.0
    for k in ("end_frame", "end_t", "flight_s", "horizontal_m", "height_lost_m", "glide_ratio", "pitch_dev_max_deg", "speed_max"):
        assert b[k] == pytest.approx(a[k], abs=1e-9), k
    assert b["end_t_run"] == pytest.approx(1.05 + b["end_t"]) and b["glide_ratio"] == pytest.approx(4.0, abs=0.05)
    assert b["frames_read"] == len(t) - 210 and b["frames_planned"] == len(t) - 210 and b["complete"]
    assert b["trajectory"][0]["t"] == 0.0 and [r["t"] for r in b["trajectory"]] == [r["t"] for r in a["trajectory"]]
    assert b["trajectory"][0]["com"] == pytest.approx([1.35, 1.0, 1.10], abs=1e-5)
    assert [w["local_ratio"] for w in b["local_flight"]] == pytest.approx([w["local_ratio"] for w in a["local_flight"]], abs=1e-6)
    assert [w["lift_over_weight"] for w in b["air_force"]] == pytest.approx([w["lift_over_weight"] for w in a["air_force"]], abs=1e-6)
    assert b["local_flight"][0]["t0"] == 0.0 and len(b["local_flight"]) == len(a["local_flight"]) >= 10
    assert b["release"]["v"] == pytest.approx([2.8, 0.0, 0.0], abs=1e-9) and b["release"]["speed"] == pytest.approx(2.8)
    assert b["release"]["pitch_deg"] == pytest.approx(5.0) and b["release"]["com"] == pytest.approx([1.35, 1.0, 1.10], abs=1e-5)
    assert a["release"]["v"] == pytest.approx([2.7893, 0.0, 0.244])                       # a launch: the body's own initial velocity
    assert b["sheet_check_max_abs_m"] is None                                             # no sheet.csv in a synthetic run
    whole = cg.analyse(staged)
    assert whole["from_frame"] == 0 and whole["release"]["com"] == pytest.approx(com[0], abs=1e-5) and whole["release"]["v"] == [0.0, 0.0, 0.0]
    assert whole["glide_ratio"] != pytest.approx(b["glide_ratio"], abs=0.1)              # the hold's 1.05 s are no part of the flight
    out = tmp_path / "staged.json"
    assert cg.main([staged, "--from-release", "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "the flight starts at the run's frame 210 (t = 1.050 s, the release" in text and "VERDICT PASS" in text
    assert f"{len(t)} of {len(t)} frames to t = 2.6 s" in text        # the header counts the run's frames and clock (review M11 of S5 Task 4), not the flight's 311 and 1.55 s
    assert "the run's frame" in text and "at t = " in text
    js = json.loads(out.read_text())
    assert js["t_from"] == pytest.approx(1.05) and js["from_frame"] == 210 and js["verdict"] == "PASS"
    assert cg.main([staged, "--from-t", "1.05"]) == 0 and "the flight starts at the run's frame 210" in capsys.readouterr().out
    capsys.readouterr()
    assert cg.main([launch]) == 0 and "the flight starts at" not in capsys.readouterr().out      # a launch's report is what it was


def test_the_start_must_be_a_frame_and_leave_a_flight(tmp_path, monkeypatch, records, capsys):
    """--from-t has to be a frame of the run with another frame after it; --from-release needs a held region with a release_time (a
    launch's body has none); the two options exclude each other."""
    t, com = staged_path(T=1.5)
    staged, _ = make_run(tmp_path, monkeypatch, records, t, com, np.full(len(t), 5.0), name="s", tiles=7, release_time=T_R)
    for bad in (1.0123, 1.5, 2.0, -0.2):
        with pytest.raises(cg.MissingInput, match="not a frame of the run"):
            cg.analyse(staged, from_t=bad)
    assert cg.main([staged, "--from-t", "1.5"]) == 2
    assert "not a frame of the run" in capsys.readouterr().err
    assert cg.analyse(staged, from_t=1.495)["frames_read"] == 2                          # the last two frames are a (short) flight
    launch, _ = make_run(tmp_path, monkeypatch, records, t, com, np.full(len(t), 5.0), name="l", tiles=7)
    assert cg.main([launch, "--from-release"]) == 2
    assert "release_time" in capsys.readouterr().err
    with pytest.raises(cg.MissingInput):
        cg.release_time_of({"bodies": [{"dirichlet": [{"select": [0], "motion": {}}]}]})
    assert cg.release_time_of({"bodies": [{"dirichlet": [{"release_time": 1.05}]}]}) == 1.05
    with pytest.raises(SystemExit):
        cg.main([staged, "--from-release", "--from-t", "1.05"])
