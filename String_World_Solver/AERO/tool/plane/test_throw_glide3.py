"""Tests of the glide3 throw (S5 Task 4c): the glide2 throw 0.5 m to the +y side of the jet's axis, on the committed files
(asset/aero/throw_motion_glide3.npz and its report, the bake's hand_right_glide3*.*, plane_held_glide3_kf.npy, arm_right_glide3*.*,
block_glide3.obj, hand_meta_glide3.json) and recomputed here, not by the tools (tool/plane/gen_throw_motion.py is imported only for its
numpy-only Schedule, Throw and check; no GPU, no newton or warp). The glide2 throw's tests that hold for any throw of this family
(test_throw_glide2.py: the release read from the keyframes the scene plays, the grip, the joints and their limits, the forward
kinematics, the fingertips, the follow-through, the table, the block and the flight) are imported here and run on the glide3 files:
pytest resolves their fixtures (`m`, `meta`, `keys`, ...) in this module, whose are glide3's.

    uv run --project tool/plane python -m pytest tool/plane/test_throw_glide3.py

The bounds (the controller's notes of Task 4c): the release at 2.8 +- 10 % m/s along the plane's chord (within 2 deg), 5 deg above the
horizon, from (1.35, 1.5, 1.25) m, 25 cm above the jet's axis (y = z = 1 m) and 0.5 m beside it on the +y side, with a peak acceleration of
25 m/s^2 at most (12.10); the right arm's base at (1.25, 1.12, 0.55) m on a block 0.2 x 0.2 x 0.15 m (x 1.15-1.35, y 1.02-1.22) on the
table; the right hand and arm and the carried plane at least 0.1 m from the left arm and the dryer at every frame (0.245 m and 0.333 m,
exact mesh distances; the plane 0.269 m and 0.409 m); the plane at least 0.4 m from the jet's axis in the throw and in a ballistic flight;
the arm 0.05 m from the jet's axis (its elbow, link3, comes within 0.0556 m in the thrust and the retract: the glide2 throw's 0.09 m cannot
hold with the base at y 1.12; the arm is no solid of the air); the table, the block and the flight cleared.
"""
from __future__ import annotations

import dataclasses
import json
import os
import sys

import numpy as np
import pytest
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from test_stage import read_obj, surface_points  # noqa: E402
from test_throw_glide import minjerk, right_path, thrust_xva  # noqa: E402
from test_throw_glide2 import (  # noqa: E402,F401  (the glide2 throw's tests that hold for any throw of the family)
    test_fingertips_pinch_the_strip_until_release, test_follow_through_then_retract, test_joint_limits_and_margins,
    test_link_transforms_follow_the_joints, test_realized_pinch_frame,
    test_release_velocity_direction_and_peak_acceleration_from_the_keyframes,
    test_right_arm_and_hand_clear_the_table_and_the_block, test_strip_keys_are_the_pinch_frames_rigid_motion,
    test_the_flight_clears_the_table_and_the_block, test_the_hand_holds_the_keel_as_in_s4, tip_distances)
from test_throw_motion import (ARM, jet_axis_distance, plane, urdf, urdf_joint_name, world_points)  # noqa: E402,F401

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
FPS = 50.0
HOLD_P = np.array([0.85, 1.5, 1.15])                 # the pinch frame in the hold: 15 cm above the jet's axis, 0.5 m beside it (+y)
RELEASE_P = np.array([0.85 + 0.5, 1.5, 1.15 + 0.10])  # 25 cm above the axis, after a 0.5 m thrust that rises 0.10 m
T_THRUST0, T_R, T_END = 0.7, 1.05, 1.5
SPEED, ACC_MAX = 2.8, 25.0
DX, PITCH_DEG, DZ, ELEV_DEG = 0.5, 5.0, 0.10, 5.0
V_END = SPEED * np.array([np.cos(np.radians(ELEV_DEG)), 0.0, np.sin(np.radians(ELEV_DEG))])     # (2.7893, 0, 0.2440) m/s
RIGHT_KEEP_OUT, JET_KEEP_OUT = 0.10, 0.05
BASE, BLOCK_H, BLOCK_SIDE = np.array([1.25, 1.12, 0.55]), 0.15, 0.20
SHIFT = np.array([0.0, 0.5, 0.0])                    # the glide3 throw is the glide2 throw this far to the side
TABLE_TOP, FLOOR_Z = 0.4063, 0.0625
G = np.array([0.0, 0.0, -9.81])


# ----------------------------------------------------------------------------------------------- data
def _load(name):
    with np.load(os.path.join(ASSET, name)) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def m():
    return _load("throw_motion_glide3.npz")


@pytest.fixture(scope="module")
def t2():
    """The glide2 throw's motion, the one this throw is 0.5 m to the side of."""
    return _load("throw_motion_glide2.npz")


@pytest.fixture(scope="module")
def s4():
    return _load("throw_motion.npz")


@pytest.fixture(scope="module")
def meta():
    with open(os.path.join(ASSET, "hand_meta_glide3.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def rep():
    with open(os.path.join(ASSET, "throw_motion_glide3_report.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def keys():
    return {k: np.load(os.path.join(ASSET, f)) for k, f in
            (("hand", "hand_right_glide3_kf.npy"), ("arm", "arm_right_glide3_kf.npy"), ("strip", "plane_held_glide3_kf.npy"))}


@pytest.fixture(scope="module")
def plane_rest():
    """The plane's rest mesh (the plane's frame, metres)."""
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    return np.array([[float(x) for x in line.split()[1:4]] for line in open(os.path.join(ASSET, rec["obj"])) if line.startswith("v ")])


def angle_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1.0, 1.0))))


# ---------------------------------------------------------------------------------------- the throw's record
def test_the_motion_records_its_throw(m):
    """throw_json is the glide3 throw's numbers: the glide2 throw's but for the hold, the base and the keep-out."""
    th = json.loads(str(m["throw_json"]))
    assert th["name"] == "glide3"
    assert th["hold_p"] == [0.85, 1.5, 1.15] and th["thrust_dz"] == DZ and th["pitch_deg"] == PITCH_DEG
    assert th["end_speed"] == SPEED and th["end_elevation_deg"] == ELEV_DEG and th["block_h"] == BLOCK_H
    assert th["t_release"] == T_R and th["thrust_dx"] == DX and th["base"] == list(BASE)
    assert th["grip"] == "throw_motion.npz" and th["peak_acc_max"] == ACC_MAX
    assert th["jet_keep_out"] == JET_KEEP_OUT and th["free_fall_interp"] == "vertex"
    np.testing.assert_allclose(m["base_p"], BASE, atol=1e-12)
    assert float(m["base_yaw_deg"]) == 90.0


def test_the_throw_is_the_glide2_throw_0p5_m_to_the_side(m, t2):
    """The arm's problem is the glide2 throw's translated: the base and the pinch frame both 0.5 m further in y, the same relative
    targets and the same grip, so the same IK solution at every frame (the joints to 1e-9 rad), every link 0.5 m to the side in
    the world, the same orientations, the same phases, the same velocity at the release."""
    np.testing.assert_allclose(m["joint_q"], t2["joint_q"], atol=1e-9)
    for key in ("pinch_p", "plane_p", "link_p", "base_p", "home_p", "hold_p", "release_p", "contact_p", "contact_target_p"):
        np.testing.assert_allclose(m[key], t2[key] + SHIFT, atol=1e-9, err_msg=key)
    for key in ("pinch_R", "plane_R", "link_R", "release_R", "release_v", "release_omega", "contact_local_m", "t",
                "phase_start_s", "phase_end_s", "pinch_in_plane_m"):
        np.testing.assert_allclose(m[key], t2[key], atol=1e-9, err_msg=key)
    np.testing.assert_array_equal(m["attached"], t2["attached"])
    assert [str(n) for n in m["phase_names"]] == [str(n) for n in t2["phase_names"]]
    np.testing.assert_array_equal(m["phase_first_frame"], t2["phase_first_frame"])
    np.testing.assert_allclose(m["base_T"][:3, :3], t2["base_T"][:3, :3], atol=1e-12)
    np.testing.assert_allclose(m["base_T"][:3, 3], t2["base_T"][:3, 3] + SHIFT, atol=1e-12)
    assert len(m["t"]) == 76 and float(m["t_release"]) == T_R


def test_thrust_profile_and_the_release_beside_the_jet(m):
    """The pinch frame over the thrust: x the quintic from rest to (0.5 m, 2.8 cos 5 deg, zero acceleration) in 0.35 s, z the quintic
    from rest to (0.10 m, 2.8 sin 5 deg, zero acceleration), y the hold's 1.5 m, the pitch a rest-to-rest minimum jerk to 5 deg
    nose-up; the release state: 2.8 m/s along the nose, (2.7893, 0, 0.2440) m/s, from (1.35, 1.5, 1.25) m, 25 cm above the axis and
    0.5 m beside it, no spin."""
    t, p, R = m["t"], m["pinch_p"], m["pinch_R"]
    sel = np.flatnonzero((t >= T_THRUST0 - 1e-12) & (t <= T_R + 1e-12))
    assert len(sel) == 18
    tau = t[sel] - T_THRUST0
    T = T_R - T_THRUST0
    x, _, _ = thrust_xva(tau, T, DX, V_END[0])
    z, _, _ = thrust_xva(tau, T, DZ, V_END[2])
    expected = HOLD_P + np.stack([x, np.zeros_like(x), z], axis=1)
    assert np.abs(p[sel] - expected).max() < 1e-7 and np.all(p[sel, 1] == 1.5)
    pitch = np.degrees(np.arctan2(R[sel, 2, 0], R[sel, 0, 0]))
    np.testing.assert_allclose(pitch, PITCH_DEG * minjerk(tau / T), atol=1e-9)
    np.testing.assert_allclose(m["release_p"], RELEASE_P, atol=1e-9)
    np.testing.assert_allclose(m["release_v"], V_END, atol=1e-9)
    assert np.linalg.norm(m["release_v"]) == pytest.approx(SPEED, abs=1e-9)
    np.testing.assert_allclose(m["release_omega"], 0.0, atol=1e-9)
    nose = m["release_R"][:, 0]
    assert abs(np.degrees(np.arctan2(nose[2], nose[0])) - PITCH_DEG) < 1e-6 and abs(nose[1]) < 1e-12
    assert angle_deg(m["release_v"], nose) < 1e-6                              # the velocity is along the chord
    assert m["release_p"][1] - 1.0 == pytest.approx(0.5) and m["release_p"][2] - 1.0 == pytest.approx(0.25)


def test_hold_pose_and_home(m):
    """The hold is 15 cm above the jet's axis in z and 0.5 m beside it in y (the +y side), 17.5 cm past the outlet; home 10 cm below it."""
    t = m["t"]
    hold = np.flatnonzero((t >= 0.5 - 1e-12) & (t <= T_THRUST0 + 1e-12))
    np.testing.assert_allclose(m["pinch_p"][hold], np.tile(HOLD_P, (len(hold), 1)), atol=1e-12)
    np.testing.assert_allclose(m["pinch_R"][hold], np.tile(np.eye(3), (len(hold), 1, 1)), atol=1e-12)
    assert np.abs(m["joint_q"][hold] - m["joint_q"][hold[0]]).max() < 1e-9
    np.testing.assert_allclose(m["home_p"], HOLD_P - [0.0, 0.0, 0.1], atol=1e-12)
    np.testing.assert_allclose(m["pinch_p"][0], m["home_p"], atol=1e-12)
    assert 1.2 <= m["release_p"][0] <= 1.5


def test_report_is_the_motion(m, rep):
    import gen_throw_motion as gtm
    assert rep["problems"] == [] and gtm.check(rep, gtm.GLIDE3) == []
    assert rep["frames"] == len(m["t"]) and rep["t_release"] == T_R
    assert rep["reach"]["feasible"] and rep["reach"]["wrist_err_mm_max"] < 1e-3 and rep["reach"]["contact_err_mm_max"] < 0.01
    assert rep["throw"]["name"] == "glide3" and rep["throw"]["spec"]["end_elevation_deg"] == ELEV_DEG
    assert rep["throw"]["note"].startswith("S5 Task 4c:")
    assert rep["base"]["block_h_m"] == BLOCK_H
    tau = np.linspace(0.0, T_R - T_THRUST0, 20001)
    a = np.stack([thrust_xva(tau, T_R - T_THRUST0, DX, V_END[0])[2], np.zeros_like(tau),
                  thrust_xva(tau, T_R - T_THRUST0, DZ, V_END[2])[2]], axis=1)
    a_3d = float(np.linalg.norm(a, axis=1).max())
    assert a_3d == pytest.approx(12.10, abs=0.01) and a_3d < ACC_MAX
    assert rep["thrust"]["peak_acceleration_3d_m_s2"] == pytest.approx(a_3d, abs=1e-3)
    assert rep["end_speed_m_s"]["analytic"] == pytest.approx(SPEED, abs=1e-9)
    assert rep["thrust"]["release_velocity_off_chord_deg"] < 1e-6
    assert rep["thrust"]["release_velocity_elevation_deg"] == pytest.approx(ELEV_DEG, abs=1e-6)
    np.testing.assert_allclose(rep["thrust"]["release_p_m"], RELEASE_P, atol=1e-9)
    np.testing.assert_allclose(rep["base"]["position_m"], m["base_p"], atol=1e-12)
    assert rep["arm_to_jet_axis"]["required_m"] == JET_KEEP_OUT
    assert rep["robot_dryer_min_m"] > 0.3                                        # the cylinder: 0.322 m (the dryer's mesh: 0.333)


def test_the_glide3_throw_is_the_glide2_throw_with_three_numbers_changed(m):
    """gen_throw_motion.GLIDE3 differs from GLIDE2 in the hold, the base and the keep-out (and the file names); the committed motion's
    record is that Throw; the Schedule's pinch frame is the glide2 throw's 0.5 m to the side at any time."""
    import gen_throw_motion as gtm
    diff = {k for k in dataclasses.asdict(gtm.GLIDE2) if getattr(gtm.GLIDE2, k) != getattr(gtm.GLIDE3, k)}
    assert diff == {"name", "hold_p", "base", "jet_keep_out", "motion_file", "report_file"}
    assert gtm.GLIDE3.hold_p == (0.85, 1.5, 1.15) and gtm.GLIDE3.base == (1.25, 1.12, 0.55) and gtm.THROWS["glide3"] is gtm.GLIDE3
    assert gtm.GLIDE3.motion_file == "throw_motion_glide3.npz" and gtm.GLIDE3.report_file == "throw_motion_glide3_report.json"
    assert gtm.Throw.from_dict(json.loads(json.dumps(gtm.GLIDE3.to_dict()))) == gtm.GLIDE3
    assert gtm.throw_of_motion({"throw_json": m["throw_json"]}) == gtm.GLIDE3
    assert json.dumps(gtm.GLIDE3.to_dict()) == str(m["throw_json"])
    s2 = gtm.Schedule(np.array(gtm.GLIDE2.hold_p) + np.array(gtm.GLIDE2.home_offset), None, gtm.GLIDE2)
    s3 = gtm.Schedule(np.array(gtm.GLIDE3.hold_p) + np.array(gtm.GLIDE3.home_offset), None, gtm.GLIDE3)
    for t in np.linspace(0.0, 1.5, 61):
        R2, p2 = s2.hand(t)
        R3, p3 = s3.hand(t)
        np.testing.assert_allclose(R3, R2, atol=1e-15)
        np.testing.assert_allclose(p3, p2 + SHIFT, atol=1e-15)
    for f in range(len(m["t"])):
        np.testing.assert_allclose(s3.hand(float(m["t"][f]))[1], m["pinch_p"][f], atol=1e-12)


def test_check_refuses_an_arm_in_the_jet(rep):
    """The keep-out is the measured 0.0556 m rounded down: this report passes it and a nearer arm is refused; the glide2 throw's 0.09 m
    (the wrist link's 0.0966 m there) would refuse this report: the base at y 1.12 puts the elbow nearer the axis."""
    import copy
    import gen_throw_motion as gtm
    assert rep["arm_to_jet_axis"]["min_m"] == pytest.approx(0.0556, abs=1e-4) and rep["arm_to_jet_axis"]["link"] == "link3"
    bad = copy.deepcopy(rep)
    bad["arm_to_jet_axis"]["min_m"] = 0.045
    assert any("jet's axis" in p for p in gtm.check(bad, gtm.GLIDE3))
    assert any("jet's axis" in p for p in gtm.check(rep, gtm.GLIDE2))


def test_arm_distance_from_the_jet_axis(m, urdf, rep):
    """Every arm link's distance from the jet's axis downstream of the outlet, on the mesh faces: 0.05 m at least (this throw's rule;
    the glide2 throw's 0.09 m and S4's 0.15 m do not hold). The elbow, link3, comes within 0.0556 m of it at frame 50 (t = 1.0 s, in the
    thrust) and about the same in the retract; the reach and the hold keep 0.18 m; the report records the same."""
    links = [str(n) for n in m["link_names"]]
    d = np.array([[jet_axis_distance(urdf["visuals"][n] @ m["link_R"][f, links.index(n)].T + m["link_p"][f, links.index(n)],
                                     urdf["faces"][n]) for n in ARM] for f in range(len(m["t"]))])
    f, j = np.unravel_index(np.argmin(d), d.shape)
    assert d[f, j] >= JET_KEEP_OUT, f"{ARM[j]} comes {d[f, j]:.4f} m from the jet's axis at frame {f}"
    assert d[f, j] == pytest.approx(0.0556, abs=1e-3) and ARM[j] == "right_link3" and f == 50      # documents the accepted shortfall
    assert abs(rep["arm_to_jet_axis"]["min_m"] - d[f, j]) < 1e-6 and rep["arm_to_jet_axis"]["frame"] == f
    assert rep["arm_to_jet_axis"]["link"] == ARM[j][len("right_"):]
    assert d[:35].min() >= 0.18                                                # the reach and the hold (frames 0-34)
    assert d[int(round(T_R * FPS)) + 1:].min() >= 0.05 and d[75].min() > 0.05
    assert rep["arm_to_jet_axis"]["hand_min_m"] > 0.35                          # the hand, the only collider of the arm: 0.368 m


# ------------------------------------------------------------------------------- the block under the base
def test_base_stands_on_a_block_on_the_table(m, meta, urdf):
    """The base at (1.25, 1.12, 0.55) m: its mesh's underside (recomputed from the URDF's base visual and the base transform) is the
    block's top, 0.15 m over the table's top (0.4063 m, the stage's: the left arm, table_top.obj and S4's bake assume it); the base's
    footprint lies in the block's top (0.2 m square, centred on the base: x 1.15-1.35, y 1.02-1.22), the block on the table's top
    (x, y 0.3 - 1.7 m)."""
    np.testing.assert_allclose(m["base_p"], BASE, atol=1e-12)
    assert meta["base"]["position_m"] == list(BASE)
    Xb = world_points(m, urdf, 0, "right_base")
    under = float(Xb[:, 2].min())
    b = meta["block"]
    lo, hi = np.array(b["box_m"][0]), np.array(b["box_m"][1])
    assert under == pytest.approx(hi[2], abs=1e-6) and under == pytest.approx(TABLE_TOP + BLOCK_H, abs=1e-4)
    assert hi[2] - lo[2] == pytest.approx(BLOCK_H, abs=1e-12) and lo[2] == pytest.approx(meta["table"]["top_z_m"], abs=1e-12)
    assert meta["table"]["top_z_m"] == pytest.approx(TABLE_TOP, abs=1e-4)
    np.testing.assert_allclose(0.5 * (lo[:2] + hi[:2]), BASE[:2], atol=1e-12)
    np.testing.assert_allclose(hi[:2] - lo[:2], BLOCK_SIDE, atol=1e-12)
    np.testing.assert_allclose([lo[0], hi[0], lo[1], hi[1]], [1.15, 1.35, 1.02, 1.22], atol=1e-12)
    assert Xb[:, 0].min() >= lo[0] - 1e-6 and Xb[:, 0].max() <= hi[0] + 1e-6                   # the base lies on the block's top
    assert Xb[:, 1].min() >= lo[1] - 1e-6 and Xb[:, 1].max() <= hi[1] + 1e-6
    assert np.all(lo[:2] >= 0.3) and np.all(hi[:2] <= 1.7)                                     # the block is on the table
    assert meta["pedestal"]["top_z_m"] == pytest.approx(under, abs=1e-6)
    assert b["air_solid"] is False and b["height_m"] == BLOCK_H and b["side_m"] == BLOCK_SIDE


def test_block_is_a_closed_box_mesh_and_a_static_collider(meta):
    """block_glide3.obj: 8 vertices on the block's corners (float32 rounding), 12 triangles wound outward, every edge shared by two
    faces; it is the fourth static collider, after the table's, with the table's friction and no thickness."""
    V, F = read_obj(os.path.join(ASSET, meta["block"]["collider"]["obj"]))
    assert meta["block"]["collider"]["obj"] == "block_glide3.obj"
    assert len(V) == 8 and len(F) == 12 and meta["block"]["collider"]["n_vertices"] == 8
    lo, hi = np.array(meta["block"]["box_m"][0]), np.array(meta["block"]["box_m"][1])
    corners = np.array([[(hi if (i >> a) & 1 else lo)[a] for a in range(3)] for i in range(8)])
    assert np.abs(np.sort(V, axis=0) - np.sort(corners, axis=0)).max() < 1e-6
    edges = np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1)
    _, cnt = np.unique(edges, axis=0, return_counts=True)
    assert np.all(cnt == 2)
    vol = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6.0     # signed volume > 0: outward
    assert vol == pytest.approx(BLOCK_SIDE * BLOCK_SIDE * BLOCK_H, rel=1e-5)
    statics = meta["scene"]["static_colliders"]
    assert [c["name"] for c in statics] == ["hand_left", "dryer", "table", "block"]
    table, block = statics[2], statics[3]
    assert block == dict(name="block", type="tri", file="block_glide3.obj", thickness=0.0, friction=table["friction"])
    top = read_obj(os.path.join(ASSET, "table_top.obj"))[0]
    assert top[:, 2].max() == pytest.approx(lo[2], abs=1e-6)                                   # the block stands on the table's top


def test_record_lists_the_glide3_throw(meta):
    """hand_meta_glide3.json is the bake's record with the stage: S4's schema, the *_glide3 file names, the keys that cover 2.4 s,
    the scene's entries, the stage's sections and the block's."""
    assert meta["hand"]["obj"] == "hand_right_glide3.obj" and meta["hand"]["keyframes"] == "hand_right_glide3_kf.npy"
    assert meta["strip"]["keyframes"] == "plane_held_glide3_kf.npy" and meta["arm"]["keyframes"] == "arm_right_glide3_kf.npy"
    assert meta["t_r"] == T_R and meta["n_frames"] == 121 and meta["strip"]["n_frames"] == 481
    assert meta["motion"] == "throw_motion_glide3.npz"
    sc = meta["scene"]
    assert sc["hand_collider"]["file"] == "hand_right_glide3.obj" and sc["hand_collider"]["motion"]["file"] == "hand_right_glide3_kf.npy"
    assert sc["held_strip"]["motion"]["file"] == "plane_held_glide3_kf.npy" and sc["held_strip"]["release_time"] == T_R
    assert meta["clearance"]["strip"]["min_m"] >= 1.2e-3 and meta["clearance"]["plane_free_fall"]["min_m"] >= 1.2e-3
    assert meta["glide"]["throw"]["name"] == "glide3" and meta["glide"]["throw"]["block_h"] == BLOCK_H
    np.testing.assert_allclose(meta["glide"]["release"]["position_m"], RELEASE_P, atol=1e-9)
    for name in (meta["hand"]["obj"], meta["hand"]["keyframes"], meta["arm"]["obj"], meta["arm"]["keyframes"],
                 meta["strip"]["keyframes"], meta["block"]["collider"]["obj"], "hand_left.obj", "arm_left.obj", "table_top.obj"):
        assert os.path.isfile(os.path.join(ASSET, name)), name


# ----------------------------------------------------------------------------------------------- the stage
def test_right_hand_and_arm_are_clear_of_the_left_arm(keys, m, meta):
    """The right hand and arm (the baked collider and arm, their keys interpolated at 200 Hz) at least 0.1 m from the left hand
    collider and arm (static), on the +y side where the left arm stands: by samples on the left faces (4 mm) and the right vertices
    (the arm's 12 mm cell allowed for) it is 0.245 m (the exact mesh distance of the bake's re-measurement: 0.2453 m, at t = 0.07 s,
    right_link5 to left_link4)."""
    VL, FL = read_obj(os.path.join(ASSET, "hand_left.obj"))
    VA, FA = read_obj(os.path.join(ASSET, "arm_left.obj"))
    tree = cKDTree(np.vstack([surface_points(VL, FL, 0.004), surface_points(VA, FA, 0.004)]))
    d_min = min(float(tree.query(Y)[0].min()) for _, Y in right_path(keys, len(m["t"])))
    assert d_min - 0.02 >= RIGHT_KEEP_OUT, f"the right arm's path comes {d_min:.3f} m from the left arm"
    assert d_min == pytest.approx(0.2453, abs=2e-3)
    rp = meta["left"]["clearance"]["right_arm_path"]
    assert rp["required_m"] == RIGHT_KEEP_OUT and rp["min_m"] >= RIGHT_KEEP_OUT
    assert rp["capped"] and rp["cutoff_m"] == 0.15                              # nothing within the bake's 0.15 m cutoff
    assert rp["vertex_pairs_m"] == pytest.approx(d_min, abs=1e-3)
    assert (rp["left_link"], rp["right_link"]) == ("left_link4", "right_link5")


def test_right_hand_and_arm_are_clear_of_the_dryer(keys, m, meta):
    """Likewise from the dryer's mesh (the barrel, the nozzle, the handle): at least 0.1 m over the whole throw (0.333 m, at t = 0.5 s,
    right_link4: the throw stands 0.5 m from the dryer's axis in y)."""
    Vd, Fd = read_obj(os.path.join(ASSET, "dryer.obj"))
    tree = cKDTree(surface_points(Vd, Fd, 0.004))
    best = (np.inf, 0.0)
    for t, Y in right_path(keys, len(m["t"])):
        d = float(tree.query(Y)[0].min())
        if d < best[0]:
            best = (d, t)
    assert best[0] - 0.02 >= RIGHT_KEEP_OUT, f"the right arm's path comes {best[0]:.3f} m from the dryer at t = {best[1]:.2f} s"
    assert best[0] == pytest.approx(0.3326, abs=2e-3) and best[1] == pytest.approx(0.5)
    rd = meta["glide"]["right_arm_dryer"]
    assert rd["required_m"] == RIGHT_KEEP_OUT and rd["min_m"] >= RIGHT_KEEP_OUT and rd["capped"] and rd["cutoff_m"] == 0.25
    assert rd["vertex_pairs_m"] == pytest.approx(best[0], abs=1e-3)


def test_carried_plane_is_clear_of_the_dryer_and_the_left_arm(m, meta, plane_rest):
    """The plane carried by the pinch frame until t_r (its rest mesh) stays off the dryer (0.409 m: the held plane is 0.5 m beside the
    axis, against the glide2 throw's 5.2 cm) and the left hand and arm (0.269 m), at every 20 ms."""
    Vd, Fd = read_obj(os.path.join(ASSET, "dryer.obj"))
    VL, FL = read_obj(os.path.join(ASSET, "hand_left.obj"))
    VA, FA = read_obj(os.path.join(ASSET, "arm_left.obj"))
    td = cKDTree(surface_points(Vd, Fd, 0.004))
    tl = cKDTree(np.vstack([surface_points(VL, FL, 0.004), surface_points(VA, FA, 0.004)]))
    c = m["pinch_in_plane_m"]
    dd, dl = np.inf, np.inf
    for f in np.flatnonzero(m["attached"]):
        X = (plane_rest - c) @ m["pinch_R"][f].T + m["pinch_p"][f]
        dd, dl = min(dd, float(td.query(X)[0].min())), min(dl, float(tl.query(X)[0].min()))
    assert dd > 0.4 and dl > 0.25, f"the plane comes {dd:.3f} m from the dryer, {dl:.3f} m from the left arm"
    assert meta["glide"]["carried_plane_dryer"]["min_m"] >= 0.1 and meta["left"]["clearance"]["plane_until_release"]["min_m"] >= 0.1
    assert meta["left"]["clearance"]["plane_until_release"]["vertex_pairs_m"] == pytest.approx(dl, abs=0.01)


def test_the_plane_stays_beside_the_jet(m, plane_rest):
    """The plane's distance from the jet's axis (y = z = 1 m, along +x) in the (y, z) plane, over all its vertices: 0.42 m or more
    in the hold, the thrust and the carry (the lateral offset 0.5 m less the half span 0.087 m, and the rise above the axis) and 0.41 m
    or more in a ballistic flight from the release to the floor (no air: the plume is the air's, the plane's wing tips stay 0.1 m
    outside a plume of the controller's 0.3 m radius)."""
    c = m["pinch_in_plane_m"]
    carried = min(float(np.hypot(((plane_rest - c) @ m["pinch_R"][f].T + m["pinch_p"][f])[:, 1] - 1.0,
                                 ((plane_rest - c) @ m["pinch_R"][f].T + m["pinch_p"][f])[:, 2] - 1.0).min())
                  for f in np.flatnonzero(m["attached"]))
    flight = np.inf
    for tau in np.arange(0.0, 0.9, 0.0025):
        X = (plane_rest - c) @ m["release_R"].T + m["release_p"] + m["release_v"] * tau + 0.5 * G * tau * tau
        if X[:, 2].min() <= FLOOR_Z:
            break
        flight = min(flight, float(np.hypot(X[:, 1] - 1.0, X[:, 2] - 1.0).min()))
    half_span = float(np.abs(plane_rest[:, 1]).max())
    assert carried > 0.41 and flight > 0.41 and tau > 0.5
    assert flight == pytest.approx(0.5 - half_span, abs=2e-3)                   # the lateral offset less the half span, 0.4127 m
