"""Tests of the glide2 throw (S5 Task 4b): the IK throw that releases the clip plane ALONG ITS NOSE at 2.8 m/s from 25 cm above the
jet's axis, the right arm on a block 0.15 m high, on the committed files (asset/aero/throw_motion_glide2.npz and its report, the
bake's hand_right_glide2*.*, plane_held_glide2_kf.npy, arm_right_glide2*.*, block_glide2.obj, hand_meta_glide2.json) and recomputed
here, not by the tools (tool/plane/gen_throw_motion.py is imported only for its numpy-only Schedule and check; bake_hand.Proximity,
the exact mesh distance that test_bake_hand.py checks against sampling, is not needed). The thrust's profile is the quintic written
out here, the release velocity and its direction and the peak acceleration are read from the keyframes the scene plays, the robot's
kinematics from the URDF, the clearances from the baked meshes. No GPU, no newton or warp.

    uv run --project tool/plane python -m pytest tool/plane/test_throw_glide2.py

The bounds (doc/aero-s5-glide-plan.md, the controller's notes of Task 4b and the IK feasibility study's variant C): the release at
2.8 +- 10 % m/s with a peak acceleration of 25 m/s^2 at most, along the plane's chord (the velocity within 2 deg of the nose, 5 deg
above the horizon) from (1.35, 1.0, 1.25) m, 25 cm above the jet's axis; the right arm's base on a block 0.2 x 0.2 x 0.15 m on the
table at (1.25, 0.62); the right hand and arm 0.1 m from the left arm and the dryer at every frame; the arm 0.09 m from the jet's
axis (the wrist link passes the axis' height 0.0966 m from it: accepted by the controller; the arm is no solid of the air); the
table, the block and the flight cleared.
"""
from __future__ import annotations

import copy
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
import bake_hand  # noqa: E402
from test_stage import read_obj, surface_points  # noqa: E402
from test_throw_glide import minjerk, right_path, thrust_xva  # noqa: E402
from test_throw_motion import (ARM, TIPS, jet_axis_distance, min_dist, plane, to_plane, urdf,  # noqa: E402,F401
                               urdf_joint_name, world_points)

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
FPS = 50.0
HOLD_P = np.array([0.85, 1.0, 1.15])                 # the pinch frame in the hold: 15 cm above the jet's axis (the glide throw's, 0.15 m up)
RELEASE_P = np.array([0.85 + 0.5, 1.0, 1.15 + 0.10])  # 25 cm above the axis, after a 0.5 m thrust that rises 0.10 m
T_THRUST0, T_R, T_END = 0.7, 1.05, 1.5
SPEED, SPEED_TOL, ACC_MAX = 2.8, 0.10, 25.0
DX, PITCH_DEG, DZ, ELEV_DEG = 0.5, 5.0, 0.10, 5.0
V_END = SPEED * np.array([np.cos(np.radians(ELEV_DEG)), 0.0, np.sin(np.radians(ELEV_DEG))])     # (2.7893, 0, 0.2440) m/s
CHORD_TOL_DEG = 2.0
RIGHT_KEEP_OUT, JET_KEEP_OUT, S4_JET_KEEP_OUT = 0.10, 0.09, 0.15
BASE, BLOCK_H, BLOCK_SIDE = np.array([1.25, 0.62, 0.55]), 0.15, 0.20
TABLE_TOP, TABLE_FAR_X, FLOOR_Z = 0.4063, 1.7, 0.0625
G = np.array([0.0, 0.0, -9.81])


def chord(pitch_deg):
    p = np.radians(pitch_deg)
    return np.array([np.cos(p), 0.0, np.sin(p)])


def angle_deg(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1.0, 1.0))))


# ----------------------------------------------------------------------------------------------- data
@pytest.fixture(scope="module")
def m():
    with np.load(os.path.join(ASSET, "throw_motion_glide2.npz")) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def t3():
    """The glide throw's motion (T3), the one this throw is 0.15 m higher than."""
    with np.load(os.path.join(ASSET, "throw_motion_glide.npz")) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def s4():
    with np.load(os.path.join(ASSET, "throw_motion.npz")) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def meta():
    with open(os.path.join(ASSET, "hand_meta_glide2.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def rep():
    with open(os.path.join(ASSET, "throw_motion_glide2_report.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def keys():
    return {k: np.load(os.path.join(ASSET, f)) for k, f in
            (("hand", "hand_right_glide2_kf.npy"), ("arm", "arm_right_glide2_kf.npy"), ("strip", "plane_held_glide2_kf.npy"))}


# ---------------------------------------------------------------------------------------- the throw's record
def test_the_motion_records_its_throw(m, s4):
    """throw_json is the glide2 throw's numbers, with the two fields the glide throw's record does not carry."""
    th = json.loads(str(m["throw_json"]))
    assert th["name"] == "glide2"
    assert th["hold_p"] == [0.85, 1.0, 1.15] and th["thrust_dz"] == DZ and th["pitch_deg"] == PITCH_DEG
    assert th["end_speed"] == SPEED and th["end_elevation_deg"] == ELEV_DEG and th["block_h"] == BLOCK_H
    assert th["t_release"] == T_R and th["thrust_dx"] == DX and th["base"] == list(BASE)
    assert th["grip"] == "throw_motion.npz" and th["peak_acc_max"] == ACC_MAX
    assert th["jet_keep_out"] == JET_KEEP_OUT and th["free_fall_interp"] == "vertex"
    np.testing.assert_allclose(m["base_p"], BASE, atol=1e-12)
    assert float(m["base_yaw_deg"]) == 90.0


def test_the_throw_is_the_glide_throw_0p15_m_higher(m, t3):
    """The reach and the hold are T3's translated: the base and the pinch frame both 0.15 m higher, the same relative targets, so
    the same IK solution at every frame to the hold's end (the thrust differs by the vertical end speed). The phases are T3's."""
    f_hold_end = int(round(T_THRUST0 * FPS))
    np.testing.assert_allclose(m["joint_q"][:f_hold_end + 1], t3["joint_q"][:f_hold_end + 1], atol=2e-8)
    np.testing.assert_allclose(m["pinch_p"][:f_hold_end + 1], t3["pinch_p"][:f_hold_end + 1] + [0.0, 0.0, 0.15], atol=1e-12)
    np.testing.assert_allclose(m["base_p"], t3["base_p"] + [0.0, 0.0, 0.15], atol=1e-12)
    assert [str(n) for n in m["phase_names"]] == [str(n) for n in t3["phase_names"]]
    np.testing.assert_array_equal(m["phase_start_s"], t3["phase_start_s"])
    np.testing.assert_array_equal(m["phase_end_s"], t3["phase_end_s"])
    np.testing.assert_allclose(m["home_p"], [0.85, 1.0, 1.05], atol=1e-12)
    np.testing.assert_allclose(m["hold_p"], HOLD_P, atol=1e-12)
    assert len(m["t"]) == 76 and float(m["t_release"]) == T_R


def test_thrust_profile_with_a_vertical_end_velocity(m):
    """The pinch frame over the thrust: x the quintic from rest to (0.5 m, 2.8 cos 5 deg, zero acceleration) in 0.35 s, z the quintic
    from rest to (0.10 m, 2.8 sin 5 deg, zero acceleration), the pitch a rest-to-rest minimum jerk to 5 deg nose-up; then the release
    state: 2.8 m/s along the nose, (2.7893, 0, 0.2440) m/s, from 25 cm above the axis, no spin."""
    t, p, R = m["t"], m["pinch_p"], m["pinch_R"]
    sel = np.flatnonzero((t >= T_THRUST0 - 1e-12) & (t <= T_R + 1e-12))
    assert len(sel) == 18
    tau = t[sel] - T_THRUST0
    T = T_R - T_THRUST0
    x, _, _ = thrust_xva(tau, T, DX, V_END[0])
    z, _, _ = thrust_xva(tau, T, DZ, V_END[2])
    expected = HOLD_P + np.stack([x, np.zeros_like(x), z], axis=1)
    assert np.abs(p[sel] - expected).max() < 1e-7
    pitch = np.degrees(np.arctan2(R[sel, 2, 0], R[sel, 0, 0]))
    np.testing.assert_allclose(pitch, PITCH_DEG * minjerk(tau / T), atol=1e-9)
    assert np.all(np.diff(p[sel, 2]) >= 0) and np.all(np.diff(p[sel, 0]) > 0)
    x_r, vx_r, ax_r = thrust_xva(np.array([T]), T, DX, V_END[0])
    z_r, vz_r, az_r = thrust_xva(np.array([T]), T, DZ, V_END[2])
    assert x_r[0] == pytest.approx(DX, abs=1e-9) and vx_r[0] == pytest.approx(V_END[0], abs=1e-9) and abs(ax_r[0]) < 1e-9
    assert z_r[0] == pytest.approx(DZ, abs=1e-9) and vz_r[0] == pytest.approx(V_END[2], abs=1e-9) and abs(az_r[0]) < 1e-9
    np.testing.assert_allclose(m["release_p"], RELEASE_P, atol=1e-9)
    np.testing.assert_allclose(m["release_v"], V_END, atol=1e-9)
    assert np.linalg.norm(m["release_v"]) == pytest.approx(SPEED, abs=1e-9)
    np.testing.assert_allclose(m["release_omega"], 0.0, atol=1e-9)
    nose = m["release_R"][:, 0]
    assert abs(np.degrees(np.arctan2(nose[2], nose[0])) - PITCH_DEG) < 1e-6 and abs(nose[1]) < 1e-12
    assert angle_deg(m["release_v"], nose) < 1e-6                              # the velocity is along the chord


def test_hold_pose_and_release_height(m):
    """The hold is 15 cm above the jet's axis (y = z = 1 m), 17.5 cm past the outlet; the release 25 cm above it in z, on the axis
    in y, at x = 1.35 m. The reach: home 10 cm below the hold."""
    t = m["t"]
    hold = np.flatnonzero((t >= 0.5 - 1e-12) & (t <= T_THRUST0 + 1e-12))
    np.testing.assert_allclose(m["pinch_p"][hold], np.tile(HOLD_P, (len(hold), 1)), atol=1e-12)
    np.testing.assert_allclose(m["pinch_R"][hold], np.tile(np.eye(3), (len(hold), 1, 1)), atol=1e-12)
    assert np.abs(m["joint_q"][hold] - m["joint_q"][hold[0]]).max() < 1e-9
    assert m["release_p"][1] == pytest.approx(1.0) and m["release_p"][2] - 1.0 == pytest.approx(0.25)
    assert 1.2 <= m["release_p"][0] <= 1.5


def test_the_hand_holds_the_keel_as_in_s4(m, s4):
    """The grip is S4's: the hand's joints and the wrist's pose in the pinch frame at the hold are equal, so the fingertips'
    clearances to the strip are S4's."""
    f = int(m["phase_first_frame"][1])
    assert f == int(s4["phase_first_frame"][1]) == 25
    np.testing.assert_allclose(m["joint_q"][f][6:], s4["joint_q"][f][6:], atol=1e-12)
    names = [str(n) for n in m["link_names"]]
    w = names.index("right_hand_wrist")

    def grip(z):
        Tp, Tw = np.eye(4), np.eye(4)
        Tp[:3, :3], Tp[:3, 3] = z["pinch_R"][f], z["pinch_p"][f]
        Tw[:3, :3], Tw[:3, 3] = z["link_R"][f, w], z["link_p"][f, w]
        return np.linalg.inv(Tp) @ Tw
    np.testing.assert_allclose(grip(m), grip(s4), atol=2e-7)
    np.testing.assert_allclose(m["contact_local_m"], s4["contact_local_m"], atol=1e-12)


def test_report_is_the_motion(m, rep):
    assert rep["problems"] == []
    assert rep["frames"] == len(m["t"]) and rep["t_release"] == T_R
    assert rep["reach"]["feasible"] and rep["reach"]["wrist_err_mm_max"] < 1e-3 and rep["reach"]["contact_err_mm_max"] < 0.01
    assert rep["throw"]["name"] == "glide2" and rep["throw"]["spec"]["end_elevation_deg"] == ELEV_DEG
    assert rep["base"]["block_h_m"] == BLOCK_H
    tau = np.linspace(0.0, T_R - T_THRUST0, 20001)
    a_x = float(np.abs(thrust_xva(tau, T_R - T_THRUST0, DX, V_END[0])[2]).max())
    a = np.stack([thrust_xva(tau, T_R - T_THRUST0, DX, V_END[0])[2], np.zeros_like(tau),
                  thrust_xva(tau, T_R - T_THRUST0, DZ, V_END[2])[2]], axis=1)
    a_3d = float(np.linalg.norm(a, axis=1).max())
    assert a_x == pytest.approx(12.0, abs=0.01) and a_3d == pytest.approx(12.10, abs=0.01) and a_3d < ACC_MAX
    assert rep["thrust"]["peak_acceleration_m_s2"] == pytest.approx(a_x, abs=1e-3)
    assert rep["thrust"]["peak_acceleration_3d_m_s2"] == pytest.approx(a_3d, abs=1e-3)
    assert rep["end_speed_m_s"]["analytic"] == pytest.approx(SPEED, abs=1e-9)
    assert rep["thrust"]["release_velocity_off_chord_deg"] < 1e-6
    assert rep["thrust"]["release_velocity_elevation_deg"] == pytest.approx(ELEV_DEG, abs=1e-6)
    assert rep["thrust"]["release_pitch_deg"] == pytest.approx(PITCH_DEG, abs=1e-9)
    np.testing.assert_allclose(rep["base"]["position_m"], m["base_p"], atol=1e-12)
    assert rep["arm_to_jet_axis"]["required_m"] == JET_KEEP_OUT


# --------------------------------------------------------------------------- the release and the acceleration
def test_release_velocity_direction_and_peak_acceleration_from_the_keyframes(keys, m, meta):
    """From the strip's keys, the file the scene plays (200 Hz, linear between): the centroid's velocity over the last key interval
    before t_r is 2.8 m/s to 10 %, within 2 deg of the plane's chord (5 deg above the horizon: the elevation of the release velocity
    is the pitch's), the thrust's second differences peak below 25 m/s^2 (12.0 in x, 3.4 in z, 12.1 together), and the keys after
    t_r continue along the release velocity."""
    K = keys["strip"]
    dt = 0.005
    assert K.shape[0] == 481 and K.shape[2] == 3                              # 2.4 s
    cen = K.mean(axis=1)
    k_r, k0 = int(round(T_R / dt)), int(round(T_THRUST0 / dt))
    assert k_r == 210
    v = (cen[k_r] - cen[k_r - 1]) / dt
    assert abs(np.linalg.norm(v) - SPEED) <= SPEED_TOL * SPEED
    assert np.linalg.norm(v) == pytest.approx(SPEED, abs=0.01)
    assert angle_deg(v, chord(PITCH_DEG)) <= CHORD_TOL_DEG
    assert angle_deg(v, chord(PITCH_DEG)) == pytest.approx(0.0, abs=0.02)      # the last 5 ms' mean: 0.007 deg off
    assert v[2] == pytest.approx(0.244, abs=0.002) and v[0] == pytest.approx(2.789, abs=0.002) and abs(v[1]) < 1e-9
    acc = (cen[k0 + 1:k_r + 2] - 2.0 * cen[k0:k_r + 1] + cen[k0 - 1:k_r]) / dt ** 2
    assert np.linalg.norm(acc, axis=1).max() < ACC_MAX and np.linalg.norm(acc, axis=1).max() > 11.0
    assert np.abs(acc[:, 2]).max() == pytest.approx(3.4, abs=0.1)
    for k in (k_r + 1, k_r + 10, k_r + 100):                                   # past t_r: along release_v
        np.testing.assert_allclose((cen[k] - cen[k_r]) / ((k - k_r) * dt), m["release_v"], atol=1e-9)
    rel = meta["glide"]["release"]                                             # the record agrees with this
    assert rel["speed_m_s"] == pytest.approx(np.linalg.norm(v), abs=1e-9)
    assert rel["peak_acceleration_m_s2"] == pytest.approx(np.linalg.norm(acc, axis=1).max(), abs=1e-6)
    assert rel["target_speed_m_s"] == SPEED and rel["peak_acceleration_limit_m_s2"] == ACC_MAX
    assert rel["pitch_deg"] == pytest.approx(PITCH_DEG, abs=1e-9)
    np.testing.assert_allclose(rel["velocity_m_s"], v, atol=1e-12)


def test_strip_keys_are_the_pinch_frames_rigid_motion(keys, m):
    """Until t_r the strip's 37 vertices move rigidly with the pinch frame (the plane rides it); key 0 is the plane's rest
    strip placed at home."""
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V = np.array([[float(x) for x in line.split()[1:4]] for line in open(os.path.join(ASSET, rec["obj"])) if line.startswith("v ")])
    S = np.asarray(rec["held_strip"]["vertices"])
    c = m["pinch_in_plane_m"]
    K = keys["strip"]
    for k in (100, 140, 175, 200, 210):                                        # hold, thrust, release
        f = int(round(k * 0.005 * FPS))
        if abs(f / FPS - k * 0.005) < 1e-12:
            R, p = m["pinch_R"][f], m["pinch_p"][f]
            np.testing.assert_allclose(K[k], (V[S] - c) @ R.T + p, atol=1e-9)
    np.testing.assert_allclose(K[0], V[S] + (m["pinch_p"][0] - c), atol=1e-12)


# ------------------------------------------------------------------------------------------- the robot
def test_joint_limits_and_margins(m, urdf):
    lim = {j["name"]: (j["lower"], j["upper"]) for j in urdf["joints"] if j["type"] == "revolute"}
    names = [str(n) for n in m["joint_names"]]
    lo = np.array([lim[urdf_joint_name(n)][0] for n in names])
    hi = np.array([lim[urdf_joint_name(n)][1] for n in names])
    q = m["joint_q"]
    bad = np.argwhere((q < lo - 1e-9) | (q > hi + 1e-9))
    assert len(bad) == 0, [(int(f), names[j], float(q[f, j])) for f, j in bad[:5]]
    margin = np.degrees(np.minimum(q[:, :6] - lo[:6], hi[:6] - q[:, :6]))
    assert margin.min() > 20.0, f"an arm joint is {margin.min():.1f} deg from its limit"         # 27.2 deg, as the study found


def test_link_transforms_follow_the_joints(m, urdf):
    names = [str(n) for n in m["joint_names"]]
    col = {urdf_joint_name(n): i for i, n in enumerate(names)}
    links = [str(n) for n in m["link_names"]]
    for f in range(0, len(m["t"]), 9):
        T = {"world": m["base_T"]}
        pending = list(urdf["joints"])
        while pending:
            j = pending.pop(0)
            if j["parent"] not in T:
                pending.append(j)
                continue
            Tj = T[j["parent"]] @ j["T"]
            if j["type"] == "revolute":
                a, th = j["axis"] / np.linalg.norm(j["axis"]), m["joint_q"][f, col[j["name"]]]
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                Rq = np.eye(4)
                Rq[:3, :3] = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
                Tj = Tj @ Rq
            T[j["child"]] = Tj
        assert set(T) == set(links)
        for k, name in enumerate(links):
            np.testing.assert_allclose(m["link_R"][f, k], T[name][:3, :3], atol=2e-6)
            np.testing.assert_allclose(m["link_p"][f, k], T[name][:3, 3], atol=2e-6)


def test_realized_pinch_frame(m):
    """The contact points of the fingertips (their link transforms and local points) have the pinch frame's origin as their
    midpoint, the thumb -> index line along its y, at every attached frame."""
    links = [str(n) for n in m["link_names"]]
    att = np.flatnonzero(m["attached"])
    C = [np.einsum("fij,j->fi", m["link_R"][att, links.index(str(n))], m["contact_local_m"][j])
         + m["link_p"][att, links.index(str(n))] for j, n in enumerate(m["contact_link"])]
    assert np.linalg.norm(0.5 * (C[0] + C[1]) - m["pinch_p"][att], axis=1).max() < 1e-3
    u = (C[1] - C[0]) / np.linalg.norm(C[1] - C[0], axis=1)[:, None]
    ang = np.degrees(np.arccos(np.clip(np.einsum("fi,fi->f", u, m["pinch_R"][att, :, 1]), -1.0, 1.0)))
    assert ang.max() < 1.0


@pytest.fixture(scope="module")
def tip_distances(m, urdf, plane):
    """Fingertip -> strip faces (less xi) at every third frame: while attached, the strip rides the pinch frame."""
    out = {}
    S = plane["strip_faces"]
    for f in range(0, int(np.flatnonzero(m["attached"])[-1]) + 1, 3):
        for j, d in enumerate(("thumb", "index")):
            X = np.vstack([world_points(m, urdf, f, link) for link in TIPS[d]])
            out[(f, j)] = min_dist(to_plane(m, X, m["pinch_R"][f], m["pinch_p"][f]), plane["V"], S, cutoff=0.01).min() - plane["xi"]
    return out


def test_fingertips_pinch_the_strip_until_release(tip_distances):
    d = np.array(list(tip_distances.values()))
    assert d.min() >= 1.2e-3 and d.max() <= 3.2e-3, f"{1e3 * d.min():.3f}..{1e3 * d.max():.3f} mm from the strip's faces"


def test_arm_distance_from_the_jet_axis(m, urdf, rep):
    """Every arm link's distance from the jet's axis downstream of the outlet, on the mesh faces: 0.09 m at least (this throw's
    rule: the wrist link, link5, passes the axis' height 0.0966 m from it from the reach on, whatever the base, with the grip and the
    pinch 15 to 25 cm above the axis), neither the glide throw's 0.10 m nor S4's 0.15 m; the report records the same."""
    links = [str(n) for n in m["link_names"]]
    d = np.array([[jet_axis_distance(urdf["visuals"][n] @ m["link_R"][f, links.index(n)].T + m["link_p"][f, links.index(n)],
                                     urdf["faces"][n]) for n in ARM] for f in range(len(m["t"]))])
    f, j = np.unravel_index(np.argmin(d), d.shape)
    assert d[f, j] >= JET_KEEP_OUT, f"{ARM[j]} comes {d[f, j]:.4f} m from the jet's axis at frame {f}"
    assert d[f, j] < 0.10 and d[f, j] == pytest.approx(0.0966, abs=1e-3)       # documents the accepted shortfall
    assert ARM[j] == "right_link5"
    assert abs(rep["arm_to_jet_axis"]["min_m"] - d[f, j]) < 1e-6 and rep["arm_to_jet_axis"]["frame"] == f
    assert rep["arm_to_jet_axis"]["link"] == ARM[j][len("right_"):]
    assert d[m["t"] >= T_R + 0.05].min() >= 0.0 and d[int(round(T_R * FPS))].min() > 0.13        # 0.1376 m at the release


def test_follow_through_then_retract(m):
    """After t_r: the pinch frame moves on the released plane's own path for 0.05 s, in the release orientation, then retracts to
    rest 0.2 m back and 0.2 m lower than the follow-through's end; the thumb and index have spread."""
    t = m["t"]
    tau = t - T_R
    fol = np.flatnonzero((tau > 0) & (tau <= 0.05 + 1e-12))
    assert len(fol) == 3                                                       # 1.06, 1.08, 1.10 s
    path = m["release_p"] + np.outer(tau[fol], m["release_v"]) + 0.5 * np.outer(tau[fol] ** 2, G)
    np.testing.assert_allclose(m["pinch_p"][fol], path, atol=1e-12)
    np.testing.assert_allclose(m["pinch_R"][fol], np.tile(m["release_R"], (len(fol), 1, 1)), atol=1e-12)
    p_f = m["release_p"] + 0.05 * m["release_v"] + 0.5 * 0.05 ** 2 * G
    np.testing.assert_allclose(m["pinch_p"][-1], p_f + np.array([-0.2, 0.0, -0.2]), atol=1e-12)
    np.testing.assert_allclose(m["pinch_p"][-1], m["pinch_p"][-2], atol=2e-3)                 # at rest (the last 20 ms)
    links = [str(n) for n in m["link_names"]]
    C = [np.einsum("fij,j->fi", m["link_R"][:, links.index(str(n))], m["contact_local_m"][j])
         + m["link_p"][:, links.index(str(n))] for j, n in enumerate(m["contact_link"])]
    gap = np.linalg.norm(C[1] - C[0], axis=1)
    f_r = int(np.flatnonzero(m["attached"])[-1])
    f_open = int(np.flatnonzero(tau >= 0.05 - 1e-12)[0])
    assert f_open == fol[-1]
    assert gap[f_open] - gap[f_r] > 0.9 * 0.03 - 1e-3 and np.allclose(gap[f_open:], gap[f_open], atol=1e-6)


# ------------------------------------------------------------------------------- the block under the base
def test_base_stands_on_a_block_on_the_table(m, meta, urdf):
    """The base at (1.25, 0.62, 0.55) m: its mesh's underside (recomputed from the URDF's base visual and the base transform) is the
    block's top, 0.15 m over the table's top (0.4063 m, the stage's: the left arm, table_top.obj and S4's bake assume it); the base's
    footprint (0.2 x 0.07 m) lies in the block's top (0.2 m square, centred on the base), the block on the table's top (x, y 0.3 -
    1.7 m)."""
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
    assert Xb[:, 0].min() >= lo[0] - 1e-6 and Xb[:, 0].max() <= hi[0] + 1e-6                   # the base lies on the block's top
    assert Xb[:, 1].min() >= lo[1] - 1e-6 and Xb[:, 1].max() <= hi[1] + 1e-6
    assert np.all(lo[:2] >= 0.3) and np.all(hi[:2] <= 1.7)                                     # the block is on the table
    assert meta["pedestal"]["top_z_m"] == pytest.approx(under, abs=1e-6)                       # the pedestal record: the base's underside
    assert b["air_solid"] is False and b["height_m"] == BLOCK_H and b["side_m"] == BLOCK_SIDE


def test_block_is_a_closed_box_mesh_and_a_static_collider(meta):
    """block_glide2.obj: 8 vertices on the block's corners (float32 rounding), 12 triangles wound outward, every edge shared by two
    faces; it is the fourth static collider, after the table's, with the table's friction and no thickness."""
    V, F = read_obj(os.path.join(ASSET, meta["block"]["collider"]["obj"]))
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
    assert block == dict(name="block", type="tri", file="block_glide2.obj", thickness=0.0, friction=table["friction"])
    top = read_obj(os.path.join(ASSET, "table_top.obj"))[0]
    assert top[:, 2].max() == pytest.approx(lo[2], abs=1e-6)                                   # the block stands on the table's top


# ----------------------------------------------------------------------------------------------- the stage
def test_right_hand_and_arm_are_clear_of_the_left_arm(keys, m, meta):
    """The right hand and arm (the baked collider and arm, their keys interpolated at 200 Hz) at least 0.1 m from the left hand
    collider and arm (static): by samples on the left faces (4 mm) and the right vertices, the arm's 12 mm cell allowed for."""
    VL, FL = read_obj(os.path.join(ASSET, "hand_left.obj"))
    VA, FA = read_obj(os.path.join(ASSET, "arm_left.obj"))
    tree = cKDTree(np.vstack([surface_points(VL, FL, 0.004), surface_points(VA, FA, 0.004)]))
    d_min = min(float(tree.query(Y)[0].min()) for _, Y in right_path(keys, len(m["t"])))
    assert d_min - 0.02 >= RIGHT_KEEP_OUT, f"the right arm's path comes {d_min:.3f} m from the left arm"
    rp = meta["left"]["clearance"]["right_arm_path"]
    assert rp["required_m"] == RIGHT_KEEP_OUT and rp["min_m"] >= RIGHT_KEEP_OUT
    assert rp["vertex_pairs_m"] == pytest.approx(d_min, abs=1e-3)


def test_right_hand_and_arm_are_clear_of_the_dryer(keys, m, meta):
    """Likewise from the dryer's mesh (the barrel, the nozzle, the handle): at least 0.1 m over the whole throw (0.122 m)."""
    Vd, Fd = read_obj(os.path.join(ASSET, "dryer.obj"))
    tree = cKDTree(surface_points(Vd, Fd, 0.004))
    best = (np.inf, 0.0)
    for t, Y in right_path(keys, len(m["t"])):
        d = float(tree.query(Y)[0].min())
        if d < best[0]:
            best = (d, t)
    assert best[0] - 0.02 >= RIGHT_KEEP_OUT, f"the right arm's path comes {best[0]:.3f} m from the dryer at t = {best[1]:.2f} s"
    rd = meta["glide"]["right_arm_dryer"]
    assert rd["required_m"] == RIGHT_KEEP_OUT and rd["min_m"] >= RIGHT_KEEP_OUT
    assert rd["vertex_pairs_m"] == pytest.approx(best[0], abs=1e-3)


def test_carried_plane_is_clear_of_the_dryer_and_the_left_arm(m, meta):
    """The plane carried by the pinch frame until t_r (its rest mesh) stays off the dryer (5.2 cm: the held plane 15 cm above the
    axis, more than the glide throw's 2.9 cm) and the left hand and arm (13.8 cm), at every 20 ms."""
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V = np.array([[float(x) for x in line.split()[1:4]] for line in open(os.path.join(ASSET, rec["obj"])) if line.startswith("v ")])
    Vd, Fd = read_obj(os.path.join(ASSET, "dryer.obj"))
    VL, FL = read_obj(os.path.join(ASSET, "hand_left.obj"))
    VA, FA = read_obj(os.path.join(ASSET, "arm_left.obj"))
    td = cKDTree(surface_points(Vd, Fd, 0.004))
    tl = cKDTree(np.vstack([surface_points(VL, FL, 0.004), surface_points(VA, FA, 0.004)]))
    c = m["pinch_in_plane_m"]
    dd, dl = np.inf, np.inf
    for f in np.flatnonzero(m["attached"]):
        X = (V - c) @ m["pinch_R"][f].T + m["pinch_p"][f]
        dd, dl = min(dd, float(td.query(X)[0].min())), min(dl, float(tl.query(X)[0].min()))
    assert dd > 0.04 and dl > 0.1, f"the plane comes {dd:.3f} m from the dryer, {dl:.3f} m from the left arm"
    assert meta["glide"]["carried_plane_dryer"]["min_m"] == pytest.approx(dd, abs=0.005)
    assert meta["left"]["clearance"]["plane_until_release"]["min_m"] >= 0.1


def _box_distance(X, lo, hi):
    return np.linalg.norm(np.maximum(np.maximum(np.asarray(lo) - X, X - np.asarray(hi)), 0.0), axis=1)


def test_right_arm_and_hand_clear_the_table_and_the_block(keys, meta):
    """The baked right arm beyond link1 and the hand collider, over their keys, are more than 2 cm from the table's box and from the
    block's box (the base and link1 stand on the block; the arm beyond them is 8.2 cm from it at the nearest, 23 cm over the table)."""
    top = meta["table"]["top_z_m"]
    assert float(keys["hand"][:, :, 2].min()) > top + 0.1
    a, b = meta["arm"]["links"]["right_base"]["vertices"], meta["arm"]["links"]["right_link1"]["vertices"]
    skip = np.zeros(keys["arm"].shape[1], bool)
    skip[a[0]:a[1]] = skip[b[0]:b[1]] = True                                                   # the base and link1
    arm = keys["arm"][:, ~skip].reshape(-1, 3).astype(float)
    hand = keys["hand"].reshape(-1, 3).astype(float)
    lo_b, hi_b = meta["block"]["box_m"]
    lo_t, hi_t = meta["table"]["top_box_m"]
    d_block = min(float(_box_distance(arm, lo_b, hi_b).min()), float(_box_distance(hand, lo_b, hi_b).min()))
    d_table = min(float(_box_distance(arm, lo_t, hi_t).min()), float(_box_distance(hand, lo_t, hi_t).min()))
    assert d_block > 0.05 and d_table > 0.15
    g = meta["glide"]
    assert g["right_arm_block"]["required_m"] == 0.02
    assert min(g["right_arm_block"]["arm_min_m"], g["right_arm_block"]["hand_min_m"]) == pytest.approx(d_block, abs=1e-6)
    assert g["right_arm_table"]["arm_min_above_top_m"] > 0.2 and g["right_arm_table"]["arm_min_above_top_m"] == pytest.approx(
        float(keys["arm"][:, ~skip, 2].min()) - top, abs=1e-6)


def test_the_flight_clears_the_table_and_the_block(m, meta):
    """The released plane, ballistic from the release state (no air), against the table's box and the block's box: the nearest any
    vertex comes is far more than 5 cm (the release is 0.7 m over the table, the block 0.28 m to the side), and its lowest vertex is
    0.7 m above the table's top when the tail passes the far edge (x = 1.7 m)."""
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V = np.array([[float(x) for x in line.split()[1:4]] for line in open(os.path.join(ASSET, rec["obj"])) if line.startswith("v ")])
    c = m["pinch_in_plane_m"]
    lo_t, hi_t = np.array([0.3, 0.3, TABLE_TOP - 0.02]), np.array([TABLE_FAR_X, TABLE_FAR_X, TABLE_TOP])
    lo_b, hi_b = meta["block"]["box_m"]
    gap_t = gap_b = np.inf
    h_tail = None
    for tau in np.arange(0.0, 0.8, 0.0025):
        X = (V - c) @ m["release_R"].T + m["release_p"] + m["release_v"] * tau + 0.5 * G * tau * tau
        if X[:, 2].min() <= FLOOR_Z:
            break
        gap_t = min(gap_t, float(_box_distance(X, lo_t, hi_t).min()))
        gap_b = min(gap_b, float(_box_distance(X, lo_b, hi_b).min()))
        if h_tail is None and X[:, 0].min() >= TABLE_FAR_X:
            h_tail = float(X[:, 2].min() - TABLE_TOP)
    assert gap_t >= 0.05 and gap_t > 0.4 and gap_b >= 0.05 and gap_b > 0.5
    assert h_tail is not None and h_tail >= 0.5
    g = meta["glide"]
    assert g["flight_over_table"]["required_m"] == 0.05 and g["flight_over_table"]["min_gap_m"] == pytest.approx(gap_t, abs=0.01)
    assert g["flight_over_table"]["lowest_vertex_above_top_when_tail_passes_m"] == pytest.approx(h_tail, abs=0.01)
    assert g["flight_over_block"]["min_gap_m"] == pytest.approx(gap_b, abs=0.01)


def test_record_lists_the_glide2_throw(meta):
    """hand_meta_glide2.json is the bake's record with the stage: S4's schema, the *_glide2 file names, the keys that cover 2.4 s,
    the scene's entries, the stage's sections and the block's."""
    assert meta["hand"]["obj"] == "hand_right_glide2.obj" and meta["hand"]["keyframes"] == "hand_right_glide2_kf.npy"
    assert meta["strip"]["keyframes"] == "plane_held_glide2_kf.npy" and meta["arm"]["keyframes"] == "arm_right_glide2_kf.npy"
    assert meta["t_r"] == T_R and meta["n_frames"] == 121 and meta["strip"]["n_frames"] == 481
    assert meta["motion"] == "throw_motion_glide2.npz"
    sc = meta["scene"]
    assert sc["hand_collider"]["file"] == "hand_right_glide2.obj" and sc["hand_collider"]["motion"]["file"] == "hand_right_glide2_kf.npy"
    assert sc["held_strip"]["motion"]["file"] == "plane_held_glide2_kf.npy" and sc["held_strip"]["release_time"] == T_R
    assert meta["clearance"]["strip"]["min_m"] >= 1.2e-3 and meta["clearance"]["plane_free_fall"]["min_m"] >= 1.2e-3
    assert meta["glide"]["throw"]["name"] == "glide2" and meta["glide"]["throw"]["block_h"] == BLOCK_H
    for name in (meta["hand"]["obj"], meta["hand"]["keyframes"], meta["arm"]["obj"], meta["arm"]["keyframes"],
                 meta["strip"]["keyframes"], meta["block"]["collider"]["obj"], "hand_left.obj", "arm_left.obj", "table_top.obj"):
        assert os.path.isfile(os.path.join(ASSET, name)), name


# ------------------------------------------------------------------------- the generator's schedule (numpy only)
def test_schedule_follows_the_quintics_for_any_numbers():
    """gen_throw_motion.Schedule (importable without the robot stack): the pinch frame over the thrust against the quintics solved
    here from the end conditions, in x and in z, for the glide2 throw and for other (d, dz, T, v, elevation); the pitch rest to
    rest; the state at the release."""
    import gen_throw_motion as gtm
    for d, dz, T, v, el in ((0.5, 0.10, 0.35, 2.8, 5.0), (0.4, 0.2, 0.3, 2.0, 10.0), (0.6, 0.05, 0.45, 3.0, 2.5)):
        phases = (("reach", 0.0, 0.5), ("hold", 0.5, 0.7), ("thrust", 0.7, 0.7 + T), ("release", 0.7 + T, 0.7 + T),
                  ("follow-through", 0.7 + T, 0.75 + T), ("retract", 0.75 + T, 0.75 + T + 0.4))
        th = dataclasses.replace(gtm.GLIDE2, phases=phases, t_release=0.7 + T, t_end=0.75 + T + 0.4, end_speed=v, thrust_dx=d,
                                 thrust_dz=dz, end_elevation_deg=el)
        s = gtm.Schedule(np.array(th.hold_p) + np.array(th.home_offset), None, th)
        vx, vz = v * np.cos(np.radians(el)), v * np.sin(np.radians(el))
        for tau in np.linspace(0.0, T, 29):
            x, ux, _ = thrust_xva(tau, T, d, vx)
            z, uz, _ = thrust_xva(tau, T, dz, vz)
            R, p, vv, om = s.carry(0.7 + tau)
            assert p[0] - th.hold_p[0] == pytest.approx(x, abs=1e-12) and vv[0] == pytest.approx(ux, abs=1e-12)
            assert p[2] - th.hold_p[2] == pytest.approx(z, abs=1e-12) and vv[2] == pytest.approx(uz, abs=1e-12)
            assert np.degrees(np.arctan2(R[2, 0], R[0, 0])) == pytest.approx(th.pitch_deg * minjerk(tau / T), abs=1e-9)
        R, p, vv, om = s.carry(0.7 + T)
        assert p == pytest.approx(np.array(th.hold_p) + [d, 0.0, dz], abs=1e-12)
        assert vv == pytest.approx([vx, 0.0, vz], abs=1e-12) and om == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)
        tau, a = gtm.thrust_acceleration(s)                                    # the thrust's acceleration from the same polynomials
        assert a[0] == pytest.approx([a[0, 0], 0.0, a[0, 2]]) and abs(a[-1, 0]) < 1e-9 and abs(a[-1, 2]) < 1e-9


def test_without_an_end_elevation_the_rise_is_the_rest_to_rest_minimum_jerk():
    """end_elevation_deg 0 (S4's and the glide throw's): the Schedule is what it was, z the rest-to-rest minimum jerk, x the quintic
    to the whole end speed, bit for bit the committed motions (test_throw_glide.py and test_throw_motion.py read them); the
    glide2 throw is the glide throw's numbers with the end elevation, the hold, the base, the keep-out and the block."""
    import gen_throw_motion as gtm
    assert gtm.GLIDE.end_elevation_deg == 0.0 and gtm.S4.end_elevation_deg == 0.0 and gtm.GLIDE.block_h == gtm.S4.block_h == 0.0
    s = gtm.Schedule(np.array(gtm.GLIDE.hold_p) + np.array(gtm.GLIDE.home_offset), None, gtm.GLIDE)
    assert s.c_th_z is None
    for tau in (0.0, 0.1, 0.2, 0.35):
        R, p, v, om = s.carry(0.7 + tau)
        assert p[2] - 1.0 == pytest.approx(0.10 * minjerk(tau / 0.35), abs=1e-15)
    diff = {k for k in dataclasses.asdict(gtm.GLIDE) if getattr(gtm.GLIDE, k) != getattr(gtm.GLIDE2, k)}
    assert diff == {"name", "hold_p", "end_elevation_deg", "base", "jet_keep_out", "block_h", "motion_file", "report_file"}


def test_a_throw_record_leaves_out_the_new_fields_at_their_defaults():
    """Throw.to_dict leaves out end_elevation_deg and block_h at 0, so that S4's and the glide throw's records (the committed
    throw_json strings, the reports) are what they were; a throw with them reads back the same."""
    import gen_throw_motion as gtm
    for th in (gtm.S4, gtm.GLIDE):
        assert "end_elevation_deg" not in th.to_dict() and "block_h" not in th.to_dict()
    with np.load(os.path.join(ASSET, "throw_motion_glide.npz")) as z:
        assert json.dumps(gtm.GLIDE.to_dict()) == str(z["throw_json"])
    d = gtm.GLIDE2.to_dict()
    assert d["end_elevation_deg"] == 5.0 and d["block_h"] == 0.15
    for th in (gtm.S4, gtm.GLIDE, gtm.GLIDE2):
        assert gtm.Throw.from_dict(json.loads(json.dumps(th.to_dict()))) == th
    with np.load(os.path.join(ASSET, "throw_motion_glide2.npz")) as z:
        assert gtm.throw_of_motion({"throw_json": z["throw_json"]}) == gtm.GLIDE2
        assert json.dumps(gtm.GLIDE2.to_dict()) == str(z["throw_json"])


def test_check_refuses_a_release_off_the_chord(rep):
    """gen_throw_motion.check: a release along the nose (an end elevation) is refused when its velocity is more than 2 deg off the
    chord; the report of the committed motion passes; a throw with no end elevation is not judged on the angle."""
    import gen_throw_motion as gtm
    assert gtm.check(rep, gtm.GLIDE2) == []
    bad = copy.deepcopy(rep)
    bad["thrust"]["release_velocity_off_chord_deg"] = 2.5
    assert any("off the plane's chord" in p for p in gtm.check(bad, gtm.GLIDE2))
    bad["thrust"]["release_velocity_off_chord_deg"] = 1.9
    assert gtm.check(bad, gtm.GLIDE2) == []
    bad["thrust"]["release_velocity_off_chord_deg"] = 5.0
    assert not any("chord" in p for p in gtm.check(bad, gtm.GLIDE))
