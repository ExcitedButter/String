"""Tests of the glide throw (S5 Task 3): the IK throw that releases the clip plane at 2.8 m/s, on the committed files
(asset/aero/throw_motion_glide.npz and its report, the bake's hand_right_glide*.*, plane_held_glide_kf.npy,
hand_meta_glide.json) and recomputed here, not by the tools (tool/plane/gen_throw_motion.py is not imported; bake_hand.Proximity,
the exact mesh distance that test_bake_hand.py checks against sampling, is). The thrust's profile is the quintic
(minimum jerk) written out here, the release speed and the peak acceleration are read from the keyframes the scene plays, the robot's
kinematics from the URDF, the clearances from the baked meshes. No GPU, no newton or warp.

    uv run --project tool/plane python -m pytest tool/plane/test_throw_glide.py

The bounds (doc/aero-s5-glide-plan.md Ruling 2 and the controller's notes of Task 3): the release at 2.8 +- 10 % m/s with a peak
acceleration of 25 m/s^2 at most, 5 deg nose-up, on the jet's axis in y and 10 cm above it in z; the right hand and arm 0.1 m from
the left arm and the dryer at every frame; the arm 0.10 m from the jet's axis (S4's 0.15 m is met until the late thrust: the pinch 10
cm higher puts the wrist link level with the axis); the flight clears the table's far edge by 5 cm.
"""
from __future__ import annotations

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
from test_throw_motion import (ARM, TIPS, WINDOW, jet_axis_distance, min_dist, plane, to_plane, urdf,  # noqa: E402,F401
                               urdf_joint_name, world_points)

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
FPS = 50.0
HOLD_P = np.array([0.85, 1.0, 1.0])                  # the pinch frame in the hold: on the jet's axis, 17.5 cm past the outlet
RELEASE_P = np.array([0.85 + 0.5, 1.0, 1.10])        # 10 cm above the axis, after a 0.5 m thrust
T_THRUST0, T_R, T_END = 0.7, 1.05, 1.5
SPEED, SPEED_TOL, ACC_MAX = 2.8, 0.10, 25.0
DX, PITCH_DEG, DZ = 0.5, 5.0, 0.10
RIGHT_KEEP_OUT, JET_KEEP_OUT, S4_JET_KEEP_OUT = 0.10, 0.10, 0.15
TABLE_TOP, TABLE_FAR_X, FLOOR_Z = 0.4063, 1.7, 0.0625
G = np.array([0.0, 0.0, -9.81])


# ----------------------------------------------------------------------------------------------- data
@pytest.fixture(scope="module")
def m():
    with np.load(os.path.join(ASSET, "throw_motion_glide.npz")) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def s4():
    with np.load(os.path.join(ASSET, "throw_motion.npz")) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def meta():
    with open(os.path.join(ASSET, "hand_meta_glide.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def rep():
    with open(os.path.join(ASSET, "throw_motion_glide_report.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def keys():
    return {k: np.load(os.path.join(ASSET, f)) for k, f in
            (("hand", "hand_right_glide_kf.npy"), ("arm", "arm_right_glide_kf.npy"), ("strip", "plane_held_glide_kf.npy"))}


def minjerk(s):
    s = np.clip(s, 0.0, 1.0)
    return s ** 3 * (10.0 - 15.0 * s + 6.0 * s * s)


def thrust_xva(tau, T=T_R - T_THRUST0, d=DX, v=SPEED):
    """The minimum-jerk path from rest to (d, v, zero acceleration) in T: the quintic c3 t^3 + c4 t^4 + c5 t^5 (c0 = c1 = c2 = 0),
    solved from the end conditions; x, its velocity and acceleration at the times tau."""
    A = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
    c3, c4, c5 = np.linalg.solve(A, [d, v, 0.0])
    tau = np.asarray(tau, float)
    return (c3 * tau ** 3 + c4 * tau ** 4 + c5 * tau ** 5, 3 * c3 * tau ** 2 + 4 * c4 * tau ** 3 + 5 * c5 * tau ** 4,
            6 * c3 * tau + 12 * c4 * tau ** 2 + 20 * c5 * tau ** 3)


# ---------------------------------------------------------------------------------------- the throw's record
def test_the_motion_records_its_throw(m, s4):
    """throw_json is the glide throw's numbers (the committed S4 motion has none: it is the default of the tools)."""
    assert "throw_json" not in s4
    th = json.loads(str(m["throw_json"]))
    assert th["name"] == "glide"
    assert th["hold_p"] == [0.85, 1.0, 1.0] and th["thrust_dz"] == DZ and th["pitch_deg"] == PITCH_DEG
    assert th["end_speed"] == SPEED and th["t_release"] == T_R and th["thrust_dx"] == DX
    assert th["base"] == [1.25, 0.62, 0.4] and th["grip"] == "throw_motion.npz" and th["peak_acc_max"] == ACC_MAX
    assert th["jet_keep_out"] == JET_KEEP_OUT and th["free_fall_interp"] == "vertex"
    np.testing.assert_allclose(m["base_p"], th["base"], atol=1e-12)
    assert float(m["base_yaw_deg"]) == 90.0


def test_phase_table(m):
    names = [str(n) for n in m["phase_names"]]
    assert names == ["reach", "hold", "thrust", "release", "follow-through", "retract"]
    assert list(m["phase_start_s"]) == [0.0, 0.5, 0.7, T_R, T_R, 1.10]
    assert list(m["phase_end_s"]) == [0.5, 0.7, T_R, T_R, 1.10, T_END]
    t = m["t"]
    np.testing.assert_allclose(t, np.arange(len(t)) / FPS, atol=1e-12)
    assert len(t) == 76 and abs(t[-1] - T_END) < 1e-12 and float(m["t_release"]) == T_R and float(m["fps"]) == FPS
    np.testing.assert_array_equal(m["attached"], t <= T_R + 1e-12)
    assert t[m["attached"]][-1] == pytest.approx(1.04)                         # frames 52 and 53 straddle t_r = 1.05
    for (name, a, b), f0, f1 in zip(zip(names, m["phase_start_s"], m["phase_end_s"]), m["phase_first_frame"],
                                    m["phase_last_frame"]):
        if b == a:
            assert f0 == f1 == -1
            continue
        frames = np.arange(f0, f1 + 1)
        assert np.all(t[frames] >= a - 1e-12) and np.all(t[frames] <= b + 1e-12)
        assert f0 == 0 or t[f0 - 1] < a - 1e-12
        assert f1 == len(t) - 1 or t[f1 + 1] >= b - 1e-12


def test_thrust_profile(m):
    """The pinch frame over the thrust: x the minimum-jerk quintic from rest to (0.5 m, 2.8 m/s, zero acceleration) in 0.35 s,
    z a rest-to-rest minimum-jerk rise of 10 cm, the pitch a rest-to-rest minimum jerk to 5 deg nose-up; then the release
    state: 2.8 m/s horizontal, no spin."""
    t, p, R = m["t"], m["pinch_p"], m["pinch_R"]
    sel = np.flatnonzero((t >= T_THRUST0 - 1e-12) & (t <= T_R + 1e-12))
    assert len(sel) == 18                                                      # 0.70, 0.72, .., 1.04 s
    tau = t[sel] - T_THRUST0
    x, _, _ = thrust_xva(tau)
    s = tau / (T_R - T_THRUST0)
    expected = HOLD_P + np.stack([x, np.zeros_like(x), DZ * minjerk(s)], axis=1)
    assert np.abs(p[sel] - expected).max() < 1e-7
    pitch = np.degrees(np.arctan2(R[sel, 2, 0], R[sel, 0, 0]))
    np.testing.assert_allclose(pitch, PITCH_DEG * minjerk(s), atol=1e-9)
    assert np.all(np.diff(p[sel, 2]) >= 0) and np.all(np.diff(p[sel, 0]) > 0)
    x_r, v_r, a_r = thrust_xva(np.array([T_R - T_THRUST0]))
    assert x_r[0] == pytest.approx(DX, abs=1e-9) and v_r[0] == pytest.approx(SPEED, abs=1e-9) and abs(a_r[0]) < 1e-9
    np.testing.assert_allclose(m["release_p"], RELEASE_P, atol=1e-9)
    np.testing.assert_allclose(m["release_v"], [SPEED, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(m["release_omega"], 0.0, atol=1e-9)
    nose = m["release_R"][:, 0]
    assert abs(np.degrees(np.arctan2(nose[2], nose[0])) - PITCH_DEG) < 1e-6 and abs(nose[1]) < 1e-12


def test_hold_pose_and_release_height(m):
    """The hold is S4's height on the jet's axis (y = z = 1 m), 17.5 cm past the outlet (the right hand and arm stay 0.1 m from
    the dryer there); the release is on the axis in y and 10 cm above it in z. The reach: home 10 cm below the hold."""
    t = m["t"]
    hold = np.flatnonzero((t >= 0.5 - 1e-12) & (t <= T_THRUST0 + 1e-12))
    np.testing.assert_allclose(m["pinch_p"][hold], np.tile(HOLD_P, (len(hold), 1)), atol=1e-12)
    np.testing.assert_allclose(m["pinch_R"][hold], np.tile(np.eye(3), (len(hold), 1, 1)), atol=1e-12)
    assert np.abs(m["joint_q"][hold] - m["joint_q"][hold[0]]).max() < 1e-9
    np.testing.assert_allclose(m["home_p"], [0.85, 1.0, 0.9], atol=1e-12)
    np.testing.assert_allclose(m["hold_p"], HOLD_P, atol=1e-12)
    assert m["release_p"][1] == pytest.approx(1.0) and m["release_p"][2] - 1.0 == pytest.approx(0.10)
    assert 1.2 <= m["release_p"][0] <= 1.4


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
    assert rep["reach"]["feasible"] and rep["reach"]["wrist_err_mm_max"] < 1e-3
    assert rep["throw"]["name"] == "glide" and rep["throw"]["spec"]["thrust_dx"] == DX
    tau = np.linspace(0.0, T_R - T_THRUST0, 20001)
    a_peak = float(np.abs(thrust_xva(tau)[2]).max())
    assert a_peak == pytest.approx(12.03, abs=0.01)                            # the quintic's, 5.77 d / T^2 would be 23.6
    assert rep["thrust"]["peak_acceleration_m_s2"] == pytest.approx(a_peak, abs=1e-3)
    assert a_peak < rep["thrust"]["peak_acceleration_3d_m_s2"] < ACC_MAX       # the 10 cm rise adds a little
    assert rep["end_speed_m_s"]["analytic"] == pytest.approx(SPEED, abs=1e-9)
    np.testing.assert_allclose(rep["base"]["position_m"], m["base_p"], atol=1e-12)
    assert rep["arm_to_jet_axis"]["required_m"] == JET_KEEP_OUT


# --------------------------------------------------------------------------- the release and the acceleration
def test_release_speed_and_peak_acceleration_from_the_keyframes(keys, m, meta):
    """From the strip's keys, the file the scene plays (200 Hz, linear between): the centroid's velocity over the last key
    interval before t_r is 2.8 m/s to 10 %, the thrust's second differences peak below 25 m/s^2 (12.0 m/s^2 in x, the 10 cm
    rise adds a little: 3.4 m/s^2 in z at most at the same time), and the keys after t_r continue along the release velocity."""
    K = keys["strip"]
    dt = 0.005
    assert K.shape[0] == 481 and K.shape[2] == 3                              # 2.4 s
    cen = K.mean(axis=1)
    k_r, k0 = int(round(T_R / dt)), int(round(T_THRUST0 / dt))
    assert k_r == 210
    v = (cen[k_r] - cen[k_r - 1]) / dt
    assert abs(np.linalg.norm(v) - SPEED) <= SPEED_TOL * SPEED
    assert np.linalg.norm(v) == pytest.approx(SPEED, abs=0.01) and abs(v[2]) < 0.05
    acc = np.linalg.norm((cen[k0 + 1:k_r + 2] - 2.0 * cen[k0:k_r + 1] + cen[k0 - 1:k_r]) / dt ** 2, axis=1)
    assert acc.max() < ACC_MAX and acc.max() > 11.0
    x_acc = np.abs((cen[k0 + 1:k_r + 2, 0] - 2.0 * cen[k0:k_r + 1, 0] + cen[k0 - 1:k_r, 0]) / dt ** 2)
    assert x_acc.max() == pytest.approx(np.abs(thrust_xva(np.linspace(0.0, T_R - T_THRUST0, 20001))[2]).max(), rel=3e-3)
    for k in (k_r + 1, k_r + 10, k_r + 100):                                   # past t_r: along release_v
        np.testing.assert_allclose((cen[k] - cen[k_r]) / ((k - k_r) * dt), m["release_v"], atol=1e-9)
    rel = meta["glide"]["release"]                                             # the record agrees with this
    assert rel["speed_m_s"] == pytest.approx(np.linalg.norm(v), abs=1e-9)
    assert rel["peak_acceleration_m_s2"] == pytest.approx(acc.max(), abs=1e-6)
    assert rel["target_speed_m_s"] == SPEED and rel["peak_acceleration_limit_m_s2"] == ACC_MAX


def test_strip_keys_are_the_pinch_frames_rigid_motion(keys, m):
    """Until t_r the strip's 37 vertices move rigidly with the pinch frame (the plane rides it); key 0 is the plane's rest
    strip placed at home."""
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V = np.array([[float(x) for x in line.split()[1:4]] for line in open(os.path.join(ASSET, rec["obj"])) if line.startswith("v ")])
    S = np.asarray(rec["held_strip"]["vertices"])
    c = m["pinch_in_plane_m"]
    K = keys["strip"]
    for k in (0, 100, 140, 175, 200, 210):                                     # reach, hold, thrust, release
        t = k * 0.005
        if t <= 0.5:
            continue
        f = int(round(t * FPS))
        if abs(f / FPS - t) < 1e-12:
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
    assert margin.min() > 20.0, f"an arm joint is {margin.min():.1f} deg from its limit"         # 27.2 deg: base (1.25, 0.62)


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


def test_base_is_on_the_table_and_the_pedestals_height(m, meta):
    """The base at (1.25, 0.62, 0.4) m: its footprint inside the table's top (x, y 0.3 - 1.7 m) and its underside the table's top."""
    np.testing.assert_allclose(m["base_p"], [1.25, 0.62, 0.4], atol=1e-12)
    assert meta["base"]["position_m"] == [1.25, 0.62, 0.4]
    lo, hi = np.array(meta["pedestal"]["base_xy_min_m"]), np.array(meta["pedestal"]["base_xy_max_m"])
    assert np.all(lo >= 0.3) and np.all(hi <= 1.7)
    assert meta["pedestal"]["top_z_m"] == pytest.approx(TABLE_TOP, abs=1e-4)
    assert meta["table"]["top_z_m"] == pytest.approx(meta["pedestal"]["top_z_m"], abs=1e-12)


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
    """Every arm link's distance from the jet's axis downstream of the outlet, on the mesh faces: 0.10 m at least (the glide
    throw's rule); S4's 0.15 m holds through the reach and the hold (0.1537 m: the pinch on the axis, as in S4) and fails as the
    thrust lifts the pinch toward the release height, where the minimum, 0.105 m, is the wrist link level with the axis (the
    pinch is 10 cm above it); the report records the same."""
    links = [str(n) for n in m["link_names"]]
    d = np.array([[jet_axis_distance(urdf["visuals"][n] @ m["link_R"][f, links.index(n)].T + m["link_p"][f, links.index(n)],
                                     urdf["faces"][n]) for n in ARM] for f in range(len(m["t"]))])
    f, j = np.unravel_index(np.argmin(d), d.shape)
    assert d[f, j] >= JET_KEEP_OUT, f"{ARM[j]} comes {d[f, j]:.4f} m from the jet's axis at frame {f}"
    early = d[m["t"] <= 0.75].min()
    assert early >= S4_JET_KEEP_OUT, f"{early:.4f} m through the hold"
    assert d[f, j] < S4_JET_KEEP_OUT                                           # documents the deviation (see the report)
    assert abs(rep["arm_to_jet_axis"]["min_m"] - d[f, j]) < 1e-6 and rep["arm_to_jet_axis"]["frame"] == f
    assert rep["arm_to_jet_axis"]["link"] == ARM[j][len("right_"):]


def test_follow_through_then_retract(m):
    """After t_r: the pinch frame moves on the released plane's own path for 0.05 s, in the release orientation, then
    retracts to rest 0.2 m back and 0.2 m lower than the follow-through's end; the thumb and index have spread."""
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
    f_open = int(np.flatnonzero(tau >= 0.05 - 1e-12)[0])                       # the opening ends at t_r + 0.05 s = 1.10 s
    assert f_open == fol[-1]
    assert gap[f_open] - gap[f_r] > 0.9 * 0.03 - 1e-3 and np.allclose(gap[f_open:], gap[f_open], atol=1e-6)


# ---------------------------------------------------------------------------------------------- the stage
def right_path(keys, n_motion, rate=200.0):
    """The baked right hand and arm vertices at `rate` over the motion, the 50 Hz keys linear between (as the scene plays)."""
    hand, arm = keys["hand"], keys["arm"]
    for t in np.arange(int(round((n_motion - 1) / FPS * rate)) + 1) / rate:
        u = t * FPS
        k = min(int(np.floor(u + 1e-9)), n_motion - 2)
        w = u - k
        yield t, np.vstack([hand[k] * (1 - w) + hand[k + 1] * w, arm[k] * (1 - w) + arm[k + 1] * w]).astype(float)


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
    """Likewise from the dryer's mesh (the barrel, the nozzle, the handle): at least 0.1 m over the whole throw."""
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
    """The plane carried by the pinch frame until t_r (its rest mesh) stays off the dryer (2.9 cm: the tail at the hold, past
    the nozzle's tip) and the left hand and arm (8.7 cm), at every 20 ms."""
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
    assert dd > 0.02 and dl > 0.05, f"the plane comes {dd:.3f} m from the dryer, {dl:.3f} m from the left arm"
    assert meta["glide"]["carried_plane_dryer"]["min_m"] == pytest.approx(dd, abs=0.005)
    assert meta["left"]["clearance"]["plane_until_release"]["min_m"] >= 0.05


def test_right_arm_and_hand_stay_above_the_table(keys, meta):
    top = meta["table"]["top_z_m"]
    assert float(keys["hand"][:, :, 2].min()) > top + 0.1
    arm = keys["arm"]
    assert float(arm[:, :, 2].min()) > top - 1e-5                              # the base mesh's underside is the top
    assert meta["glide"]["right_arm_table"]["arm_min_above_top_m"] > 0.05


def test_the_flight_clears_the_table_by_5_cm(m, meta):
    """The released plane, ballistic from the release state (no air), against the table's box (x, y 0.3 - 1.7 m, the top at
    0.4063 m, 2 cm thick): the nearest any vertex comes is far more than 5 cm (the table is 0.6 m under the release), and its
    lowest vertex is 0.4 m or more above the top when the tail passes the far edge (x = 1.7 m)."""
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V = np.array([[float(x) for x in line.split()[1:4]] for line in open(os.path.join(ASSET, rec["obj"])) if line.startswith("v ")])
    c = m["pinch_in_plane_m"]
    lo, hi = np.array([0.3, 0.3, TABLE_TOP - 0.02]), np.array([TABLE_FAR_X, TABLE_FAR_X, TABLE_TOP])
    gap, h_tail = np.inf, None
    for tau in np.arange(0.0, 0.8, 0.0025):
        X = (V - c) @ m["release_R"].T + m["release_p"] + m["release_v"] * tau + 0.5 * G * tau * tau
        if X[:, 2].min() <= FLOOR_Z:
            break
        gap = min(gap, float(np.linalg.norm(np.maximum(np.maximum(lo - X, X - hi), 0.0), axis=1).min()))
        if h_tail is None and X[:, 0].min() >= TABLE_FAR_X:
            h_tail = float(X[:, 2].min() - TABLE_TOP)
    assert gap >= 0.05 and gap > 0.3
    assert h_tail is not None and h_tail >= 0.3
    fl = meta["glide"]["flight_over_table"]
    assert fl["required_m"] == 0.05 and fl["min_gap_m"] == pytest.approx(gap, abs=0.01)
    assert fl["lowest_vertex_above_top_when_tail_passes_m"] == pytest.approx(h_tail, abs=0.01)


def test_record_lists_the_glide_throw(meta):
    """hand_meta_glide.json is the bake's record with the stage: S4's schema, the *_glide file names, the keys that cover 2.4 s,
    the scene's entries, the stage's sections."""
    assert meta["hand"]["obj"] == "hand_right_glide.obj" and meta["hand"]["keyframes"] == "hand_right_glide_kf.npy"
    assert meta["strip"]["keyframes"] == "plane_held_glide_kf.npy" and meta["arm"]["keyframes"] == "arm_right_glide_kf.npy"
    assert meta["t_r"] == T_R and meta["n_frames"] == 121 and meta["strip"]["n_frames"] == 481
    assert meta["motion"] == "throw_motion_glide.npz"
    sc = meta["scene"]
    assert sc["hand_collider"]["file"] == "hand_right_glide.obj" and sc["hand_collider"]["motion"]["file"] == "hand_right_glide_kf.npy"
    assert sc["held_strip"]["motion"]["file"] == "plane_held_glide_kf.npy" and sc["held_strip"]["release_time"] == T_R
    assert [c["name"] for c in sc["static_colliders"]] == ["hand_left", "dryer", "table"]
    assert meta["clearance"]["strip"]["min_m"] >= 1.2e-3 and meta["clearance"]["plane_free_fall"]["min_m"] >= 1.2e-3
    for name in (meta["hand"]["obj"], meta["hand"]["keyframes"], meta["arm"]["obj"], meta["arm"]["keyframes"],
                 meta["strip"]["keyframes"], "hand_left.obj", "arm_left.obj", "table_top.obj"):
        assert os.path.isfile(os.path.join(ASSET, name)), name


# ------------------------------------------------------------------------- the generator's schedule (numpy only)
def test_schedule_follows_the_quintic_for_any_numbers():
    """gen_throw_motion.Schedule (importable without the robot stack): the pinch frame's x over the thrust against the quintic
    solved here from the end conditions, for the glide throw and for two other (d, T, v); the rise and the pitch rest to rest;
    the state at the release."""
    import dataclasses

    import gen_throw_motion as gtm
    for d, T, v in ((0.5, 0.35, 2.8), (0.4, 0.3, 2.0), (0.6, 0.45, 3.0)):
        phases = (("reach", 0.0, 0.5), ("hold", 0.5, 0.7), ("thrust", 0.7, 0.7 + T), ("release", 0.7 + T, 0.7 + T),
                  ("follow-through", 0.7 + T, 0.75 + T), ("retract", 0.75 + T, 0.75 + T + 0.4))
        th = dataclasses.replace(gtm.GLIDE, phases=phases, t_release=0.7 + T, t_end=0.75 + T + 0.4, end_speed=v, thrust_dx=d)
        s = gtm.Schedule(np.array(th.hold_p) + np.array(th.home_offset), None, th)
        for tau in np.linspace(0.0, T, 29):
            x, vel, _ = thrust_xva(tau, T, d, v)
            R, p, vv, om = s.carry(0.7 + tau)
            assert p[0] - th.hold_p[0] == pytest.approx(x, abs=1e-12) and vv[0] == pytest.approx(vel, abs=1e-12)
            assert p[2] - th.hold_p[2] == pytest.approx(DZ * minjerk(tau / T), abs=1e-12)
            assert np.degrees(np.arctan2(R[2, 0], R[0, 0])) == pytest.approx(PITCH_DEG * minjerk(tau / T), abs=1e-9)
        R, p, vv, om = s.carry(0.7 + T)
        assert p == pytest.approx(np.array(th.hold_p) + [d, 0.0, DZ], abs=1e-12)
        assert vv == pytest.approx([v, 0.0, 0.0], abs=1e-12) and om == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)


def test_the_s4_schedule_is_unchanged(s4):
    """The default throw is S4's: gen_throw_motion.Schedule reproduces every pinch frame of the committed S4 motion to the last
    bit (the quintic from rest to 25 cm and 1.5 m/s, no rise), and a throw serialised and read back is the same throw."""
    import gen_throw_motion as gtm
    s = gtm.Schedule(s4["home_p"], s4["hold_p"])
    assert s.throw is gtm.S4 and gtm.S4.thrust_dz == 0.0 and gtm.S4.thrust_dx == 0.25
    for f, t in enumerate(s4["t"]):
        R, p = s.hand(float(t))
        np.testing.assert_array_equal(R, s4["pinch_R"][f])
        np.testing.assert_array_equal(p, s4["pinch_p"][f])
    for th in (gtm.S4, gtm.GLIDE):
        assert gtm.Throw.from_dict(json.loads(json.dumps(th.to_dict()))) == th
    assert gtm.throw_of_motion(s4) is gtm.S4 and gtm.throw_of_motion({"throw_json": np.array(json.dumps(gtm.GLIDE.to_dict()))}) == gtm.GLIDE
