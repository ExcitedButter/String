"""Tests of the crossing throws (S8 Task 7a; doc/aero-s8-jet-cross.md sec. 5, ruling R17): the heading of gen_throw_motion.Throw and
the four throws cross_h100 .. cross_h109 in the code (gen_throw_motion.THROWS), recomputed here and not by the tools (gen_throw_motion.py is imported for its numpy-only Schedule, Throw and check; no GPU, no newton or warp).

    uv run --project tool/plane python -m pytest tool/plane/test_throw_cross.py

What is proved: at a heading of 0 the Schedule is bit for bit what it was before the heading (the earlier module's formulas, written out
here as the reference, and the committed motions to the bake's 1e-12); at a heading the schedule is the unturned one turned about the
vertical through the hold point; at 20 deg the carried frame reproduces the hand-free crossing scenes' strip keys (gen_teaser_scene.
cross_strip_keys, the scan's) through bake_hand.strip_keys to 1e-12 m, so the staged throw is the measured one; the four throws are the
glide3 throw's record with the hold, the heading, the base of R17's rule, the yaw 110, the block z_H - 1.00 and the keep-out 0.10; their
the tool refuses what the rulings refuse (on the kept rig_h100 report); the hand-free key file the demo's rig_h100 proves against is untouched.

S8's cleanup (Task 9, the owner's choice of the demo rig_h100, 2026-11-04): the crossing throws' committed motions and reports and the
hand-free key files of h103-h109 were removed; their tests went with them, the carried-frame proof runs on h100 (its key file kept as
rig_h100's reference, R27) and the refusals on rig_h100's report.
"""
from __future__ import annotations

import dataclasses
import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import bake_hand  # noqa: E402
import gen_teaser_scene as gts  # noqa: E402
import gen_throw_motion as gtm  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
TAGS = ("h100", "h103", "h106", "h109")
Z_H = {"h100": 1.00, "h103": 1.03, "h106": 1.06, "h109": 1.09}
HEADING = 20.0
HOLD_XY = (1.00, 0.65)
T_R, FPS = 1.05, 50.0
JET_KEEP_OUT = 0.10
V_END = 2.8 * np.array([math.cos(math.radians(5.0)), 0.0, math.sin(math.radians(5.0))])     # (2.7893, 0, 0.2440) m/s along +x


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])


def _load(name):
    with np.load(os.path.join(ASSET, name)) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module")
def g3():
    return _load("throw_motion_glide3.npz")


@pytest.fixture(scope="module", params=TAGS)
def tag(request):
    return request.param


@pytest.fixture(scope="module")
def records():
    return gts.load_records()


# ----------------------------------------------------------------------------------- the heading at 0: bit for bit
def old_schedule(th, home, hold):
    """gen_throw_motion.Schedule as it was before the heading (S5 Task 4c's module), written out: (carry, hand)."""
    ph = dict((n, (a, b)) for n, a, b in th.phases)
    t_reach, t_thrust = ph["reach"], ph["thrust"]
    T_th = t_thrust[1] - t_thrust[0]
    el = np.radians(th.end_elevation_deg)
    c_th = gtm.quintic(0.0, 0.0, 0.0, th.thrust_dx, th.end_speed * np.cos(el), 0.0, T_th)
    c_th_z = gtm.quintic(0.0, 0.0, 0.0, th.thrust_dz, th.end_speed * np.sin(el), 0.0, T_th) if th.end_elevation_deg else None

    def carry(t):
        if t <= t_reach[1]:
            s = t / (t_reach[1] - t_reach[0])
            w = gtm.minjerk(s)
            dw = 30.0 * s * s * (1 - s) ** 2 / (t_reach[1] - t_reach[0]) if 0 < s < 1 else 0.0
            return np.eye(3), home + w * (hold - home), dw * (hold - home), np.zeros(3)
        if t <= t_thrust[0]:
            return np.eye(3), hold.copy(), np.zeros(3), np.zeros(3)
        tau = t - t_thrust[0]
        x, v = gtm.poly(c_th, tau), gtm.poly(c_th, tau, 1)
        s = min(tau / T_th, 1.0)
        a = np.radians(th.pitch_deg) * gtm.minjerk(s)
        da = np.radians(th.pitch_deg) * 30.0 * s * s * (1 - s) ** 2 / T_th if s < 1 else 0.0
        if c_th_z is None:
            z = th.thrust_dz * gtm.minjerk(s)
            vz = th.thrust_dz * 30.0 * s * s * (1 - s) ** 2 / T_th if s < 1 else 0.0
        else:
            z, vz = gtm.poly(c_th_z, tau), gtm.poly(c_th_z, tau, 1)
        return gtm.rot_y(-a), hold + np.array([x, 0.0, z]), np.array([v, 0.0, vz]), np.array([0.0, -da, 0.0])

    R_r, p_r, v_r, _ = carry(th.t_release)
    p_f = p_r + v_r * th.follow_time + 0.5 * gtm.G * th.follow_time ** 2
    v_f = v_r + gtm.G * th.follow_time
    T_x = th.t_end - th.t_release - th.follow_time
    retract = np.asarray(th.retract, float)
    c_rx = gtm.quintic(0.0, v_f[0], gtm.G[0], retract[0], 0.0, 0.0, T_x)
    c_rz = gtm.quintic(0.0, v_f[2], gtm.G[2], retract[2], 0.0, 0.0, th.drop_time)

    def hand(t):
        if t <= th.t_release:
            return carry(t)[:2]
        tau = t - th.t_release
        if tau <= th.follow_time:
            return R_r, p_r + v_r * tau + 0.5 * gtm.G * tau * tau
        s = tau - th.follow_time
        return R_r, p_f + np.array([gtm.poly(c_rx, min(s, T_x)), 0.0, gtm.poly(c_rz, min(s, th.drop_time))])

    return carry, hand


@pytest.mark.parametrize("name", ["throw_motion.npz", "throw_motion_glide.npz", "throw_motion_glide2.npz", "throw_motion_glide3.npz"])
def test_at_heading_0_the_schedule_is_bit_for_bit_what_it_was(name):
    """Every committed throw has heading_deg 0 (its record carries no such field): the Schedule multiplies nothing (Rz is None, the
    reach's and the hold's R is the identity) and its every number equals the earlier module's formulas bit for bit, at the motion's
    frame times and on a dense grid, carry and hand alike; the committed motion's pinch frames are reproduced to the bake's 1e-12 (bit
    for bit is machine-dependent there: the quintic's LAPACK solve, test_throw_glide.py's S4 test)."""
    mo = _load(name)
    th = gtm.throw_of_motion(mo)
    assert th.heading_deg == 0.0 and "heading_deg" not in th.to_dict()
    home, hold = np.asarray(mo["home_p"], float), np.asarray(mo["hold_p"], float)
    s = gtm.Schedule(home, hold, throw=th)
    assert s.Rz is None and np.array_equal(s.R0, np.eye(3))
    carry, hand = old_schedule(th, home, hold)
    times = np.concatenate([mo["t"], np.linspace(0.0, th.t_end, 1501), [th.t_release, th.t_release + th.follow_time]])
    for t in times:
        t = float(t)
        for a, b in zip(s.hand(t), hand(t)):
            assert np.array_equal(a, b), (name, t)
        if t <= th.t_release + 1.0 / FPS:
            for a, b in zip(s.carry(t), carry(t)):
                assert np.array_equal(a, b), (name, t)
    tau, acc = gtm.thrust_acceleration(s)
    assert np.array_equal(acc[:, 1], np.zeros(len(tau)))
    err = max(max(float(np.abs(s.hand(float(t))[0] - mo["pinch_R"][f]).max()), float(np.abs(s.hand(float(t))[1] - mo["pinch_p"][f]).max()))
              for f, t in enumerate(mo["t"]))
    assert err <= 1e-12 and bake_hand.check_schedule(mo, s) <= 1e-12


def test_a_record_leaves_the_heading_out_at_0_and_carries_it_otherwise(g3):
    assert json.dumps(gtm.GLIDE3.to_dict()) == str(g3["throw_json"])                 # the committed record, byte for byte
    for th in (gtm.S4, gtm.GLIDE, gtm.GLIDE2, gtm.GLIDE3):
        assert "heading_deg" not in th.to_dict() and gtm.Throw.from_dict(json.loads(json.dumps(th.to_dict()))) == th
    for th in (gtm.CROSS_H100, gtm.CROSS_H103, gtm.CROSS_H106, gtm.CROSS_H109):
        d = th.to_dict()
        assert d["heading_deg"] == HEADING and gtm.Throw.from_dict(json.loads(json.dumps(d))) == th
    assert "block_h" not in gtm.CROSS_H100.to_dict() and gtm.CROSS_H103.to_dict()["block_h"] == 0.03
    assert gtm.OPTIONAL_FIELDS == ("end_elevation_deg", "block_h", "heading_deg")


# ---------------------------------------------------------------------------------------- the heading turns the schedule
def test_the_heading_turns_the_schedule_about_the_holds_vertical():
    """A throw with a heading psi is the unturned throw turned by R_z(psi) about the vertical through the hold point: R' = R_z R,
    p' = H + R_z (p - H), v' = R_z v, omega' = R_z omega in the carry, and the hand's frame likewise through the follow-through and the
    retract; the reach and the hold keep their places (they lie on the axis) and carry the plane at the heading from t = 0."""
    th = gtm.CROSS_H103
    th0 = dataclasses.replace(th, heading_deg=0.0)
    H = np.asarray(th.hold_p)
    home = H + np.asarray(th.home_offset)
    s, s0 = gtm.Schedule(home, H, throw=th), gtm.Schedule(home, H, throw=th0)
    Rz = rz(HEADING)
    assert np.array_equal(s.Rz, gtm.rot_z(math.radians(HEADING))) and np.array_equal(s.R0, s.Rz)
    for t in np.linspace(0.0, th.t_end, 1501):
        t = float(t)
        R1, p1 = s.hand(t)
        R0, p0 = s0.hand(t)
        assert np.abs(R1 - Rz @ R0).max() < 1e-15 and np.abs(p1 - (H + Rz @ (p0 - H))).max() < 1e-14, t
        if t <= th.t_release:
            c1, c0 = s.carry(t), s0.carry(t)
            assert np.abs(c1[2] - Rz @ c0[2]).max() < 1e-14 and np.abs(c1[3] - Rz @ c0[3]).max() < 1e-14, t
        if t <= 0.7:                                               # the reach and the hold: on the axis, turned in place
            assert np.abs(p1 - p0).max() < 1e-14 and np.array_equal(R1, Rz)
    R_r, p_r, v_r, om_r = s.carry(th.t_release)
    assert p_r == pytest.approx(H + Rz @ [0.5, 0.0, 0.10], abs=1e-12)
    assert v_r == pytest.approx(Rz @ V_END, abs=1e-12) and np.linalg.norm(v_r) == pytest.approx(2.8, abs=1e-12)
    assert om_r == pytest.approx([0.0, 0.0, 0.0], abs=1e-12)
    nose = R_r[:, 0]
    assert math.degrees(math.atan2(nose[1], nose[0])) == pytest.approx(HEADING, abs=1e-9)
    assert math.degrees(math.asin(nose[2])) == pytest.approx(5.0, abs=1e-9)
    tau, acc = gtm.thrust_acceleration(s)
    _, acc0 = gtm.thrust_acceleration(s0)
    assert np.abs(acc - acc0 @ Rz.T).max() < 1e-12 and np.linalg.norm(acc, axis=1).max() == pytest.approx(12.10, abs=0.01)
    # the retract's displacement is along the heading: at the end, 0.2 m back along it and 0.2 m lower than the follow-through's end
    _, p_end = s.hand(th.t_end)
    assert Rz.T @ (p_end - s.p_f) == pytest.approx([-0.2, 0.0, -0.2], abs=1e-9)


@pytest.mark.parametrize("tag", ["h100"])                    # the kept key file (rig_h100's R27 reference; S8's cleanup)
def test_at_20_deg_the_carried_frame_is_the_hand_free_generators(records, tag):
    """The proof that the staged throw is the measured one, at the schedule: the strip keys of the turned schedule, built as the bake
    builds them (bake_hand.strip_keys), equal the hand-free crossing scene's keys (gen_teaser_scene.cross_strip_keys: the unturned keys
    rotated about H's vertical afterwards) to 1e-12 m, and the committed key file's, over all 231 keys (the release state carried along
    the release velocity included)."""
    plane, _ = records
    th = gtm.THROWS[f"cross_{tag}"]
    H = np.asarray(th.hold_p)
    sched = gtm.Schedule(H + np.asarray(th.home_offset), H, throw=th)
    V, F, rec = gtm.load_plane()
    X_rest = V[np.asarray(rec["held_strip"]["vertices"])]
    c = gts.cross_pinch()
    K = bake_hand.strip_keys(sched, X_rest, c, th.t_release, 231, 1.0 / gts.CROSS_KEY_HZ)
    K_free, info = gts.cross_strip_keys(plane, th.hold_p, HEADING)
    assert K.shape == K_free.shape == (231, 37, 3)
    assert float(np.abs(K - K_free).max()) <= 1e-12
    committed = np.load(os.path.join(ASSET, f"plane_held_cross_{tag}_kf.npy"))
    assert float(np.abs(K - committed).max()) <= 1e-12
    assert np.array_equal(K_free, committed)                     # the hand-free generator's output is untouched by the heading field


# ------------------------------------------------------------------------------------------------ the four throws
def test_the_four_throws_are_glide3s_record_moved_to_the_crossing():
    """R17: each throw differs from GLIDE3 in the hold, the heading, the base, the yaw, the block, the keep-out and the names only; the
    base is H + R_z(20 deg) (glide3.base - glide3.hold_p) in x and y (computed, not typed) and z_H - 0.60 in z; the grip is S4's."""
    d3 = np.asarray(gtm.GLIDE3.base) - np.asarray(gtm.GLIDE3.hold_p)
    assert d3 == pytest.approx([0.40, -0.38, -0.60], abs=1e-12)
    for tag in TAGS:
        th = gtm.THROWS[f"cross_{tag}"]
        assert th is getattr(gtm, f"CROSS_{tag.upper()}") and th.name == f"cross_{tag}"
        diff = {k for k in dataclasses.asdict(gtm.GLIDE3) if getattr(gtm.GLIDE3, k) != getattr(th, k)}
        assert diff == {"name", "hold_p", "heading_deg", "base", "yaw_deg", "block_h", "jet_keep_out", "motion_file", "report_file"}
        H = np.array([*HOLD_XY, Z_H[tag]])
        assert th.hold_p == tuple(H) and th.heading_deg == HEADING and th.yaw_deg == 110.0
        want = H + rz(HEADING) @ d3
        assert np.asarray(th.base) == pytest.approx(want, abs=1e-12)
        assert th.base[:2] == pytest.approx((1.506, 0.430), abs=5e-4) and th.base[2] == pytest.approx(Z_H[tag] - 0.60, abs=1e-12)
        assert th.block_h == pytest.approx(Z_H[tag] - 1.00, abs=1e-12) and th.jet_keep_out == JET_KEEP_OUT
        assert th.grip == "throw_motion.npz" and th.home_offset == (0.0, 0.0, -0.1) and th.t_release == T_R
        assert (th.motion_file, th.report_file) == (f"throw_motion_cross_{tag}.npz", f"throw_motion_cross_{tag}_report.json")
        assert gtm.TASK_OF[th.name] == "S8 Task 7a"
    assert gtm.CROSS_H100.block_h == 0.0 and gtm.CROSS_H109.block_h == 0.09
    # the base and the block stand on the table (x, y 0.3-1.7 m): a 0.21 m block's -y edge is 0.325 m, 2.5 cm inside the edge
    x, y = gtm.CROSS_H100.base[:2]
    assert 0.3 + 0.105 <= y and x + 0.105 <= 1.7


def test_the_tool_refuses_what_the_rulings_refuse():
    """gen_throw_motion.check refuses an arm within the keep-out of the jet's axis and a release off the chord; on rig_h100's report
    (the demo's throw, the crossing scan's record from the rig's base)."""
    import copy
    th = gtm.THROWS["rig_h100"]
    with open(os.path.join(ASSET, "throw_motion_rig_h100_report.json")) as f:
        rep = json.load(f)
    assert gtm.check(rep, th) == []
    bad = copy.deepcopy(rep)
    bad["arm_to_jet_axis"]["min_m"] = 0.09
    assert any("jet's axis" in p for p in gtm.check(bad, th))
    assert any("jet's axis" in p for p in gtm.check(rep, dataclasses.replace(th, jet_keep_out=0.25)))
    bad = copy.deepcopy(rep)
    bad["thrust"]["release_velocity_off_chord_deg"] = 2.5
    assert any("off the plane's chord" in p for p in gtm.check(bad, th))
