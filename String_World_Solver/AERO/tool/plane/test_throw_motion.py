"""Tests of the IK throw (S4 §2) on the committed motion, asset/aero/throw_motion.npz.

The checks are made here, independently of the generator (tool/plane/gen_throw_motion.py is not imported, and
neither newton nor warp is needed): the phase table and the thrust profile against the Global Constraints'
numbers written out below, the joint limits against the URDF, the recorded link transforms against a numpy
forward kinematics of the URDF, the pinch frame the fingertips realize, and the clearances on the committed meshes
(the plane's OBJ, the robot's STL files through the URDF's visuals): the fingertips to the strip, the hand to the
plane, the arm to the jet's axis.

    uv run --project tool/plane python -m pytest tool/plane/test_throw_motion.py
"""
from __future__ import annotations

import json
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import trimesh
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
NPZ = os.path.join(ASSET, "throw_motion.npz")
REPORT = os.path.join(ASSET, "throw_motion_report.json")
URDF = os.path.join(ASSET, "robot", "yam_sharpa_right.urdf")

# the Global Constraints (doc/aero-s4-implementation-plan.md) and S4 §2
FPS = 50.0
PHASES = [("reach", 0.0, 0.5), ("hold", 0.5, 0.7), ("thrust", 0.7, 0.95), ("release", 0.95, 0.95),
          ("follow-through", 0.95, 1.0), ("retract", 1.0, 1.4)]          # amended 2026-10-06 (ruling R14; fix round 3:
                                                                         # the thrust over 0.25 s, the reach and hold earlier)
T_R = 0.95
FOLLOW = 0.05                             # s after t_r on the released plane's path (ruling R14)
G = np.array([0.0, 0.0, -9.81])
RETRACT = np.array([-0.20, 0.0, -0.20])   # from the follow-through's end, at rest by the end of the motion
OPEN_M = 0.03                             # the thumb and index spread by the end of the follow-through
HOLD_P = np.array([0.98, 1.0, 1.0])
JET_AXIS = np.array([1.0, 1.0])           # the dryer's axis (y, z), along +x; its outlet at x = 0.675 (S4 §3)
OUTLET_X, JET_KEEP_OUT = 0.675, 0.15      # every arm link this far from the axis downstream of the outlet
ARM = ("right_base", "right_link1", "right_link2", "right_link3", "right_link4", "right_link5")
THRUST_DX, END_SPEED, PITCH_DEG = 0.25, 1.5, 5.0      # 25 cm over 0.25 s (fix round 3; 15 cm over 0.15 s before)
THRUST_PEAK_ACC = 12.6                                 # m/s^2, the Global Constraints' "about 12.6" (21 before)
D_HAT = 1e-4                              # the teaser's contact d_hat (ruling R13; the card shuffle's 2e-4 before)
WINDOW = (1.2e-3, 3.2e-3)                 # the fingertips to the strip's faces until t_r (controller ruling 6: d_hat
                                          # + 1 .. 3 mm at the card's d_hat, kept when the teaser's went to 1e-4, R14)
AWAY_AFTER = 0.03                         # ... and more than this from t_r + 0.2 s
TIPS = {"thumb": ("right_thumb_DP", "right_thumb_elastomer"), "index": ("right_index_DP", "right_index_elastomer")}


# ----------------------------------------------------------------------------------------------- data
@pytest.fixture(scope="module")
def m():
    with np.load(NPZ) as z:
        return {k: z[k] for k in z.files}


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin_T(el):
    T = np.eye(4)
    if el is not None:
        T[:3, :3] = rpy_matrix(*[float(v) for v in (el.get("rpy") or "0 0 0").split()])
        T[:3, 3] = [float(v) for v in (el.get("xyz") or "0 0 0").split()]
    return T


@pytest.fixture(scope="module")
def urdf():
    root = ET.parse(URDF).getroot()
    joints = []
    for j in root.iter("joint"):
        lim = j.find("limit")
        ax = j.find("axis")
        joints.append(dict(name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                           child=j.find("child").get("link"), T=origin_T(j.find("origin")),
                           axis=np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else None,
                           lower=float(lim.get("lower")) if lim is not None else None,
                           upper=float(lim.get("upper")) if lim is not None else None))
    visuals, faces = {}, {}
    for link in root.iter("link"):
        parts, tris, n = [], [], 0
        for vis in link.findall("visual"):
            mesh = trimesh.load(os.path.join(os.path.dirname(URDF), vis.find("geometry/mesh").get("filename")),
                                force="mesh")
            To = origin_T(vis.find("origin"))
            parts.append(np.asarray(mesh.vertices) @ To[:3, :3].T + To[:3, 3])
            tris.append(np.asarray(mesh.faces) + n)
            n += len(mesh.vertices)
        if parts:
            visuals[link.get("name")], faces[link.get("name")] = np.vstack(parts), np.vstack(tris)
    return dict(joints=joints, visuals=visuals, faces=faces)


@pytest.fixture(scope="module")
def plane():
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V, F = [], []
    with open(os.path.join(ASSET, rec["obj"])) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    V, F = np.array(V), np.array(F)
    strip = set(rec["held_strip"]["vertices"])
    strip_faces = np.array([f for f in F if strip.intersection(f.tolist())])
    return dict(V=V, F=F, strip_faces=strip_faces, xi=0.5 * rec["contact"]["thickness"], rec=rec)


def urdf_joint_name(name):
    return f"right_dof_joint{name[3:]}" if name.startswith("arm") else f"right_{name}"


def world_points(m, urdf, f, link):
    k = list(m["link_names"]).index(link)
    return urdf["visuals"][link] @ m["link_R"][f, k].T + m["link_p"][f, k]


def to_plane(m, X, R, p):
    """World points into the plane's rest frame, the plane carried by the pinch frame (R, p)."""
    return (X - p) @ R + m["pinch_in_plane_m"]


# ------------------------------------------------------------------------------------------ distances
def closest_on_triangles(P, A, B, C):
    """Closest points of the triangles (A, B, C) to the points P (Ericson, Real-Time Collision Detection 5.1.5),
    by Voronoi region; all [n, 3]."""
    ab, ac = B - A, C - A
    dot = lambda u, v: np.einsum("ij,ij->i", u, v)
    d1, d2 = dot(ab, P - A), dot(ac, P - A)
    d3, d4 = dot(ab, P - B), dot(ac, P - B)
    d5, d6 = dot(ab, P - C), dot(ac, P - C)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        den = va + vb + vc
        out = A + (vb / den)[:, None] * ab + (vc / den)[:, None] * ac          # face interior
        cases = [((va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0), B + ((d4 - d3) / ((d4 - d3) + (d5 - d6)))[:, None] * (C - B)),
                 ((vb <= 0) & (d2 >= 0) & (d6 <= 0), A + (d2 / (d2 - d6))[:, None] * ac),
                 ((vc <= 0) & (d1 >= 0) & (d3 <= 0), A + (d1 / (d1 - d3))[:, None] * ab),
                 ((d6 >= 0) & (d5 <= d6), C), ((d3 >= 0) & (d4 <= d3), B), ((d1 <= 0) & (d2 <= 0), A)]
    for mask, val in cases:                 # later cases take precedence, as in Ericson's early returns
        out[mask] = val[mask]
    return out


def min_dist(P, V, F, cutoff):
    """Distance of each point to the triangle mesh (V, F), exact below `cutoff` (`cutoff` above it): the
    candidate triangles of a point are those whose centroid lies within cutoff + the largest circumradius."""
    T = V[F]
    cen = T.mean(1)
    rad = np.linalg.norm(T - cen[:, None], axis=2).max()
    lists = cKDTree(cen).query_ball_point(P, r=cutoff + rad)
    out = np.full(len(P), float(cutoff))
    ii = np.repeat(np.arange(len(P)), [len(l) for l in lists])
    if len(ii):
        tt = np.concatenate([l for l in lists if len(l)]).astype(int)
        d = np.linalg.norm(P[ii] - closest_on_triangles(P[ii], T[tt, 0], T[tt, 1], T[tt, 2]), axis=1)
        np.minimum.at(out, ii, d)
    return out


def test_closest_on_triangles_matches_sampling():
    rng = np.random.default_rng(0)
    A, B, C = rng.normal(size=(3, 200, 3))
    P = 2.0 * rng.normal(size=(200, 3))
    Q = closest_on_triangles(P, A, B, C)
    u = rng.uniform(size=(20000, 2))
    u[u.sum(1) > 1] = 1 - u[u.sum(1) > 1]
    for k in range(200):
        S = A[k] + u[:, :1] * (B[k] - A[k]) + u[:, 1:] * (C[k] - A[k])
        sampled = np.linalg.norm(S - P[k], axis=1).min()
        exact = np.linalg.norm(Q[k] - P[k])
        assert exact <= sampled + 1e-12 and sampled - exact < 0.05


# ---------------------------------------------------------------------------------------- the phases
def test_phase_table(m):
    assert [str(n) for n in m["phase_names"]] == [p[0] for p in PHASES]
    np.testing.assert_allclose(m["phase_start_s"], [p[1] for p in PHASES], atol=1e-12)
    np.testing.assert_allclose(m["phase_end_s"], [p[2] for p in PHASES], atol=1e-12)
    assert float(m["t_release"]) == T_R and float(m["fps"]) == FPS
    t = m["t"]
    np.testing.assert_allclose(t, np.arange(len(t)) / FPS, atol=1e-12)
    assert abs(t[-1] - PHASES[-1][2]) < 1e-12
    np.testing.assert_array_equal(m["attached"], t <= T_R + 1e-12)
    for (name, a, b), f0, f1 in zip(PHASES, m["phase_first_frame"], m["phase_last_frame"]):
        if b == a:                                   # the release is an instant between frames 47 and 48
            assert f0 == f1 == -1
            continue
        frames = np.arange(f0, f1 + 1)
        assert np.all(t[frames] >= a - 1e-12)
        assert np.all(t[frames] <= b + 1e-12)
        assert f0 == 0 or t[f0 - 1] < a - 1e-12
        assert f1 == len(t) - 1 or t[f1 + 1] >= b - 1e-12


# ---------------------------------------------------------------------------------- the pinch frame
def thrust_x(tau):
    """The thrust's minimum-jerk path: the quintic from rest to (THRUST_DX, END_SPEED, zero acceleration)."""
    T = PHASES[2][2] - PHASES[2][1]
    A = np.array([[1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 2, 0, 0, 0],
                  [1, T, T ** 2, T ** 3, T ** 4, T ** 5], [0, 1, 2 * T, 3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [0, 0, 2, 6 * T, 12 * T ** 2, 20 * T ** 3]], float)
    c = np.linalg.solve(A, [0, 0, 0, THRUST_DX, END_SPEED, 0])
    return sum(ci * tau ** i for i, ci in enumerate(c))


def test_thrust_profile(m):
    t, p, R = m["t"], m["pinch_p"], m["pinch_R"]
    t0 = PHASES[2][1]
    sel = np.flatnonzero((t >= t0 - 1e-12) & (t <= T_R + 1e-12))
    assert len(sel) == 13                                                 # 0.70, 0.72, .., 0.94 s
    expected = HOLD_P + np.outer(thrust_x(t[sel] - t0), [1.0, 0.0, 0.0])
    assert np.abs(p[sel] - expected).max() < 1e-3                         # position error < 1 mm
    v_end = np.linalg.norm(p[sel[-1]] - p[sel[-2]]) * FPS                 # the last two frames before t_r
    assert abs(v_end - END_SPEED) <= 0.15
    np.testing.assert_allclose(m["release_v"], [END_SPEED, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(m["release_p"], HOLD_P + [THRUST_DX, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(m["release_omega"], 0.0, atol=1e-9)        # the plane leaves without spin
    nose = m["release_R"][:, 0]                                           # nose-up 5 deg about the frame's y
    assert abs(np.degrees(np.arctan2(nose[2], nose[0])) - PITCH_DEG) < 1e-6 and abs(nose[1]) < 1e-12
    pitch = np.degrees(np.arctan2(R[sel, 2, 0], R[sel, 0, 0]))
    assert np.all(np.diff(pitch) >= 0) and pitch[0] == 0.0 and pitch[-1] < PITCH_DEG


def test_thrust_peak_acceleration(m):
    """The gentler thrust (fix round 3): the quintic's peak acceleration about 12.6 m/s^2, in the profile written out
    here, in the report, and in the pinch frame's second differences at 50 Hz (which smooth the peak a little)."""
    T = PHASES[2][2] - PHASES[2][1]
    tau = np.linspace(0.0, T, 20001)
    h = 1e-6
    acc = (thrust_x(tau + h) - 2.0 * thrust_x(tau) + thrust_x(tau - h)) / h ** 2
    assert abs(acc.max() - THRUST_PEAK_ACC) < 0.05
    with open(REPORT) as f:
        rep = json.load(f)
    assert abs(rep["thrust"]["peak_acceleration_m_s2"] - acc.max()) < 1e-3
    assert rep["thrust"]["dx_m"] == THRUST_DX and rep["thrust"]["duration_s"] == pytest.approx(T)
    t, x = m["t"], m["pinch_p"][:, 0]
    sel = np.flatnonzero((t > PHASES[2][1] + 1e-12) & (t < T_R - 1e-12))
    a_fd = (x[sel + 1] - 2.0 * x[sel] + x[sel - 1]) * FPS ** 2
    assert a_fd.max() < THRUST_PEAK_ACC + 0.1 and a_fd.max() > THRUST_PEAK_ACC - 1.0


def test_hold_at_rest(m):
    t = m["t"]
    t_hold, t_thrust = PHASES[1][1], PHASES[2][1]
    sel = np.flatnonzero((t >= t_hold - 1e-12) & (t <= t_thrust + 1e-12))  # the hold and the thrust's first frame
    np.testing.assert_allclose(m["pinch_p"][sel], np.tile(HOLD_P, (len(sel), 1)), atol=1e-12)
    np.testing.assert_allclose(m["pinch_R"][sel], np.tile(np.eye(3), (len(sel), 1, 1)), atol=1e-12)
    assert np.abs(m["joint_q"][sel] - m["joint_q"][sel[0]]).max() < 1e-9  # the robot still
    reach = np.flatnonzero(t <= t_hold + 1e-12)                           # the plane carried level, nose +x
    np.testing.assert_allclose(m["pinch_R"][reach], np.tile(np.eye(3), (len(reach), 1, 1)), atol=1e-12)
    np.testing.assert_allclose(m["pinch_p"][0], m["home_p"], atol=1e-12)
    np.testing.assert_allclose(m["pinch_p"][reach[-1]], HOLD_P, atol=1e-12)


def test_realized_pinch_frame(m):
    """The pinch frame the fingertips realize (their contact points from the link transforms and the points'
    coordinates in the distal links): the midpoint on the commanded pinch frame's origin, the thumb -> index
    direction along its y (across the keel), at every attached frame."""
    links = list(m["link_names"])
    att = np.flatnonzero(m["attached"])
    C = [np.einsum("fij,j->fi", m["link_R"][att, links.index(str(n))], m["contact_local_m"][j])
         + m["link_p"][att, links.index(str(n))] for j, n in enumerate(m["contact_link"])]
    err = np.linalg.norm(0.5 * (C[0] + C[1]) - m["pinch_p"][att], axis=1)
    assert err.max() < 1e-3, f"the realized pinch point is {1e3 * err.max():.3f} mm off (frame {att[np.argmax(err)]})"
    u = (C[1] - C[0]) / np.linalg.norm(C[1] - C[0], axis=1)[:, None]
    ang = np.degrees(np.arccos(np.clip(np.einsum("fi,fi->f", u, m["pinch_R"][att, :, 1]), -1.0, 1.0)))
    assert ang.max() < 1.0, f"the fingertips' line is {ang.max():.3f} deg off the pinch frame's y"


def test_plane_frame_matches_pinch_frame(m):
    att = m["attached"]
    o = m["pinch_in_plane_m"]
    X = m["plane_p"][att] + np.einsum("fij,j->fi", m["plane_R"][att], o)
    np.testing.assert_allclose(X, m["pinch_p"][att], atol=1e-12)


# ------------------------------------------------------------------------------------------- the robot
def test_joint_limits(m, urdf):
    lim = {j["name"]: (j["lower"], j["upper"]) for j in urdf["joints"] if j["type"] == "revolute"}
    names = [str(n) for n in m["joint_names"]]
    assert len(names) == 28 and m["joint_q"].shape == (len(m["t"]), 28)
    lo = np.array([lim[urdf_joint_name(n)][0] for n in names])
    hi = np.array([lim[urdf_joint_name(n)][1] for n in names])
    q = m["joint_q"]
    bad = np.argwhere((q < lo - 1e-9) | (q > hi + 1e-9))
    assert len(bad) == 0, [(int(f), names[j], float(q[f, j])) for f, j in bad[:5]]
    np.testing.assert_allclose(m["joint_lower"], lo, atol=1e-6)
    np.testing.assert_allclose(m["joint_upper"], hi, atol=1e-6)


def test_link_transforms_follow_the_joints(m, urdf):
    """The recorded link transforms are the URDF's forward kinematics of the recorded joints from the base."""
    names = [str(n) for n in m["joint_names"]]
    col = {urdf_joint_name(n): i for i, n in enumerate(names)}
    links = list(m["link_names"])
    for f in range(0, len(m["t"]), 7):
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
    k = links.index("right_base")
    np.testing.assert_allclose(m["link_p"][:, k], np.tile(m["base_p"], (len(m["t"]), 1)), atol=1e-9)


# ------------------------------------------------------------------------------------------ clearances
@pytest.fixture(scope="module")
def tip_distances(m, urdf, plane):
    """Per frame and fingertip (thumb, index): the distance from its meshes to the strip's faces, the paper's
    thickness/2 taken off; while attached the strip rides the pinch frame, after t_r it stays at its release pose."""
    out = np.zeros((len(m["t"]), 2))
    S = plane["strip_faces"]
    for f in range(len(m["t"])):
        att = bool(m["attached"][f])
        R, p = (m["pinch_R"][f], m["pinch_p"][f]) if att else (m["release_R"], m["release_p"])
        for j, d in enumerate(("thumb", "index")):
            X = np.vstack([world_points(m, urdf, f, link) for link in TIPS[d]])
            # exact below the cutoff: 1 cm while pinching (the window ends at 3.2 mm), 10 cm after
            out[f, j] = min_dist(to_plane(m, X, R, p), plane["V"], S, cutoff=0.01 if att else 0.1).min() - plane["xi"]
    return out


def test_fingertips_pinch_the_strip_until_release(m, tip_distances):
    d = tip_distances[m["attached"]]
    assert d.min() >= WINDOW[0], f"a fingertip {1e3 * d.min():.3f} mm from the strip's faces"
    assert d.max() <= WINDOW[1], f"a fingertip {1e3 * d.max():.3f} mm from the strip's faces"


def test_fingertips_leave_after_release(m, tip_distances):
    late = m["t"] >= T_R + 0.2 - 1e-12
    assert late.sum() >= 10
    assert tip_distances[late].min() > AWAY_AFTER


def test_hand_clear_of_the_plane_until_release(m, urdf, plane):
    hand = [n for n in urdf["visuals"] if any(s in n for s in ("hand", "thumb", "index", "middle", "ring", "pinky"))]
    lo, hi = plane["V"].min(0) - 0.01, plane["V"].max(0) + 0.01
    worst = np.inf
    for f in np.flatnonzero(m["attached"]):
        X = to_plane(m, np.vstack([world_points(m, urdf, f, n) for n in hand]), m["pinch_R"][f], m["pinch_p"][f])
        X = X[np.all((X > lo) & (X < hi), axis=1)]
        if len(X):
            worst = min(worst, min_dist(X, plane["V"], plane["F"], cutoff=0.01).min() - plane["xi"])
    assert worst >= WINDOW[0], f"the hand comes {1e3 * worst:.3f} mm from the plane before t_r"


def jet_axis_distance(X, F):
    """The distance from the jet's axis to the faces X[F] downstream of the outlet: each face clipped to
    x >= OUTLET_X edge by edge, the polygon taken in the (y, z) plane; 0 when it contains the axis, else the
    distance to its edges. Faces whose nearest corner is farther than the nearest downstream vertex plus the
    face's longest edge cannot be closer (the distance to a line is 1-Lipschitz) and are skipped."""
    T = X[F]
    down = T[:, :, 0] >= OUTLET_X
    if not down.any():
        return np.inf
    r = np.hypot(T[:, :, 1] - JET_AXIS[0], T[:, :, 2] - JET_AXIS[1])
    best = float(r[down].min())
    L = np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2).max(1)
    for k in np.flatnonzero(down.any(1) & (r.min(1) - L <= best)):
        poly = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            A, B = T[k, a], T[k, b]
            if A[0] >= OUTLET_X:
                poly.append(A[1:])
            if (A[0] >= OUTLET_X) != (B[0] >= OUTLET_X):
                poly.append((A + (OUTLET_X - A[0]) / (B[0] - A[0]) * (B - A))[1:])
        P = np.array(poly) - JET_AXIS                      # the clipped face around the axis point (the origin)
        E = np.roll(P, -1, axis=0) - P
        cross = E[:, 0] * P[:, 1] - E[:, 1] * P[:, 0]      # each edge against the origin
        area = 0.5 * abs(np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1]))
        if area > 1e-14 and (np.all(cross >= 0) or np.all(cross <= 0)):
            return 0.0
        s = np.clip(-np.einsum("ij,ij->i", P, E) / np.maximum(np.einsum("ij,ij->i", E, E), 1e-300), 0.0, 1.0)
        best = min(best, float(np.linalg.norm(P + s[:, None] * E, axis=1).min()))
    return best


def test_arm_clear_of_the_jet(m, urdf):
    """Every arm link at least JET_KEEP_OUT from the jet's axis downstream of the outlet, measured on the mesh
    faces (not their vertices) from the recorded link transforms; the report records the same minimum."""
    links = list(m["link_names"])
    d = np.array([[jet_axis_distance(urdf["visuals"][n] @ m["link_R"][f, links.index(n)].T + m["link_p"][f, links.index(n)],
                                     urdf["faces"][n]) for n in ARM] for f in range(len(m["t"]))])
    f, j = np.unravel_index(np.argmin(d), d.shape)
    assert d[f, j] >= JET_KEEP_OUT, f"{ARM[j]} comes {d[f, j]:.4f} m from the jet's axis at frame {f}"
    with open(REPORT) as fh:
        rep = json.load(fh)["arm_to_jet_axis"]
    assert abs(rep["min_m"] - d[f, j]) < 1e-6 and rep["frame"] == f and rep["link"] == ARM[j][len("right_"):]


def test_follow_through_then_retract(m):
    """After t_r (ruling R14): for FOLLOW the pinch frame moves on the released plane's own path, release_p +
    release_v tau + g tau^2 / 2, in the release orientation (the hand is under the keel: on the release velocity alone
    the plane would fall onto its fingers); by then the thumb's and the index's contact points have spread (OPEN_M
    asked, 27.5 mm realized) and they stay so;
    the retract ends at rest RETRACT from the follow-through's end; the report finds the freely falling plane at least
    1.2 mm from the hand's meshes after t_r."""
    t = m["t"]
    tau = t - T_R
    fol = np.flatnonzero((tau > 0) & (tau <= FOLLOW + 1e-12))
    assert len(fol) == 3                                                    # 0.96, 0.98, 1.00 s
    path = m["release_p"] + np.outer(tau[fol], m["release_v"]) + 0.5 * np.outer(tau[fol] ** 2, G)
    np.testing.assert_allclose(m["pinch_p"][fol], path, atol=1e-12)
    np.testing.assert_allclose(m["pinch_R"][fol], np.tile(m["release_R"], (len(fol), 1, 1)), atol=1e-12)
    p_f = m["release_p"] + FOLLOW * m["release_v"] + 0.5 * FOLLOW ** 2 * G
    np.testing.assert_allclose(m["pinch_p"][-1], p_f + RETRACT, atol=1e-12)
    np.testing.assert_allclose(m["pinch_p"][-1], m["pinch_p"][-2], atol=1e-3)  # at rest at the end (the last 20 ms)
    links = list(m["link_names"])
    C = [np.einsum("fij,j->fi", m["link_R"][:, links.index(str(n))], m["contact_local_m"][j])
         + m["link_p"][:, links.index(str(n))] for j, n in enumerate(m["contact_link"])]
    gap = np.linalg.norm(C[1] - C[0], axis=1)
    f_r, f_open = int(np.flatnonzero(m["attached"])[-1]), int(fol[-1])
    # open by the end of the follow-through and open after it (the joint-space opening realizes 27.5 of the 30 mm its
    # contact targets ask for: the posture-regularized IK of Task 2's open_hand)
    assert gap[f_open] - gap[f_r] > 0.9 * OPEN_M - 1e-3 and np.allclose(gap[f_open:], gap[f_open], atol=1e-6)
    with open(REPORT) as fh:
        after = json.load(fh)["after_release"]
    assert after["free_fall_plane_hand_face_mm_min"] >= 1e3 * WINDOW[0]


def test_report_is_the_committed_motion(m):
    with open(REPORT) as f:
        rep = json.load(f)
    assert rep["problems"] == []
    assert rep["frames"] == len(m["t"]) and rep["t_release"] == T_R
    np.testing.assert_allclose(rep["base"]["position_m"], m["base_p"], atol=1e-12)
    assert rep["arm_to_jet_axis"]["min_m"] >= rep["arm_to_jet_axis"]["required_m"]
