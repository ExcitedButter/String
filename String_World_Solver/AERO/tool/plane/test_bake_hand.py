"""Tests of the hand bake (S4 §2) on the committed outputs (asset/aero/hand_right.obj, hand_right_kf.npy,
plane_held_kf.npy, arm_right.obj, arm_right_kf.npy, hand_meta.json) and the motion and plane they come from
(throw_motion.npz, plane_a4.obj/.json). The rates, the rigid motions, the release interpolation and the strip
clearance are recomputed here; the refusal is the bake's own check, driven by a motion whose fingertips are moved
toward the keel (2 mm, and 0.6 and 0.5 mm on either side of the threshold d_hat + 1 mm); a rerun of the bake into a
temporary directory reproduces the committed files: the same arrays, faces, keys and strings, the floating-point
values to two units in the last place of the arrays' float type (their last bits depend on the BLAS that numpy uses).
No GPU, no newton or warp.

    uv run --project tool/plane python -m pytest tool/plane/test_bake_hand.py
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import pytest
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import bake_hand  # noqa: E402
from test_throw_motion import min_dist  # noqa: E402  (exact point-triangle distances, checked against sampling there)

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
OUTPUTS = ("hand_right.obj", "hand_right_kf.npy", "plane_held_kf.npy", "arm_right.obj", "arm_right_kf.npy",
           "hand_meta.json",
           # S5 Task 1: the stage the same run bakes (the left hand and arm from dryer_arm_pose.npz, the table)
           "hand_left.obj", "hand_left_kf.npy", "arm_left.obj", "arm_left_kf.npy", "table_top.obj")
SIM_DT, SIM_END = 0.005, 2.0            # the teaser's simulation.dt and length (S4 §3)
T_R = 0.95
D_HAT, XI = 1e-4, 5e-5                  # the contact d_hat (ruling R13; 2e-4 before) and the paper's half thickness
CLEAR = 1.2e-3                          # the fingertips to the strip's faces until t_r (S4 §2: d_hat + 1 mm at the
                                        # card's d_hat 2e-4, kept at 1.2 mm when the teaser's went to 1e-4, R14)
THUMB = ("right_thumb_DP", "right_thumb_elastomer", "right_thumb_fingertip")
INDEX = ("right_index_DP", "right_index_elastomer", "right_index_fingertip")


# ----------------------------------------------------------------------------------------------- data
@pytest.fixture(scope="module")
def meta():
    with open(os.path.join(ASSET, "hand_meta.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def kf():
    return {k: np.load(os.path.join(ASSET, f)) for k, f in
            (("hand", "hand_right_kf.npy"), ("arm", "arm_right_kf.npy"), ("strip", "plane_held_kf.npy"))}


@pytest.fixture(scope="module")
def motion():
    with np.load(os.path.join(ASSET, "throw_motion.npz")) as z:
        m = {k: z[k] for k in z.files}
    m["link_names"] = [str(n) for n in m["link_names"]]
    return m


def read_obj(path):
    V, F = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64)


@pytest.fixture(scope="module")
def plane():
    with open(os.path.join(ASSET, "plane_a4.json")) as f:
        rec = json.load(f)
    V, F = read_obj(os.path.join(ASSET, rec["obj"]))
    S = np.asarray(rec["held_strip"]["vertices"])
    idx = np.full(len(V), -1)
    idx[S] = np.arange(len(S))
    SF = idx[F[np.all(idx[F] >= 0, axis=1)]]                 # the strip's own triangles, in strip indices
    return dict(V=V, F=F, rec=rec, S=S, X=V[S], SF=SF)


@pytest.fixture(scope="module")
def collider(meta, motion):
    """The committed collider: faces, each vertex's link, and its vertices in their link frames (from the OBJ, which
    is key 0, and the motion's transforms at frame 0)."""
    X0, F = read_obj(os.path.join(ASSET, "hand_right.obj"))
    owner = np.full(len(X0), -1)
    for name, r in meta["hand"]["links"].items():
        owner[r["vertices"][0]:r["vertices"][1]] = motion["link_names"].index(name)
    assert (owner >= 0).all()
    local = np.einsum("nji,nj->ni", motion["link_R"][0, owner], X0 - motion["link_p"][0, owner])
    return dict(X0=X0, F=F, owner=owner, local=local)


def rigid(X, R, p, c):
    """The plane's rest points X carried by the pinch frame (R, p); c = pinch_in_plane."""
    return (X - c) @ R.T + p


# ------------------------------------------------------------------------------------------ the arrays
def test_shapes_and_dtypes(meta, kf, plane):
    n = len(read_obj(os.path.join(ASSET, "hand_right.obj"))[0])
    n_arm = len(read_obj(os.path.join(ASSET, "arm_right.obj"))[0])
    assert kf["hand"].dtype == np.float32 and kf["hand"].shape == (101, n, 3) and n == meta["hand"]["n_vertices"]
    assert kf["arm"].dtype == np.float32 and kf["arm"].shape == (101, n_arm, 3) and n_arm == meta["arm"]["n_vertices"]
    assert kf["strip"].dtype == np.float64 and kf["strip"].shape == (401, len(plane["S"]), 3)
    assert meta["strip"]["vertices"] == plane["rec"]["held_strip"]["vertices"]
    for a in kf.values():
        assert np.isfinite(a).all()


def test_rates_and_frame_counts(meta, kf, motion):
    """50 Hz for the hand (the motion's rate; substeps 4 at dt 0.005), 200 Hz for the strip (substeps 1), both over
    the 2 s simulation; t_r = 0.95 s is key 47.5 of the hand and key 190 of the strip."""
    h, s = meta["hand"], meta["strip"]
    assert meta["fps"] == h["fps"] == float(motion["fps"]) == 50.0 and s["fps"] == 200.0
    assert h["substeps"] * SIM_DT == pytest.approx(1.0 / h["fps"], abs=1e-15) and h["substeps"] == 4
    assert s["substeps"] * SIM_DT == pytest.approx(1.0 / s["fps"], abs=1e-15) and s["substeps"] == 1
    assert (len(kf["hand"]) - 1) / h["fps"] == SIM_END and (len(kf["strip"]) - 1) / s["fps"] == SIM_END
    assert meta["n_frames"] == h["n_frames"] == len(kf["hand"]) and s["n_frames"] == len(kf["strip"])
    assert meta["t_r"] == T_R == float(motion["t_release"])
    assert meta["release_frame_fraction"] == T_R * h["fps"] == 47.5
    assert T_R / SIM_DT == 190.0 and s["release_key"] == 190
    assert meta["scene"]["held_strip"]["dev_parser_alternative"]["release_frame"] == 190
    nf = len(motion["t"])
    assert np.array_equal(kf["hand"][nf:], np.broadcast_to(kf["hand"][nf - 1], kf["hand"][nf:].shape))
    assert np.array_equal(kf["arm"][nf:], np.broadcast_to(kf["arm"][nf - 1], kf["arm"][nf:].shape))
    assert [p["name"] for p in meta["phases"]] == [str(n) for n in motion["phase_names"]]
    np.testing.assert_allclose([p["t0"] for p in meta["phases"]], motion["phase_start_s"], atol=1e-12)
    np.testing.assert_allclose([p["t1"] for p in meta["phases"]], motion["phase_end_s"], atol=1e-12)


def test_hand_keys_follow_the_link_transforms(kf, motion, collider):
    """Every collider vertex rides its link: key f is the npz's link transform at frame f applied to the vertex in
    its link frame, at every frame of the motion."""
    o, v = collider["owner"], collider["local"]
    for f in range(len(motion["t"])):
        X = np.einsum("nij,nj->ni", motion["link_R"][f, o], v) + motion["link_p"][f, o]
        np.testing.assert_allclose(kf["hand"][f], X, atol=1e-6)


# --------------------------------------------------------------------------------------------- the strip
def test_strip_keys_are_rigid_motions(kf, plane):
    """At every key the strip is its rest shape moved rigidly: the pairwise distances to 1e-9 m."""
    X = plane["X"]
    D0 = np.linalg.norm(X[:, None] - X[None], axis=2)
    K = kf["strip"]
    D = np.linalg.norm(K[:, :, None] - K[:, None], axis=3)
    assert np.abs(D - D0).max() < 1e-9


def test_strip_rides_the_pinch_frame(kf, plane, motion, meta):
    """At the motion's frames until t_r the strip is its rest shape carried by the npz's pinch frame (to 1e-9 m:
    the plane is in the hand from t = 0, the arm carries it from home to the hold pose). At the hold's first frame
    the strip's centre (its vertices' centroid, held_strip.centre_m) is at the pinch frame's position along the
    keel and across it (to 1 mm; 0 by construction) and the designed height below it: the pinch is PINCH_Z = 4 mm
    above the keel's bottom edge, the centroid held_strip.centre_m's z (2.728 mm for the 6 mm layer gap: the strip
    spans 0 .. 4.2 mm), so 1.272 mm."""
    c = motion["pinch_in_plane_m"]
    att = np.flatnonzero(motion["t"] <= T_R + 1e-12)
    for f in att:
        np.testing.assert_allclose(kf["strip"][4 * f], rigid(plane["X"], motion["pinch_R"][f], motion["pinch_p"][f], c),
                                   atol=1e-9)
    f = next(p["first_frame"] for p in meta["phases"] if p["name"] == "hold")
    centre = kf["strip"][4 * f].mean(0)
    off = motion["pinch_R"][f].T @ (centre - motion["pinch_p"][f])          # in the pinch frame (x keel, z up)
    assert abs(off[0]) < 1e-3 and abs(off[1]) < 1e-3
    np.testing.assert_allclose(plane["X"].mean(0), plane["rec"]["held_strip"]["centre_m"], atol=1e-12)
    assert off[2] == pytest.approx(plane["rec"]["held_strip"]["centre_m"][2] - c[2], abs=1e-9)


def test_release_interpolation(kf, plane, motion):
    """Played as the scene plays it (key t / dt, linear between keys), the strip is on the release state at t_r: the
    release position to 0.1 mm, and the release velocity to 1 % on both sides of t_r (the last held step's slope
    and the first free step's)."""
    K, c = kf["strip"], motion["pinch_in_plane_m"]
    u = T_R / SIM_DT
    assert u == 190.0                                       # t_r falls on a key: the interpolation is that key
    X_r = rigid(plane["X"], motion["release_R"], motion["release_p"], c)
    assert np.abs(K[190] - X_r).max() < 1e-4
    v = motion["release_v"] + np.cross(motion["release_omega"], X_r - motion["release_p"])   # the rigid velocity field
    for slope in ((K[190] - K[189]) / SIM_DT, (K[191] - K[190]) / SIM_DT):
        assert (np.linalg.norm(slope - v, axis=1) / np.linalg.norm(v, axis=1)).max() < 0.01


# ------------------------------------------------------------------------------------------ the clearance
def test_collider_clears_the_strip(kf, plane, collider, meta):
    """At the motion's frames until t_r the collider is at least d_hat + 1 mm from the strip's faces: recomputed
    here (vertex to triangle both ways, exact) against the bake's record, which is exact mesh to mesh and also
    samples between the frames, so it is not above this and close to it."""
    rec = meta["clearance"]["strip"]
    per_frame = np.array(rec["per_frame_min_m"])
    assert len(per_frame) == 48 and per_frame.min() >= CLEAR and rec["min_m"] == pytest.approx(per_frame.min())
    F = collider["F"]
    for f in range(48):
        H, St = kf["hand"][f].astype(float), kf["strip"][4 * f]
        d = min(min_dist(H, St, plane["SF"], 0.01).min(), min_dist(St, H, F, 0.01).min()) - XI
        assert d >= CLEAR, f"frame {f}: the collider {1e3 * d:.3f} mm from the strip's faces"
        assert per_frame[f] <= d + 1e-9 and d - per_frame[f] < 5e-5, (f, d, per_frame[f])


def inward(motion, mm=2.0):
    """The motion with the thumb's and the index's distal links (and pads) moved `mm` toward the keel: the thumb
    is on the pinch frame's -y side, the index on its +y side."""
    m = dict(motion)
    m["link_p"] = motion["link_p"].copy()
    y = motion["pinch_R"][:, :, 1]
    for links, sign in ((THUMB, +1.0), (INDEX, -1.0)):
        for name in links:
            m["link_p"][:, motion["link_names"].index(name)] += sign * 1e-3 * mm * y
    return m


def strip_check(kf, plane, collider, motion, times):
    keys = bake_hand.pose_keys(collider["local"], collider["owner"], motion["link_R"], motion["link_p"], 101)
    return bake_hand.clearance(keys.astype(np.float32), collider["F"], bake_hand.edges_of(collider["F"]),
                               collider["owner"], times,
                               lambda t: (bake_hand.Proximity(bake_hand.at(kf["strip"], SIM_DT, t), plane["SF"]),
                                          lambda Y: Y), motion["link_names"], XI)


def test_clearance_refuses_fingertips_moved_inward(kf, plane, collider, motion):
    """The bake's strip check on the committed collider: the committed motion passes, the fingertips moved 2 mm
    toward the keel do not (they would cut the paper: 1.75 - 2 mm)."""
    times = np.arange(191) / 200.0                          # the strip's keys until t_r
    ok = strip_check(kf, plane, collider, motion, times)
    assert ok["min_m"] >= CLEAR
    bad = strip_check(kf, plane, collider, inward(motion), times)
    assert bad["min_m"] < CLEAR
    assert bad["link"] in THUMB + INDEX


def save_motion(path, m):
    np.savez(path, **{k: (np.array(v) if k == "link_names" else v) for k, v in m.items()})


def test_bake_refuses_and_writes_nothing(motion, tmp_path, capsys):
    """The bake run on that motion exits 1, prints the time, the frame and the distance, and writes nothing."""
    path = tmp_path / "inward.npz"
    save_motion(path, inward(motion))
    out = tmp_path / "out"
    assert bake_hand.main(["--motion", str(path), "--out", str(out)]) == 1
    text = capsys.readouterr().out
    assert "REFUSED" in text and "held strip" in text and " mm " in text and "frame " in text and "t = " in text
    assert not out.exists()


@pytest.mark.parametrize("side", [-1, +1])
def test_refusal_threshold(meta, motion, tmp_path, capsys, side):
    """The threshold is d_hat + 1 mm = 1.2 mm, pinned from both sides by the bake itself: the fingertips moved toward
    the keel until they are 0.05 mm inside it (side -1) are refused and nothing is written, and until 0.05 mm outside
    it (side +1) the bake passes and writes its outputs. The shift is the committed clearance's distance to the
    threshold -/+ 0.05 mm (the clearance falls by the shift: the pads face the keel's layers); for the 4 mm plane of
    Task 3, 1.738 mm from the strip's faces, that was 0.6 mm (1.140 mm, refused) and 0.5 mm (1.240 mm, passes)."""
    assert bake_hand.CLEAR_MIN == pytest.approx(CLEAR, abs=1e-15)
    target = CLEAR + side * 5e-5
    mm = round(1e3 * (meta["clearance"]["strip"]["min_m"] - target), 4)
    path = tmp_path / "inward.npz"
    save_motion(path, inward(motion, mm))
    out = tmp_path / "out"
    rc = bake_hand.main(["--motion", str(path), "--out", str(out)])
    text = capsys.readouterr().out
    if side < 0:
        assert rc == 1 and "REFUSED" in text and not out.exists()
        got = float(text.split("comes within ")[1].split(" mm")[0])
    else:
        assert rc == 0 and "REFUSED" not in text
        with open(out / "hand_meta.json") as f:
            got = 1e3 * json.load(f)["clearance"]["strip"]["min_m"]
        assert got >= 1e3 * CLEAR
    assert got == pytest.approx(1e3 * target, abs=0.01)


def test_bake_refuses_an_unsorted_strip(motion, plane):
    """The keys' columns follow plane_a4.json's strip, and the scene plays them in its sorted selection's order: a
    strip that is not sorted and unique is refused before anything is baked."""
    for bad in (plane["S"][::-1], np.r_[plane["S"], plane["S"][:1]]):
        rec = json.loads(json.dumps(plane["rec"]))
        rec["held_strip"]["vertices"] = [int(v) for v in bad]
        res = bake_hand.bake(motion, (plane["V"], plane["F"], rec), visuals=None)
        assert any("sorted and unique" in p for p in res["problems"]) and "meta" not in res


# ------------------------------------------------------------------------------------------- the files
def test_meta_keys(meta, motion):
    for k in ("fps", "n_frames", "phases", "release", "t_r", "release_frame_fraction", "base", "pedestal",
              "plane_pose_from_pinch", "hand", "strip", "arm", "decimation", "clearance", "scene",
              "left", "table"):                                   # the last two: S5 Task 1's stage (test_stage.py)
        assert k in meta, k
    assert "static_colliders" in meta["scene"]
    assert all({"name", "t0", "t1"} <= set(p) for p in meta["phases"])
    # the release as built and its reason (R14 as amended, Task 4 fix round 2): on the plane's path for 0.05 s while the
    # thumb and index open 3 cm, then 20 cm down in 0.15 s and 20 cm back by 1.4 s
    rel = meta["release"]
    assert (rel["t_r"], rel["follow_through_s"], rel["open_m"], rel["open_time_s"], rel["drop_time_s"],
            rel["retract_end_s"]) == (T_R, 0.05, 0.03, 0.05, 0.15, 1.4)
    assert rel["retract_m"] == [-0.2, 0.0, -0.2]
    assert "fix round 2" in rel["ruling"] and "curled" in rel["reason"] and "slower than gravity" in rel["reason"]
    follow = [p for p in meta["phases"] if p["name"] == "follow-through"]
    assert len(follow) == 1 and follow[0]["t1"] - follow[0]["t0"] == pytest.approx(rel["follow_through_s"])
    assert meta["base"]["position_m"] == pytest.approx(motion["base_p"].tolist())
    np.testing.assert_allclose(meta["plane_pose_from_pinch"]["pinch_in_plane_m"], motion["pinch_in_plane_m"])
    np.testing.assert_allclose(meta["plane_pose_from_pinch"]["t0_translation_m"],
                               motion["pinch_p"][0] - motion["pinch_R"][0] @ motion["pinch_in_plane_m"], atol=1e-15)
    assert meta["pedestal"]["top_z_m"] == pytest.approx(0.4063, abs=1e-3)           # ruling R11
    cl = meta["clearance"]
    for k in ("strip", "plane_until_release", "plane_free_fall", "floor", "dryer"):
        assert {"min_m", "frame"} <= set(cl[k]), k
    assert cl["strip"]["min_m"] >= CLEAR and cl["floor"]["min_m"] > 0.0 and cl["dryer"]["min_m"] > 0.0
    assert cl["refuse_below_m"] == pytest.approx(CLEAR) and cl["d_hat_m"] == D_HAT
    d = meta["decimation"]
    assert d["triangles"] == meta["hand"]["n_triangles"] and 1000 < d["triangles"] < 8000
    for pad in ("right_thumb_elastomer", "right_index_elastomer"):                   # the pinch region kept fine
        assert d["fingertips"][pad]["pinch_source_to_collider_max_m"] < 1e-4
    sc = meta["scene"]
    assert sc["hand_collider"]["motion"] == {"type": "keyframes", "file": "hand_right_kf.npy", "substeps": 4}
    assert sc["held_strip"]["motion"] == {"type": "keyframes", "file": "plane_held_kf.npy", "substeps": 1}
    assert sc["held_strip"]["release_time"] == T_R
    # the release is a time or a frame, never both on one dirichlet entry (the s3-shell parser refuses the two): the
    # block's entry gives release_time, and release_frame only as the alternative for a parser without it
    assert "release_frame" not in sc["held_strip"]
    assert sc["held_strip"]["dev_parser_alternative"]["release_frame"] == round(T_R / SIM_DT)
    # the keys' columns are the scene's order: a selection is sorted and deduplicated by the scene
    S = np.asarray(meta["strip"]["vertices"])
    assert np.all(np.diff(S) > 0) and "sorted and unique" in meta["strip"]["vertex_order"]


@pytest.mark.parametrize("name", ["hand_right", "arm_right"])
def test_obj_is_one_consistent_mesh(meta, kf, name):
    """The OBJ reads back as one triangle mesh, its vertices key 0 exactly, every vertex used, no degenerate face,
    the winding consistent (each edge two faces share runs opposite ways in them), few open edges."""
    m = trimesh.load(os.path.join(ASSET, name + ".obj"), process=False)
    assert isinstance(m, trimesh.Trimesh)
    key = kf["hand" if name == "hand_right" else "arm"][0]
    assert np.array_equal(np.asarray(m.vertices), key.astype(np.float64))
    assert len(m.faces) == meta["hand" if name == "hand_right" else "arm"]["n_triangles"]
    assert len(np.unique(m.faces)) == len(m.vertices)
    assert (m.area_faces > 0).all()
    assert m.is_winding_consistent
    _, cnt = np.unique(np.sort(m.edges, axis=1), axis=0, return_counts=True)
    assert (cnt == 1).sum() < 0.05 * len(cnt)


# ------------------------------------------------------------------------------------------- the helpers
def test_segment_distance_matches_sampling():
    rng = np.random.default_rng(1)
    P1, Q1, P2 = rng.normal(size=(3, 300, 3))
    Q2 = P2 + rng.normal(size=(300, 3))
    Q2[:50] = P2[:50] + 0.7 * (Q1[:50] - P1[:50])             # parallel pairs
    d = bake_hand.segment_distance(P1, Q1, P2, Q2)
    s = np.linspace(0.0, 1.0, 401)
    for k in range(300):
        A = P1[k] + s[:, None] * (Q1[k] - P1[k])
        B = P2[k] + s[:, None] * (Q2[k] - P2[k])
        sampled = np.linalg.norm(A[:, None] - B[None], axis=2).min()
        assert d[k] <= sampled + 1e-12 and sampled - d[k] < 0.02


def test_proximity_matches_sampling():
    """Proximity's mesh distance against dense sampling of both meshes, apart and interpenetrating."""
    rng = np.random.default_rng(2)
    w = np.array([(i, j) for i in range(31) for j in range(31) if i + j <= 30]) / 30.0

    def sample(X, F):
        T = X[F]
        return (T[:, None, 0] + w[None, :, :1] * (T[:, None, 1] - T[:, None, 0])
                + w[None, :, 1:] * (T[:, None, 2] - T[:, None, 0])).reshape(-1, 3)

    for trial in range(6):
        XA = rng.normal(scale=0.01, size=(12, 3))
        FA = np.array([rng.choice(12, 3, replace=False) for _ in range(10)])
        XB = rng.normal(scale=0.01, size=(12, 3)) + [0.025 if trial < 4 else 0.0, 0.0, 0.0]
        FB = np.array([rng.choice(12, 3, replace=False) for _ in range(10)])
        d, kind, i, j = bake_hand.Proximity(XA, FA).distance(XB, FB, cutoff=1.0)
        sampled = np.linalg.norm(sample(XA, FA)[:, None] - sample(XB, FB)[None], axis=2).min()
        assert d <= sampled + 1e-12 and sampled - d < 1e-3, (trial, d, sampled, kind)
    T = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    hit = bake_hand.segment_crosses_triangle
    seg = lambda a, b: (np.array([a], float), np.array([b], float))                # noqa: E731
    assert hit(*seg([0.2, 0.2, -1], [0.2, 0.2, 1]), T[None, 0], T[None, 1], T[None, 2])[0]
    assert not hit(*seg([0.8, 0.8, -1], [0.8, 0.8, 1]), T[None, 0], T[None, 1], T[None, 2])[0]
    assert not hit(*seg([0.2, 0.2, 0.1], [0.2, 0.2, 1]), T[None, 0], T[None, 1], T[None, 2])[0]


# --------------------------------------------------------------------------------------------- the rerun
ULPS = 2           # the rerun's tolerance: units in the last place of the arrays' float type at their largest value


def close_json(new, old, atol, where="hand_meta.json"):
    """The same JSON structure, keys, strings, booleans and integers; the floats to atol."""
    assert type(new) is type(old) or {type(new), type(old)} <= {int, float}, where
    if isinstance(old, dict):
        assert list(new) == list(old), where
        for k in old:
            close_json(new[k], old[k], atol, f"{where}.{k}")
    elif isinstance(old, list):
        assert len(new) == len(old), where
        for i, (a, b) in enumerate(zip(new, old)):
            close_json(a, b, atol, f"{where}[{i}]")
    elif isinstance(old, float):
        assert abs(new - old) <= atol, (where, new, old)
    else:
        assert new == old, where


def rerun_matches(args, names, tmp_path):
    """Run the bake with `args` into tmp_path and compare the files `names` with the committed ones: the same arrays (shapes
    and dtypes exact, the values to two units in the last place), OBJ files (faces and comments as text, the vertex
    coordinates as the keys') and record (the floats to the float32 keys' tolerance)."""
    assert bake_hand.main(args + ["--out", str(tmp_path)]) == 0
    tol = {}
    for name in names:
        if name.endswith(".npy"):
            new, old = np.load(tmp_path / name), np.load(os.path.join(ASSET, name))
            assert new.dtype == old.dtype and new.shape == old.shape, name
            tol[name] = ULPS * float(np.spacing(np.abs(old).max()))
            np.testing.assert_allclose(new, old, rtol=0, atol=tol[name], err_msg=name)
    atol32 = max(v for k, v in tol.items() if k.endswith("_kf.npy") and "hand" in k)
    for name in names:
        if name.endswith(".obj"):
            with open(tmp_path / name) as a, open(os.path.join(ASSET, name)) as b:
                new, old = a.read().splitlines(), b.read().splitlines()
            assert len(new) == len(old), name
            vn = np.array([[float(x) for x in s.split()[1:]] for s in new if s.startswith("v ")])
            vo = np.array([[float(x) for x in s.split()[1:]] for s in old if s.startswith("v ")])
            np.testing.assert_allclose(vn, vo, rtol=0, atol=atol32, err_msg=name)
            assert [s for s in new if not s.startswith("v ")] == [s for s in old if not s.startswith("v ")], name
        elif name.endswith(".json"):
            with open(tmp_path / name) as a, open(os.path.join(ASSET, name)) as b:
                close_json(json.load(a), json.load(b), atol32)


def test_rerun_reproduces_the_committed_files(tmp_path):
    """The committed outputs are the bake's: a rerun writes the same arrays (shapes and dtypes exact, the values to
    two units in the last place: the bake's matrix products go through numpy's BLAS, whose summation order may move a
    last bit, and the float32 keys round from float64), the same OBJ files (faces and comments as text, the vertex
    coordinates as the keys') and the same record (the floats to the float32 keys' tolerance, which the clearances
    inherit; line ends aside, which a checkout with core.autocrlf turns into CRLF)."""
    rerun_matches([], OUTPUTS, tmp_path)


GLIDE_OUTPUTS = ("hand_right_glide.obj", "hand_right_glide_kf.npy", "plane_held_glide_kf.npy", "arm_right_glide.obj",
                 "arm_right_glide_kf.npy", "hand_meta_glide.json")


def test_glide_rerun_reproduces_the_committed_files(tmp_path):
    """S5 Task 3: the glide throw's bake (throw_motion_glide.npz, the stage's files being S4's, checked and not written) writes
    the committed *_glide files and hand_meta_glide.json, to the same tolerances; nothing else lands in the directory."""
    rerun_matches(["--throw", "glide"], GLIDE_OUTPUTS, tmp_path)
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(GLIDE_OUTPUTS)


GLIDE2_OUTPUTS = ("hand_right_glide2.obj", "hand_right_glide2_kf.npy", "plane_held_glide2_kf.npy", "arm_right_glide2.obj",
                  "arm_right_glide2_kf.npy", "hand_meta_glide2.json", "block_glide2.obj")


def test_glide2_rerun_reproduces_the_committed_files(tmp_path):
    """S5 Task 4b: the glide2 throw's bake (throw_motion_glide2.npz: the right base on a block, the stage's files being S4's,
    checked and not written) writes the committed *_glide2 files, hand_meta_glide2.json and the block's mesh, to the same
    tolerances; nothing else lands in the directory."""
    rerun_matches(["--throw", "glide2"], GLIDE2_OUTPUTS, tmp_path)
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(GLIDE2_OUTPUTS)


def test_glide2_bake_refuses_the_wrong_motion(tmp_path, capsys):
    """The glide throw's motion is not the glide2 throw's (and the other way round): each bake refuses the other's npz, and a
    block throw's bake without a name for the block's OBJ is refused by the stage (bake_left); nothing is written."""
    assert bake_hand.main(["--throw", "glide2", "--motion", os.path.join(ASSET, "throw_motion_glide.npz"), "--out", str(tmp_path)]) == 1
    assert "is of the glide throw, not the glide2 the bake was asked for" in capsys.readouterr().out
    assert bake_hand.main(["--throw", "glide", "--motion", os.path.join(ASSET, "throw_motion_glide2.npz"), "--out", str(tmp_path)]) == 1
    assert "is of the glide2 throw, not the glide the bake was asked for" in capsys.readouterr().out
    assert list(tmp_path.iterdir()) == []
    motion = bake_hand.load_motion(os.path.join(ASSET, "throw_motion_glide2.npz"))
    with np.load(bake_hand.LEFT_POSE) as z:
        pose = {k: z[k] for k in z.files}
    left = bake_hand.bake_left(pose, bake_hand.load_visuals(bake_hand.LEFT_URDF), {}, motion, None, lambda *a: None)
    assert left["problems"] and "stands on a block" in left["problems"][0]


GLIDE3_OUTPUTS = ("hand_right_glide3.obj", "hand_right_glide3_kf.npy", "plane_held_glide3_kf.npy", "arm_right_glide3.obj",
                  "arm_right_glide3_kf.npy", "hand_meta_glide3.json", "block_glide3.obj")


def test_glide3_rerun_reproduces_the_committed_files(tmp_path):
    """S5 Task 4c: the glide3 throw's bake (throw_motion_glide3.npz: the glide2 throw 0.5 m to the +y side, the right base on its block,
    the stage's files being S4's, checked and not written) writes the committed *_glide3 files, hand_meta_glide3.json and the block's
    mesh, to the same tolerances; nothing else lands in the directory."""
    rerun_matches(["--throw", "glide3"], GLIDE3_OUTPUTS, tmp_path)
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(GLIDE3_OUTPUTS)


def test_glide3_bake_refuses_the_wrong_motion(tmp_path, capsys):
    """The glide2 throw's motion is not the glide3 throw's (and the other way round): each bake refuses the other's npz; nothing is
    written."""
    assert bake_hand.main(["--throw", "glide3", "--motion", os.path.join(ASSET, "throw_motion_glide2.npz"), "--out", str(tmp_path)]) == 1
    assert "is of the glide2 throw, not the glide3 the bake was asked for" in capsys.readouterr().out
    assert bake_hand.main(["--throw", "glide2", "--motion", os.path.join(ASSET, "throw_motion_glide3.npz"), "--out", str(tmp_path)]) == 1
    assert "is of the glide3 throw, not the glide2 the bake was asked for" in capsys.readouterr().out
    assert list(tmp_path.iterdir()) == []


def test_glide_bake_refuses_the_wrong_motion(tmp_path, capsys):
    """The s4 motion is not the glide throw's (its npz has no throw record): the glide bake refuses it, and the s4 bake
    refuses the glide motion; nothing is written."""
    assert bake_hand.main(["--throw", "glide", "--motion", os.path.join(ASSET, "throw_motion.npz"), "--out", str(tmp_path)]) == 1
    assert "is of the s4 throw, not the glide the bake was asked for" in capsys.readouterr().out
    assert bake_hand.main(["--motion", os.path.join(ASSET, "throw_motion_glide.npz"), "--out", str(tmp_path)]) == 1
    assert "is of the glide throw, not the s4 the bake was asked for" in capsys.readouterr().out
    assert list(tmp_path.iterdir()) == []
