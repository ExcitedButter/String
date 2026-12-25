"""Tests of the S4 validation tools (tool/plane/bgeo.py, check_creases.py, check_throw.py) without a run: the bgeo
reader on a file written here in HouGeoIO's layout, the creases' hinges and rest angles on the committed plane, the
rigid fit, the key interpolation against the bake's, the lumped masses, the log's violation lines. No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_check_tools.py
"""
from __future__ import annotations

import json
import os
import struct
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import bake_hand  # noqa: E402
import check_creases as cc  # noqa: E402
import check_throw as ct  # noqa: E402
import panel_mesh as pm  # noqa: E402
from bgeo import read_bgeo  # noqa: E402


# --------------------------------------------------------------------------------------- a bgeo writer
def _len(n):
    return bytes([n]) if n < 0xf1 else b"\xf2" + struct.pack("<H", n) if n < 0xffff else b"\xf4" + struct.pack("<I", n)


def _s(x):
    b = x.encode()
    return b"\x27" + _len(len(b)) + b


def _i(v):
    return b"\x11" + struct.pack("<b", v) if -0x80 <= v < 0x80 else \
        b"\x12" + struct.pack("<h", v) if -0x8000 <= v < 0x8000 else b"\x13" + struct.pack("<i", v)


def _ua(code, a):
    return b"\x40" + bytes([code]) + _len(len(a)) + a.tobytes()


def _arr(*items):
    return b"\x5b" + b"".join(items) + b"\x5d"


def write_bgeo(path, P, T):
    """A triangle mesh in the layout of ext/HouGeoIO's ExportHouGeo (src/HouGeo.cpp) with its BinaryWriter tokens."""
    P32 = np.asarray(P, np.float32)
    idx = np.asarray(T, np.int32).ravel()
    attr = _arr(_arr(_s("scope"), _s("public"), _s("type"), _s("numeric"), _s("name"), _s("P"), _s("options"),
                     b"\x7b" + _s("type") + b"\x7b" + _s("type") + _s("string") + _s("value") + _s("point") + b"\x7d"
                     + b"\x7d"),
                _arr(_s("size"), _i(3), _s("storage"), _s("fpreal32"), _s("values"),
                     _arr(_s("size"), _i(3), _s("storage"), _s("fpreal32"), _s("pagesize"), _i(1024),
                          _s("rawpagedata"), _ua(0x19, P32.ravel()))))
    body = _arr(_s("pointcount"), _i(len(P32)), _s("vertexcount"), _i(len(idx)), _s("primitivecount"), _i(len(T)),
                _s("topology"), _arr(_s("pointref"), _arr(_s("indices"), _ua(0x13, idx))),
                _s("attributes"), _arr(_s("pointattributes"), _arr(attr)),
                _s("primitives"), _arr(_arr(_arr(_s("type"), _s("Polygon_run")),
                                            _arr(_s("s_v"), b"\x13" + struct.pack("<i", 0), _s("n_p"),
                                                 b"\x13" + struct.pack("<i", len(T)), _s("n_v"),
                                                 _ua(0x13, np.full(len(T), 3, np.int32))))))
    with open(path, "wb") as f:
        f.write(b"\x7f" + struct.pack("<I", 0x624a534e) + body)


@pytest.mark.parametrize("n", [4, 300])                 # 300 points: lengths past one byte (0xf2 + uint16)
def test_bgeo_reader_round_trip(tmp_path, n):
    rng = np.random.default_rng(n)
    P = rng.normal(size=(n, 3))
    T = rng.integers(0, n, size=(2 * n, 3))
    write_bgeo(tmp_path / "x.bgeo", P, T)
    P2, T2 = read_bgeo(tmp_path / "x.bgeo")
    np.testing.assert_array_equal(P2, P.astype(np.float32).astype(np.float64))
    np.testing.assert_array_equal(T2, T)


def test_bgeo_reader_refuses_other_files(tmp_path):
    (tmp_path / "x.bgeo").write_bytes(b"PGEOMETRY V5\n")
    with pytest.raises(ValueError, match="magic"):
        read_bgeo(tmp_path / "x.bgeo")


# --------------------------------------------------------------------------------------- the creases
@pytest.fixture(scope="module")
def plane():
    return cc.load_plane()


def test_crease_hinges_carry_the_record_angles(plane):
    """Every fold of plane_a4.json has hinges along its whole crease, between its two panels, and their bending.cu
    dihedral at rest is the fold's angle (its magnitude: the sign follows the hinge's own orientation, b < c by vertex
    index, which varies along a crease) to within the change the relaxation recorded for that crease (plane_a4.json
    `relaxation.creases`, at most 2 deg; Task 4 fix round 4: the generator's mesh carries the requested angles to
    1e-6 deg); the panels' interior hinges bend by the recorded amount at most (flat before the relaxation)."""
    V, F, rec = plane
    relax = rec["relaxation"]
    creases, interior = cc.crease_hinges(F, rec)
    assert set(creases) == {f["name"] for f in rec["folds"]} == set(relax["creases"])
    for fo in rec["folds"]:
        H = creases[fo["name"]]
        assert len(H) == len(fo["vertices"]) - 1, fo["name"]          # a straight crease: one hinge per segment
        th = np.degrees(pm.hinge_angles(V, H))
        change = np.abs(np.abs(th) - abs(fo["signed_angle_deg"])).max()
        recorded = relax["creases"][fo["name"]]["max_abs_change_deg"]
        assert change == pytest.approx(recorded, abs=1e-9) and recorded <= 2.0, fo["name"]
    for name, H in interior.items():
        bend = np.abs(np.degrees(pm.hinge_angles(V, H))).max()
        assert len(H) and bend == pytest.approx(relax["panel_interior_max_abs_dihedral_deg"][name], abs=1e-9), name
    n_hinges = len(pm.hinges(F))
    assert sum(len(H) for H in creases.values()) + sum(len(H) for H in interior.values()) == n_hinges


def test_rigid_fit_recovers_a_rigid_motion(plane):
    V = plane[0]
    rng = np.random.default_rng(3)
    Q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
    Q *= np.sign(np.linalg.det(Q))
    X = V @ Q.T + [0.3, -1.2, 2.0]
    np.testing.assert_allclose(cc.rigid_fit(V, X), X, atol=1e-12)
    Y = X.copy()
    Y[0] += [0.0, 0.0, 1e-3]                                             # a deformed vertex stands out
    dev = np.linalg.norm(Y - cc.rigid_fit(V, Y), axis=1)
    assert np.argmax(dev) == 0


# --------------------------------------------------------------------------------------- the throw's tools
def test_keys_at_is_the_bakes_interpolation():
    K = np.random.default_rng(4).normal(size=(11, 5, 3))
    for t in (0.0, 0.004, 0.005, 0.0123, 0.05, 0.051, 1.0):
        np.testing.assert_array_equal(ct.keys_at(K, 0.005, t), bake_hand.at(K, 0.005, t))


def test_lumped_masses_and_centre_of_mass(plane):
    """On the committed (relaxed) mesh: its area and centre of mass, as the relaxation recorded them (the generator's
    `area_m2` and `center_of_mass_m` describe its own mesh: 4e-6 of the area and 5e-7 m apart)."""
    V, F, rec = plane
    m = ct.lumped_masses(V, F)
    relax = rec["relaxation"]
    assert m.sum() == pytest.approx(relax["area_m2"], rel=1e-12)
    assert m.sum() == pytest.approx(rec["area_m2"], rel=1e-5)
    np.testing.assert_allclose(m @ V / m.sum(), relax["center_of_mass_m"], atol=1e-12)
    np.testing.assert_allclose(m @ V / m.sum(), rec["center_of_mass_m"], atol=1e-6)


def test_log_violations(tmp_path):
    p = tmp_path / "run.log"
    p.write_text("[x] [error] frame 0: 10 pairs violate the minimum separation\n[x] [info] frame    1  outer 6\n"
                 "[x] [error] frame 7: 3 pairs violate the minimum separation\n")
    assert ct.log_violations(str(p)) == {1: 10, 8: 3}
    assert ct.log_violations(str(tmp_path / "none.log")) == {}
    # S7 Task 13 (R8): the line with its step, 'frame N (step N): K pairs ...', read as the old one
    q = tmp_path / "run_s7.log"
    q.write_text("[x] [error] frame 7 (step 7): 3 pairs violate the minimum separation\n"
                 "[x] [error] frame 0: 10 pairs violate the minimum separation\n")
    assert ct.log_violations(str(q)) == {8: 3, 1: 10}


def test_check_throw_refuses_a_missing_log_when_the_sweep_is_on(tmp_path, capsys):
    """The penetration sweep reports only in the run's console log, which cs_run does not write itself: with the scene's
    sweep on and the log absent the check refuses (exit 2, the reason on stderr, no JSON) rather than report 'no frame
    reported', which check_teaser.py --baseline would then read as a clean run (final review M10). The log present, or the
    sweep off, is no refusal."""
    run = tmp_path / "throw"
    os.makedirs(run)
    cfg = {"simulation": {"dt": 0.0025, "save_every": 1}, "logging": {"debug_check_penetration": True}}
    (run / "resolved_config.json").write_text(json.dumps(cfg))
    log = tmp_path / "throw.log"                                  # the default: <run>.log beside the directory
    with pytest.raises(ct.MissingInput, match="throw.log: no such file"):
        ct.analyse(str(run), str(log), log=lambda *x: None)
    with pytest.raises(ct.MissingInput, match="debug_check_penetration"):
        ct.analyse(str(run), None, log=lambda *x: None)          # no log named at all
    assert ct.main([str(run), "--json", str(tmp_path / "out.json")]) == 2
    err = capsys.readouterr().err
    assert err.startswith("check_throw.py: FAIL: ") and "throw.log: no such file" in err and "tee" in err
    assert ct.main([str(run), "--log", str(tmp_path / "elsewhere.log")]) == 2
    assert "elsewhere.log: no such file" in capsys.readouterr().err
    assert not (tmp_path / "out.json").exists()
    log.write_text("")                                            # present (empty: no report): not refused
    ct.require_log(cfg, str(log))
    os.remove(log)
    ct.require_log(dict(cfg, logging={"debug_check_penetration": False}), str(log))    # the sweep off: no evidence needed
    ct.require_log({"simulation": cfg["simulation"]}, None)


def test_angle_change_wraps():
    """A hinge near +-180 deg that moves across it changes by a little, not by 360 deg."""
    np.testing.assert_allclose(cc.wrap_deg([179.5 - (-179.5), -179.0 - 179.0, 2.0, -2.0]), [-1.0, 2.0, 2.0, -2.0])


def test_committed_plane_has_no_pair_ccd_cannot_step_from(tmp_path):
    """The reason for the 6 mm layer gap (doc/aero-s4-teaser.md sec. 1): no rest pair of the committed plane is locked
    at toi = 0 by additive CCD's fallback (a pair inside xi whose vertices are within xi too), at the scenes' pair
    offset xi = 2 x 5e-5 m (the plane's contact thickness since Task 4 fix round 2), where the relaxed plane has no rest
    pair inside it at all (the generator's had 4 vertex-triangle and 14 edge-edge, none locked: Task 4 fix round 4), nor
    at the 2 x 1e-4 m of the scenes before (4 and 26 inside on the relaxed plane, 10 and 48 on the generator's, none
    locked), while at 2 x 1e-4 m the 4 mm plane had 42 vertex-triangle and 114 edge-edge such pairs, from four vertex
    pairs 0.196-0.197 mm apart at the nose and at V, and the solver's outer loop stalled on it at alpha = 0."""
    import gen_paper_plane
    import gen_teaser_scene as gts
    V, F, rec = cc.load_plane()
    with open(os.path.join(gts.CONFIG, "teaser_shell_only.json")) as f:
        xi = 2.0 * json.load(f)["bodies"][0]["thickness"]
    assert xi == 1e-4 and rec["layer_gap_m"] == 0.006
    r = cc.rest_contact(V, F, xi)
    assert (r["vertex_triangle_inside"], r["edge_edge_inside"]) == (0, 0)
    before = rec["relaxation"]["rest_pairs_inside_xi"]["before"]
    assert (before["vertex_triangle_inside"], before["edge_edge_inside"]) == (4, 14)
    xi_r1 = 2e-4
    r1 = cc.rest_contact(V, F, xi_r1)
    assert (r1["vertex_triangle_inside"], r1["edge_edge_inside"]) == (4, 26)
    assert r1["vertex_triangle_locked"] == r1["edge_edge_locked"] == 0 and r1["close_vertex_pairs"] == []
    assert gen_paper_plane.main(["--layer-gap", "4", "--out-obj", str(tmp_path / "p.obj"),
                                 "--out-json", str(tmp_path / "p.json")]) == 0
    V4, F4, _ = cc.load_plane(str(tmp_path / "p.json"))
    r4 = cc.rest_contact(V4, F4, xi_r1)
    assert (r4["vertex_triangle_locked"], r4["edge_edge_locked"]) == (42, 114)
    assert sorted(round(p["distance_m"] * 1e3, 3) for p in r4["close_vertex_pairs"]) == [0.196, 0.196, 0.197, 0.197]


def test_crease_change_and_kink():
    """A crease turning as a whole is no kink; one hinge turning alone is (ruling R15's 'no local kink')."""
    assert cc.crease_change([3.0, 3.0, 3.0, 3.0]) == (3.0, 0.0)
    m, k = cc.crease_change([1.0, 1.0, 1.0, -73.0, 1.0])
    assert m == 73.0 and k == 74.0


def test_throw_phases_and_bounds():
    """The motion's phases from hand_meta.json, the hold bounded at 5 deg and the thrust at 10 (ruling R15), then the
    time after the motion."""
    ph = cc.throw_phases()
    names = [p[0] for p in ph]
    assert names[:3] == ["reach", "hold", "thrust"] and names[-1] == "after the motion"
    bounds = {p[0]: p[3] for p in ph}
    assert bounds["hold"] == 5.0 and bounds["thrust"] == 10.0 and bounds["reach"] is None
    assert [(p[1], p[2]) for p in ph if p[0] in ("hold", "thrust")] == [(0.5, 0.7), (0.7, 0.95)]   # fix round 3


def test_release_window():
    """The speed's window [t_r + 0.01, t_r + 0.1] s (ruling R15) takes the frames inside it, ends included; a catch
    shows along x."""
    rows = [dict(frame=f, t=f * 0.005, v_com=[1.5 if f < 200 else 0.4, 0.0, 0.0]) for f in range(185, 215)]
    win, sp, vx = ct.release_window(rows, 0.95)
    assert [r["frame"] for r in win] == list(range(192, 211))
    assert sp.min() == 0.4 and sp.max() == 1.5 and vx.min() == 0.4 and vx.max() == 1.5


def test_release_window_of_a_clean_ballistic_release():
    """Why the verdict is along the thrust (Task 4 fix round 2): a plane leaving at 1.48 m/s along x and 0.16 m/s up
    and falling freely keeps its velocity along x, but gravity takes its speed out of 1.5 m/s +- 10 % by t_r + 0.1 s."""
    t_r, g = 0.95, 9.81
    rows = [dict(frame=f, t=f * 0.005, v_com=[1.48, 0.0, 0.16 - g * max(0.0, f * 0.005 - t_r)]) for f in range(185, 215)]
    win, sp, vx = ct.release_window(rows, t_r)
    lo, hi = ct.SPEED * (1 - ct.SPEED_TOL), ct.SPEED * (1 + ct.SPEED_TOL)
    assert lo <= vx.min() and vx.max() <= hi
    assert sp.max() > hi


def test_rest_window():
    """The landing's rest test (Task 4 review): the centre of mass slower than 0.01 m/s at EVERY frame of the run's last
    0.1 s (41 frames at 2.5 ms, 21 at 5 ms, ends included); one fast frame in it and the plane is not at rest."""
    for dt, n in ((0.0025, 41), (0.005, 21)):
        rows = [dict(t=k * dt, v_com=[0.0, 0.0, 0.002]) for k in range(int(round(2.0 / dt)) + 1)]
        win, sp, rest = ct.rest_window(rows)
        assert len(win) == n and rest and sp.max() == pytest.approx(0.002)
        rows[-n]["v_com"] = [0.011, 0.0, 0.0]
        assert not ct.rest_window(rows)[2]
        rows[-n]["v_com"], rows[-n - 1]["v_com"] = [0.0, 0.0, 0.0], [0.5, 0.0, 0.0]     # before the window: not counted
        assert ct.rest_window(rows)[2]


def test_lasting_drops_a_one_frame_spike():
    """thrust_persistence.lasting: the running median of three frames (two at the ends) keeps a lasting change and
    drops a one-frame spike."""
    import thrust_persistence as tp
    np.testing.assert_allclose(tp.lasting([0.0, 0.0, 50.0, 0.0, 0.0]), [0.0, 0.0, 0.0, 0.0, 0.0])
    np.testing.assert_allclose(tp.lasting([1.0, 5.0, 5.0, 5.0, 1.0]), [3.0, 5.0, 5.0, 5.0, 3.0])


# ------------------------------------------------------------------------- the stage's colliders (S5 Task 1)
def test_table_box_and_the_planes_gap_to_it():
    """check_throw.table_box takes the table's top from the static collider named "table", and table_gap is the lowest
    plane vertex over its footprint (not under its underside) above the top, less the plane's contact offset xi."""
    V, F = bake_hand.box_mesh([0.3, 0.3, 0.3863], [1.7, 1.7, 0.4063])
    box = ct.table_box([("dryer", V * 0.0, F), ("table", V, F)])
    assert box.aligned and box.lo == pytest.approx((0.3, 0.3, 0.3863)) and box.hi == pytest.approx((1.7, 1.7, 0.4063))
    assert (box.z_under, box.z_top, box.far_x) == pytest.approx((0.3863, 0.4063, 1.7))
    assert ct.table_box([("dryer", V, F)]) is None
    xi = 5e-5
    X = np.array([[1.0, 1.0, 0.4063 + xi + 1e-4], [1.0, 1.1, 0.4063 + xi + 3e-3], [1.9, 1.0, 0.1],      # beside the table
                  [1.0, 1.0, 0.2]])                                                                    # under its underside
    assert ct.table_gap(X, box, xi) == pytest.approx(1e-4)
    assert ct.table_gap(X[2:], box, xi) is None                                    # nothing over the footprint
    assert ct.table_gap(X[[1]], box, xi) == pytest.approx(3e-3)


def _old_table(V, X, xi):
    """The tool's table before S8 Task 8e, verbatim: the vertices' axis-aligned bounding box, its distance and its gap."""
    x0, x1 = V[:, 0].take([V[:, 0].argmin(), V[:, 0].argmax()])
    y0, y1 = V[:, 1].take([V[:, 1].argmin(), V[:, 1].argmax()])
    zb, zt = float(V[:, 2].min()), float(V[:, 2].max())
    over = (X[:, 0] >= x0) & (X[:, 0] <= x1) & (X[:, 1] >= y0) & (X[:, 1] <= y1) & (X[:, 2] >= zb)
    gap = float(X[over, 2].min() - zt - xi) if over.any() else None
    return bake_hand.box_distance(X, (x0, y0, zb), (x1, y1, zt)), gap, x1


def test_an_axis_aligned_table_gives_the_old_numbers_bit_for_bit():
    """S8 Task 8e: for an axis-aligned table the oriented box is the old bounding box: the same distances, gaps and far edge to the
    last bit (every scene before the rig's turned table checks as it did)."""
    V, F = bake_hand.box_mesh([0.3, 0.2, 0.38630014657974243], [1.7000000476837158, 1.7, 0.4063001573085785])
    box = ct.TableBox(V, F)
    rng = np.random.default_rng(7)
    X = np.column_stack([rng.uniform(0.0, 2.5, 4000), rng.uniform(-0.2, 2.0, 4000), rng.uniform(0.0, 1.5, 4000)])
    d_old, g_old, x1 = _old_table(V, X, 5e-5)
    assert box.aligned and np.array_equal(box.distance(X), d_old) and box.far_x == x1
    assert ct.table_gap(X, box, 5e-5) == g_old
    for k in (3, 50, 700):
        assert ct.table_gap(X[:k], box, 5e-5) == _old_table(V, X[:k], 5e-5)[1]


def _turned_table(angle_deg=45.0, c=(1.5561, 0.8332), ha=0.635, hb=0.381, z=(0.3863, 0.4063)):
    V, F = bake_hand.box_mesh([-ha, -hb, z[0]], [ha, hb, z[1]])
    a = np.radians(angle_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    V = V.copy()
    V[:, :2] = V[:, :2] @ R.T + np.asarray(c)
    return V, F, R


def test_a_turned_table_is_its_oriented_box_not_the_bounding_one():
    """S8 Task 8e: the rig's table turned 45 deg - a point inside the axis-aligned bounding box's corner region lies 0.2 m from the
    true top (the old measure said 0); the over-footprint test, the gap, the box's frame and corners; the bounding box covers about
    twice the top."""
    ha, hb = 0.635, 0.381
    V, F, R = _turned_table(ha=ha, hb=hb)
    box = ct.TableBox(V, F)
    assert not box.aligned and (box.z_under, box.z_top) == pytest.approx((0.3863, 0.4063))
    assert box.far_x == pytest.approx(1.5561 + np.cos(np.radians(45)) * (ha + hb))                # its farthest corner in x
    assert sorted([box.hi[0], box.hi[1]]) == pytest.approx(sorted([ha, hb])) and box.c == pytest.approx([1.5561, 0.8332])
    assert abs(box.u @ box.v) < 1e-12 and np.linalg.norm(box.corners_xy - V[V[:, 2] > 0.4][:, :2].mean(0), axis=1) == pytest.approx(
        [np.hypot(ha, hb)] * 4)
    c = np.array([1.5561, 0.8332])
    ua = R[:, 0]                                                               # the box's long axis in the world
    P = np.array([[*(c + (ha + 0.2) * ua), 0.3963]])                         # 0.2 m beyond the long end, mid-thickness
    lo, hi = V.min(0), V.max(0)
    assert (P[0] > lo).all() and (P[0] < hi).all()                            # inside the bounding box
    assert bake_hand.box_distance(P, lo, hi)[0] == 0.0                        # the old measure: in contact
    assert box.distance(P)[0] == pytest.approx(0.2, abs=1e-12)               # the true box: 0.2 m away
    assert not box.over(P)[0] and ct.table_gap(P, box, 5e-5) is None
    Q = np.array([[*(c + 0.5 * ua), 0.4063 + 0.1], [*(c + (ha + 0.2) * ua), 0.4063 + 0.01]])
    assert box.over(Q).tolist() == [True, False] and ct.table_gap(Q, box, 5e-5) == pytest.approx(0.1 - 5e-5)
    assert box.distance(Q) == pytest.approx([0.1, np.hypot(0.2, 0.01)], abs=1e-12)
    aabb_area = (hi[0] - lo[0]) * (hi[1] - lo[1])
    assert aabb_area / (4 * ha * hb) == pytest.approx(2.13, abs=0.01)         # the bounding box: about twice the top


def test_the_table_box_refuses_a_mesh_that_is_not_a_box():
    V, F = bake_hand.box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 0.02])
    with pytest.raises(ValueError, match="closed 8-vertex box"):
        ct.TableBox(np.vstack([V, [[0.5, 0.5, 0.01]]]), F)
    W = V.copy()
    W[np.flatnonzero(W[:, 2] > 0.01)[0], 0] += 0.05                           # one top corner moved: not over the underside's
    with pytest.raises(ValueError, match="do not stand over each other"):
        ct.TableBox(W, F)
    W = V.copy()
    W[np.flatnonzero(W[:, 2] > 0.01)[0], 2] += 0.005                           # a top corner higher: not two z levels of 4
    with pytest.raises(ValueError, match="4 at its top"):
        ct.TableBox(W, F)


def test_the_flight_window_ends_past_the_table():
    """S8 Task 8e: the window ends at the first frame with every vertex at x >= the footprint's farthest x - an aligned table's far
    edge (as before), a turned one's farthest corner, not where the plane leaves the footprint (it still nears the side after) - or
    at a touchdown; for a turned table the last frame with a vertex over the footprint is returned too."""
    V, F = bake_hand.box_mesh([0.3, 0.2, 0.3863], [1.7, 1.7, 0.4063])
    aligned = ct.TableBox(V, F)
    rows = [dict(t=0.9 + 0.1 * i, frame=i, x_min=1.2 + 0.15 * i, z_min=0.9, table_gap=0.4) for i in range(8)]
    flight, past, last = ct.flight_window(rows, 1.0, aligned, 0.0625, 5e-5, 1e-4)
    assert [r["frame"] for r in flight] == [1, 2, 3, 4] and past["frame"] == 4 and last is None      # x_min 1.8 >= 1.7 at frame 4
    Vt, Ft, _ = _turned_table()
    turned = ct.TableBox(Vt, Ft)
    over = [False, True, True, True, False, False, False, False, False]          # frame 0 before t_r; off the footprint at frame 4
    rows = [dict(t=0.9 + 0.1 * i, frame=i, x_min=1.2 + 0.15 * i, z_min=0.9, table_gap=0.4 if over[i] else None,
                 over_footprint=over[i], over_z_min=0.8 if over[i] else None) for i in range(9)]
    flight, past, last = ct.flight_window(rows, 1.0, turned, 0.0625, 5e-5, 1e-4)         # far_x 2.274: x_min 2.25 at 7, 2.4 at 8
    assert [r["frame"] for r in flight] == [1, 2, 3, 4, 5, 6, 7, 8] and past["frame"] == 8 and last["frame"] == 3
    rows[5]["z_min"] = 0.0625 + 5e-5 + 1e-4                                     # a touchdown on the floor ends it first
    flight, past, last = ct.flight_window(rows, 1.0, turned, 0.0625, 5e-5, 1e-4)
    assert [r["frame"] for r in flight] == [1, 2, 3, 4, 5] and past is None and last["frame"] == 3


def test_static_meshes_refuses_a_moving_collider_after_the_hand(tmp_path):
    V, F = bake_hand.box_mesh([0.0, 0.0, 0.0], [1.0, 1.0, 1.0])
    obj = tmp_path / "box.obj"
    obj.write_text("".join("v %r %r %r\n" % tuple(float(x) for x in v) for v in V)
                   + "".join("f %d %d %d\n" % tuple(int(x) for x in f + 1) for f in F))
    hand = {"name": "hand_right", "file": str(obj), "motion": {"type": "keyframes"}}
    cfg = {"colliders": [hand, {"name": "table", "file": str(obj)}]}
    (name, V2, F2), = ct.static_meshes(cfg)
    assert name == "table" and V2.shape == (8, 3) and F2.shape == (12, 3)
    cfg["colliders"][1]["motion"] = None                                           # as resolved_config.json writes it
    assert [n for n, _, _ in ct.static_meshes(cfg)] == ["table"]
    assert ct.static_meshes({"colliders": [hand]}) == []                           # the S4 scene: no static collider
    cfg["colliders"][1]["motion"] = {"type": "keyframes"}
    with pytest.raises(ValueError, match="has a motion"):
        ct.static_meshes(cfg)


# ------------------------------------------------------------------ the landing's verdict (S5 Task 3; T1 review M1)
D_HAT, TOL = 1e-4, ct.GAP_TOL


def floor_gaps(n, touch_from=None, rest=D_HAT, height=0.5):
    """A plane coming down: the floor gap falls from `height` to 0 at `touch_from` and rests at `rest` from there."""
    return [max(rest, height * (1.0 - i / touch_from)) if touch_from else height for i in range(n)]


def test_landing_on_the_floor_without_a_table():
    """No table in the scene (table_gap None): the plane landed on the floor when it touched it, ends in contact with it and
    was never below the offset."""
    v = ct.landing_verdict(floor_gaps(10, touch_from=6), None, D_HAT)
    assert v["landed_on"] == "floor" and v["passed"] and v["table"] is None
    assert v["floor"]["first"] == 6 and v["floor"]["last"] == pytest.approx(D_HAT) and v["floor"]["min"] >= 0.0
    assert v["floor"]["on_floor"]


def test_landing_on_the_floor_with_a_table_the_plane_never_meets():
    """The S4 throw's case on the stage: a table in the scene, the plane flies past it (no vertex over its footprint, or one
    far above): the verdict is the floor's."""
    v = ct.landing_verdict(floor_gaps(10, touch_from=6), [None] * 10, D_HAT)
    assert v["landed_on"] == "floor" and v["passed"]
    assert v["table"]["first"] is None and v["table"]["min"] is None and not v["table"]["on_table"]
    v = ct.landing_verdict(floor_gaps(10, touch_from=6), [0.3] * 10, D_HAT)
    assert v["landed_on"] == "floor" and v["table"]["first"] is None and v["table"]["min"] == pytest.approx(0.3)


def test_landing_on_the_tables_top():
    """The plane rests on the table's top (its gap to the top within d_hat at the end, never below it) and has not touched
    the floor, 0.34 m below: it has landed, on the table."""
    table = [0.5, 0.3, 0.1, 0.02, D_HAT, D_HAT, D_HAT]
    v = ct.landing_verdict([0.84] * 7, table, D_HAT)
    assert v["landed_on"] == "table" and v["passed"]
    assert v["floor"]["first"] is None and not v["floor"]["on_floor"]
    assert v["table"]["first"] == 4 and v["table"]["on_table"] and v["table"]["min"] == pytest.approx(D_HAT)
    assert v["table"]["last"] == pytest.approx(D_HAT)


def test_landing_on_neither():
    """Still in the air at the end of the run, or hovering within sight of both: neither."""
    v = ct.landing_verdict([0.5, 0.4, 0.3, 0.2], [None, None, None, None], D_HAT)
    assert v["landed_on"] is None and not v["passed"]
    v = ct.landing_verdict([0.9, 0.9, 0.9], [0.3, 0.2, 0.1], D_HAT)               # over the table, 0.1 m above its top
    assert v["landed_on"] is None and not v["passed"] and not v["table"]["on_table"]
    # touched the table's edge and flew on: it touched, but ends in the air over neither
    v = ct.landing_verdict([0.9, 0.9, 0.9, 0.9], [0.3, D_HAT, None, None], D_HAT)
    assert v["landed_on"] is None and v["table"]["first"] == 1 and not v["table"]["on_table"]


def test_landing_on_the_table_then_the_floor():
    """The S4 throw on the stage (T1): the plane comes down on the table's far edge, teeters, slides off and lands on the floor.
    It ends in contact with the floor and over no part of the table: the floor's verdict, whatever the table saw on the way."""
    n = 12
    floor = [0.84] * 6 + [0.5, 0.2, 0.05, 0.001, D_HAT, D_HAT]
    table = [0.5, 0.2, 0.05, D_HAT, D_HAT, D_HAT] + [None] * 6
    v = ct.landing_verdict(floor, table, D_HAT)
    assert v["landed_on"] == "floor" and v["passed"]
    assert v["table"]["first"] == 3 and not v["table"]["on_table"] and v["table"]["last"] is None
    assert v["floor"]["first"] == 10 and v["floor"]["on_floor"]


def test_landing_is_refused_below_the_offset():
    """A gap below zero is a penetration of the contact offset: the plane has not landed, on the floor or on the table."""
    v = ct.landing_verdict(floor_gaps(10, touch_from=6)[:-1] + [-1e-4], None, D_HAT)
    assert v["landed_on"] is None and not v["passed"] and v["floor"]["min"] < 0.0
    v = ct.landing_verdict([0.84] * 5, [0.2, 0.05, D_HAT, -2e-4, D_HAT], D_HAT)
    assert v["landed_on"] is None and not v["passed"] and not v["table"]["on_table"]


def test_landing_contact_band_is_d_hat_plus_the_round_off():
    """In contact is a gap within d_hat + GAP_TOL of zero (a resting contact sits at the target to round-off)."""
    inside, outside = D_HAT + 0.5 * TOL, D_HAT + 2.0 * TOL
    assert ct.landing_verdict([0.5, inside], None, D_HAT)["landed_on"] == "floor"
    assert ct.landing_verdict([0.5, outside], None, D_HAT)["landed_on"] is None
    assert ct.landing_verdict([0.5, 0.5], [0.5, inside], D_HAT)["landed_on"] == "table"
    assert ct.landing_verdict([0.5, 0.5], [0.5, outside], D_HAT)["landed_on"] is None


# ------------------------------------------------------------------------- the glide throw's checks (S5 Task 3)
def test_meta_path_follows_the_strip_keys_name():
    """The bake's record of a run is named by the strip's key file: S4's plane_held_kf.npy -> hand_meta.json, the glide
    throw's plane_held_glide_kf.npy -> hand_meta_glide.json, beside it."""
    asset = os.path.join(HERE, "..", "..", "asset", "aero")
    assert os.path.basename(ct.meta_path_for(os.path.join(asset, "plane_held_kf.npy"))) == "hand_meta.json"
    assert os.path.basename(ct.meta_path_for(os.path.join(asset, "plane_held_glide_kf.npy"))) == "hand_meta_glide.json"
    assert os.path.dirname(ct.meta_path_for(os.path.join(asset, "plane_held_glide_kf.npy"))) == os.path.dirname(
        os.path.abspath(os.path.join(asset, "plane_held_glide_kf.npy")))
    assert os.path.basename(ct.meta_path_for("elsewhere.npy")) == "hand_meta.json"
    cfg = {"bodies": [{"dirichlet": [{"motion": {"file": os.path.join(asset, "plane_held_glide_kf.npy")}}]}]}
    assert os.path.basename(cc.meta_path_of_run(cfg)) == "hand_meta_glide.json"
    cfg["bodies"][0]["dirichlet"][0]["motion"]["file"] = os.path.join(asset, "plane_held_kf.npy")
    assert os.path.basename(cc.meta_path_of_run(cfg)) == "hand_meta.json"
    assert os.path.basename(cc.meta_path_of_run({"bodies": [{}]})) == "hand_meta.json"


def test_throw_phases_of_the_glide_record():
    """check_creases takes the glide throw's phases from its record: the hold 0.5-0.7 s (5 deg) and the thrust 0.7-1.05 s
    (10 deg), the same bounds."""
    ph = cc.throw_phases(os.path.join(ct.ASSET, "hand_meta_glide.json"))
    d = {p[0]: p for p in ph}
    assert (d["hold"][1], d["hold"][2], d["hold"][3]) == (0.5, 0.7, 5.0)
    assert (d["thrust"][1], d["thrust"][2], d["thrust"][3]) == (0.7, 1.05, 10.0)
    assert d["after the motion"][1] == 1.5
    assert [p[0] for p in ct.phases(os.path.join(ct.ASSET, "hand_meta_glide.json"))][-1] == "held still"


def test_lumped_masses_weighted_by_the_nose_clip(plane):
    """The centre of mass the throw's checks use is the shell's: a third of each triangle's mass on its corners, the clip's
    factor on its triangles; with a factor of 1 everywhere it is the uniform one."""
    V, F, rec = plane
    body = {"mass_scale": [[0, 5, 1.0]]}
    m1 = ct.lumped_masses(V, F, ct.face_factors(body, len(F)))
    np.testing.assert_array_equal(m1, ct.lumped_masses(V, F))
    assert ct.face_factors({}, len(F)) is None
    factor = np.ones(len(F))
    sel = (V[F].mean(axis=1)[:, 0] > V[:, 0].max() - 0.04)
    factor[sel] = 8.0
    m = ct.lumped_masses(V, F, factor)
    com_clip, com_0 = m @ V / m.sum(), ct.lumped_masses(V, F) @ V / ct.lumped_masses(V, F).sum()
    assert com_clip[0] > com_0[0] + 0.02                     # the centre of mass moves toward the nose
    ranges = [[int(i), 1, 8.0] for i in np.flatnonzero(sel)]
    np.testing.assert_allclose(ct.face_factors({"mass_scale": ranges}, len(F)), factor)
    np.testing.assert_allclose(ct.lumped_masses(V, F, ct.face_factors({"mass_scale": ranges}, len(F))), m)


def test_keys_throw_reads_the_release_and_the_peak_acceleration():
    """keys_throw on strip keys of a known path: a constant acceleration a from rest at the thrust's start to t_r gives the
    release velocity a (t_r - t_thrust) over the last interval's mean (a (T - dt / 2)) and the acceleration a everywhere."""
    dt, a, t0, t_r = 0.005, 8.0, 0.2, 0.5
    t = np.arange(0, 121) * dt
    x = np.where(t < t0, 0.0, np.where(t <= t_r, 0.5 * a * (t - t0) ** 2, 0.5 * a * (t_r - t0) ** 2 + a * (t_r - t0) * (t - t_r)))
    K = np.zeros((len(t), 3, 3))
    K[:, :, 0] = x[:, None] + np.array([0.0, 0.01, 0.02])
    r = ct.keys_throw(K, dt, t_r, t0)
    assert r["speed"] == pytest.approx(a * (t_r - t0 - 0.5 * dt), rel=1e-9)
    assert r["peak_acc"] == pytest.approx(a, rel=1e-6)                       # a / 2 at the first and last keys, a between
    assert r["v"] == pytest.approx([r["speed"], 0.0, 0.0])
    with pytest.raises(ValueError, match="not a key"):
        ct.keys_throw(K, dt, 0.5013, t0)


def test_box_distance_to_the_table():
    """bake_hand.box_distance: the exact distance of points to an axis-aligned box, 0 inside."""
    lo, hi = [0.3, 0.3, 0.3863], [1.7, 1.7, 0.4063]
    X = np.array([[1.0, 1.0, 0.39], [1.0, 1.0, 1.0], [1.8, 1.0, 0.39], [1.8, 1.8, 0.5], [0.0, 1.0, 0.0]])
    d = bake_hand.box_distance(X, lo, hi)
    np.testing.assert_allclose(d, [0.0, 1.0 - 0.4063, 0.1, np.sqrt(0.1 ** 2 + 0.1 ** 2 + 0.0937 ** 2),
                                   np.sqrt(0.3 ** 2 + 0.3863 ** 2)], rtol=1e-12)


# --------------------------------------------------------------- the release along the nose (S5 Task 4b)
def test_meta_path_of_the_glide2_throw():
    """The glide2 throw's run finds its record by the strip's key file: plane_held_glide2_kf.npy -> hand_meta_glide2.json."""
    asset = os.path.join(HERE, "..", "..", "asset", "aero")
    assert os.path.basename(ct.meta_path_for(os.path.join(asset, "plane_held_glide2_kf.npy"))) == "hand_meta_glide2.json"
    cfg = {"bodies": [{"dirichlet": [{"motion": {"file": os.path.join(asset, "plane_held_glide2_kf.npy")}}]}]}
    assert os.path.basename(cc.meta_path_of_run(cfg)) == "hand_meta_glide2.json"
    ph = cc.throw_phases(os.path.join(ct.ASSET, "hand_meta_glide2.json"))
    d = {p[0]: p for p in ph}
    assert (d["hold"][1], d["hold"][2], d["hold"][3]) == (0.5, 0.7, 5.0)
    assert (d["thrust"][1], d["thrust"][2], d["thrust"][3]) == (0.7, 1.05, 10.0)


def test_angle_between_vectors_and_the_chord():
    """angle_deg is the angle between two vectors (robust at 0 and 180); chord_of_pitch the nose axis of a pure pitch."""
    assert ct.angle_deg([1, 0, 0], [0, 1, 0]) == pytest.approx(90.0)
    assert ct.angle_deg([1, 0, 0], [2, 0, 0]) == 0.0 and ct.angle_deg([1, 0, 0], [-3, 0, 0]) == pytest.approx(180.0)
    assert ct.angle_deg([1.0, 0.0, 1e-9], [1.0, 0.0, 0.0]) == pytest.approx(np.degrees(1e-9), rel=1e-6)    # no arccos(1 - eps) loss
    np.testing.assert_allclose(ct.chord_of_pitch(0.0), [1, 0, 0])
    np.testing.assert_allclose(ct.chord_of_pitch(5.0), [np.cos(np.radians(5)), 0, np.sin(np.radians(5))])
    v = 2.8 * ct.chord_of_pitch(5.0)                                                    # a release along the nose: 0 deg off the chord
    assert ct.angle_deg(v, ct.chord_of_pitch(5.0)) < 1e-6
    assert ct.angle_deg([2.8, 0, 0], ct.chord_of_pitch(5.0)) == pytest.approx(5.0)       # a horizontal release: 5 deg off


def test_keys_throw_gives_the_elevation_of_the_release_velocity():
    """keys_throw on strip keys of a path rising at 5 deg: the elevation of the release velocity is 5 deg."""
    dt, t0, t_r = 0.005, 0.2, 0.5
    t = np.arange(0, 121) * dt
    s = np.clip((t - t0) / (t_r - t0), 0.0, 1.0)
    along = 2.8 * (t_r - t0) * (s * s * s * (10 - 15 * s + 6 * s * s)) * 0.5               # a smooth path along the 5 deg line
    ex = ct.chord_of_pitch(5.0)
    K = np.zeros((len(t), 3, 3))
    K[:] = (np.where(t > t_r, along[np.searchsorted(t, t_r)], along))[:, None, None] * ex
    r = ct.keys_throw(K, dt, t_r, t0)
    assert r["elevation_deg"] == pytest.approx(5.0, abs=1e-9)
    assert ct.angle_deg(r["v"], ex) < 1e-9


def test_ballistic_deviation_is_zero_for_a_free_flight_and_sees_a_catch():
    """The velocity less gravity's from the release on: constant for a body flying free (whatever its backward-difference offset),
    and the size of a kick for a catch."""
    g = np.array([0.0, 0.0, -9.81])
    dt, t_r = 0.001, 1.05
    v0 = np.array([2.789, 0.0, 0.244])
    rows = [dict(t=round(t_r + k * dt, 9), v_com=(v0 + g * k * dt).tolist()) for k in range(0, 101)]
    assert ct.ballistic_deviation(rows, t_r, g) < 1e-12
    kicked = [dict(r) for r in rows]
    for r in kicked[40:]:
        r["v_com"] = [r["v_com"][0] - 0.05, r["v_com"][1], r["v_com"][2]]
    assert ct.ballistic_deviation(kicked, t_r, g) == pytest.approx(0.05)
    with pytest.raises(StopIteration):
        ct.ballistic_deviation(rows[1:], t_r, g)                                       # the row of t_r is needed


def test_direction_verdict_judges_the_ballistic_departure_only_without_air():
    """direction_verdict: no limit, no verdict (True); with a chord limit the angle decides, and the velocity less gravity's too
    where a ballistic limit is set (a run without air); in a coupled run (limit None) the air's force may move it."""
    assert ct.direction_verdict(5.0, None, 1.0, 0.01) is True
    assert ct.direction_verdict(0.138, 2.0, 9e-6, 0.01) is True
    assert ct.direction_verdict(2.5, 2.0, 9e-6, 0.01) is False                 # off the chord
    assert ct.direction_verdict(0.138, 2.0, 0.05, 0.01) is False               # a catch, without air
    assert ct.direction_verdict(0.166, 2.0, 0.429, None) is True               # the air's 0.4 m/s over the window: reported
    assert ct.direction_verdict(3.0, 2.0, 0.429, None) is False


def test_chord_of_pitch_turned_by_the_throws_heading():
    """S8's crossing throws (Task 7b): the record's chord is its pitch turned by the heading about the vertical, R_z(psi) (cos p, 0,
    sin p); at heading 0 (every throw before S8's) the chord is the plain one, bit for bit. The cross_h100 record's release velocity
    (2.6211, 0.9540, 0.2440) m/s lies along the chord of pitch 5 at heading 20, and 20 deg off the plain chord."""
    p, h = np.radians(5.0), np.radians(20.0)
    np.testing.assert_allclose(ct.chord_of_pitch(5.0, 20.0), [np.cos(h) * np.cos(p), np.sin(h) * np.cos(p), np.sin(p)], atol=1e-15)
    assert np.array_equal(ct.chord_of_pitch(5.0, 0.0), ct.chord_of_pitch(5.0))
    assert np.array_equal(ct.chord_of_pitch(5.0, 0), ct.chord_of_pitch(5.0))
    assert ct.angle_deg([2.6211, 0.9540, 0.2440], ct.chord_of_pitch(5.0, 20.0)) < 0.05
    off = np.degrees(np.arccos(np.cos(p) ** 2 * np.cos(h) + np.sin(p) ** 2))     # the plain chord: 19.92 deg off (20 deg of heading at 5 deg up)
    assert ct.angle_deg([2.6211, 0.9540, 0.2440], ct.chord_of_pitch(5.0)) == pytest.approx(off, abs=0.05)


def test_rest_placed_follows_the_bodys_rotation_and_translation():
    """rest_placed puts the rest mesh where the body's rotation and translation put it (src/geometry/mesh.cpp apply_placement: Euler
    XYZ in degrees about the fixed axes, then the translation): the crossing throws' [0, 0, 20] turns the nose (+x) to (cos 20, sin 20,
    0), the launch scenes' [0, -5, 0] pitches it 5 deg nose up; a body with no rotation is V + translation, bit for bit."""
    V = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.3, -0.2, 0.1]])
    t = [0.860096159672697, 0.5990791664613302, 0.956]
    c, s = np.cos(np.radians(20.0)), np.sin(np.radians(20.0))
    X = ct.rest_placed(V, {"rotation": [0.0, 0.0, 20.0], "translation": t})
    np.testing.assert_allclose(X[0], np.array([c, s, 0.0]) + t, atol=1e-15)
    np.testing.assert_allclose(X[1], np.array([-s, c, 0.0]) + t, atol=1e-15)
    np.testing.assert_allclose(X[2], np.array([0.0, 0.0, 1.0]) + t, atol=1e-15)
    np.testing.assert_allclose(X[3], np.array([0.3 * c + 0.2 * s, 0.3 * s - 0.2 * c, 0.1]) + t, atol=1e-15)
    c5, s5 = np.cos(np.radians(5.0)), np.sin(np.radians(5.0))
    np.testing.assert_allclose(ct.rest_placed(V, {"rotation": [0.0, -5.0, 0.0], "translation": [0, 0, 0]})[0], [c5, 0.0, s5],
                               atol=1e-15)
    assert np.array_equal(ct.rest_placed(V, {"rotation": [0.0, 0.0, 0.0], "translation": t}), V + np.asarray(t))
    assert np.array_equal(ct.rest_placed(V, {"translation": t}), V + np.asarray(t))
