"""Tests of the plane's pre-relaxation (tool/plane/relax_plane.py, Task 4 fix round 4) on the committed plane, with
no GPU: the committed OBJ is the relaxation of the generator's output (which is regenerated here and matched to the
relaxation's recorded input), the relaxed plane has no contact pair inside the offset, and the tool's pieces (the
settled-frame rule, the opening's projection, the refusal of a record already relaxed).

    uv run --project tool/plane python -m pytest tool/plane/test_relax_plane.py
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_creases as cc  # noqa: E402
import gen_paper_plane  # noqa: E402
import gen_teaser_scene as gts  # noqa: E402
import panel_mesh as pm  # noqa: E402
import relax_plane as rp  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
PLANE_JSON = os.path.join(ASSET, "plane_a4.json")
PLANE_OBJ = os.path.join(ASSET, "plane_a4.obj")


@pytest.fixture(scope="module")
def committed():
    with open(PLANE_JSON) as f:
        rec = json.load(f)
    head, V, faces = rp.read_obj_text(PLANE_OBJ)
    return rec, head, V, faces


@pytest.fixture(scope="module")
def generated(tmp_path_factory):
    """The generator's bare output, no configuration flag (only the output paths): its defaults are the committed recipe
    (6 mm layer gap, 10 x D/2; the README's regeneration runs it bare), so this is the relaxation's input, the SHA-256
    chain's first link (final review M12)."""
    d = tmp_path_factory.mktemp("gen")
    obj, js = d / "plane_a4.obj", d / "plane_a4.json"
    assert gen_paper_plane.main(["--out-obj", str(obj), "--out-json", str(js)]) == 0
    return obj, js


def test_committed_obj_is_the_relaxed_generator_output(committed, generated):
    """The generator, rerun, writes the relaxation's input byte for byte (its SHA-256, LF line ends, is the record's
    input_obj_sha256) and the committed JSON less its `relaxation` block; the committed OBJ has the generator's header,
    faces and vertex order, its vertices moved only where the opening moved them (the strip not at all), by the
    recorded amounts, and it is the relaxation's recorded output."""
    rec, head, V, faces = committed
    obj, js = generated
    relax = rec["relaxation"]
    assert rp.sha256_lf(obj) == relax["input_obj_sha256"]
    assert rp.sha256_lf(PLANE_OBJ) == relax["output_obj_sha256"]
    with open(js) as f:
        gen_rec = json.load(f)
    assert {k: v for k, v in rec.items() if k != "relaxation"} == gen_rec
    g_head, V0, g_faces = rp.read_obj_text(obj)
    assert faces == g_faces and head[:len(g_head)] == g_head and len(head) == len(g_head) + 1
    assert "relax_plane.py" in head[-1]
    disp = np.linalg.norm(V - V0, axis=1)
    assert disp.max() == pytest.approx(relax["max_vertex_displacement_m"], abs=1e-15)
    assert int(np.argmax(disp)) == relax["max_displacement_vertex"]
    assert int((disp > 0).sum()) == relax["opening"]["vertices_moved"]
    S = np.asarray(rec["held_strip"]["vertices"])
    assert disp[S].max() == 0.0 == relax["strip_max_displacement_m"]
    assert relax["max_vertex_displacement_m"] < relax["opening"]["target_m"]


def test_relaxed_plane_is_clear_of_the_offset(committed):
    """No non-incident pair of the relaxed plane is inside the scenes' pair offset (xi = 1e-4 m), as recorded; before
    the relaxation 4 vertex-triangle and 14 edge-edge pairs were; every crease within 2 deg of its requested angle."""
    rec, _, V, faces = committed
    F = np.array([[int(x) - 1 for x in line.split()[1:4]] for line in faces], dtype=np.int64)
    relax = rec["relaxation"]
    xi = 2.0 * gts.plane_contact_offset(rec)
    assert xi == relax["rest_pairs_inside_xi"]["xi_m"] == relax["scene"]["pair_offset_xi_m"] == 1e-4
    r = cc.rest_contact(V, F, xi)
    assert r["vertex_triangle_inside"] == r["edge_edge_inside"] == 0
    assert relax["rest_pairs_inside_xi"]["after"]["vertex_triangle_inside"] == 0
    assert relax["rest_pairs_inside_xi"]["after"]["edge_edge_inside"] == 0
    b = relax["rest_pairs_inside_xi"]["before"]
    assert (b["vertex_triangle_inside"], b["edge_edge_inside"]) == (4, 14)
    assert max(c["max_abs_change_deg"] for c in relax["creases"].values()) <= rp.MAX_CREASE_CHANGE_DEG
    tri_panel = cc.triangle_panels(rec, len(F))
    assert pm.rest_clearance(V, F, tri_panel, [p["name"] for p in rec["panels"]]) == relax["rest_clearance_m"]
    assert relax["settled_frame"] >= rp.SETTLE and relax["final_max_vertex_speed_m_s"] < rp.SPEED_TOL
    assert relax["solver_sweep"]["steps_reported"] == 0


def test_settled_frame_rule():
    """The first frame by which SETTLE consecutive frames are slow and clear; the first frame (no frame before it)
    never counts; pairs inside xi or one fast frame restart the count."""
    n = 12
    slow = np.full(n, 1e-6)
    slow[0] = np.inf
    assert rp.settled_frame(slow, np.zeros(n, int), settle=5) == 5
    inside = np.zeros(n, int)
    inside[3] = 2
    assert rp.settled_frame(slow, inside, settle=5) == 8
    fast = slow.copy()
    fast[6] = 1e-3
    assert rp.settled_frame(fast, np.zeros(n, int), settle=5) == 5
    assert rp.settled_frame(fast, inside, settle=5) == 11
    assert rp.settled_frame(slow, np.ones(n, int), settle=5) is None
    calls = []
    assert rp.settled_frame(slow, lambda k: calls.append(k) or 0, settle=3) == 3 and calls == [1, 2, 3]


def test_sweep_frames_reads_both_line_forms(tmp_path):
    """The solver's sweep lines, the old 'frame N: K pairs ...' and S7 Task 13's 'frame N (step N): K pairs ...' (R8):
    {N: K} from both; no log, no entry."""
    log = tmp_path / "run.log"
    log.write_text("[x] [error] frame 3: 2 pairs violate the minimum separation\n[x] [info] frame 4\n"
                   "[x] [error] frame 9 (step 9): 5 pairs violate the minimum separation\n")
    assert rp.sweep_frames(str(log)) == {3: 2, 9: 5}
    assert rp.sweep_frames(str(tmp_path / "none.log")) == {}


def test_opening_pushes_pairs_out_to_the_target():
    """Two parallel unit triangles 0.05 mm apart, offset so that one vertex sits over the other's interior: the
    opening moves their sides apart until no pair is inside xi, the vertex-triangle pair at the target."""
    xi, target = 1e-4, 2e-4
    V = np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0], [0.0, 0.01, 0.0],
                  [0.002, 0.002, 5e-5], [0.012, 0.002, 5e-5], [0.002, 0.012, 5e-5]])
    F = np.array([[0, 1, 2], [3, 4, 5]])
    (v, t, d), (ea, eb, dee) = pm.near_pairs(V, F, xi)
    assert len(v) > 0
    X, sweeps, projected, moved = rp.open_pairs(V, F, xi, target)
    (v2, _, _), (ea2, _, _) = pm.near_pairs(X, F, xi)
    assert len(v2) == 0 and len(ea2) == 0 and 1 <= sweeps <= rp.OPEN_SWEEPS and projected >= 1
    assert pm.point_triangle_distance(X[[3]], X[[0]], X[[1]], X[[2]])[0] >= target * (1.0 - 1e-9)
    assert np.abs(X[:, :2] - V[:, :2]).max() < 0.01 * target            # the push is along the pairs' normals, ~z
    assert X[3, 2] > 5e-5 and X[:3, 2].max() <= 0.0                     # the two sides apart


def test_relax_refuses_a_record_already_relaxed(tmp_path):
    """The committed record is relaxed: the tool refuses to relax it again (before any run), unless forced."""
    with pytest.raises(rp.Refusal, match="already relaxed"):
        rp.relax(PLANE_JSON, cs_run="no-such-runner", work=str(tmp_path), log=lambda *_: None)
    assert rp.main(["--plane", PLANE_JSON, "--cs-run", "no-such-runner", "--work", str(tmp_path), "--dry-run"]) == 2


def _vertex_inside(V, F, rec, panel):
    """A vertex of `panel` that no other panel shares and no boundary edge touches: the one nearest its centroid."""
    tp = cc.triangle_panels(rec, len(F))
    names = [p["name"] for p in rec["panels"]]
    k = names.index(panel)
    own = np.zeros(len(V), bool)
    own[np.unique(F[tp == k])] = True
    other = np.zeros(len(V), bool)
    other[np.unique(F[tp != k])] = True
    edges = {}
    for t in F:
        for m in range(3):
            e = tuple(sorted((int(t[m]), int(t[(m + 1) % 3]))))
            edges[e] = edges.get(e, 0) + 1
    rim = np.zeros(len(V), bool)
    for (a, b), c in edges.items():
        if c == 1:
            rim[[a, b]] = True
    cand = np.flatnonzero(own & ~other & ~rim)
    c = V[cand].mean(0)
    return int(cand[np.argmin(np.linalg.norm(V[cand] - c, axis=1))])


def test_check_relaxed_refuses_a_moved_strip_and_bent_panels(committed, generated):
    """The checks of the relaxed shape (Task 4 review): the committed relaxation passes them and keeps the strip at the
    generator's coordinates exactly; a strip vertex moved beyond STRIP_TOL, a panel bent beyond 2 deg inside, or a
    crease moved beyond 2 deg is refused."""
    rec, _, V, faces = committed
    F = np.array([[int(x) - 1 for x in line.split()[1:4]] for line in faces], dtype=np.int64)
    _, V0, _ = rp.read_obj_text(generated[0])
    W, creases, bend, disp = rp.check_relaxed(V0, V, F, rec)
    S = np.asarray(rec["held_strip"]["vertices"])
    assert np.array_equal(W[S], V0[S]) and disp[S].max() == 0.0
    assert max(bend.values()) <= rp.MAX_PANEL_BEND_DEG and max(c["max_abs_change_deg"] for c in creases.values()) <= 2.0
    moved = V.copy()
    moved[S[5]] += [0.0, 0.0, 1e-6]
    with pytest.raises(rp.Refusal, match="held strip moved"):
        rp.check_relaxed(V0, moved, F, rec)
    v = _vertex_inside(V0, F, rec, "wing_left")
    bent = V.copy()
    bent[v] += [0.0, 0.0, 1e-3]                      # 1 mm out of the wing's plane: its interior hinges bend ~10 deg
    with pytest.raises(rp.Refusal, match="panel wing_left"):
        rp.check_relaxed(V0, bent, F, rec)
    crease = next(f for f in rec["folds"] if f["name"] == "wing_left")["vertices"]
    folded = V.copy()
    folded[crease[len(crease) // 2]] += [0.0, 0.0, 1e-3]
    with pytest.raises(rp.Refusal, match="crease|panel"):
        rp.check_relaxed(V0, folded, F, rec)


def test_write_replaces_the_relaxation_header_and_renames(tmp_path, committed):
    """Rewriting a relaxed plane (--force) keeps one relaxation line in the OBJ's header, not two; the record's output
    hash is the written OBJ's; no temporary is left behind."""
    rec, head, V, faces = committed
    record = {k: v for k, v in rec["relaxation"].items() if k != "output_obj_sha256"}
    res = dict(V=V, faces=faces, head=head, rec={k: v for k, v in rec.items() if k != "relaxation"}, record=record)
    obj, js = tmp_path / "p.obj", tmp_path / "p.json"
    rp.write(res, str(obj), str(js))
    h2, V2, f2 = rp.read_obj_text(str(obj))
    assert sum(line.startswith(rp.RELAXED_HEADER) for line in h2) == 1 and h2 == head
    assert np.array_equal(V2, V) and f2 == faces
    out = json.loads(js.read_text())
    assert out["relaxation"]["output_obj_sha256"] == rp.sha256_lf(str(obj))
    assert sorted(p.name for p in tmp_path.iterdir()) == ["p.json", "p.obj"]
