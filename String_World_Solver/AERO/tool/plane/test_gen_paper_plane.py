"""Tests of the paper plane generator (S4 §1, §4 item 1).

Run: uv run --project tool/plane python -m pytest tool/plane
 or: uv run --project tool/plane python tool/plane/test_gen_paper_plane.py
Every run writes into pytest's tmp_path, never into asset/.
"""
import json
import re
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crease_pattern  # noqa: E402
import gen_paper_plane  # noqa: E402
import panel_mesh  # noqa: E402

SHEET_AREA = 0.210 * 0.297


def read_obj(path):
    verts, faces = [], []
    for line in Path(path).read_text(encoding="ascii").splitlines():
        if line.startswith("v "):
            verts.append([float(s) for s in line.split()[1:4]])
        elif line.startswith("f "):
            faces.append([int(s.split("/")[0]) - 1 for s in line.split()[1:4]])
    return np.array(verts), np.array(faces, dtype=np.int64)


def run_generator(out_dir, *args):
    out_dir = Path(out_dir)
    obj, js = out_dir / "plane.obj", out_dir / "plane.json"
    rc = gen_paper_plane.main([*args, "--out-obj", str(obj), "--out-json", str(js)])
    return rc, obj, js


RUNS = {"default": [], "h4": ["--h-mesh", "4"], "gap4": ["--layer-gap", "4"]}   # the default: 6 mm, 10 x D/2


@pytest.fixture(scope="module", params=list(RUNS))
def run(request, tmp_path_factory):
    rc, obj, js = run_generator(tmp_path_factory.mktemp(request.param), *RUNS[request.param])
    assert rc == 0
    X, F = read_obj(obj)
    return X, F, json.loads(js.read_text(encoding="ascii")), js


def panel_of_triangle(meta, n):
    tp = np.empty(n, dtype=np.int64)
    for k, p in enumerate(meta["panels"]):
        tp[p["first_triangle"]:p["first_triangle"] + p["n_triangles"]] = k
    return tp


def panel_vertices(meta, F, name):
    p = next(q for q in meta["panels"] if q["name"] == name)
    return np.unique(F[p["first_triangle"]:p["first_triangle"] + p["n_triangles"]])


def unit_normals(X, F):
    n = np.cross(X[F[:, 1]] - X[F[:, 0]], X[F[:, 2]] - X[F[:, 0]])
    return n / np.linalg.norm(n, axis=1)[:, None]


def fold_across(X, F, i, j, a, b):
    """Signed fold angle across edge a -> b from triangle i (traversing it) to triangle j, valley positive."""
    f1 = np.cross(X[F[i, 1]] - X[F[i, 0]], X[F[i, 2]] - X[F[i, 0]])
    f2 = np.cross(X[F[j, 1]] - X[F[j, 0]], X[F[j, 2]] - X[F[j, 0]])
    f1, f2 = f1 / np.linalg.norm(f1), f2 / np.linalg.norm(f2)
    e = (X[b] - X[a]) / np.linalg.norm(X[b] - X[a])
    return np.degrees(np.arctan2(np.cross(f2, f1) @ e, f1 @ f2))


def triangle_of_edge(F):
    out = {}
    for i, t in enumerate(F):
        for k in range(3):
            out[(int(t[k]), int(t[(k + 1) % 3]))] = i
    return out


# --- the crease pattern -----------------------------------------------------------------------

def test_panels_tile_the_sheet():
    dart = crease_pattern.build_dart(layer_gap=0.004)
    assert len(dart.panels) == 10  # 8 of the dart and the fallback bend crease of S4 §1 in each flap wing part
    areas = [crease_pattern.polygon_area(p.poly) for p in dart.panels]
    assert min(areas) > 0  # every polygon counter-clockwise
    assert sum(areas) == pytest.approx(SHEET_AREA, rel=1e-12)
    rng = np.random.default_rng(1)
    pts = np.c_[rng.uniform(0, 0.297, 20000), rng.uniform(-0.105, 0.105, 20000)]
    inside = np.array([crease_pattern.points_in_convex_polygon(pts, p.poly) for p in dart.panels])
    assert np.all(inside.sum(axis=0) == 1)  # every sample in exactly one panel: no gap, no overlap


# --- the mesh checks of S4 §1, recomputed from the written OBJ -----------------------------------

def test_mesh_checks(run):
    X, F, meta, path = run
    assert meta["n_vertices"] == len(X) and meta["n_triangles"] == len(F)
    # one connected component (union-find over triangle edges)
    parent = np.arange(len(X))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b, c in F:
        for u, w in ((a, b), (b, c)):
            ru, rw = find(u), find(w)
            if ru != rw:
                parent[ru] = rw
    assert len({find(i) for i in range(len(X))}) == 1
    # no duplicate vertices
    assert not cKDTree(X).query_pairs(1e-7)
    # min angle >= 15 deg
    ang = []
    for k in range(3):
        u, v = X[F[:, (k + 1) % 3]] - X[F[:, k]], X[F[:, (k + 2) % 3]] - X[F[:, k]]
        cs = (u * v).sum(1) / np.linalg.norm(u, axis=1) / np.linalg.norm(v, axis=1)
        ang.append(np.degrees(np.arccos(np.clip(cs, -1, 1))))
    assert np.min(ang) >= 15.0
    assert meta["report"]["min_angle_deg"] == pytest.approx(np.min(ang), abs=1e-9)
    # manifold, consistently oriented, Euler characteristic of a disk
    directed = {}
    for t in F:
        for k in range(3):
            e = (int(t[k]), int(t[(k + 1) % 3]))
            assert e not in directed  # a directed edge twice = inconsistent orientation or non-manifold
            directed[e] = True
    edges = {tuple(sorted(e)) for e in directed}
    assert len(X) - len(edges) + len(F) == 1
    assert meta["report"]["euler_characteristic"] == 1 and meta["report"]["components"] == 1
    # total area = 210 x 297 mm^2 to 0.1 %
    area = 0.5 * np.linalg.norm(np.cross(X[F[:, 1]] - X[F[:, 0]], X[F[:, 2]] - X[F[:, 0]]), axis=1).sum()
    assert area == pytest.approx(SHEET_AREA, rel=1e-3)
    assert meta["area_m2"] == pytest.approx(area, rel=1e-12)


def test_plane_frame(run):
    X, F, meta, path = run
    keel = np.array(meta["keel"]["bottom_edge_vertices"])
    assert np.abs(X[keel][:, 1:]).max() < 1e-12  # the keel's bottom edge lies on the x axis (y = 0, z = 0)
    assert X[keel, 0].min() == pytest.approx(0.0, abs=1e-12)
    assert X[keel, 0].max() == pytest.approx(meta["length_m"], abs=1e-12)
    assert meta["length_m"] == pytest.approx(0.297, abs=1e-9)
    # the keel's layers stand above the bottom edge and show their front faces outward, away from y = 0
    n = unit_normals(X, F)
    tp = panel_of_triangle(meta, len(F))
    for name, side in (("keel_right", -1.0), ("keel_left", 1.0)):
        k = [p["name"] for p in meta["panels"]].index(name)
        v = panel_vertices(meta, F, name)
        assert np.all(X[v, 2] >= -1e-12) and np.sign(X[v, 1].sum()) == side
        assert np.all(n[tp == k, 1] * side > 0.9)


def test_crease_dihedrals_equal_requested_fold_angles(run):
    X, F, meta, path = run
    tp = panel_of_triangle(meta, len(F))
    names = [p["name"] for p in meta["panels"]]
    tri_of_edge = triangle_of_edge(F)
    n_checked = 0
    for fold in meta["folds"]:
        on = set(fold["vertices"])
        parent, child = names.index(fold["panels"][0]), names.index(fold["panels"][1])
        rho = []
        for (a, b), i in tri_of_edge.items():
            if a in on and b in on and tp[i] == parent and (b, a) in tri_of_edge:
                j = tri_of_edge[(b, a)]  # the child-side triangle across the crease edge a -> b
                assert tp[j] == child, fold["name"]
                rho.append(fold_across(X, F, i, j, a, b))
        assert len(rho) == len(fold["vertices"]) - 1, fold["name"]  # the crease is one chain of mesh edges
        tol = 1e-6 if fold["rigid"] else 2.0  # S4 §1: rigid creases exact; a warped panel's creases within 2 deg
        assert np.abs(np.array(rho) - fold["signed_angle_deg"]).max() < tol, fold["name"]
        n_checked += len(rho)
    assert n_checked > 0
    assert meta["report"]["dihedral_max_error_deg"] < 1e-6


def test_panels_flat(run):
    X, F, meta, path = run
    tp = panel_of_triangle(meta, len(F))
    tri_of_edge = triangle_of_edge(F)
    worst = np.zeros(len(meta["panels"]))
    for (a, b), i in tri_of_edge.items():
        j = tri_of_edge.get((b, a))
        if a < b and j is not None and tp[i] == tp[j]:
            worst[tp[i]] = max(worst[tp[i]], abs(fold_across(X, F, i, j, a, b)))
    assert worst.max() <= 2.0  # S4 §1's bound on a warped panel
    assert worst.max() < 1e-6  # the fallback pattern: every panel rigid and flat


def test_no_self_intersection(run):
    X, F, meta, path = run
    assert panel_mesh.self_intersections(X, F, panel_of_triangle(meta, len(F))) == []


def test_flap_bend_and_flap_wing_parts_under_the_wing(run):
    X, F, meta, path = run
    for side in ("right", "left"):
        bend = next(f for f in meta["folds"] if f["name"] == f"flap_bend_{side}")
        assert bend["signed_angle_deg"] > 0  # the branch that keeps the flap under the wing
        w = next(p for p in meta["panels"] if p["name"] == f"wing_{side}")
        t = F[w["first_triangle"]]
        n = np.cross(X[t[1]] - X[t[0]], X[t[2]] - X[t[0]])
        n /= np.linalg.norm(n)  # the wing's front normal: down, toward the flaps
        for part in ("a", "b"):
            v = panel_vertices(meta, F, f"flap_wing_{part}_{side}")
            assert ((X[v] - X[t[0]]) @ n).min() >= -1e-12


def test_wing_dihedral_is_165_and_up(run):
    X, F, meta, path = run
    n = unit_normals(X, F)
    normals = {p["name"]: n[p["first_triangle"]] for p in meta["panels"] if p["name"].startswith("wing_")}
    # both wings show their front face downward, so the angle between the upward normals is 180 - 165
    between = np.degrees(np.arccos(np.clip(normals["wing_left"] @ normals["wing_right"], -1, 1)))
    assert 180.0 - between == pytest.approx(165.0, abs=1e-9)
    assert normals["wing_left"][2] < 0 and normals["wing_right"][2] < 0
    # a dihedral, not an anhedral: each wing's tip above its root (the wing crease along the keel's top edge)
    for side in ("right", "left"):
        root = next(f["vertices"] for f in meta["folds"] if f["name"] == f"wing_{side}")
        v = panel_vertices(meta, F, f"wing_{side}")
        tip = v[np.abs(X[v, 1]) > np.abs(X[v, 1]).max() - 1e-9]
        assert X[tip, 2].min() > X[root, 2].max() + 0.005


def test_layer_gaps_from_the_obj(run):
    X, F, meta, path = run
    g = meta["layer_gap_m"]
    L, b = meta["sheet_mm"][0] * 1e-3, meta["sheet_mm"][1] * 0.5e-3
    # (1) the keel: its two layers' top edges a chord layer_gap apart, all along the keel
    right = np.array(next(f["vertices"] for f in meta["folds"] if f["name"] == "wing_right"))
    left = np.array(next(f["vertices"] for f in meta["folds"] if f["name"] == "wing_left"))
    d, k = cKDTree(X[left][:, :1]).query(X[right][:, :1])
    assert d.max() < 1e-12  # the same stations along x
    assert np.linalg.norm(X[right] - X[left[k]], axis=1) == pytest.approx(np.full(len(right), g), abs=1e-12)
    # (2) the corner fold: the sheet's corner (L, +-b), each side's lowest point, a chord layer_gap off its
    # folded-flat image (L - b, 0) on the keel's bottom edge
    for side, sign in (("right", -1.0), ("left", 1.0)):
        v = panel_vertices(meta, F, f"flap_keel_{side}")
        corner = v[np.argmin(X[v, 2])]
        assert np.sign(X[corner, 1]) == sign and X[corner, 2] == pytest.approx(X[:, 2].min(), abs=1e-12)
        assert np.linalg.norm(X[corner] - np.array([L - b, 0.0, 0.0])) == pytest.approx(g, abs=1e-12)
    # (3) S4 §1's gap: panels sharing no vertex at least max(layer_gap - 0.5 mm, 0.2 mm) apart, exactly
    tp = panel_of_triangle(meta, len(F))
    n_p = len(meta["panels"])
    member = np.zeros((len(X), n_p), dtype=bool)
    for i, t in enumerate(F):
        member[t, tp[i]] = True
    adjacent = (member.T.astype(int) @ member.astype(int)) > 0
    threshold = max(g - 0.5e-3, 0.2e-3)
    (vv, tt, dvt), (ea, eb, dee) = panel_mesh.near_pairs(X, F, threshold)
    for vertex, tri in zip(vv, tt):
        assert adjacent[member[vertex], tp[tri]].any()  # anything this close shares a vertex with it
    edge_panels = {}
    for i, t in enumerate(F):
        for m in range(3):
            edge_panels.setdefault(tuple(sorted((int(t[m]), int(t[(m + 1) % 3])))), set()).add(tp[i])
    for e1, e2 in zip(ea, eb):
        p1, p2 = edge_panels[tuple(int(x) for x in e1)], edge_panels[tuple(int(x) for x in e2)]
        assert any(adjacent[a, c] for a in p1 for c in p2)


def test_rest_clearance(run):
    X, F, meta, path = run
    rc = meta["report"]["rest_clearance_m"]
    assert set(rc) >= {"min_vertex_triangle", "min_edge_edge", "below_0p25mm", "below_0p5mm", "below_1mm", "min_location"}
    assert rc["min_vertex_triangle"] > 0 and rc["min_edge_edge"] > 0  # no non-incident primitives touch
    for kind in ("vertex_triangle", "edge_edge"):
        assert rc["below_0p25mm"][kind] <= rc["below_0p5mm"][kind] <= rc["below_1mm"][kind]
    names = [p["name"] for p in meta["panels"]]
    again = panel_mesh.rest_clearance(X, F, panel_of_triangle(meta, len(F)), names)
    assert again["min_vertex_triangle"] == pytest.approx(rc["min_vertex_triangle"], abs=1e-15)
    assert again["min_edge_edge"] == pytest.approx(rc["min_edge_edge"], abs=1e-15)
    assert again["below_0p25mm"] == rc["below_0p25mm"]


def test_held_strip_nonempty_and_symmetric(run):
    X, F, meta, path = run
    strip = np.array(meta["held_strip"]["vertices"])
    keel = set(meta["keel"]["bottom_edge_vertices"])
    assert len(strip) > 0 and list(strip) == sorted(strip)
    P = X[strip]
    L, x0 = meta["length_m"], X[:, 0].min()
    lo, hi = meta["held_strip"]["x_range_frac"]
    assert np.all(P[:, 0] >= x0 + lo * L - 1e-9) and np.all(P[:, 0] <= x0 + hi * L + 1e-9)
    assert np.all(np.hypot(P[:, 1], P[:, 2]) <= meta["strip_height_m"] + 1e-9)  # within the band of the bottom edge
    on_crease = np.array([i in keel for i in strip])
    assert on_crease.sum() >= 2
    assert (P[~on_crease, 1] > 0).sum() >= 3 and (P[~on_crease, 1] < 0).sum() >= 3  # both keel layers
    mirror = P * np.array([1.0, -1.0, 1.0])
    d, _ = cKDTree(P).query(mirror)
    assert d.max() < 1e-9  # mirror pairs across y = 0 (the crease vertices are their own mirrors)


def test_material_block(run):
    X, F, meta, path = run
    m = meta["material"]
    E, t, nu = m["E_Pa"], m["thickness"], m["nu"]
    assert (E, t, nu, m["density"], m["model"]) == (2e9, 1e-4, 0.3, 800.0, "cloth_stvk")
    assert m["mu_mem"] == pytest.approx(E / (2 * (1 + nu)) * t, rel=1e-12)
    assert m["mu_mem"] == pytest.approx(76923.0769, rel=1e-8)
    D = E * t ** 3 / (12 * (1 - nu ** 2))
    assert m["D_Nm"] == pytest.approx(D, rel=1e-12)
    assert m["k_bend"] == pytest.approx(10 * D / 2, rel=1e-12)  # the committed default, --k-bend-factor 10
    assert m["k_bend_over_card_convention"] == pytest.approx(10.0, rel=1e-12)
    assert m["k_bend_card_convention"] == pytest.approx(D / 2, rel=1e-12)
    assert D / 8 < m["k_bend_cylindrical_match"] < D / 4  # about D/6 on a lattice mesh
    for key in ("k_bend_card_convention", "k_bend_cylindrical_match", "mu_mem", "D"):
        assert isinstance(m["formulas"][key], str)
    card = m["card_reference"]
    # the same membrane formula reproduces the card's mu_mem from its own thickness, up to its E (3 GPa)
    assert card["E_Pa"] / (2 * (1 + card["nu"])) * card["thickness"] == pytest.approx(card["mu_mem"], rel=1e-12)
    D_card = card["E_Pa"] * card["thickness"] ** 3 / (12 * (1 - card["nu"] ** 2))
    assert card["k_bend"] == pytest.approx(D_card / 2, rel=1e-12)
    assert meta["contact"] == {"thickness": 1e-4, "friction": 0.3, "self_collision": True}


def test_json_keys(run):
    X, F, meta, path = run
    for key in ("obj", "units", "sheet_mm", "h_mesh_m", "layer_gap_m", "strip_height_m", "n_vertices",
                "n_triangles", "area_m2", "length_m", "bbox_m", "center_of_mass_m", "keel", "held_strip",
                "material", "contact", "folds", "panels", "report"):
        assert key in meta, key
    # the OBJ's path is relative to the JSON's own directory
    assert meta["obj"] == "plane.obj" and "JSON" in meta["paths_relative_to"]
    assert (path.parent / meta["obj"]).is_file()
    assert set(meta["keel"]) >= {"bottom_edge_vertices", "symmetry_plane_normal"}
    assert set(meta["held_strip"]) >= {"vertices", "x_range_frac", "centre_m"}
    for key in ("model", "density", "thickness", "nu", "mu_mem", "k_bend", "E_Pa", "D_Nm", "mean_hinge_length_m",
                "formulas", "card_reference"):
        assert key in meta["material"], key
    assert all({"name", "panels", "angle_deg"} <= set(f) for f in meta["folds"])
    assert all({"name", "n_triangles"} <= set(p) for p in meta["panels"])
    assert sum(p["n_triangles"] for p in meta["panels"]) == meta["n_triangles"]
    for key in ("min_angle_deg", "min_nonadjacent_gap_m", "dihedral_max_error_deg", "euler_characteristic",
                "components", "rest_clearance_m"):
        assert key in meta["report"], key
    com = np.array(meta["center_of_mass_m"])
    assert abs(com[1]) < 1e-12  # symmetric about the keel plane
    w = 0.5 * np.linalg.norm(np.cross(X[F[:, 1]] - X[F[:, 0]], X[F[:, 2]] - X[F[:, 0]]), axis=1)
    assert np.allclose(com, (w[:, None] * X[F].mean(axis=1)).sum(0) / w.sum(), atol=1e-12)


# --- refusals and the command line ------------------------------------------------------------------

PANEL = r"(keel|wing|flap_keel|flap_wing_[ab])_(left|right)"


def test_zero_gap_refused_naming_a_panel_pair(tmp_path, capsys):
    rc, obj, js = run_generator(tmp_path, "--layer-gap", "0")
    err = capsys.readouterr().err
    assert rc == 2
    assert re.search(PANEL + r".*" + PANEL, err), err
    assert "gap" in err
    assert not obj.exists() and not js.exists()


def test_coarse_mesh_refused_for_the_strip(tmp_path, capsys):
    rc, obj, js = run_generator(tmp_path, "--h-mesh", "60")
    err = capsys.readouterr().err
    assert rc == 2
    assert "strip" in err and re.search(r"\d+ crease", err), err
    assert not obj.exists() and not js.exists()


def test_help_is_ascii(capsys):
    with pytest.raises(SystemExit) as ex:
        gen_paper_plane.main(["--help"])
    assert ex.value.code == 0
    out = capsys.readouterr().out
    assert "--layer-gap" in out and out.isascii()


def test_k_bend_factor_is_the_effective_stiffness(tmp_path, capsys):
    """--k-bend-factor 10 (the teaser's plane, S4 as amended 2026-10-06, ruling R13): k_bend = 10 x D/2 exactly,
    recorded as the folded structure's effective bending stiffness; --k-bend and --k-bend-factor exclude each other."""
    rc, obj, js = run_generator(tmp_path, "--k-bend-factor", "10")
    assert rc == 0
    m = json.loads(js.read_text(encoding="ascii"))["material"]
    assert m["k_bend"] == pytest.approx(10 * m["D_Nm"] / 2, rel=1e-12)
    rc1, _, js1 = run_generator(tmp_path / "card", "--k-bend-factor", "1")      # the card's convention, S4 sec. 1's start
    assert rc1 == 0
    m1 = json.loads(js1.read_text(encoding="ascii"))["material"]
    assert m1["k_bend"] == pytest.approx(m1["D_Nm"] / 2, rel=1e-12)
    rc2, _, js2 = run_generator(tmp_path / "abs", "--k-bend", "1e-3")            # --k-bend alone: no default factor
    assert rc2 == 0 and json.loads(js2.read_text(encoding="ascii"))["material"]["k_bend"] == pytest.approx(1e-3)
    assert m["k_bend_over_card_convention"] == pytest.approx(10.0, rel=1e-12)
    assert m["formulas"]["k_bend"].startswith("10 x D/2") and "EFFECTIVE bending stiffness" in m["formulas"]["k_bend"]
    with pytest.raises(SystemExit) as ex:
        gen_paper_plane.main(["--k-bend", "1e-3", "--k-bend-factor", "10", "--out-obj", str(tmp_path / "x.obj"),
                              "--out-json", str(tmp_path / "x.json")])
    assert ex.value.code == 2
    capsys.readouterr()


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, *sys.argv[1:]]))
