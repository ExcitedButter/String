"""Tests of the glide scene's dryer (S5 Task 1): the downloaded model, its scale and placement on the air's dryer
cylinder, its sidecar record (source, author, licence) and the files the scene and the viewer read.

The checks are made on the committed files (asset/aero/dryer.obj, dryer_kf.npy, dryer.json, dryer_polypizza.glb), the
barrel's box and the handle recomputed here from the OBJ and the sidecar's rules, independently of
tool/plane/gen_dryer.py; the generator's own rerun is compared with them. No GPU, no network.

    uv run --project tool/plane python -m pytest tool/plane/test_dryer.py
"""
from __future__ import annotations

import hashlib
import json
import os
import sys

import numpy as np
import pytest
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import gen_dryer  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
# the air's dryer (S4 spec section 3; the plan's Global Constraints): the cylinder the mesh must sit on
CENTRE, RADIUS, LENGTH = np.array([0.6, 1.0, 1.0]), 0.02, 0.15
OUTLET_X, INTAKE_X = 0.675, 0.525
TOL = 5e-3                                           # the plan's: the barrel's box against the cylinder's, per face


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
def rec():
    with open(os.path.join(ASSET, "dryer.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def mesh():
    return read_obj(os.path.join(ASSET, "dryer.obj"))


def barrel_box(V, rec):
    """The barrel's box by the sidecar's rule: the vertices within radial_limit_m of the cylinder's axis."""
    r = np.hypot(V[:, 1] - CENTRE[1], V[:, 2] - CENTRE[2])
    B = V[r <= rec["barrel"]["radial_limit_m"]]
    return B.min(0), B.max(0)


# -------------------------------------------------------------------------------------------- the source
def test_source_is_recorded_and_licence_clear(rec):
    """CC0 (or CC-BY): the source URL, the author and the licence are in the sidecar, and the downloaded file is the
    one the sidecar describes."""
    s = rec["source"]
    assert s["licence"].startswith("CC0 1.0") and s["licence_url"].startswith("https://creativecommons.org/publicdomain/zero/")
    assert s["author"] == "CreativeTrio" and s["page_url"] == "https://poly.pizza/m/B5nWfdzHzO"
    assert s["download_url"].startswith("https://static.poly.pizza/") and s["download_url"].endswith(".glb")
    assert s["retrieved"] == "2026-10-08"
    with open(os.path.join(ASSET, s["file"]), "rb") as f:
        assert hashlib.sha256(f.read()).hexdigest() == s["sha256"]
    # the attribution is also where a reader of the assets looks
    with open(os.path.join(ASSET, "README.md"), encoding="utf-8") as f:
        text = f.read()
    for needle in (s["page_url"], s["author"], "CC0", s["sha256"][:16]):
        assert needle in text, needle
    with open(os.path.join(ASSET, "dryer.obj")) as f:
        head = "".join(line for line in f if line.startswith("#"))
    assert "CreativeTrio" in head and "CC0" in head


def test_glb_is_a_hair_dryer_of_real_size():
    """The glTF, with its scene graph applied, is metres: a dryer 0.167 x 0.058 x 0.177 m of 480 triangles."""
    V, F, raw = gen_dryer.load_model()
    assert raw == dict(vertices=980, faces=480) and len(F) == 480 and len(V) == 264
    assert np.ptp(V, axis=0) == pytest.approx([0.1669, 0.0579, 0.1769], abs=2e-4)


# ----------------------------------------------------------------------------------------- the placement
def test_barrel_box_matches_the_air_cylinder_within_5_mm(rec, mesh):
    """THE placement test: the barrel's axis-aligned box against the cylinder's (centre (0.6, 1, 1), radius 0.02 m, x from
    0.525 to 0.675 m) within 5 mm on each of its six faces, recomputed from the OBJ."""
    V, _ = mesh
    lo, hi = barrel_box(V, rec)
    want_lo, want_hi = CENTRE - [LENGTH / 2, RADIUS, RADIUS], CENTRE + [LENGTH / 2, RADIUS, RADIUS]
    assert np.abs(lo - want_lo).max() <= TOL and np.abs(hi - want_hi).max() <= TOL
    # and they are what the sidecar says (float32 coordinates)
    np.testing.assert_allclose(lo, rec["barrel"]["bbox_min_m"], atol=1e-6)
    np.testing.assert_allclose(hi, rec["barrel"]["bbox_max_m"], atol=1e-6)
    assert max(abs(v) for v in rec["barrel"]["face_error_m"].values()) <= TOL
    # the outlet and the intake: the nozzle's tip and the rear end are within 5 mm of the cylinder's discs
    assert abs(hi[0] - OUTLET_X) <= TOL and abs(lo[0] - INTAKE_X) <= TOL
    assert V[:, 0].max() == pytest.approx(hi[0], abs=1e-6)             # nothing of the dryer is beyond the nozzle
    # the barrel is centred on the axis
    assert (lo[1] + hi[1]) / 2 == pytest.approx(CENTRE[1], abs=2e-4) and (lo[2] + hi[2]) / 2 == pytest.approx(CENTRE[2], abs=2e-4)


def test_scale_is_uniform_and_the_placement_is_the_recorded_one(rec, mesh):
    """The OBJ is the model scaled by the recorded uniform factor, rotated 90 degrees about y (the nozzle toward +x, the
    handle below) and placed by the recorded rule: rerunning the generator's conversion reproduces its vertices."""
    V, F = mesh
    Vm, Fm, _ = gen_dryer.load_model()
    assert len(Vm) == len(V) and np.array_equal(Fm, F)
    s = rec["placement"]["scale"]
    R = np.array(rec["placement"]["rotation"])
    np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-15)
    assert np.linalg.det(R) == pytest.approx(1.0)
    c = np.array([0.0, 0.029, rec["placement"]["z_mid_model_m"]])
    np.testing.assert_allclose(V, s * (Vm - c) @ R.T + CENTRE, atol=2e-7)                      # float32 vertices
    # the scale equalizes the barrel's error on its faces: the plan's rule (L/2 + R) / (l/2 + r)
    l, r = rec["placement"]["barrel_axial_length_model_m"], rec["placement"]["barrel_radius_model_m"]
    assert s == pytest.approx((LENGTH / 2 + RADIUS) / (l / 2 + r), rel=1e-12)
    # the nozzle points along +x: the model's +z is the rig's +x
    np.testing.assert_allclose(R @ [0, 0, 1.0], [1.0, 0, 0], atol=1e-15)
    np.testing.assert_allclose(R @ [1.0, 0, 0], [0, 0, -1.0], atol=1e-15)


def test_generator_rerun_reproduces_the_committed_files(tmp_path, rec, mesh):
    """The committed OBJ, key and record are the converter's output (the floats to float32 precision)."""
    assert gen_dryer.main(["--out", str(tmp_path)]) == 0
    V, F = read_obj(str(tmp_path / "dryer.obj"))
    V0, F0 = mesh
    assert np.array_equal(F, F0) and np.array_equal(V, V0)
    assert np.array_equal(np.load(tmp_path / "dryer_kf.npy"), np.load(os.path.join(ASSET, "dryer_kf.npy")))
    with open(tmp_path / "dryer.json") as f:
        new = json.load(f)
    # trimesh's version is recorded in the conversion line; everything else is the same
    for d in (new, rec):
        d["conversion"].pop("tool")
    assert new == rec


# ----------------------------------------------------------------------------------------- the handle
def test_handle_hangs_below_the_barrel_rear_at_about_100_degrees(rec, mesh):
    """The handle: below the barrel, toward its rear half (the intake side), its axis 95-110 degrees from the nozzle
    direction (+x), its radius profile slim in the middle (the grip) and every vertex of it under the barrel."""
    V, _ = mesh
    h = rec["handle"]
    d = np.array(h["axis_dir"])
    assert np.linalg.norm(d) == pytest.approx(1.0) and d[2] < -0.9 and abs(d[1]) < 1e-3
    ang = np.degrees(np.arccos(d @ [1.0, 0, 0]))
    assert 95.0 <= ang <= 110.0 and ang == pytest.approx(h["angle_from_nozzle_deg"])
    # the handle's vertices (the rule: more than 0.035 m x scale under the axis) are below the barrel and behind its middle
    below = CENTRE[2] - V[:, 2]
    H = V[below > 0.035 * rec["placement"]["scale"]]
    assert len(H) > 30 and H[:, 0].max() < CENTRE[0] and H[:, 2].max() < CENTRE[2] - RADIUS + 1e-3
    mu = np.array(h["axis_point_m"])
    np.testing.assert_allclose(mu, H.mean(0), atol=1e-6)
    prof = h["radius_profile"]
    assert min(p["radius_m"] for p in prof) < 0.006 and max(p["radius_m"] for p in prof) < 0.02
    assert h["t_max_m"] - h["t_min_m"] > 0.07                              # a handle of a hand's width, 9 cm


def test_obj_is_one_consistent_mesh(rec, mesh):
    """One triangle mesh: every vertex used, no degenerate face, the winding consistent, no non-manifold edge; the
    open edges are the nozzle's opening and the model's seams (38 of 739)."""
    m = trimesh.load(os.path.join(ASSET, "dryer.obj"), process=False)
    assert len(m.vertices) == rec["mesh"]["n_vertices"] == 264 and len(m.faces) == rec["mesh"]["n_triangles"] == 480
    assert len(np.unique(m.faces)) == len(m.vertices) and (m.area_faces > 0).all() and m.is_winding_consistent
    _, cnt = np.unique(np.sort(m.edges, axis=1), axis=0, return_counts=True)
    assert (cnt > 2).sum() == 0 and (cnt == 1).sum() == rec["conversion"]["open_edges"] == 38
    assert m.volume > 0                                                     # the winding is outward


def test_viewer_key_is_the_obj(mesh):
    """dryer_kf.npy (the viewer's --extra-mesh) is one float32 key: the OBJ's vertices."""
    V, _ = mesh
    K = np.load(os.path.join(ASSET, "dryer_kf.npy"))
    assert K.dtype == np.float32 and K.shape == (1, len(V), 3)
    assert np.array_equal(K[0].astype(np.float64), V)


def test_generator_refuses_a_wrong_download(tmp_path):
    """A file that is not the recorded download (a different SHA-256) is refused before anything is written."""
    bad = tmp_path / "x.glb"
    with open(os.path.join(ASSET, "dryer_polypizza.glb"), "rb") as f:
        bad.write_bytes(f.read() + b"\0\0\0\0")
    with pytest.raises(SystemExit, match="SHA-256"):
        gen_dryer.build(str(bad))
