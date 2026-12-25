"""Tests of S8 phase 0's jet-launch scenes (tool/plane/gen_teaser_scene.py --jet-launch, --jet-set; doc/aero-s8-jet-launch.md sec. 1):
the four scenes written to a temporary directory have the plan's poses (launch_pose with speed 0: the rotation [0, -pitch, 0], the
translation that puts the sheet's centre at the table's point, zero initial velocity), the keel strip of teaser_glide3.json held by a
dirichlet entry with release_time 0.5 s and no motion, the dryer on, the 7 x 2 x 2 m box, the clip's mass_scale, the skin mask, the
output directories; a second write is byte-identical; --check passes on them; the committed scenes of S4-S5 are still reproduced
(test_gen_teaser_scene.py, test_launch.py guard that, and one test here re-runs their comparison). No GPU. S8's cleanup (Task 9, the
owner's choice of the demo rig_h100, 2026-11-04) removed the committed jet-launch scenes and their comparison; the mode stays as code.

    uv run --project tool/plane python -m pytest tool/plane/test_jet_launch.py
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import gen_teaser_scene as gts  # noqa: E402

TABLE = {"p0": ((0.95, 1.0, 1.0), 0.0), "p10": ((0.95, 1.0, 1.0), 10.0), "p20": ((0.95, 1.0, 1.0), 20.0),
         "p10z": ((0.95, 1.0, 1.05), 10.0)}


@pytest.fixture(scope="module")
def records():
    return gts.load_records()


@pytest.fixture(scope="module")
def written(tmp_path_factory):
    d = tmp_path_factory.mktemp("jet")
    assert gts.main(["--jet-set", "--out-dir", str(d)]) == 0
    return d


def load(d, tag):
    with open(os.path.join(str(d), f"jet_launch_{tag}.json"), encoding="ascii", newline="") as f:
        return json.loads(f.read())


def test_the_set_is_the_plans_table():
    assert {t: (p, pitch) for t, p, pitch in gts.JET_SET} == TABLE and [t for t, _, _ in gts.JET_SET] == list(TABLE)


@pytest.mark.parametrize("tag", list(TABLE))
def test_the_pose(written, records, tag):
    plane, _ = records
    point, pitch = TABLE[tag]
    b = load(written, tag)["bodies"][0]
    want = gts.launch_pose(plane, position=point, speed=0.0, pitch_deg=pitch)
    assert b["rotation"] == [0.0, -pitch, 0.0] and b["initial_velocity"] == [0.0, 0.0, 0.0]
    assert np.abs(np.asarray(b["translation"]) - np.asarray(want["translation"])).max() < 1e-12
    V0, F = gts.plane_mesh(plane)
    V = gts.placed_vertices(V0, b)
    A, C = gts.triangle_areas_centroids(V, F)
    assert np.abs((A[:, None] * C).sum(0) / A.sum() - np.asarray(point)).max() < 1e-9           # the sheet's centroid at the point
    nose = gts.euler_xyz_matrix(b["rotation"])[:, 0]
    assert math.degrees(math.asin(nose[2])) == pytest.approx(pitch, abs=1e-9)                    # the nose `pitch` deg up


@pytest.mark.parametrize("tag", list(TABLE))
def test_the_hold(written, tag):
    """The strip's 37 indices are teaser_glide3.json's (and plane_a4.json's held strip), released at 0.5 s, with no motion (Form A)."""
    with open(os.path.join(gts.CONFIG, "teaser_glide3.json"), encoding="ascii") as f:
        glide3 = json.load(f)
    want = glide3["bodies"][0]["dirichlet"][0]["select"]
    d = load(written, tag)["bodies"][0]["dirichlet"]
    assert len(want) == 37 and len(d) == 1
    assert d[0] == {"select": want, "release_time": 0.5}


@pytest.mark.parametrize("tag", list(TABLE))
def test_the_rest_of_the_scene(written, records, tag):
    plane, _ = records
    sc = load(written, tag)
    box = sc["air"]["scene"]["box"]
    assert box["domain_tiles"] == [7, 2, 2]
    outlets = [s for s in box["solids"] if "outlet" in s]
    assert len(outlets) == 1 and outlets[0]["outlet"]["speed"] == 12.0 and outlets[0]["outlet"]["ramp"] == 0.1
    assert "nozzle" in box["seed"] and "colliders" not in sc and len(sc["bodies"]) == 1
    assert sc["bodies"][0]["mass_scale"] == gts.nose_clip(plane, gts.CLIP_GRAMS)["ranges"]
    assert sc["bodies"][0]["air_triangles"] == gts.air_triangle_ranges(plane, ",".join(gts.AIR_PANELS))
    assert sc["simulation"]["frames"] == 300 and sc["simulation"]["dt"] == 0.005
    assert sc["air"]["scene"]["fine_level"] == 5 and sc["air"]["scene"]["dump_stride"] == gts.DUMP_STRIDE
    assert sc["air"]["driver"]["last_frame"] == 300
    assert sc["simulation"]["output_dir"] == f"s8/jet/{tag}" and sc["air"]["driver"]["output_base_dir"] == f"output/s8/jet/{tag}"
    assert sc["planes"][0]["point"] == [0.0, 0.0, gts.FLOOR_Z] and "coupling" in sc
    assert sc["coupling"]["h0"] == gts.LAUNCH_H0 and sc["coupling"]["ledger_csv"] == "ledger.csv"
    assert "regenerate rather than edit" in sc["_comment"] and f"scene {tag}" in sc["_comment"]
    assert "R3" in sc["_comment"] and "no motion key" in sc["_comment"]


def test_a_launch_scene_differs_only_in_the_jet_parts(written, records):
    """Against the same launch built without `jet`, the jet scene differs in: the pose, the dirichlet entry, the output directories and
    the comment; nothing else."""
    plane, meta = records
    jet = load(written, "p10z")
    plain = gts.build_launch_scene(plane, meta, clip_grams=gts.CLIP_GRAMS, dryer=True, tag="p10z", position=(0.95, 1.0, 1.05),
                                   domain_tiles=gts.JET_DOMAIN_TILES)
    for k in ("_comment",):
        jet.pop(k), plain.pop(k)
    jb, pb = jet["bodies"][0], plain["bodies"][0]
    for k in ("rotation", "translation", "initial_velocity", "dirichlet"):
        jb.pop(k, None), pb.pop(k, None)
    jet["simulation"].pop("output_dir"), plain["simulation"].pop("output_dir")
    jet["air"]["driver"].pop("output_base_dir"), plain["air"]["driver"].pop("output_base_dir")
    assert jet == json.loads(json.dumps(plain))


def test_a_second_write_is_byte_identical(written, tmp_path):
    assert gts.main(["--jet-set", "--out-dir", str(tmp_path)]) == 0
    for tag in TABLE:
        name = f"jet_launch_{tag}.json"
        assert open(tmp_path / name, "rb").read() == open(os.path.join(str(written), name), "rb").read()


def test_one_scene_by_the_single_mode(written, tmp_path):
    assert gts.main(["--jet-launch", "10", "--jet-tag", "p10", "--out-dir", str(tmp_path)]) == 0
    assert open(tmp_path / "jet_launch_p10.json", "rb").read() == open(os.path.join(str(written), "jet_launch_p10.json"), "rb").read()
    assert gts.main(["--jet-launch", "10", "--jet-tag", "x", "--launch-point=0.95,1,1.05", "--hold-until", "0.4",
                     "--out-dir", str(tmp_path)]) == 0
    sc = json.load(open(tmp_path / "jet_launch_x.json"))
    assert sc["bodies"][0]["dirichlet"][0]["release_time"] == 0.4 and sc["simulation"]["output_dir"] == "s8/jet/x"


def test_check_passes_on_the_written_scenes(written, capsys):
    plane, meta = gts.load_records()
    lines = gts.check_jet_files(str(written), plane, meta)
    assert len(lines) == 4 and all(l.startswith("jet scene jet_launch_") for l in lines)
    assert "pitch 10 deg" in lines[1] and "37-vertex strip held until 0.5 s" in lines[1] and "dryer on" in lines[1]
    assert gts.main(["--check", "--out-dir", str(written)]) == 0
    out = capsys.readouterr().out
    assert out.count("jet scene jet_launch_") == 4 and "checked teaser.json" in out


def test_check_finds_a_hand_edit(written, tmp_path):
    plane, meta = gts.load_records()
    text = open(os.path.join(str(written), "jet_launch_p20.json"), encoding="ascii", newline="").read()
    bad = {"initial velocity": text.replace('"initial_velocity": [0.0, 0.0, 0.0]', '"initial_velocity": [1.0, 0.0, 0.0]'),
           "release": text.replace('"release_time": 0.5', '"release_time": 0.6'),
           "dryer off": text.replace('"speed": 12.0', '"speed": 0.0'),
           "box": text.replace('"domain_tiles": [7, 2, 2]', '"domain_tiles": [4, 2, 2]'),
           "output": text.replace('"s8/jet/p20"', '"s8/jet/p21"')}
    for what, t in bad.items():
        assert t != text, what
        (tmp_path / "jet_launch_p20.json").write_text(t, encoding="ascii", newline="")
        with pytest.raises(gts.SceneError):
            gts.check_jet_files(str(tmp_path), plane, meta, tags=["p20"])
    (tmp_path / "jet_launch_p20.json").write_text(text, encoding="ascii", newline="")
    assert len(gts.check_jet_files(str(tmp_path), plane, meta, tags=["p20"])) == 1


def test_the_argument_rules():
    for argv in (["--jet-launch", "10"], ["--jet-launch", "95", "--jet-tag", "a"], ["--jet-launch=-5", "--jet-tag", "a"],
                 ["--jet-launch", "10", "--jet-tag", "a b"], ["--jet-tag", "a"], ["--hold-until", "0.5"],
                 ["--jet-set", "--hold-until", "2.0"], ["--jet-set", "--launch"], ["--jet-set", "--check"],
                 ["--jet-set", "--launch-point", "1,1,1"], ["--jet-set", "--domain-tiles", "4,2,2"]):
        with pytest.raises(SystemExit):
            gts.main(argv + ["--out-dir", os.devnull])


def test_the_committed_scenes_still_reproduce():
    """R5: the mode adds scenes and changes none: --check regenerates the three S4 scenes in memory (it raises on a mismatch of the
    parsers' numbers), and the launch set and E4 are rebuilt byte for byte in a temporary directory."""
    assert gts.main(["--check"]) == 0


def test_the_launch_set_and_e4_are_unchanged(tmp_path):
    assert gts.main(["--launch-set", "--out-dir", str(tmp_path)]) == 0
    assert gts.main(["--launch", "--launch-tag", "e4", "--launch-point", "1,1,1.25", "--domain-tiles", "7,2,2", "--clip-mass", "1.94",
                     "--out-dir", str(tmp_path)]) == 0
    for name in ("launch_e1.json", "launch_e2.json", "launch_e3.json", "launch_e4.json"):
        with open(os.path.join(gts.CONFIG, name), "rb") as f1, open(tmp_path / name, "rb") as f2:
            assert f1.read().replace(b"\r\n", b"\n") == f2.read().replace(b"\r\n", b"\n"), name
