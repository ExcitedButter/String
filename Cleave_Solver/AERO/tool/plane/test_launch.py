"""Tests of S5 Task 2's additions to the teaser's scene generator (tool/plane/gen_teaser_scene.py): the nose clip (`--clip-mass`: the
centre of mass before and after, the ranges, only the mass changes) and the hand-free launch scenes (`--launch`, `--launch-set`; the
committed launch_e1.json .. launch_e3.json and plane_freefall_clip.json are the generator's output; the placement, the numbers of the
plan's Ruling 4, the air box with and without the dryer; S5's E4, launch_e4.json: E3 from 25 cm higher in the 7 m box, `--launch-point` and
`--domain-tiles` of one `--launch`). The committed S4 scenes stay byte for byte what they were (test_gen_teaser_scene.py). No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_launch.py
"""
from __future__ import annotations

import copy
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

KINDS = ("teaser", "shell_only", "freefall")


@pytest.fixture(scope="module")
def records():
    return gts.load_records()


@pytest.fixture(scope="module")
def scenes():
    out = {}
    for k in KINDS:
        with open(os.path.join(gts.CONFIG, gts.OUTPUTS[k])) as f:
            out[k] = json.loads(f.read().replace("\r\n", "\n"))
    return out


# ------------------------------------------------------------------------------------------- the nose clip (S5 Task 2)
def clip_of(records, grams=gts.CLIP_GRAMS, **kw):
    return gts.nose_clip(records[0], grams, **kw)


def test_the_clip_moves_the_centre_of_mass_to_40_percent(records):
    """Ruling 1: at most 42 % of the length from the nose, from 52 % without the clip. The default clip, CLIP_GRAMS on the
    triangles within 40 mm of the nose, reaches 40 % (the grams a closed form gives, 1.938 g, rounded up); the mass added is the
    grams; the report's centre of mass is the lumped masses' of the mesh and the factors, and the ranges are the zone's runs."""
    plane, _ = records
    c = clip_of(records)
    assert c["from_nose_before"] == pytest.approx(0.5205, abs=5e-5)
    assert c["from_nose_after"] <= gts.CLIP_TARGET_FRACTION and c["from_nose_after"] == pytest.approx(0.40, abs=2e-4)
    assert 1.0 <= c["grams"] <= 2.0 and c["mass_after_g"] - c["mass_before_g"] == pytest.approx(c["grams"], rel=1e-12)
    assert c["mass_before_g"] == pytest.approx(1e3 * plane["mass_kg"], rel=1e-4)    # the relaxed mesh's area
    assert c["grams_for_target"] == pytest.approx(1.938, abs=5e-4) and c["grams_for_target"] <= gts.CLIP_GRAMS
    assert c["grams_for_bound"] == pytest.approx(1.519, abs=5e-4)
    # at exactly the closed form's grams the centre of mass is at exactly 40 % (the closed form is the mesh's own arithmetic)
    exact = clip_of(records, c["grams_for_target"])
    assert exact["from_nose_after"] == pytest.approx(0.40, abs=1e-12)
    # the plan's recipe zone (the flaps whole and the front 60 mm of the keel and wings) needs more than 2 g
    assert c["recipe_grams_for_bound"] == pytest.approx(2.379, abs=5e-4) and c["recipe_grams_for_target"] == pytest.approx(3.152, abs=5e-4)
    recipe = clip_of(records, 3.152, zone_m=gts.RECIPE_ZONE_M, whole_flaps=True)
    assert recipe["n_selected"] == 1326 and recipe["from_nose_after"] == pytest.approx(0.40, abs=1e-4)
    assert clip_of(records, 1.0)["from_nose_after"] > gts.CLIP_BOUND_FRACTION


def test_the_clip_ranges_are_the_zones_runs(records):
    """[first, count, factor] over the OBJ's faces: sorted, disjoint, within the mesh, one factor, exactly the triangles whose
    centroid is within the zone of the nose; the flaps whole with whole_flaps."""
    plane, _ = records
    V, F = gts.plane_mesh(plane)
    _, C = gts.triangle_areas_centroids(V, F)
    c = clip_of(records)
    covered = np.zeros(len(F), bool)
    last = -1
    for first, count, factor in c["ranges"]:
        assert first > last and count >= 1 and first + count <= len(F) and factor == c["factor"]
        covered[first:first + count] = True
        last = first + count          # a run ends before the next begins: adjacent runs are one run
    assert (np.diff([r[0] for r in c["ranges"]]) > 0).all() and c["n_ranges"] == len(c["ranges"]) == 60
    assert covered.sum() == c["n_selected"] == 302
    assert (covered == (C[:, 0] >= V[:, 0].max() - gts.CLIP_ZONE_M)).all()
    flaps = clip_of(records, 3.0, zone_m=0.01, whole_flaps=True)
    n_flaps = sum(p["n_triangles"] for p in plane["panels"] if p["name"].startswith("flap_"))
    assert flaps["n_selected"] >= n_flaps == 984
    for p in plane["panels"]:
        if p["name"].startswith("flap_"):
            assert flaps["per_panel"][p["name"]] == p["n_triangles"]


def test_the_clip_is_refused_when_it_is_not_a_mass(records):
    plane, _ = records
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(gts.SceneError, match="a mass > 0"):
            gts.nose_clip(plane, bad)
    with pytest.raises(gts.SceneError, match="zone"):
        gts.nose_clip(plane, 1.0, zone_m=0.0)
    with pytest.raises(gts.SceneError, match="holds no triangle"):
        gts.nose_clip(plane, 1.0, zone_m=1e-9)
    assert gts.clip_grams_for(plane, 0.9) == 0.0                                       # already there
    assert gts.clip_grams_for(plane, 0.05) is None                                     # beyond the zone's reach
    assert gts.clip_grams_for(plane, 0.40, zone_m=0.02) == pytest.approx(1.6955, abs=1e-3)
    report = gts.clip_report(clip_of(records))
    assert "52.05 % -> 39.99 %" in "\n".join(report) and "1.938 g" in "\n".join(report) and "3.152 g" in "\n".join(report)


def test_the_clip_changes_only_the_mass(records, scenes):
    """The S4 scenes with a clip are the committed ones with the body's mass_scale, the comment and the output directory:
    nothing else, and the committed scenes (clip 0) carry none of it."""
    for kind in KINDS:
        assert "mass_scale" not in scenes[kind]["bodies"][0] and "clip" not in scenes[kind]["_comment"]
        sc = gts.build_scene(kind, *records, clip_grams=gts.CLIP_GRAMS)
        plain = copy.deepcopy(scenes[kind])
        c = clip_of(records)
        assert sc["bodies"][0].pop("mass_scale") == c["ranges"]
        assert "centre of mass is at 40.0 % of the length from the nose instead of 52.0 %" in sc["_comment"]
        for x in (sc, plain):
            x.pop("_comment")
            x["simulation"].pop("output_dir")
        if kind == "teaser":
            sc["air"]["driver"].pop("output_base_dir"), plain["air"]["driver"].pop("output_base_dir")
        assert sc == plain, kind
        assert gts.build_scene(kind, *records, clip_grams=gts.CLIP_GRAMS)["simulation"]["output_dir"].endswith("_clip")


def test_clip_files_never_overwrite_the_committed_scenes(tmp_path):
    assert gts.main(["--all", "--clip-mass", "1.94", "--out-dir", str(tmp_path)]) == 0
    names = sorted(p.name for p in tmp_path.iterdir())
    assert names == ["plane_freefall_clip.json", "teaser_clip.json", "teaser_shell_only_clip.json"]
    with open(tmp_path / "plane_freefall_clip.json") as a, open(os.path.join(gts.CONFIG, "plane_freefall_clip.json")) as b:
        assert a.read() == b.read().replace("\r\n", "\n")
    for k in KINDS:      # and the same bytes with the clip off as the committed scenes
        assert gts.main([{"teaser": "--all", "shell_only": "--no-air", "freefall": "--freefall"}[k], "--out-dir",
                         str(tmp_path / "plain")]) == 0


# ------------------------------------------------------------------------------------------- the launch scenes (S5 Task 2)
LAUNCH_FILES = {"E1": "launch_e1.json", "E2": "launch_e2.json", "E3": "launch_e3.json"}
LAUNCH_ARGS = {"E1": dict(clip_grams=0.0, dryer=False), "E2": dict(clip_grams=gts.CLIP_GRAMS, dryer=False),
               "E3": dict(clip_grams=gts.CLIP_GRAMS, dryer=True)}


@pytest.fixture(scope="module")
def launches():
    out = {}
    for tag, name in LAUNCH_FILES.items():
        with open(os.path.join(gts.CONFIG, name)) as f:
            out[tag] = f.read().replace("\r\n", "\n")
    return out


@pytest.mark.parametrize("tag", list(LAUNCH_FILES))
def test_committed_launch_scenes_are_the_generators(records, launches, tag):
    """The three launch experiments of S5 Task 2 as committed are `--launch-set`'s output, text for text, and pass the checks."""
    sc = gts.build_launch_scene(*records, tag=tag, **LAUNCH_ARGS[tag])
    assert gts.dumps(sc) == launches[tag]
    gts.check_scene(json.loads(launches[tag]), *records)
    gts.check_floor(json.loads(launches[tag]), gts.FLOOR_Z)
    assert gts.dumps(json.loads(launches[tag])) == launches[tag]


def test_the_launch_set_is_deterministic(tmp_path):
    for _ in range(2):
        assert gts.main(["--launch-set", "--out-dir", str(tmp_path)]) == 0
    for tag, name in LAUNCH_FILES.items():
        with open(tmp_path / name) as a, open(os.path.join(gts.CONFIG, name)) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), tag


@pytest.mark.parametrize("tag", list(LAUNCH_FILES))
def test_launch_numbers(records, launches, tag):
    """The brief's numbers: the plane alone (no hand, no strip), v0 2.8 m/s along the pitched nose (the brief said along +x: the declared
    deviation of fix round 1, also in each scene's comment), the floor plane, the teaser's
    air box at L_b 5 with h0 9.8e-5 s, K_min 2, rel_tol 1e-4, stride 1, the skin mask, 1.5 s in 300 frames of 5 ms, dump_stride 4;
    the dryer on in E3 only (the box without the solid and the nozzle seed otherwise), the clip in E2 and E3."""
    sc = json.loads(launches[tag])
    s, b, a, cp = sc["simulation"], sc["bodies"][0], sc["air"], sc["coupling"]
    assert (s["dt"], s["frames"], s["output_dir"], s["gravity"]) == (0.005, 300, "s5/launch/" + tag, [0.0, 0.0, -9.81])
    assert "colliders" not in sc and "dirichlet" not in b and len(sc["bodies"]) == 1
    assert sc["planes"] == [{"point": [0.0, 0.0, 0.0625], "normal": [0.0, 0.0, 1.0], "friction": 0.5}]
    assert (sc["contact"]["K_min"], sc["contact"]["d_hat"], sc["linear_solver"]["rel_tol"]) == (2, 1e-4, 1e-4)
    assert cp["h0"] == 9.8e-5 and cp["beta"]["rule"] == "sheet_mass" and sc["logging"]["debug_check_penetration"] is True
    assert a["scene"]["fine_level"] == 5 and a["scene"]["flowmap_stride"] == 1 and a["scene"]["dump_stride"] == 4
    assert a["driver"]["last_frame"] == 300 and a["driver"]["output_base_dir"] == "output/s5/launch/" + tag
    assert b["air_triangles"] == [[0, 2367], [3435, 1791]] and b["thickness"] == 5e-5 and b["rotation"] == [0.0, -5.0, 0.0]
    assert np.linalg.norm(b["initial_velocity"]) == pytest.approx(2.8, abs=1e-14)
    box = a["scene"]["box"]
    assert box["domain_tiles"] == [4, 2, 2] and box["particles_per_cell"] == 4 and box["ledger"] is True
    if tag == "E3":
        assert box["seed"] == ["band", "nozzle"] and box["solids"] == [json.loads(json.dumps(gts.DRYER))]
    else:
        assert box["seed"] == ["band"] and "solids" not in box
    v = b["initial_velocity"]
    assert v[0] == pytest.approx(2.789345, abs=1e-6) and v[1] == 0.0 and v[2] == pytest.approx(0.244036, abs=1e-6)
    for said in ("The initial velocity is (2.789, 0, 0.244) m/s: 2.8 m/s along the pitched nose", "zero angle of attack on a path climbing at 5 deg",
                 "'along +x' (horizontal", "a declared deviation"):
        assert said in sc["_comment"], said
    assert ("mass_scale" in b) == (tag != "E1")
    assert ("nose clip" in sc["_comment"]) == (tag != "E1") and ("dryer on" in sc["_comment"]) == (tag == "E3")


def test_launch_placement(records, launches):
    """The plane in its throw attitude pitched 5 deg nose up, its sheet's centre at (1, 1, 1) m, 2.8 m/s along its nose --
    recomputed here from the rotation about y alone (a positive angle takes +x toward -z, so nose up is negative)."""
    plane, _ = records
    V, F = gts.plane_mesh(plane)
    for tag in LAUNCH_FILES:
        b = json.loads(launches[tag])["bodies"][0]
        R = np.array([[math.cos(math.radians(-5)), 0, math.sin(math.radians(-5))], [0, 1, 0],
                      [-math.sin(math.radians(-5)), 0, math.cos(math.radians(-5))]])
        X = V @ R.T + np.asarray(b["translation"])
        A, C = gts.triangle_areas_centroids(X, F)
        assert (A[:, None] * C).sum(0) / A.sum() == pytest.approx([1.0, 1.0, 1.0], abs=1e-12)
        nose, tail = X[np.argmax(V[:, 0])], X[np.argmin(V[:, 0])]
        assert math.degrees(math.asin((nose - tail)[2] / np.linalg.norm(nose - tail))) == pytest.approx(5.0, abs=0.5)
        assert b["initial_velocity"] == pytest.approx(2.8 * np.array([math.cos(math.radians(5)), 0, math.sin(math.radians(5))]), abs=1e-14)
        assert X[:, 2].min() > gts.FLOOR_Z + 0.9 and X[:, 0].min() > 0.675 + 0.1 and X[:, 0].max() < 3.9
        assert np.abs(gts.placed_vertices(V, b) - X).max() < 1e-12
    assert gts.euler_xyz_matrix([0, -5, 0]) @ np.array([1.0, 0, 0]) == pytest.approx([math.cos(math.radians(5)), 0, math.sin(math.radians(5))])


def test_euler_xyz_is_the_parsers():
    """src/geometry/mesh.cpp apply_placement: R = Rz Ry Rx about the fixed axes, degrees."""
    rx, ry, rz = 10.0, 20.0, 30.0
    expect = rot(rz, "z") @ rot(ry, "y") @ rot(rx, "x")
    assert gts.euler_xyz_matrix([rx, ry, rz]) == pytest.approx(expect, abs=1e-14)


def rot(deg, axis):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


def test_the_air_box_without_the_dryer():
    """--no-dryer: the box scene without the solid and without the nozzle seed (which needs a dryer); everything else, and the
    box with the dryer, is as it was."""
    on, off = gts.air_section(5, 1, "x", frames=300), gts.air_section(5, 1, "x", frames=300, dryer=False)
    assert on["scene"]["box"]["seed"] == ["band", "nozzle"] and len(on["scene"]["box"]["solids"]) == 1
    assert off["scene"]["box"]["seed"] == ["band"] and "solids" not in off["scene"]["box"]
    on["scene"]["box"].pop("solids"), on["scene"]["box"].__setitem__("seed", ["band"])
    assert on == off and off["driver"]["last_frame"] == 300
    assert gts.air_section(4, 1, "x")["driver"]["last_frame"] == gts.FRAMES == 400


def test_mass_scale_is_a_key_the_parser_reads_and_is_checked_like_it(scenes, records):
    """check_keys mirrors parse_mass_scale: a list of [first, count, factor], two integers and a number, first >= 0, count > 0,
    factor > 0 and finite, disjoint; check_assets takes the ranges' end against the mesh's faces."""
    sc = json.loads(json.dumps(scenes["freefall"]))
    sc["bodies"][0]["mass_scale"] = [[0, 10, 2.0], [10, 5, 0.5]]
    gts.check_keys(sc)
    gts.check_assets(sc, *records)
    for bad, says in (([], "non-empty"), ("x", "non-empty"), ([[0, 10]], r"mass_scale\[0\]: expected"),
                      ([[0, 1.5, 2.0]], "two integers"), ([[0, 10, "a"]], "a number"), ([[-1, 10, 2.0]], "first must be >= 0"),
                      ([[0, 0, 2.0]], "count > 0"), ([[0, 10, 0.0]], "factor must be a finite number > 0"),
                      ([[0, 10, -1.0]], "factor must be a finite number > 0"), ([[0, 10, float("inf")]], "finite"),
                      ([[0, 10, 2.0], [9, 5, 2.0]], "overlaps")):
        s = json.loads(json.dumps(scenes["freefall"]))
        s["bodies"][0]["mass_scale"] = bad
        with pytest.raises(gts.SceneError, match=says):
            gts.check_keys(s)
    sc["bodies"][0]["mass_scale"] = [[5700, 19, 2.0]]
    with pytest.raises(gts.SceneError, match="past the mesh's 5718 faces"):
        gts.check_assets(sc, *records)
    sc["bodies"][0]["mass_scale"] = [[5700, 18, 2.0]]            # ends on the last face
    gts.check_assets(sc, *records)


def test_launch_checks_refuse_a_misplaced_plane(records, launches):
    sc = json.loads(launches["E3"])
    gts.check_scene(sc, *records)
    for break_it, says in (
            (lambda s: s["bodies"][0]["translation"].__setitem__(0, 1.2), "centre"),
            (lambda s: s["bodies"][0].__setitem__("rotation", [0.0, -4.0, 0.0]), "centre|above the horizon"),
            (lambda s: s["bodies"][0].__setitem__("initial_velocity", [2.8, 0.0, 0.0]), "initial_velocity"),
            (lambda s: s["bodies"][0].__setitem__("scale", [1, 1, 1]), "rotation and a translation only"),
            (lambda s: s["planes"][0].__setitem__("point", [0.0, 0.0, 0.0625]) or s["bodies"][0]["translation"].__setitem__(2, -0.1),
             "centre|floor")):
        s = json.loads(launches["E3"])
        break_it(s)
        with pytest.raises(gts.SceneError, match=says):
            gts.check_scene(s, *records)


def test_launch_and_clip_options(tmp_path, capsys, scenes):
    """--launch writes one scene (launch.json, or launch_TAG.json with its output directory), --no-dryer leaves the dryer out,
    --clip-mass sets the clip; the options belong where they are given: --no-dryer without --launch, --clip-zone without a clip,
    a non-positive clip for the set are usage errors; a clip that is not a mass is refused, nothing written."""
    out = tmp_path / "one"
    assert gts.main(["--launch", "--no-dryer", "--clip-mass", "1.5", "--launch-tag", "try", "--out-dir", str(out)]) == 0
    with open(out / "launch_try.json") as f:
        sc = json.load(f)
    assert sc["simulation"]["output_dir"] == "s5/launch/try" and "solids" not in sc["air"]["scene"]["box"]
    assert sc["bodies"][0]["mass_scale"][0][2] == clip_of(gts.load_records(), 1.5)["factor"]
    assert gts.main(["--launch", "--out-dir", str(out)]) == 0
    with open(out / "launch.json") as f:
        plain = json.load(f)
    assert "mass_scale" not in plain["bodies"][0] and plain["simulation"]["output_dir"] == "s5/launch/launch"
    assert plain["air"]["scene"]["box"]["solids"] and plain["air"]["scene"]["fine_level"] == 5
    for args in (["--no-dryer"], ["--launch-tag", "x"], ["--clip-zone", "50"], ["--clip-flaps"], ["--launch-set", "--clip-mass", "0"],
                 ["--freefall", "--launch"], ["--launch", "--dt", "0.0025"]):
        with pytest.raises(SystemExit):
            gts.main([*args, "--out-dir", str(tmp_path / "x")])
    for bad in ("-1", "nan"):
        assert gts.main(["--freefall", "--clip-mass", bad, "--out-dir", str(tmp_path / "bad")]) == 2
        assert "a mass > 0" in capsys.readouterr().err
    assert not (tmp_path / "bad").exists() and not (tmp_path / "x").exists()
    # the plan's recipe zone through the options: the flap panels whole and the front 60 mm, 3.152 g to 40 %
    assert gts.main(["--freefall", "--clip-mass", "3.152", "--clip-zone", "60", "--clip-flaps", "--out-dir", str(tmp_path / "r")]) == 0
    with open(tmp_path / "r" / "plane_freefall_clip.json") as f:
        assert "47 ranges" in json.load(f)["_comment"]
    for build in (lambda **kw: gts.build_launch_scene(*gts.load_records(), **kw), lambda **kw: gts.build_scene("teaser", *gts.load_records(), **kw)):
        with pytest.raises(gts.SceneError, match="need --clip-mass"):
            build(clip_flaps=True)
        with pytest.raises(gts.SceneError, match="need --clip-mass"):
            build(clip_zone_m=0.05)


# ------------------------------------------------------------------------------------------- E4: the launch point and the long box (S5)
E4_ARGS = ["--launch", "--launch-tag", "e4", "--launch-point", "1,1,1.25", "--domain-tiles", "7,2,2", "--clip-mass", "1.94"]
E4_POINT = (1.0, 1.0, 1.25)


@pytest.fixture(scope="module")
def e4_text():
    with open(os.path.join(gts.CONFIG, "launch_e4.json")) as f:
        return f.read().replace("\r\n", "\n")


def test_e4_is_the_generators(tmp_path, records, e4_text):
    """app/config/aero/launch_e4.json is `--launch --launch-tag e4 --launch-point 1,1,1.25 --domain-tiles 7,2,2 --clip-mass 1.94`, text for
    text, and also what build_launch_scene gives for those arguments; it passes the checks at its own launch point and not at the set's."""
    assert gts.main([*E4_ARGS, "--out-dir", str(tmp_path)]) == 0
    assert [p.name for p in tmp_path.iterdir()] == ["launch_e4.json"]
    with open(tmp_path / "launch_e4.json") as f:
        assert f.read() == e4_text
    sc = gts.build_launch_scene(*records, tag="e4", clip_grams=gts.CLIP_GRAMS, dryer=True, position=E4_POINT, domain_tiles=(7, 2, 2))
    assert gts.dumps(sc) == e4_text
    assert gts.dumps(json.loads(e4_text)) == e4_text
    gts.check_scene(json.loads(e4_text), *records, launch_point=E4_POINT)
    gts.check_floor(json.loads(e4_text), gts.FLOOR_Z)
    with pytest.raises(gts.SceneError, match="centre"):
        gts.check_scene(json.loads(e4_text), *records)            # the launch set's point (1, 1, 1) is not where E4's plane is


def test_e4_is_e3_with_two_changes(launches, e4_text):
    """E4 is E3 -- the clip plane, the dryer on, 2.8 m/s along the pitched nose at 5 deg, L_b 5, h0 9.8e-5, K_min 2, rel_tol 1e-4, the skin
    mask, 300 frames -- with the launch point 25 cm higher and the air box 7 m long: the two scenes differ in the comment, the name of the
    output directory, the plane's translation (z + 0.25 m) and the box's domain_tiles, and in nothing else."""
    e3, e4 = json.loads(launches["E3"]), json.loads(e4_text)
    assert e4["simulation"]["output_dir"] == "s5/launch/e4" and e4["air"]["driver"]["output_base_dir"] == "output/s5/launch/e4"
    for sc in (e3, e4):
        sc.pop("_comment")
        sc["simulation"]["output_dir"] = sc["air"]["driver"]["output_base_dir"] = "x"
    assert e3["air"]["scene"]["box"].pop("domain_tiles") == [4, 2, 2] and e4["air"]["scene"]["box"].pop("domain_tiles") == [7, 2, 2]
    t3, t4 = e3["bodies"][0].pop("translation"), e4["bodies"][0].pop("translation")
    assert t4[:2] == t3[:2] and t4[2] == pytest.approx(t3[2] + 0.25, abs=1e-12)
    assert e4 == e3


def test_e4_numbers(records, e4_text):
    """The placement, recomputed from the rotation about y alone (as test_launch_placement does): the sheet's centre at (1, 1, 1.25) m, 0.25 m
    above the jet's axis (the line y = z = 1 m), pitched 5 deg nose up, 2.8 m/s along the nose; the plane's lowest point more than 0.2 m above
    the axis, its tail 0.18 m downstream of the dryer's outlet; the 7 m box with the dryer on; and the comment says what differs from the set."""
    plane, _ = records
    sc = json.loads(e4_text)
    b = sc["bodies"][0]
    V, F = gts.plane_mesh(plane)
    R = rot(-5.0, "y")
    X = V @ R.T + np.asarray(b["translation"])
    A, C = gts.triangle_areas_centroids(X, F)
    assert (A[:, None] * C).sum(0) / A.sum() == pytest.approx([1.0, 1.0, 1.25], abs=1e-12)
    assert np.abs(gts.placed_vertices(V, b) - X).max() < 1e-12 and b["rotation"] == [0.0, -5.0, 0.0]
    assert b["initial_velocity"] == pytest.approx(2.8 * np.array([math.cos(math.radians(5)), 0, math.sin(math.radians(5))]), abs=1e-14)
    assert X[:, 2].min() > 1.0 + 0.2 and X[:, 2].max() < 1.25 + 0.06           # above the plume: well clear of the axis and of the box's top
    assert X[:, 0].min() == pytest.approx(0.857, abs=1e-3) and X[:, 0].max() == pytest.approx(1.156, abs=1e-3)
    assert X[:, 0].min() - (0.6 + 0.5 * 0.15) == pytest.approx(0.182, abs=1e-3)
    box = sc["air"]["scene"]["box"]
    assert box["domain_tiles"] == [7, 2, 2] and box["seed"] == ["band", "nozzle"] and box["solids"] == [json.loads(json.dumps(gts.DRYER))]
    assert sc["simulation"]["frames"] == 300 and sc["air"]["driver"]["last_frame"] == 300 and sc["coupling"]["h0"] == 9.8e-5
    assert sc["air"]["scene"]["fine_level"] == 5 and sc["air"]["scene"]["dump_stride"] == 4 and "mass_scale" in b
    for said in ("with its centre at (1, 1, 1.25) m", "The launch point (1, 1, 1.25) m is not the launch set's (1, 1, 1) m",
                 "the sheet's centre is 0.25 m above the dryer's axis (the line y = z = 1 m)",
                 "The air box is 7 x 2 x 2 m, not S4's 4 x 2 x 2 m", "so the plane's nose must stay below x = 6.9297 m",
                 "with the dryer on", "nose clip of 1.94 g"):
        assert said in sc["_comment"], said


def test_the_set_and_a_default_launch_say_nothing_of_a_point_or_a_box(tmp_path, launches):
    """A launch at the set's own point in the 4 m box is the set's scene: --launch-point 1,1,1 and --domain-tiles 4,2,2 change no byte (and no
    comment), and E3 is what `--launch --launch-tag E3 --clip-mass 1.94` writes with or without them."""
    base = ["--launch", "--launch-tag", "E3", "--clip-mass", "1.94"]
    for k, extra in enumerate(([], ["--launch-point", "1,1,1"], ["--domain-tiles", "4,2,2"],
                               ["--launch-point=1.0,1.0,1.0", "--domain-tiles", "4,2,2"])):
        out = tmp_path / str(k)
        assert gts.main([*base, *extra, "--out-dir", str(out)]) == 0
        with open(out / "launch_E3.json") as f:
            assert f.read() == launches["E3"], extra
    sc = json.loads(launches["E3"])
    assert "launch point" not in sc["_comment"] and "The air box is" not in sc["_comment"]


def test_launch_point_and_box_options_are_for_one_launch(tmp_path, capsys):
    """--launch-point belongs to --launch (the set keeps its point) and --domain-tiles to one --launch (the set keeps its 4 m box); both are
    refused as usage errors when malformed; a point or a box the scene checks refuse (the floor, the dryer's outlet, the box's top and end) is
    refused with exit 2 and nothing written."""
    out = tmp_path / "x"
    for args in (["--launch-point", "1,1,1.25"], ["--launch-set", "--launch-point", "1,1,1.25"], ["--launch-set", "--domain-tiles", "7,2,2"],
                 ["--launch", "--launch-point", "1,1"], ["--launch", "--launch-point", "1,1,1,1"], ["--launch", "--launch-point", "a,b,c"],
                 ["--launch", "--launch-point", "1;1;1"], ["--launch", "--launch-point", "1,1,nan"], ["--launch", "--launch-point", "1,1,inf"],
                 ["--launch", "--launch-point", ""], ["--launch", "--domain-tiles", "7,2"], ["--freefall", "--domain-tiles", "7,2,2"]):
        with pytest.raises(SystemExit):
            gts.main([*args, "--out-dir", str(out)])
    assert not out.exists()
    for args, says in ((["--launch-point", "1,1,0.1"], "within 0.05 m of the floor"),
                       (["--launch-point", "0.7,1,1.25"], "within 0.05 m of the dryer's outlet"),
                       (["--launch-point", "1,1,1.99"], "not 0.05 m inside the air box"),
                       (["--launch-point", "3.9,1,1.25"], "not 0.05 m inside the air box"),
                       (["--launch-point", "5.5,1,1.25", "--domain-tiles", "7,2,2"], None),     # inside the 7 m box: fine
                       (["--launch-point", "1,1,1.25", "--domain-tiles", "7,1,2"], "at least 2")):
        code = gts.main(["--launch", *args, "--out-dir", str(out)])
        err = capsys.readouterr().err
        if says is None:
            assert code == 0, err
            continue
        assert code == 2 and "REFUSED (nothing written)" in err and says in err, (args, err)
    assert [p.name for p in out.iterdir()] == ["launch.json"]                      # only the one that was fine


def test_check_launch_point_and_box_note():
    """check_launch_point takes three finite numbers; box_note is the sentence the teaser's comment carries for a box other than S4's (the same
    bytes as before it was a function: test_gen_teaser_scene's glide scene)."""
    assert gts.check_launch_point([1, 1, 1.25]) == (1.0, 1.0, 1.25) and gts.check_launch_point(np.array([1.0, 2.0, 3.0])) == (1.0, 2.0, 3.0)
    for bad in ((1, 1), (1, 1, 1, 1), ("a", 1, 1), (1, 1, float("nan")), (1, float("inf"), 1), (1, 1, True), "111", None, 1.25):
        with pytest.raises(gts.SceneError, match="three finite numbers"):
            gts.check_launch_point(bad)
    note = gts.box_note((7, 2, 2), 5)
    assert note == (" The air box is 7 x 2 x 2 m, not S4's 4 x 2 x 2 m (gen_teaser_scene.py --domain-tiles): the air refuses a sheet whose band "
                    "reaches the open x+ side's layer, one coarse cell (0.0625 m) inside x = 7 m with the band's 2 cells of L_b 5 (0.0078125 m) "
                    "more, so the plane's nose must stay below x = 6.9297 m.")
