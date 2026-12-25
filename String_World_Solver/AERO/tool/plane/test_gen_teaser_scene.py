"""Tests of the teaser's scene generator (tool/plane/gen_teaser_scene.py): the committed scenes are its output, they
pass its mirror of the parsers' strict key sets and its asset checks, the floor is one floor_z (a mismatched override
is refused, nothing written: Review Focus 5), the plane's placement puts the held strip on key 0 of its keyframes, and
the scenes carry the plan's numbers. No GPU: the binaries' own parsers (cs_run --frames 1, aero_run --check) are run by
hand and recorded in doc/aero-s4-teaser.md.

    uv run --project tool/plane python -m pytest tool/plane/test_gen_teaser_scene.py
"""
from __future__ import annotations

import copy
import json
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
def committed():
    out = {}
    for k in KINDS:
        with open(os.path.join(gts.CONFIG, gts.OUTPUTS[k])) as f:
            out[k] = f.read().replace("\r\n", "\n")
    return out


@pytest.fixture(scope="module")
def scenes(committed):
    return {k: json.loads(v) for k, v in committed.items()}


# ------------------------------------------------------------------------------------------- the files
@pytest.mark.parametrize("kind", KINDS)
def test_committed_scenes_are_the_generators(records, committed, kind):
    """The committed scene is the generator's output with its defaults, text for text (line ends aside)."""
    assert gts.dumps(gts.build_scene(kind, *records)) == committed[kind]


@pytest.mark.parametrize("kind", KINDS)
def test_committed_scenes_pass_the_checks(records, scenes, kind):
    """Every key is one the parsers read, the cross-key rules hold, the files exist, the keyframes fit their regions
    and cover the run, the strip's key 0 is the placed rest strip, and the floor is one."""
    sc = scenes[kind]
    gts.check_scene(sc, *records)
    gts.check_floor(dict(sc, air=gts.air_section(gts.FINE_LEVEL, gts.FLOWMAP_STRIDE, "x")), gts.FLOOR_Z)


def test_the_generator_is_deterministic(tmp_path):
    for _ in range(2):
        assert gts.main(["--all", "--out-dir", str(tmp_path)]) == 0
    for k in KINDS:
        with open(tmp_path / gts.OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k


# ------------------------------------------------------------------------------------------- the floor
@pytest.mark.parametrize("flag", [[], ["--no-air"], ["--freefall"], ["--all"]])
def test_mismatched_floor_override_is_refused(tmp_path, capsys, flag):
    """--floor-z away from the air's floor (the top of its z- NEUMANN layer, 0.0625 m at coarse_level 1) is refused
    for every scene, with nothing written."""
    out = tmp_path / "out"
    assert gts.main([*flag, "--floor-z", "0.05", "--out-dir", str(out)]) == 2
    err = capsys.readouterr().err
    assert "REFUSED" in err and "floor" in err and "0.0625" in err and "0.05" in err
    assert not out.exists()


def test_floor_override_equal_to_the_air_floor_is_taken(tmp_path):
    assert gts.main(["--floor-z", "0.0625", "--out-dir", str(tmp_path)]) == 0


def test_air_floor_is_the_z_minus_layer():
    air = gts.air_section(5, 5, "x")
    assert gts.air_floor_z(air) == gts.FLOOR_Z == 0.0625
    air["scene"]["coarse_level"] = 2
    assert gts.air_floor_z(air) == 0.03125
    air["scene"]["box"]["boundary"]["z-"] = "open"
    assert gts.air_floor_z(air) is None


@pytest.mark.parametrize("break_it, says", [
    (lambda s: s["air"]["scene"].__setitem__("coarse_level", 2), "coarse_level 2"),
    (lambda s: s["air"]["scene"]["box"]["boundary"].__setitem__("z-", "open"), "no floor"),
    (lambda s: s["planes"][0].__setitem__("point", [0.0, 0.0, 0.07]), "0.07"),
    (lambda s: s["planes"].append(dict(s["planes"][0])), "2 floor planes"),
])
def test_disagreeing_floors_are_refused(scenes, break_it, says):
    sc = copy.deepcopy(scenes["teaser"])
    gts.check_floor(sc, gts.FLOOR_Z)
    break_it(sc)
    with pytest.raises(gts.SceneError, match="floor") as e:
        gts.check_floor(sc, gts.FLOOR_Z)
    assert says in str(e.value)


# ------------------------------------------------------------------------------------------- the placement
def test_placement_puts_the_strip_on_key_0(records, scenes):
    """The plane at its t = 0 placement (the bake's: the pinch frame at home, unrotated) holds its strip exactly on
    key 0 of plane_held_kf.npy, as the scene's dirichlet region captures it (1e-9 m; 1e-16 by construction)."""
    plane, meta = records
    for kind in ("teaser", "shell_only"):
        b = scenes[kind]["bodies"][0]
        assert b["rotation"] == [0.0, 0.0, 0.0] and b["move_to_origin"] is False and "scale" not in b
        V = gts.read_obj_vertices(gts.asset_path(b["file"]))
        d = b["dirichlet"][0]
        K0 = np.load(gts.asset_path(d["motion"]["file"]))[0]
        err = np.abs(V[d["select"]] + np.asarray(b["translation"]) - K0).max()
        assert err < 1e-9, err
    np.testing.assert_array_equal(b["translation"], meta["scene"]["plane_body"]["translation"])


def test_freefall_placement(records, scenes):
    """The plane alone, unrotated (its rest attitude), its lowest point 0.3 m above the floor level."""
    plane, _ = records
    sc = scenes["freefall"]
    b = sc["bodies"][0]
    assert "dirichlet" not in b and "colliders" not in sc and "planes" not in sc and "air" not in sc
    V = gts.read_obj_vertices(gts.asset_path(b["file"])) + np.asarray(b["translation"])
    assert V[:, 2].min() == pytest.approx(gts.FLOOR_Z + 0.3, abs=1e-12)
    assert b["rotation"] == [0.0, 0.0, 0.0] and b["initial_velocity"] == [0.0, 0.0, 0.0]
    assert sc["simulation"]["frames"] == 100 and sc["simulation"]["dt"] == 0.005


# ------------------------------------------------------------------------------------------- the numbers
def test_teaser_numbers(records, scenes):
    plane, meta = records
    sc = scenes["teaser"]
    s = sc["simulation"]
    assert s["dt"] == 0.005 and s["frames"] == 400 and s["gravity"] == [0.0, 0.0, -9.81]
    # d_hat: ruling R13; K_min 2 and rel_tol 1e-4: the user's ruling of 2026-10-07 for the teaser (K_min 1-2 found fine;
    # a visualization-quality linear solve); the shell-only and free-fall scenes keep K_min 6 and rel_tol 1e-8
    assert sc["contact"]["d_hat"] == 1e-4 and sc["contact"]["K_min"] == 2
    assert sc["newton"]["increment_velocity_tol"] == 3e-6 and sc["linear_solver"]["rel_tol"] == 1e-4
    for kind in ("shell_only", "freefall"):
        assert scenes[kind]["contact"]["K_min"] == 6 and scenes[kind]["linear_solver"]["rel_tol"] == 1e-8, kind
    assert sc["logging"]["debug_check_penetration"] is True
    m = sc["materials"]["paper"]
    for k in ("model", "density", "thickness", "nu", "mu_mem", "k_bend"):
        assert m[k] == plane["material"][k], k
    b = sc["bodies"][0]
    assert (b["type"], b["thickness"], b["friction"], b["self_collision"]) == ("cloth", 5e-5, 0.3, True)
    # the contact offset per surface (Task 4 fix round 2): half the paper's thickness, the bake's xi
    assert b["thickness"] == 0.5 * plane["contact"]["thickness"] == meta["clearance"]["xi_m"]
    d = b["dirichlet"][0]
    assert d["release_time"] == 0.95 and "release_frame" not in d
    assert d["select"] == plane["held_strip"]["vertices"] == sorted(set(d["select"])) and len(d["select"]) == 37
    assert d["motion"] == {"type": "keyframes", "file": "aero/plane_held_kf.npy", "substeps": 1}
    c = sc["colliders"][0]
    assert c == {"name": "hand_right", "type": "tri", "file": "aero/hand_right.obj", "thickness": 0.0, "friction": 0.5,
                 "motion": {"type": "keyframes", "file": "aero/hand_right_kf.npy", "substeps": 4}}
    assert sc["planes"] == [{"point": [0.0, 0.0, 0.0625], "normal": [0.0, 0.0, 1.0], "friction": 0.5}]
    cp = sc["coupling"]
    assert cp["h0"] == 1.95e-4 and cp["snapshot"] == "when_needed" and cp["beta"]["rule"] == "sheet_mass"
    assert (cp["eps_r"], cp["eps_a"], cp["k_max"], cp["min_sweeps"], cp["tau_min"], cp["c_s"], cp["n_redo"],
            cp["probe_stride"], cp["resolve_warm"], cp["resolve_from_iterate"]) == \
        (1e-2, 1e-6, 8, 1, 1e-3, 2.0, 3, 20, True, False)
    a = sc["air"]["scene"]
    assert a["fine_level"] == 4 and a["flowmap_stride"] == 1 and a["particle_life"] == 0.05 and a["dump_stride"] == 4
    # h0: S3 §3.4's step cap, the CFL bound at the band's cell for v_max = 20 m/s, 0.5 dx_b / 20 m/s, at L_b 4
    # (dx_b = 0.125 m / 2^4 = 7.8125 mm: 1.953e-4 s), rounded down (the user's ruling of 2026-10-07)
    dx_b = 0.125 / 2 ** a["fine_level"]
    assert dx_b == 0.0078125 and cp["h0"] <= 0.5 * dx_b / 20.0 and cp["h0"] == pytest.approx(0.5 * dx_b / 20.0, rel=2e-3)
    box = a["box"]
    assert box["domain_tiles"] == [4, 2, 2] and box["rho"] == 1.2 and box["band_cells"] == 2
    assert box["particles_per_cell"] == 4 and box["seed"] == ["band", "nozzle"] and box["ledger"] is True
    assert box["boundary"] == {"x-": "open", "x+": "open", "y-": "open", "y+": "open", "z-": "neumann", "z+": "open"}
    assert box["solids"] == [{"shape": "cylinder", "center": [0.6, 1.0, 1.0], "axis": [1.0, 0.0, 0.0], "radius": 0.02,
                              "length": 0.15, "outlet": {"speed": 12.0, "ramp": 0.1}, "intake": True, "dye": True}]
    assert 400 / a["dump_stride"] == 100


def test_stage_colliders(records, scenes):
    """S5 Task 1: after the right hand's keyframed collider the teaser and the shell-only throw carry three STATIC colliders,
    the left hand, the dryer's mesh and the table's top (hand_meta.json scene.static_colliders: no `motion`, thickness 0,
    the hand's friction); the free fall carries none; the arms are not colliders and the legs are not collided."""
    _, meta = records
    want = [{"name": "hand_left", "type": "tri", "file": "aero/hand_left.obj", "thickness": 0.0, "friction": 0.5},
            {"name": "dryer", "type": "tri", "file": "aero/dryer.obj", "thickness": 0.0, "friction": 0.5},
            {"name": "table", "type": "tri", "file": "aero/table_top.obj", "thickness": 0.0, "friction": 0.5}]
    for kind in ("teaser", "shell_only"):
        cs = scenes[kind]["colliders"]
        assert [c["name"] for c in cs] == ["hand_right", "hand_left", "dryer", "table"], kind
        assert cs[1:] == want, kind
        assert all(os.path.isfile(gts.asset_path(c["file"])) for c in cs)
    assert "colliders" not in scenes["freefall"]
    assert gts.static_colliders(meta) == want
    for n in ("arm_left", "arm_right", "leg"):
        assert not any(n in c["name"] for c in scenes["teaser"]["colliders"])
    # the table's top is where the right arm's IK assumed it, and the colliders' meshes are the baked ones
    top = max(gts.read_obj_vertices(gts.asset_path("aero/table_top.obj"))[:, 2])
    assert top == pytest.approx(meta["pedestal"]["top_z_m"], abs=1e-6)
    assert len(gts.read_obj_vertices(gts.asset_path("aero/dryer.obj"))) == 264


def test_static_colliders_are_refused_without_the_bake(records):
    plane, meta = records
    bad = copy.deepcopy(meta)
    del bad["scene"]["static_colliders"]
    with pytest.raises(gts.SceneError, match="static_colliders"):
        gts.build_scene("teaser", plane, bad)
    with pytest.raises(gts.SceneError, match="static_colliders"):
        gts.build_scene("shell_only", plane, bad)
    gts.build_scene("freefall", plane, bad)                   # the free fall has no colliders: it does not need them


def test_check_prints_the_viewers_arguments_and_writes_nothing(tmp_path, capsys, records):
    """--check builds and checks the scenes, writes nothing, and prints what draws the stage in aero_view: both arms' keyed
    meshes, the table's four legs as boxes (drawn only), the floor; the colliders come from the run, and the arguments a run
    without them would need (the left hand, the dryer, the table's top) are printed apart."""
    _, meta = records
    assert gts.main(["--check", "--out-dir", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert list(tmp_path.iterdir()) == []
    for k in KINDS:
        assert f"checked {gts.OUTPUTS[k]}" in out
    lines = out.splitlines()
    give = next(l for l in lines if l.startswith("aero_view <run_dir>"))
    assert give.count("--extra-mesh") == 2 and give.count("--box") == 4 and give.endswith("--plane z=0.0625")
    assert "aero/arm_right.obj:aero/arm_right_kf.npy:50" in give and "aero/arm_left.obj:aero/arm_left_kf.npy:50" in give
    for leg in meta["table"]["legs_m"]:                        # each leg, as the viewer's xmin,ymin,zmin,xmax,ymax,zmax
        assert "%s,%s,%s,%s,%s,%s" % tuple(f"{float(v):.6g}" for v in leg[0] + leg[1]) in give
    drawn = next(l for l in lines if "drawn from the run's colliders" in l)
    assert all(n in drawn for n in ("hand_right", "hand_left", "dryer", "table"))
    extra = next(l for l in lines if "needs also" in l)
    assert "aero/hand_left.obj:aero/hand_left_kf.npy:50" in extra and "aero/dryer.obj:aero/dryer_kf.npy:50" in extra
    assert "--box 0.3,0.3,0.3863,1.7,1.7,0.4063" in extra      # the table's top
    # one scene only: --no-air checks the shell-only throw alone
    assert gts.main(["--check", "--no-air"]) == 0
    out = capsys.readouterr().out
    assert out.count("checked ") == 1 and "teaser_shell_only.json" in out


def test_shell_only_is_the_teaser_without_air(scenes):
    """The shell-only throw is the teaser without `air`, `coupling` and the plane body's `air_triangles` (S4 Task 7),
    stepped at 2.5 ms (Task 4 fix round 5): 800 frames, the keys' substeps doubled to keep their rates; and with its own
    validated contact.K_min 6 and linear_solver.rel_tol 1e-8 (the teaser's are 2 and 1e-4: the user's ruling of
    2026-10-07)."""
    t, s = copy.deepcopy(scenes["teaser"]), copy.deepcopy(scenes["shell_only"])
    for x in (t, s):
        x.pop("_comment")
        x["simulation"].pop("output_dir")
    assert "air" not in s and "coupling" not in s and "air_triangles" not in s["bodies"][0]
    t.pop("air"), t.pop("coupling"), t["bodies"][0].pop("air_triangles")
    assert (s["contact"]["K_min"], s["linear_solver"]["rel_tol"]) == (6, 1e-8)
    assert (t["contact"]["K_min"], t["linear_solver"]["rel_tol"]) == (2, 1e-4)
    s["contact"]["K_min"], s["linear_solver"]["rel_tol"] = 2, 1e-4
    assert (s["simulation"]["dt"], s["simulation"]["frames"]) == (0.0025, 800)
    assert (t["simulation"]["dt"], t["simulation"]["frames"]) == (0.005, 400)
    sm, hm = s["bodies"][0]["dirichlet"][0]["motion"], s["colliders"][0]["motion"]
    tm, thm = t["bodies"][0]["dirichlet"][0]["motion"], t["colliders"][0]["motion"]
    assert (sm["substeps"], hm["substeps"]) == (2, 8) and (tm["substeps"], thm["substeps"]) == (1, 4)
    s["simulation"].update(dt=0.005, frames=400)
    sm["substeps"], hm["substeps"] = 1, 4
    assert t == s


def test_the_keys_keep_their_rates(records, scenes):
    """Every scene's keyframe motions play the bake's keys at their own rates (the strip's 200 Hz, the hand's 50 Hz):
    dt x substeps is the key interval hand_meta.json records; the free fall has no keys and steps at 5 ms."""
    _, meta = records
    for kind in ("teaser", "shell_only"):
        sc = scenes[kind]
        dt = sc["simulation"]["dt"]
        assert dt * sc["bodies"][0]["dirichlet"][0]["motion"]["substeps"] == pytest.approx(meta["strip"]["keyframe_dt_s"])
        assert dt * sc["colliders"][0]["motion"]["substeps"] == pytest.approx(meta["hand"]["keyframe_dt_s"])
        assert dt * sc["simulation"]["frames"] == pytest.approx(2.0)
    assert scenes["freefall"]["simulation"]["dt"] == 0.005 and scenes["freefall"]["simulation"]["frames"] == 100
    assert gts.key_substeps(0.02, 0.0025, "x") == 8 and gts.key_substeps(0.005, 0.0025, "x") == 2
    assert gts.key_substeps(0.005, 0.005, "x") == 1
    with pytest.raises(gts.SceneError, match="does not divide"):
        gts.key_substeps(0.005, 0.004, "the strip")
    with pytest.raises(gts.SceneError, match="does not divide"):
        gts.key_substeps(0.005, 0.01, "the strip")


def test_the_dt_option(tmp_path, scenes, capsys):
    """--dt sets the shell-only throw's step: at 5 ms it is fix round 4's scene (400 frames, substeps 1 and 4); a dt
    that does not divide the keys' interval or the run is refused with nothing written; --dt with another scene is a
    usage error."""
    assert gts.main(["--no-air", "--dt", "0.005", "--out-dir", str(tmp_path / "a")]) == 0
    with open(tmp_path / "a" / "teaser_shell_only.json") as f:
        sc = json.load(f)
    assert (sc["simulation"]["dt"], sc["simulation"]["frames"]) == (0.005, 400)
    assert sc["bodies"][0]["dirichlet"][0]["motion"]["substeps"] == 1 and sc["colliders"][0]["motion"]["substeps"] == 4
    s = copy.deepcopy(scenes["shell_only"])
    for x in (s, sc):
        x.pop("_comment")
    s["simulation"].update(dt=0.005, frames=400)
    s["bodies"][0]["dirichlet"][0]["motion"]["substeps"], s["colliders"][0]["motion"]["substeps"] = 1, 4
    assert sc == s
    for dt, says in (("0.004", "key interval"), ("0.003", "2 s run")):
        assert gts.main(["--no-air", "--dt", dt, "--out-dir", str(tmp_path / dt)]) == 2
        err = capsys.readouterr().err
        assert "REFUSED" in err and says in err and not (tmp_path / dt).exists()
    with pytest.raises(SystemExit):
        gts.main(["--freefall", "--dt", "0.0025", "--out-dir", str(tmp_path / "ff")])
    with pytest.raises(gts.SceneError, match="steps at"):
        gts.build_scene("teaser", *gts.load_records(), dt=0.0025)


def test_fine_level_and_flowmap_stride_are_arguments(tmp_path, scenes):
    assert gts.main(["--fine-level", "6", "--flowmap-stride", "5", "--out-dir", str(tmp_path)]) == 0
    with open(tmp_path / "teaser.json") as f:
        sc = json.load(f)
    assert sc["air"]["scene"]["fine_level"] == 6 and sc["air"]["scene"]["flowmap_stride"] == 5
    # the default h0 follows the fine level (S3 §3.4's cap at L_b 6, rounded down: 4.88e-5 s); the comment states it
    assert sc["coupling"]["h0"] == 4.88e-5
    assert "The air at fine_level 6, coupling.h0 4.88e-05 s" in sc["_comment"]
    sc["air"]["scene"]["fine_level"], sc["air"]["scene"]["flowmap_stride"], sc["coupling"]["h0"] = 4, 1, 1.95e-4
    sc["_comment"] = sc["_comment"].replace("fine_level 6, coupling.h0 4.88e-05 s", "fine_level 4, coupling.h0 0.000195 s")
    assert sc == scenes["teaser"]


def test_the_default_h0_follows_the_fine_level(tmp_path):
    """S3 §3.4's step cap at the band's cells, 0.5 dx_b / 20 m/s with dx_b = 0.125 m / 2^L, rounded down to three
    significant digits (Task 5 review M7): 1.95e-4 s at L_b 4, 9.76e-5 at 5, 4.88e-5 at 6, never above the cap; an explicit
    --h0 is taken as given."""
    for L, h0 in ((4, 1.95e-4), (5, 9.76e-5), (6, 4.88e-5)):
        assert gts.h0_rule(L) == h0 and h0 <= 0.5 * (0.125 / 2 ** L) / 20.0, L
    assert gts.TEASER_H0 == gts.h0_rule(gts.FINE_LEVEL) == 1.95e-4
    assert gts.main(["--fine-level", "5", "--out-dir", str(tmp_path / "a")]) == 0
    with open(tmp_path / "a" / "teaser.json") as f:
        assert json.load(f)["coupling"]["h0"] == 9.76e-5
    assert gts.main(["--fine-level", "5", "--h0", "1e-4", "--out-dir", str(tmp_path / "b")]) == 0
    with open(tmp_path / "b" / "teaser.json") as f:
        assert json.load(f)["coupling"]["h0"] == 1e-4


def test_the_teaser_options(tmp_path, scenes, capsys):
    """--k-min, --h0 and --rel-tol set the teaser's contact.K_min, coupling.h0 and linear_solver.rel_tol (defaults 2,
    1.95e-4 s and 1e-4, with fine_level 4: the user's ruling of 2026-10-07) and nothing else; with --all they change the
    teaser only (the shell-only and free-fall scenes keep K_min 6 and rel_tol 1e-8, byte for byte); with --no-air or
    --freefall they are usage errors; a value out of range is refused, nothing written."""
    assert (gts.TEASER_K_MIN, gts.TEASER_H0, gts.TEASER_REL_TOL, gts.FINE_LEVEL) == (2, 1.95e-4, 1e-4, 4)
    assert gts.main(["--k-min", "6", "--h0", "4.9e-5", "--rel-tol", "1e-8", "--out-dir", str(tmp_path)]) == 0
    with open(tmp_path / "teaser.json") as f:
        sc = json.load(f)
    assert (sc["contact"]["K_min"], sc["coupling"]["h0"], sc["linear_solver"]["rel_tol"]) == (6, 4.9e-5, 1e-8)
    said = "The air at fine_level 4, coupling.h0 4.9e-05 s, contact.K_min 6, linear_solver.rel_tol 1e-08."
    assert said in sc["_comment"]
    assert "The air at fine_level 4, coupling.h0 0.000195 s, contact.K_min 2, linear_solver.rel_tol 0.0001." in \
        scenes["teaser"]["_comment"]
    sc["contact"]["K_min"], sc["coupling"]["h0"], sc["linear_solver"]["rel_tol"] = 2, 1.95e-4, 1e-4
    sc["_comment"] = sc["_comment"].replace(said, "The air at fine_level 4, coupling.h0 0.000195 s, contact.K_min 2, "
                                                  "linear_solver.rel_tol 0.0001.")
    assert sc == scenes["teaser"]
    for flag in (["--no-air"], ["--freefall"]):
        for opt in (["--k-min", "2"], ["--h0", "1e-4"], ["--rel-tol", "1e-4"]):
            with pytest.raises(SystemExit):
                gts.main([*flag, *opt, "--out-dir", str(tmp_path / "x")])
    assert not (tmp_path / "x").exists()
    out = tmp_path / "all"
    assert gts.main(["--all", "--k-min", "3", "--out-dir", str(out)]) == 0
    with open(out / "teaser.json") as f:
        assert json.load(f)["contact"]["K_min"] == 3
    for k in ("shell_only", "freefall"):
        with open(out / gts.OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k
    for opt, says in ((["--k-min", "0"], "K_min"), (["--h0", "0"], "h0"), (["--rel-tol", "1"], "rel_tol")):
        bad = tmp_path / "bad"
        assert gts.main([*opt, "--out-dir", str(bad)]) == 2
        err = capsys.readouterr().err
        assert "REFUSED" in err and says in err and not bad.exists()


# ------------------------------------------------------------------------------------------- the air's panels (S4 Tasks 7, 5)
SKIN = ("keel_right", "keel_left", "wing_right", "wing_left")    # round 2's (Task 7): the six flaps left out
DEFAULT = ("keel_right", "wing_right", "wing_left")              # round 3's: the six flaps and keel_left left out


def _span(plane, name):
    p = next(p for p in plane["panels"] if p["name"] == name)
    return range(p["first_triangle"], p["first_triangle"] + p["n_triangles"])


def test_air_panels_default(records, scenes):
    """The teaser couples the air to one keel layer and the wings (S4 Task 5 round 3): its plane body's air_triangles are
    the ranges of the panels keel_right, wing_right and wing_left of plane_a4.json, sorted and merged where they touch:
    4,158 of the 5,718 triangles, every one of the three panels' and none of keel_left's or the six flap panels'; the
    comment names them and gives rounds 1 and 2's reason. The scenes without air have no key."""
    plane, _ = records
    b = scenes["teaser"]["bodies"][0]
    assert b["air_triangles"] == [[0, 2367], [3435, 1791]]
    covered = set()
    for first, count in b["air_triangles"]:
        covered |= set(range(first, first + count))
    coupled = set()
    for name in DEFAULT:
        coupled |= set(_span(plane, name))
    assert covered == coupled and len(covered) == 4158 and plane["n_triangles"] == 5718
    left_out = [p["name"] for p in plane["panels"] if p["name"] not in DEFAULT]
    assert len(left_out) == 7 and [n for n in left_out if not n.startswith("flap_")] == ["keel_left"]
    assert not any(covered & set(_span(plane, n)) for n in left_out)
    assert tuple(gts.AIR_PANELS) == DEFAULT
    comment = scenes["teaser"]["_comment"]
    assert "keel_right, wing_right, wing_left only" in comment and "4158 of 5718 triangles" in comment
    assert REASON_KEEL in comment     # rounds 1 and 2's reason: the flaps and one keel layer are left out
    for kind in ("shell_only", "freefall"):
        assert "air_triangles" not in scenes[kind]["bodies"][0] and "air_triangles" not in scenes[kind]["_comment"]


def test_air_panels_all_writes_no_key(tmp_path, scenes):
    """--air-panels all: the air on every triangle, no air_triangles key and no sentence about it in the comment; the rest
    of the scene is the default's."""
    assert gts.main(["--air-panels", "all", "--out-dir", str(tmp_path)]) == 0
    with open(tmp_path / "teaser.json") as f:
        sc = json.load(f)
    assert "air_triangles" not in sc["bodies"][0] and "air_triangles" not in sc["_comment"]
    t = copy.deepcopy(scenes["teaser"])
    t["bodies"][0].pop("air_triangles")
    for x in (sc, t):
        x.pop("_comment")
    assert sc == t


def test_air_panels_other_choices(records):
    """Any choice of panels, in any order and with spaces: their ranges sorted, merged only where they touch."""
    sc = gts.build_scene("teaser", *records, air_panels="wing_left,keel_right")
    assert sc["bodies"][0]["air_triangles"] == [[0, 576], [3435, 1791]]
    sc = gts.build_scene("teaser", *records, air_panels="wing_right, keel_right , keel_left")
    assert sc["bodies"][0]["air_triangles"] == [[0, 2367], [2859, 576]]


REASON = ("ride in the shell but are no walls for the air: the wedge-shaped gaps between the flaps and the wings, under two "
          "cells at L_b 5, sealed the air between the layers into pockets in round 1 (S4 Task 7; doc/aero-s4-teaser.md "
          "sec. 3.2.4).")
REASON_KEEL = ("ride in the shell but are no walls for the air: the wedge-shaped gaps between the flaps and the wings "
               "(round 1) and the slot between the keel's two layers (round 2), 6 mm at most, under two cells at L_b 5, "
               "sealed the air into pockets; the air sees one keel layer (S4 Task 5; doc/aero-s4-teaser.md sec. 3.2.4 "
               "and 3.3).")
NEUTRAL = "ride in the shell but are no walls for the air (gen_teaser_scene.py --air-panels; S4 Task 7)."
COMMENT_CASES = {                                    # the panels named, their triangles, the sentence after the head
    "the flaps left out, another order": ("wing_left,wing_right,keel_left,keel_right", 4734, REASON),
    "the flaps and keel_left left out, another order": ("wing_left,keel_right,wing_right", 4158, REASON_KEEL),
    "the flaps and keel_right left out": ("keel_left,wing_right,wing_left", 4158, REASON_KEEL),
    "another choice": ("keel_right", 576, NEUTRAL),
}


@pytest.mark.parametrize("case", [*COMMENT_CASES, "every panel"])
def test_air_panels_comment(records, case):
    """The teaser's comment follows the choice: round 1's reason only when the panels left out are exactly the six flaps
    (in whatever order the skin is named); rounds 1 and 2's when they are the six flaps and one keel layer (either); a
    neutral sentence for any other choice, which lists the panels left out; and every panel named is 'all': no key and
    no sentence, the 'all' scene exactly."""
    plane, _ = records
    every = [p["name"] for p in plane["panels"]]
    flaps = [n for n in every if n.startswith("flap_")]
    if case == "every panel":
        sc = gts.build_scene("teaser", *records, air_panels=",".join(reversed(every)))
        assert "air_triangles" not in sc["bodies"][0] and "air_triangles" not in sc["_comment"]
        assert sc == gts.build_scene("teaser", *records, air_panels="all")
        return
    panels, count, sentence = COMMENT_CASES[case]
    comment = gts.build_scene("teaser", *records, air_panels=panels)["_comment"]
    named = ", ".join(panels.split(","))
    left_out = [n for n in every if n not in panels.split(",")]
    head = "The air couples to the plane's panels %s only (the body's air_triangles, %d of 5718 triangles); %s " % (
        named, count, ", ".join(left_out))
    assert head + sentence in comment
    if sentence == REASON:
        assert left_out == flaps
    elif sentence == REASON_KEEL:
        assert [n for n in left_out if n not in flaps] in (["keel_right"], ["keel_left"])
    else:
        assert "keel_left" in left_out and "wing_right" in left_out
        assert "wedge-shaped" not in comment and "slot" not in comment


@pytest.mark.parametrize("panels, says", [
    ("keel_right,wing_middle", "unknown panel 'wing_middle'"),
    ("", "unknown panel ''"),
    ("keel_right,wing_left,keel_right", "named twice"),
])
def test_air_panels_refused(tmp_path, capsys, panels, says):
    """An unknown panel (the known ones listed) or a panel named twice is refused, nothing written."""
    out = tmp_path / "out"
    assert gts.main(["--air-panels", panels, "--out-dir", str(out)]) == 2
    err = capsys.readouterr().err
    assert "REFUSED" in err and says in err and not out.exists()
    if "unknown" in says:
        plane, _ = gts.load_records()
        assert all(p["name"] in err for p in plane["panels"])


def test_air_panels_only_for_the_teaser(tmp_path):
    """--air-panels is the teaser's: a usage error with --no-air or --freefall; with --all it changes the teaser only."""
    for flag in (["--no-air"], ["--freefall"]):
        with pytest.raises(SystemExit):
            gts.main([*flag, "--air-panels", "all", "--out-dir", str(tmp_path / "x")])
    assert not (tmp_path / "x").exists()
    assert gts.main(["--all", "--air-panels", "keel_right", "--out-dir", str(tmp_path)]) == 0
    with open(tmp_path / "teaser.json") as f:
        assert json.load(f)["bodies"][0]["air_triangles"] == [[0, 576]]
    for k in ("shell_only", "freefall"):
        with open(tmp_path / gts.OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k


# ------------------------------------------------------------------------------------------- the schema mirror
@pytest.mark.parametrize("break_it, says", [
    (lambda s: s["bodies"][0].__setitem__("thicknes", 1e-4), "bodies[0].thicknes: unknown key"),
    (lambda s: s["bodies"][0]["dirichlet"][0].__setitem__("release_frame", 190), "cannot both be given"),
    (lambda s: s["bodies"][0]["dirichlet"][0]["motion"].update(start_frame=0, start_time=0.0),
     "'start_frame' and 'start_time' cannot both be given"),
    (lambda s: s["contact"].__setitem__("debug_check_penetration", True), "contact.debug_check_penetration"),
    (lambda s: s["coupling"].__setitem__("min_sweeps", 9), "min_sweeps"),
    (lambda s: s["air"]["scene"]["box"].__setitem__("sheets", []), "air.scene.box.sheets"),
    (lambda s: s["air"]["scene"]["box"].__setitem__("_comment", "x"), "comment"),
    (lambda s: s["air"]["scene"]["box"]["solids"][0]["outlet"].__setitem__("sped", 1.0), "outlet.sped"),
    (lambda s: s["air"]["scene"]["box"].__setitem__("refine", {}), "'seed' and 'refine'"),
])
def test_check_keys_refuses(scenes, break_it, says):
    sc = copy.deepcopy(scenes["teaser"])
    gts.check_keys(sc)
    break_it(sc)
    with pytest.raises(gts.SceneError) as e:
        gts.check_keys(sc)
    if says:
        assert says in str(e.value)


def test_check_keys_takes_comment_keys_in_the_shell(scenes):
    sc = copy.deepcopy(scenes["teaser"])
    sc["bodies"][0]["_note"] = "a comment"
    sc["contact"]["_note"] = "a comment"
    gts.check_keys(sc)


@pytest.mark.parametrize("break_it, says", [
    (lambda s: s["simulation"].__setitem__("frames", 2000), "keys"),                 # the strip's 401 keys run out
    (lambda s: s["bodies"][0]["dirichlet"][0].__setitem__("select", [25, 24] + s["bodies"][0]["dirichlet"][0]
                                                                ["select"][2:]), "sorted"),
    (lambda s: s["bodies"][0]["dirichlet"][0].__setitem__("select", s["bodies"][0]["dirichlet"][0]["select"][:-1]),
     "held strip"),
    (lambda s: s["bodies"][0]["translation"].__setitem__(2, 0.797), "key 0"),
    (lambda s: s["colliders"][0].__setitem__("file", "aero/no_such.obj"), "does not exist"),
    (lambda s: s["bodies"][0].__setitem__("thickness", 1e-4), "bake's clearances"),     # round 1's offset
    (lambda s: s["contact"].__setitem__("d_hat", 2e-4), "d_hat"),                       # the card's d_hat
])
def test_check_assets_refuses(records, scenes, break_it, says):
    sc = copy.deepcopy(scenes["shell_only"])
    gts.check_assets(sc, *records)
    break_it(sc)
    with pytest.raises(gts.SceneError, match=says):
        gts.check_assets(sc, *records)


# ------------------------------------------------------------------------------- the glide throw's scenes (S5 Task 3)
GLIDE_KINDS = ("teaser", "shell_only")


@pytest.fixture(scope="module")
def glide_records():
    return gts.load_records(meta_path=os.path.join(gts.ASSET, gts.GLIDE_META))


@pytest.fixture(scope="module")
def glide_committed():
    out = {}
    for k in GLIDE_KINDS:
        with open(os.path.join(gts.CONFIG, gts.GLIDE_OUTPUTS[k])) as f:
            out[k] = f.read().replace("\r\n", "\n")
    return out


@pytest.fixture(scope="module")
def glide_scenes(glide_committed):
    return {k: json.loads(v) for k, v in glide_committed.items()}


@pytest.mark.parametrize("kind", GLIDE_KINDS)
def test_glide_scenes_are_the_generators(glide_records, glide_committed, kind):
    """The committed glide scenes are the generator's output for --glide (the clip plane, the glide record), text for text;
    they pass the same checks (strict keys, the files, the keys' coverage, the strip's key 0 on the placed rest strip, one
    floor) and the S4 scenes are what they were (the S4 tests above): the glide changes no S4 file."""
    sc = gts.build_scene(kind, *glide_records, fine_level=gts.LAUNCH_FINE_LEVEL, clip_grams=gts.CLIP_GRAMS, glide=True)
    assert gts.dumps(sc) == glide_committed[kind]
    gts.check_scene(json.loads(glide_committed[kind]), *glide_records)


def test_glide_scenes_numbers(glide_records, glide_scenes):
    """The staged coupled scene: the throw's release at 1.05 s, the glide throw's keys (2.4 s of them: 121 hand keys, 481
    strip keys), the S5 settings (L_b 5, coupling.h0 9.8e-5 s, K_min 2, rel_tol 1e-4, flowmap stride 1, the skin mask), the
    nose clip, the stage's colliders; the shell-only validation: 2 s of 1 ms steps (the strip moves 0.56 of a mesh edge per
    step at 2.8 m/s), the same without air."""
    plane, meta = glide_records
    for kind in GLIDE_KINDS:
        sc = glide_scenes[kind]
        body = sc["bodies"][0]
        d = body["dirichlet"][0]
        assert d["release_time"] == 1.05 and d["motion"]["file"] == "aero/plane_held_glide_kf.npy"
        assert sc["colliders"][0]["name"] == "hand_right" and sc["colliders"][0]["file"] == "aero/hand_right_glide.obj"
        assert sc["colliders"][0]["motion"]["file"] == "aero/hand_right_glide_kf.npy"
        assert [c["name"] for c in sc["colliders"]] == ["hand_right", "hand_left", "dryer", "table"]
        assert sc["colliders"][1:] == gts.static_colliders(meta)
        assert body["translation"] == [float(x) for x in meta["scene"]["plane_body"]["translation"]]
        ranges = body["mass_scale"]                                                # the nose clip, 1.94 g
        assert len(ranges) == 60 and all(r[2] == pytest.approx(8.55821, rel=1e-6) for r in ranges)
        assert sc["planes"] == [{"point": [0.0, 0.0, gts.FLOOR_Z], "normal": [0.0, 0.0, 1.0], "friction": gts.FLOOR_FRICTION}]
        assert sc["simulation"]["output_dir"] == "s5/teaser_glide" + ("" if kind == "teaser" else "_shell_only")
    sc = glide_scenes["teaser"]
    assert sc["simulation"]["dt"] == 0.005 and sc["simulation"]["frames"] == 480
    assert sc["bodies"][0]["dirichlet"][0]["motion"]["substeps"] == 1 and sc["colliders"][0]["motion"]["substeps"] == 4
    assert sc["air"]["scene"]["fine_level"] == 5 and sc["air"]["scene"]["flowmap_stride"] == 1
    assert sc["air"]["driver"]["last_frame"] == 480 and sc["air"]["scene"]["dump_stride"] == 4
    assert sc["coupling"]["h0"] == 9.8e-5 and sc["contact"]["K_min"] == 2 and sc["linear_solver"]["rel_tol"] == 1e-4
    assert sc["bodies"][0]["air_triangles"] == gts.air_triangle_ranges(plane, ",".join(gts.AIR_PANELS))
    assert sc["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2]                 # T4 widened it for the flight (GLIDE_DOMAIN_TILES)
    so = glide_scenes["shell_only"]
    assert so["simulation"]["dt"] == 0.001 == gts.GLIDE_SHELL_ONLY_DT and so["simulation"]["frames"] == 2000
    assert "air" not in so and "coupling" not in so and "air_triangles" not in so["bodies"][0]
    assert so["bodies"][0]["dirichlet"][0]["motion"]["substeps"] == 5 and so["colliders"][0]["motion"]["substeps"] == 20
    assert 2.8 * so["simulation"]["dt"] < 0.6 * 0.005                          # the strip moves under 0.6 of a mesh edge per step
    assert plane["held_strip"]["vertices"] == so["bodies"][0]["dirichlet"][0]["select"]


def test_glide_scenes_leave_the_s4_files_alone(tmp_path):
    """--glide writes teaser_glide*.json only; --all (S4's) still writes the three S4 scenes, byte for byte the committed."""
    assert gts.main(["--glide", "--all", "--out-dir", str(tmp_path)]) == 0
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(gts.GLIDE_OUTPUTS.values())
    for k in GLIDE_KINDS:
        with open(tmp_path / gts.GLIDE_OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.GLIDE_OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k


def test_glide_options(tmp_path, capsys):
    """--glide alone writes the staged coupled scene, with --no-air the shell-only one; --clip-mass 0 takes the clip off; it is
    refused with --freefall and --launch; --check prints the glide arm's keyed mesh for the viewer."""
    assert gts.main(["--glide", "--out-dir", str(tmp_path)]) == 0
    assert [p.name for p in tmp_path.iterdir()] == ["teaser_glide.json"]
    assert gts.main(["--glide", "--no-air", "--clip-mass", "0", "--out-dir", str(tmp_path)]) == 0
    with open(tmp_path / "teaser_glide_shell_only.json") as f:
        assert "mass_scale" not in json.load(f)["bodies"][0]
    capsys.readouterr()
    assert gts.main(["--glide", "--check"]) == 0
    out = capsys.readouterr().out
    assert "checked teaser_glide.json" in out and "checked teaser_glide_shell_only.json" in out
    assert "aero/arm_right_glide.obj:aero/arm_right_glide_kf.npy:50" in out and "arm_right.obj" not in out
    for flags in (["--glide", "--freefall"], ["--glide", "--launch"], ["--glide", "--launch-set"]):
        with pytest.raises(SystemExit):
            gts.main(flags)
    assert not (tmp_path / "plane_freefall.json").exists()


def test_glide_scenes_refuse_a_missing_throw(glide_records):
    plane, meta = glide_records
    with pytest.raises(gts.SceneError, match="unknown scene kind"):
        gts.build_scene("freefall", plane, meta, glide=True)
    bad = copy.deepcopy(meta)
    bad["scene"]["held_strip"]["motion"]["file"] = "plane_held_nothing_kf.npy"
    with pytest.raises(gts.SceneError, match="does not exist"):
        gts.build_scene("shell_only", plane, bad, glide=True)


# ------------------------------------------------------------------- the glide2 throw's scenes (S5 Task 4b)
@pytest.fixture(scope="module")
def glide2_records():
    return gts.load_records(meta_path=os.path.join(gts.ASSET, gts.GLIDE2_META))


@pytest.fixture(scope="module")
def glide2_committed():
    out = {}
    for k in GLIDE_KINDS:
        with open(os.path.join(gts.CONFIG, gts.GLIDE2_OUTPUTS[k])) as f:
            out[k] = f.read().replace("\r\n", "\n")
    return out


@pytest.fixture(scope="module")
def glide2_scenes(glide2_committed):
    return {k: json.loads(v) for k, v in glide2_committed.items()}


@pytest.mark.parametrize("kind", GLIDE_KINDS)
def test_glide2_scenes_are_the_generators(glide2_records, glide2_committed, kind):
    """The committed glide2 scenes are the generator's output for --glide2 (the clip plane, the glide2 record), text for text; they
    pass the same checks; the glide family is told apart by name (glide_family), True being the glide throw."""
    sc = gts.build_scene(kind, *glide2_records, fine_level=gts.LAUNCH_FINE_LEVEL, clip_grams=gts.CLIP_GRAMS, glide="glide2")
    assert gts.dumps(sc) == glide2_committed[kind]
    gts.check_scene(json.loads(glide2_committed[kind]), *glide2_records)
    assert gts.glide_family(True)[0] == gts.glide_family("glide")[0] == "glide" and gts.glide_family("glide2")[0] == "glide2"
    assert gts.glide_family("glide3")[0] == "glide3"
    assert gts.glide_family(False) is None and gts.glide_family(None) is None
    with pytest.raises(gts.SceneError, match="the glide throws are glide, glide2, glide3"):
        gts.glide_family("glide4")


def test_glide2_scenes_numbers(glide2_records, glide2_scenes, glide_scenes):
    """The second staged run's scenes are the glide round's with the glide2 files: the release at 1.05 s, the *_glide2 keys, the
    block as the fourth static collider (after the table's), the same settings, clip and 7 m box as the first staged run's (the
    differences between the two scene files are the file names, the output directories and the comment), the shell-only validation
    2 s of 1 ms steps."""
    plane, meta = glide2_records
    for kind in GLIDE_KINDS:
        sc, ref = glide2_scenes[kind], glide_scenes[kind]
        d = sc["bodies"][0]["dirichlet"][0]
        assert d["release_time"] == 1.05 and d["motion"]["file"] == "aero/plane_held_glide2_kf.npy"
        assert sc["colliders"][0]["name"] == "hand_right" and sc["colliders"][0]["file"] == "aero/hand_right_glide2.obj"
        assert sc["colliders"][0]["motion"]["file"] == "aero/hand_right_glide2_kf.npy"
        assert [c["name"] for c in sc["colliders"]] == ["hand_right", "hand_left", "dryer", "table", "block"]
        assert sc["colliders"][1:] == gts.static_colliders(meta)
        assert sc["colliders"][4] == {"name": "block", "type": "tri", "file": "aero/block_glide2.obj", "thickness": 0.0,
                                      "friction": sc["colliders"][3]["friction"]}
        assert sc["simulation"]["output_dir"] == "s5/teaser_glide2" + ("" if kind == "teaser" else "_shell_only")
        assert "The right arm's base stands on a block" in sc["_comment"] and "ALONG THE NOSE" in sc["_comment"]
        assert "(2.7893, 0, 0.2440) m/s" in sc["_comment"] and "0.25 m above the jet's axis" in sc["_comment"]
        # everything but those is the first staged run's, key by key
        for key in ("contact", "newton", "linear_solver", "materials", "planes", "logging", "coupling"):
            assert sc.get(key) == ref.get(key), key
        assert sc["simulation"]["dt"] == ref["simulation"]["dt"] and sc["simulation"]["frames"] == ref["simulation"]["frames"]
        assert sc["bodies"][0]["mass_scale"] == ref["bodies"][0]["mass_scale"]
        assert sc["bodies"][0]["translation"] == [float(x) for x in meta["scene"]["plane_body"]["translation"]]
    t, r = glide2_scenes["teaser"], glide_scenes["teaser"]
    air_t, air_r = copy.deepcopy(t["air"]), copy.deepcopy(r["air"])
    assert air_t["driver"].pop("output_base_dir") == "output/s5/teaser_glide2"
    assert air_r["driver"].pop("output_base_dir") == "output/s5/teaser_glide"
    assert air_t == air_r                                                         # the air section: the same, but for the output directory
    assert t["air"]["scene"]["box"] == r["air"]["scene"]["box"] and t["air"]["scene"]["fine_level"] == 5
    assert t["air"]["driver"]["last_frame"] == 480 and t["air"]["driver"]["output_base_dir"] == "output/s5/teaser_glide2"
    assert t["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2] and t["coupling"]["h0"] == 9.8e-5 and t["contact"]["K_min"] == 2
    assert t["bodies"][0]["air_triangles"] == r["bodies"][0]["air_triangles"]
    so = glide2_scenes["shell_only"]
    assert so["simulation"]["dt"] == 0.001 and so["simulation"]["frames"] == 2000 and "air" not in so and "coupling" not in so
    assert so["bodies"][0]["dirichlet"][0]["motion"]["substeps"] == 5 and so["colliders"][0]["motion"]["substeps"] == 20


def test_glide2_options_and_the_viewer_arguments(tmp_path, capsys):
    """--glide2 writes teaser_glide2*.json only (the glide scenes and S4's are not touched), refuses --glide with it and the launch
    and free-fall options, and --check names the block among the colliders the viewer draws from the run and prints its --box among
    the arguments a run without the colliders needs, with the glide2 arm's keyed mesh."""
    assert gts.main(["--glide2", "--all", "--out-dir", str(tmp_path)]) == 0
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(gts.GLIDE2_OUTPUTS.values())
    for k in GLIDE_KINDS:
        with open(tmp_path / gts.GLIDE2_OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.GLIDE2_OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k
    assert gts.main(["--glide2", "--no-air", "--out-dir", str(tmp_path / "x")]) == 0
    assert [p.name for p in (tmp_path / "x").iterdir()] == ["teaser_glide2_shell_only.json"]
    capsys.readouterr()
    assert gts.main(["--glide2", "--check"]) == 0
    out = capsys.readouterr().out
    assert "checked teaser_glide2.json: 5 colliders (hand_right, hand_left, dryer, table, block)" in out
    assert "checked teaser_glide2_shell_only.json" in out
    assert "aero/arm_right_glide2.obj:aero/arm_right_glide2_kf.npy:50" in out
    assert "drawn from the run's colliders, nothing to pass: hand_right, hand_left, dryer, table, block" in out
    assert "--box 1.15,0.52,0.4063,1.35,0.72,0.5563" in out and out.count("--box 1.15,0.52") == 1
    for flags in (["--glide", "--glide2"], ["--glide2", "--freefall"], ["--glide2", "--launch"], ["--glide2", "--launch-set"]):
        with pytest.raises(SystemExit):
            gts.main(flags)
    capsys.readouterr()
    assert gts.main(["--glide", "--check"]) == 0                                # the glide throw's viewer line has no block
    assert "1.15,0.52" not in capsys.readouterr().out


# ------------------------------------------------------------------- the glide3 throw's scenes (S5 Task 4c)
@pytest.fixture(scope="module")
def glide3_records():
    return gts.load_records(meta_path=os.path.join(gts.ASSET, gts.GLIDE3_META))


@pytest.fixture(scope="module")
def glide3_committed():
    out = {}
    for k in GLIDE_KINDS:
        with open(os.path.join(gts.CONFIG, gts.GLIDE3_OUTPUTS[k])) as f:
            out[k] = f.read().replace("\r\n", "\n")
    return out


@pytest.fixture(scope="module")
def glide3_scenes(glide3_committed):
    return {k: json.loads(v) for k, v in glide3_committed.items()}


@pytest.mark.parametrize("kind", GLIDE_KINDS)
def test_glide3_scenes_are_the_generators(glide3_records, glide3_committed, kind):
    """The committed glide3 scenes are the generator's output for --glide3 (the clip plane, the glide3 record, the glide3 family's own
    7 x 3 x 2 m box by default), text for text; they pass the same checks."""
    sc = gts.build_scene(kind, *glide3_records, fine_level=gts.LAUNCH_FINE_LEVEL, clip_grams=gts.CLIP_GRAMS, glide="glide3")
    assert gts.dumps(sc) == glide3_committed[kind]
    gts.check_scene(json.loads(glide3_committed[kind]), *glide3_records)


def test_glide3_scenes_numbers(glide3_records, glide3_scenes, glide2_scenes):
    """The third staged run's scenes are the second's with the glide3 files and the plane 0.5 m to the +y side: the release at 1.05 s,
    the *_glide3 keys, the block as the fourth static collider, the same settings, clip and colliders, the air box 7 x 3 x 2 m (the
    only change to the air section but for the output directory); the differences between the two scene files are the file names, the
    output directories, the plane's placement (y 1.5), the box and the comment; the shell-only validation 2 s of 1 ms steps."""
    plane, meta = glide3_records
    for kind in GLIDE_KINDS:
        sc, ref = glide3_scenes[kind], glide2_scenes[kind]
        d = sc["bodies"][0]["dirichlet"][0]
        assert d["release_time"] == 1.05 and d["motion"]["file"] == "aero/plane_held_glide3_kf.npy"
        assert sc["colliders"][0]["name"] == "hand_right" and sc["colliders"][0]["file"] == "aero/hand_right_glide3.obj"
        assert sc["colliders"][0]["motion"]["file"] == "aero/hand_right_glide3_kf.npy"
        assert [c["name"] for c in sc["colliders"]] == ["hand_right", "hand_left", "dryer", "table", "block"]
        assert sc["colliders"][1:] == gts.static_colliders(meta)
        assert sc["colliders"][4] == {"name": "block", "type": "tri", "file": "aero/block_glide3.obj", "thickness": 0.0,
                                      "friction": sc["colliders"][3]["friction"]}
        assert sc["simulation"]["output_dir"] == "s5/teaser_glide3" + ("" if kind == "teaser" else "_shell_only")
        assert "ALONG THE NOSE" in sc["_comment"] and "(2.7893, 0, 0.2440) m/s" in sc["_comment"]
        assert "from (1.35, 1.5, 1.25) m, 0.25 m above the jet's axis and 0.5 m beside it, on the +y side" in sc["_comment"]
        assert "The right arm's base stands on a block" in sc["_comment"] and "glide3 throw" in sc["_comment"]
        for key in ("contact", "newton", "linear_solver", "materials", "planes", "logging", "coupling"):
            assert sc.get(key) == ref.get(key), key
        assert sc["simulation"]["dt"] == ref["simulation"]["dt"] and sc["simulation"]["frames"] == ref["simulation"]["frames"]
        assert sc["bodies"][0]["mass_scale"] == ref["bodies"][0]["mass_scale"]
        tr, tr2 = sc["bodies"][0]["translation"], ref["bodies"][0]["translation"]            # the plane's placement at home: 0.5 m in y
        assert tr == [float(x) for x in meta["scene"]["plane_body"]["translation"]]
        assert tr[0] == tr2[0] and tr[2] == tr2[2] and tr[1] == pytest.approx(tr2[1] + 0.5, abs=1e-12)
    t, r = glide3_scenes["teaser"], glide2_scenes["teaser"]
    air_t, air_r = copy.deepcopy(t["air"]), copy.deepcopy(r["air"])
    assert air_t["driver"].pop("output_base_dir") == "output/s5/teaser_glide3"
    assert air_r["driver"].pop("output_base_dir") == "output/s5/teaser_glide2"
    assert air_t["scene"]["box"].pop("domain_tiles") == [7, 3, 2] and air_r["scene"]["box"].pop("domain_tiles") == [7, 2, 2]
    assert air_t == air_r                                                         # the air section: the same but for the box and the output
    assert t["air"]["scene"]["box"]["solids"] == r["air"]["scene"]["box"]["solids"]    # the dryer is where it was
    assert t["air"]["scene"]["fine_level"] == 5 and t["air"]["driver"]["last_frame"] == 480
    assert t["coupling"]["h0"] == 9.8e-5 and t["contact"]["K_min"] == 2
    assert t["bodies"][0]["air_triangles"] == r["bodies"][0]["air_triangles"]
    assert ("The air box is 7 x 3 x 2 m, not S4's 4 x 2 x 2 m (gen_teaser_scene.py --domain-tiles)" in t["_comment"]
            and "so the plane's nose must stay below x = 6.9297 m." in t["_comment"])
    so = glide3_scenes["shell_only"]
    assert so["simulation"]["dt"] == 0.001 and so["simulation"]["frames"] == 2000 and "air" not in so and "coupling" not in so
    assert so["bodies"][0]["dirichlet"][0]["motion"]["substeps"] == 5 and so["colliders"][0]["motion"]["substeps"] == 20


def test_glide_family_boxes(glide_scenes, glide2_scenes, glide3_scenes):
    """The glide family's default air box: 7 x 2 x 2 m for glide and glide2 (their committed scenes are what they were), 7 x 3 x 2 m
    for glide3 (the plane flies at y 1.5 and drifts +y: the open y+ side's limit for a vertex is y 1.930 m in a 2 m box, 0.43 m from the
    release, and 2.930 m in a 3 m box, 1.43 m from it; the run of Task 4c took the plane to y 2.452 m, 0.48 m inside the 3 m limit, and
    across the 2 m one at 2.055 s); --domain-tiles still sets any box."""
    assert gts.GLIDE3_DOMAIN_TILES == (7, 3, 2) and gts.GLIDE_DOMAIN_TILES == (7, 2, 2) and gts.DOMAIN_TILES == (4, 2, 2)
    assert gts.default_tiles(None) == gts.DOMAIN_TILES and gts.default_tiles(gts.glide_family(True)) == (7, 2, 2)
    assert gts.default_tiles(gts.glide_family("glide2")) == (7, 2, 2) and gts.default_tiles(gts.glide_family("glide3")) == (7, 3, 2)
    assert glide_scenes["teaser"]["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2]
    assert glide2_scenes["teaser"]["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2]
    assert glide3_scenes["teaser"]["air"]["scene"]["box"]["domain_tiles"] == [7, 3, 2]
    assert glide3_scenes["teaser"]["air"]["scene"]["box"]["boundary"]["y+"] == "open"
    margin = 0.125 / 2 ** gts.COARSE_LEVEL + gts.BAND_CELLS * 0.125 / 2 ** gts.LAUNCH_FINE_LEVEL        # the open layer and the band cells
    assert (3.0 - margin) - 1.5 == pytest.approx(1.43, abs=5e-3) and (2.0 - margin) - 1.5 == pytest.approx(0.43, abs=5e-3)


def test_glide3_options_and_the_viewer_arguments(tmp_path, capsys):
    """--glide3 writes teaser_glide3*.json only (the other glide scenes and S4's are not touched), refuses the other glide flags and
    the launch and free-fall options, --domain-tiles overrides its box, and --check names the block among the colliders the viewer
    draws from the run and prints its --box (x 1.15-1.35, y 1.02-1.22) with the glide3 arm's keyed mesh."""
    assert gts.main(["--glide3", "--all", "--out-dir", str(tmp_path)]) == 0
    assert sorted(p.name for p in tmp_path.iterdir()) == sorted(gts.GLIDE3_OUTPUTS.values())
    for k in GLIDE_KINDS:
        with open(tmp_path / gts.GLIDE3_OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.GLIDE3_OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k
    assert gts.main(["--glide3", "--no-air", "--out-dir", str(tmp_path / "x")]) == 0
    assert [p.name for p in (tmp_path / "x").iterdir()] == ["teaser_glide3_shell_only.json"]
    assert gts.main(["--glide3", "--domain-tiles", "7,2,2", "--out-dir", str(tmp_path / "y")]) == 0
    with open(tmp_path / "y" / "teaser_glide3.json") as f:
        assert json.load(f)["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2]
    assert gts.main(["--glide3", "--domain-tiles", "7,3,2", "--out-dir", str(tmp_path / "z")]) == 0
    with open(tmp_path / "z" / "teaser_glide3.json") as a, open(os.path.join(gts.CONFIG, "teaser_glide3.json")) as b:
        assert a.read() == b.read().replace("\r\n", "\n")                         # the default box written explicitly: the same bytes
    capsys.readouterr()
    assert gts.main(["--glide3", "--check"]) == 0
    out = capsys.readouterr().out
    assert "checked teaser_glide3.json: 5 colliders (hand_right, hand_left, dryer, table, block)" in out
    assert "checked teaser_glide3_shell_only.json" in out
    assert "aero/arm_right_glide3.obj:aero/arm_right_glide3_kf.npy:50" in out and "glide2" not in out
    assert "drawn from the run's colliders, nothing to pass: hand_right, hand_left, dryer, table, block" in out
    assert "--box 1.15,1.02,0.4063,1.35,1.22,0.5563" in out and out.count("--box 1.15,1.02") == 1
    for flags in (["--glide3", "--glide2"], ["--glide3", "--glide"], ["--glide3", "--freefall"], ["--glide3", "--launch"],
                  ["--glide3", "--launch-set"]):
        with pytest.raises(SystemExit):
            gts.main(flags)


# ------------------------------------------------------------------------------------------- the air box (S5 Task 4)
def _box_sentence_free(sc):
    """The scene with the air-box sentence taken out of its comment (what a box other than S4's adds)."""
    out = copy.deepcopy(sc)
    i = out["_comment"].find(" The air box is ")
    if i >= 0:
        j = out["_comment"].find(" so the plane's nose must stay below x = ", i)
        k = out["_comment"].find(" m.", j) + len(" m.")
        out["_comment"] = out["_comment"][:i] + out["_comment"][k:]
    return out


def test_domain_tiles_defaults(records, glide_records, scenes, glide_scenes):
    """S4's teaser and the launch scenes keep the 4 x 2 x 2 m box (and say nothing about it); the glide throw's staged scene is
    the 7 x 2 x 2 m box of the glide round (the controller's ruling after Task 3: a glide ratio of 3.85-4.3 from the release at
    x = 1.35 m lands near x 5.3-5.8 m, too close to a 6 m box's nose limit of 5.93 m; the 7 m box's is 6.93 m), with the sentence
    that says why; the shell-only scenes have no air."""
    assert gts.DOMAIN_TILES == (4, 2, 2) and gts.GLIDE_DOMAIN_TILES == (7, 2, 2)
    assert scenes["teaser"]["air"]["scene"]["box"]["domain_tiles"] == [4, 2, 2]
    assert "The air box is" not in scenes["teaser"]["_comment"]
    g = glide_scenes["teaser"]
    assert g["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2]
    assert ("The air box is 7 x 2 x 2 m, not S4's 4 x 2 x 2 m (gen_teaser_scene.py --domain-tiles)" in g["_comment"]
            and "one coarse cell (0.0625 m) inside x = 7 m with the band's 2 cells of L_b 5 (0.0078125 m) more, so the plane's nose "
                "must stay below x = 6.9297 m." in g["_comment"])
    assert "air" not in glide_scenes["shell_only"] and "The air box" not in glide_scenes["shell_only"]["_comment"]
    # the box is the only difference from the 4 m scene the glide round was first written as: the same scene with --domain-tiles 4,2,2
    plane, meta = glide_records
    narrow = gts.build_scene("teaser", plane, meta, fine_level=gts.LAUNCH_FINE_LEVEL, clip_grams=gts.CLIP_GRAMS, glide=True,
                             domain_tiles=(4, 2, 2))
    assert narrow["air"]["scene"]["box"]["domain_tiles"] == [4, 2, 2] and "The air box is" not in narrow["_comment"]
    wide = copy.deepcopy(narrow)
    wide["air"]["scene"]["box"]["domain_tiles"] = [7, 2, 2]
    assert _box_sentence_free(g) == wide


def test_domain_tiles_option(tmp_path, capsys, records, scenes):
    """--domain-tiles NX,NY,NZ sets the teaser's air box and nothing else but the comment's sentence: --glide with 7,2,2 writes the
    bytes of --glide alone (its default), 4,2,2 writes the 4 m scene, and S4's teaser with 5,2,2 is S4's teaser in a 5 m box;
    with --all it changes the teaser only (the other scenes are the committed ones, byte for byte)."""
    assert gts.main(["--glide", "--domain-tiles", "7,2,2", "--out-dir", str(tmp_path / "a")]) == 0
    assert gts.main(["--glide", "--out-dir", str(tmp_path / "b")]) == 0
    with open(tmp_path / "a" / "teaser_glide.json") as a, open(tmp_path / "b" / "teaser_glide.json") as b, \
            open(os.path.join(gts.CONFIG, "teaser_glide.json")) as c:
        text = a.read()
        assert text == b.read() == c.read().replace("\r\n", "\n")
    assert json.loads(text)["air"]["scene"]["box"]["domain_tiles"] == [7, 2, 2]
    assert gts.main(["--domain-tiles", "5,2,2", "--out-dir", str(tmp_path / "c")]) == 0
    with open(tmp_path / "c" / "teaser.json") as f:
        sc = json.load(f)
    assert sc["air"]["scene"]["box"]["domain_tiles"] == [5, 2, 2]
    assert ("with the band's 2 cells of L_b 4 (0.015625 m) more, so the plane's nose must stay below x = 4.9219 m." in sc["_comment"])
    other = copy.deepcopy(_box_sentence_free(sc))
    other["air"]["scene"]["box"]["domain_tiles"] = [4, 2, 2]
    assert other == scenes["teaser"]
    assert gts.main(["--all", "--domain-tiles", "6,3,2", "--out-dir", str(tmp_path / "d")]) == 0
    with open(tmp_path / "d" / "teaser.json") as f:
        assert json.load(f)["air"]["scene"]["box"]["domain_tiles"] == [6, 3, 2]
    for k in ("shell_only", "freefall"):
        with open(tmp_path / "d" / gts.OUTPUTS[k]) as a, open(os.path.join(gts.CONFIG, gts.OUTPUTS[k])) as b:
            assert a.read() == b.read().replace("\r\n", "\n"), k


@pytest.mark.parametrize("flags", [["--no-air"], ["--freefall"], ["--launch-set"]])
def test_domain_tiles_is_the_teasers(tmp_path, flags):
    """The scenes without air (--no-air, --freefall) and the launch set (E1-E3, the 4 m box) refuse --domain-tiles as a usage error;
    one --launch takes it (S5 E4: test_launch.py)."""
    with pytest.raises(SystemExit):
        gts.main([*flags, "--domain-tiles", "7,2,2", "--out-dir", str(tmp_path / "x")])
    assert not (tmp_path / "x").exists()


@pytest.mark.parametrize("text", ["7,2", "7,2,2,2", "a,b,c", "7;2;2", "7,2.5,2", ""])
def test_domain_tiles_malformed(tmp_path, text):
    with pytest.raises(SystemExit):
        gts.main(["--domain-tiles", text, "--out-dir", str(tmp_path / "x")])
    assert not (tmp_path / "x").exists()


@pytest.mark.parametrize("text", ["1,2,2", "7,1,2", "7,2,1", "0,2,2", "-4,2,2"])
def test_domain_tiles_out_of_range_is_refused(tmp_path, capsys, text):
    """Each count is an integer of at least 2 (the stage spans 0.3-1.7 m in x and y; the jet's axis is at y = z = 1 m): refused,
    nothing written."""
    out = tmp_path / "x"
    assert gts.main([f"--domain-tiles={text}", "--out-dir", str(out)]) == 2
    err = capsys.readouterr().err
    assert "REFUSED" in err and "domain_tiles" in err and "at least 2" in err
    assert not out.exists()


def test_domain_tiles_build_scene(records):
    plane, meta = records
    for bad in ((4, 2), (4, 2, 2, 2), (4.0, 2, 2), (4, 2, True), "422"):
        with pytest.raises(gts.SceneError, match="domain_tiles"):
            gts.air_section(gts.FINE_LEVEL, gts.FLOWMAP_STRIDE, "x", domain_tiles=bad)
    assert gts.air_section(gts.FINE_LEVEL, gts.FLOWMAP_STRIDE, "x", domain_tiles=[6, 2, 3])["scene"]["box"]["domain_tiles"] == [6, 2, 3]
    assert gts.air_section(gts.FINE_LEVEL, gts.FLOWMAP_STRIDE, "x")["scene"]["box"]["domain_tiles"] == [4, 2, 2]
    for kind in ("shell_only", "freefall"):
        with pytest.raises(gts.SceneError, match="has no air"):
            gts.build_scene(kind, plane, meta, domain_tiles=(7, 2, 2))
