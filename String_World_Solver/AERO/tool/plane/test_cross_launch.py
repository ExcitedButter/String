"""Tests of S8 phase 1's crossing scenes (tool/plane/gen_teaser_scene.py --cross-launch, --cross-set; doc/aero-s8-jet-cross.md sec. 1):
the key builder reproduces the staged glide3 scene's strip keys (so the scan's throw is the demo's); the five scenes and their key files
written to a temporary directory have the plan's numbers (the hold, the release point and velocity read from the keys, the heading, the box,
the dryer's speed, the frames, release_time, the strip, the clip, the output directories); the rotated keys are the unrotated keys rotated
about the hold's vertical; a second write is byte-identical; --check passes on them. The committed scenes of S4-S8 are still reproduced
byte for byte by test_gen_teaser_scene.py, test_launch.py, test_stage.py and test_jet_launch.py. No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_cross_launch.py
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
import gen_throw_motion as gtm  # noqa: E402

# tag: hold point, heading, dryer speed, hold extra, frames, release time, number of keys
TABLE = {"h100": ((1.00, 0.65, 1.00), 20.0, 12.0, 0.0, 480, 1.05, 231), "h103": ((1.00, 0.65, 1.03), 20.0, 12.0, 0.0, 480, 1.05, 231),
         "h106": ((1.00, 0.65, 1.06), 20.0, 12.0, 0.0, 480, 1.05, 231), "h109": ((1.00, 0.65, 1.09), 20.0, 12.0, 0.0, 480, 1.05, 231),
         "h100_u6": ((1.00, 0.65, 1.00), 20.0, 6.0, 0.6, 600, 1.65, 351)}


@pytest.fixture(scope="module")
def records():
    return gts.load_records()


@pytest.fixture(scope="module")
def written(tmp_path_factory):
    d = tmp_path_factory.mktemp("cross")
    assert gts.main(["--cross-set", "--out-dir", str(d), "--cross-key-dir", str(d / "keys")]) == 0
    return d


def load(d, tag):
    with open(os.path.join(str(d), f"cross_{tag}.json"), encoding="ascii", newline="") as f:
        return json.loads(f.read())


def keys_of(d, tag):
    return np.load(os.path.join(str(d), "keys", f"plane_held_cross_{tag}_kf.npy"))


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])


def test_the_set_is_the_plans_table():
    assert [(t, h, psi, u, ex) for t, h, psi, u, ex in gts.CROSS_SET] == [(t, v[0], v[1], v[2], v[3]) for t, v in TABLE.items()]
    assert gts.CROSS_DOMAIN_TILES == (7, 4, 2)


def test_the_construction_reproduces_the_staged_glide3_keys(records):
    """psi = 0, the glide3 hold and the GLIDE3 throw: the builder's keys are plane_held_glide3_kf.npy's (the demo's strip keys), and its
    body is teaser_glide3.json's. This is the proof that the scan's throw is the demo's."""
    plane, _ = records
    hold = (0.85, 1.5, 1.15)
    assert dataclass_equal(gts.cross_throw(hold, 0.0, gtm.GLIDE3), gtm.GLIDE3)       # replace(GLIDE3, hold_p=...) is a no-op there
    K, info = gts.cross_strip_keys(plane, hold, 0.0, 0.0, base=gtm.GLIDE3)
    staged = np.load(os.path.join(gts.ASSET, "plane_held_glide3_kf.npy"))
    assert staged.dtype == np.float64 and K.shape == (231, 37, 3) and staged.shape == (481, 37, 3)
    err = float(np.abs(K[:211] - staged[:211]).max())
    assert err < 1e-9, err
    err_all = float(np.abs(K - staged[:231]).max())            # the keys after the release too: the release state carried along release_v
    assert err_all < 1e-9, err_all
    rotation, translation = gts.cross_body_placement(info, 0.0)
    with open(os.path.join(gts.CONFIG, "teaser_glide3.json"), encoding="ascii", newline="") as f:
        body = json.loads(f.read())["bodies"][0]
    assert rotation == body["rotation"] == [0.0, 0.0, 0.0]
    assert np.abs(np.asarray(translation) - np.asarray(body["translation"])).max() < 1e-12


def dataclass_equal(a, b):
    import dataclasses
    return dataclasses.asdict(a) == dataclasses.asdict(b)


def test_the_extended_hold_shifts_everything_from_the_holds_end():
    th = gts.cross_throw((1.0, 0.65, 1.0), 0.6)
    ph = {n: (a, b) for n, a, b in th.phases}
    assert ph["reach"] == (0.0, 0.5) and ph["hold"] == pytest.approx((0.5, 1.3)) and ph["thrust"] == pytest.approx((1.3, 1.65))
    assert ph["release"] == pytest.approx((1.65, 1.65)) and ph["follow-through"] == pytest.approx((1.65, 1.7))
    assert th.t_release == pytest.approx(1.65) and th.t_end == pytest.approx(2.1) and th.hold_p == (1.0, 0.65, 1.0)
    assert gts.cross_throw((1.0, 0.65, 1.0), 0.0) == dataclass_replace_hold(gtm.GLIDE2, (1.0, 0.65, 1.0))


def dataclass_replace_hold(th, hold):
    import dataclasses
    return dataclasses.replace(th, hold_p=hold)


@pytest.mark.parametrize("tag", list(TABLE))
def test_the_scene_has_the_plans_numbers(written, records, tag):
    plane, _ = records
    hold, psi, speed, extra, frames, t_r, n_keys = TABLE[tag]
    sc = load(written, tag)
    b = sc["bodies"][0]
    assert sc["simulation"]["frames"] == frames and sc["simulation"]["dt"] == 0.005 and sc["simulation"]["output_dir"] == f"s8/cross/{tag}"
    assert sc["air"]["driver"]["output_base_dir"] == f"output/s8/cross/{tag}" and sc["air"]["driver"]["last_frame"] == frames
    assert sc["air"]["scene"]["box"]["domain_tiles"] == [7, 4, 2]
    outlet = sc["air"]["scene"]["box"]["solids"][0]["outlet"]
    assert outlet == {"speed": speed, "ramp": 0.1}
    assert sc["air"]["scene"]["dump_stride"] == 4 and sc["air"]["scene"]["fine_level"] == 5 and "colliders" not in sc
    assert b["rotation"] == [0.0, 0.0, psi] and b["initial_velocity"] == [0.0, 0.0, 0.0]
    assert b["mass_scale"] == gts.nose_clip(plane, 1.94)["ranges"]
    d = b["dirichlet"]
    assert len(d) == 1 and d[0]["select"] == plane["held_strip"]["vertices"] and len(d[0]["select"]) == 37
    assert d[0]["release_time"] == pytest.approx(t_r, abs=1e-12)
    assert d[0]["motion"] == {"type": "keyframes", "file": f"aero/plane_held_cross_{tag}_kf.npy", "substeps": 1}
    assert sc["planes"][0]["point"] == [0.0, 0.0, 0.0625]
    gts.check_domain_tiles(sc["air"]["scene"]["box"]["domain_tiles"])
    # the keys: float64 [K, 37, 3], K = round((t_r + 0.1) 200) + 1
    K = keys_of(written, tag)
    assert K.dtype == np.float64 and K.shape == (n_keys, 37, 3)
    # key 0 is the placed strip (the body's rotation and translation applied to the OBJ's vertices)
    V = gts.placed_vertices(gts.read_obj_vertices(gts.asset_path(b["file"])), b)
    assert np.abs(K[0] - V[d[0]["select"]]).max() < 1e-9
    # the release from the keys: the centroid less the grip offset (the strip's centroid is 1.27 mm under the pinch point in the plane's
    # frame, turned by the pitch and the heading) at H + 0.5 (cos psi, sin psi, 0) + (0, 0, 0.10); the velocity over the last key interval
    c = gts.cross_pinch()
    off = V0_strip(plane).mean(0) - c
    k_r = int(round(t_r * 200))
    pitch = math.radians(5.0)
    pinch = K[k_r].mean(0) - rz(psi) @ gtm.rot_y(-pitch) @ off
    ca, sa = math.cos(math.radians(psi)), math.sin(math.radians(psi))
    assert pinch == pytest.approx(np.asarray(hold) + np.array([0.5 * ca, 0.5 * sa, 0.10]), abs=1e-6)
    v = (K[k_r].mean(0) - K[k_r - 1].mean(0)) * 200.0
    want = np.array([2.7893 * ca, 2.7893 * sa, 0.2440])
    assert np.linalg.norm(v - want) < 0.01 * np.linalg.norm(want)
    assert np.linalg.norm(v - want) < 2e-3                          # in fact within the 4-digit rounding of the plan's numbers
    # after the release the keys carry the strip along the release velocity (a rigid translation at constant velocity, 0.1 s)
    vk = (K[k_r + 1:] - K[k_r:-1]) * 200.0
    assert np.abs(vk - vk[0]).max() < 1e-9 and np.linalg.norm(vk[0].mean(0) - v) < 0.05
    # the keys are a rigid motion of the strip
    iu = np.triu_indices(37, 1)
    D = np.stack([np.linalg.norm(k[iu[0]] - k[iu[1]], axis=1) for k in K])
    assert np.abs(D - D[0]).max() < 1e-9
    # the strip's rest shape sits in the plane's frame as the OBJ has it (the scene's body is the OBJ placed by the rotation and translation)
    assert np.abs(K[0] - (V0_strip(plane) @ gts.euler_xyz_matrix(b["rotation"]).T + np.asarray(b["translation"]))).max() < 1e-12


def V0_strip(plane):
    return gts.read_obj_vertices(gts.asset_path(gts.asset_ref(plane["obj"])))[plane["held_strip"]["vertices"]]


def test_the_rotated_keys_are_the_unrotated_keys_rotated_about_the_holds_vertical(written, records):
    plane, _ = records
    for tag, (hold, psi, speed, extra, frames, t_r, n_keys) in TABLE.items():
        K0, _ = gts.cross_strip_keys(plane, hold, 0.0, extra)
        H = np.asarray(hold)
        assert np.abs(keys_of(written, tag) - ((K0 - H) @ rz(psi).T + H)).max() < 1e-12
        # built independently of the heading: the unrotated keys of the same throw start 0.10 m under H at rest and end 0.5 m ahead in +x
        c0 = K0.mean(1)
        assert c0[0][2] < hold[2] and abs(c0[0][1] - hold[1]) < 1e-9
        # the heading leaves z alone, and the hold point is the axis of the turn: the hold-phase centroid stays on H's vertical
        k_h = int(round(0.6 * 200))
        assert K0.mean(1)[k_h][1] == pytest.approx(hold[1], abs=1e-12)


def test_the_body_places_the_strip_at_key_0(written, records):
    plane, _ = records
    c = gts.cross_pinch()
    assert c == pytest.approx([0.14888256, 0.0, 0.004], abs=1e-8)
    for tag, (hold, psi, *_rest) in TABLE.items():
        b = load(written, tag)["bodies"][0]
        home = np.asarray(hold) + np.array([0.0, 0.0, -0.10])
        want = home - rz(psi) @ c                                   # the brief's: home less R_z(psi) c (the home is on H's vertical)
        assert np.abs(np.asarray(b["translation"]) - want).max() < 1e-12


def test_a_second_write_is_byte_identical_and_check_passes(written, tmp_path, capsys):
    d2 = tmp_path / "again"
    assert gts.main(["--cross-set", "--out-dir", str(d2), "--cross-key-dir", str(d2 / "keys")]) == 0
    for tag in TABLE:
        for rel in (f"cross_{tag}.json", os.path.join("keys", f"plane_held_cross_{tag}_kf.npy")):
            with open(os.path.join(str(written), rel), "rb") as f1, open(os.path.join(str(d2), rel), "rb") as f2:
                assert f1.read() == f2.read(), rel
    capsys.readouterr()
    assert gts.main(["--check", "--out-dir", str(written), "--cross-key-dir", str(written / "keys")]) == 0
    out = capsys.readouterr().out
    for tag in TABLE:
        assert f"cross scene cross_{tag}.json is as the plan says" in out
    # a scene edited by hand is refused, and so is a key file that is not the generator's
    sc = (written / "cross_h103.json").read_text(encoding="ascii")
    (d2 / "cross_h103.json").write_text(sc.replace('"release_time": 1.05', '"release_time": 1.06'), encoding="ascii", newline="\n")
    assert gts.main(["--check", "--out-dir", str(d2), "--cross-key-dir", str(d2 / "keys")]) == 2
    (d2 / "cross_h103.json").write_text(sc, encoding="ascii", newline="\n")
    K = np.load(d2 / "keys" / "plane_held_cross_h103_kf.npy")
    K[100, 0, 0] += 1e-6
    np.save(d2 / "keys" / "plane_held_cross_h103_kf.npy", K)
    assert gts.main(["--check", "--out-dir", str(d2), "--cross-key-dir", str(d2 / "keys")]) == 2
    Kb = K.copy()
    Kb[100, 0, 0] += 1e-3                                           # no longer a rigid motion of the strip
    np.save(d2 / "keys" / "plane_held_cross_h103_kf.npy", Kb)
    assert gts.main(["--check", "--out-dir", str(d2), "--cross-key-dir", str(d2 / "keys")]) == 2


def test_one_scene_with_its_own_numbers(tmp_path, records):
    plane, meta = records
    d = tmp_path / "one"
    assert gts.main(["--cross-launch", "--cross-tag", "t1", "--cross-hold", "1.00,0.60,1.02", "--cross-heading", "15",
                     "--cross-dryer-speed", "9", "--cross-hold-extra", "0.2", "--out-dir", str(d), "--cross-key-dir", str(d)]) == 0
    sc = json.loads((d / "cross_t1.json").read_text(encoding="ascii"))
    assert sc["simulation"]["output_dir"] == "s8/cross/t1" and sc["simulation"]["frames"] == 520
    assert sc["bodies"][0]["rotation"] == [0.0, 0.0, 15.0] and sc["bodies"][0]["dirichlet"][0]["release_time"] == pytest.approx(1.25)
    assert sc["air"]["scene"]["box"]["solids"][0]["outlet"]["speed"] == 9.0
    gts.check_scene(sc, plane, meta, key_dir=str(d))
    assert np.load(d / "plane_held_cross_t1_kf.npy").shape == (271, 37, 3)
    # the options belong together
    for bad in (["--cross-launch"], ["--cross-hold", "1,2,3"], ["--cross-set", "--cross-launch", "--cross-tag", "x"],
                ["--cross-launch", "--cross-tag", "x y"], ["--cross-launch", "--cross-tag", "x", "--cross-hold", "1,2"],
                ["--cross-set", "--check"], ["--cross-set", "--jet-set"], ["--cross-launch", "--cross-tag", "x", "--cross-heading", "95"]):
        with pytest.raises(SystemExit):
            gts.main(bad + ["--out-dir", str(tmp_path / "never")])
    assert not (tmp_path / "never").exists()


def test_the_jet_launch_scenes_are_not_taken_for_crossing_scenes(records):
    plane, meta = records
    sc = gts.build_launch_scene(plane, meta, clip_grams=gts.CLIP_GRAMS, tag="p0", position=gts.JET_POINT, domain_tiles=gts.JET_DOMAIN_TILES,
                                jet=dict(pitch=0.0, hold_until=0.5))
    assert gts.is_jet_launch(sc) and not gts.is_cross(sc)
    crossing = json.loads(json.dumps(sc))
    crossing["bodies"][0]["dirichlet"][0]["motion"] = {"type": "keyframes", "file": "aero/x.npy", "substeps": 1}
    assert gts.is_cross(crossing) and not gts.is_jet_launch(crossing)
