"""Tests of S8 phase 3's rig (Task 8a; doc/aero-s8-jet-cross.md sec. 6, rulings R25-R27): the dryer mesh at 1.6 times its S5 scale
with its mouth on the outlet plane (tool/plane/gen_dryer.py --scale-factor 1.6 --mouth-at-outlet --tag rig: dryer_rig.obj, dryer_rig_kf.npy,
dryer_rig.json), the placement study's record (tool/plane/rig_placement_study.py: asset/aero/rig_placement_study.json), the rig throws
(gen_throw_motion.rig_throw and the committed throw_motion_rig_<tag>.npz with their reports), the left arm's pose at the rig's base
(dryer_arm_pose_rig.npz, dryer_arm_report_rig.json), the bakes (hand_meta_rig_<tag>.json and their files, hand_left_rig.*, arm_left_rig.*,
table_top_rig.obj) and the scenes (app/config/aero/teaser_rig_<tag>.json and _shell_only.json), on the committed files and recomputed
here (the IK is not run: no newton or warp, no GPU).

    uv run --project tool/plane python -m pytest tool/plane/test_rig_stage.py

S8's cleanup (Task 9, the owner's choice of the demo): the committed rig scene is rig_h100's (RIG_TAGS); the other holds' scenes, bakes
and throw reports were removed, their throws' motions kept as the left pose's inputs (RIG_FAMILY: the code's registry, the pose's four
right-arm paths and the study's record keep the four holds).

What is proved: THE PROOF of R27 - rig_h100's held keys until the release (the first 231 keys of plane_held_rig_h100_stage_kf.npy) equal
the committed hand-free plane_held_cross_h100_kf.npy to 1e-12 m; the two bases are 0.5334 m apart on one level with the same facing
(base_T's rotations equal); the dryer_rig
mesh's mouth is on the record's outlet plane (x = 0.675 + the jet's shift: 0.875 m at the ruled 0.20), its scale 1.6 times the committed dryer.json's, its axis on the cylinder's, its handle 1.6 times the
fitted one's; the scenes' form is R19's with the rig's set, their settings the hand-free crossing scene's (built here); the generators'
other modes still write their committed files (test_dryer.py, test_bake_hand.py and the scene tests keep those).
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
import gen_dryer  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
CONFIG = os.path.normpath(os.path.join(HERE, "..", "..", "app", "config", "aero"))
CENTRE, RADIUS, LENGTH = np.array([0.6, 1.0, 1.0]), 0.02, 0.15      # the air's dryer cylinder (the record's, R25)
OUTLET_X = 0.675
SCALE_FACTOR = 1.6
JET_SHIFT = 0.20                                                      # m: the rig's jet translated along its axis (R29 (a); R30)
RIG_CENTRE = CENTRE + [JET_SHIFT, 0.0, 0.0]
RIG_OUTLET_X = OUTLET_X + JET_SHIFT


def read_obj(path):
    V, F = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64)


def read_text(path):
    with open(path, encoding="ascii", newline="") as f:
        return f.read().replace("\r\n", "\n")


# ------------------------------------------------------------------------------------------- the dryer x1.6 (R25 (b))
@pytest.fixture(scope="module")
def dryer_rec():
    with open(os.path.join(ASSET, "dryer.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def rig_rec():
    with open(os.path.join(ASSET, "dryer_rig.json")) as f:
        return json.load(f)


@pytest.fixture(scope="module")
def rig_mesh():
    return read_obj(os.path.join(ASSET, "dryer_rig.obj"))


def test_the_rig_dryer_is_1p6_times_the_fitted_one_with_its_mouth_on_the_outlet_plane(dryer_rec, rig_rec, rig_mesh):
    """R25 (b) and R29 (a): the scale is 1.6 x the committed dryer.json's (1.6 x 0.8087 = 1.294 of the model), the nozzle's mouth (the
    mesh's farthest vertices along +x) is on the SHIFTED outlet plane x = 0.675 + 0.20 = 0.875 m, the barrel's axis is on the cylinder's
    (y = z = 1 m), the barrel reaches upstream past the shifted intake, and the mesh is the same model (the same faces, 1.6 times the
    fitted mesh about its anchor, then moved by the mouth)."""
    V, F = rig_mesh
    p = rig_rec["placement"]
    assert p["scale_factor"] == SCALE_FACTOR and p["fit_scale"] == dryer_rec["placement"]["scale"]
    assert p["scale"] == pytest.approx(SCALE_FACTOR * dryer_rec["placement"]["scale"], rel=1e-12)
    assert p["anchor"] == "mouth" and p["anchor_m"] == pytest.approx([RIG_OUTLET_X, 1.0, 1.0], abs=1e-12)
    assert V[:, 0].max() == pytest.approx(RIG_OUTLET_X, abs=1e-6)          # the mouth on the shifted outlet plane (float32 vertices)
    assert rig_rec["barrel"]["nozzle_tip_x_m"] == pytest.approx(RIG_OUTLET_X, abs=1e-12)
    assert rig_rec["barrel"]["nozzle_tip_inside_outlet_m"] == pytest.approx(0.0, abs=1e-12)
    r = np.hypot(V[:, 1] - CENTRE[1], V[:, 2] - CENTRE[2])
    B = V[r <= rig_rec["barrel"]["radial_limit_m"]]
    lo, hi = B.min(0), B.max(0)
    assert abs((lo[1] + hi[1]) / 2 - CENTRE[1]) < 1e-3 and abs((lo[2] + hi[2]) / 2 - CENTRE[2]) < 1e-3     # the axis on the cylinder's
    assert max(abs(v) for v in p["axis_offset_m"]) < 1e-3
    assert hi[0] - lo[0] == pytest.approx(SCALE_FACTOR * dryer_rec["placement"]["barrel_axial_length_model_m"] * dryer_rec["placement"]["scale"], abs=1e-5)
    assert lo[0] == pytest.approx(p["barrel_upstream_end_x_m"], abs=1e-6) and lo[0] < RIG_CENTRE[0] - LENGTH / 2   # past the shifted intake
    assert p["barrel_radius_m"] == pytest.approx(SCALE_FACTOR * dryer_rec["placement"]["barrel_radius_model_m"] * dryer_rec["placement"]["scale"], abs=1e-4)
    assert 0.036 < p["barrel_radius_m"] < 0.039                          # 7.5 cm across
    ac = rig_rec["air_cylinder"]                                           # the jet: the record's cylinder 0.20 m downstream (R29 (a))
    assert ac["jet_shift_m"] == JET_SHIFT and ac["center_m"] == pytest.approx(RIG_CENTRE, abs=1e-12) and ac["axis"] == [1.0, 0.0, 0.0]
    assert ac["outlet_x_m"] == pytest.approx(RIG_OUTLET_X, abs=1e-12) and ac["intake_x_m"] == pytest.approx(RIG_OUTLET_X - LENGTH, abs=1e-12)
    assert (ac["radius_m"], ac["length_m"]) == (dryer_rec["air_cylinder"]["radius_m"], dryer_rec["air_cylinder"]["length_m"]) == (RADIUS, LENGTH)
    # the same model: the fitted mesh scaled by 1.6 about its own anchor (the model's (0, 0.029, z_mid)) then moved so the mouth lands
    V0, F0 = read_obj(os.path.join(ASSET, "dryer.obj"))
    assert np.array_equal(F, F0)
    c0 = np.array(dryer_rec["placement"]["centre_m"])
    X = c0 + SCALE_FACTOR * (V0 - c0)                                     # 1.6 x about the cylinder's centre
    X = X + (np.array([RIG_OUTLET_X, 1.0, 1.0]) - np.array([X[:, 0].max(), 1.0, 1.0]))     # the mouth onto the shifted outlet plane
    assert np.abs(V - X).max() < 2e-6                                     # float32 vertices twice
    assert rig_rec["tag"] == "rig" and rig_rec["mesh"]["obj"] == "dryer_rig.obj" and rig_rec["mesh"]["keyframes"] == "dryer_rig_kf.npy"


def test_the_rig_dryers_handle_is_the_fitted_handle_1p6_times(dryer_rec, rig_rec):
    """The handle's fit at the new size: the same rule (HANDLE_FROM_MODEL scaled), the same direction, 1.6 times the span and the radii,
    the axis point 1.6 times as far below the barrel's axis."""
    h0, h1 = dryer_rec["handle"], rig_rec["handle"]
    np.testing.assert_allclose(h1["axis_dir"], h0["axis_dir"], atol=1e-9)
    assert h1["angle_from_nozzle_deg"] == pytest.approx(h0["angle_from_nozzle_deg"], abs=1e-9)
    assert h1["t_max_m"] - h1["t_min_m"] == pytest.approx(SCALE_FACTOR * (h0["t_max_m"] - h0["t_min_m"]), rel=1e-6)
    assert CENTRE[2] - h1["axis_point_m"][2] == pytest.approx(SCALE_FACTOR * (CENTRE[2] - h0["axis_point_m"][2]), rel=1e-6)
    assert abs(h1["axis_point_m"][1] - 1.0) < 1e-3
    assert h1["axis_point_m"][0] - RIG_OUTLET_X == pytest.approx(SCALE_FACTOR * (h0["axis_point_m"][0] - 0.6715478215707941), abs=2e-4)
    assert max(p["radius_m"] for p in h1["radius_profile"]) == pytest.approx(SCALE_FACTOR * max(p["radius_m"] for p in h0["radius_profile"]), rel=0.1)
    assert "0.0453 m scaled" in h1["rule"]


def test_the_rig_dryer_rerun_reproduces_the_committed_files(tmp_path, rig_rec, rig_mesh):
    """gen_dryer.py --scale-factor 1.6 --mouth-at-outlet --tag rig writes the committed dryer_rig.obj, dryer_rig_kf.npy and dryer_rig.json
    (the mesh and the key exactly; the record's floats to 1e-9, the handle's SVD may move a last bit between machines)."""
    assert gen_dryer.main(["--scale-factor", "1.6", "--mouth-at-outlet", "--tag", "rig", "--jet-shift", "0.20", "--out", str(tmp_path)]) == 0
    assert sorted(os.listdir(tmp_path)) == ["dryer_rig.json", "dryer_rig.obj", "dryer_rig_kf.npy"]
    V, F = read_obj(str(tmp_path / "dryer_rig.obj"))
    V0, F0 = rig_mesh
    assert np.array_equal(F, F0) and np.array_equal(V, V0)
    assert np.array_equal(np.load(tmp_path / "dryer_rig_kf.npy"), np.load(os.path.join(ASSET, "dryer_rig_kf.npy")))
    with open(tmp_path / "dryer_rig.json") as f:
        new = json.load(f)

    def close(a, b, where=""):
        if isinstance(a, dict):
            assert isinstance(b, dict) and set(a) == set(b), where
            for k in a:
                close(a[k], b[k], where + "." + k)
        elif isinstance(a, list):
            assert isinstance(b, list) and len(a) == len(b), where
            for i, (x, y) in enumerate(zip(a, b)):
                close(x, y, where + "[%d]" % i)
        elif isinstance(a, float):
            assert a == pytest.approx(b, abs=1e-9), where
        else:
            assert a == b, where

    for d in (new, rig_rec):
        d["conversion"].pop("tool")
    close(new, rig_rec)
    with open(os.path.join(ASSET, "dryer_rig.obj")) as f:
        head = f.readline()
    assert "1.6 times the S5 scale" in head and "S8 Task 8a" in head and "CC0" in head


def test_the_rig_dryer_options_hold_together(tmp_path):
    """--scale-factor and --mouth-at-outlet need --tag (dryer.* stays the fitted dryer); nothing is written on a refusal."""
    for bad in (["--scale-factor", "1.6"], ["--mouth-at-outlet"], ["--tag", "no tag"], ["--scale-factor", "50", "--tag", "x"],
                ["--jet-shift", "0.3"], ["--jet-shift", "-1", "--tag", "x"]):
        with pytest.raises(SystemExit):
            gen_dryer.main(bad + ["--out", str(tmp_path)])
    assert list(tmp_path.iterdir()) == []
    assert gen_dryer.names_of(None) == dict(obj="dryer.obj", keyframes="dryer_kf.npy", record="dryer.json")
    assert gen_dryer.names_of("rig") == dict(obj="dryer_rig.obj", keyframes="dryer_rig_kf.npy", record="dryer_rig.json")


def test_the_fitted_dryer_is_untouched_by_the_rig_mode():
    """build() with the defaults is the committed dryer.* (the mesh and the key exactly; test_dryer.py's rerun test covers the record)."""
    X, F, rec = gen_dryer.build()
    V0, F0 = read_obj(os.path.join(ASSET, "dryer.obj"))
    assert np.array_equal(F, F0) and np.array_equal(X.astype(np.float64), V0)
    assert "scale_factor" not in rec["placement"] and "tag" not in rec and rec["mesh"]["obj"] == "dryer.obj"


# ------------------------------------------------------------------------------------------- the rig scene family (R27)
def test_the_rig_family_is_registered_and_the_options_hold_together(tmp_path):
    """gen_teaser_scene: the families rig_h093, rig_h097, rig_h100 with their scene files, records, the crossing scenes' box and the
    outputs s8/rig/<tag>; --rig-stage needs one of the three tags; the rig options stand alone, as the staged crossing ones; the other
    families are what they were."""
    import gen_teaser_scene as gts
    for t in ("h093", "h097", "h100", "h106"):
        fam = gts.glide_family(f"rig_{t}")
        assert fam == (f"rig_{t}", {"teaser": f"teaser_rig_{t}.json", "shell_only": f"teaser_rig_{t}_shell_only.json"}, f"hand_meta_rig_{t}.json")
        assert gts.default_tiles(fam) == gts.CROSS_DOMAIN_TILES == (7, 4, 2) and gts.rig_stage_tag(fam) == t and gts.cross_stage_tag(fam) is None
    assert gts.RIG_STAGE_TAGS == ("h093", "h097", "h100", "h106") and gts.RIG_Z_H == {"h093": 0.93, "h097": 0.97, "h100": 1.00, "h106": 1.06}
    assert gts.RIG_DZ == {"h093": -0.07, "h097": -0.03, "h100": 0.0, "h106": 0.0} and gts.RIG_HAND_FREE == "plane_held_cross_h100_kf.npy"
    assert gts.RIG_PROOF == {"h093": ("plane_held_cross_h100_kf.npy", -0.07), "h097": ("plane_held_cross_h100_kf.npy", -0.03),
                             "h100": ("plane_held_cross_h100_kf.npy", 0.0), "h106": ("plane_held_cross_h106_kf.npy", 0.0)}   # R29 (e)
    assert gts.RIG_LEFT_FILES == dict(hand_left="hand_left_rig.obj", dryer="dryer_rig.obj", table="table_top_rig.obj")
    assert gts.RIG_PAIR_SPACING == 0.5334
    assert gts.rig_stage_tag(gts.glide_family("cross_h103")) is None and gts.rig_stage_tag(gts.glide_family("glide3")) is None
    assert gts.is_rig_stage({"simulation": {"output_dir": "s8/rig/h093"}}) and not gts.is_rig_stage({"simulation": {"output_dir": "s8/stage/h093"}})
    assert not gts.is_cross_stage({"simulation": {"output_dir": "s8/rig/h093_shell_only"}})
    with pytest.raises(gts.SceneError):
        gts.glide_family("rig_h103")
    never = tmp_path / "never"
    for bad in (["--rig-stage"], ["--rig-stage", "--cross-tag", "h103"], ["--rig-stage", "--cross-tag", "h093", "--rig-stage-set"],
                ["--rig-stage-set", "--cross-tag", "h093"], ["--rig-stage", "--cross-tag", "h093", "--domain-tiles", "7,4,2"],
                ["--rig-stage-set", "--glide3"], ["--rig-stage-set", "--all"], ["--rig-stage-set", "--no-air"],
                ["--rig-stage-set", "--fine-level", "5"], ["--rig-stage-set", "--clip-mass", "1.94"], ["--rig-stage-set", "--dt", "0.001"],
                ["--rig-stage-set", "--cross-set"], ["--rig-stage", "--cross-tag", "h093", "--cross-hold", "1,0.65,0.93"],
                ["--rig-stage-set", "--cross-stage-set"], ["--rig-stage", "--cross-tag", "h093", "--cross-stage", "--cross-tag", "h100"],
                ["--rig-stage-set", "--launch"]):
        with pytest.raises(SystemExit):
            gts.main(bad + ["--out-dir", str(never)])
    assert not never.exists()


def test_the_rig_throws_are_the_crossing_record_from_the_rigs_base():
    """gen_throw_motion.rig_throw: the crossing throw's record (cross_throw: the hold (1, 0.65, z_H), the heading 20, the grip, the
    keep-out 0.10) with the base, the yaw and the block given, the names rig_<tag>; the committed throws' table is what it was."""
    import dataclasses
    import gen_throw_motion as gtm
    th = gtm.rig_throw("h093", 0.93, (1.5, 0.4, 0.4), 90.0, jet_x_shift=0.0)
    c = gtm.cross_throw("h093", 0.93)
    diff = {k for k in dataclasses.asdict(c) if getattr(c, k) != getattr(th, k)}
    assert diff == {"name", "base", "yaw_deg", "block_h", "motion_file", "report_file"}
    assert th.name == "rig_h093" and th.base == (1.5, 0.4, 0.4) and th.yaw_deg == 90.0 and th.block_h == 0.0        # on the table (R31)
    assert th.hold_p == (1.0, 0.65, 0.93) and th.heading_deg == 20.0 and th.jet_keep_out == 0.10 and th.grip == "throw_motion.npz"
    assert (th.motion_file, th.report_file) == ("throw_motion_rig_h093.npz", "throw_motion_rig_h093_report.json")
    t6 = gtm.rig_throw("h106", 1.06, (1.5, 0.4, 0.4), 90.0)                   # R29 (e): h106 on its 0.06 m block, the base raised by it
    assert t6.block_h == 0.06 and t6.base[:2] == (1.5, 0.4) and t6.base[2] == pytest.approx(0.46, abs=1e-12)
    assert gtm.RIG_BLOCK_H_OF == {"h093": 0.0, "h097": 0.0, "h100": 0.0, "h106": 0.06} and gtm.RIG_BLOCK_H == 0.0
    assert gtm.rig_throw("h100", 1.00, (1.5, 0.4, 0.4), 90.0, 0.05).block_h == 0.05
    assert gtm.RIG_Z_H == {"h093": 0.93, "h097": 0.97, "h100": 1.00, "h106": 1.06}
    assert set(gtm.THROWS) >= {"s4", "glide", "glide2", "glide3", "cross_h100", "cross_h103", "cross_h106", "cross_h109", "rig_h106"}
    assert gtm.OPTIONAL_FIELDS == ("end_elevation_deg", "block_h", "heading_deg") and gtm.RIG_FIELDS == ("jet_x_shift",)
    # the jet (R29): one place; a throw's jet() is DRYER's cylinder translated along its axis; 0 for every throw before the rig's
    assert gtm.jet_cylinder(0.0) == dict(center=(0.6, 1.0, 1.0), radius=0.02, length=0.15, outlet_x=0.675, shift=0.0)
    j = gtm.jet_cylinder(0.35)
    assert j["center"] == (0.95, 1.0, 1.0) and j["outlet_x"] == pytest.approx(1.025) and j["shift"] == 0.35
    for name in ("s4", "glide", "glide2", "glide3", "cross_h100", "cross_h109"):
        assert gtm.THROWS[name].jet_x_shift == 0.0 and "jet_x_shift" not in gtm.THROWS[name].to_dict()
    sh = gtm.rig_throw("h093", 0.93, jet_x_shift=0.3)
    assert sh.jet_x_shift == 0.3 and sh.to_dict()["jet_x_shift"] == 0.3 and sh.jet()["outlet_x"] == pytest.approx(0.975)
    # the pair's geometry (R29 (b)): the dryer's arm upstream and toward the jet, both facing the line's normal toward the jet's axis
    assert gtm.rig_left_base((1.5, 0.4, 0.4), 0.0) == pytest.approx((1.5 - 0.5334, 0.4, 0.4))
    assert gtm.rig_left_base((1.5, 0.4, 0.4), 90.0) == pytest.approx((1.5, 0.4 + 0.5334, 0.4))
    lb = gtm.rig_left_base((1.5, 0.4, 0.4), 30.0)
    assert lb[0] < 1.5 and lb[1] > 0.4 and math.hypot(lb[0] - 1.5, lb[1] - 0.4) == pytest.approx(0.5334)
    assert gtm.rig_facing_deg((1.5, 0.4, 0.4), 0.0, 0.0) == pytest.approx(90.0) and gtm.rig_facing_deg((1.5, 0.4, 0.4), 90.0, 0.0) == pytest.approx(180.0)
    assert gtm.rig_facing_deg((1.5, 0.4, 0.4), 20.0, 0.3) == pytest.approx(70.0)
    q, T, locs, f = gtm.grip_of_motion(os.path.join(ASSET, "throw_motion.npz"))
    assert q.shape == (28,) and T.shape == (4, 4) and set(locs) == {"thumb", "index"} and f == 25


def test_the_bake_tables_for_the_rig():
    """bake_hand: the rig bakes' files and stage (STAGE_RIG: the rig's pose, dryer, hand, arm and table files, written by every rig
    bake), the R27 proof's reference and z shifts; the committed outs and S5's stage are what they were."""
    import bake_hand
    for t, ref, dz in (("h093", "h100", -0.07), ("h097", "h100", -0.03), ("h100", "h100", 0.0), ("h106", "h106", 0.0)):
        o = bake_hand.OUTS[f"rig_{t}"]
        assert o["throw"] == f"rig_{t}" and o["motion"] == f"throw_motion_rig_{t}.npz" and o["meta"] == f"hand_meta_rig_{t}.json"
        assert o["strip_kf"] == f"plane_held_rig_{t}_stage_kf.npy" and o["hand_free_kf"] == f"plane_held_cross_{ref}_kf.npy"
        assert o["hand_free_dz"] == dz and o["task"] == "S8 Task 8a" and o["stage"] is bake_hand.STAGE_RIG and o["sim_end"] == 2.4
        assert ("block_obj" in o) == (t == "h106") and o.get("block_obj", "block_rig_h106.obj") == "block_rig_h106.obj"   # h106's block alone (R31)
        assert (o["hand_obj"], o["hand_kf"], o["arm_obj"], o["arm_kf"]) == (f"hand_right_rig_{t}.obj", f"hand_right_rig_{t}_kf.npy",
                                                                             f"arm_right_rig_{t}.obj", f"arm_right_rig_{t}_kf.npy")
    s = bake_hand.STAGE_RIG
    assert (s["pose"], s["dryer_obj"], s["dryer_kf"], s["hand_obj"], s["hand_kf"], s["arm_obj"], s["arm_kf"], s["table_obj"]) == (
        "dryer_arm_pose_rig.npz", "dryer_rig.obj", "dryer_rig_kf.npy", "hand_left_rig.obj", "hand_left_rig_kf.npy", "arm_left_rig.obj",
        "arm_left_rig_kf.npy", "table_top_rig.obj")
    assert s["write_with_s4_only"] is False and bake_hand.STAGE_S4["write_with_s4_only"] is True
    assert bake_hand.STAGE_S4["table_x"] == (0.3, 1.7) and bake_hand.STAGE_S4["table_y"] == (0.3, 1.7)
    assert bake_hand.STAGE_S4["dryer_obj"] == "dryer.obj" and bake_hand.STAGE_S4["pose"] == "dryer_arm_pose.npz"
    for name in ("cross_h100", "cross_h109", "glide3", "glide", "s4"):
        assert "stage" not in bake_hand.OUTS[name] and "hand_free_dz" not in bake_hand.OUTS[name]
    top, legs = bake_hand.table_stage(0.4063)
    assert top == [[0.3, 0.3, 0.4063 - 0.02], [1.7, 1.7, 0.4063]] and len(legs) == 4
    top2, _ = bake_hand.table_stage(0.4063, (0.2, 1.8), (0.1, 1.0))
    assert top2 == [[0.2, 0.1, 0.4063 - 0.02], [1.8, 1.0, 0.4063]]


# ------------------------------------------------------------------------------------------- the placement study (R26)
@pytest.fixture(scope="module")
def study():
    with open(os.path.join(ASSET, "rig_placement_study.json")) as f:
        return json.load(f)


def test_the_study_record_is_consistent_with_its_rules(study):
    """rig_placement_study.json (tool/plane/rig_placement_study.py): the rules are R26's (the pair 0.5334 m apart on the table, the
    thrower's base z 0.40, the arm margin 10 deg, the keep-outs 0.10 m, the four facings, both orders); every thrower candidate within
    reach carries the four facings with the three throws, each throw's verdict following its numbers (feasible iff nothing fails);
    every pairing's left base is exactly 0.5334 m from the thrower's along the base line of its facing, on the table; the chosen
    placement, if any, is a feasible pairing with the largest smallest margin, else the record names the nearest miss and the change
    that would make it."""
    r = study["rules"]
    assert r["spacing_m"] == 0.5334 and r["table_base_z_m"] == 0.40 and r["table_top_z_m"] == 0.4063
    assert r["thrower"]["arm_margin_deg_min"] == 10.0 and r["thrower"]["jet_keep_out_until_release_m"] == 0.10
    assert r["thrower"]["dryer_mesh_m"] == 0.10 and r["thrower"]["above_table_m"] == 0.02 and r["thrower"]["wrist_exact_mm"] == 1e-2
    assert set(r["facings"]) == {"+y", "-y", "+x", "-x"} and r["facings"] == {"+y": 90.0, "-y": -90.0, "+x": 0.0, "-x": 180.0}
    assert r["orders"] == [-1, 1] and r["left"]["right_arm_m"] == 0.11 and r["left"]["jet_m"] == pytest.approx(0.16)
    assert r["left"]["dryer"] == "dryer_rig.json" and r["left"]["rod_radius_m"] == 0.014
    assert all(abs(r["thrower"]["throws"][t]["hold_p"][2] - z) < 1e-12 for t, z in (("h093", 0.93), ("h097", 0.97), ("h100", 1.00)))
    assert study["dryer"]["scale"] == pytest.approx(1.6 * 0.8086942390596942, rel=1e-12)
    cands = study["thrower_candidates"]
    assert len(cands) == study["counts"]["candidates"] and study["counts"]["within_reach"] == sum(bool(c["facings"]) for c in cands)
    for c in cands:
        assert c["base"][2] == pytest.approx(0.40 + c["block_h"], abs=1e-12) and c["block_h"] in r["blocks_m"]
        if c["reach_margin_m"] < 0.0:
            assert not c["facings"]
            continue
        assert set(c["facings"]) == set(r["facings"])
        for f, fr in c["facings"].items():
            assert fr["yaw_deg"] == r["facings"][f] and set(fr["throws"]) == {"h093", "h097", "h100"}
            for m in fr["throws"].values():
                if m.get("arm_margin_deg_min") is None:
                    assert not m["feasible"] and "reach" in m["fails"]
                    continue
                fails = set()
                if m["wrist_err_mm_max"] >= 1e-2:
                    fails.add("reach")
                if m["arm_margin_deg_min"] < 10.0:
                    fails.add("margin")
                if m["elbow_rise_m_min"] < 0.0:
                    fails.add("elbow")
                if "dryer_mesh_m_min" in m:
                    if m["arm_axis_until_release_m"] is not None and m["arm_axis_until_release_m"] < 0.10:
                        fails.add("jet_keep_out")
                    if m["dryer_mesh_m_min"] < 0.10:
                        fails.add("dryer")
                    if m["arm_above_table_m_min"] < 0.02:
                        fails.add("table")
                assert set(m["fails"]) == fails and m["feasible"] == (not fails), (c["base"], f)
            assert fr["feasible"] == all(m["feasible"] for m in fr["throws"].values())
    for p in study["pairings"]:
        tb, lb = np.array(p["thrower_base"]), np.array(p["left_base"])
        axis = 0 if p["facing"] in ("+y", "-y") else 1
        assert lb[axis] == pytest.approx(tb[axis] + p["order"] * 0.5334, abs=1e-9) and lb[1 - axis] == tb[1 - axis] and lb[2] == 0.40
        assert p["yaw_deg"] == r["facings"][p["facing"]] and p["spacing_m"] == 0.5334
        if p["left_reach_margin_m"] < 0.0:
            assert not p["feasible"] and "left" not in p
        elif p["feasible"]:
            assert p["left"]["chosen"]["feasible"] and p["smallest_margin_deg"] == pytest.approx(
                min(p["thrower_arm_margin_deg_min"], p["left"]["chosen"]["joint_margin_deg"]))
    feasible = [p for p in study["pairings"] if p["feasible"]]
    assert study["counts"]["feasible"] == len(feasible)
    if feasible:
        assert study["chosen"]["smallest_margin_deg"] == max(p["smallest_margin_deg"] for p in feasible)
    else:
        assert study["chosen"] is None and study["nearest_miss"] is not None and study["what_would_make_it"] is not None
        w = study["what_would_make_it"]
        assert w["spacing_scan"] and w["left_block_scan"]
        for row in w["spacing_scan"]:
            assert row["spacing_m"] >= 0.55 and (row["feasible"] is False or row["left"]["chosen"]["feasible"])
    with open(os.path.join(HERE, "..", "..", "handoff", "s8", "rig-placement-study.md"), encoding="utf-8") as f:
        md = f.read()
    assert ("**Chosen:**" in md) == bool(feasible) and ("No placement meets every rule" in md) == (not feasible)
    assert "## The thrower's candidates within reach" in md and "## The pairings" in md


def test_the_study_found_the_throwers_window_at_the_cross_base(study):
    """The thrower's window (R26, the committed cross throws' base region): a base on the table near (1.50, 0.40) from which all three
    throws solve facing +y with the arm margin above 10 deg, the arm 0.10 m or more from the jet's axis until the release, the hand's
    sweep after it recorded (R23: the hand passes within 0.05-0.07 m of the axis), the arm and hand 0.4 m or more from the x1.6 dryer."""
    ok = [(c, c["facings"]["+y"]) for c in study["thrower_candidates"] if c["facings"] and c["facings"]["+y"]["feasible"]]
    assert ok, "no thrower candidate reaches all three throws facing +y"
    best_c, best = max(ok, key=lambda cf: cf[1]["arm_margin_deg_min"])
    assert best_c["block_h"] == 0.0 and abs(best_c["base"][0] - 1.50) <= 0.08 and abs(best_c["base"][1] - 0.40) <= 0.08
    assert best["arm_margin_deg_min"] >= 10.0
    for m in best["throws"].values():
        assert m["feasible"] and m["wrist_err_mm_max"] < 1e-2 and m["arm_axis_until_release_m"] >= 0.10
        assert 0.03 < m["hand_axis_after_release_m"] < 0.10 and m["dryer_mesh_m_min"] > 0.4 and m["elbow_rise_m_min"] > 0.0
    # the facing -y (the base turned 180 deg) puts the first joint beyond its limits: not a facing the arm can take
    assert not best_c["facings"]["-y"]["feasible"] and all("margin" in m["fails"] for m in best_c["facings"]["-y"]["throws"].values())


# ------------------------------------------------------------------------------------------- the rig throws (R25, R27)
RIG_TAGS = ("h100",)                                       # the committed rig scene and bake (S8's cleanup, Task 9: the owner's demo)
RIG_FAMILY = ("h093", "h097", "h100", "h106")              # the rig family in the code, the left pose's four right-arm paths, the record
RIG_Z_H = {"h093": 0.93, "h097": 0.97, "h100": 1.00, "h106": 1.06}
RIG_DZ = {"h093": -0.07, "h097": -0.03, "h100": 0.0, "h106": 0.0}
RIG_REF = {"h093": "h100", "h097": "h100", "h100": "h100", "h106": "h106"}   # the scan's key file the proof is against (R27, R29 (e))
RIG_BLOCK = {"h093": 0.0, "h097": 0.0, "h100": 0.0, "h106": 0.06}
HEADING, T_R, N_FREE = 20.0, 1.05, 231


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])


def _load(name):
    with np.load(os.path.join(ASSET, name)) as z:
        return {k: z[k] for k in z.files}


@pytest.fixture(scope="module", params=RIG_TAGS)
def rig_tag(request):
    return request.param


@pytest.fixture(scope="module")
def rig_m(rig_tag):
    return _load(f"throw_motion_rig_{rig_tag}.npz")


@pytest.fixture(scope="module")
def rig_rep(rig_tag):
    with open(os.path.join(ASSET, f"throw_motion_rig_{rig_tag}_report.json")) as f:
        return json.load(f)


def test_the_rig_throws_stand_at_the_studys_thrower_base(study):
    """The study's choice (R26) is the thrower candidate from which all three throws solve facing +y with the largest smallest arm
    margin, (1.50, 0.40) on the table; gen_throw_motion's RIG_BASE and RIG_BLOCK_H are it again under the ruling R31 (the margin scan's
    rule had picked (1.48, 0.37) on its 0.05 m block by 0.2 deg, a tie on the scan's grid: the R30 test); the four throws are
    rig_throw's at it."""
    import gen_throw_motion as gtm
    ok = [c for c in study["thrower_candidates"] if c["facings"] and c["facings"]["+y"]["feasible"]]
    best = max(ok, key=lambda c: c["facings"]["+y"]["arm_margin_deg_min"])
    assert tuple(best["base"]) == gtm.RIG_BASE == (1.50, 0.40, 0.40) and best["block_h"] == gtm.RIG_BLOCK_H == 0.0
    assert best["facings"]["+y"]["yaw_deg"] == 90.0     # the study's facing; the ruling R29 turns the pair: gtm.RIG_YAW_DEG (the R29 test)
    assert best["facings"]["+y"]["arm_margin_deg_min"] == pytest.approx(17.3, abs=0.1)
    for t in RIG_FAMILY:
        th = gtm.THROWS[f"rig_{t}"]
        assert th is getattr(gtm, f"RIG_{t.upper()}") and th == gtm.rig_throw(t, RIG_Z_H[t]) and gtm.TASK_OF[th.name] == "S8 Task 8a"
        assert th.base[:2] == gtm.RIG_BASE[:2] and th.base[2] == pytest.approx(gtm.RIG_BASE[2] + RIG_BLOCK[t], abs=1e-12)
        assert th.yaw_deg == gtm.RIG_YAW_DEG and th.block_h == RIG_BLOCK[t] and th.hold_p == (1.0, 0.65, RIG_Z_H[t])
        assert th.jet_x_shift == gtm.RIG_JET_SHIFT_M
        assert th.heading_deg == HEADING and th.jet_keep_out == 0.10 and th.grip == "throw_motion.npz"
        c = gtm.THROWS["cross_h100"]
        assert (th.thrust_dx, th.thrust_dz, th.end_speed, th.pitch_deg, th.end_elevation_deg, th.t_release, th.phases) == (
            c.thrust_dx, c.thrust_dz, c.end_speed, c.pitch_deg, c.end_elevation_deg, c.t_release, c.phases)


def test_the_committed_rig_motion_records_its_throw(rig_m, rig_tag):
    """The motion carries its throw's record, the base and the yaw, the hold and the home, 76 frames at 50 Hz, the schedule
    reproduced to 1e-12; its base_T's rotation is the yaw 90's (S4's throw stands at that yaw too)."""
    import bake_hand
    import gen_throw_motion as gtm
    th = gtm.THROWS[f"rig_{rig_tag}"]
    assert str(rig_m["throw_json"]) == json.dumps(th.to_dict()) and gtm.throw_of_motion(rig_m) == th
    np.testing.assert_allclose(rig_m["base_p"], th.base, atol=1e-12)
    assert float(rig_m["base_yaw_deg"]) == gtm.RIG_YAW_DEG and float(rig_m["t_release"]) == T_R and len(rig_m["t"]) == 76
    np.testing.assert_allclose(rig_m["hold_p"], th.hold_p, atol=1e-12)
    np.testing.assert_allclose(rig_m["home_p"], np.asarray(th.hold_p) + [0.0, 0.0, -0.1], atol=1e-12)
    assert bake_hand.check_schedule(rig_m, gtm.Schedule(rig_m["home_p"], rig_m["hold_p"], throw=th)) <= 1e-12
    np.testing.assert_allclose(rig_m["base_T"][:3, :3], rz(gtm.RIG_YAW_DEG - 90.0) @ _load("throw_motion.npz")["base_T"][:3, :3], atol=1e-12)
    np.testing.assert_allclose(rig_m["base_T"][:3, 3], th.base, atol=1e-12)


def test_the_proof_of_r27_at_the_schedule(rig_m, rig_tag):
    """R27: the rig throw's held keys until the release (the first 231 keys at 200 Hz, built as the bake builds them from the motion's
    schedule) equal the committed hand-free plane_held_cross_h100_kf.npy shifted by RIG_DZ[tag] in z (-0.07, -0.03, 0) to 1e-12 m,
    and the hand-free generator's keys for the rig's hold to 1e-12 m; the release is the scan's turned (R = (1.470, 0.821, z_H + 0.10),
    v = (2.621, 0.954, 0.244) m/s)."""
    import bake_hand
    import gen_teaser_scene as gts
    import gen_throw_motion as gtm
    th = gtm.throw_of_motion(rig_m)
    sched = gtm.Schedule(rig_m["home_p"], rig_m["hold_p"], throw=th)
    V, F, rec = gtm.load_plane()
    X_rest = V[np.asarray(rec["held_strip"]["vertices"])]
    K = bake_hand.strip_keys(sched, X_rest, gts.cross_pinch(), th.t_release, N_FREE, 1.0 / gts.CROSS_KEY_HZ)
    free = np.load(os.path.join(ASSET, f"plane_held_cross_{RIG_REF[rig_tag]}_kf.npy")) + np.array([0.0, 0.0, RIG_DZ[rig_tag]])
    assert float(np.abs(K - free).max()) <= 1e-12
    plane, _ = gts.load_records()
    K_gen, _ = gts.cross_strip_keys(plane, th.hold_p, HEADING)
    assert float(np.abs(K - K_gen).max()) <= 1e-12
    H = np.asarray(th.hold_p)
    np.testing.assert_allclose(rig_m["release_p"], H + rz(HEADING) @ [0.5, 0.0, 0.10], atol=1e-9)
    assert rig_m["release_p"] == pytest.approx([1.470, 0.821, RIG_Z_H[rig_tag] + 0.10], abs=5e-4)
    assert rig_m["release_v"] == pytest.approx([2.621, 0.954, 0.244], abs=5e-4) and np.linalg.norm(rig_m["release_v"]) == pytest.approx(2.8, abs=1e-9)
    np.testing.assert_allclose(rig_m["release_omega"], 0.0, atol=1e-12)


def test_the_rig_report_passes_the_checks(rig_m, rig_rep, rig_tag):
    """The tool's own checks (gen_throw_motion.check): the reach exact, the fingertips in the pinch window, the free-falling plane
    clear, the end speed, the chord, the joints inside their limits, the arm >= 0.10 m from the jet's axis over the whole motion (the
    minimum the wrist link's in the retract, 0.20-0.23 m), the floor, the dryer; the arm margin the study's (17.3 / 25.1 / 26.5 deg);
    the hand's sweep after the release recorded (R23: 0.047-0.065 m from the axis, no air solid)."""
    import gen_throw_motion as gtm
    th = gtm.THROWS[f"rig_{rig_tag}"]
    assert rig_rep["problems"] == [] and gtm.check(rig_rep, th) == []
    assert rig_rep["throw"]["name"] == th.name and rig_rep["throw"]["spec"] == json.loads(json.dumps(th.to_dict()))
    assert rig_rep["throw"]["note"].startswith("S8 Task 8a:") and f"gen_throw_motion.RIG_{rig_tag.upper()}" in rig_rep["throw"]["note"]
    assert rig_rep["base"]["position_m"] == list(th.base) and rig_rep["base"]["yaw_deg"] == gtm.RIG_YAW_DEG
    assert ("block_h_m" in rig_rep["base"]) == bool(RIG_BLOCK[rig_tag]) and rig_rep["base"].get("block_h_m", 0.0) == RIG_BLOCK[rig_tag]
    assert rig_rep["reach"]["feasible"] and rig_rep["reach"]["wrist_err_mm_max"] < 1e-3 and rig_rep["reach"]["contact_err_mm_max"] < 0.01
    t = rig_rep["thrust"]
    assert t["heading_deg"] == HEADING and t["release_nose_heading_deg"] == pytest.approx(HEADING, abs=1e-9)
    assert t["release_pitch_deg"] == pytest.approx(5.0, abs=1e-9) and t["peak_acceleration_3d_m_s2"] == pytest.approx(12.10, abs=0.01)
    np.testing.assert_allclose(t["release_p_m"], rig_m["release_p"], atol=1e-12)
    tips = rig_rep["fingertip_strip_face_mm_until_release"]
    assert 1.2 <= min(tips["thumb"][0], tips["index"][0]) and max(tips["thumb"][1], tips["index"][1]) <= 3.2
    assert rig_rep["after_release"]["free_fall_plane_hand_face_mm_min"] >= 1.2
    assert rig_rep["joint_limits"]["arm_margin_deg_min"] >= 10.0                       # R26; the numbers are the R29 record's (the R29 test)
    assert rig_rep["joint_limits"]["margin_deg_min"] == pytest.approx(1.146, abs=0.01) and rig_rep["joint_limits"]["joint"] == "thumb_IP"
    assert rig_rep["joint_speed_max_rad_s"] <= 12.0
    a = rig_rep["arm_to_jet_axis"]
    assert a["required_m"] == 0.10 and a["min_m"] >= 0.10 and a["link"] == "link5" and a["frame"] >= int(round(T_R * 50))
    assert rig_rep["per_phase"]["thrust"]["arm_to_jet_axis_min_m"] >= 0.10 and rig_rep["per_phase"]["thrust"]["hand_to_jet_axis_min_m"] >= 0.10
    assert 0.0 < a["hand_min_m"] <= 0.10                                                 # R23: the hand's sweep after t_r, recorded
    assert rig_rep["robot_min_z_m"] >= 0.4063 + RIG_BLOCK[rig_tag] - 1e-6 and rig_rep["robot_dryer_min_m"] > 0.10
    # the jet the keep-outs are measured against (R29): the throw's shifted cylinder, one place
    assert ("jet" in rig_rep) == bool(gtm.RIG_JET_SHIFT_M)
    if gtm.RIG_JET_SHIFT_M:
        assert rig_rep["jet"]["shift_m"] == gtm.RIG_JET_SHIFT_M and rig_rep["jet"]["outlet_x_m"] == pytest.approx(0.675 + gtm.RIG_JET_SHIFT_M)
        assert rig_rep["jet"]["center_m"] == pytest.approx([0.6 + gtm.RIG_JET_SHIFT_M, 1.0, 1.0]) and ("x >= %g m" % rig_rep["jet"]["outlet_x_m"]) in a["note"]


# ------------------------------------------------------------------------------- the left arm's pose, the bakes, the scenes (R27)
# The rig's left pose (dryer_arm_pose_rig.npz), the bake (hand_meta_rig_h100.json) and the scenes (teaser_rig_h100.json) are committed:
# a missing one fails (S8's cleanup: no test is skipped for a file).
RIG_STAGE_FILES = ("dryer_arm_pose_rig.npz", "dryer_arm_report_rig.json", "hand_left_rig.obj", "arm_left_rig.obj", "table_top_rig.obj")


def rig_stage_or_skip():
    missing = [n for n in RIG_STAGE_FILES + tuple(f"hand_meta_rig_{t}.json" for t in RIG_TAGS) if not os.path.isfile(os.path.join(ASSET, n))]
    assert not missing, "the rig's committed stage is missing " + ", ".join(missing)


@pytest.fixture(scope="module")
def rig_records(rig_tag):
    import gen_teaser_scene as gts
    rig_stage_or_skip()
    return gts.load_records(meta_path=os.path.join(ASSET, f"hand_meta_rig_{rig_tag}.json"))


@pytest.fixture(scope="module")
def rig_scenes(rig_tag):
    rig_stage_or_skip()
    files = {"teaser": f"teaser_rig_{rig_tag}.json", "shell_only": f"teaser_rig_{rig_tag}_shell_only.json"}
    missing = [n for n in files.values() if not os.path.isfile(os.path.join(CONFIG, n))]
    assert not missing, "the committed rig scenes are missing " + ", ".join(missing)
    text = {k: read_text(os.path.join(CONFIG, n)) for k, n in files.items()}
    return text, {k: json.loads(v) for k, v in text.items()}


def test_the_left_arms_rig_pose():
    """dryer_arm_pose_rig.npz and dryer_arm_report_rig.json (pose_dryer_arm.py --dryer-tag rig --yaw ... --natural --plume-edge): the left
    arm on the table holding the x1.6 dryer's handle, the wrist reached (1 mm, 0.5 deg), the hand touching the handle without penetrating
    it, the arm >= 8 mm from the dryer, the links outside the plume's measured edge plus 0.05 m downstream of the outlet (R32 (b); the
    keep-out recomputed here from plume_edge_rig.json at the nearest link's x), >= 0.10 m from the four rig throws' paths, above the
    table, the facing fixed (the first joint carrying it), the grip's rod 14 mm; the grasp the natural one (R32 (a)): ysign +1, four
    fingers on the slim part, the thumb's pad within POLISH_NEAR of the handle and not inside it, pointing toward the barrel, the joint
    margin >= 10 deg (R32 (c))."""
    rig_stage_or_skip()
    with np.load(os.path.join(ASSET, "dryer_arm_pose_rig.npz")) as z:
        p = {k: z[k] for k in z.files}
    with open(os.path.join(ASSET, "dryer_arm_report_rig.json")) as f:
        r = json.load(f)
    assert str(p["side"]) == "left" and p["joint_q"].shape == (1, 28) and p["link_R"].shape[1] == p["link_p"].shape[1] == 43
    import gen_throw_motion as gtm
    assert p["base_p"][2] == pytest.approx(0.40 + gtm.RIG_PLATE_H + gtm.RIG_LEFT_BLOCK_H, abs=1e-12) and float(p["base_yaw_deg"]) == r["yaw_deg"]
    np.testing.assert_allclose(p["base_T"][:3, 3], p["base_p"], atol=1e-12)
    assert r["problems"] == [] and r["base_m"] == [float(x) for x in p["base_p"]]
    fin = r["final"]
    assert fin["wrist_error_mm"] < 1.0 and fin["wrist_error_deg"] < 0.5
    assert 0.0 <= fin["hand_dryer_m"] < 0.005 and fin["arm_dryer_m"] >= 0.008
    assert fin["right_arm_path_m"] >= 0.10 and fin["table_min_z_above_top_m"] >= 0.0 and fin["joint_margin_deg"] >= 10.0
    # R32 (b): the plume's measured edge plus 0.05 m, not the fixed 0.15 / 0.16 m
    with open(os.path.join(ASSET, "plume_edge_rig.json")) as f:
        pe = json.load(f)
    xs = np.asarray(pe["rig"]["x_m"], float)
    rs = np.asarray([np.nan if v is None else v for v in pe["rig"]["edge_radius_m"]], float)
    ok = np.isfinite(rs)
    ja = fin["jet_at"]
    assert fin["jet_margin_m"] >= 0.0 and ja["x_m"] >= pe["rig"]["outlet_x_m"]
    assert ja["edge_m"] == pytest.approx(float(np.interp(ja["x_m"], xs[ok], rs[ok])), abs=1e-9) and ja["keep_out_m"] == pytest.approx(ja["edge_m"] + 0.05)
    assert fin["jet_margin_m"] == pytest.approx(ja["axis_m"] - ja["keep_out_m"], abs=1e-9)
    assert r["rig"]["plume_edge"]["file"] == "plume_edge_rig.json" and r["rig"]["plume_edge"]["margin_m"] == 0.05
    # R32 (a): the natural grasp
    g = r["grip"]
    assert g["ysign"] == 1 and g["fingers_on_handle"] == 4 and int(p["grip_ysign"]) == 1
    th = g["thumb"]
    assert th["ok"] and 0.0 < th["pad_m"] <= 0.0012 + 1e-4 and th["on_handle"] and th["tip_toward_barrel"] > 0.0 and th["pad_link"] in ("thumb_DP", "thumb_elastomer")
    assert g["index_to_barrel_m"] >= 0.0 and g["natural"]["tried"][-1]["accepted"] and all(not t["accepted"] for t in g["natural"]["tried"][:-1])
    assert r["scan"]["by_ysign"]["-1"]["candidates"] == 0 and r["rig"]["grasp_rule"].startswith("R32 (a)")
    rig = r["rig"]
    assert rig["yaw_fixed"] and rig["dryer"]["obj"] == "dryer_rig.obj" and rig["dryer"]["scale_factor"] == 1.6
    assert rig["rod_radius_m"] == 0.014 and rig["stout_radius_m"] == pytest.approx(0.0192)
    assert sorted(rig["right_motions"]) == [f"throw_motion_rig_{t}.npz" for t in RIG_FAMILY]          # the four, kept as its inputs
    assert all(os.path.isfile(os.path.join(ASSET, m)) for m in rig["right_motions"])
    assert float(p["grip_rod_radius_m"]) == 0.014 and float(p["grip_slide_m"]) == g["slide_m"] and float(p["grip_roll_deg"]) == g["roll_deg"]


def test_the_rig_bake_record(rig_records, rig_tag):
    """hand_meta_rig_<tag>.json (bake_hand.py --throw rig_<tag>): the rig throw's files, the rig stage's files (the left hand and arm
    of dryer_arm_pose_rig.npz, dryer_rig.obj, table_top_rig.obj), the plane's pose at t = 0 turned by the heading, the clearances
    (the hand to the strip >= 1.2 mm until t_r, to the freely falling plane after it, the floor, the x1.6 dryer, the left arm and hand,
    the table), the release from the keys, THE PROOF of R27 in the record (strip.hand_free: the scan's h100 keys shifted by dz_m), the
    two bases 0.5334 m apart facing the same way."""
    import gen_throw_motion as gtm
    plane, meta = rig_records
    th = gtm.THROWS[f"rig_{rig_tag}"]
    assert meta["motion"] == f"throw_motion_rig_{rig_tag}.npz" and meta["glide"]["throw"] == json.loads(json.dumps(th.to_dict()))
    assert meta["hand"]["obj"] == f"hand_right_rig_{rig_tag}.obj" and meta["hand"]["keyframes"] == f"hand_right_rig_{rig_tag}_kf.npy"
    assert meta["arm"]["obj"] == f"arm_right_rig_{rig_tag}.obj" and meta["strip"]["keyframes"] == f"plane_held_rig_{rig_tag}_stage_kf.npy"
    assert meta["strip"]["n_frames"] == 481 and meta["t_r"] == T_R and meta["n_frames"] == 121
    assert meta["base"]["position_m"] == list(th.base) and meta["base"]["yaw_deg"] == th.yaw_deg
    hf = meta["strip"]["hand_free"]
    assert hf["file"] == f"plane_held_cross_{RIG_REF[rig_tag]}_kf.npy" and hf["n_keys"] == N_FREE and hf["max_abs_diff_m"] <= 1e-12 and hf["tolerance_m"] == 1e-12
    assert hf.get("dz_m", 0.0) == RIG_DZ[rig_tag] and ("R27" in hf["note"]) == bool(RIG_DZ[rig_tag])
    pose = meta["plane_pose_from_pinch"]
    H = np.asarray(th.hold_p)
    assert pose["t0_rotation_deg"] == [0.0, 0.0, HEADING] and meta["scene"]["plane_body"]["rotation"] == [0.0, 0.0, HEADING]
    assert np.abs(np.asarray(pose["t0_translation_m"]) - (H + [0.0, 0.0, -0.1] - rz(HEADING) @ np.asarray(pose["pinch_in_plane_m"]))).max() < 1e-12
    c = meta["clearance"]
    assert c["strip"]["min_m"] >= 1.2e-3 and c["plane_free_fall"]["min_m"] >= 1.2e-3 and c["floor"]["min_m"] > 0.5
    L = meta["left"]
    assert L["pose"] == "dryer_arm_pose_rig.npz" and L["hand"]["obj"] == "hand_left_rig.obj" and L["arm"]["obj"] == "arm_left_rig.obj"
    assert L["dryer"] == dict(obj="dryer_rig.obj", keyframes="dryer_rig_kf.npy", task="S8 Task 8a", note=L["dryer"]["note"])
    assert L["clearance"]["right_arm_path"]["min_m"] >= 0.1
    pu = L["clearance"]["plane_until_release"]                            # R33: >= 0.05 m in the rig stage (S5's 0.10 was a plausibility margin
    assert pu["min_m"] >= 0.05 and pu["required_m"] == 0.05 and pu["rule"].startswith("S8 Task 8d, ruling R33")   # the higher hand no longer leaves)
    assert L["clearance"]["dryer"]["hand"]["min_m"] > 0.0 and L["clearance"]["table"]["arm_min_z_above_top_m"] >= 0.0
    j = L["clearance"]["jet_axis"]
    assert j["required_m"] == 0.15 and j["plume_edge"] == "plume_edge_rig.json" and j["margin_m"] == 0.05 and j["rule"].startswith("R32 (b)")
    assert j["edge_margin_min_m"] >= 0.0 and j["edge_at"]["keep_out_m"] == pytest.approx(j["edge_at"]["edge_m"] + 0.05)       # the measured edge + 0.05
    assert j["edge_margin_min_m"] == pytest.approx(j["edge_at"]["axis_m"] - j["edge_at"]["keep_out_m"], abs=1e-9)
    import gen_teaser_scene as gts
    rb, lb = np.asarray(meta["base"]["position_m"]), np.asarray(L["base"]["position_m"])
    assert np.linalg.norm(rb[:2] - lb[:2]) == pytest.approx(gts.RIG_PAIR_SPACING, abs=1e-9)                     # R25 (a): the rig's pair
    assert rb[2] - RIG_BLOCK[rig_tag] - gtm.RIG_PLATE_H == pytest.approx(lb[2] - gtm.RIG_PLATE_H - gtm.RIG_LEFT_BLOCK_H, abs=1e-12)   # the table's level
    rig = meta["rig"]
    assert rig["spacing_m"] == pytest.approx(gts.RIG_PAIR_SPACING, abs=1e-9) and rig["right_block_h_m"] == RIG_BLOCK[rig_tag]
    assert rig["line_angle_from_x_edge_deg"] == pytest.approx(gtm.RIG_LINE_ANGLE_DEG, abs=1e-6) and rig["facing_yaw_deg"] == gtm.RIG_YAW_DEG
    assert rig["jet"]["shift_m"] == gtm.RIG_JET_SHIFT_M and meta["jet"] == rig["jet"]
    assert np.asarray(rig["left_base_m"]) == pytest.approx(gtm.rig_left_base(), abs=1e-9)
    assert (meta["base"]["yaw_deg"] - L["base"]["yaw_deg"]) % 360.0 == pytest.approx(0.0, abs=1e-9)
    t = meta["table"]                                                     # R32 (d) as amended: the bench's top turned to the base line, the arms at its edge
    assert t["collider"]["obj"] == "table_top_rig.obj" and "R32 (d)" in t["rule"] and "top_box_m" not in t and "plate" not in meta
    import bake_hand
    assert t["top_z_m"] == pytest.approx(0.4063, abs=1e-4) and t["top_z_m"] == pytest.approx(meta["pedestal"]["top_z_m"] - RIG_BLOCK[rig_tag], abs=1e-12)
    assert t["thickness_m"] == 0.02
    be = t["bench"]
    assert (be["top_along_m"], be["top_across_m"]) == (1.27, 0.762) and be["back_half_width_m"] == pytest.approx(0.035, abs=1e-3)   # the base plate 0.2 x 0.07
    ec = be["edge_coincidence"]                                           # both plates' back edges on the table's edge within 1 mm (the visual meshes)
    assert ec["tolerance_m"] == 0.001 and ec["left_m"] == 0.0 and abs(ec["right_m"]) <= 0.001 and ec["left_back_half_width_m"] == be["back_half_width_m"]
    for side in ("left", "right"):
        fp = ec["footprints_m"][side]
        assert fp["along_line"][1] - fp["along_line"][0] == pytest.approx(0.2, abs=1e-3) and fp["along_facing"][1] - fp["along_facing"][0] == pytest.approx(0.07, abs=1e-3)
        assert fp["along_facing"][0] == pytest.approx(-be["back_half_width_m"], abs=1e-3)
    fr = bake_hand.bench_frame(rb, lb, gtm.RIG_YAW_DEG)                     # the frame from the bases: the midpoint, the line, the facing
    assert np.asarray(be["frame"]["origin_m"]) == pytest.approx(fr["origin_m"], abs=1e-9) and np.asarray(be["frame"]["u"]) == pytest.approx(fr["u"], abs=1e-12)
    assert np.asarray(be["frame"]["n"]) == pytest.approx(fr["n"], abs=1e-12)
    want = bake_hand.bench_stage(fr, t["top_z_m"], be["back_half_width_m"])
    np.testing.assert_allclose(np.asarray(be["top_corners_m"]), np.asarray(want["top_corners_m"]), atol=1e-9)
    np.testing.assert_allclose(np.asarray(t["legs_m"]), np.asarray(want["legs"]), atol=1e-9)
    assert be["top_local_box_m"] == want["top"]
    assert be["top_local_box_m"][0][1] == pytest.approx(-be["back_half_width_m"]) and be["top_local_box_m"][1][1] == pytest.approx(0.762 - be["back_half_width_m"])
    for name in ("right", "left"):                                        # both bases' centres on the line, back_half behind the near edge
        b = t["bases_m"][name]
        loc = bake_hand.bench_local(np.array([[b[0], b[1], 0.0]]), fr)[0]
        assert loc[1] == pytest.approx(0.0, abs=1e-9) and abs(loc[0]) == pytest.approx(0.5 * gts.RIG_PAIR_SPACING, abs=1e-9)
    assert be["spare_m"]["base_centres_to_near_edge"] == be["back_half_width_m"] and be["spare_m"]["base_plates_to_near_edge"] == 0.0
    g = meta["glide"]
    assert g["right_arm_dryer"]["min_m"] >= 0.1 and g["carried_plane_dryer"]["min_m"] >= 0.01 and g["flight_over_table"]["min_gap_m"] >= 0.05
    assert g["flight_over_table"]["footprint_left_at_s"] is not None and "far_edge_x_m" not in g["flight_over_table"]
    assert "right_arm_plate" not in g and "flight_over_plate" not in g
    assert g["right_arm_table"]["arm_min_above_top_m"] >= 0.02 and g["release"]["speed_m_s"] == pytest.approx(2.7995, abs=1e-3)
    assert g["release"]["peak_acceleration_m_s2"] == pytest.approx(12.10, abs=0.01)
    statics = meta["scene"]["static_colliders"]
    assert [s["name"] for s in statics] == (["hand_left", "dryer", "table"] + (["block"] if th.block_h else []) + (["plate"] if gtm.RIG_PLATE_H else [])
                                            + (["block_left"] if gtm.RIG_LEFT_BLOCK_H else []))
    assert ("plate" in meta) == bool(gtm.RIG_PLATE_H) and ("block_left" in meta) == bool(gtm.RIG_LEFT_BLOCK_H)
    if th.block_h:                                                        # R32 (d): the block turned to the facing, flush with the table's edge
        bk = meta["block"]
        assert bk["turned"] and bk["table_top_z_m"] == pytest.approx(t["top_z_m"], abs=1e-12) and bk["box_local_m"][0][2] == pytest.approx(t["top_z_m"], abs=1e-12)
        assert bk["box_local_m"][0][1] == pytest.approx(-be["back_half_width_m"]) and (bk["along_m"], bk["across_m"]) == (0.2, 0.2) and bk["base_footprint_overhang_m"] <= 1e-6
        assert bk["box_local_m"][1][2] == pytest.approx(t["top_z_m"] + th.block_h, abs=1e-12) and len(bk["corners_m"]) == 4
    assert rig.get("plate_h_m", 0.0) == gtm.RIG_PLATE_H and rig.get("left_block_h_m", 0.0) == gtm.RIG_LEFT_BLOCK_H
    assert rig.get("left_level_m", 0.0) == gtm.RIG_PLATE_H + gtm.RIG_LEFT_BLOCK_H
    assert [s["file"] for s in statics[:3]] == ["hand_left_rig.obj", "dryer_rig.obj", "table_top_rig.obj"]
    for name in (meta["hand"]["obj"], meta["hand"]["keyframes"], meta["arm"]["obj"], meta["arm"]["keyframes"], meta["strip"]["keyframes"],
                 "hand_left_rig.obj", "hand_left_rig_kf.npy", "arm_left_rig.obj", "arm_left_rig_kf.npy", "table_top_rig.obj"):
        assert os.path.isfile(os.path.join(ASSET, name)), name
    K = np.load(os.path.join(ASSET, meta["hand"]["keyframes"]), mmap_mode="r")
    assert K.dtype == np.float32 and K.shape == (121, meta["hand"]["n_vertices"], 3)


def test_the_rig_staged_keys_are_the_scans_keys_shifted(rig_records, rig_tag):
    """THE PROOF of R27 on the files: the first 231 keys of plane_held_rig_<tag>_stage_kf.npy equal the committed hand-free
    plane_held_cross_h100_kf.npy shifted by -0.07, -0.03 and 0 m in z to 1e-12 m; key 0 is the scene's placed strip; the keys are
    float64 [481, 37, 3] and a rigid motion of the strip; after the release they carry it along the release velocity."""
    import gen_teaser_scene as gts
    plane, meta = rig_records
    stage = np.load(os.path.join(ASSET, f"plane_held_rig_{rig_tag}_stage_kf.npy"))
    free = np.load(os.path.join(ASSET, f"plane_held_cross_{RIG_REF[rig_tag]}_kf.npy")) + np.array([0.0, 0.0, RIG_DZ[rig_tag]])
    assert stage.dtype == np.float64 and stage.shape == (481, 37, 3)
    assert float(np.abs(stage[:N_FREE] - free).max()) <= 1e-12
    b = meta["scene"]["plane_body"]
    V = gts.placed_vertices(gts.read_obj_vertices(os.path.join(ASSET, b["file"])), b)
    assert np.abs(stage[0] - V[plane["held_strip"]["vertices"]]).max() < 1e-12
    k_r = int(round(T_R * 200))
    v = (stage[k_r + 1:] - stage[k_r:-1]) * 200.0
    assert np.abs(v - v[0]).max() < 1e-9
    assert v[0].mean(0) == pytest.approx(rz(HEADING) @ (2.8 * np.array([math.cos(math.radians(5)), 0.0, math.sin(math.radians(5))])), abs=1e-9)
    iu = np.triu_indices(37, 1)
    D = np.stack([np.linalg.norm(k[iu[0]] - k[iu[1]], axis=1) for k in stage])
    assert np.abs(D - D[0]).max() < 1e-9


@pytest.mark.parametrize("kind", ("teaser", "shell_only"))
def test_committed_rig_scenes_are_the_generators(rig_records, rig_scenes, rig_tag, kind):
    """The committed scene is the generator's output for the family rig_<tag>, text for text; it passes the generator's checks and is
    recognised as a rig scene."""
    import gen_teaser_scene as gts
    plane, meta = rig_records
    text, scenes = rig_scenes
    sc = gts.build_scene(kind, plane, meta, fine_level=gts.LAUNCH_FINE_LEVEL, clip_grams=gts.CLIP_GRAMS, glide=f"rig_{rig_tag}")
    assert gts.dumps(sc) == text[kind]
    gts.check_scene(scenes[kind], plane, meta)
    assert gts.is_rig_stage(scenes[kind]) and not gts.is_cross_stage(scenes[kind]) and not gts.is_cross(scenes[kind])


def test_rig_scene_numbers(rig_records, rig_scenes, rig_tag):
    """R27: R19's form with the rig's set - the plane's body turned [0, 0, 20] at home - R_z c; the strip on plane_held_rig_<tag>_stage_kf.npy
    released at 1.05 s; the right hand collider of the rig_<tag> bake at 50 Hz; the left hand (hand_left_rig.obj), the x1.6 dryer
    (dryer_rig.obj), the rig's table (table_top_rig.obj) and the block if the throw has one; the floor at 0.0625 m; the coupled scene 480
    frames of 5 ms in the 7 x 4 x 2 m box with the dryer at 12 m/s (ramp 0.1 s) at the crossing scenes' settings, the outputs
    s8/rig/<tag>; the shell-only one 2000 frames of 1 ms without air, s8/rig/<tag>_shell_only; the settings the hand-free cross_h100
    scene's but the set."""
    import gen_teaser_scene as gts
    import gen_throw_motion as gtm
    plane, meta = rig_records
    _, scenes = rig_scenes
    H = np.array([1.0, 0.65, RIG_Z_H[rig_tag]])
    want_tr = (H + [0.0, 0.0, -0.1]) - rz(HEADING) @ gts.cross_pinch()
    block = bool(meta.get("block"))
    for kind, sc in scenes.items():
        b = sc["bodies"][0]
        assert b["rotation"] == [0.0, 0.0, HEADING] and b["initial_velocity"] == [0.0, 0.0, 0.0] and b["file"] == "aero/plane_a4.obj"
        assert np.abs(np.asarray(b["translation"]) - want_tr).max() < 1e-12
        d = b["dirichlet"]
        assert len(d) == 1 and d[0]["select"] == plane["held_strip"]["vertices"] and d[0]["release_time"] == T_R
        assert d[0]["motion"] == {"type": "keyframes", "file": f"aero/plane_held_rig_{rig_tag}_stage_kf.npy", "substeps": 1 if kind == "teaser" else 5}
        names = [x["name"] for x in sc["colliders"]]
        assert names == (["hand_right", "hand_left", "dryer", "table"] + (["block"] if block else []) + (["plate"] if meta.get("plate") else [])
                         + (["block_left"] if meta.get("block_left") else []))
        files = {x["name"]: x["file"] for x in sc["colliders"]}
        assert files["hand_right"] == f"aero/hand_right_rig_{rig_tag}.obj" and sc["colliders"][0]["motion"]["file"] == f"aero/hand_right_rig_{rig_tag}_kf.npy"
        assert sc["colliders"][0]["motion"]["substeps"] == (4 if kind == "teaser" else 20)
        assert (files["hand_left"], files["dryer"], files["table"]) == ("aero/hand_left_rig.obj", "aero/dryer_rig.obj", "aero/table_top_rig.obj")
        if block:
            assert files["block"] == f"aero/block_rig_{rig_tag}.obj"
        assert all("motion" not in x for x in sc["colliders"][1:])
        assert sc["planes"] == [{"point": [0.0, 0.0, 0.0625], "normal": [0.0, 0.0, 1.0], "friction": 0.5}]
        assert b["mass_scale"] == gts.nose_clip(plane, gts.CLIP_GRAMS)["ranges"] and sc["contact"]["d_hat"] == 1e-4
        assert "regenerate rather than edit" in sc["_comment"] and f"hand_meta_rig_{rig_tag}.json" in sc["_comment"]
        assert "S8 phase 3" in sc["_comment"] and "R25-R27" in sc["_comment"] and "0.5334 m apart" in sc["_comment"]
        assert "dryer_rig.obj" in sc["_comment"] and "shifted by %g m in z" % RIG_DZ[rig_tag] in sc["_comment"]
        assert "(1.470, 0.821, %.3f) m" % (RIG_Z_H[rig_tag] + 0.10) in sc["_comment"] and "(2.621, 0.954, 0.244) m/s" in sc["_comment"]
    t = scenes["teaser"]
    assert t["simulation"] == {"dt": 0.005, "frames": 480, "gravity": [0.0, 0.0, -9.81], "output_dir": f"s8/rig/{rig_tag}",
                               "save_bgeo": True, "save_every": 1}
    assert t["air"]["driver"]["output_base_dir"] == f"output/s8/rig/{rig_tag}" and t["air"]["driver"]["last_frame"] == 480
    box = t["air"]["scene"]["box"]
    assert box["domain_tiles"] == [7, 4, 2] and box["solids"][0]["outlet"] == {"speed": 12.0, "ramp": 0.1}
    assert box["solids"][0]["center"] == pytest.approx([0.6 + gtm.RIG_JET_SHIFT_M, 1.0, 1.0], abs=1e-12)      # R29: the jet shifted
    assert (box["solids"][0]["radius"], box["solids"][0]["length"]) == (0.02, 0.15)
    assert (t["air"]["scene"]["fine_level"], t["coupling"]["h0"], t["contact"]["K_min"], t["linear_solver"]["rel_tol"]) == (5, 9.8e-5, 2, 1e-4)
    s = scenes["shell_only"]
    assert s["simulation"]["dt"] == 0.001 and s["simulation"]["frames"] == 2000 and s["simulation"]["output_dir"] == f"s8/rig/{rig_tag}_shell_only"
    assert "air" not in s and "coupling" not in s and s["contact"]["K_min"] == 6
    hand_free = json.loads(gts.dumps(gts.build_launch_scene(*gts.load_records(), clip_grams=gts.CLIP_GRAMS, tag="h100",   # the scan's
                                                            domain_tiles=gts.CROSS_DOMAIN_TILES,                       # cross_h100,
                                                            cross=dict(hold=(1.00, 0.65, 1.00), heading=20.0, speed=12.0, extra=0.0))))
    skip = {"_comment", "simulation.output_dir", "air.driver.output_base_dir", "bodies", "colliders"}

    def flat(d, prefix=""):
        out = {}
        for k, v in d.items():
            out.update(flat(v, prefix + k + ".") if isinstance(v, dict) else {prefix + k: v})
        return out

    skip.add("air.scene.box.solids")                                                   # the jet's centre (R29): the one difference
    a, hf = flat(t), flat(hand_free)
    assert {k for k in set(a) | set(hf) if k not in skip and a.get(k) != hf.get(k)} == set()


# ------------------------------------------------------------------------------------------- the jet shifted (R29)
def test_the_r29_scan_chose_the_smallest_shift_and_the_tools_carry_it(study):
    """The record's r29 section (rig_placement_study.py --r29; the controller's ruling R29): s scanned 0.10-0.60 m, the angle 0-90 deg,
    the pair 0.5334 m with the dryer's arm upstream and toward the jet; the chosen placement is the smallest s at which some pair meets
    every rule (no feasible row at a smaller s, the coarse grid or the 0.01 m refinement), at that s the pair with the largest smallest
    joint margin; gen_throw_motion's RIG_JET_SHIFT_M is that s (the margin scan R30, the later ruling, confirms the s and turns the
    line at another base of the window: the R30 test pins the constants); the four
    throws there keep their rules against the shifted outlet (h106 on its 0.06 m block), the left arm's grasp S5's clearances."""
    import gen_throw_motion as gtm
    r = study["r29"]
    rules = r["rules"]
    assert rules["shifts_m"][0] == 0.1 and rules["shifts_m"][-1] == 0.6 and len(rules["shifts_m"]) == 11 and rules["refine_m"] == 0.01
    assert rules["angles_deg"] == [float(a) for a in range(0, 91, 5)] and rules["spacing_m"] == 0.5334
    assert rules["tags"] == ["h093", "h097", "h100", "h106"] and rules["blocks_m"] == {"h093": 0.0, "h097": 0.0, "h100": 0.0, "h106": 0.06}
    assert "upstream" in rules["order"] and "not tried" in rules["order"]
    c = r["chosen"]
    assert c is not None, "the scan found no s <= 0.60 m: the hand-back says the nearest miss"
    base = (1.50, 0.40, 0.40)                                            # the R26 best: the R29 scan's thrower
    assert tuple(c["thrower_base"]) == base and c["shift_m"] == gtm.RIG_JET_SHIFT_M == 0.20
    assert c["angle_deg"] == 45.0 and c["yaw_deg"] == 45.0 and c["smallest_margin_deg"] == pytest.approx(10.3, abs=0.05)
    assert c["yaw_deg"] == pytest.approx(gtm.rig_facing_deg(base, c["angle_deg"], c["shift_m"]), abs=1e-9)
    assert np.asarray(c["left_base"]) == pytest.approx(gtm.rig_left_base(base, c["angle_deg"]), abs=1e-9)
    assert c["outlet_x_m"] == pytest.approx(0.675 + c["shift_m"]) and c["plume_to_crossing_m"] == pytest.approx(1.29 - c["shift_m"])
    entry = [e for e in r["bases_tried"] if tuple(e["base"]) == base and "rows" in e][0]
    assert entry["solving_shift_m"] == c["shift_m"] and entry["first_solving_shift_m"] == 0.20     # the coarse 0.20 solves, 0.16-0.19 fail
    rows = entry["rows"]
    assert not any(row.get("feasible") for row in rows if row["shift_m"] < c["shift_m"] - 1e-9)
    assert {row["shift_m"] for row in rows} >= {0.1, 0.15, 0.2, 0.16, 0.17, 0.18, 0.19}
    assert all(not row.get("feasible") for row in rows if row["angle_deg"] == 45.0 and row["shift_m"] in (0.16, 0.17, 0.18, 0.19))
    at = [row for row in rows if abs(row["shift_m"] - c["shift_m"]) < 1e-9 and row.get("feasible")]
    assert at and max(row["smallest_margin_deg"] for row in at) == c["smallest_margin_deg"]
    for row in rows:
        assert row["left_base"] == pytest.approx(gtm.rig_left_base(base, row["angle_deg"]), abs=1e-9)
        assert row["yaw_deg"] == pytest.approx(gtm.rig_facing_deg(base, row["angle_deg"], row["shift_m"]), abs=1e-9)
        assert row["yaw_deg"] == pytest.approx(180.0 if row["angle_deg"] == 90.0 else 90.0 - row["angle_deg"], abs=1e-9)   # the +y normal
        assert row["thrower_feasible"] == all(m["feasible"] for m in row["throws"].values())
        if row.get("feasible"):
            assert row["thrower_feasible"] and row["left"]["chosen"]["feasible"]
    for tag, m in c["throws"].items():
        assert m["feasible"] and m["arm_margin_deg_min"] >= 10.0 and m["jet_shift_m"] == c["shift_m"]
        assert m["arm_axis_until_release_m"] is None or m["arm_axis_until_release_m"] >= 0.10
        assert m["dryer_mesh_m_min"] >= 0.10 and m["arm_above_table_m_min"] >= 0.02 and m["elbow_rise_m_min"] >= 0.0
        assert m["hand_axis_after_release_m"] is not None and 0.0 < m["hand_axis_after_release_m"] < 0.10
    assert c["throws"]["h106"]["arm_margin_deg_min"] == pytest.approx(c["throws"]["h100"]["arm_margin_deg_min"], abs=0.01)   # the problem translated
    g = c["left"]["chosen"]
    assert g["feasible"] and g["wrist_error_mm"] < 1.0 and g["wrist_error_deg"] < 0.5 and g["right_arm_m"] >= 0.11
    assert (g["jet_m"] is None or g["jet_m"] >= 0.16) and g["arm_dryer_m"] >= 0.008 and g["above_table_m"] >= 0.002
    assert c["smallest_margin_deg"] == pytest.approx(min(c["thrower_arm_margin_deg_min"], g["joint_margin_deg"]))
    assert c["smallest_margin_deg"] >= 10.0       # the dryer's arm's 10.3 deg under the corrected facing (the first version's 2.8 at s 0.24 is gone)
    with open(os.path.join(HERE, "..", "..", "handoff", "s8", "rig-placement-study.md"), encoding="utf-8") as f:
        md = f.read()
    assert "## The jet shifted (R29)" in md and "**Chosen (R29):** s = 0.20 m" in md and "**The facing corrected (the review of 517b692).**" in md


# ------------------------------------------------------------------------------------------- the margin scan (R30)
def test_the_r30_scan_decided_by_its_rule_and_the_tools_follow(study):
    """The record's r30 section (rig_placement_study.py --r30, the slices merged): s 0.20-0.30 in 0.01, the angle 30-60 in 5, the three
    families (the R26 window's bases at their level, the pair on a plate, the dryer's arm on a block); every row's verdict follows its
    numbers; the decision is R30 (b)'s applied to the rows: the smallest s with both arms' smallest margin >= 10 deg (ties: the largest
    margin, then the family 2 over 3 over 1), else the largest margin if it betters the built 2.8 deg by 5, else the built placement;
    the record's "chosen" and "decision" are the rule's pick; the controller's ruling R31 (r30["ruling"]) calls the two s = 0.20 rows a
    tie (within 1 deg on the scan's grid) and gives it to the unmoved thrower: gen_throw_motion's constants (the shift, the angle, the
    yaw, the plate, the left block, the base, the blocks) are the ruling's built row, not the rule's pick."""
    import gen_throw_motion as gtm
    r = study["r30"]
    ru = r["rules"]
    assert ru["shifts_m"][0] == 0.2 and ru["shifts_m"][-1] == 0.3 and len(ru["shifts_m"]) == 11
    assert ru["angles_deg"] == [30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0] and ru["plates_m"] == [0.05, 0.1] and ru["left_blocks_m"] == [0.05, 0.1]
    assert ru["margin_deg"] == 10.0 and ru["built"] == {"shift_m": 0.24, "angle_deg": 45.0, "smallest_margin_deg": 2.8} and ru["better_by_deg"] == 5.0
    fams = {e["family"] for e in r["candidates"]}
    assert fams == {1, 2, 3} and sum(e["family"] == 1 for e in r["candidates"]) == 12
    assert sum(e["family"] == 2 for e in r["candidates"]) == 2 and sum(e["family"] == 3 for e in r["candidates"]) == 2
    rows = [row for e in r["candidates"] for row in e.get("rows", [])]
    assert rows and all(row["shift_m"] in ru["shifts_m"] and row["angle_deg"] in ru["angles_deg"] for row in rows)
    for row in rows:
        tb = row["thrower_base"]
        assert row["left_base"][:2] == pytest.approx(gtm.rig_left_base(tb, row["angle_deg"], 0.5334, level=0.0)[:2], abs=1e-9)
        assert row["left_base"][2] == pytest.approx(0.40 + row["plate_h_m"] + row["left_block_h_m"], abs=1e-12)
        assert row["yaw_deg"] == pytest.approx(gtm.rig_facing_deg(tb, row["angle_deg"], row["shift_m"]), abs=1e-9)
        assert row["thrower_feasible"] == all(m["feasible"] for m in row["throws"].values())
        if row.get("feasible"):
            assert row["thrower_feasible"] and row["thrower_arm_margin_deg_min"] >= 10.0 and row["left_best_margin"]["feasible"]
            assert row["smallest_margin_deg"] == pytest.approx(min(row["thrower_arm_margin_deg_min"], row["left_best_margin"]["joint_margin_deg"]))
        for m in row["throws"].values():
            if m.get("arm_margin_deg_min") is not None and m.get("dryer_mesh_m_min") is not None:
                assert m["feasible"] == (m["wrist_err_mm_max"] < 1e-2 and m["arm_margin_deg_min"] >= 10.0 and m["elbow_rise_m_min"] >= 0.0
                                         and (m["arm_axis_until_release_m"] is None or m["arm_axis_until_release_m"] >= 0.10)
                                         and m["dryer_mesh_m_min"] >= 0.10 and m["arm_above_table_m_min"] >= 0.02)
    feasible = [row for row in rows if row.get("feasible")]
    assert len(r["feasible"]) == len(feasible)
    pref = {2: 0, 3: 1, 1: 2}
    good = [row for row in feasible if row["smallest_margin_deg"] >= 10.0]
    if good:
        s_min = min(row["shift_m"] for row in good)
        at = [row for row in good if abs(row["shift_m"] - s_min) < 1e-9]
        want = max(at, key=lambda row: (round(row["smallest_margin_deg"], 6), -pref[row["family"]]))
        assert "reaches 10 deg" in r["decision"]
    elif feasible and max(row["smallest_margin_deg"] for row in feasible) >= 2.8 + 5.0:
        want = max(feasible, key=lambda row: (round(row["smallest_margin_deg"], 6), -pref[row["family"]], -row["shift_m"]))
        assert "exceeds the built" in r["decision"]
    else:
        want = None
        assert "the built placement s = 0.24 m, 45 deg stands" in r["decision"]
    c = r["chosen"]                                                      # the rule's pick (R30 (b) as written)
    assert want is not None and c is not None
    assert (c["family"], c["shift_m"], c["angle_deg"]) == (want["family"], want["shift_m"], want["angle_deg"]) == (1, 0.2, 50.0)
    assert c["smallest_margin_deg"] == pytest.approx(want["smallest_margin_deg"]) and tuple(c["thrower_base"][:2]) == (1.48, 0.37)
    ru31 = r["ruling"]                                                   # the controller's ruling R31: the tie goes to the unmoved thrower
    b = ru31["built"]
    assert ru31["id"] == "R31" and ru31["tie_deg"] == 1.0 and len(ru31["why"]) == 3 and "unmoved" in ru31["rule"]
    assert b["feasible"] and b["family"] == 1 and b["shift_m"] == c["shift_m"] == 0.2 and b["angle_deg"] == 45.0 and b["yaw_deg"] == 45.0
    assert tuple(b["thrower_base"]) == (1.50, 0.40, 0.40) and b["thrower_level_m"] == 0.0 and b["h106_block_m"] == 0.06
    assert b["smallest_margin_deg"] >= 10.0 and 0.0 < c["smallest_margin_deg"] - b["smallest_margin_deg"] < ru31["tie_deg"]
    assert ru31["margin_gap_deg"] == pytest.approx(c["smallest_margin_deg"] - b["smallest_margin_deg"], abs=1e-6)
    assert b["left_best_margin"]["joint_margin_deg"] == pytest.approx(b["smallest_margin_deg"]) and b["thrower_arm_margin_deg_min"] == pytest.approx(17.3, abs=0.05)
    assert b in [row for e in r["candidates"] for row in e.get("rows", [])]
    assert gtm.RIG_JET_SHIFT_M == b["shift_m"] and gtm.RIG_LINE_ANGLE_DEG == b["angle_deg"] and gtm.RIG_YAW_DEG == pytest.approx(b["yaw_deg"])
    assert gtm.RIG_PLATE_H == b["plate_h_m"] and gtm.RIG_LEFT_BLOCK_H == b["left_block_h_m"]
    assert gtm.RIG_BASE == (b["thrower_base"][0], b["thrower_base"][1], 0.40)
    assert gtm.RIG_BLOCK_H_OF["h100"] + gtm.RIG_PLATE_H == pytest.approx(b["thrower_level_m"], abs=1e-12)
    assert gtm.RIG_BLOCK_H_OF["h106"] + gtm.RIG_PLATE_H == pytest.approx(b["h106_block_m"], abs=1e-12)
    assert np.asarray(gtm.rig_left_base()) == pytest.approx(b["left_base"], abs=1e-9)
    with open(os.path.join(HERE, "..", "..", "handoff", "s8", "rig-placement-study.md"), encoding="utf-8") as f:
        md = f.read()
    assert "## The margin scan (R30)" in md and "**Decision:** " + r["decision"] in md and "**The ruling (R31).**" in md


def test_the_plumes_measured_edge_record():
    """asset/aero/plume_edge_rig.json (tool/plane/plume_edge.py, R32 (b)): the crossing scan's h100 run read at frames before the plane
    arrives, the speed threshold 1.0 m/s, the stations every 0.05 m from the outlet to 1.3 m downstream, the rig's curve the scan's
    shifted by RIG_JET_SHIFT_M; the envelope is the largest per-frame edge per station (held where no frame had one); the per-ray edge is
    the first crossing outward from the axis."""
    import gen_throw_motion as gtm
    with open(os.path.join(ASSET, "plume_edge_rig.json")) as f:
        pe = json.load(f)
    assert pe["threshold_m_s"] == 1.0 and pe["run"].endswith("output/s8/cross/h100") and pe["probe"]["n_azimuth"] == 8 and pe["probe"]["dr_m"] == 0.005
    xs = pe["scan"]["x_m"]
    assert xs[0] == 0.675 and len(xs) == 27 and np.allclose(np.diff(xs), 0.05) and xs[-1] == pytest.approx(0.675 + 1.3)
    assert pe["rig"]["shift_m"] == gtm.RIG_JET_SHIFT_M and np.allclose(np.asarray(pe["rig"]["x_m"]) - np.asarray(xs), gtm.RIG_JET_SHIFT_M)
    assert pe["rig"]["outlet_x_m"] == pytest.approx(0.675 + gtm.RIG_JET_SHIFT_M) and pe["rig"]["keep_out_margin_m"] == 0.05
    frames = pe["frames"]
    assert [fr["frame"] for fr in frames] == [100, 120, 136, 160, 196] and all(fr["t_s"] == pytest.approx(fr["frame"] * 0.005) for fr in frames)
    env = pe["rig"]["edge_radius_m"]
    assert env == pe["scan"]["envelope_edge_m"]
    for i in range(len(xs)):
        es = [fr["rows"][i]["edge_m"] for fr in frames if fr["rows"][i]["edge_m"] is not None]
        if es:
            assert env[i] == pytest.approx(max(es)) and not pe["scan"]["envelope_held"][i]
        else:
            assert pe["scan"]["envelope_held"][i]
    assert env[0] is None and all(0.02 < e < 0.2 for e in env[1:])                      # the outlet's own station holds no air cell
    for fr in frames:
        for row in fr["rows"]:
            for e in row["edge_per_ray_m"]:
                assert e is None or 0.0 < e <= pe["probe"]["r_max_m"] + 1e-9
    assert all(np.diff([e for e in env[1:]]) >= -0.02)                                   # the envelope widens downstream, within a step


def test_the_r32_section_records_the_grasp_the_edge_and_the_bench(study):
    """The record's r32 (rig_placement_study.py --r32): the plume's edge (the record's curve), the natural grasp of the built pose, the
    placement standing at the built row (R32 (c)), the bench's corners, the clearances of every bake against it."""
    import gen_throw_motion as gtm
    r = study["r32"]
    with open(os.path.join(ASSET, "plume_edge_rig.json")) as f:
        pe = json.load(f)
    with open(os.path.join(ASSET, "dryer_arm_report_rig.json")) as f:
        pose = json.load(f)
    assert r["plume_edge"]["edge_radius_m"] == pe["rig"]["edge_radius_m"] and r["plume_edge"]["rig_x_m"] == pe["rig"]["x_m"]
    g = r["grasp"]
    assert g["ysign"] == 1 and g["thumb"]["ok"] and g["joint_margin_deg"] >= 10.0 and g["jet_margin_m"] >= 0.0
    assert (g["roll_deg"], g["slide_m"], g["fingers_on_handle"]) == (pose["grip"]["roll_deg"], pose["grip"]["slide_m"], pose["grip"]["fingers_on_handle"])
    assert r["placement"]["stands"] and r["placement"]["row"]["shift_m"] == gtm.RIG_JET_SHIFT_M and r["placement"]["row"]["angle_deg"] == gtm.RIG_LINE_ANGLE_DEG
    assert tuple(r["placement"]["row"]["thrower_base"]) == gtm.RIG_BASE
    b = r["bench"]
    assert (b["top_along_m"], b["top_across_m"]) == (1.27, 0.762) and b["back_half_width_m"] == pytest.approx(0.035, abs=1e-3) and len(b["top_corners_m"]) == 4
    assert b["top_z_m"] == pytest.approx(0.4063, abs=1e-4) and abs(b["edge_coincidence"]["right_m"]) <= 0.001 and b["block_h106_on_top"]
    for tag in RIG_FAMILY:                                                    # the record keeps the four holds
        c = r["clearances"][tag]
        assert c["flight_table_m"] >= 0.05 and c["right_arm_above_table_m"] >= 0.02 and c["left_arm_above_table_m"] >= 0.0
        assert c["left_jet_edge_margin_m"] >= 0.0 and c["left_hand_dryer_m"] > 0.0
    with open(os.path.join(HERE, "..", "..", "handoff", "s8", "rig-placement-study.md"), encoding="utf-8") as f:
        md = f.read()
    assert "## The grasp and the table (R32)" in md and "**The placement (R32 (c)).** The built row stands" in md
