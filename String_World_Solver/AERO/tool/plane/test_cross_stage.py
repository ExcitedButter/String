"""Tests of S8 phase 2's staged crossing family in the code (doc/aero-s8-jet-cross.md sec. 5, rulings R16, R18 and R19) and of the
committed scenes and key files the generator still writes byte for byte. No GPU.

    uv run --project tool/plane python -m pytest tool/plane/test_cross_stage.py

S8's cleanup (Task 9, the owner's choice of the demo rig_h100, 2026-11-04): phase 2's staged scenes (teaser_cross_<tag>*.json), their
bakes (hand_right_cross_<tag>*, plane_held_cross_<tag>_stage_kf.npy, arm_right_cross_<tag>*, block_cross_<tag>.obj,
hand_meta_cross_<tag>.json), the hand-free crossing scenes and the other phases' scenes were removed with their tests; the staged mode
stays as code (--cross-stage / --cross-stage-set write into --out-dir).

What is proved: the staged family is registered (the scene names, the record's name, the 7 x 4 x 2 m box); the glide bakes' blocks are
what they were; the options hold together; and the committed scenes of S4-S7 and the crossing scan's h100 key file (rig_h100's R27
reference) are byte for byte what the generator writes.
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
import bake_hand  # noqa: E402
import gen_teaser_scene as gts  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
CONFIG = os.path.normpath(os.path.join(HERE, "..", "..", "app", "config", "aero"))
TAGS = ("h100", "h103", "h106", "h109")                    # the staged family in the code (gen_teaser_scene.CROSS_STAGE_TAGS)


def read_text(path):
    with open(path, encoding="ascii", newline="") as f:
        return f.read().replace("\r\n", "\n")


# ------------------------------------------------------------------------------------------------- the family
def test_the_family_is_registered():
    for t in TAGS:
        fam = gts.glide_family(f"cross_{t}")
        assert fam == (f"cross_{t}", {"teaser": f"teaser_cross_{t}.json", "shell_only": f"teaser_cross_{t}_shell_only.json"},
                       f"hand_meta_cross_{t}.json")
        assert gts.default_tiles(fam) == gts.CROSS_DOMAIN_TILES == (7, 4, 2) and gts.cross_stage_tag(fam) == t
    assert gts.CROSS_STAGE_TAGS == TAGS and gts.cross_stage_tag(gts.glide_family("glide3")) is None and gts.cross_stage_tag(None) is None
    assert gts.default_tiles(gts.glide_family("glide3")) == (7, 3, 2)                 # the glide family's boxes are what they were
    with pytest.raises(gts.SceneError):
        gts.glide_family("cross_h101")


# ------------------------------------------------------------------------------------------------- the bakes (R18)
def test_the_glide_bakes_blocks_are_what_they_were():
    """block_side keeps the glide2 and glide3 blocks at 0.2 m (their footprints fit), and their committed records say so."""
    for name in ("hand_meta_glide2.json", "hand_meta_glide3.json"):
        with open(os.path.join(ASSET, name)) as f:
            m = json.load(f)
        side, note = bake_hand.block_side(np.array(m["base"]["position_m"][:2]), np.array(m["pedestal"]["base_xy_min_m"]),
                                          np.array(m["pedestal"]["base_xy_max_m"]))
        assert (side, note) == (0.2, None) and m["block"]["side_m"] == 0.2 and "side_note" not in m["block"]


# ------------------------------------------------------------------------------------------------- the tool
def test_the_options_hold_together(tmp_path):
    never = tmp_path / "never"
    for bad in (["--cross-stage"], ["--cross-stage", "--cross-tag", "h101"], ["--cross-stage", "--cross-tag", "h100_u6"],
                ["--cross-stage", "--cross-tag", "h103", "--cross-stage-set"], ["--cross-stage-set", "--cross-tag", "h103"],
                ["--cross-stage", "--cross-tag", "h103", "--domain-tiles", "7,4,2"], ["--cross-stage-set", "--glide3"],
                ["--cross-stage-set", "--all"], ["--cross-stage-set", "--no-air"], ["--cross-stage-set", "--fine-level", "5"],
                ["--cross-stage-set", "--clip-mass", "1.94"], ["--cross-stage-set", "--dt", "0.001"], ["--cross-stage-set", "--cross-set"],
                ["--cross-stage", "--cross-tag", "h103", "--cross-hold", "1,0.65,1.03"], ["--cross-stage-set", "--jet-set"],
                ["--cross-stage-set", "--launch"], ["--cross-tag", "h103"]):
        with pytest.raises(SystemExit):
            gts.main(bad + ["--out-dir", str(never)])
    assert not never.exists()


# ------------------------------------------------------------------------------- the older scenes and assets, byte for byte
def test_the_committed_scenes_of_s4_to_s8_are_what_the_generator_writes(tmp_path):
    """R14: the generator's other modes still write the committed scenes and key files byte for byte (line ends aside): S4's three,
    the glide family's six, the launch set, and of the crossing set the h100 key file the demo's rig_h100 proves its throw against
    (R27; the rest of the crossing set was removed in S8's cleanup and is written here without a committed counterpart)."""
    d = tmp_path / "old"
    jobs = [(["--all"], ["teaser.json", "teaser_shell_only.json", "plane_freefall.json"]),
            (["--glide", "--all"], ["teaser_glide.json", "teaser_glide_shell_only.json"]),
            (["--glide2", "--all"], ["teaser_glide2.json", "teaser_glide2_shell_only.json"]),
            (["--glide3", "--all"], ["teaser_glide3.json", "teaser_glide3_shell_only.json"]),
            (["--launch-set"], ["launch_e1.json", "launch_e2.json", "launch_e3.json"]),
            (["--cross-set", "--cross-key-dir", str(d / "keys")], [])]
    for args, names in jobs:
        assert gts.main(args + ["--out-dir", str(d)]) == 0
        for name in names:
            assert read_text(str(d / name)) == read_text(os.path.join(CONFIG, name)), name
    with open(d / "keys" / "plane_held_cross_h100_kf.npy", "rb") as a, open(os.path.join(ASSET, "plane_held_cross_h100_kf.npy"), "rb") as b:
        assert a.read() == b.read()
