"""Tests of tool/plane/compare_glide.py (S7 section 3.2): the quantities of a check_glide result, the tolerances with and without
2 delta_base, the verdict, and the repeat rule. No run, no GPU."""
from __future__ import annotations

import copy
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import compare_glide as cg  # noqa: E402


def result(dx=(0.277, 0.553, 0.829, 1.109), lost=(0.005, 0.052, 0.120, 0.198), pitch=(2.4, -0.8, -3.1, -4.7)):
    c0 = [1.378, 1.500, 1.266]
    traj = [dict(t=0.0, com=list(c0), pitch=5.09)]
    for t, a, b, p in zip((0.1, 0.2, 0.3, 0.4), dx, lost, pitch):
        traj.append(dict(t=t, com=[c0[0] + a, c0[1], c0[2] - b], pitch=p))
    return dict(release=dict(com=c0, v=[2.7893, -0.0003, 0.2388], pitch_deg=5.09), trajectory=traj, t_from=1.05, end_t=1.31,
                end_reason="landing", end=dict(com=[5.485, 2.294, 0.07]), glide_ratio=3.589, pitch_min_deg=-10.9, pitch_max_deg=5.1,
                pitch_dev_max_deg=16.0, verdict="PASS", pitch_in_band=True)


def test_identical_runs_pass_every_quantity():
    out = cg.compare(result(), result(), None)
    assert out["verdict"] == "PASS" and all(r["ok"] for r in out["rows"])
    assert {r["quantity"] for r in out["rows"]} >= {"v_release", "pitch_release", "dx@0.1", "lost@0.4", "pitch@0.3", "touchdown_t",
                                                     "touchdown_xy", "glide_ratio", "pitch_dev_max"}


def test_each_tolerance_of_section_3_2():
    ref = result()
    run = result(dx=(0.277, 0.553, 0.829, 1.121))                     # 12 mm at 0.4 s: over 10 mm
    rows = {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}
    assert not rows["dx@0.4"]["ok"] and rows["dx@0.3"]["ok"]
    run = result()
    run["release"]["v"][2] += 0.006                                     # 6 mm/s in v_z: over 5 mm/s
    assert not {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}["v_release"]["ok"]
    run = result()
    run["glide_ratio"] = 3.589 * 1.06                                  # 6 %: over 5 %
    assert not {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}["glide_ratio"]["ok"]
    run = result()
    run["end_t"] += 0.05                                               # 50 ms: within 60 ms
    assert {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}["touchdown_t"]["ok"]


def test_two_delta_base_widens_a_tolerance():
    ref, run = result(), result(dx=(0.277, 0.553, 0.829, 1.121))
    delta = {"dx@0.4": 0.007}                                          # 2 x 7 mm = 14 mm > 12 mm
    rows = {r["quantity"]: r for r in cg.compare(run, ref, delta)["rows"]}
    assert rows["dx@0.4"]["ok"] and rows["dx@0.4"]["tolerance"] == pytest.approx(0.014)


def test_a_failed_check_glide_fails_the_verdict():
    run = result()
    run["verdict"] = "FAIL"
    assert cg.compare(run, result(), None)["verdict"] == "FAIL"


def test_repeat_rule_straddle_is_a_finding_not_a_pass():
    ref = result()
    a, b = result(dx=(0.277, 0.553, 0.829, 1.121)), result(dx=(0.277, 0.553, 0.829, 1.097))   # +12 mm and -12 mm
    out = cg.repeat_rule(cg.compare(a, ref, None), cg.compare(b, ref, None))
    assert out["dx@0.4"] == "finding"
    a2 = result(dx=(0.277, 0.553, 0.829, 1.122))
    out = cg.repeat_rule(cg.compare(a, ref, None), cg.compare(a2, ref, None))                # both above: a failure
    assert out["dx@0.4"] == "fail" and out["dx@0.1"] == "pass"


def test_cli_second_run_applies_the_repeat_rule(tmp_path, monkeypatch):
    """--second RUN2: each quantity's repeat-rule outcome in the JSON; exit 0 only when none is "fail" (S7 section 3.2)"""
    import json
    runs = {"A": result(), "B": result(dx=(0.280, 0.556, 0.832, 1.112)), "C": result(dx=(0.300, 0.553, 0.829, 1.109)), "REF": result()}
    monkeypatch.setattr(cg, "analyse", lambda d: copy.deepcopy(runs[os.path.basename(d)]))
    rc = cg.main(["A", "--ref", "REF", "--second", "B", "--json", str(tmp_path / "ab.json")])
    out = json.load(open(tmp_path / "ab.json", encoding="utf-8"))
    assert rc == 0 and set(out["repeat"].values()) == {"pass"}
    rc = cg.main(["C", "--ref", "REF", "--second", "C", "--json", str(tmp_path / "cc.json")])   # 23 mm off at 0.1 s, twice
    out = json.load(open(tmp_path / "cc.json", encoding="utf-8"))
    assert rc == 1 and "fail" in out["repeat"].values()


def test_a_difference_equal_to_its_tolerance_is_within():
    """the touchdown is a whole number of frames: 12 frames of 5 ms early (2.31 against 2.37 s) is the table's 0.06 s exactly, which
    the doubles read 0.06000000000000005; within (<=), as section 3.2's +-0.06 s says; 13 frames are not"""
    ref = result()
    ref["t_from"], ref["end_t"] = 1.05, 1.32                          # 2.37 s
    run = result()
    run["t_from"], run["end_t"] = 1.05, 1.26                          # 2.31 s
    rows = {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}
    assert rows["touchdown_t"]["diff"] > 0.06 and rows["touchdown_t"]["ok"]
    run["end_t"] = 1.255                                               # 2.305 s: 65 ms
    assert not {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}["touchdown_t"]["ok"]


def test_cli_second_fails_on_either_runs_check_glide_or_pitch_band(tmp_path, monkeypatch):
    """--second: every quantity "pass" but run 2's check_glide FAIL, or run 1's pitch band left, exits 1 (Task 18's ruling 2); the
    repeat outcomes stay "pass" in the JSON and the verdict says FAIL"""
    import json
    bad = result()
    bad["verdict"] = "FAIL"
    left = result()
    left["pitch_in_band"] = False
    runs = {"A": result(), "BAD": bad, "LEFT": left, "REF": result()}
    monkeypatch.setattr(cg, "analyse", lambda d: copy.deepcopy(runs[os.path.basename(d)]))
    for first, second in (("A", "BAD"), ("LEFT", "A")):
        p = tmp_path / f"{first}_{second}.json"
        rc = cg.main([first, "--ref", "REF", "--second", second, "--json", str(p)])
        out = json.load(open(p, encoding="utf-8"))
        assert rc == 1 and set(out["repeat"].values()) == {"pass"} and out["repeat_verdict"] == "FAIL"
    rc = cg.main(["A", "--ref", "REF", "--second", "A", "--json", str(tmp_path / "aa.json")])
    assert rc == 0


def test_the_roundoff_allowance_is_a_few_ulps():
    """ROUNDOFF absorbs the doubles' rounding of an exact tie (8e-16 relative), not a real excess: 1e-10 over the tolerance fails"""
    assert cg.ROUNDOFF <= 1e-12
    ref, run = result(), result()
    run["end_t"] = ref["end_t"] - 0.06 * (1.0 + 1e-10)                   # 1e-10 relative over 0.06 s
    assert not {r["quantity"]: r for r in cg.compare(run, ref, None)["rows"]}["touchdown_t"]["ok"]
