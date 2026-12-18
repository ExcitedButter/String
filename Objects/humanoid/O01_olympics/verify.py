"""Re-score the requested case or suite. Optional fresh native simulation of both players."""

import argparse
from hashlib import sha256
from pathlib import Path

from play import IDEA, ROOT, read_json, require, digest, atomic_json, verify_run

import numpy as np

from olympic_checks import evaluate, plain
from guard_checks import defend_report, crosscheck
from match_court import block, assemble, play_court


def paired_inputs(path, trial, opponent, court):
    xml = (path / "scene.xml").read_bytes()
    qa, va, ua, ta = block(trial)
    qb, vb, ub, tb = block(opponent)
    u = np.c_[ua, ub]
    scene = assemble((trial / "scene.xml").read_text(), np.r_[qa[0], qb[0]], np.r_[va[0], vb[0]], u[0])
    require(
        np.array_equal(ta, tb)
        and scene.encode() == xml
        and sha256(xml).hexdigest() == court["scene_sha256"],
        "Unexpected opposing rig",
    )
    sample = path / "trajectory.npz"
    require(sha256(sample.read_bytes()).hexdigest() == court["samples_sha256"], "Changed native samples")
    with np.load(sample, allow_pickle=False) as f:
        q = f["qpos"]
        v = f["qvel"]
        close = f["clearance_capped_m"]
        require(
            np.array_equal(u, f["targets_rad"]) and digest(u) == court["targets_sha256"],
            "Changed dual targets",
        )
        require(
            np.array_equal(f["time_s"], ta)
            and q.shape == (len(ta), 235)
            and v.shape == (len(ta), 232)
            and close.shape == (len(u) * 8, 2)
            and np.isfinite(q).all()
            and np.isfinite(v).all(),
            "Paired trajectory shape",
        )
        require(np.array_equal(q[0], np.r_[qa[0], qb[0]]) and not v[0].any(), "Changed paired reset")
        require(
            np.max(abs(q - np.c_[qa, qb])) < 0.0002 and np.max(abs(v - np.c_[va, vb])) < 0.005,
            "Paired solver disagreement",
        )
        for j, record in enumerate(court["closest"]):
            require(
                record["gap_m"] == float(np.min(close[:, j]))
                and record["at_s"] == 0.00025 * np.argmin(close[:, j]),
                "Incorrect inter-player distance record",
            )
        require(
            np.max(abs(np.linalg.norm(q[:, 150:153] - qa[:, 150:153], axis=1))) < 0.0001, "Wrong free ball"
        )


def check(root, replay=None):
    root = Path(root).resolve(strict=True)
    summary = read_json(root / "suite.json")
    recipe = read_json(IDEA)
    names = list(recipe["tasks"])
    requested = list(summary["tasks"])
    require(
        summary.get("passed")
        and (sorted(requested) == sorted(names) or (len(requested) == 1 and requested[0] in names)),
        "Incomplete suite",
    )
    require(set(requested) == {m for m in names if (root / m).exists()}, "Unreported trial")
    require(replay is None or "duel" in requested, "Court replay requires the duel")
    for mode in requested:
        dest = root / mode
        trial = dest / "trial"
        if recipe["tasks"][mode]["first"]:
            require(
                verify_run(root / (mode + "-start") / "trial")["numerically_verified"], "Approach invalid"
            )
        score = evaluate(trial, mode, recipe)
        require(score["passed"] and score == read_json(dest / "score.json"), "Score mismatch for " + mode)
        checks = score["checks"]
        if mode == "duel":
            opponent = dest / "guard/trial"
            guard = defend_report(opponent)
            require(guard["passed"] and guard == read_json(dest / "guard/score.json"), "Opponent mismatch")
            path = dest / "paired"
            receipt = read_json(path / "report.json")
            paired_inputs(path, trial, opponent, receipt)
            match = crosscheck(trial, opponent, score, guard, receipt, path)
            require(
                match["passed"] and match == read_json(dest / "match.json"), "Duel verification failed"
            )
            checks = match["checks"]
            if replay is not None:
                path = Path(replay).resolve()
                require(not path.exists() and not path.is_relative_to(ROOT), "Use a fresh external folder")
                rerun = plain(play_court(trial, opponent, path))
                paired_inputs(path, trial, opponent, rerun)
                fresh = crosscheck(trial, opponent, score, guard, rerun, path)
                require(
                    fresh["passed"] and abs(fresh["centre_error_m"] - match["centre_error_m"]) < 0.0001,
                    "Reintegration failed",
                )
                atomic_json(path / "report.json", rerun)
                atomic_json(path / "match.json", fresh)
        require(checks == summary["tasks"][mode], "Suite summary changed for " + mode)
        print(mode, "OK", score["steps"], "steps", score["rebounds"], "bounces", flush=True)
    return requested


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", type=Path)
    parser.add_argument("--replay-court", type=Path)
    args = parser.parse_args()
    check(args.suite, args.replay_court)
