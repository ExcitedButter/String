"""O01.drive-response. Generate actions with a causal predictor or a frozen baseline.

Only the scene generator receives the perturbation. The predictor receives
the nominal model and commands, fitted response data, and delayed ball poses.
"""

import argparse
import json
import os
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

if __name__ == "__main__":
    for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[name] = "1"

import drive
import drive_predictor
import pose_control
import numpy as np
from harness.io import read_json, atomic_json
from harness.humanoid import bind_task, feedback
from harness.humanoid.program import load_task, read_targets
from harness.humanoid.job import verify_run
from harness.humanoid.model import inspect_scene
from score_drive import score_motion
from soft_shot import require, digest

HERE = Path(__file__).resolve().parent
RESPONSE = HERE / "drive_response.json"
RIG = drive.gather.advance.RIG
ID = "O01.drive-response"


def displacement(seed):
    require(type(seed) is int and 0 <= seed < 2**32, "Expected a 32-bit nonnegative integer seed")
    return np.random.default_rng(seed).uniform(-1, 1, 3) * 0.5


def place_ball(xml, offset_mm):
    delta = np.asarray(offset_mm, dtype=float)
    require(
        delta.shape == (3,) and np.isfinite(delta).all() and abs(delta).max() <= 0.5,
        "Ball displacement outside the study envelope",
    )
    tree = ET.fromstring(xml)
    key = tree.find("keyframe/key")
    q = np.fromstring(key.get("qpos"), sep=" ")
    require(q.shape == (157,), "Expected the nominal moving G1 + W02 drive")
    q[-7:-4] += delta * 0.001
    key.set("qpos", " ".join(format(x, ".17g") for x in q))
    return ET.tostring(tree, encoding="unicode")


class Fixed:
    """Same schedule and sensor transport. The output is independent of every pose."""

    def __init__(self, predictor):
        self.u = predictor.u
        self.windows = predictor.windows
        self.report = []

    def __call__(self, at, observation):
        i = len(self.report)
        require(i < len(self.windows) and at == self.windows[i]["at"], "Wrong baseline request")
        self.report.append(dict(window=i + 1, at=at, peak_correction_rad=0.0))
        return self.u[at : self.windows[i]["end"], 43:50].copy()


def policy(nominal, fixed):
    cfg = read_json(RESPONSE)
    scene = nominal / "scene.xml"
    require(sha256(scene.read_bytes()).hexdigest() == cfg["model_sha256"], "Unexpected nominal model")
    m, info = inspect_scene(RIG, scene)
    require(info["joints"][43:50] == info["groups"]["right_arm"], "Arm binding mismatch")
    plan, dt = read_targets(nominal / "actions.npz", info["joints"])
    require(
        dt == cfg["period_s"] == 0.002 and digest(plan) == cfg["commands_sha256"], "Changed command plan"
    )
    pred = drive_predictor.Predictor(m, plan, cfg)
    return Fixed(pred) if fixed else pred


def generate(model, dest, seed=7, fixed=False):
    dest = dest.resolve()
    require(
        not dest.is_relative_to(drive.soft_shot.ROOT) and not dest.exists(),
        "Use a fresh external directory",
    )
    offset = displacement(seed)
    dest.mkdir(parents=True, exist_ok=False)
    nominal = dest / "nominal"
    drive.build(model, nominal)
    task, raw = load_task(nominal / "task.json")
    require(task["task_id"] == "O01.drive", "Expected a nominal drive")
    scene = dest / "scene.xml"
    scene.write_text(place_ball((nominal / "scene.xml").read_text(), offset))
    condition = dest / "condition.json"
    atomic_json(condition, dict(seed=seed, offset_mm=offset.tolist(), fixed=fixed))
    actor = policy(nominal, fixed)
    commands, files = feedback.generate(
        dest / "synth",
        rig=RIG,
        scene=scene,
        plan=nominal / "actions.npz",
        sensor="ball",
        windows=actor.windows,
        policy=actor,
    )
    calibration = dest / "decisions.json"
    atomic_json(calibration, actor.report)
    with np.load(commands, allow_pickle=False) as data:
        issued = data["targets_rad"]
    desc = dict(
        task=ID,
        variant="drive-fixed" if fixed else "drive-feedback",
        axes=71,
        command_samples=len(issued),
        dt_s=0.002,
        integration_dt_s=0.00025,
        stride=8,
        learned_policy=None,
        low_level_feedback="joint angle and velocity",
        policy_feedback_ticks=[] if fixed else [r["at"] for r in actor.windows],
        sensor="ball xyz wxyz",
        samples_per_window=4,
        sample_age_s=0.010,
        calculation_lead_s=0.006,
        real_time=False,
        delivered_f64le_sha256=digest(issued),
        scene_sha256=sha256(scene.read_bytes()).hexdigest(),
        fixed_extension_s=0.0,
    )
    metadata = dest / "generation.json"
    atomic_json(metadata, desc)
    source = [Path(r["path"]) for r in raw if r["role"] != "rig"]
    source.extend(
        [
            nominal / "task.json",
            metadata,
            calibration,
            condition,
            RESPONSE,
            Path(__file__),
            Path(pose_control.__file__),
            Path(drive_predictor.__file__),
            *files,
        ]
    )
    manifest = bind_task(
        dest / "task.json",
        task_id=ID,
        rig=RIG,
        scene=scene,
        targets=commands,
        controller="Unchanged drive under the same initial displacement"
        if fixed
        else "Right-arm prediction from delayed ball poses",
        sources=list(dict.fromkeys(p.resolve() for p in source)),
    )
    load_task(manifest)
    print("Generated", manifest, desc, flush=True)


def validate(folder):
    trial = folder / "trial"
    condition = read_json(folder / "condition.json")
    require(type(condition.get("fixed")) is bool, "Unknown control condition")
    actor = policy(folder / "nominal", condition["fixed"])
    rec = feedback.validate(folder / "synth", trial, actor)
    require(
        rec["task_id"] == ID and rec["decisions"] == 9 and abs(rec["min_age_s"] - 0.010) < 1e-10,
        "Observation timing or task mismatch",
    )
    decisions = read_json(folder / "decisions.json")
    trace = lambda x: {k: v for k, v in x.items() if k != "elapsed_s"}
    require([trace(s) for s in actor.report] == [trace(s) for s in decisions], "Forecast history mismatch")
    return rec


def check_program(root, u):
    folder = root.parent
    nominal = folder / "nominal"
    cfg = read_json(RESPONSE)
    details = read_json(folder / "generation.json")
    condition = read_json(folder / "condition.json")
    frozen = condition["fixed"]
    offset = displacement(condition["seed"])
    require(
        type(frozen) is bool and np.array_equal(offset, condition["offset_mm"]), "Changed displacement"
    )
    expected = place_ball((nominal / "scene.xml").read_text(), offset)
    require(
        (root / "scene.xml").read_text() == expected
        and sha256(expected.encode()).hexdigest() == details["scene_sha256"],
        "The only allowed initial difference is the ball position",
    )
    require(
        sha256((nominal / "scene.xml").read_bytes()).hexdigest() == cfg["model_sha256"],
        "Nominal home changed",
    )
    setup = verify_run(nominal / "setup/trial")
    require(
        setup["task_id"] == "O01.drive.setup" and setup["numerics"]["steps"] == 5280,
        "Incomplete nominal setup",
    )
    raw = (folder / "synth/plan.bin").read_bytes()
    require(sha256(raw).hexdigest() == cfg["commands_sha256"], "Mismatched baseline")
    base = np.frombuffer(raw, dtype="<f8").reshape(4450, 71)
    proof = read_json(folder / "policy-receipt.json")
    targets = u.astype("<f8").tobytes()
    require(
        proof["causal_policy_match"]
        and proof["observation_match"]
        and proof["decisions"] == 9
        and digest(u) == details["delivered_f64le_sha256"] == proof["target_sha256"]
        and sha256((root / "states.bin").read_bytes()).hexdigest() == proof["state_sha256"]
        and (root / "targets.bin").read_bytes() == targets == (folder / "synth/issued.bin").read_bytes(),
        "Feedback receipt mismatch",
    )
    require(
        u.shape == base.shape and details["variant"] == ("drive-fixed" if frozen else "drive-feedback"),
        "Wrong condition",
    )
    permitted = np.zeros_like(base, dtype=bool)
    if not frozen:
        for r in cfg["strokes"]:
            permitted[r["start"] : r["end"], 43:50] = True
    require(np.array_equal(base[~permitted], u[~permitted]), "Modified an unassigned target")
    return details


def grade(trial):
    # Recompute decisions before calling the common physical score.
    receipt = validate(trial.parent)
    atomic_json(trial.parent / "policy-receipt.json", receipt)
    return score_motion(trial, ID, check_program)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="op", required=True)
    gen = sub.add_parser("generate")
    gen.add_argument("model", type=Path)
    gen.add_argument("out", type=Path)
    gen.add_argument("--seed", type=int, default=7)
    gen.add_argument("--fixed", action="store_true")
    check = sub.add_parser("score")
    check.add_argument("trial", type=Path)
    args = parser.parse_args()
    if args.op == "generate":
        generate(args.model, args.out, args.seed, args.fixed)
    else:
        result = grade(args.trial.resolve(strict=True))
        print(json.dumps(result, allow_nan=False, indent=2, default=lambda x: x.item()))
        raise SystemExit(0 if result["passed"] else 1)
