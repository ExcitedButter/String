"""Run a separate net-contact sensitivity experiment with the drive controller.

The ball, robot, control code and net dynamics are shared with drive-response.
Only the initial contact impedance and its ramp width on the 36 cords change.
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

import numpy as np
import drive_response as base
from harness.io import read_json, atomic_json
from harness.humanoid import bind_task, feedback
from harness.humanoid.program import load_task
from harness.humanoid.job import verify_run
from soft_shot import require, digest
from score_drive import score_motion

ORIGINAL = "0.65 0.88 0.008"
RAMP = "0 0.88 0.0024"


def net_scene(xml):
    doc = ET.fromstring(xml)
    expected = {f"net_{i:02d}_{j}" for i in range(12) for j in range(3)}
    for g in doc.findall(".//geom"):
        key = g.get("name", "")
        if not key.startswith("net_"):
            continue
        require(
            key in expected
            and g.get("type") == "capsule"
            and g.get("solimp") == ORIGINAL
            and g.get("solref") == "0.004 0.85",
            "Unexpected net geometry or material",
        )
        expected.remove(key)
        g.set("solimp", RAMP)
    require(not expected, "Incomplete net")
    return ET.tostring(doc, encoding="unicode")


def generate(model, dest, seed=7, fixed=False, source=None):
    dest = dest.resolve()
    require(
        not dest.is_relative_to(base.drive.soft_shot.ROOT) and not dest.exists(),
        "Use a new external folder",
    )
    offset = base.displacement(seed)
    dest.mkdir(parents=True, exist_ok=False)
    nominal = dest / "nominal"
    if source is None:
        base.drive.build(model, nominal)
        source = nominal
    else:
        # Reuse the verified nominal setup only for matched trials.
        source = source.resolve(strict=True)
        nominal.mkdir()
        for k in ("scene.xml", "actions.npz"):
            (nominal / k).write_bytes((source / k).read_bytes())
    task, raw = load_task(source / "task.json")
    require(task["task_id"] == "O01.drive", "Expected a nominal drive")
    cfg = read_json(base.RESPONSE)
    scene = dest / "scene.xml"
    scene.write_text(net_scene(base.place_ball((nominal / "scene.xml").read_text(), offset)))
    actor = base.policy(nominal, fixed)
    condition = dest / "condition.json"
    atomic_json(condition, dict(seed=seed, offset_mm=offset.tolist(), fixed=fixed))
    commands, files = feedback.generate(
        dest / "synth",
        rig=base.RIG,
        scene=scene,
        plan=nominal / "actions.npz",
        sensor="ball",
        windows=actor.windows,
        policy=actor,
    )
    decisions = dest / "decisions.json"
    atomic_json(decisions, actor.report)
    meta = dest / "generation.json"
    details = dict(
        task=base.ID,
        variant="drive-net-fixed" if fixed else "drive-net-feedback",
        nominal="nominal" if source == nominal else str(source),
        net_solimp=RAMP,
        original_net_solimp=ORIGINAL,
        net_capsules=36,
        command_samples=4450,
        axes=71,
        dt_s=cfg["period_s"],
        stride=8,
        integration_dt_s=0.00025,
        sensor="ball xyz wxyz",
        samples_per_window=4,
        sample_age_s=0.010,
        calculation_lead_s=0.006,
        policy_feedback_ticks=[] if fixed else [r["at"] for r in actor.windows],
        learned_policy=None,
        low_level_feedback="joint angle and velocity",
        real_time=False,
        delivered_f64le_sha256=sha256((dest / "synth/issued.bin").read_bytes()).hexdigest(),
        scene_sha256=sha256(scene.read_bytes()).hexdigest(),
        fixed_extension_s=0.0,
    )
    atomic_json(meta, details)
    sources = [Path(r["path"]) for r in raw if r["role"] != "rig"]
    sources.extend(
        [
            source / "task.json",
            nominal / "actions.npz",
            nominal / "scene.xml",
            condition,
            decisions,
            meta,
            base.RESPONSE,
            Path(__file__),
            Path(base.__file__),
            Path(base.drive_predictor.__file__),
            Path(base.pose_control.__file__),
            *files,
        ]
    )
    bound = bind_task(
        dest / "task.json",
        task_id=base.ID,
        rig=base.RIG,
        scene=scene,
        targets=commands,
        controller="Fixed drive with a compliant net"
        if fixed
        else "Delayed right-arm prediction with a compliant net",
        sources=list(dict.fromkeys(p.resolve() for p in sources)),
    )
    load_task(bound)
    print("Generated", bound, details, flush=True)


def check_program(root, u):
    d = root.parent
    info = read_json(d / "generation.json")
    origin = d / info["nominal"]
    nominal = d / "nominal"
    policy = read_json(base.RESPONSE)
    for k in ("scene.xml", "actions.npz"):
        require((origin / k).read_bytes() == (nominal / k).read_bytes(), "Unexpected setup change")
    check = verify_run(origin / "setup/trial")
    require(
        check["task_id"] == "O01.drive.setup" and check["numerics"]["steps"] == 5280,
        "Missing moving setup",
    )
    c = read_json(d / "condition.json")
    fixed = c["fixed"]
    delta = base.displacement(c["seed"])
    require(type(fixed) is bool and np.array_equal(delta, c["offset_mm"]), "Changed perturbation")
    expected = net_scene(base.place_ball((nominal / "scene.xml").read_text(), delta))
    require(
        sha256((nominal / "scene.xml").read_bytes()).hexdigest() == policy["model_sha256"]
        and (root / "scene.xml").read_text() == expected
        and sha256(expected.encode()).hexdigest() == info["scene_sha256"]
        and info["net_solimp"] == RAMP
        and info["variant"] == ("drive-net-fixed" if fixed else "drive-net-feedback"),
        "Unexpected scene or variant",
    )
    receipt = read_json(d / "policy-receipt.json")
    raw = (d / "synth/plan.bin").read_bytes()
    require(
        sha256(raw).hexdigest() == policy["commands_sha256"]
        and u.shape == (4450, 71)
        and receipt["decisions"] == 9
        and all(
            receipt[k] for k in ("issued_match", "state_match", "observation_match", "causal_policy_match")
        )
        and digest(u) == receipt["target_sha256"] == info["delivered_f64le_sha256"]
        and (root / "targets.bin").read_bytes()
        == u.astype("<f8").tobytes()
        == (d / "synth/issued.bin").read_bytes()
        and sha256((root / "states.bin").read_bytes()).hexdigest() == receipt["state_sha256"],
        "Command or policy mismatch",
    )
    permitted = np.zeros_like(u, dtype=bool)
    if not fixed:
        for r in policy["strokes"]:
            permitted[r["start"] : r["end"], 43:50] = True
    require(
        np.array_equal(np.frombuffer(raw, "<f8").reshape(u.shape)[~permitted], u[~permitted]),
        "Altered an unassigned command",
    )
    return info


def grade(trial, scorer=score_motion):
    receipt = base.validate(trial.parent)
    atomic_json(trial.parent / "policy-receipt.json", receipt)
    return scorer(trial, base.ID, check_program)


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
