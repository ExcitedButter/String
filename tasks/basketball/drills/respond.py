"""Compile a dribbling task from an observed free ball and replay the decisions for audit."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from build import AGENT, RIG, ROOT, MODEL_SHA256

if __name__ == "__main__":
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"
sys.path.insert(0, str(AGENT))

import mujoco as mj
import numpy as np

from harness.io import read_json, atomic_json
from harness.humanoid import feedback, planning, write_targets, bind_task
from pose_control import DelayedDribble
from exchange import reference, SHOT


def nominal(m, action):
    if action == "advance":
        from advance import synthesize

        settings = read_json(ROOT / "advance.json")
        q0, u = synthesize(m, settings)
        gains = read_json(ROOT / "advance_feedback.json")
        if hashlib.sha256(u.astype("<f8").tobytes()).hexdigest() != gains["commands_sha256"]:
            raise ValueError("Fitted contact responses require the original nominal program")
        files = [
            ROOT / k
            for k in ("advance.py", "advance.json", "advance_feedback.json", "gait.py", "policy.py")
        ]
    else:
        settings = read_json(ROOT / (action + ".json"))
        q0, u = reference(m, action, settings)
        gains = settings["optical"]
        files = [ROOT / (action + ".json")]
    if gains["action"] != action or gains["period_s"] != 0.002:
        raise ValueError("Incorrect contact response schedule")
    return q0, u, gains, files


def design(model, action, out, offset, enabled=True):
    xml = model.read_bytes()
    if hashlib.sha256(xml).hexdigest() != MODEL_SHA256:
        raise ValueError("Expected the published O01 B model")
    m = mj.MjModel.from_xml_string(xml.decode())
    q0, u, recipe, inputs = nominal(m, action)
    names = [m.joint(i).name for i in m.actuator_trnid[:, 0]]
    if names != sum(read_json(RIG)["groups"].values(), []):
        raise ValueError("Incorrect O01 actuator order")
    if len(offset) != 3 or not np.isfinite(offset).all():
        raise ValueError("Supply three finite initial offsets in millimetres")
    # Only the scene sees the test displacement. The controller receives a nominal plan and past poses.
    q0[-7:-4] += np.asarray(offset) * 0.001
    cast = u.astype("<f4").astype(float)
    tree = ET.fromstring(xml)

    def fmt(row):
        return " ".join(format(x, ".17g") for x in row)

    ET.SubElement(ET.SubElement(tree, "keyframe"), "key", name="home", qpos=fmt(q0), ctrl=fmt(cast[0]))
    out.mkdir(exist_ok=False, parents=True)
    scene = out / "scene.xml"
    scene.write_text(ET.tostring(tree, encoding="unicode"))
    config = out / "experiment.json"
    atomic_json(config, dict(action=action, enabled=bool(enabled), initial_offset_mm=list(offset)))
    plan = write_targets(out / "reference.npz", names, cast, 0.002)
    original = write_targets(out / "precast.npz", names, u, 0.002)
    policy = DelayedDribble(u, recipe, enabled)
    targets, source = feedback.generate(
        out / "synth",
        rig=RIG,
        scene=scene,
        plan=plan,
        sensor="ball",
        windows=policy.windows,
        policy=policy,
    )
    log = out / "decisions.json"
    atomic_json(log, policy.law.report)
    files = [
        Path(__file__).resolve(),
        ROOT / "build.py",
        ROOT / "exchange.py",
        ROOT / "pose_control.py",
        ROOT / "kinematics.py",
        Path(planning.__file__),
    ]
    files += [SHOT / k for k in ("corrections.py", "linkage.py", "set_shot.py", "model_inputs.json")]
    label = "replay of delayed free-ball pose feedback" if enabled else "fixed schedule without feedback"
    manifest = bind_task(
        out / "task.json",
        task_id="O01." + action,
        rig=RIG,
        scene=scene,
        targets=targets,
        controller="G1 inverse dynamics and " + label,
        sources=[model, plan, original, config, log, *files, *inputs, *source],
    )
    print(
        json.dumps(
            dict(
                manifest=str(manifest),
                decisions=len(policy.windows),
                action=action,
                feedback=enabled,
                samples=len(cast),
                axes=71,
                duration_s=len(cast) * 0.002,
            )
        ),
        flush=True,
    )
    return manifest


def verify(folder):
    cfg = read_json(folder / "experiment.json")
    k = cfg["action"]
    recipe = (
        read_json(ROOT / "advance_feedback.json")
        if k == "advance"
        else read_json(ROOT / (k + ".json"))["optical"]
    )
    with np.load(folder / "precast.npz") as z:
        u = z["targets_rad"]
    policy = DelayedDribble(u, recipe, cfg["enabled"])
    evidence = feedback.validate(folder / "synth", folder / "trial", policy)
    before = read_json(folder / "decisions.json")
    for a, b in zip(before, policy.law.report, strict=True):
        if any(a[k] != b[k] for k in b if k != "elapsed_s"):
            raise ValueError("Feedback decision changed")
    if not cfg["enabled"] and evidence["changed_axes"]:
        raise ValueError("The fixed test changed commands")
    evidence.update(enabled=cfg["enabled"], initial_offset_mm=cfg["initial_offset_mm"])
    print(json.dumps(evidence, ensure_ascii=False, indent=2))
    return evidence


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    cmd = p.add_subparsers(dest="cmd", required=True)
    generate = cmd.add_parser("generate")
    generate.add_argument("model", type=Path)
    generate.add_argument("action", choices=["crossover", "between", "advance"])
    generate.add_argument("out", type=Path)
    generate.add_argument("--offset-mm", nargs=3, type=float, default=[0.0, 0.0, 0.0])
    generate.add_argument("--fixed", action="store_true")
    check = cmd.add_parser("check")
    check.add_argument("out", type=Path)
    args = p.parse_args()
    if args.cmd == "generate":
        design(args.model, args.action, args.out, args.offset_mm, not args.fixed)
    else:
        verify(args.out)
