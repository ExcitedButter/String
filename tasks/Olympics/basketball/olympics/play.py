"""Build and run the five O01 basketball exercises using the shared humanoid harness."""

from pathlib import Path
from hashlib import sha256
from xml.etree import ElementTree as ET
from dataclasses import dataclass
import argparse
import subprocess
import os
import sys

for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ[key] = "1"

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
if not (ROOT / "String_Agent").is_dir():
    ROOT = Path(os.environ["STRING_ROOT"]).resolve()
BASE = ROOT / "tasks/Olympics/basketball/drills"
AGENT = ROOT / "String_Agent"
IDEA = HERE / "olympic_design.json"
sys.path[:0] = [str(BASE), str(AGENT)]

import numpy as np
import mujoco as mj
from build import MODEL_SHA256, RIG
import drive, drive_net, policy
from soft_shot import digest, require
from harness.io import read_json, atomic_json
from harness.humanoid import bind_task, write_targets
from harness.humanoid.job import verify_run
from harness.humanoid.program import load_task
from harness.humanoid.model import inspect_scene
from olympic_motion import compile_chain, place_pair, DT


@dataclass
class Program:
    names: list
    reset: np.ndarray
    jog: np.ndarray
    full: np.ndarray
    scene: str
    provenance: list
    recipe: dict


def home(xml, q, v, u):
    """Set just one home key. Torques and contacts determine all other coordinates."""
    doc = ET.fromstring(xml)
    key = doc.find("keyframe/key")
    require(key is not None and key.get("name") == "home", "Expected one home key")
    if len(q) == 85:
        q = np.r_[q[:-7], np.zeros(72), q[-7:]]
    if v is None:
        v = np.zeros(155)
    require(q.shape == (157,) and v.shape == (155,) and u.shape == (71,), "Bad rig or net")
    for name, x in (("qpos", q), ("qvel", v), ("ctrl", u)):
        key.set(name, " ".join(format(y, ".17g") for y in x))
    return ET.tostring(doc, encoding="unicode")


def synthesize(model, dest):
    """Build from an unkeyed robot and sparse controller coefficients. Never read a previous shot."""
    model = model.resolve(strict=True)
    data = read_json(IDEA)
    xml = model.read_bytes()
    require(sha256(xml).hexdigest() == MODEL_SHA256 and data["version"] == 1, "Unknown rig or controller")
    m = mj.MjModel.from_xml_string(xml.decode())
    require((m.nq, m.nv, m.nu, m.nkey) == (85, 83, 71, 0), "Expected a static G1-W02 and one free ball")
    pose, run = policy.synthesize(m, read_json(BASE / "run.json"))
    print("Generated running footfalls and hand strokes", flush=True)
    names, base, brake, files, xml = drive.gather.generate(model)
    jump = dest / "jump"
    drive.soft_shot.build(model, jump)
    _, sources = load_task(jump / "task.json")
    files.extend(Path(item["path"]) for item in sources if item["role"] != "rig")
    with np.load(jump / "actions.npz", allow_pickle=False) as z:
        require(z["joints"].tolist() == names and z["dt_s"].item() == DT, "Inconsistent set-shot channels")
        lifting = z["targets_rad"]
    template = drive.compile_drive(m, names, brake, lifting, read_json(BASE / "drive.json"), False)
    full = compile_chain(m, run, template, data)
    require(
        digest(full) == data["full_sha256"],
        "The motion plan changed. Verify library versions and single-threaded BLAS.",
    )
    require(np.isfinite(full).all() and abs(np.diff(full, axis=0)).max() <= 0.020, "Command slew")
    xml = drive_net.net_scene(drive.gather.basket.scene_with_home(xml, base, brake[0]))
    q = place_pair(pose, data["route"])
    files.extend(
        BASE / name
        for name in [
            "run.json",
            "drive.json",
            "drive.py",
            "drive_motion.py",
            "drive_net.py",
            "soft_shot.py",
            "pose_control.py",
        ]
    )
    files.extend([jump / "task.json", Path(__file__), IDEA, HERE / "olympic_motion.py"])
    print("Generated", full.shape, "position targets", digest(full), flush=True)
    return Program(names, q, run, full, xml, list(dict.fromkeys(Path(f).resolve() for f in files)), data)


def harness(dest, command, *args):
    receipt = dest / ("verification.json" if command == "verify" else "execution.json")
    subprocess.run(
        ["bash", str(AGENT / "harness.sh"), "--out", str(receipt), "humanoid", command, *map(str, args)],
        env=dict(os.environ, H4D_PYTHON=sys.executable),
        check=True,
    )
    return read_json(receipt)


def execute(dest, task_id, xml, names, cmd, files, title):
    dest.mkdir(parents=True, exist_ok=False)
    scene = dest / "scene.xml"
    scene.write_text(xml)
    m, info = inspect_scene(RIG, scene)
    require(info["joints"] == names and np.array_equal(m.key_ctrl[0], cmd[0]), "Motor layout changed")
    actions = write_targets(dest / "actions.npz", names, cmd, DT)
    generation = dest / "generation.json"
    atomic_json(
        generation,
        dict(
            task_id=task_id,
            controller=title,
            learned_policy=None,
            dt_s=DT,
            steps_per_command=8,
            physics_dt_s=0.00025,
            columns=len(names),
            samples=len(cmd),
            targets_sha256=digest(cmd),
            scene_sha256=sha256(scene.read_bytes()).hexdigest(),
            policy_observations=[],
            feedback="effort-limited joint PD at every integration step",
        ),
    )
    manifest = bind_task(
        dest / "task.json",
        task_id=task_id,
        rig=RIG,
        scene=scene,
        targets=actions,
        controller=title,
        sources=[*files, generation],
    )
    trial = dest / "trial"
    print("Integrating", task_id, len(cmd), "commands", len(cmd) * 8, "substeps", flush=True)
    result = harness(dest, "run", manifest, trial)
    require(result == harness(dest, "verify", trial) == verify_run(trial), "Verification receipts differ")
    require(
        result["task_id"] == task_id
        and result["numerically_verified"]
        and result["numerics"]["steps"] == 8 * len(cmd),
        "Incomplete integration",
    )
    print(task_id, result["numerics"], flush=True)
    return trial


def offense(dest, program, mode):
    info = program.recipe["tasks"][mode]
    first, end = info["first"], info["end"]
    u = program.jog if mode == "run" else program.full
    controls = u[first:end]
    require(digest(controls) == info["target_sha256"], "Unexpected task commands")
    xml = home(program.scene, program.reset, None, u[0])
    files = list(program.provenance)
    if first:
        require(digest(u[:first]) == info["setup_sha256"], "Changed setup controller")
        # Regenerate the moving start from rest. It may be in single support.
        lead = dest.parent / (mode + "-start")
        setup = execute(
            lead, info["id"] + ".approach", xml, program.names, u[:first], files, "G1 approach from rest"
        )
        with np.load(setup / "trajectory.npz", allow_pickle=False) as z:
            require(np.array_equal(z["targets_rad"], u[:first]) and not z["qvel"][0].any(), "Bad approach")
            xml = home(xml, z["qpos"][-1], z["qvel"][-1], controls[0])
        files.extend(
            [
                lead / "task.json",
                lead / "verification.json",
                setup / "states.bin",
                setup / "trajectory.npz",
            ]
        )
    return execute(
        dest,
        info["id"],
        xml,
        program.names,
        controls,
        files,
        "G1-W02 running support and contact plan with joint PD / " + mode,
    )


def run(model, dest, modes):
    require(
        not dest.is_relative_to(ROOT) and not dest.exists(),
        "Choose a fresh result folder outside the repository",
    )
    dest.mkdir(parents=True)
    program = synthesize(model, dest)
    receipts = {}
    for mode in modes:
        folder = dest / mode
        trial = offense(folder, program, mode)
        from olympic_checks import evaluate

        score = evaluate(trial, mode, program.recipe)
        atomic_json(folder / "score.json", score)
        require(
            score["passed"],
            "Failed " + mode + " checks " + str([k for k, v in score["checks"].items() if not v]),
        )
        if mode == "duel":
            from guard_stance import defend

            receipts[mode] = defend(model, folder, trial)
        else:
            receipts[mode] = score["checks"]
        print("Passed", mode, flush=True)
    atomic_json(dest / "suite.json", dict(passed=True, tasks=receipts))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    names = tuple(read_json(IDEA)["tasks"])
    parser.add_argument("mode", choices=(*names, "all"))
    parser.add_argument("model", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    run(args.model.resolve(strict=True), args.out.resolve(), names if args.mode == "all" else [args.mode])


if __name__ == "__main__":
    main()
