"""O01.drive generator. Compile a moving dribble through a swish and recovery.

Run a short, independent preparation from rest to derive one moving home key.
The scored simulation starts once. Its only inputs after that are the 71 named
position targets compiled from the dribble, gather and set-shot designs.
"""

import os

for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ[name] = "1"

import argparse
from hashlib import sha256
from pathlib import Path
import subprocess, sys
from xml.etree import ElementTree as ET
import numpy as np
import mujoco as mj

import gather, soft_shot
from drive_motion import compile_drive
from soft_shot import require, DT, digest
from harness.humanoid import bind_task, write_targets
from harness.humanoid.model import inspect_scene
from harness.humanoid.program import load_task
from harness.humanoid.job import verify_run
from harness.io import read_json, atomic_json

HERE = Path(__file__).resolve().parent
CFG = HERE / "drive.json"


def prepare(folder, source, names, u, files):
    folder.mkdir()
    scene = folder / "scene.xml"
    scene.write_text(source)
    targets = write_targets(folder / "actions.npz", names, u, DT)
    manifest = bind_task(
        folder / "task.json",
        task_id="O01.drive.setup",
        rig=gather.advance.RIG,
        scene=scene,
        targets=targets,
        controller="From rest to the initial moving double support",
        sources=files,
    )
    trial = folder / "trial"
    subprocess.run(
        [
            "bash",
            str(gather.AGENT / "harness.sh"),
            "--out",
            str(folder / "execution.json"),
            "humanoid",
            "run",
            str(manifest),
            str(trial),
        ],
        env=dict(os.environ, H4D_PYTHON=sys.executable),
        check=True,
    )
    receipt = verify_run(trial)
    require(receipt == read_json(folder / "execution.json"), "Changed initial pre-roll")
    require(
        receipt["task_id"] == "O01.drive.setup" and receipt["numerics"]["steps"] == len(u) * 8,
        "Unverified setup",
    )
    with np.load(trial / "trajectory.npz", allow_pickle=False) as z:
        require(
            np.array_equal(u, z["targets_rad"]) and z["joints"].tolist() == names, "Changed setup targets"
        )
        require(
            np.all(z["qvel"][0] == 0) and abs(z["time_s"][-1] - len(u) * DT) < 1e-8,
            "Setup must start at rest",
        )
        q, v = z["qpos"][-1], z["qvel"][-1]
    with np.load(trial / "support.npz", allow_pickle=False) as z:
        require((z["normal_N"][-1] > 3.0).all(), "Setup must finish in double support")
    _, records = load_task(manifest)
    bound = [Path(r["path"]) for r in records if r["role"] != "rig"]
    bound.extend(
        [
            manifest,
            folder / "execution.json",
            trial / "run.json",
            trial / "states.bin",
            trial / "support.npz",
            trial / "trajectory.npz",
        ]
    )
    return q, v, bound


def home(source, position, velocity, offset, control):
    require(
        position.shape == (157,) and velocity.shape == (155,) and control.shape == (71,),
        "Unexpected setup dimensions",
    )
    q = position.copy()
    delta = np.asarray(offset, dtype=float)
    require(delta.shape == (2,) and np.linalg.norm(delta) < 0.5, "Invalid initial court placement")
    # Change the initial location of the pair on the court, preserving every relative coordinate.
    q[:2] += delta
    q[-7:-5] += delta
    root = ET.fromstring(source)
    key = root.find("keyframe/key")
    for label, arr in (("qvel", velocity), ("qpos", q), ("ctrl", control)):
        key.set(label, " ".join(format(x, ".17g") for x in arr))
    return ET.tostring(root, encoding="unicode")


def build(model, dest, hold=False):
    model = model.resolve(strict=True)
    dest = dest.resolve()
    require(
        not dest.is_relative_to(soft_shot.ROOT) and not dest.exists(), "Use a new external result folder"
    )
    cfg = read_json(CFG)
    names, q, u, files, xml = gather.generate(model)
    dest.mkdir(exist_ok=False, parents=True)
    shot = dest / "jump"
    soft_shot.build(model, shot)
    _, records = load_task(shot / "task.json")
    with np.load(shot / "actions.npz", allow_pickle=False) as z:
        require(z["joints"].tolist() == names and z["dt_s"].item() == DT, "Mismatch in shot channels")
        jump = z["targets_rad"]
    motor = mj.MjModel.from_xml_string(xml.decode())
    commands = compile_drive(motor, names, u, jump, cfg, hold)
    source = gather.basket.scene_with_home(xml, q, u[0])
    start = cfg["setup_ticks"]
    files = files + [
        Path(__file__),
        CFG,
        HERE / "drive_motion.py",
        HERE / "soft_shot.py",
        HERE / "pose_control.py",
    ]
    p, v, inputs = prepare(dest / "setup", source, names, u[:start], files)
    scene = dest / "scene.xml"
    scene.write_text(home(source, p, v, cfg["initial_xy_m"], commands[0]))
    m, info = inspect_scene(gather.advance.RIG, scene)
    require(
        np.array_equal(m.key_ctrl[0], commands[0])
        and np.array_equal(m.key_qvel[0], v)
        and info["joints"] == names,
        "Unexpected drive home",
    )
    targets = write_targets(dest / "actions.npz", names, commands, DT)
    meta = dest / "generation.json"
    details = dict(
        task="O01.drive",
        variant="hold" if hold else "drive",
        axes=len(names),
        duration_s=DT * len(commands),
        command_samples=len(commands),
        dt_s=DT,
        integration_dt_s=m.opt.timestep,
        stride=8,
        controller="Dribble IK, gather, two stance splines, contact fit, post-release leg projection",
        learned_policy=None,
        policy_feedback_ticks=[],
        low_level_feedback="joint angle and velocity",
        setup=dict(
            source="new setup/trial at final control boundary",
            seconds=start * DT,
            initial_xy_m=cfg["initial_xy_m"],
            position_sha256=digest(p),
            velocity_sha256=digest(v),
        ),
        join_tick=cfg["join_tick"] - start,
        release_fit_scalars=sum(len(r["delta_rad"]) for r in cfg["release"]),
        fixed_extension_s=6.0 if hold else 0.0,
        scene_sha256=sha256(scene.read_bytes()).hexdigest(),
        delivered_f64le_sha256=digest(commands),
    )
    atomic_json(meta, details)
    inputs.extend([Path(r["path"]) for r in records if r["role"] != "rig"])
    inputs.extend([meta, shot / "task.json"])
    manifest = bind_task(
        dest / "task.json",
        task_id="O01.drive",
        rig=gather.advance.RIG,
        scene=scene,
        targets=targets,
        controller="Moving dribble, gather, jump shot and recovery" + (" with 6 s hold" if hold else ""),
        sources=list(dict.fromkeys(p.resolve() for p in inputs)),
    )
    load_task(manifest)
    print("Compiled", manifest, details, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--hold", action="store_true")
    args = parser.parse_args()
    build(args.model, args.out, args.hold)
