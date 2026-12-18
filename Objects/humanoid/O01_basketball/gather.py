"""Generate the gather from the original moving dribble and a fitted arm program.
The shot basket is passive throughout. Inputs contain no recorded poses or state.
"""

from hashlib import sha256
from pathlib import Path
import argparse
import json
import os
import sys
from build import AGENT, ROOT

if __name__ == "__main__":
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"

SHOT = ROOT.parents[1] / "humanoid_shot"
sys.path[:0] = [str(AGENT), str(SHOT)]
import numpy as np
import mujoco as mj
from scipy.interpolate import CubicSpline
from h4d.humanoid import bind_task, planning, write_targets
from h4d.humanoid.model import inspect_scene
import advance
import basket
from kinematics import smooth

ARMS = np.r_[15:22, 43:50]
FINGERS = np.r_[22:43, 50:71]
RIGHT = slice(43, 50)


def digest(u):
    return sha256(np.ascontiguousarray(u, dtype="<f8").tobytes()).hexdigest()


def roundtrip(arr):
    return arr.astype("<f4").astype(float)


def receive(base, config, m):
    if base.shape != (3064, 71) or digest(base) != config["source_sha256"]:
        raise ValueError("Wrong moving dribble")
    n = config["samples"]
    if not (len(base) < n <= 5000):
        raise ValueError("Unknown program length")
    u = np.vstack((base, np.repeat(base[-1:], n - len(base), axis=0)))
    x = config["tap"]
    a, k, l, b = x["ticks"]
    basis = CubicSpline([a, k, l, b - 1], np.eye(4)[:, 1:3], bc_type="clamped")(np.arange(a, b))
    root = u[a:b, RIGHT]
    delta = basis @ np.asarray(x["params"], dtype=float).reshape(2, 7)
    cmd = planning.rate_project((root + delta)[None], root, x["rate"] * 0.002)[0]
    u[a:b, RIGHT] = roundtrip(cmd)
    s = config["start"]
    phase = np.arange(n - s)[:, None] * 0.002
    u[s:, 12:15] = roundtrip(u[s:, 12:15] + smooth(phase / 0.375) * np.asarray(config["waist"]))
    curl = smooth(phase / config["curl_duration_s"])
    u[s:, FINGERS] = roundtrip((1.0 - curl) * u[s:, FINGERS] + curl * np.asarray(config["fingers"]))
    t = np.asarray(config["arm_ticks"], int)
    y = np.asarray(config["arm_keys"], float)
    if t[0] != s or t[-1] >= n or y.shape != (len(t), len(ARMS)) or len(t) > 180:
        raise ValueError("Bad arm knots")
    p = CubicSpline(t, y, bc_type=("not-a-knot", (1, np.zeros(len(ARMS)))))
    # Cubic interpolation may overshoot even when the keys obey the limits.
    target = p(np.minimum(t[-1], np.arange(s, n)))
    low, high = m.actuator_ctrlrange[ARMS].T
    u[s:, ARMS] = roundtrip(np.clip(target, low + 2.0e-6, high - 2.0e-6))
    diff = abs(np.diff(u[s - 1 :], axis=0)).max(0) * 500.0
    if not np.isfinite(u).all() or diff[ARMS].max() >= 9.99 or not np.array_equal(u[:a], base[:a]):
        raise ValueError("Arm rate or continuity")
    return u


def design(static):
    xml = static.read_bytes()
    cfg = ROOT / "advance.json"
    if sha256(xml).hexdigest() != advance.MODEL_SHA256:
        raise ValueError("Use the static O01-B model")
    m = mj.MjModel.from_xml_string(xml.decode())
    names = [m.joint(i).name for i in m.actuator_trnid[:, 0]]
    if names != sum(json.loads(advance.RIG.read_text())["groups"].values(), []):
        raise ValueError("Unexpected O01 joint order")
    q, u = advance.synthesize(m, json.loads(cfg.read_text()))
    files = [ROOT / x for x in ("advance.py", "kinematics.py", "gait.py", "policy.py", "build.py")]
    return names, q, u, files + [cfg, SHOT / "basket.py", Path(planning.__file__), static], xml


def generate(model):
    names, q, base, files, xml = design(model)
    doc = ROOT / "gather.json"
    cfg = json.loads(doc.read_text())
    u = receive(base, cfg, mj.MjModel.from_xml_string(xml.decode()))
    return names, q, u, files + [Path(__file__), doc], xml


def build(model, dest):
    names, q, u, files, xml = generate(model)
    dest.mkdir(exist_ok=False, parents=True)
    path = dest / "scene.xml"
    path.write_text(basket.scene_with_home(xml, q, u[0]))
    inspect_scene(advance.RIG, path)
    cmd = write_targets(dest / "actions.npz", names, u, 0.002)
    task = bind_task(
        dest / "task.json",
        task_id="O01.gather",
        scene=path,
        targets=cmd,
        rig=advance.RIG,
        controller="Variable-pace dribble, final bounce and two-handed gather",
        sources=files,
    )
    print(
        json.dumps(
            dict(
                manifest=str(task),
                samples=len(u),
                duration_s=len(u) * 0.002,
                axes=len(names),
                target_sha256=digest(u),
            )
        )
    )
    return task


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    build(args.model, args.out)
