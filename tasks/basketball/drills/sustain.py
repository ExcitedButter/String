"""An optional forearm rotation after the gather. The same position drives stay active on all 71 axes."""

import argparse
import json
import os
from pathlib import Path

if __name__ == "__main__":
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"

from gather import (
    ARMS,
    ROOT,
    advance,
    basket,
    bind_task,
    digest,
    generate,
    inspect_scene,
    roundtrip,
    smooth,
    write_targets,
)
import numpy as np
import mujoco as mj
from scipy.interpolate import CubicSpline


def settle(u, doc, m):
    start = doc["start"]
    dt = doc["duration"]
    end = doc["samples"]
    guide = np.array(doc["guide"])
    if not (10 <= dt < end - start and 0 < start < len(u) and guide.shape == (7, len(ARMS))):
        raise ValueError("Invalid gather transition")
    if abs(u[start:] - u[start - 1]).max() > 1.0e-10 or abs(guide[0]).max() > 1.0e-12:
        raise ValueError("Expected a stationary target")
    full = np.vstack([u[:start], np.repeat(u[start - 1 : start], end - start, axis=0)])
    time = smooth(np.minimum(1.0, np.arange(end - start) / dt))
    offset = CubicSpline(np.linspace(0.0, 1.0, 7), guide)(time)
    low, high = m.actuator_ctrlrange[ARMS].T
    full[start:, ARMS] = roundtrip(np.clip(offset + u[start - 1, ARMS], low + 2.0e-5, high - 2.0e-5))
    if not np.isfinite(full).all() or abs(np.diff(full[start - 1 :], axis=0)).max() >= 0.0199:
        raise ValueError("Target slew")
    return full


def make(model, work, variant):
    if variant not in ("stable", "hold"):
        raise ValueError("Unknown gather variant")
    names, q, u, files, xml = generate(model)
    m = mj.MjModel.from_xml_string(xml.decode())
    spec = ROOT / "sustain.json"
    params = json.loads(spec.read_text())
    v = settle(u, params, m)
    if variant == "hold":
        v = np.vstack([v, np.repeat(v[-1:], 6000, axis=0)])
    work.mkdir(exist_ok=False, parents=True)
    scene = work / "scene.xml"
    scene.write_text(basket.scene_with_home(xml, q, v[0]))
    inspect_scene(advance.RIG, scene)
    cmd = write_targets(work / "actions.npz", names, v, 0.002)
    task = bind_task(
        work / "task.json",
        task_id="O01.gather",
        rig=advance.RIG,
        scene=scene,
        targets=cmd,
        controller="Moving dribble with two-handed gather and wrist rotation for sustained support"
        + (" (12 s extension)" if variant == "hold" else ""),
        sources=files + [Path(__file__), spec],
    )
    print(
        json.dumps(
            dict(
                manifest=str(task),
                samples=len(v),
                duration_s=len(v) * 0.002,
                axes=len(names),
                target_sha256=digest(v),
            )
        )
    )
    return task


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path)
    p.add_argument("work", type=Path)
    p.add_argument("variant", choices=("stable", "hold"))
    args = p.parse_args()
    make(args.model, args.work, args.variant)
