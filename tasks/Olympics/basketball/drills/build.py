"""Create an external, runnable O01 whole-body short task without using a motion trace."""

import argparse
import hashlib
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent
AGENT = ROOT.parents[3] / "String_Agent"
RIG = AGENT / "harness/config/unitree_g1_w02.json"
MODEL_SHA256 = "c53dc65e16f6013a1f25ec2039a496724e8e1da1fc542185c7cf7a1d2cbeaf5f"


def build(model, action, out):
    # The published coefficients were fitted with a single-threaded numerical backend.
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"

    import mujoco as mj

    sys.path.insert(0, str(AGENT))
    from harness.humanoid import bind_task, planning, write_targets
    from harness.humanoid.model import inspect_scene

    from policy import synthesize

    xml = model.read_bytes()
    if hashlib.sha256(xml).hexdigest() != MODEL_SHA256:
        raise ValueError("This fitted controller expects the O01 B model. Refit for other geometry")
    m = mj.MjModel.from_xml_string(xml.decode())
    rig = json.loads(RIG.read_text())
    names = [m.joint(i).name for i in m.actuator_trnid[:, 0]]
    if (m.nq, m.nv, m.nu) != (85, 83, 71) or names != sum(rig["groups"].values(), []):
        raise ValueError("Unexpected O01 model layout")
    settings = ROOT / (action + ".json")
    q0, u = synthesize(m, json.loads(settings.read_text()))

    def values(x):
        return " ".join(format(v, ".17g") for v in x)

    tree = ET.fromstring(xml)
    ET.SubElement(ET.SubElement(tree, "keyframe"), "key", name="home", qpos=values(q0), ctrl=values(u[0]))
    out.mkdir(parents=True, exist_ok=False)
    scene = out / "scene.xml"
    scene.write_text(ET.tostring(tree, encoding="unicode"))
    inspect_scene(RIG, scene)
    targets = write_targets(out / "actions.npz", names, u, 0.002)
    files = [ROOT / n for n in ("build.py", "policy.py", "gait.py", "kinematics.py")]
    manifest = bind_task(
        out / "task.json",
        task_id="O01." + action,
        rig=RIG,
        scene=scene,
        targets=targets,
        controller="G1 whole-body preview, inverse dynamics and fitted contact pulses",
        sources=files + [Path(planning.__file__), model, settings],
    )
    print(
        json.dumps(
            dict(
                manifest=str(manifest),
                samples=len(u),
                axes=m.nu,
                duration_s=len(u) * 0.002,
                target_sha256=hashlib.sha256(u.astype("<f8").tobytes()).hexdigest(),
            )
        )
    )
    return manifest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("action", choices=["walk", "run"])
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    build(args.model, args.action, args.out)
