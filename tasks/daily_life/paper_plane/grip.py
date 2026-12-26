"""Compare the static AERO hand and dryer with the W2 hand surface and housing."""
import argparse
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from String_World.harness.measurements.rigid_clearance import bvh
from tasks.daily_life.paper_plane.dryer import SPEC, frame, housing
from tasks.daily_life.paper_plane.flight import mesh
from tasks.runtime import external


def samples(x, faces, rng):
    """Use the production sampling density of two per square mm, clamped per triangle."""
    a, b, c = x[faces].transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b-a, c-a), axis=1)*.5
    n = np.clip((area*1e6*2).astype(int), 1, 60)
    ids = np.repeat(np.arange(len(n)), n)
    u, v = rng.random(len(ids)), rng.random(len(ids))
    flip = u+v > 1
    u[flip], v[flip] = 1-u[flip], 1-v[flip]
    return a[ids] + u[:, None]*(b[ids]-a[ids]) + v[:, None]*(c[ids]-a[ids])


def gap(obj, other):
    import fcl

    if fcl.collide(obj, other, fcl.CollisionRequest(), fcl.CollisionResult()):
        return 0.
    distance = float(fcl.distance(obj, other, fcl.DistanceRequest(), fcl.DistanceResult()))
    if not 0 <= distance < np.inf:
        raise ValueError("Invalid mesh gap")
    return 1000*distance


def depth(points, spec):
    """Depth inside a capped handle cylinder, ignoring small grooves and controls."""
    origin, rotation = frame(spec)
    p = (points-origin) @ rotation
    profile = np.asarray(spec["axis_rings_mm"]["handle"]["profile"])*.001
    dx = p[:, 0] + spec["handle_offset_mm"]*.001
    side = profile[:, 1].max()-np.hypot(dx, p[:, 1])
    caps = np.minimum(p[:, 2]-profile[:, 0].min(), profile[:, 0].max()-p[:, 2])
    return 1000*np.maximum(0., np.minimum(side, caps))


def compare(records):
    path = records / "world/air/data/robot.npz"
    expected = json.loads((HERE / "observations.json").read_text())["files"]["data/robot.npz"]
    with path.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != expected:
            raise ValueError("Unrecognized W2 robot")
    spec = json.loads(SPEC.read_text())
    shell = housing()
    bodies = dict(collider=bvh(*mesh("dryer_rig")),
                  housing=bvh(shell["housing_vertices_m"], shell["housing_triangles"]))
    hand = bvh(*mesh("hand_left_rig"))
    rng = np.random.default_rng(0)
    links = []
    with np.load(path, allow_pickle=False) as model:
        poses = model["T"]
        if poses.shape != (72, 109, 4, 4) or np.ptp(poses[42:], axis=1).max() != 0:
            raise ValueError("Expected 30 stationary left-hand components")
        names, files = model["names"], model["files"]
        for i in range(42, 72):
            m = poses[i, 0]
            x = model["V|" + files[i]] @ m[:3, :3].T + m[:3, 3]
            faces = model["F|" + files[i]].astype(int)
            part = bvh(x, faces)
            d = depth(samples(x, faces, rng), spec)
            links.append(dict(name=str(names[i]), samples=len(d), inside=int((d > 0).sum()),
                              handle_depth_mm=float(d.max()),
                              gap_mm={k: gap(part, body) for k, body in bodies.items()}))
    return dict(solver_steps=0, python_fcl=version("python-fcl"), seed=0,
                collider_hand_gap_mm={k: gap(hand, body) for k, body in bodies.items()},
                display_hand_gap_mm={k: min(row["gap_mm"][k] for row in links) for k in bodies},
                intersecting_links={k: [row["name"] for row in links if row["gap_mm"][k] == 0]
                                    for k in bodies},
                handle_samples=sum(row["samples"] for row in links), inside_handle=sum(row["inside"] for row in links),
                deepest_link=max(links, key=lambda row: row["handle_depth_mm"])["name"],
                peak_depth_mm=max(row["handle_depth_mm"] for row in links), links=links)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--records-root", required=True, type=Path)
    p.add_argument("--out", required=True, type=external)
    p.add_argument("--strict", action="store_true", help="Require separation for both matched geometry pairs")
    a = p.parse_args()
    if a.out.exists():
        p.error("Choose a new report path")
    report = compare(a.records_root)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with a.out.open("x") as f:
        f.write(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print({k: v for k, v in report.items() if k != "links"})
    if a.strict and (report["collider_hand_gap_mm"]["collider"] <= 0
                     or report["display_hand_gap_mm"]["housing"] <= 0):
        raise SystemExit("The solver or display meshes intersect")
