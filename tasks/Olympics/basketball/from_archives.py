"""Rebuild or compare the 50 Hz samples using the original O01 production packs."""
import argparse
import csv
import io
import itertools
import os
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from court import (
    ACTOR_HEADER, CATALOG, HZ, INDEX, POSE_HEADER, ROOT, SOURCE, TASKS,
    digest, folder, metadata, opponent, poses, require, scene, schedule,
)
from source.o01_readback import Takes


def checked(pack_dir, name):
    path = pack_dir / name
    manifest = CATALOG["packs"][name]
    require(path.stat().st_size == manifest["bytes"] and digest(path) == manifest["sha256"],
            f"unexpected archive: {path}")
    return path


def gather(task, eight, olympics):
    parts, people = [], []
    for seg in TASKS[task]["segments"]:
        name = seg["source"]
        ticks = seg["tick"] + seg["step"] * np.arange(seg["frames"])
        if name in ("change", "chain"):
            prefix = f"{name}/trial/"
            require(olympics.read(prefix + "scene.xml") == scene(task), task + " scene")
            with np.load(io.BytesIO(olympics.read(prefix + "trajectory.npz")),
                         allow_pickle=False) as trial:
                require(trial["joints"].tolist() == INDEX["joint_names"], task + " joints")
                require(np.allclose(trial["time_s"][ticks], ticks / HZ, rtol=0, atol=1e-9),
                        task + " timing")
                parts.append(trial["qpos"][ticks])
                speed = np.linalg.norm(trial["qvel"][ticks, -6:-3], axis=1)
                with (folder(task) / metadata(task)["table"]).open() as f:
                    trace = [float(row["ball_speed_m_s"]) for row in csv.DictReader(f)]
                require(np.allclose(speed, trace, rtol=0, atol=0.000501), task + " ball speed")
        else:
            view = eight.arrays("views/" + seg["view"] + ".npz", ["ticks", "step"])
            expected = view["ticks"][:-1:int(view["step"])]
            require(np.array_equal(ticks, expected), seg["view"] + " camera ticks")
            keys = ["time", "qpos"] + (["actor"] if task == "Special" else [])
            take = eight.arrays("motion/" + name + ".npz", keys)
            require(np.allclose(take["time"][ticks], ticks / HZ, rtol=0, atol=1e-9),
                    seg["view"] + " source clock")
            parts.append(take["qpos"][ticks])
            if task == "Special":
                people.append(take["actor"][ticks].reshape(len(ticks), -1))
    return np.vstack(parts), np.vstack(people) if people else None


def write(path, header, columns, data):
    # Python's shortest round-trip float spelling retains the binary64 input values.
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(header)
        for i, (extra, q) in enumerate(zip(columns, data, strict=True)):
            writer.writerow([i, *extra, *q.tolist()])


def run(pack_dir, out):
    eight = Takes(checked(pack_dir, "G1-Eight-Motion.zip"))
    try:
        require(eight.catalogue == INDEX, "O01 camera index")
        require((eight.root / "scene.xml").read_bytes() == (SOURCE / "scene.xml").read_bytes(),
                "G1 scene")
        with ZipFile(checked(pack_dir, "O01-Olympics-traces.zip")) as olympics:
            for task in TASKS:
                body, human = gather(task, eight, olympics)
                if out is None:
                    require(np.array_equal(body, list(poses(task))), task + " qpos mismatch")
                    if human is not None:
                        require(np.array_equal(human, list(opponent())), "player 37 mismatch")
                else:
                    directory = out / folder(task).name
                    directory.mkdir(parents=True, exist_ok=True)
                    write(directory / "poses.csv", POSE_HEADER,
                          ([t] for _, t in schedule(task)), body)
                    if human is not None:
                        write(directory / "player37.csv", ACTOR_HEADER,
                              itertools.repeat([], len(human)), human)
                print(task, len(body), "frames")
    finally:
        eight.zip.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("packs", type=Path, help="directory containing both motion ZIPs")
    parser.add_argument("--export", action="store_true",
                        help="write a fresh copy under SW_OUT instead of comparing samples")
    args = parser.parse_args()
    output = None
    if args.export:
        if not os.environ.get("SW_OUT"):
            parser.error("set SW_OUT to a directory outside the repository")
        output = Path(os.environ["SW_OUT"]).resolve() / "basketball" / "frames"
        if output.is_relative_to(ROOT.parents[2]):
            parser.error("SW_OUT must be outside the repository")
        output.mkdir(parents=True, exist_ok=False)
    run(args.packs, output)
