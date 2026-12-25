"""Read time-indexed surface captures and validate the entire motion without a viewer."""
import argparse
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import numpy as np


def check(value, message):
    if not value:
        raise ValueError(message)


def load_json(path):
    return json.loads(Path(path).read_text())


class RecordedSurfaces:
    """Recorded geometry and transforms. No state transition or inferred contacts."""

    def __init__(self, folder):
        import mujoco

        self.mj = mujoco
        self.root = Path(folder).resolve()
        if (self.root / "replay/manifest.json").exists():
            self.root /= "replay"
        self.manifest = load_json(self.root / "manifest.json")
        check(not self.manifest["dynamics_enabled"], "Expected a recorded surface replay")
        self.frames = load_json(self.local(self.manifest["frame_index"]))
        check(len(self.frames) == self.manifest["frames"], "Incomplete timeline")
        self.model = mujoco.MjModel.from_xml_path(str(self.local(self.manifest["model"])))
        self.data = mujoco.MjData(self.model)
        check(self.model.nq == self.model.nv == self.model.nflex == 0, "Unexpected dynamic state")
        mujoco.mj_forward(self.model, self.data)
        self.objects = self.manifest["objects"]
        self.poses = {}
        self.skins = {}
        for obj in self.objects:
            key = obj["id"]
            check(key not in self.poses, f"Duplicate object {key}")
            pose = np.load(self.local(obj["pose_file"]), mmap_mode="r", allow_pickle=False)
            check(pose.shape == (len(self.frames), 4, 4), f"Pose shape changed for {key}")
            self.poses[key] = pose
            sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SKIN, obj["skin_name"])
            check(sid >= 0, f"Missing skin for {key}")
            self.skins[key] = sid
        # Reuse repeated rigid meshes, without keeping the full deforming sequence in memory.
        self.array = lru_cache(maxsize=32)(self._array)

    def local(self, name):
        path = (self.root / name).resolve()
        check(path.is_relative_to(self.root) and path.is_file(), f"Invalid replay input {name}")
        return path

    def _array(self, name):
        with np.load(self.local(name), allow_pickle=False) as data:
            return {key: data[key] for key in data.files}

    def inspect(self):
        """Evaluate every pose and each unique topology, including changing face counts."""
        by_key = {o["capture_key"]: o for o in self.objects}
        check(len(by_key) == len(self.objects), "Repeated capture key")
        seen = {key: [] for key in by_key}
        counts = {}
        samples = 0
        source_ticks = []
        for idx, frame in enumerate(self.frames):
            matrix = np.asarray(frame["camera_to_world"])
            check(matrix.shape == (4, 4) and np.isfinite(matrix).all(), f"Invalid camera at {idx}")
            source_ticks.append(frame["source_frame"])
            for key, row in frame["objects"].items():
                check(key in by_key, f"Unknown object at {idx} ({key})")
                obj = by_key[key]
                seen[key].append(idx)
                samples += 1
                name = row["file"]
                if name not in counts:
                    mesh = self.array(name)
                    v, n, f = mesh["v"], mesh["n"], mesh["f"]
                    check(v.ndim == 2 and v.shape == n.shape and v.shape[1] == 3
                          and np.isfinite(v).all() and np.isfinite(n).all(), f"Invalid vertices in {name}")
                    check(f.ndim == 2 and f.shape[1] == 3 and f.dtype.kind in "iu"
                          and len(f) and f.min() >= 0 and f.max() < len(v), f"Invalid faces in {name}")
                    counts[name] = len(v), len(f)
                vertices, faces = counts[name]
                check(vertices <= obj["max_vertices"] and faces <= obj["max_faces"],
                      f"Surface exceeds skin capacity at {idx} ({key})")
        for key, obj in by_key.items():
            check(seen[key] == obj["present_frames"], f"Presence changed for {key}")
            pose = self.poses[obj["id"]][seen[key]]
            check(np.isfinite(pose).all() and np.all(np.linalg.det(pose[:, :3, :3]) != 0),
                  f"Invalid transform for {key}")
        return dict(case=self.manifest["case"], frames=len(self.frames), fps=self.manifest["fps"],
                    objects=len(self.objects), visible_samples=samples, surface_files=len(counts),
                    source_frame_range=[min(source_ticks), max(source_ticks)], dynamics_steps=0,
                    frame_index_sha256=hashlib.sha256(self.local(self.manifest["frame_index"]).read_bytes()).hexdigest(),
                    mujoco=self.mj.__version__)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    reader = RecordedSurfaces(args.folder)
    result = reader.inspect()
    if args.out:
        if args.out.resolve().is_relative_to(reader.root):
            parser.error("Save the receipt outside the input data")
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as output:
            json.dump(result, output, indent=2, allow_nan=False)
            output.write("\n")
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
