"""Access O01 frame samples without loading the solver or the production archives."""
import csv
import hashlib
import json
import os
from pathlib import Path


ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "source"


def read_json(path):
    return json.loads(path.read_bytes())


CATALOG = read_json(ROOT / "catalog.json")
TASKS = CATALOG["tasks"]
FPS = CATALOG["film_fps"]
HZ = CATALOG["source_hz"]
INDEX = read_json(SOURCE / "index.json")
JOINTS = INDEX["joint_names"]
LINKS = INDEX["human_links"]
COORDS = ("x", "y", "z", "qw", "qx", "qy", "qz")
POSE_HEADER = (
    ["frame_0", "source_tick"]
    + ["base_" + c for c in COORDS]
    + JOINTS
    + [f"net_{i:02d}" for i in range(72)]
    + ["ball_" + c for c in COORDS]
)
ACTOR_HEADER = ["frame_0"] + [f"{link}_{c}" for link in LINKS for c in COORDS]


def require(valid, context):
    if not valid:
        raise ValueError(context)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def folder(task):
    return ROOT / TASKS[task]["directory"]


def metadata(task):
    return read_json(folder(task) / TASKS[task]["metadata"])


def scene(task):
    """A3 uses a different home position. The rest of the XML is shared."""
    xml = (SOURCE / "scene.xml").read_bytes()
    if task == "A3":
        start = xml.index(b"<keyframe>")
        stop = xml.index(b"</keyframe>", start) + len(b"</keyframe>")
        key = (SOURCE / "change-keyframe.xml").read_bytes().strip()
        xml = xml[:start] + key + xml[stop:]
    return xml


def schedule(task):
    """Yield segment and absolute 500 Hz sample index on the source trajectory."""
    for segment in TASKS[task]["segments"]:
        for index in range(segment["frames"]):
            yield segment, segment["tick"] + index * segment["step"]


def samples(path, header, count):
    with path.open(encoding="utf-8", newline="") as stream:
        reader = csv.reader(stream)
        require(next(reader) == header, f"{path}: column names or order")
        seen = 0
        for i, row in enumerate(reader):
            require(len(row) == len(header) and int(row[0]) == i, f"{path}: frame {i}")
            yield row
            seen += 1
        require(seen == count, f"{path}: found {seen} frames, expected {count}")


def poses(task):
    """Yield one full MuJoCo qpos vector for each film frame, including replays."""
    rows = samples(folder(task) / "poses.csv", POSE_HEADER, TASKS[task]["frames"])
    for row, (_, tick) in zip(rows, schedule(task), strict=True):
        require(int(row[1]) == tick, f"{task}: wrong source tick at frame {row[0]}")
        yield [float(v) for v in row[2:]]


def opponent():
    path = folder("Special") / "player37.csv"
    for row in samples(path, ACTOR_HEADER, TASKS["Special"]["frames"]):
        yield [float(v) for v in row[1:]]


def control_model():
    """Recover the exact pre-net O01-B input used by the controller generators."""
    xml = scene("A1")
    # Keep the upstream XML serialization. The generators verify its byte digest.
    for first, following in (
        (b'<body name="net_00_0"', b'<body name="basketball"'),
        (b'<spatial name="net_00_0_weave"', b"</tendon>"),
        (b"<keyframe>", b"</mujoco>"),
    ):
        start = xml.index(first)
        xml = xml[:start] + xml[xml.index(following, start):]
    expected = read_json(ROOT / "shot" / "model_inputs.json")["model_sha256"]
    require(hashlib.sha256(xml).hexdigest() == expected, "O01-B model hash mismatch")
    return xml


if __name__ == "__main__":
    if not os.environ.get("SW_OUT"):
        raise SystemExit("Set SW_OUT to an external output directory")
    target = (Path(os.environ["SW_OUT"]) / "O01" / "inputs" / "O01-B.xml").resolve()
    require(not target.is_relative_to(ROOT.parents[2]), "Set SW_OUT outside the checkout")
    target.parent.mkdir(exist_ok=True, parents=True)
    model = control_model()
    if target.exists():
        require(target.read_bytes() == model, f"Conflicting file: {target}")
    else:
        with target.open("xb") as stream:
            stream.write(model)
    print(target)
