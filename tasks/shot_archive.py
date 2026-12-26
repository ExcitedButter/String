"""Transfer only the W2 records needed by the six numerical readers, with no rendering tools."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys
from zipfile import ZIP_STORED, ZipFile, ZipInfo

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tasks.runtime import ROOT, external

BASE = ROOT / "tasks/daily_life"
SCENES = {"bread": ("scene.json", "scene.npz"), "cell_culture": ("scene.json", "scene.npz"),
          "shuffle": ("scene.npz",)}
# Additional pose, topology, grain-binding and audio inputs for the trajectory readers.
EXTRA = (
    "world/air/timeline9.json", "world/air/data/robot.npz",
    "world/bread/data/v6/poses.npz", "world/bread/data/display_rest.npz",
    "world/snow/data7/tile/links.npy", "world/cards/data/cards_scene.npz",
    "仿真记录/G2/delivered_20261128/surface_faces.npy", "仿真记录/harp_play.wav",
)
EXTRA_SHA256 = "c8dc04e43a2404c62c9c5b5af41153ff46be8ee1ab14457fa06fa29663c8f91a"


def groups():
    """Use a fixed file list. An input directory may also contain unrelated projects."""
    records = {
        "paper_plane": ["data/scene.npz", "data/plane5_labfit.npz", "data/dye5_measured.npz", "data12.json"],
        "water_pour": ["data12.npz"],
        "shuffle": ["data12.npz"],
        "bread": ["data/v7/run.npz", "data/v7/pts.npz", "data/v8_cut.npz", "data12.npz"],
        "snowball": ["data12.npz"],
        "harp": ["data/harp_scene.npz", "data/strings.npy", "data12.json"],
    }
    samples = json.loads((BASE / "water_pour/observations.json").read_text())["samples"]
    water = ["scene.npz", "scene.json"]
    for row in samples:
        frame, part = divmod(row[0], 4)
        water.append(f"frames/x_{frame}_{part}.npy" if part else f"frames/x_{frame}.npy")
    sources = {
        "water_pour": ["pipette_pour2/" + x for x in water],
        "snowball": ["fields/snow.npz"],
        "harp": ["fields/harp/strings/positions.npy"],
        "shuffle": [f"G2/delivered_20261128/{key}_{i}.npy" for i in range(11, 3622, 10) for key in ("x", "fr")],
    }
    for task, names in records.items():
        shot = json.loads((BASE / task / "shot.json").read_text())
        scene = shot["clip"]
        if not scene.isascii() or not scene.isalpha():
            raise ValueError(f"Unexpected clip ID for {task}")
        files = [f"world/{scene}/{name}" for name in names + ["hud12.json"]]
        files.extend("仿真记录/" + x for x in sources.get(task, ()))
        yield task, files, shot["records_sha256"]
    yield "trajectory", EXTRA, EXTRA_SHA256


def scenes(cases):
    """Use public file digests, independent of the local producer and the ZIP."""
    result = {}
    for case in cases:
        manifest = json.loads((BASE / case / "replay/files.json").read_text())
        items = {entry["path"]: entry["sha256"] for entry in manifest["files"]}
        for file in SCENES[case]:
            name = "native_sources/" + file
            result[f"scenes/{case}/replay/{name}"] = items[name]
    return result


def check_scenes(opener, cases):
    expected = scenes(cases)
    for name, target in expected.items():
        with opener(name) as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != target:
                raise ValueError(f"Public scene differs from the release manifest for {name}")
    return expected


def check(opener, *, include_scenes=False):
    """Match the per-shot checksums, including path names, in the order used by check_shots."""
    verified = set()
    for task, files, expected in groups():
        digest = hashlib.sha256()
        for name in sorted(files):
            if name in verified:
                raise ValueError(f"Repeated input {name}")
            with opener(name) as stream:
                digest.update(name.encode() + b"\0")
                digest.update(hashlib.file_digest(stream, "sha256").digest())
            verified.add(name)
        if digest.hexdigest() != expected:
            raise ValueError(f"Original record checksum differs for {task}")
    if include_scenes:
        verified.update(check_scenes(opener, SCENES))
    return sorted(verified)


def verify_bundle(archive):
    names = [name for _, files, _ in groups() for name in files]
    included = any(name.startswith("scenes/") for name in archive.namelist())
    if included:
        names.extend(scenes(SCENES))
    if sorted(archive.namelist()) != sorted(names) or any(f.compress_type != ZIP_STORED for f in archive.infolist()):
        raise ValueError("Expected the exact stored W2 inputs, each once")
    return check(archive.open, include_scenes=included)


def pack(folder, target, replay=None):
    folder = folder.resolve()
    if replay is not None:
        replay = replay.resolve()

    def read(name):
        path = replay / name.removeprefix("scenes/") if name.startswith("scenes/") else folder / name
        if path.resolve() != path or not path.is_file():
            raise ValueError(f"Expected a regular input {name}")
        return path.open("rb")

    files = check(read, include_scenes=replay is not None)
    with external(target).open("xb") as stream, ZipFile(stream, "w") as archive:
        for name in files:
            with read(name) as src, archive.open(ZipInfo(name), "w") as dst:
                shutil.copyfileobj(src, dst, 1024 * 1024)
    with ZipFile(target) as archive:
        return verify_bundle(archive)


def unpack(source, target):
    with ZipFile(source) as archive:
        files = verify_bundle(archive)
        if target is not None:
            folder = external(target)
            folder.mkdir(parents=True, exist_ok=False)
            for name in files:
                path = folder / name
                path.parent.mkdir(parents=True, exist_ok=True)
                with archive.open(name) as src, path.open("xb") as dst:
                    shutil.copyfileobj(src, dst, 1024 * 1024)
            check(lambda name: (folder / name).open("rb"), include_scenes=(folder / "scenes").exists())
        return files


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path, help="External ZIP or unpacked records for --check-scene")
    p.add_argument("--replay-root", type=Path, help="On pack, add five public scene files for offline trajectories")
    how = p.add_mutually_exclusive_group()
    how.add_argument("--pack", type=Path, help="Read a local directory with world and 仿真记录")
    how.add_argument("--unpack", type=Path, help="Check first, then extract into a new external directory")
    how.add_argument("--check-scene", choices=sorted(SCENES), help="Check one unpacked public scene")
    args = p.parse_args()
    if args.replay_root and not args.pack:
        p.error("--replay-root requires --pack")
    archive = external(args.archive)
    if args.check_scene:
        print(json.dumps(check_scenes(lambda name: (archive / name).open("rb"), [args.check_scene])))
        sys.exit(0)
    members = pack(args.pack, archive, args.replay_root) if args.pack else unpack(archive, args.unpack)
    with archive.open("rb") as f:
        print(json.dumps(dict(files=len(members), bytes=archive.stat().st_size,
                              sha256=hashlib.file_digest(f, "sha256").hexdigest())))
