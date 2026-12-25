"""Install the pinned, single-threaded MuJoCo JS runtime in an external directory."""
import argparse
import base64
import hashlib
from io import BytesIO
import json
import os
from pathlib import Path
import tarfile
from tempfile import TemporaryDirectory
from urllib.request import urlopen

WORLD = Path(__file__).resolve().parents[2]
LOCK = json.loads((WORLD / "solvers/mujoco/wasm.json").read_text())
FILES = ("package.json", "mujoco.js", "mujoco.wasm")


def validate(folder):
    meta = json.loads((folder / "package.json").read_text())
    if (meta.get("type"), meta.get("name"), meta.get("version")) != ("module", "@mujoco/mujoco", LOCK["version"]):
        raise ValueError("Use the original @mujoco/mujoco 3.7.0 package directory, including package.json")
    for name in FILES:
        if hashlib.sha256((folder / name).read_bytes()).hexdigest() != LOCK["files"][name]:
            raise ValueError(f"Changed runtime file {folder / name}")


def install(folder, archive=None):
    folder = folder.expanduser().resolve()
    if folder.is_relative_to(WORLD.parent):
        raise ValueError("Choose a runtime path outside the repository")
    if folder.exists():
        validate(folder)
        return
    if archive:
        data = archive.read_bytes()
    else:
        with urlopen(LOCK["tarball"], timeout=120) as response:
            data = response.read()
    if "sha512-" + base64.b64encode(hashlib.sha512(data).digest()).decode() != LOCK["integrity"]:
        raise ValueError("Unexpected @mujoco/mujoco archive")
    folder.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=folder.parent) as temp:
        stage = Path(temp)
        with tarfile.open(fileobj=BytesIO(data), mode="r:gz") as tar:
            for name in FILES:
                (stage / name).write_bytes(tar.extractfile("package/" + name).read())
        validate(stage)
        stage.rename(folder)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(os.environ.get("SW_OUT", WORLD.parents[1] / "String_World_runs"))
    parser.add_argument("--out", type=Path, default=default / "dependencies/mujoco-3.7.0")
    parser.add_argument("--archive", type=Path, help="Existing upstream mujoco-3.7.0.tgz")
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.verify:
        validate(args.out)
    else:
        install(args.out, args.archive)
    print(args.out.resolve())
