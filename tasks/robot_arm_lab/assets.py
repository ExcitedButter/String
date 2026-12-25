"""Fetch the pinned upstream descriptions and redistributable browser libraries."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import io
import json
from pathlib import Path
import tarfile
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

HERE = Path(__file__).resolve().parent
LOCK = json.loads((HERE / "upstream.json").read_text())


def download(url):
    for attempt in range(3):
        try:
            with urlopen(url, timeout=45) as response:
                return response.read()
        except OSError:
            if attempt == 2:
                raise


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        temp.write(data)
    Path(temp.name).replace(path)


def fetch_file(job):
    path, url, expected = job
    def valid(data):
        header = f"blob {len(data)}\0".encode()
        return hashlib.sha1(header + data).hexdigest() == expected
    if path.is_file() and valid(path.read_bytes()):
        return
    data = download(url)
    if not valid(data):
        raise ValueError(f"Unexpected Git blob for {url}")
    save(path, data)


def fetch(out, *, models_only=False):
    jobs = []
    base = "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/" + LOCK["revision"]
    for model in LOCK["models"].values():
        for name, digest in model["blobs"].items():
            rel = model["directory"] + "/" + name
            jobs.append((out / rel, base + "/" + rel, digest))
    with ThreadPoolExecutor(max_workers=6) as pool:
        list(pool.map(fetch_file, jobs))
    if models_only:
        return
    members = {"@mujoco/mujoco": ["mujoco.js", "mujoco.wasm", "package.json"],
               "three": ["build/three.module.min.js", "LICENSE"],
               "webm-muxer":["build/webm-muxer.mjs","LICENSE"]}
    for package, paths in members.items():
        info = LOCK["packages"][package]
        cache = out / (package.split("/")[-1] + ".tgz")
        data = cache.read_bytes() if cache.exists() else b""
        def verified(payload):
            return "sha512-" + base64.b64encode(hashlib.sha512(payload).digest()).decode() == info["integrity"]
        if not verified(data):
            data = download(info["tarball"])
            if not verified(data):
                raise ValueError(f"Unexpected npm integrity for {package}")
            save(cache, data)
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
            for name in paths:
                target = package+"-LICENSE" if name=="LICENSE" else Path(name).name
                save(out / "browser" / target, archive.extractfile("package/"+name).read())
    licence = "https://raw.githubusercontent.com/google-deepmind/mujoco/3.7.0/LICENSE"
    if not (out/"browser"/"MuJoCo-LICENSE").exists():
        save(out/"browser"/"MuJoCo-LICENSE", download(licence))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--models-only", action="store_true")
    args = parser.parse_args()
    fetch(args.directory, models_only=args.models_only)
