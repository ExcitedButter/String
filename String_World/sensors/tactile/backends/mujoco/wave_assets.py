"""Retrieve only the Wave MJCF, required meshes and upstream notices."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.parse import quote
from urllib.request import urlopen

SOURCE = json.loads(Path(__file__).with_name("wave.json").read_text())


def validate(wave):
    for name, digest in SOURCE["files"].items():
        entry = Path(name)
        if entry.parts[0] != "wave_01":
            continue
        path = wave / entry.relative_to("wave_01")
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Missing or changed Wave model file {path}")


def install(wave):
    """Prepare the pinned files atomically. Never replace a collaborator's local model."""
    wave = wave.expanduser().resolve()
    if wave.exists():
        validate(wave)
        return
    base = wave.parent
    if base.exists() or wave.name != "wave_01" or base.is_relative_to(Path(__file__).resolve().parents[5]):
        raise ValueError(f"Provide a complete SW_SHARPA_WAVE or choose a new external directory for {wave}")
    base.parent.mkdir(parents=True, exist_ok=True)
    prefix = f'https://raw.githubusercontent.com/{SOURCE["repository"]}/{SOURCE["commit"]}/'
    with TemporaryDirectory(dir=base.parent) as temp:
        stage = Path(temp)

        def fetch(item):
            name, digest = item
            path = stage / name
            for attempt in range(3):
                try:
                    with urlopen(prefix + quote(name), timeout=120) as response:
                        data = response.read()
                    break
                except OSError:
                    if attempt == 2:
                        raise
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError(f"Unexpected SHA-256 for {name}")
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(fetch, SOURCE["files"].items()))
        validate(stage / "wave_01")
        stage.rename(base)
