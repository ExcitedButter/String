"""Rebuild the two numerical input archives outside the checkout."""
from pathlib import Path
import argparse
import hashlib
import json

import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def field(array):
    return hashlib.sha256(np.ascontiguousarray(array).tobytes()).hexdigest()


def read_arrays(source):
    rows = json.loads(source.read_text())
    arrays = {}
    for name, row in rows.items():
        if row["dtype"] not in {"<i8", "<f8", "<f4"}:
            raise ValueError(f"Unexpected numeric type in {source} / {name}")
        value = np.asarray(row["values"], dtype=row["dtype"]).reshape(row["shape"])
        if not np.isfinite(value).all() or field(value) != row["sha256"]:
            raise ValueError(f"Changed data in {source} / {name}")
        arrays[name] = value
    return arrays


def prepare(dest):
    task = Path(__file__).resolve().parents[1]
    source = task / "input"
    if dest.resolve().is_relative_to(task.parents[1]):
        raise ValueError("Choose an external work directory")
    dest.mkdir(exist_ok=True, parents=True)
    fixture = json.loads((source / "fixture.json").read_text())
    if sha(task / "bench.py") != fixture["bench_sha256"]:
        raise ValueError("Changed fixture geometry")
    for name in ("input", "exterior"):
        arrays = read_arrays(source / (name + ".json"))
        path = dest / (name + ".npz")
        if not path.exists():
            with path.open("xb") as stream:
                np.savez_compressed(stream, **arrays)
        # ZIP headers differ across NumPy builds. Compare every array byte,
        # shape and dtype before binding the local container to the run.
        with np.load(path, allow_pickle=False) as archive:
            if set(archive.files) != set(arrays):
                raise ValueError(f"Unexpected arrays in {path}")
            for key, original in arrays.items():
                value = archive[key]
                if (value.shape != original.shape or value.dtype.str != original.dtype.str
                        or field(value) != field(original)):
                    raise ValueError(f"Changed {path} / {key}")
        fixture["original_" + name + "_sha256"] = fixture[name + "_sha256"]
        fixture[name + "_sha256"] = sha(path)
    for filename, data in (("fixture.json", json.dumps(fixture, indent=2) + "\n"),
                           ("reference.json", (source / "reference.json").read_text())):
        path = dest / filename
        if path.exists() and path.read_text() != data:
            raise ValueError(f"Conflicting fixture at {path}")
        if not path.exists():
            path.write_text(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dest", type=Path)
    prepare(parser.parse_args().dest)
