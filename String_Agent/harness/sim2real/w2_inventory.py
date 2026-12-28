"""Inspect action archive structure offline. Never infer real robot coordinates."""
import math
import os
from pathlib import Path
import re
import sys
import zipfile
import zlib

import numpy as np


MAX_FILE = 128 * 1024 * 1024
MAX_EXPANDED = 256 * 1024 * 1024
MAX_TRACK = 16 * 1024 * 1024


def _read_header(stream, total):
    version = np.lib.format.read_magic(stream)
    readers = {(1, 0): np.lib.format.read_array_header_1_0,
               (2, 0): np.lib.format.read_array_header_2_0}
    if version not in readers:
        raise ValueError("Unsupported NPY format")
    shape, _, dtype = readers[version](stream, max_header_size=8192)
    if dtype.hasobject or dtype.kind not in 'biufSU' or dtype.itemsize < 1:
        raise ValueError("Unsupported dtype or object array")
    if len(shape) > 8 or any(type(n) is not int or not 0 <= n <= MAX_EXPANDED for n in shape):
        raise ValueError("Invalid dimensions")
    length = math.prod(shape) * dtype.itemsize
    if stream.tell() + length != total:
        raise ValueError("Array size does not match member length")
    return dict(shape=list(shape), dtype=dtype.str, bytes=length)


def _track(archive, arrays, key):
    field = arrays[key]
    if field['bytes'] > MAX_TRACK or np.dtype(field['dtype']).kind not in 'fiu':
        raise ValueError(f"{key}: need a bounded real numeric array")
    with archive.open(key + '.npy') as stream:
        data = np.lib.format.read_array(stream, allow_pickle=False, max_header_size=8192)
    if not np.all(np.isfinite(data)):
        raise ValueError(f"{key}: nonfinite samples")
    return data


def inspect_archive(path: Path):
    if path.is_symlink() or not path.is_file() or path.stat().st_size > MAX_FILE:
        raise ValueError("Use a local NPZ up to 128 MiB")
    result = dict(status='unclassified', arrays={}, hardware_commands=False, deployment_approved=False,
                  motion_sent=False, target_pose=None, arm_side=None, verified_for_station=False)
    arrays = result['arrays']
    try:
        with zipfile.ZipFile(path) as archive:
            members = archive.infolist()
            if not 1 <= len(members) <= 256 or sum(m.file_size for m in members) > MAX_EXPANDED:
                raise ValueError("Too many members or excessive expanded size")
            for member in members:
                if (not re.fullmatch(r'[\w.-]{1,150}\.npy', member.filename)
                        or member.filename.startswith('.') or member.filename[:-4] in arrays
                        or member.flag_bits & 1 or member.compress_type not in (0, 8)):
                    raise ValueError("Unsupported, unsafe or duplicate archive member")
                with archive.open(member) as stream:
                    arrays[member.filename[:-4]] = _read_header(stream, member.file_size)
            if 'time_s' not in arrays:
                return result
            times = _track(archive, arrays, 'time_s')
            if (times.ndim != 1 or len(times) < 2 or not np.all(times[1:] > times[:-1])):
                raise ValueError("time_s must be strictly increasing and one-dimensional")
            result['samples'] = len(times)
            if 'joints_rad' in arrays:
                if arrays['joints_rad']['shape'] != [len(times), 6]:
                    raise ValueError("joints_rad must have six columns aligned to time_s")
                _track(archive, arrays, 'joints_rad')
                result['status'] = 'candidate'
    except (OSError, zipfile.BadZipFile, EOFError, OverflowError, zlib.error, SyntaxError,
            TypeError, RecursionError, NotImplementedError) as exc:
        raise ValueError("Unreadable or unsupported NPZ") from exc
    return result


def inventory(paths):
    records = []
    for path in paths:
        try:
            records.append(dict(name=path.name, **inspect_archive(path)))
        except ValueError as exc:
            records.append(dict(name=path.name, status='invalid', reason=str(exc)[:240]))
    return dict(archives=records, hardware_commands=False, deployment_approved=False,
                motion_sent=False, selected_trajectory=None,
                scope="Only time_s and joints_rad payloads are checked. Other arrays are listed by header. "
                      "Confirm joint order, units, frames, tool, robot, action and timebase independently.")


def submit_inventory(args):
    from ..io import read_json
    from ..runner import run_experiment
    from . import ROOT
    source, output = args.inputs.resolve(strict=True), args.directory.resolve()
    if output.exists() or output.is_relative_to(ROOT) or output.is_relative_to(source):
        raise ValueError("Choose a new run folder outside the checkout and inputs")
    paths = sorted(source.glob("*.npz"))
    if not 1 <= len(paths) <= 256 or any(p.is_symlink() or not p.is_file() or
            p.stat().st_size > MAX_FILE for p in paths) or sum(p.stat().st_size for p in paths) > 512*1024**2:
        raise ValueError("Use a folder of 1–256 regular NPZ files, each <=128 MiB, total <=512 MiB")
    here = Path(__file__).resolve()
    spec = dict(phase="infrastructure", task_revision=1,
                question="Which W2 archives contain time-aligned joint data for manual review?",
                identity=dict(workflow="sim2real-inventory", hardware_commands=False),
                cwd=str(here.parents[2]), wall_timeout_s=150,
                argv=[sys.executable, "-B", "-m", "harness.sim2real.w2_inventory", *map(str, paths)],
                files=[dict(path=str(here), role="code")]+[dict(path=str(p), role="input") for p in paths],
                expected_outputs=[dict(path="inventory.json", format="json", required_keys=["archives"],
                                       required_values=dict(hardware_commands=False, deployment_approved=False,
                                                            motion_sent=False))])
    run = run_experiment(spec, output)
    if run["status"] != "completed":
        return dict(status=run["status"], stderr=(output / "stderr.log").read_text()[-800:]), 1
    result = read_json(output / "inventory.json")
    counts = {k:sum(r["status"] == k for r in result["archives"])
              for k in ("candidate", "unclassified", "invalid")}
    return dict(process="completed", review=str(output / "inventory.json"), counts=counts,
                hardware_commands=False, deployment_approved=False, motion_sent=False), 0


if __name__ == "__main__":
    from ..io import atomic_json
    atomic_json(Path(os.environ["H4D_RUN_DIR"]) / "inventory.json", inventory(map(Path, sys.argv[1:])))
