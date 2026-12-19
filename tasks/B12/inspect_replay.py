"""Check the 15,284-frame three-arm recording and build an offline viewer."""
import argparse
import base64
import csv
import gzip
import hashlib
import json
import os
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DATA = HERE / "replay"
TRACE = "6191d7bf846973124ce02e69bae7d6ea45ee238bdb1a815e31aa13acbc8dae5d"
FRAMES = 15_284
STRIDE = 3 * (210 + 672 + 106)


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def rows(path, expected=None):
    count = 0
    with path.open(encoding="utf8") as f:
        for count, line in enumerate(f, 1):
            if expected is not None:
                check(count <= expected, f"Extra frame in {path.name}")
            yield json.loads(line)
    if expected is not None:
        check(count == expected, f"Truncated {path.name}")


def unpack(row, width=STRIDE):
    """Expand runs of unchanged coordinates. Each delta is a signed int16."""
    result = []
    for v in row:
        if isinstance(v, list):
            check(len(v) == 1 and type(v[0]) is int and 3 <= v[0] <= width - len(result),
                  "Invalid zero run")
            result.extend([0] * v[0])
        else:
            check(type(v) is int and -32768 <= v < 32768, "Invalid coordinate delta")
            result.append(v)
    check(len(result) == width, "Wrong number of coordinates")
    return result


def load(folder=DATA):
    m = json.loads((folder / "scene.json").read_text(encoding="utf8"))
    check((m["frames"], m["stride"], m["width"], m["qscale"], m["bytes"]) ==
          (FRAMES, STRIDE, 64, 500, 113854336), "Unexpected capture layout")
    check([m[k] for k in ("nr", "ns", "nd", "fps", "ticks")] == [210, 672, 106, 24, 60],
          "Unexpected node counts or time base")
    check(len(m["shapes"]) == 243 and m["traceHash"] == TRACE, "Unknown scene")
    raw = bytearray(m["bytes"])

    def at(spec):
        start, n, kind = spec
        check(kind in ("i2", "u2", "i4", "f4") and n > 0 and start >= 0, "Array layout")
        return np.frombuffer(raw, "<" + kind, n, start)

    a = {name: at(spec) for name, spec in m["arrays"].items()}
    tables = {}
    for arm, group, material, scale, p, t in m["shapes"]:
        check(arm in (-1, 0, 1, 2) and scale > 0 and p[1] % 3 == t[1] % 3 == 0,
              "Mesh header")
        for spec in (p, t):
            check(tables.setdefault(spec[0], spec) == spec, "Mesh alias")
    for name in ("props", "wire", "tri", "colors", "rest", "detail"):
        off, size, kind = m["arrays"][name]
        tables[off] = [off, 18 if name == "detail" else size, kind]
    for off, values in rows(folder / "geometry.jsonl"):
        check(off in tables and len(values) == tables[off][1], "Static array size")
        at(tables.pop(off))[:] = values
    check(not tables, "Missing geometry")
    for *_, vertices, indices in m["shapes"]:
        check(at(indices).max() < vertices[1] // 3, "Triangle outside its mesh")
    check(a["tri"].max() < m["ns"], "Triangle outside the flexible insert")
    a["detail"].reshape(-1, 18)[1:] = a["detail"][:18]
    xyz = a["xyz"].reshape(FRAMES, STRIDE)
    for f, row in enumerate(rows(folder / "points.jsonl", FRAMES)):
        xyz[f] = unpack(row)
    rig = a["xf"].reshape(FRAMES, 3, 64)
    columns = (a["stage"].reshape(FRAMES, 18), *rig.transpose(1, 0, 2),
               a["telemetry"].reshape(FRAMES, 12))
    for f, row in enumerate(rows(folder / "rig.jsonl", FRAMES)):
        check(len(row) == len(columns), f"Rig row {f}")
        for col, v in zip(columns, row):
            if v is None:
                check(f > 0, "Cannot reuse the first frame")
                col[f] = col[f-1]
            else:
                check(len(v) == col.shape[1], f"Invalid rig width at {f}")
                col[f] = v
    check(hashlib.sha256(raw).hexdigest() == TRACE, "Recorded trace does not match the source")
    return m, raw, a


def points_at(m, arrays, frame):
    check(0 <= frame < m["frames"], "Frame outside the recording")
    # The source wraps signed 16-bit temporal differences before scaling to mm.
    delta = arrays["xyz"].reshape(m["frames"], -1, 3)
    return delta[:frame+1].sum(axis=0, dtype=np.int16) / m["qscale"]


def write_csv(out, frame, meta, arrays):
    path = out / f"points-{frame:05}.csv"
    coords = points_at(meta, arrays, frame)
    with path.open("w", encoding="utf8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["frame0", "seconds", "body", "node", "x_mm", "y_mm", "z_mm"])
        pos = 0
        for body, n in (("strand", meta["nr"]), ("insert", meta["ns"]), ("arc", meta["nd"])):
            for i, xyz in enumerate(coords[pos:pos+n]):
                writer.writerow([frame, frame/meta["fps"], body, i, *xyz])
            pos += n
    return path


def write_viewer(out, meta, payload):
    renderer = (ROOT / "Rendering" / "mesh_view.js").read_text(encoding="utf8")
    html = (HERE / "viewer.html.in").read_text(encoding="utf8")
    for marker, body in (("/* MESH_VIEW */", renderer),
                         ("/* SCENE */", json.dumps(meta, separators=(",", ":")).replace("<", "\\u003c")),
                         ("/* DATA */", json.dumps(base64.b64encode(
                             gzip.compress(payload, compresslevel=4, mtime=0)).decode("ascii")))):
        check(html.count(marker) == 1, f"Missing template marker {marker}")
        html = html.replace(marker, body)
    path = out / "B12.html"
    path.write_text(html, encoding="utf8")
    return path


def output_folder(value):
    check(value, "Set SW_OUT outside the checkout or supply --out")
    out = Path(value).expanduser().resolve()
    check(not out.is_relative_to(ROOT), "Use an output directory outside the checkout")
    out.mkdir(parents=True, exist_ok=True)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true", help="write a self-contained WebGL 2 viewer")
    parser.add_argument("--frame", type=int, help="export a zero-based frame to millimetre CSV")
    default = Path(os.environ["SW_OUT"]) / "B12" if os.environ.get("SW_OUT") else None
    parser.add_argument("--out", type=Path, default=default)
    args = parser.parse_args()
    if args.frame is not None and not 0 <= args.frame < FRAMES:
        parser.error("Choose a frame from 0 to 15283")
    if args.viewer or args.frame is not None:
        out = output_folder(args.out)
    m, raw, a = load()
    print(f"Verified {m['frames']} frames, {m['nodes']} nodes, {len(m['shapes'])} parts, SHA-256 {TRACE}")
    if args.frame is not None:
        print(write_csv(out, args.frame, m, a))
    if args.viewer:
        print(write_viewer(out, m, raw))


if __name__ == "__main__":
    main()
