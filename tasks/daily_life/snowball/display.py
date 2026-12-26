"""Compare the numerical W2 snow display with the unfiltered motion, by particle ID."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
FRAMES, POINTS = 341, 86581
DISPLAY_BYTES = 730147523
DISPLAY_SHA256 = "da6d90a280f804680d7d35e1c22f430c2c7ff07e6e0ff11a03da230d270eee33"
# Rows 1..340 of the production statistics, in the order returned by counts().
COUNTS_SHA256 = "86797473172c2ed4d95305813d8976dbfdbf31f068cf33168d758980e94f396d"
FIELDS = {
    "position_m": ("<f4", (3,)), "surface_radius_m": ("<f4", ()),
    "crumb_radius_m": ("<f4", ()), "density_field": ("<f2", ()),
    "turn_xyzw": ("<f2", (4,)), "mode": ("i1", ()), "d8_m": ("<f4", ()), "part": ("i1", ()),
}


def counts(frame, mode, surface, crumbs):
    """A particle can contribute to both layers. Count each layer separately."""
    return [frame, int(np.count_nonzero(mode & 1)), int(np.count_nonzero(mode & 2)),
            int(np.count_nonzero(surface > 0)), int(np.count_nonzero(crumbs > 0))]


def load_display(path):
    if path.stat().st_size != DISPLAY_BYTES:
        raise ValueError("Expected the full W2 snow display supplement")
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != DISPLAY_SHA256:
            raise ValueError("Unrecognized display supplement")
        stream.seek(0)
        with np.load(stream, allow_pickle=False) as source:
            if sorted(source.files) != sorted(FIELDS):
                raise ValueError("Missing or duplicated fields")
            data = {}
            for name, (dtype, tail) in FIELDS.items():
                a = source[name]
                if a.dtype != dtype or a.shape != (FRAMES, POINTS, *tail) or not np.isfinite(a).all():
                    raise ValueError(f"Invalid snow field {name}")
                data[name] = a
    return data


def nearest(a, b):
    distances = cKDTree(b).query(a)[0] * 1000
    return dict(median=float(np.median(distances)), p95=float(np.percentile(distances, 95)),
                maximum=float(np.max(distances)))


def compare(trajectory, supplement):
    with np.load(trajectory, allow_pickle=False) as src:
        if not np.array_equal(src["point_ids"], np.arange(POINTS)):
            raise ValueError("Need the full W2 trajectory in particle order")
        t = np.asarray(json.loads((HERE / "observations.json").read_text())["traces"])[:, 1]
        if not np.array_equal(src["shot_time_s"], t[-1] * np.arange(FRAMES) / 419):
            raise ValueError("Unexpected cut times")
        raw = src["positions_m"]
        if raw.shape != (FRAMES, POINTS, 3) or not np.isfinite(raw).all():
            raise ValueError("Incomplete particle motion")
    data = load_display(supplement)
    if not np.array_equal(raw[0], data["position_m"][0]):
        raise ValueError("Snow does not start in the same state")
    rows, closest = [], {}
    for i, (position, original) in enumerate(zip(data["position_m"], raw, strict=True)):
        r, c, mode = (data[k][i] for k in ("surface_radius_m", "crumb_radius_m", "mode"))
        present = (r > 0) | (c > 0)
        d = 1000 * np.linalg.norm(position.astype(float) - original, axis=1)
        rows.append(counts(i, mode, r, c) + [
            int(present.sum()), int((d > 1).sum()), int(((d > 1) & present).sum()),
            float(np.median(d)), float(np.percentile(d, 95)), float(np.max(d)),
        ])
        if i in (0, 127, 212, 273, 340):
            visible = position[present]
            closest[str(i)] = dict(raw_to_display=nearest(original, visible),
                                   display_to_raw=nearest(visible, original))
    digest = hashlib.sha256(np.asarray([r[:5] for r in rows[1:]], dtype="<i4")).hexdigest()
    if digest != COUNTS_SHA256:
        raise ValueError("Rebuilt counts differ from production")
    return dict(solver_steps=0, particle_samples=FRAMES*POINTS, source_transitions=FRAMES-1,
                display_sha256=DISPLAY_SHA256, raw_positions_sha256=hashlib.sha256(raw.tobytes()).hexdigest(),
                counts_sha256=digest, surface_offset_m=0.0018, nearest_center_mm=closest,
                columns=["frame", "carried", "moved", "surface", "crumb", "either",
                         "over_1mm", "present_over_1mm", "median_mm", "p95_mm", "max_mm"],
                observations=rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path)
    p.add_argument("supplement", type=Path)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    if a.out.resolve().is_relative_to(HERE.parents[2]) or a.out.exists():
        p.error("Choose a new output file outside the checkout")
    report = compare(a.trajectory, a.supplement)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with a.out.open("x") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print("Matched 340 display transitions. F273", report["observations"][273])


if __name__ == "__main__":
    main()
