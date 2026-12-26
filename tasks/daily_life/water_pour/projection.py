"""Compare simulated and recorded water distributions at the fitted W2 cameras."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.camera import project
from Rendering.harness.film.particles import projected_distance
from tasks.daily_life.water_pour.measure import COUNT, TICKS, Beaker, require
from tasks.daily_life.water_pour.trajectory import (
    FIRST_FILM_FRAME,
    clock,
    fitted_camera,
    read_states,
    sample_data,
)


def station(points, beaker, tick):
    """Use the nominal measurement cylinder and interpolated pose from the panel."""
    k, q = divmod(tick, 4)
    pose = beaker.body[k] * (1 - q / 4) + beaker.body[k + 1] * (q / 4)
    local = (points - pose[:3, 3]) @ pose[:3, :3]
    return (
        (np.hypot(local[:, 0], local[:, 1]) < 0.033)
        & (local[:, 2] > 0.055)
        & (local[:, 2] < 0.075)
    )


def differences(a, b):
    return {
        "centroid_px": float(np.linalg.norm(a.mean(axis=0) - b.mean(axis=0))),
        "transport_px": projected_distance(a, b),
    }


def compare_points(camera, a, b, take_a, take_b):
    pa, pb = project(camera, a), project(camera, b)
    sa, sb = pa[take_a], pb[take_b]
    # The original panel suppresses the speed if the station is too sparse.
    # Here we compare spatial distributions only, with no velocity estimates.
    jet = differences(sa, sb) if min(len(sa), len(sb)) >= 20 else None
    return {
        "all": differences(pa, pb),
        "station": jet,
        "recorded_count": len(sa),
        "simulated_count": len(sb),
    }


def summary(rows, key):
    result = {"samples": sum(r[key] is not None for r in rows)}
    if not result["samples"]:
        return result
    for metric in ("centroid_px", "transport_px"):
        values = [r[key][metric] for r in rows if r[key] is not None]
        result[metric] = {
            "median": float(np.median(values)),
            "rms": float(np.mean(np.square(values)) ** 0.5),
            "p95": float(np.percentile(values, 95)),
            "maximum": max(values),
        }
    return result


def compare(records, run):
    raw = records / "仿真记录/pipette_pour2"
    beaker = Beaker(raw / "scene.npz", raw / "scene.json")
    meta, ids, selected = sample_data()
    ref = read_states(raw, True, beaker, meta, ids, selected)
    solve = read_states(run, False, beaker, meta, ids, selected)
    frames, layers, samples = clock()
    cameras = fitted_camera(samples)["camera_projection"]
    rows = []
    for i in np.unique(samples):
        # Each distinct physical state has equal weight. Do not count held
        # poses twice or count the same instant on different layers twice.
        use = np.flatnonzero(samples == i)
        require(
            np.all(cameras[use] == cameras[use[0]]),
            "One source state has different cameras",
        )
        a = ref[i].astype(float) - beaker.shift
        b = solve[i].astype(float)
        take_a = station(a, beaker, TICKS[i])
        take_b = station(b, beaker, TICKS[i])
        row = compare_points(cameras[use[0]], a, b, take_a, take_b)
        source = int(i) + FIRST_FILM_FRAME
        if 520 <= source <= 644:
            require(
                row["recorded_count"] == meta["field"][source - 520][4],
                f"Recorded station count changed at {source}",
            )
        row.update(
            source=source,
            quarter_tick=TICKS[i],
            wide=frames[use[layers[use] == 0]].tolist(),
            field=frames[use[layers[use] == 1]].tolist(),
        )
        rows.append(row)
    require(
        len(rows) == 215 and sum(len(r["field"]) for r in rows) == 125,
        "Missing camera times",
    )
    result = {
        "particles": COUNT,
        "directions": 8,
        "pixels": [1280, 720],
        "camera": "estimated_from_clip",
        "source_states": len(rows),
        "shot_frames": len(np.unique(frames)),
        "layers": len(samples),
    }
    for name in ("wide", "field", "unique"):
        subset = [r for r in rows if name == "unique" or r[name]]
        volumes = np.array([r["simulated_count"] - r["recorded_count"] for r in subset])
        result[name] = {
            "states": len(subset),
            "all": summary(subset, "all"),
            "station": summary(subset, "station"),
            "station_count_mae": float(np.abs(volumes).mean()),
            "station_count_peak": int(np.abs(volumes).max()),
            "one_sparse": sum(
                (r["recorded_count"] < 20) != (r["simulated_count"] < 20)
                for r in subset
            ),
        }
    result["states"] = rows
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records-root", type=Path, required=True)
    parser.add_argument(
        "--run",
        type=Path,
        required=True,
        help="The robot run's cell_culture/pour/run directory",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists() or args.out.resolve().is_relative_to(HERE.parents[2]):
        parser.error("Choose a new report outside the checkout")
    report = compare(args.records_root, args.run)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as f:
        json.dump(report, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")
    print(json.dumps(report["unique"], allow_nan=False))


if __name__ == "__main__":
    main()
