"""Reconstruct W2 snow measurements at the original cut times without running a simulator."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from Rendering.harness.film.camera import camera


def require(ok, message):
    if not ok:
        raise ValueError(message)


def checksum(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def poses(data):
    delta = np.asarray(data["link_deltas"], dtype="<i8")
    require(delta.shape == (341, 72, 7) and len(set(data["link_names"])) == 72, "Missing robot transforms")
    encoded = delta.cumsum(axis=0, dtype="<i8")
    require(hashlib.sha256(encoded.tobytes()).hexdigest() == data["pose_sha256"], "Robot poses changed")
    values = encoded * 1e-9
    quat = values[:, :, 3:]
    require(np.max(abs(np.linalg.norm(quat, axis=-1) - 1)) < 1e-8, "Invalid orientations")
    links = np.zeros((341, 72, 4, 4))
    links[:, :, 3, 3] = 1
    links[:, :, :3, 3] = values[:, :, :3]
    links[:, :, :3, :3] = Rotation.from_quat(quat.reshape(-1, 4)).as_matrix().reshape(341, 72, 3, 3)
    palms = []
    for name, center in data["palm_centers_m"].items():
        link = links[:, data["link_names"].index(name)]
        palms.append(link[:, :3, :3] @ center + link[:, :3, 3])
    return links, np.linalg.norm(palms[0] - palms[1], axis=1) * 1000


def panel(data, gap):
    """Recover the published median from the in-range histogram on a log scale."""
    bins = np.asarray(data["bins"])
    counts = np.asarray(data["counts"])
    require(bins.shape == (25,) and np.allclose(bins, np.geomspace(.5, 8, 25), atol=1e-14, rtol=0)
            and counts.shape == (129, 26) and np.array_equal(counts[:, 0], np.arange(212, 341))
            and np.all(counts >= 0), "Incomplete snow histograms")
    rows, metrics = [], []
    for frame, total, *values in counts:
        require(0 < sum(values) <= total <= data["particles"], "Invalid packing counts")
        cdf = np.cumsum(values) / sum(values)
        k = int(np.searchsorted(cdf, .5))
        before = cdf[k-1] if k else 0.
        weight = (.5 - before) / (cdf[k] - before)
        packing = bins[k] * (bins[k+1] / bins[k])**weight
        share = 100 * total / data["particles"]
        rows.append([int(frame), f"{gap[frame]:.1f} mm", f"{share:.2f} %", f"{packing:.3f} ×"])
        metrics.append([frame, gap[frame], share, packing])
    require(rows == json.loads((HERE / "shot.json").read_text())["panel_frames"], "Snow readouts changed")
    return np.asarray(metrics)


def resample(source_time, samples, t):
    """Evaluate recorded point coordinates and eighth-neighbour distances in bounded batches."""
    result = np.empty((len(t), samples.shape[1], 4), dtype="<f4")
    for i in range(0, samples.shape[1], 1024):
        block = samples[:, i:i+1024]
        result[:, i:i+1024] = PchipInterpolator(source_time, block, axis=0, extrapolate=False)(t)
    require(np.isfinite(result).all() and (result[:, :, 3] > 0).all(), "Invalid interpolated snow trajectory")
    return result


def recover(output, original=None, prepare=False):
    data = json.loads((HERE / "observations.json").read_text())
    links, gap = poses(data)
    metrics = panel(data, gap)
    ids = np.asarray(data["point_ids"], dtype=int)
    table = np.asarray(data["traces"])
    require(table.shape == (249, 258) and ids.shape == (64,) and np.all(np.diff(ids) > 0)
            and ids[0] == 0 and ids[-1] == 86580 and np.all(np.diff(table[:, :2], axis=0) > 0),
            "Incomplete samples or invalid clock")
    sample = table[:, 2:].astype("<f4").reshape(249, len(ids), 4)
    require(hashlib.sha256(sample.tobytes()).hexdigest() == data["sample_sha256"], "Snow samples changed")
    t = table[-1, 1] * np.arange(341) / 419
    view = camera(HERE / "camera.json", len(t))
    report = dict(saved_states=249, total_particles=86581, shot_frames=len(t), links=72, solver_steps=0,
                  camera_frames=len(t),
                  readouts=len(metrics), raw_source_end_s=table[-1, 1], last_shot_time_s=t[-1],
                  time_s_at_273=t[273], palm_gap_mm_at_273=gap[273], share_percent_at_273=metrics[61, 2],
                  typical_packing_at_273=metrics[61, 3], full_particle_set=bool(original))
    if original:
        raw = original / "仿真记录/fields/snow.npz"
        fitted = original / "world/snow/data7/tile/links.npy"
        require(checksum(raw) == data["archive_sha256"] and checksum(fitted) == data["links_sha256"],
                "Unexpected production archive or poses")
        target = np.load(fitted, mmap_mode="r", allow_pickle=False)[:341]
        err = np.abs(target - links)
        report.update(max_link_translation_component_m=float(err[:, :, :3, 3].max()),
                      max_link_rotation_component=float(err[:, :, :3, :3].max()))
        require(err[:, :, :3, 3].max() < 1e-9 and err.max() < 1e-7, "Robot pose mismatch")
        with np.load(raw, allow_pickle=False) as src:
            require(np.array_equal(src["sel"], table[:, 0]) and np.array_equal(src["time"], table[:, 1]),
                    "Wrong production clock")
            full = np.concatenate((src["pos"], src["d8"][:, :, None]), axis=2)
        require(full.shape == (249, 86581, 4) and np.array_equal(full[:, ids], sample), "Snow mismatch")
        ids = np.arange(full.shape[1])
        sample = full
    report["tracked_particles"] = len(ids)
    if not prepare:
        traj = resample(table[:, 1], sample, t)
        rho = (data["reference_length_m"] / traj[:, :, 3].astype(float)) ** 3
        require(np.isfinite(rho).all(), "Nonfinite relative packing")
        np.savez(output / "trajectory.npz", shot_time_s=t, source_time_s=table[:, 1],
                 source_index=table[:, 0].astype(int), link_world=links, names=data["link_names"],
                 point_ids=ids, positions_m=traj[:, :, :3], d8_m=traj[:, :, 3],
                 relative_density=rho.astype("<f4"), readouts=metrics, **view)
        report["particle_samples"] = len(t) * len(ids)
    with (output / "trajectory.json").open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--records-root", type=Path)
    p.add_argument("--prepare", action="store_true")
    args = p.parse_args()
    if args.out.resolve().is_relative_to(HERE.parents[1]) or any(
            (args.out / f"trajectory.{ext}").exists() for ext in ("npz", "json")):
        p.error("Use an empty external output directory")
    args.out.mkdir(parents=True, exist_ok=True)
    recover(args.out, args.records_root, args.prepare)
