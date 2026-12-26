"""Recover the original knife motion and both W2 edit clocks from the public bread recording."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))


def digest(values):
    return hashlib.sha256(np.ascontiguousarray(values).view(np.uint8)).hexdigest()


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def clocks(spec):
    """Each line is a source sample request, including both views during the 12-frame fade."""
    material = np.minimum(np.arange(spec["field_start"] + spec["fade_frames"]), spec["material_hold"])
    field = np.asarray(spec["field_map"])
    require(len(material) == 262 and len(field) == 111, "Expected the complete crossfade")
    frames = np.r_[np.arange(len(material)), np.arange(len(field)) + spec["field_start"]]
    layer = np.r_[np.zeros(len(material), dtype=np.uint8), np.ones(len(field), dtype=np.uint8)]
    times = np.r_[145. + .12 * material, 157. + .12 * field]
    require(np.array_equal(np.unique(frames), np.arange(361)), "Missing shot frames")
    return frames, layer, times


def field_history(spec):
    """Expand the measured display field. The reconstructed motion never uses it as a force."""
    meta = json.loads((HERE / "observations.json").read_text())
    history = np.zeros((157, 72915), dtype="<f2")
    require(len(meta["changes"]) == len(history), "Incomplete field history")
    for i, changes in enumerate(meta["changes"]):
        if i:
            history[i] = history[i-1]
        if not changes:
            continue
        rows = np.asarray(changes, dtype=np.float64)
        ids = rows[:, 0].astype(np.int64)
        values = rows[:, 1].astype(history.dtype)
        require(np.array_equal(ids, rows[:, 0]) and np.all(np.diff(ids) > 0)
                and 0 <= ids[0] <= ids[-1] < history.shape[1], "Unexpected field index")
        require(np.all((values > history[i, ids]) & (values <= 1)), "Invalid or decreasing display damage")
        history[i, ids] = values
    require(digest(history) == meta["field_sha256"], "Damage field changed")
    instrument = np.asarray(meta["instrument"], dtype=float)
    require(instrument.shape == (111, 6) and np.isfinite(instrument).all()
            and np.array_equal(instrument[:, 0], np.arange(250, 361))
            and np.array_equal(instrument[:, 1], spec["field_map"])
            and (instrument[:, 2:] >= 0).all()
            and (np.diff(instrument[:, 4:], axis=0) >= 0).all(), "Invalid knife measurements")
    return history, {key: instrument[:, j] for j, key in enumerate(meta["columns"])}


def check_fields(history, readings, run, data):
    require(np.array_equal(run["fldmax"], history), "Incorrect cumulative damage field")
    for name, field in (("af", "field_source"), ("F", "force_N"), ("depth", "depth_mm"),
                        ("A", "area_cm2"), ("W", "work_upper_mJ")):
        require(np.array_equal(data[name], readings[field]), f"Incorrect measurement {field}")


def compare_sources(original, spec, states, times, particles, transforms, knife):
    root = original / "world/bread/data"
    with np.load(root / "v7/run.npz", allow_pickle=False) as source:
        require(np.array_equal(source["sel"], states) and np.array_equal(source["T"], times),
                "Mismatched shot indices or clock")
        require(np.array_equal(source["pos"], particles), "Loaf samples changed")
    with np.load(root / "v6/poses.npz", allow_pickle=False) as source:
        require(np.array_equal(source["sel"], states) and np.array_equal(source["T"], times),
                "Motion and material clocks disagree")
        reference = source["link_M"][:, spec["w2_link_for_native"]].astype(float)
        # The two packages use different local link frames. Calibrate each constant
        # change of basis on the first sample only, then evaluate all later samples.
        aligned = transforms @ (np.linalg.inv(transforms[0]) @ reference[0])
        delta = np.abs(aligned - reference)
        blade = np.abs(knife - source["knife_M"])
    residuals = dict(knife_max_position_component_m=float(blade[:, :3, 3].max()),
                     knife_max_rotation_component=float(blade[:, :3, :3].max()),
                     links_max_position_component_m=float(delta[..., :3, 3].max()),
                     links_max_rotation_component=float(delta[..., :3, :3].max()))
    require(max(residuals.values()) <= 1e-6, "Knife or hand motion differs from the production trajectory")
    return residuals


def extract(replay, spec, output, original=None, prepare=False, archive_positions=False):
    source = replay / "native_sources"
    meta = json.loads((source / "scene.json").read_text())
    require(meta["case"] == "bread" and meta["physics_steps"] == 0 and not meta["source_state_modified"],
            "Expected the unmodified surface recording")
    indices = np.array(spec["key_indices"], dtype=np.int64)
    require(len(indices) == 157 and np.all(np.diff(indices) > 0) and 0 <= indices[0] < indices[-1] < 2691,
            "Wrong selection of production states")
    require(sorted(spec["w2_link_for_native"]) == list(range(72)), "Invalid link correspondence")
    blade = next(i for i, geom in enumerate(meta["geoms"]) if geom["name"] == "knife_blade")
    with np.load(source / "scene.npz", allow_pickle=False) as scene:
        t = scene["times"][indices].astype("<f8")
        all_poses = scene["transforms"]
        links = all_poses[indices, :72].astype(float)
        knife = all_poses[indices, blade] @ np.linalg.inv(all_poses[0, blade])
    require(digest(t) == spec["time_s_sha256"] and np.all(np.diff(t) > 0), "Wrong original clock")
    require(links.shape == (157, 72, 4, 4) and np.isfinite(links).all() and np.isfinite(knife).all(),
            "Incomplete hand or knife poses")
    if archive_positions:
        require(original is not None, "The offline cut requires the production archive")
        with np.load(original / "world/bread/data/v7/run.npz", allow_pickle=False) as data:
            particles = data["pos"]
    else:
        data = np.load(source / "particles.npy", mmap_mode="r", allow_pickle=False)
        require(data.shape == (2691, 72915, 3) and data.dtype == np.dtype("<f4"), "Unexpected particle layout")
        particles = data[indices]
    require(particles.shape == (157, 72915, 3) and particles.dtype == np.dtype("<f4"), "Invalid shot layout")
    require(np.isfinite(particles).all() and digest(particles) == spec["particles_sha256"],
            "Positions differ from the original W2 cut")
    frame, layer, times = clocks(spec)
    history, readings = field_history(spec)
    require(times.min() >= t[0] and times.max() <= t[-1], "Shot exceeds available motion")
    report = dict(source_states=len(all_poses), selected_states=len(indices), particles=len(particles[0]),
                  position_source="production_archive" if archive_positions else "public_replay",
                  samples=len(indices)*particles.shape[1], source_hz=20, frames=361, fps=30,
                  crossfade_frames=12, layer_samples=len(times), time_range_s=[float(t[0]), float(t[-1])],
                  particles_sha256=spec["particles_sha256"], positions_match=True, solver_steps=0, rendered=False,
                  field_sha256=digest(history), displayed_field_samples=history.size,
                  measured_frames=len(readings["frame"]), peak_recorded_force_N=float(readings["force_N"].max()),
                  field_at_frame_289={k: float(v[39]) for k, v in readings.items()})
    if original:
        report["motion"] = compare_sources(original, spec, indices, t, particles, links, knife)
        with np.load(original / "world/bread/data/v7/run.npz", allow_pickle=False) as run, \
                np.load(original / "world/bread/data12.npz", allow_pickle=False) as instrument:
            check_fields(history, readings, run, instrument)
    if not prepare:
        from Rendering.harness.film.sampling import Samples
        from tasks.daily_life.bread.playback import shot, grains

        curve = Samples(t, particles)
        extra, checks = shot(spec, t, links, knife, frame, layer, times, curve, readings)
        report.update(checks)
        if original:
            extra.update(grains(original / "world/bread/data", curve, history, frame, layer, times))
            report.update(grain_anchors=extra["grain_frame"].tolist(),
                          loose_crumbs=len(extra["crumb_source_particle"]), crumb_grains=len(extra["crumb_owner"]),
                          final_active_crumbs=int(extra["crumb_active"][-1].sum()),
                          selected_grains=len(extra["grain_index"]), grain_bindings=1836735)
        np.savez(output / "knife.npz", source_index=indices, time_s=t, particles=particles,
                 link_world=links, blade_relative_to_start=knife, shot_frame=frame, layer=layer,
                 source_time_s=times, display_damage=history, **readings, **extra)
    with (output / "knife.json").open("x") as f:
        json.dump(report, f, allow_nan=False, indent=2)
        f.write("\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("replay", type=Path)
    p.add_argument("spec", type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--records-root", type=Path)
    p.add_argument("--archive-positions", action="store_true",
                   help="Read the 157 original selected states and check against the public cut digest")
    p.add_argument("--prepare", action="store_true")
    a = p.parse_args()
    if a.out.resolve().is_relative_to(HERE.parents[2]) or any((a.out / n).exists() for n in ("knife.npz", "knife.json")):
        p.error("Choose a fresh external directory")
    a.out.mkdir(parents=True, exist_ok=True)
    extract(a.replay, json.loads(a.spec.read_text()), a.out, a.records_root, a.prepare, a.archive_positions)
