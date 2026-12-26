"""Map the published STRING World cuts back to six W2 trajectories, without rendering."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import PchipInterpolator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from Rendering.harness.film import edits

# Half-open 30 Hz scene ranges from the publication edit. The chapter markers
# include travelling shots. The final 45 frames before the next case are excluded.
CUTS = {
    "water_pour": (426, 215, "Pouring liquid"),
    "paper_plane": (686, 393, "Air and a paper plane"),
    "shuffle": (1124, 360, "Shuffling cards"),
    "bread": (1529, 361, "Cutting bread"),
    "snowball": (1935, 341, "Shaping snow"),
    "harp": (2321, 492, "Plucking the harp"),
}
EDITIONS = {
    "d8dffb920ccea84478e6fc154b1891926b8e5939d91eb6421bf8c7a906fd9acc": ("current", 9538, 4907),
    "76f004cfd7b50d4d55f92f199489721f58dab38b228da1480903019d9213ae47": ("v23-master", 9538, 4907),
    "07c093631cb47f3bafcf09f47012f92ca1b92e562cbf38c9ede6cb3b48b031c0": ("extended", 10509, 5878),
}
EVOLUTION = "6cf7f0b2ebf1b937e8bea4f8fa4be4c8fc104f7d0012dd2cece8df58e1552935"


def harp_clock(ticks):
    """Fractional room-shot time used for audio. Picture selection rounds this time."""
    curve = PchipInterpolator([0, 38, 83, 134, 176, 196, 252, 492],
                              [0, 51, 108, 177, 235, 256, 312, 552])
    return curve(ticks)


def selection(task):
    n = CUTS[task][1]
    if task == "harp":
        # Preserve the complete 208-sample graph. Accelerate only the room shot.
        return np.rint(harp_clock(np.arange(n))).astype(int)
    if task == "water_pour":
        return np.r_[np.arange(120), np.arange(240, 335)]
    return np.arange(n)


def pour_transition():
    """The 20-frame wipe has two source frames at the same primary MPM time."""
    where = np.arange(100, 120)
    y, x = np.mgrid[:90, :160] * 8.0 + 3.5
    t = np.clip(((where[:, None, None]-100) / 19 * 1741 - x - .185*y) / 327, 0, 1)
    return where, where + 120, t*t*(3-2*t)


def spec(task):
    return json.loads((ROOT / "tasks/daily_life" / task / "shot.json").read_text())


def physical_times(task, data, count):
    """Keep all active edit layers. A shot can blend two different physical times."""
    frames = [[] for _ in range(count)]

    def add(numbers, values, layer):
        for number, value in zip(numbers, values, strict=True):
            if int(number) != number or not 0 <= number < count or not np.isfinite(value):
                raise ValueError(f"Invalid {task} source clock")
            row = frames[int(number)]
            if any(item["layer"] == layer for item in row):
                raise ValueError(f"Duplicate {task} layer at {number}")
            row.append(dict(layer=layer, time_s=float(value)))

    if task in {"bread", "water_pour"}:
        numbers, layers = data["shot_frame"], data["layer"]
        if numbers.shape != layers.shape or not np.isin(layers, (0, 1)).all():
            raise ValueError(f"Invalid {task} layers")
        if task == "water_pour":
            samples, clock = data["sample"], data["integration_time_s"]
            if (samples.shape != numbers.shape or samples.dtype.kind not in "iu"
                    or (samples < 0).any() or (samples >= len(clock)).any()):
                raise ValueError("Invalid water sample index")
            times = clock[samples]
        else:
            times = data["source_time_s"]
        for layer, name in enumerate(("wide" if task == "water_pour" else "material", "field")):
            take = layers == layer
            add(numbers[take], times[take], name)
    elif task == "harp":
        for name in ("room", "sound"):
            add(data[name+"_frame"], data[name+"_state"]/50, name)
    elif task == "paper_plane":
        add(data["frame"], data["time_s"], "sheet")
    else:
        add(range(count), data["shot_time_s"], "motion")
    if not all(frames):
        raise ValueError(f"Incomplete {task} source clock")
    return frames


def source(task, root):
    name = {"bread": "knife", "paper_plane": "flight"}.get(task, "trajectory") + ".npz"
    base = root / task
    for folder in (base, base / "trajectory", base / "film"):
        if (folder / name).is_file():
            return folder / name
    raise ValueError(f"Missing {task} trajectory in {base}")


def timeline(task, root):
    start, count, title = CUTS[task]
    shot = spec(task)
    path = source(task, root)
    with np.load(path, allow_pickle=False) as data:
        clocks = physical_times(task, data, shot["frames"])
    with path.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    rows = []
    for i, short in enumerate(selection(task).tolist()):
        keys = [short]
        if task == "water_pour" and 100 <= i < 120:
            keys.append(i+120)
            if clocks[short][0]["time_s"] != clocks[i+120][-1]["time_s"]:
                raise ValueError(f"Unmatched pour transition at {start+i}")
        entry = dict(feature_frame=start+i, sources=[dict(short_frame=k, layers=clocks[k]) for k in keys])
        if keys[-1] >= shot["readout_frame"]:
            entry["panel_row"] = keys[-1] - shot["readout_frame"]
        rows.append(entry)
    panel = [row["panel_row"] for row in rows if "panel_row" in row]
    if panel != list(range(8 if task == "water_pour" else 0, len(shot["panel_frames"]))):
        raise ValueError(f"Unmatched {task} readout clock")
    return dict(title=title, start=start, end_exclusive=start+count, short_frames=shot["frames"],
                source_sha256=digest, panel_rows=sum("panel_row" in row for row in rows), frames=rows)


def compare(film, clips, evolution=None):
    with film.open("rb") as stream:
        key = hashlib.file_digest(stream, "sha256").hexdigest()
    if key not in EDITIONS:
        raise ValueError("Supply the published current, v23 master or extended edition")
    edition, n, sound_start = EDITIONS[key]
    chapters = edits.identify(film, key, n, (1920, 1080))
    for name, frame in [(title, first) for first, _, title in CUTS.values()] + [
            ("Surface tension", 546), ("Simulator Self-Evolution", sound_start),
            ("Simulation comparison", sound_start+750)]:
        if chapters.get(name) != frame:
            raise ValueError(f"Unexpected chapter start for {name}")
    result = dict(edition=edition, feature_sha256=key, feature_frames=n, chapters_verified=True,
                  evolution_start=sound_start, evolution_frames=750, sections={})
    world = edits.luminance(film, 0, 2813)
    for task, (first, count, _) in CUTS.items():
        shot = spec(task)
        clip = clips / (shot["clip"] + ".mp4")
        edits.identify(clip, shot["sha256"], shot["frames"], (1280, 720))
        ref = edits.luminance(clip, 0, shot["frames"])
        transition = pour_transition() if task == "water_pour" else None
        section = edits.check_range(world[first:first+count], ref, selection(task), transition=transition)
        result["sections"][task] = dict(clip_sha256=shot["sha256"], **section)
    if evolution is not None:
        edits.identify(evolution, EVOLUTION, 750, (1920, 1080))
        target = edits.luminance(film, sound_start, 750)
        ref = edits.luminance(evolution, 0, 750)
        result["evolution"] = dict(clip_sha256=EVOLUTION, **edits.check_range(target, ref, np.arange(750)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, required=True, help="Six trajectory or archive run directories")
    parser.add_argument("--feature", type=Path, help="Existing 1080p feature, read only")
    parser.add_argument("--film-root", type=Path, help="Published 720p W2 clips")
    parser.add_argument("--evolution", type=Path, help="Existing 25 s simulator self-evolution segment")
    parser.add_argument("--out", type=Path, required=True, help="New JSON file outside the checkout")
    args = parser.parse_args()
    if bool(args.feature) != bool(args.film_root) or (args.evolution and not args.feature):
        parser.error("Use --feature and --film-root together, optionally with --evolution")
    if args.out.resolve().is_relative_to(ROOT) or args.out.exists():
        parser.error("Choose a new output file outside the checkout")
    data = {task: timeline(task, args.results) for task in CUTS}
    report = dict(fps=30, solver_steps=0, edited_frames=sum(len(item["frames"]) for item in data.values()),
                  panel_rows=sum(item["panel_rows"] for item in data.values()), tasks=data)
    if args.feature:
        report["luminance"] = compare(args.feature, args.film_root, args.evolution)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(report["edited_frames"], "scene frames,", report["panel_rows"], "panel rows")


if __name__ == "__main__":
    main()
