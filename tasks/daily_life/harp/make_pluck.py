"""Prepare a harp pluck using the note's recorded direction unless overridden."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from String_World import paths


def scene(
    note, *, start=0.1, ring=3.0, direction=None, speed=0.3, name=None, save_every=10
):
    fem = Path(paths.FEM)
    base = paths.load_json(fem / "app/config/harp_pluck_angled.json")
    layout = paths.load_json(fem / "asset/harp/harp_layout.json")
    string = {s["name"]: s for s in layout["strings"]}[note]
    dt = base["simulation"]["dt"]
    point = np.asarray(string["pluck_cm"]) / 100.0
    if direction is None:
        # B2 and D1 have a shallower angle than the other 45 notes.
        stored = paths.load_json(HERE / "configs" / f"av_pluck_{note}.json")["_pluck"]
        d = np.asarray(stored["direction"], dtype=float)
        if (
            stored["string"] != note
            or d.shape != (3,)
            or not np.isclose(np.linalg.norm(d), 1.0, rtol=1e-12)
        ):
            raise ValueError(f"Invalid archived pluck direction for {note}")
    else:
        u = np.asarray(string["dir"])
        w = np.cross([1.0, 0.0, 0.0], u)
        w /= np.linalg.norm(w)
        cx, cw, cu = map(float, direction.split(","))
        d = cx * np.array([1.0, 0.0, 0.0]) + cw * w + cu * u
        length = np.linalg.norm(d)
        if not np.isfinite(length) or length == 0:
            raise ValueError("Expected a nonzero, finite plucking direction")
        d /= length
    if (
        not np.isfinite([start, ring, speed]).all()
        or start < 0
        or ring < 0
        or speed <= 0
        or save_every < 1
    ):
        raise ValueError(
            "Use nonnegative start and ring times, positive speed and a positive save interval"
        )
    travel = 0.05 / max(d[0], 0.2)
    begin = round(start / dt)
    end = begin + round(float(travel / speed) / dt)
    frames = end + round(ring / dt)
    tag = name or f"av_pluck_{note}"
    base["simulation"].update(
        frames=frames, output_dir=f"{paths.FEM_OUTPUT}/{tag}", save_every=save_every
    )
    (pick,) = [c for c in base["colliders"] if c["name"] == "plectrum"]
    pick["translation"] = (point - 0.5 * travel * d).tolist()
    pick["motion"] = {
        "type": "translation",
        "velocity": (speed * d).tolist(),
        "start_frame": begin,
        "end_frame": end,
    }
    base["_pluck"] = {
        "string": note,
        "material": string["material"],
        "f0": string["f0"],
        "point_m": point.tolist(),
        "start_frame": begin,
        "end_frame": end,
        "t_contact_nominal_s": (begin + end) / 2 * dt,
        "plectrum_radius": 0.008,
        "direction": d.tolist(),
        "speed": speed,
    }
    return tag, base


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("note")
    parser.add_argument("--start", type=float, default=0.1)
    parser.add_argument("--ring", type=float, default=3.0)
    parser.add_argument(
        "--dir", dest="direction", help="Override the note direction, e.g. 0.8,0.6,0"
    )
    parser.add_argument("--speed", type=float, default=0.3)
    parser.add_argument("--name")
    parser.add_argument("--save-every", type=int, default=10)
    tag, config = scene(**vars(parser.parse_args()))
    out = paths.scene_config(HERE, tag, generate=True)
    with open(out, "w") as f:
        json.dump(config, f, indent=1, allow_nan=False)
    print(out)


if __name__ == "__main__":
    main()
