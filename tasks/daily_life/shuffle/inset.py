"""Check the W2 side view of the deck separately from sheet intersection tests."""

import hashlib
import json
from pathlib import Path

import numpy as np

from tasks.fem_shots import DECK, reference
from tasks.daily_life.shuffle import motion

HERE = Path(__file__).resolve().parent


def measure(records):
    cfg = json.loads((HERE / "observations.json").read_text())
    raw = records / "仿真记录/G2/delivered_20261128"
    topology = np.load(raw / "surface_faces.npy", allow_pickle=False)
    faces = topology[(topology < DECK).all(axis=1)]
    points, forces = motion.records(records, reference("shuffle"), faces)
    for name, values in (("position", points), ("force", forces)):
        if hashlib.sha256(values.tobytes()).hexdigest() != cfg[name + "_sha256"]:
            raise ValueError(f"Original deck {name} changed")
    sections = []
    states = motion.field(points, forces, faces, section=sections)
    if not np.allclose(states, cfg["field"], rtol=0, atol=1e-9):
        raise ValueError("Inconsistent card samples")
    arrays = {k: np.stack([r[k] for r in sections]) for k in sections[0]}
    arrays["state"] = states[:, 0].astype(int)
    # A missing nearby foreign face is represented by +inf, not a large measured gap.
    arrays["has_gap"] = np.isfinite(arrays["gap_mm"])
    arrays["gap_mm"][~arrays["has_gap"]] = np.nan
    return arrays, states


def check(records, states):
    clip = json.loads((records / "world/cards/hud12.json").read_text())
    (deck,) = [c for c in clip["cards"] if c["kind"] == "deck"]
    (chart,) = [c for c in clip["cards"] if c["kind"] == "gapchart"]
    if (deck["from"], deck["to"], deck["contact_N"], chart["xi"]) != (
        192,
        359,
        0.02,
        0.1,
    ):
        raise ValueError("Unexpected deck clock or thresholds")
    rows = []
    for f, tick in enumerate(motion.clock()[2][192:], 192):
        k = int(tick) - motion.FIELD.start
        w = round(float(tick) % 1.0, 4)
        if deck["pick"][f] != [k, w]:
            raise ValueError(f"F{f} deck clock changed")
        gap = float((1 - w) * states[k, 1] + w * states[k + 1, 1])
        pairs, contacts = map(int, states[k + int(w >= 0.5), 7:9])
        readout = [f"{gap - 0.1:.4f} mm", f"{pairs} pairs", f"{contacts} of 54"]
        if (
            readout != [t[2][f] for t in deck["texts"]]
            or abs(gap - chart["y"][f]) > 1e-9
        ):
            raise ValueError(f"F{f} side view mismatch {readout}")
        rows.append(
            {
                "frame": f,
                "gap_mm": gap,
                "pairs_in_zone": pairs,
                "loaded_cards": contacts,
            }
        )
    return {
        "solver_steps": 0,
        "readouts": len(rows),
        "states": len(states),
        "min_interpolated_gap_mm": min(r["gap_mm"] for r in rows),
        "min_sampled_gap_mm": float(states[:, 1].min()),
        "rows": rows,
    }


def recover(records):
    arrays, states = measure(records)
    result = check(records, states)
    result["finite_gaps"] = int(arrays["has_gap"].sum())
    result["middle_nodes"] = arrays["gap_mm"].size
    return result, arrays
