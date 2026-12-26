"""Recover the shot's side diagram from fitted motion. It contains no fluid pressures."""

import json
from pathlib import Path

import numpy as np

from tasks.daily_life.paper_plane import flight, loads

HERE = Path(__file__).resolve().parent


def side(vector):
    """Rounded x-z projection with unit length, as used in the shot."""
    v = np.round(vector, 4)[:, [0, 2]]
    norm = np.linalg.norm(v, axis=1, keepdims=True)
    if not np.all(norm > 0):
        raise ValueError("Degenerate direction in the side view")
    return np.round(v / norm, 4)


def recover(records):
    root = records / "world/air"
    clip = json.loads((root / "hud12.json").read_text())
    track = json.loads((root / "timeline9.json").read_text())
    (inset,) = [c for c in clip["layer"]["cards"] if c["kind"] == "coupling10"]
    if inset["from"] != 236 or inset["to"] != 392:
        raise ValueError("Unexpected coupling inset clock")
    pos, rotation, _ = flight.keys(json.loads((HERE / "flight.json").read_text()))
    orientation = flight.display_clock(pos, rotation)[5]
    points, faces = flight.mesh()
    weights, mask, center, normal = loads.paper(points, faces)
    area = np.linalg.norm(loads.area_vectors(points[faces[mask]]).sum(axis=0))
    mg = round(float(weights.sum() * 9810), 2)
    if round(float(area), 5) != track["constants"]["air_coupled_projected_area_m2"]:
        raise ValueError("Changed coupling area")
    frames, force, n, v = loads.kinematics(
        rotation @ center + pos, rotation @ normal, weights.sum()
    )
    jump = np.sum(force * n, axis=1) * 0.001 / area
    velocity = (v * n).sum(axis=1)
    # The diagram forms the net force after quantizing the components.
    net = np.linalg.norm(np.round(force, 3) - [0.0, 0.0, mg], axis=1)
    axis = side(orientation[frames, :, 0])
    direction = side(n)
    rows = []
    for i, f in enumerate(frames):
        components = np.round(force[i], 3)
        chart = {
            "F": [round(float(components[k]), 2) for k in (0, 2)],
            "mg": mg,
            "chord": axis[i].tolist(),
            "n": direction[i].tolist(),
            "vn": round(float(velocity[i]), 4),
            "dp": round(float(jump[i]), 4),
            "ma": round(float(net[i]), 2),
        }
        if components.tolist() != track["frames"][f]["series"]["fine"]["F_air_mN"]:
            raise ValueError(f"Different force at F{f}")
        if chart != inset["frames"][f]:
            raise ValueError(f"F{f} inset differs. {chart} vs {inset['frames'][f]}")
        rows.append(
            {
                "frame": int(f),
                "force_mN": components.tolist(),
                "chord_xz": chart["chord"],
                "normal_xz": chart["n"],
                "normal_speed_m_s": chart["vn"],
                "equivalent_pressure_Pa": chart["dp"],
                "net_mN": chart["ma"],
            }
        )
    return {
        "solver_steps": 0,
        "readouts": len(rows),
        "weight_mN": mg,
        "area_m2": float(area),
        "rows": rows,
        "normal_speed_m_s": [float(velocity.min()), float(velocity.max())],
        "equivalent_pressure_Pa": [float(jump.min()), float(jump.max())],
    }, {}
