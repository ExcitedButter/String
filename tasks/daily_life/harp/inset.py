"""Check the two fixed ends and the eight modes in the harp inset."""

import hashlib
import json
from pathlib import Path

import numpy as np

from tasks.daily_life.harp.motion import clock, layout, selected_strings, transverse_samples

HERE = Path(__file__).resolve().parent


def profile(distance_m, deflection_mm, tension):
    """Forces on the supports use the one-sided slopes at either end."""
    s, y = np.asarray(distance_m, float), np.asarray(deflection_mm, float)
    if (
        s.shape != y.shape
        or s.ndim != 1
        or len(s) < 9
        or s[0] != 0
        or (np.diff(s) <= 0).any()
        or not np.isfinite([s, y]).all()
        or not np.isfinite(tension)
        or tension <= 0
    ):
        raise ValueError("Invalid string geometry or tension")
    length = float(s[-1])
    modes = np.arange(1, 9)[:, None] * np.pi / length
    integrands = np.sin(modes * s) * y
    amplitudes = ((integrands[:, :-1] + integrands[:, 1:]) @ np.diff(s)) / length
    left = float(tension * 0.001 * (y[1] - y[0]) / (s[1] - s[0]))
    right = float(tension * 0.001 * (y[-2] - y[-1]) / (s[-1] - s[-2]))
    shape = np.interp(np.linspace(0.0, length, 41), s, y)
    return {
        "shape": np.round(shape, 4).tolist(),
        "b": np.round(amplitudes, 4).tolist(),
        "Fb": round(left, 5),
        "Fp": round(right, 5),
        "ymax": round(float(np.abs(y).max()), 4),
        "T": float(tension),
        "L": round(length, 4),
    }


def recover(records):
    clip = json.loads((records / "world/harp/hud12.json").read_text())
    (card,) = [c for c in clip["cards"] if c["kind"] == "ends"]
    cfg = json.loads((HERE / "observations.json").read_text())
    strings, start, counts = layout()
    selected = selected_strings(strings, cfg["active"])
    raw = records / "仿真记录/fields/harp/strings/positions.npy"
    points = np.load(raw, allow_pickle=False, mmap_mode="r") * 0.01
    if (
        points.shape != (1128, 7401, 3)
        or hashlib.sha256(points.tobytes()).hexdigest() != cfg["position_m_sha256"]
        or (card["from"], card["to"]) != (344, 551)
    ):
        raise ValueError("Harp clock, positions or units changed")
    ends = np.r_[start, start + counts - 1]
    if not np.array_equal(
        points[:, ends], np.broadcast_to(points[0, ends], (len(points), len(ends), 3))
    ):
        raise ValueError("The fixed ends moved")
    keys = clock()["sound_state"][14:]
    rows = [None] * len(keys)
    for j, use, s, y in transverse_samples(points, start, counts, selected, keys):
        string = strings[j]
        # The principal axis of a vibration is unsigned. Select its sign
        # once per string using the archived orientation of the drawn curve.
        guide = np.asarray(cfg["profiles_100nm"])[use]
        curves = np.array([np.interp(np.linspace(0.0, s[-1], 41), s, row) for row in y])
        if np.sum(curves * guide) < 0:
            y = -y
        for i, displacement in zip(use, y):
            f = int(i) + 344
            actual = dict(
                string=string["name"], **profile(s, displacement, string["tension"])
            )
            expected = card["frames"][f]
            for key, value in actual.items():
                if value != expected[key]:
                    raise ValueError(f"F{f} {key} differs. {value} vs {expected[key]}")
            rows[i] = {
                "frame": f,
                "string": actual["string"],
                "board_N": actual["Fb"],
                "pin_N": actual["Fp"],
                "modes_mm": actual["b"],
                "curve_mm": actual["shape"],
                "maximum_mm": actual["ymax"],
            }
    return {
        "solver_steps": 0,
        "readouts": len(rows),
        "modes_per_frame": 8,
        "fixed_end_samples": len(points) * len(ends),
        "active_strings": len(np.unique(selected)),
        "max_abs_board_N": max(abs(r["board_N"]) for r in rows),
        "max_abs_pin_N": max(abs(r["pin_N"]) for r in rows),
        "rows": rows,
    }, {}
