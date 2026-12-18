"""Check a 12-second unchanged-target continuation after O01.gather."""

from pathlib import Path
import json
import sys
import argparse
import numpy as np
from score_gather import score, loads

BASE_TICKS = 4105
EXTRA_TICKS = 6000


def extension(trial):
    result = score(trial)
    with np.load(trial / "trajectory.npz") as t:
        u = t["targets_rad"]
        q = t["qpos"][BASE_TICKS:]
        v = t["qvel"][BASE_TICKS:]
    c = json.loads((trial / "contacts.json").read_text())
    if len(u) != BASE_TICKS + EXTRA_TICKS or len(q) != EXTRA_TICKS + 1 or c["dt_s"] != 0.00025:
        raise ValueError("Expected 8.21 seconds and a 12 second extension")
    per = loads(c["records"], len(u) * 8)
    tail = np.s_[BASE_TICKS * 8 :]
    both = np.minimum(per["left"][tail], per["right"][tail])
    other = np.maximum.reduce([per[k][tail] for k in ["floor", "self", "body"]])
    with np.load(trial / "support.npz") as t:
        xy = t["foot_geom_m"][tail, :, :2]
        f = t["normal_N"][tail]
    ball = q[:, -7:-4]
    slip = np.linalg.norm(ball - ball[0], axis=1)
    speed = np.linalg.norm(v[:, -6:-3], axis=1)
    sole = np.linalg.norm(xy - xy[0], axis=2)
    report = dict(
        command_start_s=BASE_TICKS * 0.002,
        seconds=len(both) * c["dt_s"],
        substeps=len(both),
        simultaneous_fraction=(both > 0.20).mean(),
        minimum_left_N=per["left"][tail].min(),
        minimum_right_N=per["right"][tail].min(),
        max_other_N=other.max(),
        min_ball_height_m=ball[:, 2].min(),
        max_ball_shift_mm=slip.max() * 1000,
        peak_speed_m_s=speed.max(),
        end_speed_m_s=speed[-50:].max(),
        max_sole_shift_mm=sole.max() * 1000,
        min_support_N=f.min(0).tolist(),
    )
    checks = dict(
        original_score=bool(result["passed"]),
        constant_targets=bool(np.all(u[BASE_TICKS:] == u[BASE_TICKS - 1])),
        sustained_contact=(both > 0.20).mean() > 0.98 and not np.any(other),
        kept_position=slip.max() < 0.030 and speed.max() < 0.1 and ball[:, 2].min() > 0.95,
        planted=sole.max() < 0.004 and f.min() > 5.0,
    )
    result["extension"] = report
    result["extension_checks"] = {k: bool(v) for k, v in checks.items()}
    result["passed"] = all(checks.values())
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trial", type=Path)
    result = extension(p.parse_args().trial)
    print(json.dumps(result, indent=2, allow_nan=False, default=lambda x: x.item()))
    sys.exit(0 if result["passed"] else 1)
