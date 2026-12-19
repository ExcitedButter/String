"""Task-specific grading of a numerically verified String World humanoid episode."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def intervals(mask):
    return np.flatnonzero(np.diff(np.r_[0, mask, 0])).reshape(-1, 2)


def contacts(rows, dt):
    # Group multiple finger pads in a single impact on the same hand.
    kinds = {}
    for i, a, b, force, _ in rows:
        if "leather" not in (a, b):
            raise ValueError("Unexpected body collision")
        other = a if b == "leather" else b
        kind = (
            "floor"
            if other == "floor"
            else "right"
            if other.startswith(
                (
                    "right_hand_",
                    "right_thumb_",
                    "right_index_",
                    "right_middle_",
                    "right_ring_",
                    "right_pinky_",
                )
            )
            else "other"
        )
        group = kinds.setdefault(kind, [])
        if not group or (i - group[-1]["end"]) * dt > 0.035:
            group.append(dict(start=i, loads={}))
        part = group[-1]
        part["end"] = i
        part["loads"][i] = part["loads"].get(i, 0.0) + force
    sequence = []
    for label, history in kinds.items():
        for event in history:
            impulse = sum(event["loads"].values()) * dt
            if impulse > 0.08 or label == "other":
                peak = max(event["loads"], key=event["loads"].get)
                sequence.append(dict(contact=label, peak_s=peak * dt, normal_Ns=impulse))
    return sorted(sequence, key=lambda contact: contact["peak_s"])


def score(root):
    agent = Path(__file__).resolve().parents[3] / "String_Agent"
    sys.path.insert(0, str(agent))
    from h4d.humanoid.job import verify_run

    result = verify_run(root)
    if result["task_id"] not in ("O01.run", "O01.walk", "O01.advance"):
        raise ValueError("Expected an O01 dribbling task")
    transition = result["task_id"] == "O01.advance"
    running = transition or result["task_id"] == "O01.run"
    info = json.loads((root / "model.json").read_text())
    rows = json.loads((root / "contacts.json").read_text())
    dt = rows["dt_s"]
    sequence = contacts(rows["records"], dt)
    with np.load(root / "support.npz") as sample:
        force = sample["normal_N"]
        point_load = sample["normal_per_site_N"]
        points = sample["foot_geom_m"]
        names = sample["foot_geom"].tolist()
        velocity = sample["velocity_rad_s"]
    with np.load(root / "trajectory.npz") as clip:
        q = clip["qpos"]
        stamp = clip["time_s"]
    # The pinned model has four 8 mm radius sole samples per foot.
    low = np.zeros_like(force)
    swings = []
    drift = 0.0
    for j, side in enumerate(("left", "right")):
        idx = [names.index(s) for s in info["feet"][side]]
        low[:, j] = points[:, idx, 2].min(1) - 0.008
        x = points[:, idx, 0].mean(1)
        for a, b in intervals(force[:, j] < 0.1):
            forward = x[b - 1] - x[a]
            if (b - a) * dt >= 0.04 and low[a:b, j].max() > 0.008 and forward > 0.045:
                swings.append(dict(side=side, start_s=a * dt, land_s=b * dt, dx_m=forward))
        for i in idx:
            for a, b in intervals(point_load[:, i] > 5.0):
                dx = points[a:b, i, :2] - points[a, i, :2]
                drift = max(drift, np.linalg.norm(dx, axis=1).max())
    swings.sort(key=lambda s: s["start_s"])
    flight = [
        dict(begin_s=a * dt, duration_ms=(b - a) * dt * 1000, clearance_mm=low[a:b].min(1).max() * 1000)
        for a, b in intervals(force.sum(1) < 0.01)
        if (b - a) * dt >= 0.010 and low[a:b].min(1).max() > 0.001
    ]
    taps = [e["peak_s"] for e in sequence if e["contact"] == "right"]
    rebounds = sum(
        [e["contact"] for e in sequence[i : i + 3]] == ["right", "floor", "right"]
        for i in range(len(sequence) - 2)
    )
    during = sum(s["land_s"] > taps[0] and s["start_s"] < taps[-1] for s in swings) if taps else 0
    motion = result["motion"]
    travel = motion["root_displacement_m"][0]
    tilt = np.rad2deg(2 * np.arcsin(np.minimum(1.0, np.linalg.norm(q[:, 4:6], axis=1)))).max()
    g1 = [
        info["joints"].index(name)
        for group, items in info["groups"].items()
        if not group.endswith("_hand")
        for name in items
    ]
    peak = abs(velocity[:, g1]).max()
    checks = dict(
        alternating_steps=len(swings) >= 5
        and all(s["side"] != w["side"] for s, w in zip(swings, swings[1:])),
        support_type=len(flight) >= 3 if running else not flight,
        uninterrupted=rebounds >= 5
        and all(e["contact"] == ("floor" if i % 2 else "right") for i, e in enumerate(sequence))
        and stamp[-1] - taps[-1] < 0.66
        and min(np.diff(taps)) > 0.2
        and max(np.diff(taps)) < 0.70,
        dribble_while_moving=during >= 5 and travel > 0.90,
        coordinated=min(motion["joint_excursion_rad"].values()) > 0.06,
        stable=drift < 0.010
        and tilt < 16
        and motion["root_min_z_m"] > 0.50
        and np.ptp(q[stamp >= stamp[-1] - 0.15, :2], axis=0).max() < 0.027,
        g1_speed_check=peak <= 10.0,
    )
    segments = {}
    if transition:
        # Use fixed windows, chosen from the specified task schedule before scoring.
        # Acceleration and a change in support type must accompany continued dribbling.
        def speed(a, b):
            return float(np.diff(np.interp([a, b], stamp, q[:, 0]))[0] / (b - a))

        walk_speed = speed(0.60, 2.20)
        run_speed = speed(3.50, 4.90)
        walk_steps = sum(sw["land_s"] <= 2.30 for sw in swings)
        run_flights = sum(3.00 <= f["begin_s"] <= 5.40 for f in flight)
        checks.update(
            walking_start=walk_steps >= 4 and all(f["begin_s"] > 2.30 for f in flight),
            running_finish=run_flights >= 3,
            speed_change=stamp[-1] >= 5.40 and 0.2 < walk_speed < run_speed - 0.12,
            long_dribble=during >= 12 and rebounds >= 10 and travel >= 2.0,
            taps_in_both_phases=sum(t <= 2.30 for t in taps) >= 4
            and sum(3.0 <= t <= 5.40 for t in taps) >= 4,
        )
        segments = dict(
            walk_speed_m_s=walk_speed,
            run_speed_m_s=run_speed,
            walk_steps=walk_steps,
            running_flights=run_flights,
        )
    return dict(
        **segments,
        task_id=result["task_id"],
        passed=all(checks.values()),
        checks=checks,
        steps=len(swings),
        forward_m=travel,
        rebounds=rebounds,
        steps_during_dribble=during,
        flight=flight,
        peak_g1_rad_s=peak,
        stance_drift_mm=drift * 1000,
        peak_pelvis_tilt_deg=tilt,
        events=sequence,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    result = score(parser.parse_args().run)
    print(json.dumps(result, default=lambda x: x.item(), indent=2, allow_nan=False))
    sys.exit(0 if result["passed"] else 1)
