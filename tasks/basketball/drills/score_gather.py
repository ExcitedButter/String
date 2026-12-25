"""Score a continuous moving dribble followed by a two-hand gather.

Use the independent 4 kHz contact log to separate taps from the final grip.
All displacement, support and speed checks use simulated states.
"""

import sys
import json
import argparse
from pathlib import Path
import numpy as np
from score import intervals

AGENT = Path(__file__).resolve().parents[3] / "String_Agent"
sys.path.insert(0, str(AGENT))
from harness.humanoid.job import verify_run


def classify(a, b):
    if "leather" not in (a, b):
        return "self"
    other = a if b == "leather" else b
    if other == "floor":
        return "floor"
    for side in ("left", "right"):
        if other.startswith(
            tuple(
                side + "_" + segment + "_"
                for segment in ["thumb", "index", "middle", "ring", "pinky", "hand"]
            )
        ):
            return side
    return "body"


def loads(rows, steps):
    result = {k: np.zeros(steps) for k in ("floor", "left", "right", "self", "body")}
    for k, a, b, force, _ in rows:
        if not 0 <= k < steps or force < 0 or not np.isfinite(force):
            raise ValueError("Invalid contact record")
        result[classify(a, b)][k] += force
    return result


def groups(series, dt, name):
    ticks = np.flatnonzero(series > 0.001)
    rows = []
    for t in np.split(ticks, np.flatnonzero(np.diff(ticks) * dt > 0.035) + 1):
        if not len(t):
            continue
        impulse = float(series[t].sum() * dt)
        if impulse > 0.08:
            rows.append(
                dict(
                    side=name,
                    start_s=float(t[0] * dt),
                    last_s=float(t[-1] * dt),
                    peak_s=float(t[np.argmax(series[t])] * dt),
                    normal_Ns=impulse,
                )
            )
    return rows


def motion(sense, info, dt):
    normal = sense["normal_N"]
    low = np.zeros_like(normal)
    sites = sense["foot_geom_m"]
    forces = sense["normal_per_site_N"]
    names = sense["foot_geom"].tolist()
    swings = []
    shift = 0.0
    for i, side in enumerate(("left", "right")):
        idx = [names.index(x) for x in info["feet"][side]]
        low[:, i] = sites[:, idx, 2].min(1) - 0.008
        x = sites[:, idx, 0].mean(1)
        for a, b in intervals(normal[:, i] < 0.1):
            if (b - a) * dt >= 0.040 and low[a:b, i].max() > 0.008 and x[b - 1] - x[a] > 0.045:
                swings.append(dict(side=side, start_s=a * dt, land_s=b * dt, dx_m=x[b - 1] - x[a]))
        for k in idx:
            for a, b in intervals(forces[:, k] > 5.0):
                delta = sites[a:b, k, :2] - sites[a, k, :2]
                shift = max(shift, np.linalg.norm(delta, axis=1).max())
    swings.sort(key=lambda z: z["start_s"])
    flights = [
        dict(start_s=a * dt, air_ms=(b - a) * dt * 1000, clearance_mm=low[a:b].min(1).max() * 1000)
        for a, b in intervals(normal.sum(1) < 0.01)
        if (b - a) * dt >= 0.01 and low[a:b].min(1).max() > 0.001
    ]
    return swings, flights, shift


def score(root):
    run = verify_run(root)
    if run.get("task_id") != "O01.gather" or not run.get("numerically_verified"):
        raise ValueError("Expected a numerically verified O01.gather")
    info = json.loads((root / "model.json").read_text())
    contact = json.loads((root / "contacts.json").read_text())
    dt = contact["dt_s"]
    with np.load(root / "trajectory.npz", allow_pickle=False) as t:
        time = t["time_s"]
        q = t["qpos"]
        v = t["qvel"]
    with np.load(root / "support.npz", allow_pickle=False) as data:
        stamps = data["time_s"]
        steps, flights, drift = motion(data, info, dt)
        body_axes = [
            info["joints"].index(name)
            for group, a in info["groups"].items()
            if not group.endswith("_hand")
            for name in a
        ]
        peak = abs(data["velocity_rad_s"][:, body_axes]).max()
        ground = data["normal_N"]
    if dt != 0.00025 or len(stamps) != 8 * (len(time) - 1) or len(body_axes) != 29 or q.shape[1] != 157:
        raise ValueError("Mismatched timing or rig")
    f = loads(contact["records"], len(stamps))
    left, right, ground_ball = [groups(f[k], dt, k) for k in ["left", "right", "floor"]]
    if not left or not right or not ground_ball:
        return dict(passed=False, reason="Missing hand or floor contact", task_id=run["task_id"])
    # A completed final rebound is the floor-to-hand return after the last
    # downward tap. Multiple pads holding the ball form a single reception.
    last = ground_ball[-1]
    pre = [r for r in right if r["last_s"] < last["start_s"]]
    post = [r for r in right if r["start_s"] > last["last_s"]]
    if not pre or not post:
        return dict(passed=False, reason="Lost ball before reception", task_id=run["task_id"])
    events = sorted(ground_ball + pre, key=lambda a: a["peak_s"])
    meet = [left[0]["start_s"], post[0]["start_s"]]
    taps = [e["peak_s"] for e in pre] + [min(meet)]
    pairs = sum(e["side"] == "right" and g["side"] == "floor" for e, g in zip(events, events[1:]))
    dribbling = sum(x["land_s"] > taps[0] and x["start_s"] < taps[-1] for x in steps)
    walk = np.diff(np.interp([0.60, 2.20], time, q[:, 0]))[0] / 1.60
    jog = np.diff(np.interp([3.50, 4.90], time, q[:, 0]))[0] / 1.40
    moving = run["motion"]
    travel = moving["root_displacement_m"][0]
    tilt = np.rad2deg(2 * np.arcsin(np.minimum(1.0, np.linalg.norm(q[:, 4:6], axis=1)))).max()
    hold = stamps >= time[-1] - 0.8
    ball = q[time >= time[-1] - 0.8, -7:-4]
    z = q[time >= max(meet), -5]
    if not len(z):
        raise ValueError("Invalid contact timing")
    velocity = np.linalg.norm(v[time >= time[-1] - 0.1, -6:-3], axis=1).max()
    share = np.mean((f["left"][hold] > 0.20) & (f["right"][hold] > 0.20))
    impulse = {side: float(f[side][hold].sum() * dt) for side in ("left", "right")}
    spread = np.linalg.norm(ball - ball.mean(0), axis=1).max()
    checks = dict(
        walk_to_jog=sum(s["land_s"] <= 2.30 for s in steps) >= 4
        and 0.2 < walk < jog - 0.12
        and sum(3.0 <= r["start_s"] <= 5.40 for r in flights) >= 3
        and all(r["start_s"] > 2.30 for r in flights),
        alternating=dribbling >= 12 and all(x["side"] != y["side"] for x, y in zip(steps, steps[1:])),
        progression=travel >= 2.0 and min(moving["joint_excursion_rad"].values()) > 0.06,
        continuous=pairs >= 10
        and len(events) == pairs * 2
        and events[0]["side"] == "right"
        and events[-1]["side"] == "floor"
        and min(np.diff(taps)) > 0.20
        and max(np.diff(taps)) < 0.70,
        dribble_both_phases=sum(t <= 2.3 for t in taps) >= 4 and sum(3.0 <= t <= 5.4 for t in taps) >= 4,
        clean_contacts=not np.any(f["self"]) and not np.any(f["body"]),
        bilateral_reception=min(meet) > last["last_s"]
        and abs(meet[1] - meet[0]) < 0.060
        and time[-1] - max(meet) > 1.0,
        held_high=z.min() > 0.92 and spread < 0.06 and velocity < 0.10,
        sustained_grip=share > 0.70 and min(impulse.values()) > 1.5,
        stable=tilt < 16.0
        and drift < 0.010
        and moving["root_min_z_m"] > 0.50
        and np.ptp(q[time >= time[-1] - 0.15, :2], axis=0).max() < 0.027
        and np.all(ground[hold].sum(1) > 20.0),
        g1_speed=peak <= 10.0,
    )
    return dict(
        task_id=run["task_id"],
        passed=all(checks.values()),
        checks=checks,
        walk_m_s=walk,
        jog_m_s=jog,
        steps=len(steps),
        moving_steps=dribbling,
        flights=flights,
        displacement_m=travel,
        rebounds=pairs,
        dribble=events,
        last_floor_s=last["peak_s"],
        hand_times_s=dict(zip(("left", "right"), meet)),
        duration_s=time[-1],
        time_from_both_s=time[-1] - max(meet),
        minimum_ball_height_m=z.min(),
        ball_final_xyz_m=ball[-1].tolist(),
        final_100ms_speed_m_s=velocity,
        grip_window_s=0.80,
        both_load_fraction=share,
        hand_impulse_Ns=impulse,
        sway_radius_m=spread,
        peak_g1_rad_s=peak,
        stance_drift_mm=1000.0 * drift,
        peak_pelvis_tilt_deg=tilt,
    )


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("trial", type=Path)
    result = score(arg.parse_args().trial)
    print(json.dumps(result, indent=2, allow_nan=False, default=lambda a: a.item()))
    sys.exit(0 if result["passed"] else 1)
