"""Score O01.drive from a new, verified run. No reference trajectories required."""

import argparse, json, sys
from pathlib import Path
from hashlib import sha256

import mujoco as mj
import numpy as np

from drive import CFG, home
from score_gather import classify, groups, motion, verify_run
from soft_shot import digest, impact
from drive_checks import SIDES, audit, check_free, require, shot
from harness.io import read_json

DT = 0.00025


def split(records, size):
    loads = {n: np.zeros(size) for n in ("floor", "left", "right", "net", "rim", "glass", "body", "self")}
    for k, a, b, n, _ in records:
        require(0 <= k < size and np.isfinite(n) and n > 0, "Invalid contact")
        label = classify(a, b)
        if label == "body":
            other = a if b == "leather" else b
            if other == "glass":
                label = "glass"
            elif other.startswith("net_"):
                label = "net"
            elif other.startswith("rim_"):
                label = "rim"
        loads[label][k] += n
    return loads


def contacts(f):
    events = []
    for label, v in f.items():
        for item in groups(v, DT, label):
            events.append(
                dict(
                    type=label,
                    begin_s=item["start_s"],
                    end_s=item["last_s"] + DT,
                    peak_s=item["peak_s"],
                    impulse_Ns=item["normal_Ns"],
                )
            )
    return sorted(events, key=lambda e: e["begin_s"])


def shooting_window(events, catch):
    """The first floor contact after reception ends this shot, including a missed shot.

    A free ball may return to the robot long after going through the net.
    Keep those contacts as separate data when scoring a standing extension.
    """
    first_floor = next(
        (e["begin_s"] for e in events if e["type"] == "floor" and e["begin_s"] > catch), float("inf")
    )
    shot_events = [e for e in events if catch - 0.025 <= e["begin_s"] <= first_floor]
    later = [e for e in events if e["begin_s"] > first_floor and e["type"] in SIDES]
    return shot_events, later


def reception(events):
    """Partition at the first touch of either hand in the two-handed gather."""
    left = next((e["begin_s"] for e in events if e["type"] == "left"), None)
    if left is None:
        return [], []
    right = next(
        (e["begin_s"] for e in events if e["type"] == "right" and e["begin_s"] >= left - 0.025), None
    )
    if right is None:
        return [], []
    first = min(left, right)
    dribble = [e for e in events if e["begin_s"] < first and e["type"] in ("floor", "right")]
    return [left, right], dribble


def landing_window(ground, stamps, release):
    # A release comes from the *end* of the last force sample. Addition of DT
    # can round to a different float than the support clock at the same tick.
    # Use the timestamps of precisely 2400 samples at 4 kHz.
    a = round(release / DT)
    b = a + 2400
    require(abs(release - a * DT) < 1.0e-8 and 0 <= a and b <= len(stamps), "Missing landing measurements")
    return impact(ground, stamps, a * DT, b * DT)


def setup(root, u):
    cfg = read_json(CFG)
    doc = read_json(root.parent / "generation.json")
    trial = root.parent / "setup/trial"
    result = verify_run(trial)
    require(
        result["task_id"] == "O01.drive.setup" and result["numerics"]["steps"] == 8 * cfg["setup_ticks"],
        "The initial condition requires a fresh verified setup",
    )
    with np.load(trial / "trajectory.npz", allow_pickle=False) as prep:
        require(digest(prep["targets_rad"]) == cfg["setup_controller_sha256"], "Setup commands changed")
        source = (trial / "scene.xml").read_text()
        xml = home(source, prep["qpos"][-1], prep["qvel"][-1], cfg["initial_xy_m"], u[0])
    require((root / "scene.xml").read_text() == xml, "Home position, velocity or model changed")
    require(
        len(u) in (4450, 7450)
        and digest(u)
        == doc["delivered_f64le_sha256"]
        == cfg["drive_controller_sha256" if len(u) == 4450 else "hold_controller_sha256"],
        "Unexpected targets",
    )
    require(
        np.all(u[4450:] == u[4449])
        and np.array_equal(np.fromfile(root / "targets.bin", "<f8"), u.ravel()),
        "Mismatch between planned and applied targets",
    )
    return doc


def score(root):
    return score_motion(root, "O01.drive", setup)


def score_motion(root, task_id, check_program):
    """Apply one set of physical criteria after verifying the episode and its controller contract."""
    run = verify_run(root)
    require(run.get("task_id") == task_id, "Expected " + task_id)
    info = read_json(root / "model.json")
    with np.load(root / "trajectory.npz", allow_pickle=False) as data:
        t, q, v, u = [data[k] for k in ("time_s", "qpos", "qvel", "targets_rad")]
        require(data["joints"].tolist() == info["joints"], "Mismatched control order")
    doc = check_program(root, u)
    model = mj.MjModel.from_xml_path(str(root / "scene.xml"))
    n = len(u) * 8
    log = read_json(root / "contacts.json")
    require(log["dt_s"] == model.opt.timestep == DT and run["numerics"]["steps"] == n, "Wrong clock")
    require(
        q.shape == (len(u) + 1, 157) and v.shape == (len(q), 155) and u.shape[1] == 71, "Wrong body model"
    )
    f = split(log["records"], n)
    events = contacts(f)
    meet, prior = reception(events)
    if not meet or not prior:
        seq = [e["type"] for e in events]
        rebounds = sum(seq[i : i + 3] == ["right", "floor", "right"] for i in range(len(seq)))
        why = "Missing left hand" if "left" not in seq else "Missing reception or taps"
        return dict(passed=False, reason=why, rebounds=rebounds, contact_events=events)
    after, later = shooting_window(events, min(meet))
    shots, s = shot(t, q, v, after)
    release = s["release_s"]
    end = s.get("crossing_s", t[-1])
    taps = [e["peak_s"] for e in prior if e["type"] == "right"] + [min(meet)]
    clean = np.ones(len(u), dtype=bool)
    for k, _, _, _, _ in log["records"]:
        clean[max(0, k // 8 - 2) : k // 8 + 3] = False
    air = check_free(model, q, v, clean, 8)
    with np.load(root / "support.npz", allow_pickle=False) as data:
        stamps = data["time_s"]
        require(np.array_equal(stamps, np.arange(n) * DT), "Incomplete foot log")
        steps, flights, drift = motion(data, info, DT)
        ground = data["normal_N"]
        axes = [
            info["joints"].index(name)
            for key, joints in info["groups"].items()
            if not key.endswith("_hand")
            for name in joints
        ]
        require(len(axes) == 29, "Expected 29 body axes")
        angles, velocity, force = [data[k] for k in ("angle_rad", "velocity_rad_s", "applied_Nm")]
        peak = abs(velocity[:, axes]).max()
        # Support arrays are pre-step. Avoid splicing the other backend into the final acceleration.
        ankles = [
            audit(
                side,
                angles[:, a : a + 2],
                velocity[:, a : a + 2],
                force[:-1, a : a + 2],
                u[:, a : a + 2],
                DT,
                8,
                model.dof_armature[6 + a : 8 + a],
            )
            for side, a in zip(SIDES, (4, 10))
        ]
    swings = [e for e in steps if e["land_s"] < min(meet)]
    jog = [e for e in flights if e["start_s"] < min(meet) and e["air_ms"] > 25.0]
    jump = [e for e in flights if e["start_s"] <= release < e["start_s"] + 0.001 * e["air_ms"]]
    hold = stamps >= 8.5
    walk_speed = np.diff(np.interp([0.1, 1.3], t, q[:, 0]))[0] / 1.2
    jog_speed = np.diff(np.interp([2.16, 3.50], t, q[:, 0]))[0] / 1.34
    tilt = np.rad2deg(2 * np.arcsin(np.minimum(1.0, np.linalg.norm(q[:, 4:6], axis=1))))
    grip = (stamps >= max(meet)) & (stamps < release - 0.040)
    share = np.mean((f["left"][grip] > 0.2) & (f["right"][grip] > 0.2)) if grip.any() else 0.0
    finish = np.linalg.norm(v[-1, :3])
    travel = q[-1, 0] - q[0, 0]
    checks = dict(
        walk_to_jog=0.2 < walk_speed < jog_speed - 0.12
        and len(jog) >= 5
        and sum(a["land_s"] <= 1.8 for a in swings) >= 4,
        alternating=len(swings) >= 12 and all(a["side"] != b["side"] for a, b in zip(swings, swings[1:])),
        whole_body=travel >= 2.0 and min(run["motion"]["joint_excursion_rad"].values()) > 0.06,
        paired_bounces=len(prior) >= 18
        and [e["type"] for e in prior] == ["right", "floor"] * (len(taps) - 1)
        and min(np.diff(taps), default=0.0) > 0.20
        and max(np.diff(taps), default=1.0) < 0.70,
        dribble_both_phases=sum(a < 1.8 for a in taps) >= 3 and sum(2.0 < a < 3.85 for a in taps) >= 3,
        clean_contacts=not any(np.any(f[k]) for k in ("body", "self", "rim", "glass")),
        bilateral=abs(meet[0] - meet[1]) < 0.025 and min(meet) > prior[-1]["end_s"] and share > 0.70,
        no_drop=not np.any(f["floor"][(stamps >= min(meet)) & (stamps <= end)]),
        jump_shot=len(jump) == 1 and jump[0]["air_ms"] > 100 and jump[0]["clearance_mm"] > 20.0,
        free_flight=air["free_intervals"] > 500
        and air["max_free_delta_v_error_m_s"] < 1e-7
        and air["max_free_spin_error_rad_s"] < 1e-6
        and air["max_free_position_error_m"] < 1e-7,
        ankle=all(a["pass_fitted"] and a["pass_inertia_estimate"] for a in ankles),
        rates=peak <= 10.0 and abs(np.diff(u, axis=0)).max() <= 0.020,
        stance=tilt.max() < 18 and drift < 0.010 and q[:, 2].min() > 0.50,
        recovery=finish < 0.025
        and tilt[-1] < 1.0
        and np.all(ground[hold].sum(1) > 20.0)
        and np.ptp(q[t >= 8.5, :2], axis=0).max() < 0.025,
        **shots,
    )
    landing = landing_window(ground, stamps, release) if jump else None
    return dict(
        task_id=run["task_id"],
        variant=doc["variant"],
        duration_s=t[-1],
        checks=checks,
        passed=all(checks.values()),
        command_sha256=digest(u),
        state_sha256=sha256((root / "states.bin").read_bytes()).hexdigest(),
        motion=run["motion"],
        numerics=run["numerics"],
        steps=len(swings),
        step_events=swings,
        rebounds=len(taps) - 1,
        walk_m_s=walk_speed,
        jog_m_s=jog_speed,
        flights=jog,
        travel_m=travel,
        jump=jump,
        contact_events=events,
        post_bounce_hand_contacts=later,
        meet_s=meet,
        grip_share=share,
        shot=s,
        landing=landing,
        airborne=air,
        ankles=ankles,
        peak_body_rad_s=peak,
        peak_slew_rad_s=abs(np.diff(u, axis=0)).max() * 500,
        max_stance_drift_mm=drift * 1e3,
        peak_tilt_deg=tilt.max(),
        final_tilt_deg=tilt[-1],
        final_speed_m_s=finish,
        extension_s=doc["fixed_extension_s"],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    result = score(parser.parse_args().trial.resolve(strict=True))
    print(json.dumps(result, allow_nan=False, indent=2, default=lambda x: x.item()))
    sys.exit(0 if result["passed"] else 1)
