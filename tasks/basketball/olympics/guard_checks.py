"""Reject an edited or stationary opponent, pass-through bodies, or a disconnected finish."""

import numpy as np
import mujoco as mj

from play import atomic_json, IDEA, digest, read_json, require, verify_run
from guard_stance import Q0, TARGETS, ID
from match_court import block, play_court
from olympic_checks import evaluate, motion, mechanics, plain, DT, STRIDE, G1
from score import intervals


def backpedal(sense, info):
    """Count both retreating and lateral steps. Preserve the planted sole drift definition."""
    _, flights, slip = motion(sense, info, DT)
    names = sense["foot_geom"].tolist()
    data = sense["foot_geom_m"]
    events = []
    for i, side in enumerate(("left", "right")):
        foot = data[:, [names.index(g) for g in info["feet"][side]]]
        z = foot[:, :, 2].min(1) - 0.008
        xy = foot[:, :, :2].mean(1)
        for a, b in intervals(sense["normal_N"][:, i] < 0.1):
            if (b - a) * DT < 0.08 or z[a:b].max() < 0.01:
                continue
            delta = xy[b - 1] - xy[a]
            if np.linalg.norm(delta) > 0.045:
                events.append(
                    dict(side=side, start_s=a * DT, land_s=b * DT, clearance_m=z[a:b].max(), shift_m=delta)
                )
    return sorted(events, key=lambda e: e["start_s"]), flights, slip


def defend_report(trial):
    run = verify_run(trial)
    m = mj.MjModel.from_xml_path(str(trial / "scene.xml"))
    info = read_json(trial / "model.json")
    q, v, u, t = block(trial)
    require(
        run["task_id"] == ID
        and run["numerically_verified"]
        and run["numerics"]["steps"] == STRIDE * len(u),
        "Unverified opponent",
    )
    require(
        digest(u) == TARGETS
        and digest(q[0]) == Q0
        and not v[0].any()
        and np.array_equal(u.ravel(), np.fromfile(trial / "targets.bin", "<f8")),
        "Expected scheduled opponent",
    )
    require(
        (m.nq, m.nv, m.nu, m.ntendon) == (78, 77, 71, 14) and m.opt.timestep == DT,
        "Defender physics changed",
    )
    with np.load(trial / "support.npz", allow_pickle=False) as f:
        sense = dict(f)
    require(np.array_equal(sense["time_s"], np.arange(len(u) * STRIDE) * DT), "Defender support clock")
    ankles = mechanics(m, u, sense)
    steps, air, drift = backpedal(sense, info)
    speed = abs(sense["velocity_rad_s"][:, G1]).max()
    rate = abs(np.diff(u, axis=0)).max() / (STRIDE * DT)
    tilt = 2 * np.arcsin(np.minimum(1.0, np.linalg.norm(q[:, 4:6], axis=1)))
    checks = dict(
        stance=drift < 0.01 and tilt.max() < 0.25 and q[:, 2].min() > 0.56,
        footwork=len(steps) >= 14 and all(a["side"] != b["side"] for a, b in zip(steps, steps[1:])),
        stable=np.linalg.norm(v[-1, :3]) < 0.12 and np.all(sense["normal_N"][-1] > 35),
        active_limits=speed <= 10 and rate <= 10,
        linkages=all(a["pass_fitted"] and a["pass_inertia_estimate"] for a in ankles),
        no_self_contact=not read_json(trial / "contacts.json")["records"],
    )
    return plain(
        dict(
            task_id=ID,
            checks=checks,
            passed=all(checks.values()),
            step_events=steps,
            steps=len(steps),
            flights=air,
            ankles=ankles,
            duration_s=t[-1],
            slip_mm=drift * 1000.0,
            tilt_deg=np.rad2deg(tilt.max()),
            max_g1_rad_s=speed,
            max_target_rad_s=rate,
            commands_sha256=digest(u),
            numerics=run["numerics"],
        )
    )


def crosscheck(offense, opponent, score, guard, court, folder):
    a, _, _, t = block(offense)
    b, _, _, s = block(opponent)
    require(np.array_equal(t, s) and t[-1] > 9.5, "Different game clocks")
    # Measure the feint in the plane of play. World +X is downcourt. +Y is the
    # dribbler's left. Compare the hand change with the defender's committed step.
    turn = score["exchange"]["between"]["send_s"]
    release = score["shot"]["release_s"]
    i, j = np.searchsorted(t, [turn, 5.42])
    k = np.searchsorted(t, release)
    dx = b[:, 0] - a[:, 0]
    separation = np.linalg.norm(b[:, :2] - a[:, :2], axis=1)
    overtake = np.flatnonzero((dx[1:] <= 0) & (dx[:-1] > 0)) + 1
    fake = dict(
        start_s=t[i],
        end_s=t[j],
        attacker_y_m=a[j, 1] - a[i, 1],
        defender_y_m=b[j, 1] - b[i, 1],
        lead_before_m=dx[i],
        lead_at_release_m=-dx[k],
        step_past_s=t[overtake[0]] if len(overtake) else None,
        nearest_pelvis_m=separation.min(),
        nearest_s=t[np.argmin(separation)],
        opening_m=separation[k],
        turn_rad=2 * np.arccos(min(1.0, abs(b[i, 3:7] @ b[k, 3:7]))),
    )
    # A single native simulation with both robots is compared with both runner traces.
    with np.load(folder / "trajectory.npz", allow_pickle=False) as live:
        q = live["qpos"]
        require(np.array_equal(live["time_s"], t) and q.shape == (len(t), 235), "Missing paired state")
        below = np.flatnonzero((q[:-1, 152] > 3.041) & (q[1:, 152] <= 3.041))
        require(len(below) == 1, "Expected a single downward crossing")
        l = int(below[0])
        w = (q[l, 152] - 3.041) / (q[l, 152] - q[l + 1, 152])
        rim = (1 - w) * q[l, 150:153] + w * q[l + 1, 150:153]
        miss = np.linalg.norm(rim[:2] - [2.4, 0])
        crossing = t[l] + w * (t[l + 1] - t[l])
        reach = live["left_hand_m"]
        gain = reach[k, 2] - reach[j, 2]
    checks = dict(
        attack=score["passed"] and score["task_id"] == "O01.olympics.duel",
        defense=guard["passed"],
        backpedal=b[i, 0] - b[0, 0] > 0.85,
        opposite_sides=fake["attacker_y_m"] < -0.12 and fake["defender_y_m"] > 0.31,
        past=dx[i] > 0.80 and len(overtake) > 0 and t[j] < t[overtake[0]] < release and dx[k] < -0.20,
        pressure=0.48 < separation.min() < 0.82 and 0.48 < separation[k] < 1.02,
        recovery=fake["turn_rad"] > 1.0
        and gain > 0.40
        and court["hand_max_m"] > 1.30
        and abs(court["hand_max_s"] - release) < 0.30,
        joint_play=court["steps"] == 38080
        and court["columns"] == 142
        and court["max_actuator_fraction"] <= 1.000001,
        clean=court["opposing_contacts"] == 0 and all(item["gap_m"] > 0.035 for item in court["closest"]),
        paired_states=max(court["shooter_max_qpos_delta"], court["guard_max_qpos_delta"]) < 0.0002
        and max(court["shooter_max_qvel_delta"], court["guard_max_qvel_delta"]) < 0.005,
        paired_basket=court["ball_centre_max_delta_m"] < 0.0001
        and miss < 0.05
        and abs(crossing - score["shot"]["crossing_s"]) < 0.001,
    )
    return plain(
        dict(
            passed=all(checks.values()),
            checks=checks,
            play=fake,
            contest_lift_m=gain,
            crossing_s=crossing,
            centre_error_m=miss,
            guard=guard,
            court=court,
        )
    )


def evaluate_duel(offense, opponent, folder):
    score = evaluate(offense, "duel", read_json(IDEA))
    guard = defend_report(opponent)
    atomic_json(opponent.parent / "score.json", guard)
    court = plain(play_court(offense, opponent, folder))
    atomic_json(folder / "report.json", court)
    return crosscheck(offense, opponent, score, guard, court, folder)
