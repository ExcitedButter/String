"""Evaluate hand exchange geometry after a verified String World humanoid run."""

import argparse
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

SIDES = ("left", "right")
L_HAND, R_HAND = 1 << 5, 1 << 6
BALL_RADIUS = 0.120


def contact_groups(m, contacts, dt, threshold=0.0006):
    """Group W02 contacts across its individual links, with an impulse noise threshold."""
    groups = {}
    for tick, name, normal, gap in contacts:
        if normal <= 0.001:
            continue
        kind = m.geom_contype[m.geom(name).id]
        if kind in (L_HAND, R_HAND) and "coupler" not in name:
            group = "left" if kind == L_HAND else "right"
        elif name.startswith("rim_"):
            group = "rim"
        elif name.startswith("net_"):
            group = "net"
        elif name in ("floor", "glass"):
            group = name
        else:
            group = "body"
        history = groups.setdefault(group, [])
        if not history or (tick - history[-1]["last"]) * dt > 0.035:
            history.append(
                dict(
                    type=group,
                    first=tick,
                    last=tick,
                    impulse_Ns=0.0,
                    forces={},
                    penetration_m=0.0,
                    links=set(),
                )
            )
        g = history[-1]
        g["last"] = tick
        g["impulse_Ns"] += dt * normal
        g["forces"][tick] = g["forces"].get(tick, 0.0) + normal
        g["penetration_m"] = max(-gap, g["penetration_m"])
        g["links"].add(name)
    result = []
    for history in groups.values():
        for g in history:
            if g["impulse_Ns"] < threshold:
                continue
            g["begin_s"] = dt * g.pop("first")
            g["end_s"] = dt * (g.pop("last") + 1)
            forces = g.pop("forces")
            g["peak_N"] = max(forces.values())
            g["peak_s"] = dt * max(forces, key=forces.get)
            g["links"] = sorted(g["links"])
            result.append(g)
    return sorted(result, key=lambda g: g["begin_s"])


def direct_body_contacts(m, contacts, dt):
    """Retain even single-substep positive normal loads outside the hands."""
    parts = {}
    for tick, name, force, gap in contacts:
        if force <= 0.0 or name in ("floor", "glass") or name.startswith(("rim_", "net_")):
            continue
        if m.geom_contype[m.geom(name).id] in (L_HAND, R_HAND) and "coupler" not in name:
            continue
        item = parts.setdefault(
            name,
            dict(
                name=name,
                first_s=tick * dt,
                last_s=0.0,
                normal_Ns=0.0,
                peak_N=0.0,
                peak_s=0.0,
                max_overlap_mm=0.0,
            ),
        )
        item["last_s"] = (tick + 1) * dt
        item["normal_Ns"] += dt * force
        item["max_overlap_mm"] = max(item["max_overlap_mm"], -1000.0 * gap)
        if force > item["peak_N"]:
            item.update(peak_N=force, peak_s=tick * dt)
    return list(parts.values())


def feet_and_legs(m, q):
    data = mj.MjData(m)
    ankles = [m.body(s + "_ankle_roll_link").id for s in SIDES]
    knees = [m.body(s + "_knee_link").id for s in SIDES]
    pos = np.empty((len(q), 4, 3))
    for i, state in enumerate(q):
        data.qpos[:] = state
        mj.mj_kinematics(m, data)
        pos[i] = data.xpos[ankles + knees]
    return pos


def dribble(t, q, v, legs, events, action):
    p = q[:, -7:-4]
    hits = [e for e in events if e["impulse_Ns"] > 0.08 and e["type"] in (*SIDES, "floor")]
    impacts = sum(e["type"] == "floor" for e in hits)
    transfers = []
    for a, b, c in zip(hits, hits[1:], hits[2:]):
        if (
            a["type"] not in SIDES
            or c["type"] not in SIDES
            or c["type"] == a["type"]
            or b["type"] != "floor"
        ):
            continue
        first, last = np.searchsorted(t, [a["end_s"], c["begin_s"]])
        last = min(last, len(p) - 1)
        if first >= last:
            continue
        floor = min(int(np.searchsorted(t, b["peak_s"])), last)
        sign = 1 if a["type"] == "left" else -1
        hand_span = sign * (p[first, 1] - p[last, 1])
        # Vertical plane through the two ankle axes at every sample.
        baseline = legs[:, 0, :2] - legs[:, 1, :2]
        rel = p[:, :2] - legs[:, 1, :2]
        u = np.einsum("ti,ti->t", rel, baseline) / np.sum(baseline**2, axis=1)
        depth = (rel[:, 0] * baseline[:, 1] - rel[:, 1] * baseline[:, 0]) / np.linalg.norm(
            baseline, axis=1
        )
        i = first + np.argmin(abs(depth[first : last + 1]))
        j = first + np.argmin(abs(p[first : last + 1, 1] - q[first : last + 1, 1]))
        receiving = c["impulse_Ns"] > 0.22 and p[last, 2] > 0.40
        side_change = (
            hand_span > 0.36
            and sign * (p[first, 1] - q[first, 1]) > 0.115
            and sign * (p[last, 1] - q[last, 1]) < -0.115
        )
        if action == "between":
            path = (
                depth[first] * depth[last] < 0
                and 0.22 < u[i] < 0.78
                and abs(depth[i]) < 0.008
                and p[i, 2] + BALL_RADIUS < q[i, 2] - 0.10
                and p[i, 2] < 0.38
            )
        elif action == "crossover":
            path = depth[j] > 0.245 and p[j, 0] > np.max(legs[j, 2:4, 0]) + BALL_RADIUS
        else:
            raise ValueError(action)
        transfers.append(
            dict(
                source=a["type"],
                recipient=c["type"],
                send_s=a["end_s"],
                bounce_s=b["peak_s"],
                receive_s=c["begin_s"],
                source_m=p[first].tolist(),
                bounce_m=p[floor].tolist(),
                receive_m=p[last].tolist(),
                width_m=float(hand_span),
                midline_depth_m=float(depth[j]),
                ankle_plane_s=float(t[i]),
                ankle_plane_u=float(u[i]),
                plane_distance_m=float(depth[i]),
                plane_z_m=float(p[i, 2]),
                receiver_Ns=c["impulse_Ns"],
                valid=bool(receiving and side_change and path),
            )
        )
    valid = sum(e["valid"] for e in transfers)
    return dict(
        alternating=valid >= 5
        and all(e["valid"] for e in transfers)
        and valid <= impacts <= valid + 1
        and transfers[0]["source"] == "right"
        and all(
            a["recipient"] == b["source"] and 0.0 < b["send_s"] - a["receive_s"] < 0.145
            for a, b in zip(transfers, transfers[1:])
        ),
        both_directions={e["source"] for e in transfers if e["valid"]} == set(SIDES),
    ), dict(exchanges=valid, impacts=impacts, transfers=transfers)


def score(root):
    agent = Path(__file__).resolve().parents[3] / "String_Agent"
    sys.path.insert(0, str(agent))
    from harness.humanoid.job import verify_run

    result = verify_run(root)
    if result["task_id"] not in ("O01.crossover", "O01.between"):
        raise ValueError("Expected an O01 hand exchange")
    action = result["task_id"].split(".")[1]
    m = mj.MjModel.from_xml_path(str(root / "scene.xml"))
    if m.nu != 71 or m.nq != 85 or not np.isclose(m.geom("leather").size[0], BALL_RADIUS):
        raise ValueError("Expected the G1 dual W02 model and 240 mm ball")
    contact = json.loads((root / "contacts.json").read_text())
    dt = contact["dt_s"]
    contacts = []
    for tick, g1, g2, force, gap in contact["records"]:
        if "leather" not in (g1, g2):
            raise ValueError("Unexpected self contact")
        contacts.append((tick, g1 if g2 == "leather" else g2, force, gap))
    events = contact_groups(m, contacts, dt)
    other = direct_body_contacts(m, contacts, dt)
    with np.load(root / "trajectory.npz") as clip:
        q = clip["qpos"]
        t = clip["time_s"]
        v = clip["qvel"]
    with np.load(root / "support.npz") as substeps:
        velocity = substeps["velocity_rad_s"]
        joint = substeps["angle_rad"]
        applied = substeps["applied_Nm"]
        normal = substeps["normal_N"]
    legs = feet_and_legs(m, q)
    checks, metrics = dribble(t, q, v, legs, events, action)
    soles = legs[:, :2]
    shift = np.linalg.norm(soles[:, :, :2] - soles[:1, :, :2], axis=2).max()
    tilt = 2 * np.arcsin(np.clip(np.linalg.norm(q[:, 4:6], axis=1), 0.0, 1.0)).max()
    motion = result["motion"]["joint_excursion_rad"]
    g1 = np.r_[0:22, 43:50]
    w = max(abs(velocity[:, g1]).max(), abs(v[:, 6 + g1]).max())
    lo, hi = m.jnt_range[m.actuator_trnid[:, 0]].T
    outside = max(0.0, (joint - hi).max(), (lo - joint).max())
    force = max(
        (applied - m.actuator_forcerange[:, 1]).max(), (m.actuator_forcerange[:, 0] - applied).max()
    )
    checks.update(
        verified=result["numerically_verified"]
        and dt == 0.00025
        and result["numerics"]["steps"] == len(normal),
        whole_body=min(motion.values()) > 0.025 and min(motion[s + "_hand"] for s in SIDES) > 0.07,
        stable=tilt < 0.33 and q[:, 2].min() > 0.47 and shift < 0.05 and soles[:, :, 2].max() < 0.083,
        supported=normal.sum(axis=1).min() > 0.0,
        no_stray_hits=not other and all(e["type"] in (*SIDES, "floor") for e in events),
        g1_speed=w <= 10.001,
        joint_range=outside < 1.0e-8,
        effort=force < 1.0e-6,
    )
    return dict(
        task_id=result["task_id"],
        passed=all(checks.values()),
        checks=checks,
        **metrics,
        duration_s=t[-1],
        motion_rad=motion,
        peak_g1_rad_s=w,
        peak_pelvis_tilt_deg=np.degrees(tilt),
        peak_ankle_displacement_mm=shift * 1.0e3,
        root_height_min_m=q[:, 2].min(),
        stop_error_rad=outside,
        non_hand_robot_contacts=other,
        events=events,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    result = score(parser.parse_args().run)
    print(json.dumps(result, default=lambda x: x.item(), indent=2, allow_nan=False))
    sys.exit(0 if result["passed"] else 1)
