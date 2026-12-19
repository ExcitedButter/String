"""Evidence for O01 Olympics, from verified commands, support, contacts and world state."""

from pathlib import Path
from hashlib import sha256
from xml.etree import ElementTree as ET
import numpy as np
import mujoco as mj

from score_drive import (
    SIDES,
    audit,
    check_free,
    split,
    contacts,
    shot,
    motion,
    shooting_window,
    landing_window,
    verify_run,
    digest,
    read_json,
    require,
)
from score_exchange import feet_and_legs, dribble, direct_body_contacts

DT = 0.00025
STRIDE = 8
G1 = np.r_[0:22, 43:50]
SHOOTING = {"chain", "pullup", "duel"}
CHANGING = {"chain", "change", "duel"}
MODEL = "d561bd7c976e8b771393b8bee027fea8c318a4d4dc77234200a36e3abaa93fe4"
RESET = "607398344ca3193adda3ab85e911805d7df82b409701186a4ec9dd078a62eb2e"


def plain(x):
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, np.generic):
        return x.item()
    if isinstance(x, dict):
        return {k: plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    return x


def scene_digest(xml):
    """Hash the complete model, separately from the single initial state."""
    root = ET.fromstring(xml)
    keys = root.findall("keyframe/key")
    require(len(keys) == 1 and keys[0].get("name") == "home", "Expected a single home key")
    keys[0].attrib.clear()
    return sha256(ET.tostring(root, encoding="utf-8")).hexdigest()


def verify_entry(trial, mode, spec, q, v, u):
    require(
        digest(u) == spec["target_sha256"] and len(u) == spec["end"] - spec["first"],
        "Unexpected actuator targets",
    )
    require(
        np.array_equal(np.fromfile(trial / "targets.bin", "<f8"), u.ravel()), "Applied targets changed"
    )
    source = (trial / "scene.xml").read_text()
    require(scene_digest(source) == MODEL, "Changed robot, net or basketball model")
    if not spec["first"]:
        require(
            digest(q[0]) == RESET and not v[0].any(),
            "Expected published initial state at rest",
        )
        return
    setup = trial.parents[1] / (mode + "-start") / "trial"
    record = verify_run(setup)
    require(
        record["task_id"] == spec["id"] + ".approach"
        and record["numerics"]["steps"] == spec["first"] * 8
        and record["numerically_verified"],
        "Invalid approach",
    )
    require(
        scene_digest((setup / "scene.xml").read_text()) == MODEL, "Changed approach scene"
    )
    with np.load(setup / "trajectory.npz", allow_pickle=False) as a:
        require(
            digest(a["qpos"][0]) == RESET
            and not a["qvel"][0].any()
            and digest(a["targets_rad"]) == spec["setup_sha256"],
            "Changed approach",
        )
        require(
            np.array_equal(q[0], a["qpos"][-1]) and np.array_equal(v[0], a["qvel"][-1]),
            "Moving reset mismatch",
        )


def gather(events):
    """Both hands after the final dribble. A left-hand crossover is not a gather."""
    for i, e in enumerate(events):
        if e["type"] != "floor":
            continue
        after = []
        for z in events[i + 1 :]:
            if z["type"] == "floor":
                break
            if z["type"] in SIDES:
                after.append(z)
        if (
            len(after) >= 2
            and after[0]["type"] != after[1]["type"]
            and after[1]["begin_s"] - after[0]["begin_s"] < 0.025
        ):
            return [item["begin_s"] for item in after[:2]]
    return []


def rhythm(events, meet, count, expect_left):
    """Require a hand, one rebound, then a hand for each beat including the catch."""
    before = [
        e for e in events if e["type"] in (*SIDES, "floor") and (not meet or e["begin_s"] < min(meet))
    ]
    seq = [e["type"] for e in before]
    stamps = [e["peak_s"] for e in before if e["type"] in SIDES]
    if meet:
        stamps.append(min(meet))
    valid = (
        len(seq) == 2 * count + int(not meet)
        and seq[1::2] == ["floor"] * count
        and all(s in SIDES for s in seq[::2])
        and seq[::2].count("left") == int(expect_left)
        and len(stamps) == count + 1
        and np.all((np.diff(stamps) > 0.20) & (np.diff(stamps) < 0.70))
    )
    return bool(valid), before, stamps


def transfers(m, t, q, v, events):
    legs = feet_and_legs(m, q)
    out = {}
    for mode, side in (("crossover", "right"), ("between", "left")):
        _, detail = dribble(t, q, v, legs, events, mode)
        candidates = [e for e in detail["transfers"] if e["source"] == side]
        if len(candidates) != 1:
            return {}, {}
        row = candidates[0]
        x = np.interp([row["send_s"], row["receive_s"]], t, q[:, 0])
        row["advance_m"] = x[1] - x[0]
        out[mode] = row
    front, back = out["crossover"], out["between"]
    a, b = np.searchsorted(t, [back["send_s"], back["receive_s"]])
    d = mj.MjData(m)
    ball = m.geom("leather").id
    gaps = []
    for side in SIDES:
        geoms = [
            m.geom(j).id
            for j in range(m.ngeom)
            if m.geom(j).name.startswith(side + "_")
            and m.geom(j).name.endswith("_surface")
            and any(k in m.geom(j).name for k in ("hip", "knee", "ankle"))
        ]
        require(geoms, "Missing leg geometry")
        nearest = 0.25
        for row in q[a : b + 1]:
            d.qpos[:] = row
            mj.mj_fwdPosition(m, d)
            nearest = min(nearest, *(mj.mj_geomDistance(m, d, ball, j, 0.25, None) for j in geoms))
        gaps.append(float(nearest))
    back["leg_clearance_m_at_500Hz"] = dict(zip(SIDES, gaps))
    checks = dict(
        crossover=front["valid"] and front["advance_m"] > 0.15,
        between=back["valid"] and back["advance_m"] > 0.15 and min(gaps) > 0.0,
        consecutive=front["recipient"] == back["source"]
        and 0.0 < back["send_s"] - front["receive_s"] < 0.145,
    )
    return checks, out


def process_shot(t, q, v, meet, events, loads, sense, air, tilt):
    hands, after = shooting_window(events, min(meet))
    tests, stats = shot(t, q, v, hands)
    when = stats["release_s"]
    jumps = [j for j in air if j["start_s"] <= when < j["start_s"] + j["air_ms"] * 0.001]
    stamps = sense["time_s"]
    grip = (stamps >= max(meet)) & (stamps < when - 0.04)
    share = np.mean((loads["left"][grip] > 0.2) & (loads["right"][grip] > 0.2)) if grip.any() else 0.0
    grounded = sense["normal_N"]
    arriving = np.interp(min(meet) - 0.59, t, v[:, 0])
    slowing = np.interp(min(meet), t, v[:, 0])
    hold = stamps >= t[-1] - 0.40
    finish = np.linalg.norm(v[-1, :3])
    tests.update(
        braking=arriving > 0.30 and abs(slowing) < 0.12 and 0.5 < when - min(meet) < 1.4,
        bilateral=abs(meet[1] - meet[0]) < 0.025 and share > 0.70,
        no_drop=not np.any(
            loads["floor"][(stamps >= min(meet)) & (stamps <= stats.get("crossing_s", t[-1]))]
        ),
        jump_shot=len(jumps) == 1 and jumps[0]["air_ms"] > 100 and jumps[0]["clearance_mm"] > 20,
        clean_net=stats.get("rim_gap_m", -0.1) > 0.0 and stats.get("centre_error_m", 1.0) < 0.05,
        recovery=finish < 0.025
        and tilt[-1] < 1.0
        and np.all(grounded[hold].sum(1) > 20.0)
        and np.ptp(q[t >= t[-1] - 0.4, :2], axis=0).max() < 0.025,
    )
    stats.update(
        gather_s=meet,
        grip_share=share,
        approach_vx_m_s=arriving,
        gather_vx_m_s=slowing,
        flight=jumps,
        final_velocity_m_s=finish,
        late_hand_contacts=after,
        landing=landing_window(grounded, stamps, when) if jumps else None,
    )
    return tests, stats


def mechanics(m, u, sense):
    report = []
    for side, j in zip(SIDES, (4, 10)):
        sl = slice(j, j + 2)
        report.append(
            audit(
                side,
                sense["angle_rad"][:, sl],
                sense["velocity_rad_s"][:, sl],
                sense["applied_Nm"][:-1, sl],
                u[:, sl],
                DT,
                STRIDE,
                m.dof_armature[6 + j : 8 + j],
            )
        )
    return report


def evaluate(trial, mode, doc):
    trial = Path(trial).resolve(strict=True)
    run = verify_run(trial)
    spec = doc["tasks"][mode]
    require(
        run["task_id"] == spec["id"] and run["numerically_verified"],
        "Missing independent numerical verification",
    )
    m = mj.MjModel.from_xml_path(str(trial / "scene.xml"))
    info = read_json(trial / "model.json")
    with np.load(trial / "trajectory.npz", allow_pickle=False) as z:
        u, t, q, v = [z[k] for k in ("targets_rad", "time_s", "qpos", "qvel")]
    verify_entry(trial, mode, spec, q, v, u)
    n = len(u) * STRIDE
    log = read_json(trial / "contacts.json")
    require(
        log["dt_s"] == DT == m.opt.timestep
        and n == run["numerics"]["steps"]
        and q.shape == (len(u) + 1, 157)
        and v.shape == (len(q), 155)
        and u.shape[1] == 71,
        "Invalid clocks or channels",
    )
    loads = split(log["records"], n)
    events = contacts(loads)
    clean = np.ones(len(u), dtype=bool)
    paired = []
    for k, g, h, f, gap in log["records"]:
        clean[max(0, k // 8 - 2) : k // 8 + 3] = False
        if "leather" in (g, h):
            paired.append((k, h if g == "leather" else g, f, gap))
    extra = direct_body_contacts(m, paired, DT)
    isolated = check_free(m, q, v, clean, STRIDE)
    with np.load(trial / "support.npz", allow_pickle=False) as z:
        sense = dict(z)
    require(np.array_equal(sense["time_s"], np.arange(n) * DT), "Support time grid")
    steps, flights, drift = motion(sense, info, DT)
    ankles = mechanics(m, u, sense)
    speed = abs(sense["velocity_rad_s"][:, G1]).max()
    slew = abs(np.diff(u, axis=0)).max() / DT / STRIDE
    tilt = np.rad2deg(2 * np.arcsin(np.minimum(1.0, np.linalg.norm(q[:, 4:6], axis=1))))
    shoot = mode in SHOOTING
    meet = gather(events) if shoot else []
    limit = min(meet) if meet else t[-1]
    swings = [a for a in steps if a["land_s"] < limit]
    jog = [a for a in flights if a["start_s"] < limit and a["air_ms"] > 25.0]
    travel = q[-1, 0] - q[0, 0]
    shots, details = {}, {}
    if shoot and meet:
        shots, details = process_shot(t, q, v, meet, events, loads, sense, flights, tilt)
    beats = {"run": 7, "change": 6, "pullup": 4, "chain": 12, "duel": 12}[mode]
    regular, before, stamps = rhythm(events, meet, beats, mode in CHANGING)
    exchange, change = {}, {}
    if mode in CHANGING:
        exchange, change = transfers(m, t, q, v, before)
    steps_min, flight_min, meters = {
        "run": (9, 5, 1.60),
        "change": (7, 0, 1.0),
        "pullup": (5, 1, 0.72),
    }.get(mode, (14, 3, 2.55))
    checks = dict(
        approach=len(swings) >= steps_min and travel > meters,
        alternating=all(a["side"] != b["side"] for a, b in zip(swings, swings[1:])),
        simultaneous=sum(e["start_s"] < stamps[-1] and e["land_s"] > stamps[0] for e in swings)
        >= steps_min - 1
        if stamps
        else False,
        support=len(jog) >= flight_min,
        whole_body=min(run["motion"]["joint_excursion_rad"].values()) > 0.06,
        paired_bounces=regular,
        clean_contacts=not extra and not any(np.any(loads[k]) for k in ("body", "self", "glass", "rim")),
        free_flight=isolated["free_intervals"] > 500
        and isolated["max_free_delta_v_error_m_s"] < 1.0e-7
        and isolated["max_free_position_error_m"] < 1.0e-7
        and isolated["max_free_spin_error_rad_s"] < 1.0e-6,
        ankle=all(a["pass_fitted"] and a["pass_inertia_estimate"] for a in ankles),
        rates=speed <= 10.0 and slew <= 10.0,
        stance=tilt.max() < 18.0 and drift < 0.010 and q[:, 2].min() > 0.50,
        **exchange,
        **shots,
    )
    if shoot:
        checks["gather"] = bool(meet and shots)
    if mode in CHANGING:
        checks["ordered_transfer"] = bool(exchange)
    if mode == "run":
        checks["stopped"] = np.ptp(q[t >= t[-1] - 0.15, :2], axis=0).max() < 0.027
    return plain(
        dict(
            task_id=run["task_id"],
            passed=all(checks.values()),
            checks=checks,
            duration_s=t[-1],
            moving_start_s=spec["first"] * 0.002,
            commands_sha256=digest(u),
            state_sha256=sha256((trial / "states.bin").read_bytes()).hexdigest(),
            numerics=run["numerics"],
            motion=run["motion"],
            advance_m=travel,
            steps=len(swings),
            step_events=swings,
            flights=flights,
            running_flights=len(jog),
            rebounds=sum(e["type"] == "floor" for e in before),
            contact_events=events,
            unexpected=extra,
            exchange=change,
            shot=details,
            ankles=ankles,
            free=isolated,
            slip_mm=drift * 1000.0,
            pelvis_tilt_deg_max=tilt.max(),
            max_g1_rad_s=speed,
            max_target_rad_s=slew,
        )
    )
