"""Station-specific input validation shared by passively monitored and supervised runs."""
from contextlib import closing
from pathlib import Path
import math
import re
import socket
import subprocess
import sys
import hashlib

HERE = Path(__file__).resolve().parent
W = HERE.parents[1]
R = W / "real_robot"
sys.path[:0] = [str(R), str(W.parent)]
from harness.io import read_json
from harness.sim2real import direct
from stream import LEFT, live_frames
from supervisor import Window, LOAD, TCP, FAST_MS, near, vector
import left_trace
import left_compare as lc
import offset_review as model
import numpy as np
from scipy.spatial.transform import Rotation

DEVICES = W / "environment/robot-station.json"
PROFILE = W / "calibration/inputs/left_studio_profile.json"
MATH = R / "runs/left-math-archive/math.json"
MATH_DIGEST = "PRIVATE_FIXTURE_NOT_DISTRIBUTED"
ARM = W / "calibration/inputs/arm_models/lite6_kinematics_left.yaml"
DIGEST = "PRIVATE_FIXTURE_NOT_DISTRIBUTED"


def settings():
    cfg = read_json(DEVICES)
    direct.validate(cfg)
    p = read_json(PROFILE)
    if (
        cfg["left"] != LEFT
        or p["ip"] != LEFT["ip"]
        or p["side"] != "left"
        or not near(p["load_kg_and_center_mm"], LOAD, 1e-6)
        or not near(p["tcp_mm_rad"], TCP, 1e-6)
    ):
        raise ValueError("station_profile")
    return cfg


def wired():
    """Fail closed on Wi-Fi, VPN tunnels, unidentified devices and non-local routes."""

    def query(*cmd):
        return subprocess.check_output(cmd, text=True, timeout=2, stderr=subprocess.DEVNULL)

    try:
        route = query("/sbin/route", "-n", "get", LEFT["ip"])
        match = re.search(r"interface:\s+(en\d+)\s*$", route, re.M)
        if not match or "GATEWAY" in route:
            return False
        ports = query("/usr/sbin/networksetup", "-listallhardwareports")
        return any(
            "ethernet" in label.lower() and device == match[1]
            for label, device in re.findall(r"Hardware Port: (.+)\nDevice: (\S+)", ports)
        )
    except (OSError, subprocess.SubprocessError):
        return False


def consistency(r):
    """Compare measured pose and local kinematics with the TCP applied exactly once."""
    m = (
        model.arm_model.origins(ARM, DIGEST),
        model.transform(r["world_offset_mm_rad"]),
        model.transform(r["tcp_offset_mm_rad"]),
    )
    expected = model.tool(m, np.array(vector(r["joints_rad"], 6)))
    report = model.transform(
        [
            *(np.asarray(vector(r["controller_tcp_m"], 3)) * 1000),
            *vector(r["controller_tcp_rpy_rad"], 3),
        ]
    )
    mm = float(np.linalg.norm(expected[:3, 3] - report[:3, 3]))
    deg = math.degrees(Rotation.from_matrix(expected[:3, :3].T @ report[:3, :3]).magnitude())
    # The nominal URDF differs from the individual controller. Preserve its
    # residual for review. Independently compare against the recorded FK map.
    if hashlib.sha256(MATH.read_bytes()).hexdigest() != MATH_DIGEST:
        raise ValueError("changed_fk_capture")
    src = read_json(MATH)
    fit = lc.fit(src)
    if fit["firmware"] != r["firmware"] or not near(
        fit["world_offset_mm_rad"], r["world_offset_mm_rad"], 1e-5
    ):
        raise ValueError("changed_coordinate_system")
    for h in src["holdout"]:
        diff = lc.err(lc.project(fit, h["q"]), lc.xyzr(h["pose"]))
        if diff["mm"] > 0.001 or diff["deg"] > 0.001:
            raise ValueError("failed_fk_holdout")
    ref = lc.project(fit, r["joints_rad"]) @ lc.xyzr(r["tcp_offset_mm_rad"])
    e = lc.err(ref, report)
    return dict(
        nominal_yaml=dict(mm=mm, deg=deg),
        controller_model=e,
        match=e["mm"] < 0.01 and e["deg"] < 0.01,
    )


def rich(seconds, previous=None):
    window = Window(previous)
    rows = []
    with closing(live_frames(settings(), seconds)) as frames:
        for frame in frames:
            window.see(frame)
            rows.append(frame)
    if not rows:
        raise ValueError("no_observation")
    leg, blocks = window.decide()
    mismatch = consistency(rows[-1])
    if not mismatch["match"]:
        blocks.append("kinematics")
    return (
        rows,
        dict(
            count=len(rows),
            batches=window.batches,
            max_gap_ms=max(x["gap_ms"] for x in rows),
            fk=mismatch,
            issues=blocks,
        ),
        None if blocks else leg,
    )


def fast(seconds, base):
    # Report-only connection. A batch with several samples is one arrival.
    cfg = settings()
    direct.verify_neighbor(cfg["left"])
    raw = {"frames": []}
    endpoint = (LEFT["ip"], 30003)
    with socket.create_connection(endpoint, timeout=3) as conn:
        if conn.getpeername() != endpoint:
            raise ConnectionError("wrong_fast_peer")
        left_trace.receive(conn, seconds, raw)
    frames = raw["frames"]
    stats = left_trace.summarize(frames)
    stats["first_gap_ms"] = (frames[0]["received_ns"] - raw["start_ns"]) / 1e6
    issues = []
    if (
        max(stats["first_gap_ms"], stats["gap_max_ms"]) >= FAST_MS
        or stats["batches_with_frames"] < 10
    ):
        issues.append("fast_gap")
    if any(
        f["state"] != base["state"]
        or f["mode"] != base["mode"]
        or f["cmd_num"] != 0
        or not near(f["joints_rad"], base["joints_rad"], math.radians(0.002))
        for f in frames
    ):
        issues.append("fast_changed")
    stats["issues"] = issues
    return raw, stats


def observe(seconds, previous=None):
    """Only called for a fresh session. Never consume cached data as authority."""
    first, a, _ = rich(1.6, previous)
    raw, f = fast(seconds, first[-1])
    wired_link = wired()
    last, b, leg = rich(1.6, previous)
    issues = set(a["issues"] + b["issues"] + f["issues"])
    if (R / "runs/.left-j6-pending.json").exists():
        issues.add("pending")
    if not wired_link:
        issues.add("wired_link")
    if not near(first[-1]["joints_rad"], last[-1]["joints_rad"], math.radians(0.002)):
        issues.add("pose_changed")
    status = {
        k: last[-1][k]
        for k in (
            "mode",
            "state",
            "error_code",
            "warn_code",
            "cmd_num",
            "tcp_payload_kg",
            "tcp_offset_mm_rad",
            "collision_tool_type",
            "joints_rad",
            "collision_sensitivity",
        )
    }
    desc = dict(
        before=a,
        after=b,
        fast=f,
        wired=wired_link,
        last=status,
        issues=sorted(issues),
        decision="HOLD" if issues else "AWAIT_LOCAL_OPERATOR",
    )
    return desc, dict(before=first, fast=raw, after=last), None if issues else leg
