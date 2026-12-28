"""Offline Lite 6 comparison for reports with zero configured TCP offset."""
import hashlib
import math
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation


def origins(path, expected):
    """Only accept the small six-joint YAML subset emitted by UFACTORY."""
    buf = Path(path).read_bytes()
    if len(buf) > 8192 or hashlib.sha256(buf).hexdigest() != expected:
        raise ValueError("Arm model digest or size mismatch")
    lines = [s.strip() for s in buf.decode("ascii").splitlines() if s.strip()]
    if len(lines) != 43 or lines[0] != "kinematics:":
        raise ValueError("Expected six kinematic joint frames")
    transforms = []
    for index in range(6):
        start = 1 + index * 7
        if lines[start] != f"joint{index + 1}:":
            raise ValueError("Missing or reordered Lite 6 joint")
        fields = {}
        for line in lines[start + 1:start + 7]:
            key, _, number = line.partition(":")
            if key in fields or not re.fullmatch(r"[-+.0-9eE ]+", number):
                raise ValueError("Malformed or repeated kinematic parameter")
            fields[key] = float(number)
        if set(fields) != {"x", "y", "z", "roll", "pitch", "yaw"} or not all(map(math.isfinite, fields.values())):
            raise ValueError("Invalid joint parameters")
        translation = np.array([fields[k] for k in ("x","y","z")])
        rpy = np.array([fields[k] for k in ("roll","pitch","yaw")])
        if np.linalg.norm(translation) > 0.5 or max(abs(rpy)) > 2*math.pi:
            raise ValueError("Check origin units")
        transforms.append((1000. * translation, Rotation.from_euler("xyz", rpy).as_matrix()))
    return transforms


def compare(transforms, rows):
    """Evaluate one frame convention, without fitting any degrees of freedom."""
    delta = []
    for row in rows:
        if (row["tcp_offset_mm_rad"] != [0.]*6 or row["axes"] != 6 or row["robot_type"] != 9
                or len(row["joints_rad"]) != 6 or row["error_code"] or row["warn_code"]):
            raise ValueError("Expected fault-free reports with zero controller TCP offset")
        p, rot = np.zeros(3), np.eye(3)
        for q, (offset, base) in zip(row["joints_rad"], transforms, strict=True):
            p += rot @ offset
            rot = rot @ base @ Rotation.from_euler("z", q).as_matrix()
        w = row["world_offset_mm_rad"]
        r = Rotation.from_euler("xyz", w[3:])
        xyz = r.apply(p) + w[:3]
        angular = (r * Rotation.from_matrix(rot)).inv() * Rotation.from_euler("xyz", row["controller_tcp_rpy_rad"])
        delta.append((np.linalg.norm(xyz - 1000. * np.asarray(row["controller_tcp_m"])),
                      math.degrees(angular.magnitude())))
    if not delta or not np.isfinite(delta).all():
        raise ValueError("Invalid report data")
    return dict(frames=len(delta), max_position_difference_mm=float(np.max(delta,axis=0)[0]),
                max_angle_difference_deg=float(np.max(delta,axis=0)[1]))


def verify(folder, metadata, raw):
    if (metadata.get("motion_sent") is not False or metadata.get("settings_changed") is not False
            or metadata.get("deployment_approved") is not False):
        raise ValueError("Unverified model provenance")
    results = {}
    for side in ("left","right"):
        record = metadata["arms"][side]
        name = f"lite6_kinematics_{side}.yaml"
        if record["status"] != "received" or record["file"] != name:
            raise ValueError("No matching arm model")
        rows = raw["arms"][side]
        model = origins(folder / name, record['sha256'])
        keys = ("firmware", "world_offset_mm_rad", "tcp_offset_mm_rad")
        if (any(record["before"][k] != record["after"][k] or record["before"][k] != r[k]
                for k in keys for r in rows)
                or any(r["tcp_offset_mm_rad"] != [0.]*6 or r["warn_code"] or r["error_code"] for r in rows)):
            results[side] = dict(status="not_comparable", reason="Check offsets, firmware and status")
            continue
        results[side] = dict(model_sha256=record['sha256'], **compare(model,rows))
    return dict(arms=results, status="model_comparison_only", deployment_approved=False,
                frame_assumption="Apply each controller world offset to its own base FK using fixed-axis XYZ RPY.",
                scope="Reported poses only. No external measurement of the tool, base alignment, or camera.")
