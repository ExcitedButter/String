"""Cross-check two controller frame conventions against configured gravity.

The vectors are controller settings, not inclinometer measurements. Even if the
directions agree, yaw about gravity and translations are unconstrained.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation

SIDES = ("left", "right")


def _angle(a, b):
    return math.degrees(math.atan2(float(np.linalg.norm(np.cross(a, b))), float(a @ b)))


def _numbers(items, count):
    return (isinstance(items, list) and len(items) == count and
            all(type(x) in (float, int) and math.isfinite(x) for x in items))


def _survey_rotation(record):
    matrix = np.asarray(record["base_from_board_mm"], dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-7, rtol=0)):
        raise ValueError("Malformed base from board survey")
    r = matrix[:3,:3]
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0) or np.linalg.det(r) < 0:
        raise ValueError("Survey must be a proper rotation")
    return r


def review_frames(raw, vision):
    record = dict(status="incomplete", configured_directions={}, by_arm={},
                  assumed_shared_world_difference_deg=None, survey_board_difference_deg=None,
                  registration_verified=False, deployment_approved=False, hardware_commands=False,
                  scope="Compare configured gravity using world-from-base XYZ RPY. No physical measurement, "
                        "shared frame, translation, heading, or corrective transform is established.")
    unit = {}
    for side in SIDES:
        rows = raw["arms"][side]
        if not rows:
            continue
        first = rows[0]
        diagnostic = first.get("diagnostics", {})
        facts = ("report_bytes", "tgpio_status_codes", "is_reduced_mode", "is_fence_mode",
                 "mode_flags_agree", "is_collision_rebound", "collision_tool_params")
        state = record["by_arm"][side] = {}
        for key in facts:
            values = [r.get("diagnostics", {}).get(key) for r in rows]
            state[key] = values[0] if all(v == values[0] for v in values) else None
        state["monitor_block_received_all_frames"] = all(
            "tool_monitor_raw" in r.get("diagnostics", {}) for r in rows)
        gravity = diagnostic.get("gravity_direction")
        frame = first.get("world_offset_mm_rad")
        if not _numbers(gravity, 3) or not _numbers(frame, 6):
            state["direction_status"] = "missing_or_invalid"
            continue
        if any(r.get("diagnostics", {}).get("gravity_direction") != gravity
               or r.get("world_offset_mm_rad") != frame for r in rows):
            state["direction_status"] = "changed_during_capture"
            continue
        norm = math.hypot(*gravity)
        if not math.isfinite(norm) or norm <= 1.e-8:
            state["direction_status"] = "undefined_direction"
            continue
        unit[side] = np.array(gravity) / norm
        state["direction_status"] = "from_configuration"
        r = Rotation.from_euler("xyz", frame[3:])
        record["configured_directions"][side] = r.apply(unit[side]).tolist()
    if len(unit) != 2:
        return record
    record["assumed_shared_world_difference_deg"] = _angle(
        *(np.asarray(record["configured_directions"][s]) for s in SIDES))
    record["status"] = "comparison_only"
    surveys = vision.get("survey", {})
    # Only use surveys tied to the one common board image verified by charuco.run.
    if (vision.get("status") == "needs_review" and len([i for i in vision.get('images', [])
            if i['group'] == 'reference']) == 1 and all(s in surveys for s in SIDES)):
        record["survey_board_difference_deg"] = _angle(
            *(_survey_rotation(surveys[s]).T @ unit[s] for s in SIDES))
    return record
