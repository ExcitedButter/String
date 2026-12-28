"""Compare time-synchronized tool measurements in a registered station frame."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from ..io import file_record, read_json
from ..robot_arm.utra550 import _rigid
from ..robot_arm.utra550_reach import utra550_reach
from .sources import strict_time


def positive(cfg, key):
    value = cfg[key]
    if type(value) not in (float, int) or not np.isfinite(value) or value <= 0:
        raise ValueError(f"Need a finite positive {key}")
    return value


def register(station, review, tracks):
    cfg = read_json(station)
    if cfg["source_sha256"] != review["source"]["sha256"]:
        raise ValueError("Registration belongs to another reference")
    for key in ("station_id", "sim_material", "real_material"):
        if not isinstance(cfg[key], str) or not cfg[key].strip():
            raise ValueError(f"Missing {key}")
    if cfg["sim_material"] != cfg["real_material"]:
        raise ValueError("Different material IDs. This route only compares the same material")
    evidence = {}
    for label in ("registration_evidence", "material_evidence"):
        record = file_record(station.parent / cfg[label])
        if not record["bytes"] or record["sha256"] != cfg[label + "_sha256"]:
            raise ValueError(f"Missing or changed {label}")
        evidence[label] = record["sha256"]
    if review["source"].get("unnamed_geometry"):
        raise ValueError("Verify the source mesh-to-tool correspondence before registration")
    alignment = _rigid(cfg["world_from_sim"], (), "world_from_sim")
    links = list(tracks["link_names"])
    tools = cfg["tools"]
    if not isinstance(tools, list) or not tools:
        raise ValueError("Declare the tracked tools")
    names, targets, checks = [], [], {}
    for tool in tools:
        name = tool["name"]
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError("Every tool needs a distinct nonempty name")
        names.append(name)
        link = links.index(tool["source_link"])
        mount = _rigid(tool["link_from_tcp"], (), "link_from_tcp")
        target = alignment @ tracks["world_from_link"][:, link] @ mount
        targets.append(target)
        if "utra550" in tool:
            rig = tool["utra550"]
            checks[name] = utra550_reach(tracks["time_s"], target, rig["world_from_base"],
                                         rig["flange_from_tcp"])
            if not checks[name]["eligible_count"]:
                review["limits"].append(f"No single eligible UTRA550 branch for {name}")
    tracks.update(tool_names=np.array(names), world_from_tcp=np.stack(targets, axis=1))
    review["registration"] = dict(station_id=cfg["station_id"], station_sha256=file_record(station)["sha256"],
                                  tools=names, declared_material=cfg["real_material"], evidence=evidence,
                                  utra550_reach=checks)
    review["limits"].append("Material IDs and evidence bound only. Physical equivalence requires review")
    return cfg


def compare(path, cfg, review, tracks):
    data = read_json(path)
    if data["kind"] not in ("synthetic", "measured"):
        raise ValueError("Label feedback as measured or synthetic")
    if (data["station_sha256"] != review["registration"]["station_sha256"]
            or data["source_sha256"] != review["source"]["sha256"]
            or data["tool_names"] != tracks["tool_names"].tolist()):
        raise ValueError("Feedback reference, station or tool order differs")
    t = strict_time(data["time_s"])
    ref = tracks["time_s"]
    if t[0] > ref[0] or t[-1] < ref[-1]:
        raise ValueError("Incomplete feedback coverage. Select a smaller explicit window")
    raw = _rigid(data["world_from_tcp"], (len(t), len(data["tool_names"])), "feedback")
    # Restrict the gap check to the exact sample bracket used for interpolation.
    use = slice(t.searchsorted(ref[0], side="right") - 1, t.searchsorted(ref[-1]) + 1)
    raw, t = raw[use], t[use]
    if np.diff(t).max() > positive(cfg, "max_feedback_gap_s") + 1e-12:
        raise ValueError("Feedback gap exceeds the station record")
    pos_limit = positive(cfg, "position_tolerance_mm")
    rot_limit = positive(cfg, "angle_tolerance_deg")
    errors = {}
    aligned = np.empty_like(tracks["world_from_tcp"])
    for i, name in enumerate(data["tool_names"]):
        sample = aligned[:, i]
        sample[:] = np.eye(4)
        for j in range(3):
            sample[:, j, 3] = np.interp(ref, t, raw[:, i, j, 3])
        sample[:, :3, :3] = Slerp(t, Rotation.from_matrix(raw[:, i, :3, :3]))(ref).as_matrix()
        target = tracks["world_from_tcp"][:, i]
        delta = np.linalg.inv(target) @ sample
        mm = 1000*np.linalg.norm(delta[:, :3, 3], axis=1)
        deg = np.rad2deg(Rotation.from_matrix(delta[:, :3, :3]).magnitude())
        hits = np.flatnonzero((mm > pos_limit) | (deg > rot_limit))
        errors[name] = dict(rms_mm=float(np.sqrt(np.mean(mm**2))), peak_mm=float(mm.max()),
                            peak_deg=float(deg.max()), exceedances=len(hits),
                            first_exceedance=int(tracks["source_index"][hits[0]]) if len(hits) else None)
        if len(hits):
            review["limits"].append(f"{name} exceeds tracking tolerances")
    tracks["observed_world_from_tcp"] = aligned
    review["feedback"] = dict(kind=data["kind"], sha256=file_record(path)["sha256"],
                              samples_used=len(t), max_gap_s=float(np.diff(t).max()), errors=errors)
    if data["kind"] == "synthetic":
        review["limits"].append("Synthetic data tests the comparison only")
