"""Check the fitted arm poses against the project's YAM render rig, in m, s, rad."""
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

from . import URDFS


def origin(joint):
    elem = joint.find("origin")
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler("xyz", np.fromstring(elem.attrib["rpy"], sep=" ")).as_matrix()
    t[:3, 3] = np.fromstring(elem.attrib["xyz"], sep=" ")
    return t


def arm_review(tracks):
    # Fit each single-axis rotation, then propagate the estimates forward from
    # the fixed base. The flange residual includes errors upstream of the wrist.
    poses = {k: tracks["world_from_link"][:, i] for i, k in enumerate(tracks["link_names"])}
    t = tracks["time_s"]
    diagnostics = {}
    for side, urdf in zip(("left", "right"), URDFS):
        robot = ElementTree.parse(urdf)
        joints = {j.attrib["name"]: j for j in robot.findall("joint")}
        mount = origin(joints[side + "_wrist_to_hand"])
        flange = poses[side + "_hand_flange"]
        poses[side + "_wrist_mount"] = flange @ np.linalg.inv(mount)
        base = poses[side + "_base"]
        if not np.allclose(base, base[0], rtol=0, atol=2e-6):
            raise ValueError("Moving base in a fixed station")
        fk = base[0]
        rows, angles = [], []
        for i in range(1, 7):
            name = f"{side}_dof_joint{i}"
            j = joints[name]
            parent, child = [poses[j.find(k).attrib["link"]] for k in ("parent", "child")]
            axis = np.fromstring(j.find("axis").attrib["xyz"], sep=" ")
            axis /= np.linalg.norm(axis)
            local = origin(j)
            joint = np.linalg.inv(parent @ local) @ child
            # Project onto the allowed axis using the skew part and in-plane trace.
            r = joint[:, :3, :3]
            skew = r[:, [2, 0, 1], [1, 2, 0]] - r[:, [1, 2, 0], [2, 0, 1]]
            cos2 = np.trace(r, axis1=1, axis2=2) - axis @ r @ axis
            q = np.unwrap(np.arctan2(skew @ axis, cos2))
            angles.append(q)
            delta = np.broadcast_to(np.eye(4), joint.shape).copy()
            delta[:, :3, :3] = Rotation.from_rotvec(q[:, None]*axis).as_matrix()
            fk = fk @ local @ delta
            lo, hi, speed = (float(j.find("limit").attrib[k]) for k in ("lower", "upper", "velocity"))
            rate = np.abs(np.diff(q)/np.diff(t))
            outside = np.flatnonzero((q < lo) | (q > hi))
            fast = np.flatnonzero(rate > speed) + 1
            row = dict(name=name, min_rad=float(q.min()), max_rad=float(q.max()),
                       model_limits_rad=[lo, hi], model_speed_rad_s=speed,
                       peak_rad_s=float(rate.max()), outside_samples=len(outside), fast_intervals=len(fast),
                       first_outside=int(tracks["source_index"][outside[0]]) if len(outside) else None,
                       first_fast_end=int(tracks["source_index"][fast[0]]) if len(fast) else None)
            if "joint_names" in tracks:
                k = list(tracks["joint_names"]).index(f"{side}_arm{i}")
                row["peak_native_difference_rad"] = float(np.max(np.abs(tracks["joints_rad"][:, k] - q)))
            rows.append(row)
        resid = np.linalg.inv(flange) @ (fk @ mount)
        pos = np.linalg.norm(resid[:, :3, 3], axis=1) * 1000
        rot = np.rad2deg(Rotation.from_matrix(resid[:, :3, :3]).magnitude())
        tracks[side + "_estimated_arm_rad"] = np.stack(angles, axis=1)
        diagnostics[side] = dict(joints=rows, flange_peak_mm=float(pos.max()),
                                 flange_peak_deg=float(rot.max()),
                                 worst_translation_frame=int(tracks["source_index"][pos.argmax()]))
    return diagnostics
