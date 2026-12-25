"""Inspect named channels in a standalone String World MJCF scene."""

from pathlib import Path
from xml.etree import ElementTree

import numpy as np

from harness.io import read_json
from .program import RIG, _names, read_targets


def _rig(rig):
    if (
        set(rig) != {"format", "model", "floating_joint", "tcp_site", "feet", "groups"}
        or rig["format"] != RIG
        or not all(
            isinstance(rig[k], str) and rig[k].strip() for k in ("floating_joint", "model", "tcp_site")
        )
    ):
        raise ValueError("Invalid humanoid rig")
    if sorted(rig["feet"]) != ["left", "right"]:
        raise ValueError("Identify support geoms for both feet")
    if not {"left_leg", "right_leg", "left_arm", "right_arm"} <= set(rig["groups"]):
        raise ValueError("Both leg and arm groups are required")
    for groups in (rig["feet"], rig["groups"]):
        if not all(isinstance(n, str) and n and isinstance(items, list) for n, items in groups.items()):
            raise ValueError("Use named groups of channels")
        _names([s for items in groups.values() for s in _names(items)])


def inspect_scene(rig_path, scene_path):
    import mujoco as mj

    rig = read_json(rig_path)
    _rig(rig)
    xml = Path(scene_path).read_text(encoding="utf-8")
    root = ElementTree.fromstring(xml)
    if any("file" in n.attrib or n.tag in ("include", "plugin", "extension") for n in root.iter()):
        raise ValueError("Bind a self-contained MJCF. External assets or plugins cannot be resolved here")
    m = mj.MjModel.from_xml_string(xml)
    if m.nkey != 1 or m.key(0).name != "home" or m.key_time[0] != 0 or m.neq or m.nmocap or m.nplugin:
        raise ValueError("Use one home key at t=0 and free dynamics without mocap or equality constraints")
    if not all(np.isfinite(x).all() for x in (m.key_qpos, m.key_qvel, m.key_ctrl)):
        raise ValueError("The home state must be finite")
    base = m.joint(rig["floating_joint"]).id
    pelvis = int(m.jnt_bodyid[base])
    if m.jnt_type[base] != mj.mjtJoint.mjJNT_FREE or m.body_parentid[pelvis] != 0:
        raise ValueError("Humanoid root must be a free body")
    if m.body_rootid[m.site(rig["tcp_site"]).bodyid[0]] != pelvis:
        raise ValueError("Measurement site must belong to the humanoid")
    support = [m.geom(n).id for foot in ("left", "right") for n in rig["feet"][foot]]
    if not all(m.body_rootid[m.geom_bodyid[i]] == pelvis for i in support):
        raise ValueError("Foot geoms must belong to the humanoid")
    if (
        m.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_ACTUATION | mj.mjtDisableBit.mjDSBL_CONTACT)
        or m.opt.disableactuator
    ):
        raise ValueError("Actuation and contact must remain enabled")
    ids = m.actuator_trnid[:, 0]
    if (
        np.any(m.actuator_trntype != mj.mjtTrn.mjTRN_JOINT)
        or np.any(m.jnt_type[ids] != mj.mjtJoint.mjJNT_HINGE)
        or np.any(m.body_rootid[m.jnt_bodyid[ids]] != pelvis)
        or not np.all(m.actuator_gear == [1.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    ):
        raise ValueError("Only direct, unit-gear hinges on the free humanoid may be driven")
    kp, bias = m.actuator_gainprm[:, 0], m.actuator_biasprm
    if not (
        np.all(m.actuator_dyntype == mj.mjtDyn.mjDYN_NONE)
        and np.all(m.actuator_gaintype == mj.mjtGain.mjGAIN_FIXED)
        and np.all(m.actuator_biastype == mj.mjtBias.mjBIAS_AFFINE)
        and np.all(kp > 0)
        and np.all(bias[:, 0] == 0)
        and np.all(bias[:, 2] <= 0)
        and np.allclose(bias[:, 1], -kp, rtol=0.0, atol=1.0e-7)
    ):
        raise ValueError("Each joint needs a position drive with nonnegative damping")
    if not (
        m.actuator_forcelimited.all()
        and m.actuator_ctrllimited.all()
        and m.jnt_limited[ids].all()
        and np.isfinite(m.actuator_forcerange).all()
        and np.all(m.actuator_forcerange[:, 0] < 0)
        and np.all(m.actuator_forcerange[:, 1] > 0)
    ):
        raise ValueError("Finite effort, command and joint limits are required")
    names = _names([m.joint(i).name for i in ids])
    groups = rig["groups"]
    if set(names) != {j for group in groups.values() for j in group}:
        raise ValueError("Rig groups must partition the driven joints")
    if not np.all(
        (m.key_qpos[0, m.jnt_qposadr[ids]] >= m.jnt_range[ids, 0])
        & (m.key_qpos[0, m.jnt_qposadr[ids]] <= m.jnt_range[ids, 1])
    ):
        raise ValueError("Initial joint position outside travel")
    lo = np.maximum(m.jnt_range[ids, 0], m.actuator_ctrlrange[:, 0])
    hi = np.minimum(m.jnt_range[ids, 1], m.actuator_ctrlrange[:, 1])
    if (
        not np.all(np.isfinite([lo, hi]))
        or np.any(lo >= hi)
        or not np.all((m.key_ctrl[0] >= lo) & (m.key_ctrl[0] <= hi))
    ):
        raise ValueError("Invalid target range or out-of-bounds initial target")
    record = dict(
        model=rig["model"],
        joints=names,
        groups=groups,
        axes=m.nu,
        nq=m.nq,
        nv=m.nv,
        root_joint=rig["floating_joint"],
        site=rig["tcp_site"],
        feet=rig["feet"],
        dt_physics_s=float(m.opt.timestep),
        control_range_rad=np.column_stack([lo, hi]).tolist(),
        torque_range_Nm=m.actuator_forcerange.tolist(),
        kp=kp.tolist(),
        kd=(-bias[:, 2]).tolist(),
        backend_version=mj.__version__,
    )
    return m, record


def inspect_task(records):
    files = {r["role"]: r["path"] for r in records}
    m, info = inspect_scene(files["rig"], files["scene"])
    u, dt = read_targets(files["targets"], info["joints"])
    stride = dt / m.opt.timestep
    if stride < 1.0 - 1.0e-10 or abs(round(stride) - stride) > 1.0e-10:
        raise ValueError("The control period must span an integer number of physics steps")
    lo, hi = np.array(info["control_range_rad"]).T
    bad = np.argwhere((u < lo) | (u > hi))
    if len(bad):
        k, i = bad[0]
        raise ValueError(f"Out-of-bounds command for {info['joints'][i]} at step {k}")
    info.update(stride=round(stride), samples=len(u), dt_control_s=dt, duration_s=float(len(u) * dt))
    return m, info, u
