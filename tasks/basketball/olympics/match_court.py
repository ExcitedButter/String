"""Combined court checks for two floating 71-axis robots, a ball and a flexible net."""

from copy import deepcopy
from xml.etree import ElementTree as ET
import numpy as np
import mujoco as mj
from scipy.spatial.distance import cdist
from soft_shot import require

DEFENDER = "guard_"


def paired(src):
    """Duplicate the robot links and motors. Every player surface can touch the opponent."""
    root = ET.fromstring(src)
    root.set("model", "O01 / one on one")
    home = root.find("keyframe")
    if home is not None:
        root.remove(home)
    w = root.find("worldbody")
    act = root.find("actuator")
    actor = w.find('body[@name="pelvis"]')
    clone = deepcopy(actor)
    for el in clone.iter():
        for tag in ("name", "joint", "body", "site"):
            if tag in el.attrib:
                el.set(tag, DEFENDER + el.get(tag))
    for el in actor.iter("geom"):
        el.set("contype", str(int(el.get("contype", 1)) | 4096))
    ball = w.find('body[@name="basketball"]/geom[@name="leather"]')
    ball.set("contype", str(int(ball.get("contype", 1)) | 4096))
    for el in clone.iter("geom"):
        el.set("conaffinity", str(int(el.get("conaffinity", 1)) | 4096))
    w.append(clone)
    tendons = root.find("tendon")
    links = tendons.findall("fixed")
    require(len(links) == 14, "Missing ankle and motor linkages")
    for item in links:
        copy = deepcopy(item)
        for el in copy.iter():
            for tag in ("name", "joint"):
                if tag in el.attrib:
                    el.set(tag, DEFENDER + el.get(tag))
        tendons.append(copy)
    for motor in list(act):
        motor = deepcopy(motor)
        for tag in ("name", "joint"):
            motor.set(tag, DEFENDER + motor.get(tag))
        act.append(motor)
    return ET.tostring(root, encoding="unicode")


def groups(m):
    actor, guard = (m.body(k + "pelvis").id for k in ("", DEFENDER))
    root = m.body_rootid[m.geom_bodyid]
    a = np.flatnonzero(root == actor)
    b = np.flatnonzero(root == guard)
    ball = m.geom("leather").id
    require(len(a) == len(b) and len(a) > 100, "Incomplete opposing surfaces")
    return a, b, ball


class Space:
    """Broad phase by bounding sphere, narrow phase by MuJoCo's signed distances."""

    def __init__(self, m):
        self.m = m
        self.a, self.b, self.ball = groups(m)
        self.r = m.geom_rbound[self.a, None] + m.geom_rbound[self.b]
        self.br = m.geom_rbound[self.ball] + m.geom_rbound[self.b]

    def nearest(self, d, limit=0.4):
        m = self.m
        a, b, ball = self.a, self.b, self.ball
        x = d.geom_xpos
        result = []
        for aa, bounds in (
            (a, cdist(x[a], x[b]) - self.r),
            (np.array([ball]), cdist(x[ball : ball + 1], x[b]) - self.br),
        ):
            dist = limit
            best = (-1, -1)
            i, j = np.nonzero(bounds < dist)
            if len(i):
                key = bounds[i, j]
                for idx in np.argsort(key):
                    if key[idx] >= dist:
                        break
                    g, h = aa[i[idx]], b[j[idx]]
                    s = mj.mj_geomDistance(m, d, g, h, dist, None)
                    if s <= 0 or s < key[idx] - 1e-8:
                        # Degenerate convex queries sometimes return zero despite a
                        # separating axis. Use a conservative geometric bound then.
                        s = max(s, key[idx], self.box_gap(d, g, h))
                    if s < dist:
                        best = (int(g), int(h))
                        dist = s
            result.append((float(dist), *best))
        return result

    def box_gap(self, d, g, h):
        """A gap along any separating axis lower-bounds the actual shape distance."""
        A = self.m.geom_aabb[[g, h]]
        R = d.geom_xmat[[g, h]].reshape(2, 3, 3)
        c = d.geom_xpos[[g, h]] + np.einsum("kij,kj->ki", R, A[:, :3])
        axis = np.vstack([np.eye(3), R[0].T, R[1].T])
        half = abs(axis @ R[0]) @ A[0, 3:] + abs(axis @ R[1]) @ A[1, 3:]
        return np.max(abs(axis @ (c[1] - c[0])) - half)


def assemble(xml, q0, v0, ctrl):
    root = ET.fromstring(paired(xml))
    key = ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="home")
    for field, value in (("qpos", q0), ("qvel", v0), ("ctrl", ctrl)):
        key.set(field, " ".join(format(x, ".17g") for x in value))
    return ET.tostring(root, encoding="unicode")


def block(path):
    with np.load(path / "trajectory.npz", allow_pickle=False) as z:
        return z["qpos"], z["qvel"], z["targets_rad"], z["time_s"]


def play_court(offense, defense, out):
    """Native two-player cross-check of the separate String World actuator traces."""
    from hashlib import sha256
    import time

    t = time.monotonic()
    qa, va, ua, ta = block(offense)
    qb, vb, ub, tb = block(defense)
    require(
        np.array_equal(ta, tb) and not va[0].any() and not vb[0].any(), "Expected synchronous rest starts"
    )
    u = np.c_[ua, ub]
    xml = assemble((offense / "scene.xml").read_text(), np.r_[qa[0], qb[0]], np.r_[va[0], vb[0]], u[0])
    out.mkdir(parents=True, exist_ok=False)
    (out / "scene.xml").write_text(xml)
    m = mj.MjModel.from_xml_string(xml)
    require(
        (m.nq, m.nv, m.nu, m.ntendon, m.neq) == (235, 232, 142, 64, 0) and m.opt.timestep == 0.00025,
        "Unexpected court",
    )
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    court = Space(m)
    a, b, ball = court.a, court.b, court.ball
    require(np.all(m.geom_contype[np.r_[a, ball], None] & m.geom_conaffinity[b]), "Inactive interaction")
    flags = np.zeros(m.ngeom, dtype=int)
    flags[a] = 1
    flags[b] = 2
    flags[ball] = 3
    q = np.empty((len(ta), m.nq))
    v = np.empty((len(ta), m.nv))
    q[0] = d.qpos
    v[0] = d.qvel
    pairs = []
    heights = []
    min_sep = [(0.25, 0, "", ""), (0.25, 0, "", "")]
    hand = m.body(DEFENDER + "left_hand_C_MC").id
    close = np.zeros((len(u) * 8, 2))
    peak_force = np.zeros(m.nu)
    # mj_step leaves the current step's contact poses and forces available
    # alongside the integrated next state when using implicitfast.
    for i, cmd in enumerate(u):
        d.ctrl[:] = cmd
        for j in range(8):
            k = i * 8 + j
            mj.mj_step(m, d)
            h = d.contact.geom
            if len(h):
                mask = flags[h]
                cross = (mask == 2).any(1) & ((mask == 1) | (mask == 3)).any(1)
                for g, l in h[cross]:
                    pairs.append((k, m.geom(g).name, m.geom(l).name))
            np.maximum(peak_force, abs(d.actuator_force), out=peak_force)
            if not j:
                heights.append(d.xpos[hand].copy())
            for s, (value, g, l) in enumerate(court.nearest(d, 0.25)):
                close[k, s] = value
                if value < min_sep[s][0]:
                    min_sep[s] = (value, k, m.geom(g).name, m.geom(l).name)
        q[i + 1] = d.qpos
        v[i + 1] = d.qvel
        if i % 1000 == 999:
            print(
                "Paired",
                i + 1,
                "of",
                len(u),
                "commands",
                round(time.monotonic() - t, 2),
                "s",
                min_sep,
                flush=True,
            )
    require(
        np.isfinite(q).all() and np.isfinite(v).all() and abs(d.time - ta[-1]) < 1e-9, "Integration reset"
    )
    qerr = abs(q - np.c_[qa, qb])
    verr = abs(v - np.c_[va, vb])
    hand_xyz = np.asarray(heights)
    sample = out / "trajectory.npz"
    np.savez_compressed(
        sample,
        time_s=ta,
        qpos=q,
        qvel=v,
        targets_rad=u,
        joints=np.array([m.actuator(i).name for i in range(m.nu)]),
        left_hand_m=hand_xyz,
        clearance_capped_m=close,
    )
    peak = int(np.argmax(hand_xyz[:, 2]))
    return dict(
        engine="MuJoCo native " + mj.__version__,
        scene_sha256=sha256(xml.encode()).hexdigest(),
        targets_sha256=sha256(np.asarray(u, dtype="<f8").tobytes()).hexdigest(),
        samples_sha256=sha256(sample.read_bytes()).hexdigest(),
        columns=m.nu,
        controls=len(u),
        steps=len(u) * 8,
        dt_s=m.opt.timestep,
        opposing_contacts=len(pairs),
        first_contacts=pairs[:10],
        closest=[
            dict(pair=label, at_s=k * 0.00025, gap_m=value, first=g, second=l)
            for label, (value, k, g, l) in zip(("players", "ball and defender"), min_sep)
        ],
        hand_max_m=hand_xyz[peak, 2],
        hand_max_s=ta[peak],
        max_actuator_fraction=float(np.max(peak_force / m.actuator_forcerange[:, 1])),
        shooter_max_qpos_delta=qerr[:, :157].max(),
        guard_max_qpos_delta=qerr[:, 157:].max(),
        shooter_max_qvel_delta=verr[:, :155].max(),
        guard_max_qvel_delta=verr[:, 155:].max(),
        ball_centre_max_delta_m=np.linalg.norm(q[:, 150:153] - qa[:, 150:153], axis=1).max(),
        elapsed_s=time.monotonic() - t,
    )
