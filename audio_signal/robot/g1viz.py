"""The robot body of the audio scenes' renders: a Unitree G1 with the repository's Sharpa Wave hands (g1_sharpa/g1_sharpa.urdf,
assembled by build_g1_sharpa.py), standing on the floor, posed by inverse kinematics over its waist and arm joints (the
solver's own IK machinery, tool/ik/yam_kin.py, lifted to the whole robot) so that a hand holds a scene's object.

A hold is a real wrap, computed against the object's geometry: the palm is laid on one face of the object, then every finger
closes joint by joint (knuckle, middle, tip) and each joint stops where the links beyond it first touch the object. The hand
then rides rigidly with the object's simulated or scripted pose.

The robot is drawn, not simulated: it is not a collider in the solver, so the simulated objects and the sound do not depend on
it. Units are metres, z up; the robot stands at `base` (the point of the floor under its pelvis) facing `yaw` (90 = +y).

    g1 = G1(base=(0, -0.25, 0))                       # after CUDA_VISIBLE_DEVICES / EGL_DEVICE are set
    grip = g1.plan_grasp("right", Box(c, R, half), palm_face=(1, 0, 0), fingers=(0, 1, 0))
    g1.hold("right", grip, c_t, R_t, waist=False); g1.apply()   # every frame; waist=False keeps the head where the grasp put it
    sv = SceneView(960, 540, g1); im = sv.frame(t, (pos, target, fov), [(name, V, F, colour), ...])"""
import io, os, sys
import xml.etree.ElementTree as ET
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = os.path.normpath(f"{HERE}/../../String_World_Solver/FEM")
sys.path[:0] = [f"{FEM}/tool/render", f"{FEM}/tool/ik"]
from yam_kin import ArmKin, Point, Axis, Above, Posture, _xform, _inv           # noqa: E402

URDF = f"{HERE}/g1_sharpa/g1_sharpa.urdf"
FINGERS = ("index", "middle", "ring", "pinky")
PALM_FWD, PALM_OUT = 0.085, 0.022                                              # palm centre from the hand_wrist origin: along the fingers, out of the palm (m)
BODY_COL, DARK_COL, HAND_COL, PAD_COL = (0.80, 0.82, 0.85), (0.13, 0.14, 0.16), (0.90, 0.90, 0.88), (0.18, 0.19, 0.21)


class Box:
    """An oriented box: centre c, rotation R (columns = its axes in the world), half sizes."""
    def __init__(self, c, R, half): self.c = np.asarray(c, float); self.R = np.asarray(R, float); self.half = np.asarray(half, float)

    def inside(self, P, tol=0.0): return (np.abs((P - self.c) @ self.R) < self.half - tol).all(1)

    def depth(self, P):
        """How far the deepest of the points is inside the box (m); negative: all outside."""
        return float((self.half - np.abs((P - self.c) @ self.R)).min(1).max())


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    F = np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]]); return V, F


def _urdf_xml():
    """The URDF with <collision> removed (nothing collides with the drawn robot) and mesh paths made absolute."""
    tree = ET.parse(URDF); base = os.path.dirname(URDF)
    for link in tree.getroot().iter("link"):
        for el in link.findall("collision"): link.remove(el)
        for m in link.iter("mesh"): m.set("filename", os.path.normpath(os.path.join(base, m.get("filename"))))
    buf = io.BytesIO(); tree.write(buf, encoding="utf-8", xml_declaration=True); return buf.getvalue().decode("utf-8")


class Kin(ArmKin):
    """yam_kin.ArmKin's forward kinematics, Jacobians and bounded least-squares IK, over every joint of the robot."""
    def __init__(self, model):
        m = model; labels = [str(l).rsplit("/", 1)[-1] for l in m.body_label]; parent = m.joint_parent.numpy(); child = m.joint_child.numpy(); jtype = m.joint_type.numpy()
        qstart = m.joint_q_start.numpy(); qdstart = m.joint_qd_start.numpy(); axis = m.joint_axis.numpy(); Xp = m.joint_X_p.numpy(); Xc = m.joint_X_c.numpy()
        jl = [str(l).rsplit("/", 1)[-1] for l in m.joint_label]; self.q0 = 0; self.n_q = int(m.joint_coord_count); bodies, joints, names = {}, [], [""] * self.n_q
        for j in range(m.joint_count):
            is_rev = int(qstart[j + 1] if j + 1 < m.joint_count else self.n_q) - int(qstart[j]) == 1
            b = len(bodies); bodies[int(child[j])] = b
            joints.append(dict(parent=bodies.get(int(parent[j]), -1), child=b, Tp=_xform(Xp[j]), Tci=_inv(_xform(Xc[j])), qi=int(qstart[j]) if is_rev else -1,
                               axis=axis[int(qdstart[j])].astype(float) if is_rev else None))
            if is_rev: names[int(qstart[j])] = jl[j]
        self.joints = joints; self.global_body = {v: k for k, v in bodies.items()}; self.names = [None] * len(bodies)
        for gb, b in bodies.items(): self.names[b] = labels[gb]
        self.index = {n: i for i, n in enumerate(self.names)}; self.n_body = len(bodies); self.chain = [[] for _ in range(self.n_body)]
        for jd in joints:
            up = list(self.chain[jd["parent"]]) if jd["parent"] >= 0 else []
            if jd["qi"] >= 0: up.append(jd["qi"])
            self.chain[jd["child"]] = up
        self.moves = np.zeros((self.n_body, self.n_q), dtype=bool)
        for b, ch in enumerate(self.chain): self.moves[b, ch] = True
        self.lo = m.joint_limit_lower.numpy()[: self.n_q].astype(float); self.hi = m.joint_limit_upper.numpy()[: self.n_q].astype(float)
        self.joint_names = names; self.jidx = {n: i for i, n in enumerate(names)}

    def ids(self, *names): return [self.jidx[n] for n in names]

    def hand_axes(self, side):
        """hand_wrist-local unit axes of the open hand: wrist -> fingertips, out of the palm, pinky -> index (measured)."""
        q = self.home(); fk = self.fk(q); Rw = fk.R[self.b(f"{side}_hand_wrist")]
        f = Rw.T @ (fk.p[self.b(f"{side}_middle_fingertip")] - fk.p[self.b(f"{side}_middle_PP")]); f /= np.linalg.norm(f)
        q2 = q.copy(); q2[self.jidx[f"{side}_middle_MCP_FE"]] = 0.4
        n = Rw.T @ (self.fk(q2).p[self.b(f"{side}_middle_fingertip")] - fk.p[self.b(f"{side}_middle_fingertip")]); n -= f * (n @ f); n /= np.linalg.norm(n)
        lat = Rw.T @ (fk.p[self.b(f"{side}_index_PP")] - fk.p[self.b(f"{side}_pinky_PP")]); lat -= f * (lat @ f) + n * (lat @ n); lat /= np.linalg.norm(lat)
        return dict(fingers=f, palm=n, thumb=lat)


class G1:
    def __init__(self, base=(0.0, 0.0, 0.0), yaw_deg=90.0, device="cuda:0", knee_bend=0.0):
        import warp as wp, newton
        self.wp, self.newton, self.device = wp, newton, device
        b = newton.ModelBuilder(); b.add_urdf(_urdf_xml(), floating=False, enable_self_collisions=False, collapse_fixed_joints=False, joint_ordering="dfs")
        self.model = b.finalize(device=device); self.state = self.model.state(); self.kin = Kin(self.model); k = self.kin
        m = self.model; col = m.shape_color.numpy(); lab = [str(l).rsplit("/", 1)[-1] for l in m.body_label]; sb = m.shape_body.numpy()
        for i, bd in enumerate(sb):                                            # a plain palette: light shells, dark joints and pads
            n = lab[bd] if bd >= 0 else ""
            hand = any(t in n for t in ("thumb", "index", "middle", "ring", "pinky", "hand_"))
            col[i] = PAD_COL if ("elastomer" in n or "fingertip" in n or "flange" in n) else HAND_COL if hand else DARK_COL if any(
                t in n for t in ("hip_pitch", "hip_roll", "knee", "ankle", "shoulder_pitch", "shoulder_roll", "elbow", "wrist", "waist", "head", "logo")) else BODY_COL
        m.shape_color.assign(col)
        # mesh vertices of every link in its own frame (for the wrap and for clearances)
        st = m.shape_transform.numpy(); gl = {gb: b_ for b_, gb in k.global_body.items()}; self.verts = {}
        for i, src in enumerate(m.shape_source):
            if src is None or not hasattr(src, "vertices") or int(sb[i]) not in gl: continue
            T = _xform(st[i]); sc = m.shape_scale.numpy()[i]; v = (np.asarray(src.vertices, float) * sc) @ T[:3, :3].T + T[:3, 3]; b_ = gl[int(sb[i])]
            self.verts[b_] = v if b_ not in self.verts else np.vstack([self.verts[b_], v])
        self.ax = {s: k.hand_axes(s) for s in ("left", "right")}
        self.ARM = {s: k.ids(*[f"{s}_{j}_joint" for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]) for s in ("left", "right")}
        self.WAIST = k.ids("waist_pitch_joint")                              # the torso may lean forward; it does not twist or tilt, so the ears keep facing the scene's +y
        self.HAND = {s: [i for i, n in enumerate(k.joint_names) if n.startswith(f"{s}_") and any(t in n for t in ("thumb", "index", "middle", "ring", "pinky"))] for s in ("left", "right")}
        # standing pose: a slight squat keeps the legs natural; arms hang a little away from the hips, elbows bent
        q = k.home()
        if knee_bend:
            for s in ("left", "right"): q[k.jidx[f"{s}_hip_pitch_joint"]] = -knee_bend / 2; q[k.jidx[f"{s}_knee_joint"]] = knee_bend; q[k.jidx[f"{s}_ankle_pitch_joint"]] = -knee_bend / 2
        for s, sg in (("left", 1.0), ("right", -1.0)):
            q[k.jidx[f"{s}_shoulder_roll_joint"]] = sg * 0.22; q[k.jidx[f"{s}_shoulder_pitch_joint"]] = 0.15; q[k.jidx[f"{s}_elbow_joint"]] = 0.75
            for f in FINGERS: q[k.jidx[f"{s}_{f}_MCP_FE"]] = 0.35; q[k.jidx[f"{s}_{f}_PIP"]] = 0.45; q[k.jidx[f"{s}_{f}_DIP"]] = 0.3
            q[k.jidx[f"{s}_thumb_CMC_FE"]] = 0.5
        self.q = k.clip(q); self.q_rest = self.q.copy()
        # place the model: pelvis over `base`, feet on the floor, facing yaw
        self.T0 = np.eye(4); fk = k.fk(self.q); zmin = min((self.verts[b_] @ fk.R[b_].T + fk.p[b_])[:, 2].min() for b_ in self.verts if "ankle_roll" in k.names[b_])
        c, s_ = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg)); T = np.eye(4); T[:3, :3] = [[c, -s_, 0], [s_, c, 0], [0, 0, 1]]; T[:3, 3] = [base[0], base[1], base[2] - zmin]
        self._zmin = zmin; self._roots = [(jd, jd["Tp"].copy()) for jd in k.joints if jd["parent"] < 0]
        for jd in k.joints:
            if jd["parent"] < 0: jd["Tp"] = T @ jd["Tp"]
        self.T = T; self.yaw = np.deg2rad(yaw_deg); self.err = {"left": [], "right": []}; self.apply()

    def place(self, base, yaw_deg):
        """Stand the robot somewhere else: the floor point under its pelvis and the way it faces (90 = +y)."""
        c, s_ = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg)); T = np.eye(4); T[:3, :3] = [[c, -s_, 0], [s_, c, 0], [0, 0, 1]]; T[:3, 3] = [base[0], base[1], base[2] - self._zmin]
        for jd, Tp0 in self._roots: jd["Tp"] = T @ Tp0
        self.T = T; self.yaw = np.deg2rad(yaw_deg)

    def gait(self, phase, amount=1.0):
        """A drawn walking pose (no dynamics): the legs and arms swing with `phase` (rad, one stride per 2 pi); amount 0 = standing."""
        k = self.kin; q = self.q_rest.copy()
        for s, ph in (("left", phase), ("right", phase + np.pi)):
            hip = -0.12 * amount - 0.38 * amount * np.sin(ph); knee = 0.25 * amount + 0.65 * amount * max(0.0, np.sin(ph + 1.0))
            q[k.jidx[f"{s}_hip_pitch_joint"]] = hip; q[k.jidx[f"{s}_knee_joint"]] = knee; q[k.jidx[f"{s}_ankle_pitch_joint"]] = -(hip + knee)
            q[k.jidx[f"{s}_shoulder_pitch_joint"]] = self.q_rest[k.jidx[f"{s}_shoulder_pitch_joint"]] + 0.35 * amount * np.sin(ph)
        self.q = k.clip(q)

    # ------------------------------------------------------------------ geometry
    def link_points(self, fk, names, stride=1):
        return np.vstack([self.verts[b_][::stride] @ fk.R[b_].T + fk.p[b_] for b_ in (self.kin.b(n) for n in names) if b_ in self.verts])

    def point(self, name, local=(0, 0, 0)): fk = self.kin.fk(self.q); return fk.point(self.kin.b(name), local)

    def head(self):
        """The head as it is now posed: the camera (the G1's d435, under the visor) and the point midway between the ears, in the world."""
        fk = self.kin.fk(self.q); t = self.kin.b("torso_link"); return dict(camera=fk.point(self.kin.b("d435_link"), (0, 0, 0)), ears=fk.point(t, (0.005, 0.0, 0.45)))

    def palm_local(self, side, standoff=0.0): a = self.ax[side]; return a["fingers"] * PALM_FWD + a["palm"] * (PALM_OUT + standoff)

    def finger_links(self, side, finger):
        k = self.kin; pre = f"{side}_{finger}_"; return [n for n in k.names if n.startswith(pre)]

    # ------------------------------------------------------------------ IK
    def _solve(self, side, terms, waist=True, multi=0, q_ref=None, w_post=0.03, seed=0):
        k = self.kin; vars_ = self.ARM[side] + (self.WAIST if waist else []); w = np.zeros(k.n_q); w[self.ARM[side]] = w_post; w[self.WAIST] = 6 * w_post
        terms = list(terms) + [Posture(self.q.copy() if q_ref is None else q_ref, w=w)]
        s = k.solve_multi(self.q, vars_, terms, n_starts=multi, seed=seed)[0] if multi else k.solve(self.q, vars_, terms)
        return s

    def hand_terms(self, side, p_wrist, palm_dir, fingers_dir, w_axis=10.0):
        """Targets for the hand_wrist link's origin and the palm's and fingers' directions (1 cm of position error weighs like 0.1 rad)."""
        a = self.ax[side]; n = f"{side}_hand_wrist"
        return [Point(n, (0, 0, 0), tuple(p_wrist), w=100.0), Axis(n, tuple(a["palm"]), tuple(palm_dir), w=w_axis), Axis(n, tuple(a["fingers"]), tuple(fingers_dir), w=w_axis)]

    def reach(self, side, p_palm, palm_dir, fingers_dir, standoff=0.0, multi=0, waist=True, fingers=None):
        """Palm centre at p_palm (m), palm facing palm_dir, fingers along fingers_dir. `fingers`: 0 open .. 1 fist, or None to keep."""
        palm_dir = np.asarray(palm_dir, float) / np.linalg.norm(palm_dir); fd = np.asarray(fingers_dir, float); fd = fd - palm_dir * (fd @ palm_dir); fd /= np.linalg.norm(fd)
        a = self.ax[side]; R = np.stack([fd, palm_dir, np.cross(fd, palm_dir)], 1) @ np.stack([a["fingers"], a["palm"], np.cross(a["fingers"], a["palm"])], 1).T   # hand_wrist rotation
        p_wrist = np.asarray(p_palm, float) - R @ self.palm_local(side, standoff)
        if fingers is not None: self.set_fingers(side, fingers)
        s = self._solve(side, self.hand_terms(side, p_wrist, palm_dir, fd), waist=waist, multi=multi); self.q = s.q; self.err[side].append(s.pos_err); self.last = s; return s

    def set_fingers(self, side, frac):
        k = self.kin
        for f in FINGERS:
            for j, top in (("MCP_FE", 1.35), ("PIP", 1.5), ("DIP", 1.0)): self.q[k.jidx[f"{side}_{f}_{j}"]] = frac * top
        self.q[k.jidx[f"{side}_thumb_CMC_FE"]] = 0.3 + 0.9 * frac; self.q[k.jidx[f"{side}_thumb_MCP_FE"]] = 0.8 * frac; self.q[k.jidx[f"{side}_thumb_IP"]] = 0.9 * frac

    # ------------------------------------------------------------------ holding an object
    def plan_grasp(self, side, obj, palm_face, fingers, gap=0.0015, step=0.02, thumb_oppose=1.25, multi=24, waist=True, palm_shift=(0.0, 0.0)):
        """Lay the palm on the face of `obj` (a Box) whose outward normal is palm_face (world), fingers along `fingers`, then wrap.
        Returns the grip: the hand's joint angles and the hand_wrist pose in the box's frame."""
        k = self.kin; n = np.asarray(palm_face, float); n /= np.linalg.norm(n); fd = np.asarray(fingers, float); fd = fd - n * (fd @ n); fd /= np.linalg.norm(fd)
        ext = float(np.abs(obj.R.T @ n) @ obj.half); lat = np.cross(fd, -n)                                   # the face's distance from the centre along n
        p_face = obj.c + n * ext + fd * palm_shift[0] + lat * palm_shift[1]
        for f in FINGERS:                                                       # open hand, fingers slightly spread, thumb swung to oppose
            for j in ("MCP_FE", "PIP", "DIP"): self.q[k.jidx[f"{side}_{f}_{j}"]] = 0.0
        for j in ("thumb_MCP_FE", "thumb_IP"): self.q[k.jidx[f"{side}_{j}"]] = 0.0
        self.q[k.jidx[f"{side}_thumb_CMC_FE"]] = min(thumb_oppose, k.hi[k.jidx[f"{side}_thumb_CMC_FE"]] - 0.03)
        standoff = gap
        for _ in range(12):                                                     # back the palm off until the palm's own links clear the object
            s = self.reach(side, p_face, -n, fd, standoff=standoff, multi=multi, waist=waist); self.err[side].pop(); multi = 0
            fk = k.fk(self.q); d = obj.depth(self.link_points(fk, [f"{side}_hand_wrist", f"{side}_hand_C_MC", f"{side}_hand_flange"]))
            if d <= 0: break
            standoff += d + 0.0005
        for chain in [[f"{side}_{f}_{j}" for j in ("MCP_FE", "PIP", "DIP")] for f in FINGERS] + [[f"{side}_thumb_{j}" for j in ("MCP_FE", "IP")]]:
            finger = chain[0].split("_")[1]; links = self.finger_links(side, finger)
            for jn in chain:
                ji = k.jidx[jn]; beyond = [l for l in links if k.moves[k.b(l), ji]]; hi = k.hi[ji] - 0.03
                while self.q[ji] + step <= hi:
                    self.q[ji] += step
                    if obj.depth(self.link_points(k.fk(self.q), beyond)) > -gap: self.q[ji] -= step; break
        fk = k.fk(self.q); w = k.b(f"{side}_hand_wrist"); touching = [f for f in FINGERS + ("thumb",) if obj.depth(self.link_points(fk, self.finger_links(side, f))) > -gap - 0.004]
        return dict(side=side, hand_q=self.q[self.HAND[side]].copy(), R_rel=obj.R.T @ fk.R[w], p_rel=obj.R.T @ (fk.p[w] - obj.c), palm_err=s.pos_err, standoff=standoff, touching=touching)

    def hold(self, side, grip, c, R, open_frac=0.0, waist=True, multi=0):
        """Keep the planned grip on the object at centre c, rotation R. open_frac > 0 relaxes the fingers toward open (a loosening grip)."""
        k = self.kin; a = self.ax[side]; Rw = np.asarray(R) @ grip["R_rel"]; pw = np.asarray(c) + np.asarray(R) @ grip["p_rel"]
        self.q[self.HAND[side]] = grip["hand_q"] * (1.0 - open_frac)
        if open_frac: self.q[k.jidx[f"{side}_thumb_CMC_FE"]] = grip["hand_q"][self.HAND[side].index(k.jidx[f"{side}_thumb_CMC_FE"])] * (1.0 - 0.35 * open_frac)
        s = self._solve(side, self.hand_terms(side, pw, Rw @ a["palm"], Rw @ a["fingers"]), waist=waist, multi=multi); self.q = s.q; self.err[side].append(s.pos_err); self.last = s; return s

    def apply(self):
        wp = self.wp; jq = wp.array(self.q.astype(np.float32), dtype=float, device=self.device)
        # the model's own FK, with the base placed like the numpy kinematics
        self.newton.eval_fk(self.model, jq, wp.zeros_like(self.model.joint_qd), self.state); bq = self.state.body_q.numpy(); fk = self.kin.fk(self.q)
        for b_, gb in self.kin.global_body.items():
            bq[gb, :3] = fk.p[b_]; bq[gb, 3:7] = _R_quat(fk.R[b_])
        self.state.body_q.assign(bq)

    def report(self):
        return {s: dict(frames=len(e), worst_hand_error_mm=round(float(max(e)) * 1000, 2) if e else None) for s, e in self.err.items()}


def _R_quat(R):
    t = np.trace(R)
    if t > 0: s = np.sqrt(t + 1.0) * 2; q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]: s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2; q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]: s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2; q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else: s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2; q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    return np.array(q)


def fit_pose(X, X0):
    """Rigid pose of a (nearly rigid) body from its vertices X and their rest positions X0 about the rest centroid: returns c, R with
    X ~ c + (X0 - mean(X0)) R^T."""
    c0 = X0.mean(0); c = X.mean(0); U, _, Vt = np.linalg.svd((X - c).T @ (X0 - c0)); R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt; return c, R


class SceneView:
    """A coloured headless render of a scene in metres, with or without the robot.
        sv = SceneView(960, 540, g1); im = sv.frame(t, (pos, target, fov), [(name, V, F, colour), ...])"""
    def __init__(self, W, H, robot=None, ss=2, shadow=6.0, ground=6.0, ground_z=0.0, bg=(0.04, 0.045, 0.055), ground_col=(0.20, 0.22, 0.25), draw_ground=True, shadows=True):
        import warp as wp, newton
        from newton.viewer import ViewerGL
        from render_triview import look_at, read_frame_gl, disable_distance_fog
        self.wp = wp; self.look_at = look_at; self.read = read_frame_gl; self.robot = robot; self.W, self.H = W, H
        disable_distance_fog(); self.v = ViewerGL(width=W * ss, height=H * ss, headless=True); self.v.set_model(robot.model if robot else newton.ModelBuilder().finalize()); r = self.v.renderer
        r.draw_sky = False; r.sky_upper = r.sky_lower = r.background_color = bg; r.draw_shadows = shadows; r.spotlight_enabled = False
        try: r.shadow_extents = shadow
        except AttributeError: r._shadow_extents = shadow
        self.static = []
        if draw_ground: gv, gf = box([-ground, -ground, ground_z - 0.1], [ground, ground, ground_z]); self.static.append(("ground", gv.astype(np.float32), gf, ground_col))
        if robot: self.v.begin_frame(0.0); self.v.log_state(robot.state); self.v.end_frame()
        self._f = {}

    def add_static(self, name, V, F, col): self.static.append((name, np.asarray(V, np.float32), F, col))

    def frame(self, t, cam, meshes, near=None):
        from PIL import Image
        wp = self.wp; pos, tgt, fov = cam; self.v.set_camera(*self.look_at(list(map(float, pos)), list(map(float, tgt)))); self.v.camera.fov = fov
        if near is not None: self.v.camera.near = near
        self.v.begin_frame(t)
        if self.robot: self.v.log_state(self.robot.state)
        for nm, V, F, col in self.static + list(meshes):
            if nm not in self._f: self._f[nm] = wp.array(np.ascontiguousarray(F, np.int32).flatten(), dtype=wp.int32)
            self.v.log_mesh("/" + nm, wp.array(np.ascontiguousarray(V, np.float32), dtype=wp.vec3), self._f[nm], color=tuple(col), roughness=0.6, backface_culling=False)
        self.v.end_frame(); return Image.fromarray(self.read(self.v)).resize((self.W, self.H), Image.LANCZOS)

    def close(self): self.v.close()
