"""Model-based dribble control with delayed ball poses.

The private predictor starts from the nominal home, never from the perturbed
scene. Past measured ball poses and the controller's own commands are the only
run-time inputs. Only the seven right-arm angles leave this controller.
"""

import time
import mujoco as mj
import numpy as np
from mujoco.rollout import rollout
from scipy.spatial.transform import Rotation
from pose_control import basis, project

ARM = slice(43, 50)
DT = 0.002


def turn(q):
    return Rotation.from_quat(q[..., [-3, -2, -1, -4]])


def observe(q, v):
    w = turn(q).apply(v[-3:])
    return np.r_[q[-7:-4], v[-6:-3], w, q[:29], q[50:57], v[:28], v[49:56]]


def update_estimate(d, history, measured):
    # Last few adjacent poses give residual translational and angular rates.
    # Gravity and the nominal aerodynamic drift are common to both estimates.
    y = measured[-4:]
    z = history[-4:]
    change = y[:, :3] - z[:, :3]
    delta_v = np.array([-0.3, -0.1, 0.1, 0.3]) @ change / DT
    diff = turn(y) * turn(z).inv()
    correction = np.array([-0.3, -0.1, 0.1, 0.3]) @ diff.as_rotvec() / DT
    observed_w = turn(z[-1]).apply(d.qvel[-3:]) + correction
    residual = float(np.linalg.norm(change[-1]))
    # Belief update in a private predictor. No handle to the plant is held.
    d.qpos[-7:] = y[-1]
    d.qvel[-6:-3] += delta_v
    d.qvel[-3:] = turn(y[-1]).inv().apply(observed_w)
    return residual


def weight(p):
    W = np.eye(80)
    W[:3, 3:6] = p.get("flight", 0.16) * np.eye(3)
    W[3:6] *= p.get("v", 0.14)
    W[6:9] *= p.get("w", 0.004)
    W[9:12] *= p.get("root", 0.45)
    W[12:16] *= p.get("orient", 0.18)
    W[16:31] *= p.get("legs", 0.033)
    W[31:45] *= p.get("arms", 0.009)
    W[45:51] *= p.get("twist", 0.008)
    W[51:73] *= p.get("rates", 0.001)
    W[73:] *= p.get("arm_rate", 0.0002)
    return W


def filters(model, p):
    w = weight(p)
    B = np.asarray(model["pulse"])
    D = w @ B
    reg = p.get("reg", 0.004)
    K = np.linalg.solve(D.T @ D + reg**2 * np.eye(B.shape[1]), D.T)
    return w, K


def check_schedule(rows):
    if len(rows) != 9:
        raise ValueError("Expected nine dribble windows")
    end = 0
    for r in rows:
        start = r["start"]
        knots = r["knots"]
        if (
            r["frames"] != list(range(start - 8, start - 4))
            or end > start - 8
            or not (start < min(knots) <= max(knots) < r["end"] - 1 < r["forecast_end"] < 2300)
            or knots != sorted(set(knots))
            or len(knots) not in (5, 6)
            or np.shape(r["pulse"]) != (80, 7 * len(knots))
            or np.shape(r["goal"]) != (80,)
            or np.shape(r["bounds"]) != (2, 7)
            or not all(np.isfinite(r[k]).all() for k in ("goal", "pulse", "bounds"))
        ):
            raise ValueError("Unusable local model or measurement window")
        end = r["end"]


class Predictor:
    def __init__(self, nominal_model, targets, recipe):
        self.m = m = nominal_model
        if (m.nu, m.nq, m.nv, m.opt.timestep) != (71, 157, 155, DT / 8) or targets.shape != (4450, 71):
            raise ValueError("Expected a moving G1 + W02 O01.drive model and plan")
        self.d = d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, 0)
        mj.mj_forward(m, d)
        self.u = targets.copy()
        self.scratch = mj.MjData(m)
        self.index = self.tick = 0
        self.rows = recipe["strokes"]
        self.settings = recipe["settings"]
        self.report = []
        self.transforms = []
        self.windows = []
        check_schedule(self.rows)
        for r in self.rows:
            self.transforms.append(filters(r, self.settings))
            self.windows.append(
                dict(
                    at=r["start"],
                    request=r["start"] - 3,
                    frames=r["frames"],
                    end=r["end"],
                    group="right_arm",
                )
            )

    def predict(self, at, measured, r):
        m, d = self.m, self.d
        frames = r["frames"]
        if at != r["start"] or self.tick > frames[0]:
            raise ValueError("Observation requested out of order")
        clip = np.empty((4, 7))
        residual = None
        for k in range(self.tick, at):
            if frames[-4] <= k <= frames[-1]:
                clip[k - frames[-4]] = d.qpos[-7:]
            if k == frames[-1]:
                residual = update_estimate(d, clip, measured)
                mj.mj_forward(m, d)
            d.ctrl[:] = self.u[k]
            mj.mj_step(m, d, nstep=8)
            mj.mj_forward(m, d)
        self.tick = at
        return residual

    def __call__(self, at, xyz_q):
        if self.index >= len(self.rows):
            raise ValueError("No remaining windows")
        clock = time.monotonic()
        r = self.rows[self.index]
        c = self.settings
        p = np.asarray(xyz_q, dtype=float)
        if (
            p.shape != (4, 7)
            or not np.isfinite(p).all()
            or not np.allclose(np.linalg.norm(p[:, 3:], axis=1), 1.0, rtol=0, atol=1.0e-6)
        ):
            raise ValueError("Expected four finite ball poses with wxyz unit quaternions")
        residual = self.predict(at, p, r)
        d = self.d
        b, e = r["end"], r["forecast_end"]
        plan = self.u[at:e].copy()
        ref = plan[: b - at, ARM].copy()
        start = np.r_[d.time, d.qpos, d.qvel]
        warm = d.qacc_warmstart.copy()
        curve = basis(at, b, r["knots"])
        weights, K = self.transforms[self.index]
        goal = np.asarray(r["goal"])
        prior = np.zeros(K.shape[0])
        winner = ref
        cost0 = np.inf
        stages = []
        for attempt in range(c.get("iterations", 3) + 1):
            if attempt:
                delta = curve @ prior.reshape(-1, 7)
                plan[: b - at, ARM] = project(ref, delta, *np.asarray(r["bounds"]), 0.01932)
            x, _ = rollout(self.m, self.scratch, start, np.repeat(plan, 8, 0), initial_warmstart=warm)
            output = x[0, -1]
            error = observe(output[1:158], output[158:]) - goal
            ebar = weights @ error
            cost = float(np.linalg.norm(ebar))
            if not np.isfinite(cost):
                raise ValueError("Nonfinite forecast")
            stages.append(
                dict(
                    cost=cost,
                    position_m=float(np.linalg.norm(error[:3])),
                    velocity_m_s=float(np.linalg.norm(error[3:6])),
                    spin_rad_s=float(np.linalg.norm(error[6:9])),
                )
            )
            if cost < cost0:
                winner = plan[: b - at, ARM].copy()
                cost0 = cost
                best = attempt
            if cost < 1e-9:
                break
            correction = K @ ebar
            next_try = prior - c.get("gain", 1.0) * correction
            cap = c.get("cap", 0.03)
            prior = next_try * min(1, cap / max(np.max(abs(next_try)), 1e-15))
        self.u[at:b, ARM] = winner
        self.index += 1
        self.report.append(
            dict(
                window=self.index,
                at=at,
                peak_correction_rad=float(abs(winner - ref).max()),
                innovation_m=residual,
                selected=best,
                forecast=stages,
                elapsed_s=time.monotonic() - clock,
            )
        )
        return winner
