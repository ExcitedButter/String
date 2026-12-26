"""Use a single delayed ball packet to adjust legs, trunk and both arms.

Bounce transport runs only in a private forecast. The published recipe
uses zero receiving weights, retaining those predictions as diagnostics.
"""

import time
from xml.etree import ElementTree as ET
import numpy as np
import mujoco as mj
from mujoco.rollout import rollout
from drive_predictor import Predictor, observe, weight
from pose_control import basis, project


COLUMNS = np.r_[0:22, 43:50]
GROUPS = ["left_leg", "right_leg", "waist", "left_arm", "right_arm"]


def validate_calibration(body, recipe, config):
    if (
        body["command"] != recipe["commands_sha256"]
        or body["scene"] != recipe["model_sha256"]
        or body["axes"] != 22
        or body["eps"] != 1.2e-5
        or len(body["strokes"]) != 9
    ):
        raise ValueError("Incompatible whole-body calibration")
    for row, extra in zip(recipe["strokes"], body["strokes"], strict=True):
        a = row["start"]
        if (
            extra["start"] != a
            or extra["knots"] != [a + 22, a + 48, a + 71]
            or extra["knots"][-1] >= row["end"] - 1
            or np.shape(extra["pulse"]) != (80, 66)
            or not np.isfinite(extra["pulse"]).all()
        ):
            raise ValueError("Mismatched dribble timing or displacement response")
    if (
        not all(type(v) in (int, float) and np.isfinite(v) and v >= 0 for v in config.values())
        or type(config["iterations"]) is not int
        or not 1 <= config["iterations"] <= 8
        or not 0 < config["reg"]
        or not 0 < config["cap"] <= 0.03
        or not all(0 < config[k] <= 1 for k in ("leg_factor", "waist_factor", "arm_factor", "gain"))
    ):
        raise ValueError("Unsafe or incomplete response configuration")


class Bounce:
    def __init__(self, scene):
        src = ET.parse(scene)
        new = ET.Element("mujoco")
        new.append(src.find("option"))
        w = ET.SubElement(new, "worldbody")
        w.append(src.find('worldbody/geom[@name="floor"]'))
        w.append(src.find('worldbody/body[@name="basketball"]'))
        contact = ET.SubElement(new, "contact")
        contact.append(src.find('contact/pair[@geom1="floor"][@geom2="leather"]'))
        self.m = mj.MjModel.from_xml_string(ET.tostring(new, encoding="unicode"))
        self.d = mj.MjData(self.m)
        if self.m.nq != 7 or self.m.nv != 6 or self.m.opt.timestep != 0.00025:
            raise ValueError("Invalid ball flight model")

    def run(self, z, ticks):
        z = np.atleast_2d(z)
        start = np.c_[np.zeros(len(z)), z[:, :3], np.ones(len(z)), np.zeros((len(z), 3)), z[:, 3:9]]
        y, _ = rollout(self.m, self.d, start, nstep=ticks * 8)
        q = y[:, -1, 1:8]
        v = y[:, -1, 8:]
        uv = 2 * np.cross(q[:, 4:], v[:, 3:])
        spin = v[:, 3:] + q[:, 3:4] * uv + np.cross(q[:, 4:], uv)
        return np.c_[q[:, :3], v[:, :3], spin]

    def derivative(self, z, ticks):
        epsilon = np.repeat([1.0e-5, 1.5e-4, 0.0015], 3)
        probes = np.vstack([z, z + np.diag(epsilon), z - np.diag(epsilon)])
        y = self.run(probes, ticks)
        return y[0], ((y[1:10] - y[10:]) / (2 * epsilon[:, None])).T


class Coordinated(Predictor):
    def __init__(self, m, u, recipe, scene, body, config):
        super().__init__(m, u, recipe)
        validate_calibration(body, recipe, config)
        self.config = params = config
        self.floor = Bounce(scene)
        self.shapes = []
        for i, (r, add) in enumerate(zip(self.rows, body["strokes"], strict=True)):
            a, b, e = r["start"], r["end"], r["forecast_end"]
            goal = np.asarray(r["goal"])
            dur = (self.rows[i + 1]["start"] - 5 if i < 8 else 2427) - e
            receive, jac = self.floor.derivative(goal[:9], dur)
            w = weight(params)
            strength = params.get("receive", 0.0) * (params.get("last", 1.0) if i == 8 else 1.0)
            horizon = (
                np.diag(np.repeat([1.0, params.get("velocity", 0.066), params.get("omega", 0.0017)], 3))
                * strength
            )
            legs = params["leg_factor"]
            waist = params["waist_factor"]
            arm = params["arm_factor"]
            scale = np.tile(np.repeat([legs, waist, arm], [12, 3, 7]), 3)
            B = np.column_stack([r["pulse"], np.asarray(add["pulse"]) * scale])
            D = np.concatenate([w @ B, horizon @ jac @ B[:9]])
            reg = params["reg"]
            K = np.linalg.solve(D.T @ D + reg * reg * np.eye(D.shape[1]), D.T)
            if not np.isfinite(K).all():
                raise ValueError("Nonfinite feedback map")
            self.shapes.append(
                (basis(a, b, r["knots"]), basis(a, b, add["knots"]), scale, w, horizon, K, dur, receive)
            )
        self.bounds = m.actuator_ctrlrange[COLUMNS].T

    def __call__(self, at, poses):
        i = self.index
        if i >= 9:
            raise ValueError("No remaining dribbles")
        r = self.rows[i]
        s = time.monotonic()
        p = np.asarray(poses, dtype=float)
        if (
            p.shape != (4, 7)
            or not np.isfinite(p).all()
            or not np.allclose(np.linalg.norm(p[:, 3:], axis=1), 1.0, rtol=0, atol=1e-6)
        ):
            raise ValueError("Expected four delayed ball poses")
        residual = self.predict(at, p, r)
        d = self.d
        c = self.config
        start = np.r_[d.time, d.qpos, d.qvel]
        warm = d.qacc_warmstart.copy()
        A, T, sc, w, horizon, K, span, receive = self.shapes[i]
        n = A.shape[1] * 7
        goal = np.asarray(r["goal"])
        b = r["end"]
        plan = self.u[at : r["forecast_end"]].copy()
        ref = plan[: b - at, COLUMNS].copy()
        prior = np.zeros(K.shape[0])
        stages = []
        best = np.inf
        for iteration in range(c["iterations"] + 1):
            if iteration:
                delta = np.c_[T @ (prior[n:] * sc).reshape(-1, 22), A @ prior[:n].reshape(-1, 7)]
                projected = project(ref, delta, *self.bounds, 0.01932)
                unchanged = ~np.any(delta != 0, axis=0)
                projected[:, unchanged] = ref[:, unchanged]
                plan[: b - at, COLUMNS] = projected
            x, _ = rollout(self.m, self.scratch, start, np.repeat(plan, 8, 0), initial_warmstart=warm)
            measured = observe(x[0, -1, 1:158], x[0, -1, 158:])
            error = measured - goal
            predicted = self.floor.run(measured[:9], span)[0] - receive
            y = np.r_[w @ error, horizon @ predicted]
            cost = float(np.linalg.norm(y))
            if not np.isfinite(cost):
                raise ValueError("Nonfinite dribble forecast")
            stages.append(
                dict(
                    cost=cost,
                    position_m=float(np.linalg.norm(error[:3])),
                    velocity_m_s=float(np.linalg.norm(error[3:6])),
                    spin_rad_s=float(np.linalg.norm(error[6:9])),
                    pelvis_m=float(np.linalg.norm(error[9:12])),
                    next_centre_m=float(np.linalg.norm(predicted[:3])),
                    next_velocity_m_s=float(np.linalg.norm(predicted[3:6])),
                )
            )
            if cost < best:
                best = cost
                chosen = iteration
                result = plan[: b - at, COLUMNS].copy()
            if cost < 1.0e-9:
                break
            next_try = prior - c["gain"] * (K @ y)
            cap = c["cap"]
            prior = next_try * min(1.0, cap / max(np.max(abs(next_try)), 1.0e-15))
        self.u[at:b, COLUMNS] = result
        self.index += 1
        peak = abs(result - ref)
        self.report.append(
            dict(
                at=at,
                window=self.index,
                innovation_m=residual,
                selected=chosen,
                peak_correction_rad=float(peak.max()),
                group_peaks_rad=[float(x.max()) for x in np.split(peak, [6, 12, 15, 22], axis=1)],
                forecast=stages,
                elapsed_s=time.monotonic() - s,
            )
        )
        return result
