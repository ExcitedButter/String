"""A physical short-horizon shot selector and a delayed stance controller.
The only online inputs are scheduled pose packets. Forecasts use a private,
nominal G1 model with the controller's own issued targets.
"""

import time
import numpy as np
from mujoco.rollout import rollout
from scipy.ndimage import gaussian_filter1d
from drive_predictor import ARM, observe
from pose_control import basis, project
from shot_flight import Flight
from body_control import Stabilizer
import contact_choice
import lift_control


def curve(row):
    return basis(row["start"], row["end"], row["knots"]) @ np.asarray(row["values"])


def shifted(plan, bounds, delta):
    return project(plan, delta, *bounds, 0.01978)


def advise(landing, speed, bank):
    dx, dy, near, far, _ = landing.T
    gap = np.minimum(near, far)
    return (
        ((dx - 0.018) / 0.016) ** 2
        + (dy / 0.05) ** 2
        + (np.maximum(0, speed - 9.86) / 0.095) ** 2
        + (np.maximum(0, 0.014 - gap) / 0.011) ** 2
        + (0.02 * np.sum(bank**2, axis=1))
        + 100 * (speed > 9.95)
    )


def arm_window(a, b):
    return dict(
        at=a, request=a - 3, end=b, frames=list(range(a - 8, a - 4)), sensor="ball", groups=["right_arm"]
    )


def follow_through(u, m, parameters):
    """Blend a filtered recovery into the seven arm commands after release."""
    a, b = parameters["start"], parameters["end"]
    if not 3450 <= a < b - 32 <= 3630:
        raise ValueError("Unexpected follow-through interval")
    t = np.arange(b - a)

    def smooth(s):
        s = np.clip(s, 0.0, 1.0)
        return s * s * (3.0 - 2.0 * s)

    sample = u[a:b, ARM].copy()
    smoothed = gaussian_filter1d(sample, parameters["sigma"], axis=0, mode="nearest")
    fraction = smooth(t / 16.0) * smooth((b - a - 1 - t) / 16.0)
    u[a:b, ARM] = project(
        sample, fraction[:, None] * (smoothed - sample), *m.actuator_ctrlrange[ARM].T, 0.01960
    )


class Coach:
    def __init__(self, pred, scene, params, feedback):
        self.cfg = params
        self.pred = pred
        self.bounds = pred.m.actuator_ctrlrange[ARM].T
        rows = params["curves"]
        self.flight = Flight(scene)
        self.bank = np.asarray(params["candidates"])
        lift = rows["lift"]
        if (lift["start"], lift["end"]) != (3230, 3374):
            raise ValueError("Wrong lift interval")
        original = pred.u[3230:3374, ARM].copy()
        pred.u[3230:3374, ARM] = shifted(original, self.bounds, curve(lift))
        self.adjustments = []
        for key in ("closing", "range", "wrist"):
            c = rows[key]
            if c["start"] != 3317 or c["end"] != 3374:
                raise ValueError("Out-of-window shot correction")
            self.adjustments.append(curve(c))
        self.pads = contact_choice.variants(pred.u, pred.m, params["cushioning"])
        pred.u[3428:3510, :15] = self.pads[0]
        pred.u[3510:, :15] = feedback["recovery"]
        follow_through(pred.u, pred.m, params["follow_through"])
        self.plan = pred.u.copy()
        self.stance = Stabilizer(
            pred.u,
            params["timing"],
            feedback["reference"],
            feedback["gains"],
            feedback["limits"],
            params["stabilizer"],
        )
        self.windows = [arm_window(w["at"], w["end"]) for w in pred.windows]
        self.windows.append(arm_window(lift_control.A, lift_control.B))
        self.windows.append(arm_window(3317, 3374))
        self.windows.append(contact_choice.window())
        self.windows.extend(self.stance.windows)
        self.report = []

    def choose(self, w, pose):
        clock = time.monotonic()
        p = self.pred
        at, b = w["at"], w["end"]
        if (
            pose.shape != (4, 7)
            or not np.isfinite(pose).all()
            or not np.allclose(np.linalg.norm(pose[:, 3:], axis=1), 1.0, rtol=0, atol=1e-6)
        ):
            raise ValueError("Expected four valid ball poses")
        innovation = p.predict(at, pose, dict(start=at, frames=w["frames"]))
        d = p.d
        start = np.r_[d.time, d.qpos, d.qvel]
        refs = p.u[at : self.cfg["forecast_end"]]
        targets = np.tile(refs, (len(self.bank), 1, 1))
        for weights, cmd in zip(self.bank, targets, strict=True):
            for scale, change in zip(weights, self.adjustments, strict=True):
                if scale != 0:
                    cmd[: b - at, ARM] = shifted(cmd[: b - at, ARM], self.bounds, scale * change)
        states, _ = rollout(
            p.m,
            p.scratch,
            np.tile(start, (len(targets), 1)),
            np.repeat(targets, 8, axis=1),
            initial_warmstart=d.qacc_warmstart.copy(),
        )
        speed = abs(states[:, :, 158 + 49 : 158 + 56]).max((1, 2))
        ball = np.stack([observe(x[1:158], x[158:])[:9] for x in states[:, -1]])
        landing = self.flight(ball)
        costs = advise(landing, speed, self.bank)
        if not np.isfinite(costs).all():
            raise ValueError("Invalid shot forecast")
        k = int(np.argmin(costs))
        result = targets[k, : b - at, ARM].copy()
        peak = abs(result - refs[: b - at, ARM]).max()
        forecast = [
            dict(
                weights=a.tolist(),
                offset_m=l[:2].tolist(),
                gap_m=l[2:4].tolist(),
                flight_s=float(l[4]),
                speed_rad_s=float(v),
                cost=float(c),
            )
            for a, l, v, c in zip(self.bank, landing, speed, costs, strict=True)
        ]
        self.report.append(
            dict(
                at=at,
                window=11,
                peak_correction_rad=float(peak),
                innovation_m=innovation,
                selected=k,
                forecast=forecast,
                elapsed_s=time.monotonic() - clock,
            )
        )
        p.u[at:b, ARM] = result
        return result

    def __call__(self, at, observation):
        i = len(self.report)
        if i >= len(self.windows) or at != self.windows[i]["at"]:
            raise ValueError("Unexpected decision instant")
        if i < 9:
            result = self.pred(at, observation)
            self.report.append(self.pred.report[-1])
            return result
        if i == 9:
            result, record = lift_control.choose(self.pred, self.cfg["lift_candidates"], observation)
            self.report.append(record)
            return result
        if i == 10:
            return self.choose(self.windows[i], np.asarray(observation))
        if i == 11:
            result, record = contact_choice.choose(
                self.pred, self.stance.reference[0], self.pads, observation
            )
            self.report.append(record)
            return result
        result = self.stance(at, observation)
        self.report.append(dict(window=i + 1, **self.stance.reports[-1]))
        return result
