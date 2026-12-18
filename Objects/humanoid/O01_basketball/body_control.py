"""Delayed state feedback on 15 leg and waist actuators during landing recovery."""

import numpy as np
from scipy.spatial.transform import Rotation


def features(y, y0):
    e = y - y0
    q = Rotation.from_quat(y[[4, 5, 6, 3]])
    ref = Rotation.from_quat(y0[[4, 5, 6, 3]])
    return np.concatenate([e[:3], (ref.inv() * q).as_rotvec(), e[7:]])


def schedule(first, period, stop, lag):
    return [
        dict(
            request=at - 3,
            at=at,
            end=at + period,
            frames=[at - lag],
            groups=["left_leg", "right_leg", "waist"],
            sensor="body",
        )
        for at in range(first, stop, period)
    ]


class Stabilizer:
    def __init__(self, plan, base, reference, feedback, limits, settings):
        self.p = settings
        self.plan = plan[:, :15]
        self.ranges = limits.T
        self.reference = reference
        self.gains = feedback
        self.windows = schedule(base["first"], base["period"], base["stop"], base["lag"])
        self.previous = np.zeros(15)
        self.reports = []
        v = np.minimum((np.arange(base["period"]) + 1.0) / base["fade"], 1.0)
        self.fraction = (v * v * (3.0 - 2.0 * v))[:, None]
        assert len(feedback) == len(self.windows) == len(reference) - 1

    def __call__(self, at, observation):
        j = len(self.reports)
        w = self.windows[j]
        if at != w["at"]:
            raise ValueError("Wrong recovery instant")
        y = np.asarray(observation, dtype=float).copy()
        if y.shape != (1, 43) or not np.isfinite(y).all() or abs(np.linalg.norm(y[0, 3:7]) - 1) > 1.0e-6:
            raise ValueError("Expected a pelvis and 15 joint samples")
        err = features(y[0], self.reference[j])
        value = self.gains[j] @ np.r_[err, self.previous]
        yref = self.plan[at : w["end"]]
        if j == len(self.windows) - 1 or at < self.p.get("enable", 0):
            end = np.zeros(15)
        else:
            proposal = value * self.p.get("gain", 1.0)
            mag = np.max(abs(proposal))
            cap = self.p.get("cap", 0.018)
            target = proposal * min(1.0, cap / max(mag, 1.0e-12))
            increment = self.p.get("increment", 0.009)
            end = self.previous + np.clip(target - self.previous, -increment, increment)
        shaped = self.previous + self.fraction * (end - self.previous)
        out = np.clip(yref + shaped, *self.ranges)
        # Use only the last issued target and the known nominal reference.
        # At the end of the block the next reference must still be reachable.
        last = self.plan[at - 1] + self.previous
        goal = self.plan[w["end"]]
        step = 0.01990
        for i, x in enumerate(out):
            remain = (len(out) - i) * step
            lo = np.maximum(last - step, goal - remain)
            hi = np.minimum(last + step, goal + remain)
            if np.any(lo > hi + 1.0e-12):
                raise ValueError("Infeasible stance rate envelope")
            out[i] = last = np.clip(x, lo, hi)
        self.previous = out[-1] - yref[-1]
        self.reports.append(
            dict(
                at=at,
                position_m=float(np.linalg.norm(err[:3])),
                orientation_rad=float(np.linalg.norm(err[3:6])),
                velocity_m_s=float(np.linalg.norm(err[21:24])),
                peak_correction_rad=float(abs(out - yref).max()),
            )
        )
        return out
