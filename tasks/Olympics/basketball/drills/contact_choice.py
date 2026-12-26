"""After release, select foot cushioning from delayed pelvis and joint data.

No ball measurements are requested here. A private nominal simulation of
the issued commands predicts the two foot impacts and the ankle loads.
"""

import time
import numpy as np
import mujoco as mj
from mujoco.rollout import rollout
from drive_checks import audit
from body_control import features
from pose_control import project

FIRST, STOP = 3428, 3510


def window():
    return dict(
        request=FIRST - 3,
        at=FIRST,
        end=STOP,
        frames=[FIRST - 5],
        sensor="body",
        groups=["left_leg", "right_leg", "waist"],
    )


def cushion(pulses):
    x = np.zeros((STOP - FIRST, 15))
    t = np.arange(FIRST, STOP)

    def smooth(z):
        z = np.clip(z, 0.0, 1.0)
        return z * z * (3.0 - 2.0 * z)

    for axis, a, b, c, amplitude in pulses:
        if not (FIRST <= a < b < c < STOP and axis in (4, 5, 10, 11) and abs(amplitude) <= 0.04):
            raise ValueError("Invalid cushioning pulse")
        x[:, axis] += amplitude * smooth((t - a) / (b - a)) * smooth((c - t) / (c - b))
    return x


def variants(plan, m, bank):
    proposals = np.stack([cushion(p) for p in bank])
    sample = plan[FIRST:STOP, :15]
    target = project(sample, proposals, *m.actuator_ctrlrange[:15].T, 0.01978)
    # Preserve all other leg and waist commands exactly.
    keep = [0, 1, 2, 3, 6, 7, 8, 9, 12, 13, 14]
    target[:, :, keep] = sample[:, keep]
    target[:, [0, -1]] = sample[[0, -1]]
    if np.any(abs(np.diff(target, axis=1)) > 0.020):
        raise ValueError("Illegal approach target rate")
    return target


def estimate(p, observation):
    obs = np.asarray(observation, dtype=float)
    if (
        obs.shape != (1, 43)
        or not np.isfinite(obs).all()
        or abs(np.linalg.norm(obs[0, 3:7]) - 1.0) > 1.0e-6
    ):
        raise ValueError("Inconsistent lower-body measurement")
    m, d = p.m, p.d
    last = FIRST - 5
    if p.tick > last:
        raise ValueError("Noncausal prediction")
    for tick in range(p.tick, FIRST):
        if tick == last:
            observed = obs[0]
            innovation = features(observed, np.r_[d.qpos[:22], d.qvel[:21]])
            # Correct only the private, pre-contact forecast.
            d.qpos[:22] = observed[:22]
            d.qvel[:21] = observed[22:]
            mj.mj_forward(m, d)
        d.ctrl[:] = p.u[tick]
        mj.mj_step(m, d, nstep=8)
        mj.mj_forward(m, d)
    p.tick = FIRST
    return np.r_[d.time, d.qpos, d.qvel], float(np.linalg.norm(innovation[:3]))


def loads(m, start, states, targets):
    # The position servo includes torque limits and damping at every substep.
    state = np.vstack([start, states])
    q = state[:, 8:23]
    v = state[:, 164:179]
    tau = (
        m.actuator_gainprm[:15, 0] * (np.repeat(targets, 8, axis=0) - q[:-1])
        + m.actuator_biasprm[:15, 2] * v[:-1]
    )
    tau = np.clip(tau, *m.actuator_forcerange[:15].T)
    peak = []
    for side, axis in [("left", 4), ("right", 10)]:
        k = slice(axis, axis + 2)
        r = audit(
            side,
            q[:, k],
            v[:, k],
            tau[:, k],
            targets[:, k],
            0.00025,
            8,
            m.dof_armature[6 + axis : 8 + axis],
        )
        peak.append(max(r["max_inertia_adjusted_Nm"], r["max_motor_Nm"]))
    return peak


def choose(p, reference, bank, observation):
    begin = time.monotonic()
    start, innovation = estimate(p, observation)
    targets = np.tile(p.u[FIRST:STOP], (len(bank), 1, 1))
    targets[:, :, :15] = bank
    y, _ = rollout(
        p.m,
        p.scratch,
        np.tile(start, (len(bank), 1)),
        np.repeat(targets, 8, axis=1),
        initial_warmstart=p.d.qacc_warmstart.copy(),
    )
    scores = []
    for j, (sample, series) in enumerate(zip(bank, y, strict=True)):
        peak = loads(p.m, start, series, sample)
        last = series[-41]
        err = features(np.r_[last[1:23], last[158:179]], reference)
        # Compare at the first delayed recovery sample. Penalize large load
        # peaks, deviations from the nominal support, and extra pulse size.
        drift = float(np.linalg.norm(err[:3]))
        lean = float(np.linalg.norm(err[3:6]))
        speed = float(np.linalg.norm(err[21:24]))
        spin = float(np.linalg.norm(err[24:27]))
        change = float(np.max(abs(sample - bank[0])))
        pose_cost = (drift / 0.004) ** 2 + (lean / 0.019) ** 2 + (speed / 0.075) ** 2 + (spin / 0.55) ** 2
        force_cost = (max(0.0, max(peak) - 23.65) / 0.78) ** 2 + (max(0.0, max(peak) - 24.65) / 0.12) ** 2
        cost = pose_cost + force_cost + 0.08 * (change / 0.01) ** 2
        scores.append(
            dict(
                ankles_Nm=peak,
                error_m=drift,
                orientation_rad=lean,
                speed_m_s=speed,
                spin_rad_s=spin,
                max_delta_rad=change,
                cost=cost,
            )
        )
    costs = [s["cost"] for s in scores]
    if not np.isfinite(costs).all():
        raise ValueError("Invalid foot contact prediction")
    k = int(np.argmin(costs))
    report = dict(
        at=FIRST,
        window=12,
        selected=k,
        forecast=scores,
        peak_correction_rad=scores[k]["max_delta_rad"],
        innovation_m=innovation,
        elapsed_s=time.monotonic() - begin,
    )
    p.u[FIRST:STOP, :15] = bank[k]
    return bank[k].copy(), report
