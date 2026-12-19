"""Compile 71 joint targets per tick from the dribble and jump-shot controllers.

All spline keys, contact fits and rate limits act on the motor command side.
The simulator integrates the pelvis, ball, articulated net and joint motion.
"""

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

from gather import ARMS, digest, planning, roundtrip, smooth
from soft_shot import LEG, START, END, DT, controls, require


def slew(model, u, prior):
    low, high = model.actuator_ctrlrange.T
    x = np.clip(u, low + 1e-6, high - 1e-6)
    for i in range(len(x)):
        p = prior if i == 0 else x[i - 1]
        x[i] = np.clip(x[i], p - 9.93 * DT, p + 9.93 * DT)
    return roundtrip(x)


def planted(model, prior, shot, ik, end=965):
    """Move from the actual gather stance into a crouch under the ball."""
    tick = np.arange(20, end)
    keys = np.r_[tick[::5], tick[-1]]
    legs = np.asarray(ik["legs_rad"])
    arms = np.asarray(ik["arms_rad"])
    require(legs.shape == (len(keys), 12) and arms.shape == (23, 14), "Unexpected IK knots")
    kp = model.actuator_gainprm[:, 0]
    kd = -model.actuator_biasprm[:, 2]
    path = CubicSpline(keys * DT, legs, bc_type="natural")
    position = path(tick * DT)
    offset = ik["damping_fraction"] * kd[:12] / kp[:12] * path(tick * DT, 1)
    x = shot[tick].copy()
    x[:, :12] += gaussian_filter1d(position + offset, ik["smoothing_samples"], axis=0)
    n = 325
    f = smooth(np.arange(n) / n)[:, None]
    x[:n, :15] = (1 - f) * prior[:15] + f * x[:n, :15]
    x[:n, 15:] = (1 - f) * prior[15:] + f * shot[345, 15:]
    curve = CubicSpline(np.linspace(0.0, 1.0, len(arms)), arms)
    phase = smooth(np.arange(n + 1) / n)
    pose = curve(phase)
    vel = np.gradient(pose, DT, axis=0)
    z = phase[:, None]
    bias = (1 - z) * (prior[ARMS] - pose[0]) + z * (shot[345, ARMS] - pose[-1])
    x[:n, ARMS] = (pose + bias + kd[ARMS] / kp[ARMS] * vel)[:-1]
    return slew(model, x, prior)


def align(model, prior, shot, cfg):
    # The gather and take-off IK solutions have different planted foot frames.
    # Correct the two palm targets together, then transfer weight onto the launch stance.
    u = planted(model, prior, shot, cfg["stance"], 770)
    x = planted(model, prior, shot, cfg["ik"])
    t = np.arange(123, 358) * DT
    knots = [t[0], 0.352, 0.461, 0.546, 0.631, t[-1]]
    basis = CubicSpline(knots, np.eye(len(knots))[:, 1:-1], bc_type="clamped")(t)
    arm = cfg["stance"]["approach_rad"]
    y = u[103:338, ARMS]
    updated = planning.rate_project((y + basis @ arm)[None], y, DT * 9.72)[0]
    lo, hi = model.actuator_ctrlrange[ARMS].T
    u[103:338, ARMS] = roundtrip(np.clip(updated, lo + 1e-6, hi - 1e-6))
    f = smooth(((np.arange(len(u)) + 20) * DT - 0.712) / 0.23)
    x[: len(u)] = u + (x[: len(u)] - u) * f[:, None]
    return slew(model, x, prior)


def carry(model, prior, x, cfg):
    shoulder = np.asarray(cfg["left_shoulder"])
    arm = np.asarray(cfg["left_arm"])
    require(shoulder.shape == (120, 3) and arm.shape == (163, 7), "Bad carrying correction")
    a, b = cfg["weights"]
    y = x.copy()
    y[: len(shoulder), 15:18] += a * shoulder
    y[: len(arm), 15:22] += b * arm
    return slew(model, y, prior)


def release(x, names, records):
    """Sparse deltas for contact timing, left-hand clearance, launch and spin."""
    delta = np.zeros_like(x)
    used = np.zeros_like(x, dtype=bool)
    for rec in records:
        j = names.index(rec["joint"])
        d = np.asarray(rec["delta_rad"], dtype=float)
        a = rec["tick"] - 20
        b = a + len(d)
        require(isinstance(a, int) and 423 <= a < b <= 678 and d.ndim == 1, "Bad release range")
        require(not used[a:b, j].any() and np.max(abs(d)) < 0.27, "Unexpected release correction")
        used[a:b, j] = True
        delta[a:b, j] = d
    require(used.sum() == 4786 and np.count_nonzero(delta) == 4786, "Incomplete release fit")
    return roundtrip(x + delta)


def ease(t):
    u = np.clip(t, 0.0, 1.0)
    return u**3 * (10.0 - 15.0 * u + 6.0 * u * u)


def recover(model, x, shot, cfg):
    """Return to the standing target with an independent landing on each foot."""
    phase = np.arange(1, len(shot) - 965 + 1) * DT
    tail = shot[965:] + (1 - ease(phase / 0.57))[:, None] * (x[-1] - shot[964])
    u = shot.copy()
    u[20:965] = x
    u[965:] = roundtrip(tail)
    p = np.asarray(cfg["knots"], dtype=float)
    require(p.shape == (80,) and np.isfinite(p).all(), "Bad landing control knots")
    u[START:END, LEG] = controls(u[START:END, LEG], p[None], cfg["sigma"])[0]
    # Pulse between fixed endpoint cones, preserving the released arm trajectory.
    base = u[START:860]
    low, high = model.actuator_ctrlrange.T
    times = np.arange(START, 860) * DT
    v = base.copy()
    for h, k, r, a, b, c in cfg["hip_knee"]:
        require(1.21 <= a < b < c <= times[-1], "Bad hip pulse")
        pulse = ease((times - a) / (b - a)) * ease((c - times) / (c - b))
        for axis, w in [(0, h), (3, k), (6, r)]:
            v[:, axis] += w * pulse
    for j in [0, 3, 6]:
        limit = max(0.01984, abs(np.diff(base[:, j])).max() + 1e-8)
        raw = np.clip(v[:, j : j + 1], low[j], high[j])
        u[START:860, j] = planning.rate_project(raw[None], base[:, j : j + 1], limit)[0, :, 0]
    u = roundtrip(u)
    a, peak, width = cfg["ankle_pitch"]
    require(peak - width > 1.21 and peak + width < DT * len(u) and width > 0.0, "Bad ankle pulse")
    times = np.arange(len(u)) * DT
    pulse = ease((times - peak + width) / width) * ease((peak + width - times) / width)
    u[:, [4, 10]] += a * pulse[:, None]
    return roundtrip(u)


def compile_drive(model, names, dribble, shot, cfg, hold=False):
    require(
        cfg["version"] == 1
        and (cfg["setup_ticks"], cfg["join_tick"], cfg["shot_begin_tick"]) == (660, 3450, 20),
        "Drive timing differs from the fitted program",
    )
    require(
        dribble.shape[1] == model.nu == len(names) == 71 and shot.shape == (1680, 71), "Incorrect channels"
    )
    require(digest(shot) == cfg["shot_controller_sha256"], "Unknown jump shot")
    require(digest(dribble[:3450]) == cfg["gather_controller_sha256"], "Unknown approach")
    require(digest(dribble[:660]) == cfg["setup_controller_sha256"], "Unknown setup commands")
    prior = dribble[3449]
    plant = align(model, prior, shot, cfg)
    chest = carry(model, prior, plant, cfg["carry"])
    launch = release(chest, names, cfg["release"])
    jump = recover(model, launch, shot, cfg["landing"])
    u = np.vstack([dribble[660:3450], jump[20:]])
    require(
        u.shape == (4450, 71) and digest(u) == cfg["drive_controller_sha256"],
        "Drive command digest changed",
    )
    if hold:
        u = np.vstack([u, np.repeat(u[-1:], 3000, axis=0)])
        require(digest(u) == cfg["hold_controller_sha256"], "Hold command digest changed")
    low, high = model.actuator_ctrlrange.T
    require(np.isfinite(u).all() and np.all(u >= low) and np.all(u <= high), "Illegal joint target")
    require(abs(np.diff(u, axis=0)).max() < 0.020, "Command slew too high")
    return u
