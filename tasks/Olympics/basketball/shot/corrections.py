"""Fitted release program for one G1/W02 model. See model_inputs.json for provenance.

Only actuator targets are modified. This file includes the sparse sample edits
supplied with the original shot. The program cannot see executed model state.
"""

import hashlib, json
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from linkage import linkage

TICK = 0.002
G1 = np.r_[0:22, 43:50]
SPEED = json.loads(Path(__file__).with_name("model_inputs.json").read_text())["velocity_limits_rad_s"]


def speed_limits(m):
    return np.asarray([SPEED[m.actuator(i).name] for i in range(m.nu)])


def limit_slew(u, step):
    """Midpoint of the greatest Lipschitz minorant and least majorant."""
    # Form only the envelopes of axes that need smoothing. No modification of states.
    bad = np.any(np.abs(np.diff(u, axis=0)) > step, axis=0)
    if np.any(bad):
        p = u[:, bad]
        offset = np.arange(len(p))[:, None] * step[bad]

        def lower(v):
            left = np.minimum.accumulate(v - offset, axis=0) + offset
            right = np.minimum.accumulate((v + offset)[::-1], axis=0)[::-1] - offset
            return np.minimum(left, right)

        u[:, bad] = 0.5 * (lower(p) - lower(-p))
    return u


def bounds(m, opt):
    lo, hi = m.actuator_ctrlrange.T.copy()
    pad = (hi[G1] - lo[G1]) * opt.get("reserve", 0.05)
    lo[G1] += pad
    hi[G1] -= pad
    rate = 0.90 * speed_limits(m)
    rate[G1] = np.minimum(rate[G1], opt.get("rate", 9.7))
    return lo, hi, rate * TICK


def compose(base, spline, x, lo, hi, step):
    # Lipschitz extension with the end samples constrained to agree exactly.
    u = base + spline @ x
    ramp = np.arange(len(base))[:, None] * step
    np.clip(
        u,
        np.maximum(lo, np.maximum(base[0] - ramp, base[-1] - ramp[::-1])),
        np.minimum(hi, np.minimum(base[0] + ramp, base[-1] + ramp[::-1])),
        out=u,
    )
    if np.any(abs(np.diff(u, axis=1)) > step):
        offset = ramp[None]

        def lower(v):
            a = np.minimum.accumulate(v - offset, axis=1) + offset
            b = np.minimum.accumulate((v + offset)[:, ::-1], axis=1)[:, ::-1] - offset
            return np.minimum(a, b)

        u = 0.5 * (lower(u) - lower(-u))
    return np.clip(u, lo, hi)


def matrix(mode=None):
    if mode not in (None, "hands", "stance", "rolloff", "guidance"):
        raise ValueError("Unsupported shot basis")
    A = np.zeros((30, 71))
    A[:7, 43:50] = np.eye(7)
    A[7:14, 15:22] = np.eye(7)
    A[14:17, 12:15] = np.eye(3)
    if mode == "rolloff":
        # The right arm and all 21 W02 joints can independently shape the
        # rolling release. Last two modes are pitch and elbow on the guide arm.
        A[:28] = 0.0
        A[:28, 43:71] = np.eye(28)
        A[28, 15] = 1.0
        A[29, 18] = 1.0
        return A
    if mode == "guidance":
        # Seven axes in each arm, 17 W02 channels compressed to 16 by
        # coupling two distal fingers. Leave the little finger unchanged.
        A[14:, :] = 0.0
        A[14:, 50:66] = np.eye(16)
        A[29, 66] = 0.63
        return A
    if mode == "stance":
        # Independent hips, knees and ankles during flight and landing.
        A[17:29, 0:12] = np.eye(12)
        return A
    for j, sign in [(0, 1), (6, -1)]:
        A[17, [j, j + 3, j + 4]] = [0.52, -1.0, 0.52]
        A[18, [j, j + 4]] = [0.6, -0.6]
        A[19, [j + 1, j + 5]] = [0.48, -0.48]
        A[20, [j, j + 3, j + 4]] = np.array([0.42, -0.84, 0.42]) * sign
        A[21, j + 2] = 0.36
    for i, j in enumerate((55, 59, 63, 67)):
        A[22 + i, [j, j + 2, j + 3]] = [1.0, 0.51, 0.27]
        A[28, [j - 28, j + 2 - 28, j + 3 - 28]] = [0.75, 0.41, 0.21]
    A[26, 50] = 1.0
    A[27, 51] = 1.0
    A[29, 23] = 0.8
    return A


def basis(spec):
    first, last = spec["start"], spec["end"]
    knots = [first, *spec["times"], last - 1]
    return CubicSpline(knots, np.eye(len(knots))[:, 1:-1], bc_type="clamped")(np.arange(first, last))


def prior(m, u, spec):
    # Generate a new nominal command sequence by filtering and limiting the
    # old commands. The initial free-body state and the ball are unchanged.
    lo, hi, step = bounds(m, spec)
    a, b = spec["start"], spec["end"]
    target = u[a:b].copy()
    if spec.get("timing"):
        # Delays and local time scales of motor programs, independently for
        # the two arms and stance. No ball variable occurs in this operation.
        t = (np.arange(a, b) + 0.5) * TICK
        for group, (delay, scale) in zip((slice(43, 71), slice(15, 43), slice(0, 15)), spec["timing"]):
            centres = np.array([t[0], 0.899, 1.021, 1.145, t[-1]])
            keys = centres.copy()
            keys[1:4] = 1.021 + (centres[1:4] - 1.021) * scale + delay
            if not np.all(np.diff(keys) > 0.0):
                raise ValueError("The time map must be increasing.")
            target[:, group] = CubicSpline(t, target[:, group])(np.interp(t, keys, centres))
    if spec.get("phase_map"):
        # Retiming moves the joint reference only. Each time warp is
        # monotone, blends out before the end of the optimization window,
        # and changes neither initial conditions nor the physics clock.
        t = (np.arange(a, b) + 0.5) * TICK
        for axes, frames, advance in spec["phase_map"]:
            nodes = np.r_[t[0], frames, t[-1]]
            keys = nodes + np.r_[0.0, advance, 0.0]
            if min(np.diff(nodes).min(), np.diff(keys).min()) <= 0.0:
                raise ValueError("Nonmonotone servo phase map.")
            target[:, axes] = CubicSpline(t, target[:, axes])(np.interp(t, nodes, keys))
    spread = spec.get("blur", 0.0)
    if spread:
        target[:, G1] = gaussian_filter1d(target[:, G1], spread, mode="nearest", axis=0)
    np.clip(target, lo, hi, out=target)
    target[0] = u[a]
    target[-1] = u[b - 1]
    if spec.get("endpoints"):
        # Keep continuity with commands just outside the optimized window.
        # Enforce endpoint feasibility before calculating smoothing envelopes.
        ramp = np.arange(len(target))[:, None] * step
        near = np.maximum(target[0] - ramp, target[-1] - ramp[::-1])
        far = np.minimum(target[0] + ramp, target[-1] + ramp[::-1])
        if not (near <= far + 1.0e-12).all():
            raise ValueError("Unreachable shot window endpoints")
        np.clip(target, near, far, out=target)
    limit_slew(target, step)
    np.clip(target, lo, hi, out=target)
    return target, lo, hi, step


def project_pairs(cmd, spec, lo, hi):
    """Restrict paired servo slew in equivalent motor coordinates.

    This projects open-loop *commands*, before any dynamics are run. There is
    no access to a joint or a ball state. The nonlinear ankle map needs both
    an inverse and an independent check on the actual measured velocities.
    """
    if not spec.get("paired_rate"):
        return cmd
    rate = spec["paired_rate"]

    def project(w):
        ramp = np.arange(w.shape[1])[:, None] * (rate * TICK)
        p = w[:, :1]
        q = w[:, -1:]
        w = np.clip(w, np.maximum(p - ramp, q - ramp[::-1]), np.minimum(p + ramp, q + ramp[::-1]))

        def bound(t):
            left = np.minimum.accumulate(t - ramp, axis=1) + ramp
            right = np.minimum.accumulate((t + ramp)[:, ::-1], axis=1)[:, ::-1] - ramp
            return np.minimum(left, right)

        return 0.5 * (bound(w) - bound(-w))

    H = np.array([[1.0, 1.0], [1.0, -1.0]])
    for k, side in ((4, "left"), (10, "right"), (13, "waist")):
        sub = slice(k, k + 2)
        old = cmd[:, :, sub]
        x = project(old @ H) @ (0.5 * H)
        if k != 13:
            # Newton in the local inverse chart, with a finite trust region
            # to avoid leaving the fitted geometry during candidate search.
            for _ in range(spec.get("projections", 1)):
                src = x.reshape(-1, 2)
                motors, G, _, _ = linkage(src, side)
                desired = project(motors.reshape(x.shape)).reshape(-1, 2)
                for n in range(4):
                    a, b, c, d = G.reshape(-1, 4).T
                    det = a * d - c * b
                    rx, ry = (desired - motors).T
                    delta = (
                        np.c_[d * rx - b * ry, -c * rx + a * ry]
                        / np.where(abs(det) > 1.0e-7, det, 1.0)[:, None]
                    )
                    src = src + np.clip(delta, -0.18, 0.18)
                    if n < 3:
                        motors, G, _, _ = linkage(src, side)
                x = project(src.reshape(x.shape) @ H) @ (0.5 * H)
        x[:, [0, -1]] = old[:, [0, -1]]
        cmd[:, :, sub] = np.clip(x, lo[sub], hi[sub])
    return cmd


def smooth_targets(m, u, spec):
    """One final pass over the complete G1 command table.

    Each fitted stage can leave a fast two-sample transition near either
    endpoint. Work in output, symmetric differential and nonlinear crank
    coordinates over the whole clip. Never pass measured states here.
    """
    before = u.copy()
    lo, hi = m.actuator_ctrlrange.T
    if spec.get("rate"):
        rate = speed_limits(m).copy()
        rate[G1] = np.minimum(rate[G1], spec["rate"])
        limit_slew(u, rate * TICK)
    if spec.get("paired_rate"):
        project_pairs(u[None], spec, lo, hi)
    unchanged = np.abs(u - before) < 1.0e-11
    u[unchanged] = before[unchanged]
    return u


def apply(m, u, spec):
    if "smooth_targets" in spec:
        return smooth_targets(m, u, spec["smooth_targets"])
    target, lo, hi, step = prior(m, u, spec)
    x = np.array(spec["coefficients"]).reshape(1, len(spec["times"]), -1)
    axes = matrix(spec.get("mode")) * np.asarray(spec.get("scales", [1.0] * x.shape[-1]))[:, None]
    command = compose(target, basis(spec), x @ axes, lo, hi, step)
    u[spec["start"] : spec["end"]] = project_pairs(command, spec, lo, hi)[0]
    return u


def digest(x):
    return hashlib.sha256(np.asarray(x, "<f8").tobytes()).hexdigest()


def apply_events(u, profile):
    if digest(u) != profile["input"]:
        raise ValueError("Sparse command corrections require the fitted input table")
    for i, j, x in profile["events"]:
        if not (0 < i < len(u) and 0 <= j < u.shape[1] and np.isfinite(x)):
            raise ValueError("Invalid actuator event")
        u[i, j] = x
    if digest(u) != profile["output"]:
        raise ValueError("Command event replay differs from the fitted program")
