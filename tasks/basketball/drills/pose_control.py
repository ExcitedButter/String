"""Causal alternative to full-state, trajectory-optimizing dribble feedback.

One control evaluation is a short least-squares fit of past optical poses, a
matrix multiply and a bounded seven-axis spline. This module does not import
a simulator. A measured pose consists of world XYZ and a wxyz quaternion.
No joint readings, ball velocity, force, solver internals or trial IDs enter.
"""

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation


def basis(start, stop, knots):
    t = [start, *knots, stop - 1]
    return CubicSpline(t, np.eye(len(t))[:, 1:-1], bc_type="clamped")(np.arange(start, stop))


def frame_indices(spec):
    return np.asarray(spec["frames"], int)


def features(pose, spec, dt):
    """Estimate the current centre, its velocity and spin from past poses.

    Remove the known gravity polynomial before estimating velocity. Residual
    aerodynamic curvature is shared with the reference measurements. The
    initial object is stationary so only centre displacement is needed then.
    """
    frames = frame_indices(spec)
    assert frames[-1] <= spec["start"] and frames[0] >= 0
    p = np.asarray(pose, float)
    assert p.shape == (len(frames), 7) and np.isfinite(p).all()
    if len(frames) == 1:
        return np.r_[p[0, :3], np.zeros(6)]
    if spec.get("from_rest"):
        # During the initial, documented drop only, a known release from
        # rest removes the need to differentiate a short noisy trajectory.
        assert frames[-1] < spec["touch"] and frames[0] >= 0
        x = p[:, :3].copy()
        x[:, 2] += 4.905 * (frames * dt) ** 2
        centre = x.mean(0)
        centre[2] -= 4.905 * (spec["start"] * dt) ** 2
        return np.r_[centre, [0.0, 0.0, -9.81 * spec["start"] * dt], np.zeros(3)]
    t = (frames - spec["start"]) * dt
    d = t - t.mean()
    s = d / (d @ d)
    x = p[:, :3].copy()
    x[:, 2] += 4.905 * t * t
    v = s @ x
    centre = x.mean(axis=0) - t.mean() * v
    R = Rotation.from_quat(p[:, [4, 5, 6, 3]])
    omega = s @ (R * R[0].inv()).as_rotvec()
    return np.r_[centre, v, omega]


def project(base, delta, low, high, step):
    """Shape *commands* before application, including the two seam samples."""
    u = np.clip(base + delta, low, high)
    u[..., [0, -1], :] = base[[0, -1]]
    # If the reference had a larger step, do not permit it to grow.
    ramp = np.r_[np.zeros_like(base[:1]), np.cumsum(np.maximum(abs(np.diff(base, axis=0)), step), axis=0)]
    u = np.clip(
        u,
        np.maximum(base[0] - ramp, base[-1] - ramp[-1] + ramp),
        np.minimum(base[0] + ramp, base[-1] + ramp[-1] - ramp),
    )

    def envelope(v):
        return np.minimum(
            np.minimum.accumulate(v - ramp, axis=-2) + ramp,
            np.minimum.accumulate((v + ramp)[..., ::-1, :], axis=-2)[..., ::-1, :] - ramp,
        )

    return 0.5 * (envelope(u) - envelope(-u))


def matrix(row, config):
    """Damped least-squares inverse of an offline local impact model."""
    B, A = np.asarray(row["B"]), np.asarray(row["A"])
    H = np.eye(9)
    H[:3, 3:6] = row["flight_s"] * np.eye(3)
    L = np.asarray(config["weights"])[:, None] * H
    cost = np.broadcast_to(config.get("cost", [1.0] * 7), (B.shape[1] // 7, 7)).ravel()
    D, E = L @ B, L @ A
    # Keep the approaching ball close to its reference point in the wrist
    # frame. The pre-contact state is predicted by local offline derivatives.
    if "approach" in config:
        F = np.asarray(row["approach"])
        weights = np.repeat(np.asarray(config["approach"]), 3)
        D = np.r_[D, weights[:, None] * F[:, 9:]]
        E = np.r_[E, weights[:, None] * F[:, :9]]
    D = D / cost
    inverse = D.T @ np.linalg.solve(D @ D.T + config["damping"] ** 2 * np.eye(len(D)), E)
    K = -config.get("gain", 1.0) * inverse / cost[:, None]
    if "feature_gain" in config:
        K *= np.repeat(np.asarray(config["feature_gain"]), 3)
    return K


def denoise(error, pose, row, dt, config):
    """Regularize unreliable directions using a separate population.
    Estimate camera variance using only this past burst. No injected noise
    parameters or trial identifiers are available to the feedback law.
    """
    p = np.asarray(pose)
    n = len(p)
    if n < 7:
        return error
    prior = np.asarray(row["population"]) * float(config.get("prior_gain", 1.0)) ** 2
    t = (frame_indices(row) - row["start"]) * dt
    tbar = t.mean()
    s = t - tbar
    den = s @ s
    unit = np.eye(3)
    drift = np.diff(p[:, :3], n=2, axis=0)
    drift -= drift.mean(axis=0)
    # For iid noise, successive second differences have variance 6 sigma^2.
    base = float(np.mean(drift**2) / 6.0)
    if base < 1.0e-17:
        base = 0.0
    xy_floor = float(config.get("bias_prior_mm", 0.0)) * 0.001
    pred = np.zeros((9, 9))
    if row.get("from_rest"):
        pred[:3, :3] = unit * (base / n + xy_floor**2)
        use = 3
    else:
        # Estimate autocorrelation by regression residuals. Limit the
        # inflation from actual acceleration and short bursts.
        residual = p[:, :3].copy()
        residual[:, 2] += 4.905 * t * t
        residual -= residual.mean(0) + s[:, None] * ((s @ residual) / den)
        corr = (residual[1:] * residual[:-1]).sum() / (np.sum(residual**2) + 1.0e-18)
        rho = min(max(corr, 0.0), 0.90)
        if base <= 1.0e-16 or (base < 1.0e-10 and rho > 0.88):
            rho = 0.0
        if config.get("detect_correlation", True) and rho > 0.34:
            ratio = min(12.0, (1.0 + rho) / (1.0 - rho))
            base = max(base, min(base * 7.0, np.mean(residual**2))) * ratio
        pred[:3, :3] = unit * (base * (1.0 / n + tbar * tbar / den) + xy_floor**2)
        pred[3:6, :3] = pred[:3, 3:6] = -unit * base * tbar / den
        pred[3:6, 3:6] = unit * base / den
        q = Rotation.from_quat(p[:, [4, 5, 6, 3]])
        incr = (q[1:] * q[:-1].inv()).as_rotvec()
        spin_var = np.mean(np.diff(incr, axis=0) ** 2) / 6.0 / den
        pred[6:, 6:] = unit * spin_var
        use = 9
    if np.max(np.diag(pred)) < 1.0e-18:
        return error
    z = error[:use]
    gain = np.linalg.solve(prior[:use, :use] + pred[:use, :use], z)
    # Large, coherent deviations can be valid outside calibration.
    gate = float(config.get("outlier", 2.6))
    trust = min(1.0, gate * use / max(z @ gain, 1.0e-12))
    result = error.copy()
    result[:use] -= trust * (pred[:use, :use] @ gain)
    return result


class Reflex:
    def __init__(self, targets, recipe, variant=None):
        self.u = targets
        self.recipe = recipe
        self.dt = recipe["period_s"]
        self.rows = recipe["strokes"]
        self.schedule = [s["start"] for s in self.rows]
        self.settings = dict(recipe["parameters"], **(variant or {}))
        self.K = [matrix(s, self.settings) for s in self.rows]
        self.grid = [basis(s["start"], s["end"], s["knots"]) for s in self.rows]
        self.report = []
        self.index = 0

    def close(self):
        pass

    def react(self, at, pose):
        from time import perf_counter

        clock = perf_counter()
        i = self.index
        row = self.rows[i]
        assert at == row["start"]
        if isinstance(pose, dict):
            assert set(pose) == {"step", "optical"}
            assert pose["step"] == at
            pose = pose["optical"]
        now = features(pose, row, self.dt)
        error = now - row["reference"]
        if self.settings.get("filter"):
            error = denoise(error, pose, row, self.dt, self.settings)
        x = self.K[i] @ error
        config = self.settings
        size = float(np.max(abs(x)))
        x *= min(1.0, config["limit_rad"] / max(1e-14, size))
        # Ignore sub-microradian command changes for all trials. This
        # avoids rewriting a nominal command due only to last-bit differences
        # in previously observed poses between native and WASM arithmetic.
        quiet = size <= config.get("deadband_rad", 1.0e-7)
        if quiet:
            x.fill(0.0)
        delta = self.grid[i] @ x.reshape(-1, 7)
        j = row["column"]
        target = self.u[at : row["end"], j : j + 7]
        update = (
            target.copy()
            if quiet
            else project(target, delta, *np.asarray(row["bounds"]), self.dt * config["command_rate"])
        )
        elapsed = perf_counter() - clock
        change = float(abs(update - target).max())
        target[:] = update
        self.index += 1
        self.report.append(
            dict(
                stroke=i + 1,
                hand="left" if j == 15 else "right",
                time_s=at * self.dt,
                elapsed_s=elapsed,
                error=error.tolist(),
                unbounded_max_rad=size,
                peak_correction_rad=change,
                observation_indices=row["frames"],
                offsets=x.tolist(),
            )
        )
        return dict(at=at, col=j, commands=update.tolist())


class DelayedDribble:
    """Return a bounded correction only for the scheduled arm. Preserve the other 64 axes."""

    def __init__(self, reference, recipe, enabled=True):
        self.reference = reference
        self.enabled = enabled
        self.law = Reflex(reference.copy(), recipe)
        self.windows = []
        for row in recipe["strokes"]:
            if row["column"] not in (15, 43) or row["frames"][-1] != row["start"] - 5:
                raise ValueError("O01 uses a 10 ms old observation of the free ball")
            self.windows.append(
                dict(
                    at=row["start"],
                    end=row["end"],
                    request=row["start"] - 3,
                    frames=row["frames"],
                    group="right_arm" if row["column"] == 43 else "left_arm",
                )
            )

    def __call__(self, at, measurements):
        change = self.law.react(at, measurements)
        j = change["col"]
        if at != change["at"] or j not in (15, 43):
            raise ValueError("Unexpected decision")
        cmd = change["commands"]
        if not self.enabled:
            cmd = self.reference[at : at + len(cmd), j : j + 7]
        # Each receiver interprets the wire targets as single-precision angles.
        return np.asarray(cmd, dtype="<f4").astype(float)
