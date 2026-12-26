"""Stationary O01 set shot with the shared h4d humanoid planner.

The hands, release profile and stance belong to this task. Free-base inverse
dynamics, pressure correction and position targets come from String Agent.
Source kernels and parameter origins are recorded in model_inputs.json.
"""

from dataclasses import dataclass
import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation
from harness.humanoid import planning
from kinematics import (
    base,
    fk,
    unit,
    fingers,
    smooth,
    LEFT_HAND,
    RIGHT_HAND,
    RIGHT_ARM,
    LEFT_ARM,
    palm,
    palm_ik,
    ARM_MIRROR,
    SIDES,
    legs,
)
from corrections import TICK, G1, speed_limits, limit_slew, apply, apply_events

PLAN_DT = 0.020
BALL_MASS = 0.600
L_HAND, R_HAND = 1 << 5, 1 << 6


@dataclass(frozen=True)
class Stance:
    width: float = 0.34
    stagger: float = 0.0
    yaw: float = 0.12
    rear_yaw: float | None = None

    def foot(self, side):
        sign = 1 if side == "left" else -1
        p = np.array([sign * self.stagger / 2, sign * self.width / 2, 0.03532])
        direction = sign * self.yaw if side == "left" or self.rear_yaw is None else self.rear_yaw
        return p, Rotation.from_rotvec([0, 0, direction]).as_matrix()


def leg_track(m, d, refs, stance):
    for i, q in enumerate(refs):
        if i:
            q[7:19] = refs[i - 1, 7:19]
        legs(m, d, q, stance, steps=7)


def zmp_numerator(positions, efforts):
    x, y, z = positions[:, :3].T
    fx, fy, fz, mx, my, _ = efforts[:, :6].T
    return np.column_stack([x * fz - z * fx - my, y * fz - z * fy + mx])


def feedforward(m, refs, stance, dt=PLAN_DT):
    """Allocate required free-base wrench between the two sole frames."""
    d = mj.MjData(m)
    efforts = planning.inverse_dynamics(m, d, refs, dt)
    feet = [m.body(s + "_ankle_roll_link").id for s in SIDES]
    weighted = zmp_numerator(refs, efforts)
    jac = np.empty((3, m.nv))
    for k, q in enumerate(refs):
        fk(m, d, q)
        total = efforts[k, :3]
        normal = max(40.0, total[2])
        px, py = weighted[k] / normal
        share = np.clip(0.5 + py / stance.width, 0.08, 0.92)
        offset = np.clip(px - (share - 0.5) * stance.stagger, -0.041, 0.11)
        twist = efforts[k, 5] - (offset + (share - 0.5) * stance.stagger - q[0]) * total[1]
        twist += ((share - 0.5) * stance.width - q[1]) * total[0]
        split = np.clip(twist / stance.width, -0.2 * normal, 0.2 * normal)
        for sign, part, body in zip((1, -1), (share, 1 - share), feet):
            force = total * part
            force[0] -= sign * split
            point = np.array([offset + sign * stance.stagger * 0.5, sign * stance.width * 0.5, 0.0])
            mj.mj_jac(m, d, jac, None, point, body)
            efforts[k, 6:18] -= force @ jac[:, 6:18]
    return efforts[:, 6:-6]


def plan(m, refs, stance, target, iterations=3):
    data = mj.MjData(m)
    for _ in range(iterations):
        leg_track(m, data, refs, stance)
        efforts = planning.inverse_dynamics(m, data, refs, PLAN_DT)
        change, _ = planning.pressure_correction(
            refs, efforts, target, m.body_subtreemass[1], PLAN_DT, 0.68
        )
        refs[:, :2] -= np.clip(change, -0.09, 0.09)
    leg_track(m, data, refs, stance)
    effort = feedforward(m, refs, stance)
    return planning.position_targets(m, refs, effort, PLAN_DT, TICK)


def prepare(m, cfg):
    """Solve separate support and guide poses with an unloaded gap at t=0."""
    d = mj.MjData(m)
    q = base(m, [-0.045, 0, 0.70], [cfg["rotation"], 0.0, cfg["lean"]])
    centre = np.array(cfg["centre"])
    q[-7:-4] = centre
    for side, arm, hand, h, n, f, guess in (
        (
            "right",
            RIGHT_ARM,
            RIGHT_HAND,
            R_HAND,
            cfg["normal"],
            cfg["direction"],
            [-1.10, -0.18, 0.14, 0.10, -1.0, 0.08, -1.38],
        ),
        (
            "left",
            LEFT_ARM,
            LEFT_HAND,
            L_HAND,
            cfg["offnormal"],
            cfg["offdir"],
            [-1.28, 0.14, -0.03, 0.20, -0.58, 0.32, 0.25],
        ),
    ):
        q[hand] = fingers(cfg["curl"], cfg["thumb"], cfg["spread"])
        q[hand][-4:] = fingers(cfg["curl"] * 0.939, cfg["thumb"], cfg["spread"])[-4:]
        guess = cfg.get("grasp_" + side, guess)
        n = unit(n)
        f = unit(f - n * np.dot(f, n))
        # Adjust the offset for the closest real W02 hull, including the thumb.
        gap = 0.121
        geoms = np.flatnonzero(m.geom_contype == h)
        for _ in range(5):
            p = centre - gap * n - f * cfg.get("along_" + side, 0.0)
            palm_ik(
                m,
                d,
                q,
                side,
                p,
                n,
                f,
                guess,
                0.165,
                cfg.get("roll_" + side),
                cfg.get("ik_" + side, 0.04),
            )
            fk(m, d, q)
            mj.mj_fwdPosition(m, d)
            dist = min(
                mj.mj_geomDistance(m, d, int(g), m.geom("leather").id, 0.025, None) for g in geoms
            )
            gap += cfg["clearance"] - dist
            if abs(dist - cfg["clearance"]) < 0.000005:
                break
    return q


def preloads(m, refs, pressure):
    """Compute joint equilibrium offsets for grasping against gravity, via J^T."""
    d = mj.MjData(m)
    jac = np.empty((3, m.nv))
    kp = m.actuator_gainprm[:, 0]
    out = np.zeros((len(refs), m.nu))
    for k, q in enumerate(refs):
        fk(m, d, q)
        pr, nr, _ = palm(d, "right")
        pl, nl, _ = palm(d, "left")
        axis = nr - nl
        ratio = np.clip(-np.dot(nl[:2], axis[:2]) / max(0.03, np.dot(axis[:2], axis[:2])), 0.1, 0.9)
        for side, share, sign, p, i in [("right", ratio, 1, pr, 43), ("left", 1 - ratio, -1, pl, 15)]:
            bid = m.body(side + "_hand_C_MC").id
            mj.mj_jac(m, d, jac, None, p, bid)
            force = axis * sign * pressure
            force[2] += share * BALL_MASS * 9.81
            out[k, i : i + 7] = (force @ jac[:, 6 + i : 13 + i]) / kp[i : i + 7]
    return out


def design(m, settings=None):
    cfg = dict(
        centre=[0.255, -0.085, 1.215],
        normal=[0.58, 0.41, 0.70],
        direction=[-0.48, -0.61, 0.71],
        offnormal=[-0.49, -0.79, 0.31],
        offdir=[0.93, 0, 0.76],
        curl=1.036,
        thumb=-0.078,
        spread=1.71,
        clearance=0.00046,
        rotation=0.0,
        lean=0.064,
        stance=[0.307, -0.088, 0.100, -0.019],
        start=0.91,
        rise=0.320,
        squat=0.608,
        top=0.755,
        bend=0.14,
        extend=-0.04,
        push=0.242,
        lag=0.039,
        snap=0.079,
        lift=0.045,
        open=0.09,
        hold=7.5,
        unload=0.097,
        reach=[-2.61, -0.33, 0.19, 1.36, -1.52, -0.03, 0.21],
        guide=[-2.17, 0.25, 0.38, 1.02, -0.42, 0.24, 0.27],
        follow=[-2.54, -0.28, 0.17, 1.41, -1.48, 0.04, 0.64],
        centre_pressure=0.038,
        shift=-0.018,
    )
    cfg.update(settings or {})
    stance = Stance(*cfg["stance"])
    t = np.arange(0.0, 3.36 + PLAN_DT / 2, PLAN_DT)
    q = prepare(m, cfg)
    refs = np.tile(q, (len(t), 1))
    ts = cfg["start"]
    load = smooth((t - 0.18) / 0.61)
    up = smooth((t - ts + cfg["lift"]) / cfg["rise"])
    down = smooth((t - 1.39) / 0.67)
    relax = smooth((t - 2.05) / 0.84)
    refs[:, 2] += (cfg["squat"] - 0.70) * load + (cfg["top"] - cfg["squat"]) * up
    refs[:, 2] += (0.702 - cfg["top"]) * down + 0.008 * relax
    preload = smooth((t - cfg.get("waist_at", ts - cfg["lift"])) / cfg.get("waist_time", cfg["rise"]))
    refs[:, 21] += (
        (cfg["bend"] - cfg["lean"]) * load
        + (cfg["extend"] - cfg["bend"]) * preload
        + (0.053 - cfg["extend"]) * down
    )
    phase = np.array([0, 0, 0, cfg["lag"], 0.018, cfg["snap"], cfg["snap"]])
    right = smooth((t[:, None] - ts - phase) / cfg["push"])
    left = smooth((t[:, None] - ts + cfg.get("lead", 0.0)) / cfg.get("offtime", cfg["push"]))
    finish = smooth((t - 1.235) / 0.25)
    ready = smooth((t - 1.65) / 0.72)
    rest = smooth((t - 2.21) / 0.86)
    for arm, weights, key, mirror in [
        (RIGHT_ARM, right, "reach", 1),
        (LEFT_ARM, left, "guide", ARM_MIRROR),
    ]:
        target = np.array(cfg[key])
        goal = np.array(cfg["follow"]) if key == "reach" else np.array(cfg["guide"])
        relaxed = mirror * np.array([-0.25, -0.23, 0.065, 1.21, -0.46, 0.04, -0.09])
        tucked = mirror * np.array([-0.84, -0.29, 0.19, 0.41, -0.61, 0.08, -0.10])
        refs[:, arm] += weights * (target - q[arm]) + (goal - target) * finish[:, None]
        refs[:, arm] += (tucked - goal) * ready[:, None] + (relaxed - tucked) * rest[:, None]
    for hand, delay in [(RIGHT_HAND, cfg["open"]), (LEFT_HAND, cfg["open"] - 0.025)]:
        flat = fingers(0.22, 0.06, 1.52)
        refs[:, hand] += (flat - q[hand]) * smooth((t - ts - delay) / 0.127)[:, None]
        refs[:, hand] += (fingers(0.50, 0.41) - flat) * ready[:, None]
    target = np.column_stack([np.full(len(t), cfg["centre_pressure"]), cfg["shift"] * (1 - down)])
    u = plan(m, refs, stance, target)
    times = (np.arange(len(u)) + 0.5) * TICK
    force = preloads(m, refs, cfg["hold"])
    press = 1 - smooth((times - ts - cfg["unload"]) / 0.074)
    u += CubicSpline(t, force, bc_type="clamped")(times) * press[:, None]
    np.clip(u, *m.actuator_ctrlrange.T, out=u)
    q0 = refs[0].copy()
    q0[-7:-4] += q0[:3] - q[:3]
    # Extra wrist travel reserve can be requested at design time.
    if cfg.get("reserve"):
        u[:, 49] = np.maximum(u[:, 49], -cfg["reserve"])
    limit_slew(u, speed_limits(m) * 0.88 * TICK)
    np.clip(u, *m.actuator_ctrlrange.T, out=u)
    return q0, u, refs


def inverse_schedule(m, u, profile):
    """Interpolate planned equilibrium targets, never body trajectories."""
    from scipy.interpolate import PchipInterpolator

    g1 = G1
    first = profile["first"]
    spacing = profile["stride"]
    top = profile["release"]
    points = np.array(profile["servo"])
    bend = np.asarray(profile["bend"])
    n = len(points)
    tick = np.arange(n) * spacing
    grid = np.arange(len(u) - first) + 0.5
    k = grid.clip(0.0, tick[-1])
    command = np.broadcast_to(u[first - 1], (len(k), u.shape[1])).copy()
    command[:, g1] = PchipInterpolator(tick, points)(k)
    # Finger motors track a grasp synergy with their own damping compensation.
    # Optional pressure terms account for moment about the proximal joints.
    flex = CubicSpline(tick, bend, bc_type="clamped")
    kd = -m.actuator_biasprm[:, 2]
    kp = m.actuator_gainprm[:, 0]
    boost = profile.get("prescale", 1.0)
    shift = profile.get("advance", 0.0) / TICK
    loads = np.zeros((n, 2))
    loads[:top] = np.asarray(profile["press"])
    press = PchipInterpolator(tick, loads)(k)
    kk = (k + shift).clip(0.0, tick[-1])
    for i, idx in enumerate([27, 55]):
        value = boost * flex(kk)[:, i]
        derivative = boost * flex(kk, 1)[:, i] / TICK
        if profile.get("inertial"):
            accel = boost * flex(kk, 2)[:, i] / TICK**2
            accel[kk >= tick[-1]] = 0
            accel[kk <= 0] = 0
        force = profile.get("fingertip", 0.17) * np.maximum(press[:, i] - 1.0, 0.0) / 4.0
        for j in range(4):
            ix = idx + 4 * j
            for z, scale, lever in [(ix, 1.0, 0.055), (ix + 2, 0.59, 0.027), (ix + 3, 0.30, 0.009)]:
                command[:, z] += scale * (value + derivative * kd[z] / kp[z]) + lever * force / kp[z]
                if profile.get("inertial"):
                    command[:, z] += profile["inertial"] * scale * m.dof_armature[6 + z] * accel / kp[z]
    stop = first + tick[-1]
    back = profile.get("return", max(842, stop + 28))
    ramp = profile.get("duration", 243)
    mix = smooth((grid + first - back) / ramp)
    u[first:] = command + (u[first:] - command) * mix[:, None]
    lo, hi = m.actuator_ctrlrange.T
    limits = speed_limits(m) * 0.875
    limits[g1] = np.minimum(limits[g1], profile.get("rate", 9.85))
    step = limits * TICK
    np.clip(u[first:], lo, hi, out=u[first:])
    r = step * np.arange(1, len(u) - first + 1)[:, None]
    np.clip(u[first:], u[first - 1] - r, u[first - 1] + r, out=u[first:])
    limit_slew(u[first:], step)
    np.clip(u[first:], lo, hi, out=u[first:])
    return u


def synthesize(model, recipe, observe):
    """Return home state, 500 Hz angle commands, and the offline design poses."""
    if recipe.get("seed") != 0 or recipe.get("feedback") is not False:
        raise ValueError("Expected the nominal offline shot")
    settings = recipe["settings"]
    if set(settings) != {"params", "inverse", "drive"}:
        raise ValueError("Unexpected controller inputs")
    q0, u, refs = design(model, settings["params"])
    observe("pose and inverse dynamics", u, {})
    inverse_schedule(model, u, settings["inverse"])
    observe("release profile", u, {"knots": len(settings["inverse"]["servo"])})
    for index, spec in enumerate(settings["drive"], 1):
        if "equilibrium" in spec:
            apply_events(u, spec["equilibrium"])
            kind = "sparse equilibrium edits"
            record = {"events": len(spec["equilibrium"]["events"])}
        else:
            apply(model, u, spec)
            kind = "slew projection" if "smooth_targets" in spec else "fitted spline"
            record = {"coefficient_count": len(spec.get("coefficients", []))}
        observe("correction %02d / " % index + kind, u, record)
    return q0, u, refs
