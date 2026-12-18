"""Two-foot dribbling with the coupled waist, hands and sole-pressure reference.

This is the O01 B exchange generator, reusing the stationary inverse dynamics and
joint bounds shared with the set shot. Control-law parameters are fitted for
this one G1/W02 model. They contain no body state or object trajectory.
"""

import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.ndimage import gaussian_filter1d

from kinematics import (
    base,
    palm_ik,
    unit,
    fingers,
    LEFT_ARM,
    RIGHT_ARM,
    ARM_MIRROR,
    LEFT_HAND,
    RIGHT_HAND,
    smooth,
)

SHOT = Path(__file__).resolve().parents[2] / "humanoid_shot"
sys.path.insert(0, str(SHOT))
from corrections import G1, TICK, apply_events, bounds, compose, limit_slew
from set_shot import Stance, plan, PLAN_DT

SCALE = np.array([0.083, 0.070, 0.077, 0.093, 0.105, 0.099, 0.095])
ACTIVE = ("right", "left")


def defaults(action):
    cfg = dict(
        period=0.54,
        first=0.14,
        strokes=7,
        width=0.422,
        stagger=0.026,
        flare=0.223,
        hip=0.647,
        dip=0.014,
        roll=0.123,
        twist=0.162,
        lean=0.366,
        shift=0.087,
        lead=0.028,
        y=0.305,
        x=0.397,
        level=0.691,
        dx=0.0,
        curl=0.39,
        spin=0.355,
        up=0.139,
        down=0.151,
        angle=-0.235,
        spacing=0.123,
        push=0.121,
        initial=[0.397, -0.305, 0.793],
        end=0.35,
        inward=0.040,
        yaw_bias=0.0,
        x_guess=-0.075,
        pressure_x=0.031,
        pressure_slope=0.0,
    )
    if action == "between":
        cfg.update(
            period=0.514,
            first=0.112,
            width=0.382,
            stagger=0.43,
            flare=0.083,
            hip=0.692,
            dip=0.012,
            lean=0.169,
            angle=-0.57,
            rear_angle=0.89,
            yaw_bias=0.201,
            twist=-0.075,
            roll=0.139,
            x=0.266,
            y=0.345,
            level=0.643,
            dx=0.384,
            spin=0.423,
            x_guess=-0.036,
            pressure_x=0.028,
            pressure_slope=0.63,
            shift=0.055,
            up=0.122,
            down=0.123,
            push=0.084,
            inward=0.032,
            initial=[0.267, -0.337, 0.708],
            goal_bias=[0.0, 0.0, 0.0],
        )
    elif action != "crossover":
        raise ValueError(action)
    return cfg


def schedule(cfg):
    return np.round((cfg["first"] + cfg["period"] * np.arange(cfg["strokes"])) / TICK).astype(int)


def torso(t, cfg, impact):
    # Crouch twice in each complete left/right cycle, lead the next hand by the waist.
    phase = np.pi * (t - impact + cfg["lead"]) / cfg["period"]
    side = np.cos(phase)
    leg = np.cos(2 * (phase - 0.58))
    hip = cfg["hip"] - cfg["dip"] * leg
    yaw = cfg["twist"] * side
    roll = cfg["roll"] * side
    pitch = cfg["lean"] + 0.025 * leg
    return hip, yaw, roll, pitch, side


def impact_position(cfg, side):
    return np.array(
        [
            cfg["x"] - (cfg["dx"] if side == "left" else 0.0),
            cfg["y"] * (1 if side == "left" else -1),
            cfg["level"],
        ]
    )


def kinematic_stroke(m, cfg, side, stance):
    """IK runs at the preparation, strike and follow-through positions in the court frame."""
    d = mj.MjData(m)
    pose = impact_position(cfg, side)
    sign = 1 if side == "right" else -1
    n = unit([-0.02 - sign * cfg["spin"] * cfg["dx"] / (2 * cfg["y"]), sign * cfg["spin"], -1.0])
    forward = np.array([1.0, sign * cfg["angle"], 0.0])
    prior = np.array([-0.45, -0.81, -0.21, 0.23, -0.72, 0.12, 0.08])
    if side == "left":
        prior *= ARM_MIRROR
    if cfg["dx"] and side == "left":
        phi = cfg["rear_angle"]
        forward = np.array([np.cos(phi), np.sin(phi), 0.0])
        prior = np.array([1.2, 0.93, 0.45, 0.48, 0.82, -0.84, 0.6])
    keys = []
    for local, offset, lift in zip(
        (-0.1, 0.0, 0.112), (-cfg["inward"], 0.0, cfg["push"]), (cfg["up"], 0.0, -cfg["down"])
    ):
        hip, yaw, roll, pitch, s = torso(local, cfg, 0.0)
        q = base(
            m,
            [cfg["x_guess"], -sign * 0.022 * s, hip],
            [sign * yaw + cfg["yaw_bias"], sign * roll, pitch],
        )
        point = pose + np.array([-sign * offset * cfg["dx"] / (2 * cfg["y"]), sign * offset, lift])
        angles = palm_ik(
            m, d, q, side, point - n * cfg["spacing"], n, forward, guess=prior, orientation_weight=0.15
        )
        keys.append(angles)
        prior = angles
    return np.array(keys)


def design(m, action, params):
    cfg = defaults(action)
    cfg.update(params)
    stance = Stance(cfg["width"], cfg["stagger"], cfg["flare"], cfg.get("rear_yaw"))
    strikes = schedule(cfg) * TICK
    finish = np.ceil((strikes[-1] + cfg["end"]) / PLAN_DT) * PLAN_DT
    t = np.arange(0, finish + PLAN_DT / 2, PLAN_DT)
    # Ease into, then out of, a sustained side-to-side drive.
    phase_time = np.minimum(t, strikes[-1] + 0.21)
    phase_time += 0.040 * smooth((t - strikes[-1] - 0.21) / 0.14)
    hip, yaw, roll, pitch, side = torso(phase_time, cfg, strikes[0])
    refs = np.tile(base(m), (len(t), 1))
    refs[:, 0], refs[:, 1], refs[:, 2] = cfg["x_guess"], -0.021 * side, hip
    refs[:, 19:22] = np.column_stack([yaw + cfg["yaw_bias"], roll, pitch])
    target = np.column_stack([np.full(len(t), cfg["pressure_x"]), -cfg["shift"] * side])
    target[:, 0] += target[:, 1] * cfg["pressure_slope"]
    poses = {}
    for parity, label in enumerate(ACTIVE):
        up, strike, follow = kinematic_stroke(m, cfg, label, stance)
        arm = RIGHT_ARM if label == "right" else LEFT_ARM
        hand = RIGHT_HAND if label == "right" else LEFT_HAND
        mirror = 1 if label == "right" else ARM_MIRROR
        rest = np.array([-0.53, -0.54, -0.095, 0.03, -0.665, 0.16, 0.04]) * mirror
        if action == "between":
            rest = (
                np.array([0.51, 0.68, 0.38, 0.23, 0.67, -0.48, 0.38])
                if label == "left"
                else np.array([-0.07, -0.53, -0.38, 0.17, -0.69, 0.03, 0.14])
            )
        ready = rest * 0.44 + up * 0.56
        release = rest * 0.56 + follow * 0.44
        poses[label] = np.array([ready, up, strike, follow, release])
        arm_keys = []
        hand_keys = []
        for k in strikes[parity::2]:
            for tau, angles, curl, spread in zip(
                (-0.356, -0.102, 0.0, 0.112, 0.352),
                (ready, up, strike, follow, release),
                (0.56, 0.27, cfg["curl"], 0.61, 0.73),
                (0.97, 1.62, 1.45, 1.11, 0.91),
            ):
                arm_keys.append((tau + k, angles))
                hand_keys.append((tau + k, fingers(curl, -0.055 + 0.42 * curl, spread)))
        if not arm_keys:
            arm_keys, hand_keys = (
                [(0, rest), (finish, rest)],
                [(0, fingers(0.5)), (finish, fingers(0.5))],
            )
        for slot, keyframes in ((arm, arm_keys), (hand, hand_keys)):
            grid, angles = zip(*keyframes)
            if grid[0] > 0:
                angles = (rest if slot == arm else fingers(0.6, 0.23), *angles)
                grid = (0.0, *grid)
            curve = CubicSpline(grid, np.stack(angles), bc_type="clamped")
            refs[:, slot] = curve(np.clip(t, grid[0], grid[-1]))
            limits = m.jnt_range[slot.start - 6 : slot.stop - 6].T
            refs[:, slot] = np.clip(refs[:, slot], limits[0] + 0.018, limits[1] - 0.018)
    ctrl = plan(m, refs, stance, target)
    q = refs[0].copy()
    q[-7:-4] = cfg["initial"]
    return q, ctrl, cfg, refs, poses


def residual_basis(cfg, n, index):
    centre = schedule(cfg)[index]
    start = max(0, centre - round(0.167 / TICK))
    stop = min(n, centre + round(0.196 / TICK))
    local = (np.arange(start, stop) - centre + 0.5) * TICK
    knots = [(start - centre) * TICK, -0.063, 0.007, 0.075, (stop - centre) * TICK]
    basis = CubicSpline(knots, np.eye(5)[:, 1:-1], bc_type="clamped")(local)
    return start, stop, basis


def apply_stroke(m, cfg, control, index, delta, basis=None):
    start, stop, b = residual_basis(cfg, len(control), index) if basis is None else basis
    arm = slice(43, 50) if index % 2 == 0 else slice(15, 22)
    u = control[start:stop, arm]
    change = b @ (np.asarray(delta).reshape(-1, 7) * SCALE)
    if index % 2:
        change *= ARM_MIRROR
    u += change
    np.clip(u, *m.actuator_ctrlrange[arm].T, out=u)


def field(s):
    start, end = s["start"], s["end"]
    knots = np.array([start, *s["times"], end])
    return CubicSpline(knots, np.eye(len(knots))[:, 1:-1], bc_type="clamped")(
        np.arange(start, end) + 0.5
    )


def tune(m, targets, corrections):
    for s in corrections:
        a = 43 if s["hand"] == "right" else 15
        region = slice(a, a + 7)
        arr = targets[s["start"] : s["end"], region]
        arr += field(s) @ np.asarray(s["offsets"]).reshape(-1, 7)
        np.clip(arr, *m.actuator_ctrlrange[region].T, out=arr)


def shape_targets(m, u, opt):
    lo, hi, step = bounds(m, opt)
    # Optional moment-preserving start ramp. Only changes motor targets and
    # is applied before the ordinary angle and rate checks.
    for i, n, gain in opt.get("ramps", []):
        u[[0, 1, n], i] += np.array([1.0, -n / (n - 1.0), 1.0 / (n - 1.0)]) * gain
    spread = opt.get("blur", 5.5)
    if spread:
        u[:, G1] = gaussian_filter1d(u[:, G1], spread, axis=0, mode="nearest")
    np.clip(u, lo, hi, out=u)
    limit_slew(u, step)
    np.clip(u, lo, hi, out=u)
    for s in opt.get("tracks", []):
        idx = 43 if s["hand"] == "right" else 15
        ids = slice(idx, idx + 7)
        region = u[slice(s["start"], s["end"]), ids]
        region[:] = compose(
            region, field(s), np.asarray(s["offsets"]).reshape(1, -1, 7), lo[ids], hi[ids], step[ids]
        )[0]
    return u


def compensate(m, u, spec):
    grid = np.arange(len(u))
    take = grid[:: spec["stride"]]
    if take[-1] != grid[-1]:
        take = np.r_[take, grid[-1]]
    y = np.asarray(spec["mNm"], float) * 0.001
    curve = PchipInterpolator(take, y, axis=0)(grid)
    u[:, G1] += curve / m.actuator_gainprm[G1, 0]
    lo, hi, step = bounds(m, spec)
    np.clip(u, lo, hi, out=u)
    limit_slew(u, step)
    return np.clip(u, lo, hi, out=u)


def prepare(m, u, spec):
    a, b = spec["start"], spec["end"]
    j = 15 if spec["hand"] == "left" else 43
    arm = slice(j, j + 7)
    x = u[a:b, arm].copy()
    if spec.get("stretch"):
        # Slow the hand before the expected change of direction. Preserve the
        # original unwarped command outside the stroke and limit the approach.
        mid, early, late, delay = spec["stretch"]
        t = np.arange(a, b)
        times = [a, mid - 37, mid, mid + 37, b - 1]
        values = [a, mid - 37 * early + delay, mid + delay, mid + 37 * late + delay, b - 1]
        remap = PchipInterpolator(times, values)
        x = PchipInterpolator(t, x)(np.clip(remap(t), a, b - 1))
        x[[0, -1]] = u[[a, b - 1], arm]
    if spec.get("smooth"):
        x = gaussian_filter1d(x, spec["smooth"], mode="nearest", axis=0)
        x[[0, -1]] = u[[a, b - 1], arm]
    lo, hi, step = (a0[arm] for a0 in bounds(m, spec))
    return arm, x, field(spec), lo, hi, step


def grasp_map():
    """Nine independently modulated finger patterns on 21 W02 joint targets."""
    A = np.zeros((16, 28))
    A[:7, :7] = np.eye(7)
    A[7, 7] = 1.0
    A[8, 8] = 1.0
    A[9, [9, 11]] = [1.0, 0.58]
    for j, index in enumerate(range(12, 28, 4)):
        A[10 + j, [index, index + 2, index + 3]] = [1.0, 0.56, 0.28]
        A[14, index + 1] = 0.9 - j * 0.6
        A[15, [index + 2, index + 3]] = [0.91, 0.5]
    return A


def digit_curve(m, u, spec, x):
    """Expand control coefficients to arm and hand commands with slew limits."""
    arm, full, L, lo, hi, step = prepare(m, u, spec)
    if not spec.get("fingers"):
        return arm, compose(full, L, x, lo, hi, step)
    fingers = slice(arm.stop, arm.stop + 21)
    moved = x @ grasp_map()
    arm_command = compose(full, L, moved[:, :, :7], lo, hi, step)
    l, h, du = (v[fingers] for v in bounds(m, spec))
    base = u[spec["start"] : spec["end"], fingers]
    hand = compose(base, L, moved[:, :, 7:], l, h, du)
    return slice(arm.start, fingers.stop), np.concatenate((arm_command, hand), axis=-1)


def reference(m, action, recipe):
    """Compile the reference from swing timings, support, finger and bearing parameters."""
    q0, u, cfg, _, _ = design(m, action, recipe["params"])
    for i, delta in enumerate(recipe["deltas"]):
        apply_stroke(m, cfg, u, i, delta)
    if "adjustments" in recipe:
        tune(m, u, recipe["adjustments"])
    shape_targets(m, u, recipe["tempo"])
    for block in recipe["cushion"]:
        if "tuning" in block:
            tune(m, u, block["tuning"])
        elif "bearing" in block:
            compensate(m, u, block["bearing"])
        elif "equilibrium" in block:
            apply_events(u, block["equilibrium"])
        else:
            cols = 16 if block.get("fingers") else 7
            d = np.asarray(block["offsets"]).reshape(1, -1, cols)
            axes, angles = digit_curve(m, u, block, d)
            u[block["start"] : block["end"], axes] = angles[0]
    return q0, u
