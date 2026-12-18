"""Mechanical checks for O01.drive. No actuation.

Adapted from the O01 ankle, flight witness and shot audit. The fitted face
and crank coordinates use the same geometry as humanoid_shot/linkage.py
from Zakka & Liao (2026). See humanoid_shot/references/ankle/NOTICE and LICENSE.
The adjusted torque is an inertia sensitivity estimate, not a hardware reading.
"""

import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "humanoid_shot"))
from basket import HOOP_X, RIM_RADIUS, RIM_CENTRE
from linkage import linkage

RIM_SECTION = 0.009
BALL_RADIUS = 0.120
SIDES = ("left", "right")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


LIMITS = np.array([[-0.820305, 1.48353], [-1.48353, 0.820305]])
ARMATURE = 0.00360972


def faces(p, r):
    """Perpendicular signed distance to the four fitted diagonal faces, in radians."""
    # Each pair is symmetric, so the closer face has the sign of the roll.
    r = np.abs(r)
    neutral = (0.13708 - 0.2618 * (p + r)) / np.hypot(0.2618, 0.2618)
    flexed = (0.22846 + 0.2618 * p - 0.14967 * r) / np.hypot(0.2618, 0.14967)
    return np.minimum(neutral, flexed)


def transpose_solve(G, tau):
    """Solve G^T * motor = ankle by virtual work."""
    a, b, c, d = G.reshape(-1, 4).T
    A, B = tau.T
    det = a * d - b * c
    answer = np.stack([d * A - c * B, a * B - b * A], axis=1)
    den = np.where(abs(det) > 1.0e-9, det, 1.0)
    return answer / den[:, None], np.abs(det) > 1.0e-9


def audit(side, q, v, tau, ctrl, step, stride, reflected):
    angles, G, ok, err = linkage(q, side)
    cmds, _, valid, _ = linkage(ctrl, side)
    dq = np.einsum("nij,nj->ni", G, v)
    force, regular = transpose_solve(G[:-1], tau)
    # Independent inertia sensitivity. The base simulation already includes a
    # constant reflected armature. Subtract it before adding the crank inertia.
    out, _ = transpose_solve(G[:-1], tau - reflected * np.diff(v, axis=0) / step)
    dynamic = out + ARMATURE * np.diff(dq, axis=0) / step
    work_error = np.abs((force * dq[:-1]).sum(1) - (tau * v[:-1]).sum(1))
    margin = faces(*q.T)
    target = faces(*ctrl.T)
    bounds = lambda a: np.minimum(a - LIMITS[:, 0], LIMITS[:, 1] - a)
    rate = np.diff(cmds, axis=0) / (step * stride)

    def peak(x):
        return float(np.abs(x).max(initial=0.0))

    feasible = bool(ok.all() and regular.all() and valid.all())
    motor_margin = float(bounds(angles).min())
    setpoint_margin = float(bounds(cmds).min())
    report = dict(
        side=side,
        geometric_solution=feasible,
        max_closure_error_m=peak(err),
        max_virtual_work_error_W=peak(work_error),
        min_face_margin_deg=float(np.degrees(margin.min())),
        min_target_face_margin_deg=float(np.degrees(target.min())),
        nearest_face_s=float(margin.argmin() * step),
        ms_outside_fitted_faces=float((margin < 0).sum() * step * 1000),
        min_motor_margin_deg=float(np.degrees(motor_margin)),
        min_target_motor_margin_deg=float(np.degrees(setpoint_margin)),
        max_motor_rad_s=peak(dq),
        max_motor_target_rad_s=peak(rate),
        max_motor_Nm=peak(force),
        max_inertia_adjusted_Nm=peak(dynamic),
        peak_inertia_s=float(np.argmax(abs(dynamic).max(1)) * step),
        peak_target_s=float(np.argmax(abs(rate).max(1)) * step * stride) if rate.size else None,
        peak_target_motor=int(np.argmax(abs(rate)) % 2 + 1) if rate.size else None,
        peak_linkage_speed_s=float(np.argmax(abs(dq).max(1)) * step),
        peak_inertia_motor=int(np.argmax(abs(dynamic)) % 2 + 1),
        ms_above_25Nm=float((np.abs(force).max(1) > 25.0).sum() * 1000 * step),
        ms_adjusted_above_25Nm=float((np.abs(dynamic).max(1) > 25.0).sum() * 1000 * step),
    )
    report["pass_fitted"] = bool(
        feasible
        and min(margin.min(), target.min(), motor_margin, setpoint_margin) >= -1e-8
        and max(peak(dq), peak(rate)) <= 37.0 + 1.0e-8
        and peak(force) <= 25.0 + 1.0e-8
        and peak(err) < 1.0e-8
        and peak(work_error) < 1.0e-6
    )
    report["pass_inertia_estimate"] = bool(feasible and peak(dynamic) <= 25.0 + 1.0e-8)
    return report


def world_omega(q, v):
    return Rotation.from_quat(np.roll(q[:, -4:], -1, axis=1)).apply(v[:, -3:])


def tensor(m):
    g = m.geom("leather").id
    bid = m.body("basketball").id
    rho = m.opt.density
    r = m.geom_size[g, 0]
    f = m.geom_fluid[g]
    require(f[0] == 1 and f[2] == f[4] == 0 and m.opt.viscosity == 0, "Unexpected ball dynamics")
    require(np.ptp(f[6:9]) < 1.0e-12 and np.ptp(m.body_inertia[bid]) < 1.0e-12, "Expected isotropic shell")
    cd = f[1] * rho * np.pi * r * r
    cl = rho * (f[5] * (4 * np.pi / 3) * r**3 - f[6])
    cw = f[3] * rho * (8 * np.pi / 15) * r**5
    return cd, cl, cw, m.body_mass[bid], m.body_inertia[bid, 0]


def cross_matrix(v):
    b = np.zeros((len(v), 3, 3))
    b[:, 0, 1] = -v[:, 2]
    b[:, 0, 2] = v[:, 1]
    b[:, 1, 2] = -v[:, 0]
    return b - b.transpose(0, 2, 1)


def resistance(c, v):
    s = np.linalg.norm(v, axis=1)
    eye = np.eye(3)
    derivative = -c * (
        eye * s[:, None, None] + np.einsum("bi,bj->bij", v, v) / np.maximum(1.0e-16, s[:, None, None])
    )
    return -c * s[:, None] * v, derivative


def atmosphere(m, v, w):
    cd, cl, cw, _, _ = tensor(m)
    force, dv = resistance(cd, v)
    moment, dw = resistance(cw, w)
    force += cl * np.cross(w, v)
    jac = np.empty((len(v), 6, 6))
    jac[:, :3, :3] = dv
    jac[:, 3:, 3:] = dw
    jac[:, :3, 3:] = -0.5 * cl * cross_matrix(v)
    jac[:, 3:, :3] = -jac[:, :3, 3:]
    return force, moment, jac


def check_free(m, q, v, clean, stride):
    """Reintegrate all isolated intervals using only the 6D analytical air/gravity law."""
    _, _, _, mass, inertia = tensor(m)
    require(
        m.dof_simplenum[-6] == 6 and m.dof_simplenum[-1] == 1, "Ball must be an independent free joint"
    )
    if not np.any(clean):
        return dict(
            free_intervals=0,
            max_free_delta_v_error_m_s=0.0,
            max_free_spin_error_rad_s=0.0,
            max_free_position_error_m=0.0,
        )
    z = v[:-1, -6:][clean].copy()
    Q = Rotation.from_quat(np.roll(q[:-1, -4:][clean], -1, axis=1))
    p = q[:-1, -7:-4][clean].copy()
    dt = m.opt.timestep
    for i in range(stride):
        W = Q.apply(z[:, 3:])
        air, twist, J = atmosphere(m, z[:, :3], W)
        # For this sphere the compressed inertia pattern drops the off-diagonal terms.
        dv = np.diagonal(J[:, :3, :3], axis1=1, axis2=2)
        z[:, :3] += dt * (air + mass * m.opt.gravity) / (mass - dt * dv)
        dw = dt * Q.inv().apply(twist) / inertia
        z[:, 3:] += dw
        p += dt * z[:, :3]
        Q = Q * Rotation.from_rotvec((z[:, 3:] - 0.5 * dw) * dt)
    err = abs(z - v[1:, -6:][clean])
    return dict(
        free_intervals=int(clean.sum()),
        max_free_delta_v_error_m_s=float(err[:, :3].max(initial=0.0)),
        max_free_spin_error_rad_s=float(err[:, 3:].max(initial=0.0)),
        max_free_position_error_m=float(abs(p - q[1:, -7:-4][clean]).max(initial=0.0)),
    )


def shot(t, q, v, events):
    p = q[:, -7:-4]
    z = p[:, 2]
    hands = [e for e in events if e["type"] in SIDES]
    release = max((e["end_s"] for e in hands), default=0.0)
    off = int(np.clip(np.searchsorted(t, release), 0, len(t) - 1))
    crest = int(np.argmax(z))
    crossings = np.flatnonzero((z[1:] < RIM_CENTRE) & (z[:-1] >= RIM_CENTRE))
    facts = dict(
        apex_m=float(z[crest]),
        apex_s=float(t[crest]),
        release_s=release,
        release_xyz_m=p[off].tolist(),
        release_v_m_s=v[off, -6:-3].tolist(),
        release_spin_rad_s=float(np.linalg.norm(v[off, -3:])),
    )
    passed = False
    if len(crossings):
        i = crossings[0]
        fraction = (z[i] - RIM_CENTRE) / (z[i] - z[i + 1])
        impact = p[i] + fraction * (p[i + 1] - p[i])
        miss = np.linalg.norm(impact[:2] - [HOOP_X, 0])
        # Check the complete passage, not just a single centre point.
        radial = np.linalg.norm(p[:, :2] - [HOOP_X, 0], axis=1)
        clearance = np.hypot(radial - RIM_RADIUS, z - RIM_CENTRE) - RIM_SECTION - BALL_RADIUS
        exit_below = np.flatnonzero((np.arange(len(z)) > i) & (z < RIM_CENTRE - BALL_RADIUS - RIM_SECTION))
        end = exit_below[0] if len(exit_below) else len(z) - 1
        nearest = clearance[off : end + 1].min(initial=5.0)
        passed = (
            off < crest < i < end and len(exit_below) > 0 and miss < RIM_RADIUS - RIM_SECTION - BALL_RADIUS
        )
        facts.update(
            crossing_s=float(t[i] + fraction * (t[i + 1] - t[i])),
            centre_error_m=float(miss),
            crossing_xyz_m=impact.tolist(),
            downward_speed_m_s=float(-v[i, -4]),
            rim_gap_m=float(nearest),
            full_exit_s=float(t[end]),
        )
    omega = world_omega(q[off : off + 1], v[off : off + 1])[0]
    ends = {s: max((e["end_s"] for e in hands if e["type"] == s), default=0.0) for s in SIDES}
    facts.update(
        release_spin_world_rad_s=omega.tolist(),
        backspin_rev_s=float(-omega[1] / (2 * np.pi)),
        release_angle_deg=float(np.degrees(np.arctan2(v[off, -4], np.linalg.norm(v[off, -6:-4])))),
        right_last_s=ends["right"],
        left_last_s=ends["left"],
        guide_lead_ms=1000 * (ends["right"] - ends["left"]),
    )
    checks = dict(
        two_hands=all(
            any(e["type"] == s and e["impulse_Ns"] > 0.05 and e["end_s"] >= release - 0.04 for e in hands)
            for s in SIDES
        ),
        direct=not any(
            e["type"] in ("glass", "rim")
            or (e["type"] == "floor" and e["begin_s"] <= facts.get("crossing_s", np.inf))
            for e in events
        ),
        basket=passed,
    )
    checks.update(
        dominant_release=0.003 < ends["right"] - ends["left"] <= 0.04 + 1.0e-10,
        backspin=omega[1] < 0 and -omega[1] > np.hypot(omega[0], omega[2]),
        high_release=p[off, 2] > 1.32,
    )
    net = [e for e in events if e["type"] == "net"]
    below = np.flatnonzero((np.arange(len(z)) > crest) & (z < RIM_CENTRE - 0.41 - BALL_RADIUS))
    checks["net_exit"] = len(net) > 0 and len(below) > 0 and net[-1]["end_s"] < t[-1] - 0.05
    if len(below):
        facts["net_exit_s"] = float(t[below[0]])
    return checks, facts
