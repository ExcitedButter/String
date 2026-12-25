"""Thumb-index pinch poses by inverse kinematics on the hand model: joint angles that put the two pad centres a given gap
apart, facing each other."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import numpy as np
import mujoco
from scipy.optimize import least_squares
from String_World_Solver.Tactile.mujoco import tm

J = ["thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP", "index_MCP_FE", "index_MCP_AA", "index_PIP", "index_DIP"]
_cache = {}
_scratch = {}


def _pads(m, hand, d):
    out = []
    for i in (0, 1):
        O, U = hand.rays(d, i); k = np.argmin(np.linalg.norm(O - O.mean(0), axis=1)); n = -U.mean(0); out.append((O[k], n / np.linalg.norm(n)))
    return out


def solve(m, hand, gap, x0=None):
    """Joint dict for a pinch of width `gap` (m) with the base at zero, the pinch centre and the pinch axis (thumb -> index) in the hand's rest frame."""
    key = round(gap, 5)
    if key in _cache: return _cache[key]
    d = mujoco.MjData(m); lo = np.array([m.jnt_range[m.dof_jntid[hand.qadr[j]] if False else mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "right_" + j)][0] for j in J])
    hi = np.array([m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "right_" + j)][1] for j in J])

    k = J.index("index_MCP_AA"); lo[k], hi[k] = -0.03, 0.03        # the index stays in its own plane: spread toward the middle finger, it is stopped by it

    def fk(q):
        d.qpos[:] = 0
        for j, v in zip(J, q): d.qpos[hand.qadr[j]] = v
        mujoco.mj_kinematics(m, d); return _pads(m, hand, d)

    def res(q):
        (pt, nt), (pi, ni) = fk(q)
        return np.r_[(pi - pt) - gap * nt, (nt + ni) * 0.01, 0.002 * (q - x0g)]       # index pad `gap` along the thumb's normal; pads face each other; stay near the guess

    x0g = np.clip(np.array([1.2, 0.0, 0.3, 0.0, 0.3, 0.7, 0.0, 0.6, 0.3]) if x0 is None else x0, lo + 1e-3, hi - 1e-3)
    best = None
    for seed in range(6):
        g = x0g if seed == 0 else np.clip(x0g + np.random.default_rng(seed).normal(0, 0.3, len(J)), lo + 1e-3, hi - 1e-3)
        r = least_squares(res, g, bounds=(lo, hi))
        if best is None or r.cost < best.cost: best = r
    (pt, nt), (pi, ni) = fk(best.x)
    out = (dict(zip(J, best.x)), (pt + pi) / 2, (pi - pt) / np.linalg.norm(pi - pt), dict(gap=float(np.linalg.norm(pi - pt)), facing=float(nt @ ni), x=best.x))
    _cache[key] = out; return out


def frame(c, ax, axis_world=(1, 0, 0), approach_world=(0, 0, -1)):
    """Base rotation that turns the pinch axis onto `axis_world` and the direction hand -> pinch centre as close to `approach_world` as that allows."""
    a = ax / np.linalg.norm(ax); c0 = c - np.array([0, 0.15, 0]); b = c0 - (c0 @ a) * a; b /= np.linalg.norm(b)
    e1 = np.asarray(axis_world, float); e1 /= np.linalg.norm(e1); e2 = np.asarray(approach_world, float); e2 = e2 - (e2 @ e1) * e1; e2 /= np.linalg.norm(e2)
    return np.stack([e1, e2, np.cross(e1, e2)], 1) @ np.stack([a, b, np.cross(a, b)], 1).T


def rpy(R):
    """Angles of the base joints (rotation about x, then y, then z of the moving frame): R = Rx Ry Rz."""
    return np.arctan2(-R[1, 2], R[2, 2]), np.arcsin(np.clip(R[0, 2], -1, 1)), np.arctan2(-R[0, 1], R[0, 0])


def targets(m, hand, q, R, centre):
    """Base and finger targets that put the pinch centre of joint set q at `centre` with base rotation R."""
    d = _scratch.get(id(m)) or _scratch.setdefault(id(m), mujoco.MjData(m)); r, p, y = rpy(R); d.qpos[:] = m.qpos0   # one scratch state per model
    for j, v in dict(q, roll=r, pitch=p, yaw=y).items(): d.qpos[hand.qadr[j]] = v
    mujoco.mj_kinematics(m, d); (pt, nt), (pi, ni) = _pads(m, hand, d); off = np.asarray(centre) - (pt + pi) / 2
    return dict(q, x=off[0], y=off[1], z=off[2], roll=r, pitch=p, yaw=y)
