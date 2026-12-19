"""Scripted lateral ("key") pinch of the Sharpa hand for the button task: the thumb's pad against the radial side of the index finger's
middle phalanx, with a flat thing of thickness T between them (the stud's handle: 8 mm; panel B's cloth: ~1 mm). Adapted from
keylock/hand/grasp.py (same solver, the dimensions are arguments). Everything in cm.

The grasp frame G (returned in the hand_wrist link's frame): origin mid-way between the two surfaces under the thumb pad,
Z = pinch normal (from the index's side toward the thumb), Y = the wrist's z axis made perpendicular to Z (roughly "out of the hand"),
X = Y x Z."""
import os, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
THUMB_PT = (2.3, 0.5, 0.0); MP_X = 1.8; HALF_W = 0.8   # the index MP link's lateral half-width used as the first guess of its side surface
Z0_DEG = [29, 18, 25, -7, 2, 49, 16.0]


def hand_shape(k, z, curl=1.35):
    J = k.jidx; q = np.zeros(k.n_q)
    for n, v in zip(("thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP", "index_MCP_FE", "index_PIP"), z): q[J[n]] = v
    q[J["index_DIP"]] = 0.6 * q[J["index_PIP"]]
    for f in ("middle", "ring", "pinky"):
        q[J[f + "_MCP_FE"]] = curl; q[J[f + "_PIP"]] = curl; q[J[f + "_DIP"]] = 0.6 * curl
    return q


def link_pts(k, px, fk, links):
    return np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in px.verts.items() if any(k.names[b].startswith(l) for l in links)])


def solve_grasp(k, px, thick, gap=0.05, foot=(1.6, 2.8), curl=1.35, verbose=True):
    """Hand joints (left hand, arm at zero) and the grasp frame in the wrist frame. The thumb pad and the index's side are calibrated on
    the link meshes so that each surface is `gap` cm off its face of the held thing, inside the footprint foot = (X, Y) extent."""
    J = k.jidx; bt, bI, bw = k.b("thumb_DP"), k.b("index_MP"), k.b("hand_wrist")
    vv = [J[n] for n in ("thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP", "index_MCP_FE", "index_PIP")]
    lo, hi = k.lo[vv] + 0.03, k.hi[vv] - 0.03; z = np.radians(Z0_DEG); T = thick + 2 * gap; off = 0.0
    for it in range(10):
        def res(z_):
            fk = k.fk(hand_shape(k, z_, curl)); pT = fk.point(bt, THUMB_PT); nI = -fk.R[bI][:, 2]; pI = fk.point(bI, (MP_X, 0, 0)) + HALF_W * nI; nT = fk.R[bt][:, 1]
            return np.r_[pT - pI - (T + off) * nI, 0.5 * (nT + nI), 0.02 * (z_ - z)]
        z = least_squares(res, z, bounds=(lo, hi)).x; q = hand_shape(k, z, curl); fk = k.fk(q); Rw, pw = fk.R[bw], fk.p[bw]
        n = -fk.R[bI][:, 2]                                                    # pinch normal: from the index's side toward the thumb
        Yk = Rw[:, 2] - n * (Rw[:, 2] @ n); Yk /= np.linalg.norm(Yk); Zk = n; Xk = np.cross(Yk, Zk); Rk = np.c_[Xk, Yk, Zk]
        pI0 = fk.point(bI, (MP_X, 0, 0)); cen0 = fk.point(bt, THUMB_PT)
        def in_foot(P, c): d = (P - c) @ Rk; return (np.abs(d[:, 0]) < foot[0] / 2) & (np.abs(d[:, 1]) < foot[1] / 2)
        Pi = link_pts(k, px, fk, ("index_",)); Pt = link_pts(k, px, fk, ("thumb_",))
        s_i = ((Pi[in_foot(Pi, cen0)] - pI0) @ n).max()                          # index surface height along n
        s_t = ((Pt[in_foot(Pt, cen0)] - pI0) @ n).min()                          # thumb surface height along n
        mid = 0.5 * (s_i + s_t); e = (s_t - s_i) - T
        if verbose: print("  grasp calibration %d: index side at %.3f, thumb pad at %.3f cm along n -> opening %.3f (want %.3f)" % (it, s_i, s_t, s_t - s_i, T))
        if abs(e) < 0.003: break
        off -= e
    cen = cen0 - n * ((cen0 - pI0) @ n) + n * mid                                # grasp centre: under the thumb pad, mid-way between the surfaces
    Tg = np.eye(4); Tg[:3, :3] = Rw.T @ Rk; Tg[:3, 3] = Rw.T @ (cen - pw)
    return q, Tg, dict(z_deg=np.degrees(z).tolist(), opening=float(s_t - s_i), n_wrist=(Rw.T @ n).tolist())


def open_thumb(k, q, deg=25.0):
    """The same hand shape with the thumb lifted off (CMC flexion reduced, IP straightened)."""
    q = q.copy(); J = k.jidx
    q[J["thumb_CMC_FE"]] = max(q[J["thumb_CMC_FE"]] - np.radians(deg), k.lo[J["thumb_CMC_FE"]] + 0.03)
    return q
