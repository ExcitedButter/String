"""The scripted key grasp of the Sharpa hand: a lateral ("key") pinch, the thumb's pad against the radial side of the index finger's
middle phalanx with the key's bow between them. Everything in cm. The key frame (origin at the blade tip, +Y along the blade toward
the tip, X across the width, Z through the thickness) is fixed in the hand_wrist link's frame."""
import os, sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
LB, BOW_L, BOW_W, BOW_T, TB, WB = 5.5, 4.0, 4.0, 0.8, 0.44, 1.6
THUMB_PT = (2.3, 0.5, 0.0); MP_X = 1.8; HALF_W = 0.8   # the index MP link's lateral half-width used as the first guess of its side surface


def hand_shape(k, z, curl=1.35, sign=None):
    J = k.jidx; q = np.zeros(k.n_q)
    for n, v in zip(("thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP", "index_MCP_FE", "index_PIP"), z): q[J[n]] = v
    q[J["index_DIP"]] = 0.6 * q[J["index_PIP"]]
    for f in ("middle", "ring", "pinky"):
        q[J[f + "_MCP_FE"]] = curl; q[J[f + "_PIP"]] = curl; q[J[f + "_DIP"]] = 0.6 * curl
    return q


def link_pts(k, px, fk, links):
    return np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in px.verts.items() if any(k.names[b].startswith(l) for l in links)])


def solve_grasp(k, px, gap=0.03, verbose=True):
    """Hand joints (left hand, arm at zero) and the key frame in the wrist frame. The thumb pad and the index's side are calibrated on
    the link meshes so that each surface is `gap` cm off its bow face."""
    J = k.jidx; bt, bI, bw = k.b("thumb_DP"), k.b("index_MP"), k.b("hand_wrist")
    vv = [J[n] for n in ("thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP", "index_MCP_FE", "index_PIP")]
    lo, hi = k.lo[vv] + 0.03, k.hi[vv] - 0.03; z = np.radians([29, 18, 25, -7, 2, 49, 16.0]); T = BOW_T + 2 * gap; off = 0.0
    for it in range(8):
        def res(z_):
            fk = k.fk(hand_shape(k, z_)); pT = fk.point(bt, THUMB_PT); nI = -fk.R[bI][:, 2]; pI = fk.point(bI, (MP_X, 0, 0)) + HALF_W * nI; nT = fk.R[bt][:, 1]
            return np.r_[pT - pI - (T + off) * nI, 0.5 * (nT + nI), 0.02 * (z_ - z)]
        z = least_squares(res, z, bounds=(lo, hi)).x; q = hand_shape(k, z); fk = k.fk(q); Rw, pw = fk.R[bw], fk.p[bw]
        n = -fk.R[bI][:, 2]                                                    # pinch normal: from the index's side toward the thumb
        # key frame in the world (arm at zero), then in the wrist frame
        Yk = Rw[:, 2] - n * (Rw[:, 2] @ n); Yk /= np.linalg.norm(Yk); Zk = n; Xk = np.cross(Yk, Zk); Rk = np.c_[Xk, Yk, Zk]
        # the index's real side surface and the thumb's real pad surface along n, inside the bow's footprint
        pI0 = fk.point(bI, (MP_X, 0, 0)); cen0 = fk.point(bt, THUMB_PT)
        def in_bow(P, c): d = (P - c) @ Rk; return (np.abs(d[:, 0]) < BOW_W / 2) & (np.abs(d[:, 1]) < BOW_L / 2)
        Pi = link_pts(k, px, fk, ("index_",)); Pt = link_pts(k, px, fk, ("thumb_",))
        s_i = ((Pi[in_bow(Pi, cen0)] - pI0) @ n).max()                          # index surface height along n
        s_t = ((Pt[in_bow(Pt, cen0)] - pI0) @ n).min()                          # thumb surface height along n
        mid = 0.5 * (s_i + s_t); e = (s_t - s_i) - T
        if verbose: print("  grasp calibration %d: index side at %.3f, thumb pad at %.3f cm along n -> opening %.3f (want %.3f)" % (it, s_i, s_t, s_t - s_i, T))
        if abs(e) < 0.003: break
        off -= e
    cen = cen0 - n * ((cen0 - pI0) @ n) + n * mid                                # bow centre: under the thumb pad, mid-way between the surfaces
    tip = cen + Yk * (LB + BOW_L / 2)
    Tk = np.eye(4); Tk[:3, :3] = Rw.T @ Rk; Tk[:3, 3] = Rw.T @ (tip - pw)
    return q, Tk, dict(z_deg=np.degrees(z).tolist(), opening=float(s_t - s_i), n_wrist=(Rw.T @ n).tolist())
