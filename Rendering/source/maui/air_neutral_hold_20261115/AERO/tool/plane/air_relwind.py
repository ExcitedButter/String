#!/usr/bin/env python
"""The air around the plane at kept frames of a coupled run, and the plane's relative wind (S5 Task 4, the controller's request after the first 1.5 s of
the glide round; doc/aero-s4-teaser.md sec. 6.3.5): per frame, the plane's centre of mass, velocity and attitude, the air's velocity in a handful of probes
outside the sheet's own flow, the relative wind and its angle to the chord.

    uv run --project tool/plane python tool/plane/air_relwind.py output/s5/t4/glide 212 232 252 [--json F]

The run is aero_run's (resolved_config.json, surface_<n>.bgeo at every frame, fluid<nnnn>.airdump at the frames asked for: a frame with a dump, and with a
frame before and after it). The plane is the first body: its vertices are the bgeo's first n, in the OBJ's order; its centre of mass is the one the shell
integrates (the vertices' lumped masses with the body's mass_scale, check_glide.load_run) and its velocity the central difference of that centre over the
frames n - 1 and n + 1; its attitude is the best rigid fit of the OBJ (check_glide.kabsch / attitude: the pitch is the nose's elevation, + up).

The air's velocity is the dump's (u, v, w), the velocities on each cell's lower faces, taken as the cell's, over the INTERIOR leaf cells of every level,
averaged with the cells' volumes as weights, in probes that leave out the cells next to the sheet (whose air is the sheet's own flow: the band and the walls):
  centre       the cells within 0.12 m of the centre of mass and at least 0.03 m from every plane vertex (above, below, ahead of and behind the sheet);
  centre_near  within 0.06 m and at least 0.015 m (a nearer, smaller one: the sensitivity to the choice);
  tip_left, tip_right
               a ball of 0.04 m radius around each wing tip pushed 0.04 m outward along the body's side axis, at least 0.02 m from the sheet; the left wing is the
               +y one (plane_a4.obj's wing_left has y > 0, the test checks it), so tip_left is the probe at the plane's +y tip;
  nose, tail   0.05 m beyond the nose and the tail along the chord (ball 0.04 m, at least 0.02 m from the sheet);
  far          0.20 m ahead of the nose along the chord (ball 0.05 m, at least 0.03 m): the air the plane is about to meet.
A probe with no cell is None. The relative wind is v_rel = v_plane - u_air with the centre probe's air (the near and far probes' in `*_near`, `*_far`): its speed,
the effective angle of attack alpha = atan2(-(v_rel . up), v_rel . nose) in the plane's symmetry plane (+: the relative flow meets the chord from below, the nose
above the relative path) and the sideslip asin((v_rel . side) / |v_rel|); the ground-frame angle of attack is check_glide's (the pitch less the path's elevation); the tailwind
is the centre probe's air along the plane's horizontal heading (positive: the air runs ahead with the plane). `jet_axis_u_at_x` is the largest u of the cells within 6 cm of
the dryer's axis (y = z = 1 m) in the column of the plane's x, `height_above_axis` the centre's z less 1 m.

The probes are a first-order estimate of a flow with a shear layer 0.1 m from the core of the jet: the speed they show agrees in sign, not in size, from probe to probe,
and the angle of attack is uncertain by tens of degrees where the relative speed is small (doc sec. 6.3.5).
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (HERE, os.path.join(HERE, "..")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import check_glide as cg  # noqa: E402
from air_dump import read_dump  # noqa: E402  (tool/air_dump.py)
from bgeo import read_frame  # noqa: E402

CENTRE = (0.12, 0.03)          # (radius, clearance from the sheet) of the probes, m
NEAR = (0.06, 0.015)
TIP = (0.04, 0.02)
END = (0.04, 0.02)
FAR = (0.05, 0.03)
TIP_OUT_M = 0.04               # the wing-tip probes sit this far outboard of the tips
END_M = 0.05                   # the nose and tail probes sit this far beyond the ends
FAR_M = 0.20                   # the far probe sits this far ahead of the nose
AXIS_YZ = (1.0, 1.0)           # the dryer's axis (the air's cylinder at (0.6, 1, 1) along +x)
AXIS_R_M = 0.06


def cells(run, frame):
    """The INTERIOR leaf cells of the frame's dump: centres [n, 3] (m), the velocities (u, v, w) [n, 3] (m/s) and the cell sizes [n] (m)."""
    d = read_dump(os.path.join(run, f"fluid{frame:04d}.airdump"))
    ch = d["channels"]
    iu, iv, iw = (ch.index(k) for k in ("u", "v", "w"))
    X, UVW, S = [], [], []
    for (lev, i, j, k), t in d["tiles"].items():
        m = (t["type"] & 0x0F) == 2
        if not m.any():
            continue
        dx = d["h0"] / 2 ** lev
        idx = np.nonzero(m)[0]
        ci, cj, ck = idx // 64, (idx // 8) % 8, idx % 8
        X.append(np.c_[(i * 8 + ci + 0.5) * dx, (j * 8 + cj + 0.5) * dx, (k * 8 + ck + 0.5) * dx])
        UVW.append(np.c_[t["data"][iu][idx], t["data"][iv][idx], t["data"][iw][idx]])
        S.append(np.full(len(idx), dx))
    return np.vstack(X), np.vstack(UVW), np.concatenate(S)


def probe(X, UVW, S, dist, centre, radius, clear):
    """The volume-weighted mean velocity of the cells within `radius` of `centre` and at least `clear` from the sheet (`dist`: each cell's distance to the
    nearest plane vertex), and their count; (None, 0) for a probe with no cell."""
    m = (np.linalg.norm(X - centre, axis=1) <= radius) & (dist >= clear)
    if not m.any():
        return None, 0
    w = S[m] ** 3
    return (UVW[m] * w[:, None]).sum(0) / w.sum(), int(m.sum())


def effective_alpha(v_rel, nose, up):
    """The angle of attack (deg) of the relative velocity `v_rel` in the plane's symmetry plane: + when the flow meets the chord from below."""
    return float(np.degrees(np.arctan2(-(v_rel @ up), v_rel @ nose)))


def analyse(run, frame, cache=None):
    """The frame's numbers as a dict (the module's docstring); `cache` is check_glide.load_run(run) (read once for several frames)."""
    cfg, body, V, F, mv = cache or cg.load_run(run)
    n = len(V)
    mm = mv / mv.sum()
    dt = float(cfg["simulation"]["dt"])
    P = np.asarray(read_frame(run, frame)[0])[:n]
    Pa, Pb = np.asarray(read_frame(run, frame - 1)[0])[:n], np.asarray(read_frame(run, frame + 1)[0])[:n]
    com = mm @ P
    v = (mm @ Pb - mm @ Pa) / (2.0 * dt)
    R, _, _ = cg.kabsch(V, P)
    pitch, yaw, roll = cg.attitude(R)
    nose, side, up = R[:, 0], R[:, 1], R[:, 2]
    tip_left, tip_right = P[V[:, 1].argmax()], P[V[:, 1].argmin()]       # +y is the plane's left (plane_a4.obj's wing_left)
    nose_p, tail_p = P[V[:, 0].argmax()], P[V[:, 0].argmin()]
    X, UVW, S = cells(run, frame)
    dist = cKDTree(P).query(X)[0]
    u_c, n_c = probe(X, UVW, S, dist, com, *CENTRE)
    u_cn, n_cn = probe(X, UVW, S, dist, com, *NEAR)
    u_l, n_l = probe(X, UVW, S, dist, tip_left + TIP_OUT_M * side, *TIP)
    u_r, n_r = probe(X, UVW, S, dist, tip_right - TIP_OUT_M * side, *TIP)
    u_n, n_n = probe(X, UVW, S, dist, nose_p + END_M * nose, *END)
    u_t, n_t = probe(X, UVW, S, dist, tail_p - END_M * nose, *END)
    u_f, n_f = probe(X, UVW, S, dist, nose_p + FAR_M * nose, *FAR)

    def rel(u):
        if u is None:
            return None, None
        w = v - u
        return float(np.linalg.norm(w)), effective_alpha(w, nose, up)

    sp_c, al_c = rel(u_c)
    sp_n, al_n = rel(u_cn)
    sp_f, al_f = rel(u_f)
    sideslip = None
    if u_c is not None and sp_c > 0.0:
        sideslip = float(np.degrees(np.arcsin(np.clip(((v - u_c) @ side) / sp_c, -1.0, 1.0))))
    gamma = float(np.degrees(np.arctan2(v[2], np.hypot(v[0], v[1]))))        # the path's elevation
    head = np.array([v[0], v[1], 0.0])
    head /= max(np.linalg.norm(head), 1e-12)
    colm = (np.abs(X[:, 0] - com[0]) <= S / 2) & (np.hypot(X[:, 1] - AXIS_YZ[0], X[:, 2] - AXIS_YZ[1]) <= AXIS_R_M)
    lst = lambda a: None if a is None else [float(x) for x in a]               # noqa: E731
    return dict(frame=int(frame), t=frame * dt, com=lst(com), v=lst(v), speed=float(np.linalg.norm(v)), pitch=pitch, yaw=yaw, roll=roll,
                u_centre=lst(u_c), u_centre_near=lst(u_cn), u_tip_left=lst(u_l), u_tip_right=lst(u_r), u_nose=lst(u_n), u_tail=lst(u_t),
                u_far=lst(u_f), cells=dict(centre=n_c, centre_near=n_cn, tip_left=n_l, tip_right=n_r, nose=n_n, tail=n_t, far=n_f),
                v_rel_speed=sp_c, alpha_eff=al_c, v_rel_near_speed=sp_n, alpha_eff_near=al_n, v_rel_far_speed=sp_f, alpha_eff_far=al_f,
                sideslip=sideslip, alpha_ground=float(pitch - gamma), path_below_horizon=-gamma,
                tailwind=None if u_c is None else float(u_c @ head),
                jet_axis_u_at_x=float(UVW[colm, 0].max()) if colm.any() else float("nan"), height_above_axis=float(com[2] - AXIS_YZ[1]),
                nose_dir=lst(nose))


def report_line(r):
    f3 = lambda a: "n/a" if a is None else "(%.2f, %.2f, %.2f)" % tuple(a)        # noqa: E731
    f1 = lambda a, fmt="%+.1f": "n/a" if a is None else fmt % a                  # noqa: E731
    return (f"frame {r['frame']} (t = {r['t']:.3f} s): com ({r['com'][0]:.3f}, {r['com'][1]:.3f}, {r['com'][2]:.3f}) v ({r['v'][0]:.2f}, {r['v'][1]:.2f}, "
            f"{r['v'][2]:.2f}) = {r['speed']:.2f} m/s, {r['path_below_horizon']:.1f} deg below the horizon; pitch {r['pitch']:+.1f} roll {r['roll']:+.1f} "
            f"yaw {r['yaw']:+.1f}\n"
            f"   air u: centre {f3(r['u_centre'])}, left tip {f3(r['u_tip_left'])}, right tip {f3(r['u_tip_right'])}, ahead of the nose {f3(r['u_nose'])}, "
            f"behind the tail {f3(r['u_tail'])}, 0.20 m ahead {f3(r['u_far'])}; nearer centre probe {f3(r['u_centre_near'])}\n"
            f"   relative wind: v_rel {f1(r['v_rel_speed'], '%.2f')} m/s, alpha_eff {f1(r['alpha_eff'])} deg (nearer probe {f1(r['v_rel_near_speed'], '%.2f')} m/s, "
            f"{f1(r['alpha_eff_near'])}; 0.20 m ahead {f1(r['v_rel_far_speed'], '%.2f')} m/s, {f1(r['alpha_eff_far'])}), ground-frame alpha "
            f"{r['alpha_ground']:+.1f}, sideslip {f1(r['sideslip'])}; tailwind {f1(r['tailwind'], '%+.2f')} m/s; the jet's axial u at the plane's x "
            f"{r['jet_axis_u_at_x']:.2f} m/s, the plane {r['height_above_axis']:+.3f} m from the axis")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's directory (resolved_config.json, surface_<n>.bgeo, fluid<nnnn>.airdump)")
    ap.add_argument("frames", type=int, nargs="+", help="frames with a dump (and a frame before and after)")
    ap.add_argument("--json", default=None, help="write the numbers (a list, one dict per frame) here")
    a = ap.parse_args(argv)
    cache = cg.load_run(a.run)
    rows = []
    for f in a.frames:
        rows.append(analyse(a.run, f, cache))
        print(report_line(rows[-1]))
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(rows, fh, indent=1)
            fh.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
