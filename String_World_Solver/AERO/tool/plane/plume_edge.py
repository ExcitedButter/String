#!/usr/bin/env python
"""The plume's measured edge (S8 Task 8d, ruling R32 (b)): from the air dumps of the crossing scan's h100 run, at frames with the jet
steady before the plane arrives, the radius from the jet's axis at which the speed falls below a threshold (1.0 m/s), for every
station x downstream of the outlet (every 0.05 m to 1.3 m), and the curve shifted by the rig's s (the rig's plume is the same jet
moved 0.20 m along its axis, R29 (a)). The dryer's arm's keep-out from the jet is this edge plus 0.05 m (R32 (b)), no longer the
fixed 0.15 / 0.16 m from the axis; the thrower's rules are unchanged.

    uv run --frozen --project tool/plane python -X utf8 tool/plane/plume_edge.py --run D:/Github/aero_solver/output/s8/cross/h100 \
        --frames 100 120 136 --shift 0.20 --out asset/aero/plume_edge_rig.json

The measurement: each dump's interior leaf cells (type & 0x0F == 2) at every level, their centres and the speed |(u, v, w)| of the
lower-face velocities (tool/air_dump.py); a probe point's speed is the finest leaf cell's containing it. At each station x (the
scan's coordinates: from the outlet x = 0.675 in steps of DX to 1.3 m downstream) the probes lie on N_AZIMUTH rays from the axis
(y = z = 1) in the y-z plane, every DR from the axis to R_MAX; the ray's edge is the first probe radius, scanning outward from the
axis, at which the speed falls below the threshold (the plume's own contiguous core; air moving at the threshold farther out and
apart from it - the held plane's own air at 0.35 m from the axis, the thrust's wake later - is counted and reported, not an edge);
the station's edge is the largest over the rays (the plume is not round: the conservative side); a station whose centreline is
below the threshold has no edge (null; the curve then holds the last edge found, stated). Per frame the curve is recorded; the
rule's curve is the envelope (the largest edge per station over the frames given), so that a frame's flapping does not thin the
bound. The output (JSON) carries the run, the frames and their times, the threshold, the probe grid, the per-frame curves, the
envelope, and the rig's curve: x + shift with the same radii. Read-only on the run; CPU only.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.join(HERE, "..")):
    if p not in sys.path:
        sys.path.insert(0, p)
from air_dump import read_dump  # noqa: E402
import gen_throw_motion as gtm  # noqa: E402

THRESHOLD = 1.0                  # m/s: the edge is where the speed falls below this
DX = 0.05                        # m: the stations' spacing downstream of the outlet
X_TO = 1.3                       # m: the last station's distance from the outlet (the scan's crossing is 1.29 m from it)
DR = 0.005                       # m: the probes' spacing along a ray
R_MAX = 0.40                     # m: the rays' length
N_AZIMUTH = 8                    # the rays round the axis
FRAME_DT = 0.005                 # s: a dump's frame number times this is its time (the scenes' 5 ms frames)
TILE = 8                         # cells per tile side (AIRDUMP1)


def leaf_lookup(path):
    """The dump's interior leaf cells as a per-level lookup: {level: (sorted keys, speed)}, with h0 and the levels."""
    d = read_dump(path)
    ch = d["channels"]
    iu, iv, iw = ch.index("u"), ch.index("v"), ch.index("w")
    levels = {}
    for (lev, i, j, k), t in d["tiles"].items():
        m = (t["type"] & 0x0F) == 2
        if not m.any():
            continue
        idx = np.nonzero(m)[0]
        ci, cj, ck = idx // (TILE * TILE), (idx // TILE) % TILE, idx % TILE
        I, J, K = i * TILE + ci, j * TILE + cj, k * TILE + ck
        key = (I.astype(np.int64) << 42) | (J.astype(np.int64) << 21) | K.astype(np.int64)
        sp = np.sqrt(t["data"][iu][idx] ** 2 + t["data"][iv][idx] ** 2 + t["data"][iw][idx] ** 2)
        levels.setdefault(lev, ([], []))
        levels[lev][0].append(key)
        levels[lev][1].append(sp.astype(np.float64))
    out = {}
    for lev, (keys, sps) in levels.items():
        keys, sps = np.concatenate(keys), np.concatenate(sps)
        order = np.argsort(keys)
        out[lev] = (keys[order], sps[order])
    return out, float(d["h0"]), sorted(out)


def speeds_at(lookup, h0, levels, P):
    """The speed in the finest interior leaf cell containing each probe (NaN where no leaf holds it)."""
    P = np.asarray(P, float)
    out = np.full(len(P), np.nan)
    todo = np.ones(len(P), bool)
    for lev in sorted(levels, reverse=True):
        keys, sps = lookup[lev]
        dx = h0 / 2 ** lev
        ijk = np.floor(P[todo] / dx).astype(np.int64)
        q = (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]
        pos = np.searchsorted(keys, q)
        pos = np.minimum(pos, len(keys) - 1)
        hit = keys[pos] == q
        where = np.flatnonzero(todo)
        out[where[hit]] = sps[pos[hit]]
        todo[where[hit]] = False
        if not todo.any():
            break
    return out


def edge_curve(lookup, h0, levels, stations, threshold=THRESHOLD, dr=DR, r_max=R_MAX, n_az=N_AZIMUTH):
    """Per station: the centreline speed, the edge radius per ray and the station's edge (the largest ray's), m; None where the
    centreline is below the threshold."""
    radii = np.arange(0.0, r_max + 1e-9, dr)
    phis = np.arange(n_az) * (2.0 * np.pi / n_az)
    rows = []
    for x in stations:
        P = np.array([[x, gtm.JET_Y + r * np.cos(ph), gtm.JET_Z + r * np.sin(ph)] for ph in phis for r in radii])
        s = speeds_at(lookup, h0, levels, P).reshape(n_az, len(radii))
        centre = float(np.nanmax(s[:, 0])) if np.isfinite(s[:, 0]).any() else None
        per_ray, apart = [], 0
        for a in range(n_az):
            above = s[a] >= threshold                       # NaN (no air cell: a solid, the box's outside) counts as below
            if not above[0]:
                per_ray.append(None)
                apart += int(above.sum())
                continue
            below = np.flatnonzero(~above)
            i0 = int(below.min()) if len(below) else len(radii) - 1
            per_ray.append(float(radii[i0]))
            apart += int(above[i0:].sum())
        got = [r for r in per_ray if r is not None]
        rows.append(dict(x_m=float(x), centre_speed_m_s=centre, edge_per_ray_m=per_ray, edge_m=(max(got) if got else None),
                         rays_with_edge=len(got), probes_at_threshold_apart=apart, nan_probes=int(np.isnan(s).sum())))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True, help="the run's directory with fluidNNNN.airdump (read-only)")
    ap.add_argument("--frames", type=int, nargs="+", required=True, help="the dumps' frame numbers (fluid%%04d.airdump)")
    ap.add_argument("--threshold", type=float, default=THRESHOLD, help="m/s (default %g)" % THRESHOLD)
    ap.add_argument("--shift", type=float, required=True, help="the rig's jet shift s, m: the rig's curve is x + s (R29 (a))")
    ap.add_argument("--dx", type=float, default=DX)
    ap.add_argument("--x-to", type=float, default=X_TO, help="the last station's distance downstream of the outlet, m (default %g)" % X_TO)
    ap.add_argument("--out", required=True, help="the record (JSON)")
    a = ap.parse_args(argv)
    t0 = time.time()
    stations = [round(gtm.OUTLET_X + i * a.dx, 6) for i in range(int(round(a.x_to / a.dx)) + 1)]
    frames = []
    for fr in a.frames:
        path = os.path.join(a.run, f"fluid{fr:04d}.airdump")
        lookup, h0, levels = leaf_lookup(path)
        rows = edge_curve(lookup, h0, levels, stations, a.threshold)
        frames.append(dict(frame=fr, t_s=fr * FRAME_DT, h0_m=h0, levels=levels, finest_cell_m=h0 / 2 ** max(levels), rows=rows))
        print("frame %d (t = %.2f s): edges " % (fr, fr * FRAME_DT)
              + " ".join("-" if r["edge_m"] is None else "%.3f" % r["edge_m"] for r in rows) + f"  ({time.time() - t0:.0f} s)", flush=True)
    env, held, last = [], [], None
    for i, x in enumerate(stations):
        es = [f["rows"][i]["edge_m"] for f in frames if f["rows"][i]["edge_m"] is not None]
        if es:
            last = max(es)
            env.append(last)
            held.append(False)
        else:
            env.append(last)
            held.append(True)
    print("envelope: " + " ".join("-" if e is None else "%.3f" % e for e in env))
    rec = dict(
        generator="tool/plane/plume_edge.py", ruling="S8 Task 8d, R32 (b)", run=os.path.abspath(a.run).replace("\\", "/"),
        threshold_m_s=a.threshold, frame_dt_s=FRAME_DT, probe=dict(dx_m=a.dx, dr_m=DR, r_max_m=R_MAX, n_azimuth=N_AZIMUTH,
                                                                  edge_rule="per ray the first probe radius outward from the axis below the "
                                                                            "threshold (the contiguous core; air at the threshold apart from it "
                                                                            "is counted in probes_at_threshold_apart, not an edge); per station "
                                                                            "the largest ray; per station over the frames the largest (the envelope)"),
        scan=dict(outlet_x_m=gtm.OUTLET_X, x_m=stations, envelope_edge_m=env, envelope_held=held,
                  note="the crossing scan's run: the jet at the record's place (the outlet x = 0.675); held: no frame had the centreline at "
                       "the threshold there, the last edge upstream is carried"),
        frames=frames,
        rig=dict(shift_m=a.shift, outlet_x_m=gtm.OUTLET_X + a.shift, x_m=[round(x + a.shift, 6) for x in stations], edge_radius_m=env,
                 keep_out_margin_m=0.05,
                 note="the rig's plume is the same jet moved shift_m along its axis (R29 (a)): the curve at x + shift_m; the dryer's arm's "
                      "keep-out is edge_radius_m + keep_out_margin_m at the link's x (pose_dryer_arm.PlumeEdge), held constant beyond the "
                      "last station, no rule upstream of the outlet"))
    with open(a.out, "w", encoding="ascii", newline="\n") as f:
        json.dump(rec, f, indent=1)
        f.write("\n")
    print(f"wrote {a.out} in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
