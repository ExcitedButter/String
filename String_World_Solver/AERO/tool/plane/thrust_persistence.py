#!/usr/bin/env python
"""How long a crease's change lasts, from a throw's run (doc/aero-s4-teaser.md sec. 2: the "lasting" values).

    uv run --project tool/plane python tool/plane/thrust_persistence.py output/s4/teaser_shell_only [--t0 0.7 --t1 0.95]

Per crease over the window [t0, t1] (default the thrust, 0.7-0.95 s), frame by frame as check_creases.py measures it,
the largest |change| of the crease's hinges from their rest angles (wrapped into [-180, 180) deg); the verdicts of
check_creases.py use that per-frame maximum. Printed: its largest value and frame, the frames beyond --bound (10 deg,
the thrust's), and the largest LASTING change, the running median of three consecutive frames (two at the window's
ends), in which a one-frame spike drops out: reported beside the verdict, not part of it. Also the rest pairs within
the scene's xi + d_hat (twice the body's contact thickness, plus d_hat): their nearest distance at the window's start,
the first frame it falls, and the first frame all of them are beyond 0.9 (xi + d_hat).

The rest angles are the record's mesh (--plane, default asset/aero/plane_a4.json): a run made on another plane (fix
rounds 1-3 ran the generator's mesh, before the relaxation) is measured against that plane's record.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_creases as cc  # noqa: E402
import panel_mesh as pm  # noqa: E402
from bgeo import read_frame  # noqa: E402


def lasting(series):
    """The running median of three consecutive values (two at the ends): a one-frame spike drops out."""
    s = np.asarray(series, float)
    return np.array([np.median(s[max(0, i - 1):i + 2]) for i in range(len(s))])


def analyse(run, plane_json, t0, t1, bound=10.0):
    with open(os.path.join(run, "resolved_config.json")) as f:
        cfg = json.load(f)
    dt = float(cfg["simulation"]["dt"])
    reach = 2.0 * float(cfg["bodies"][0]["thickness"]) + float(cfg["contact"]["d_hat"])
    V, F, rec = cc.load_plane(plane_json)
    n = len(V)
    creases, _ = cc.crease_hinges(F, rec)
    rest = {k: np.degrees(pm.hinge_angles(V, H)) for k, H in creases.items()}
    P0 = cc.rest_pairs(V, F, reach)
    frames = list(range(int(round(t0 / dt)), int(round(t1 / dt)) + 1))
    series = {k: [] for k in creases}
    nearest = []
    for f in frames:
        X = read_frame(run, f)[0][:n]
        for k, H in creases.items():
            series[k].append(float(np.abs(cc.wrap_deg(np.degrees(pm.hinge_angles(X, H)) - rest[k])).max()))
        if len(P0["v"]) or len(P0["ea"]):
            dvt, dee = cc.pair_distances(X, F, P0)
            nearest.append(float(np.concatenate([dvt, dee]).min()))
    out = dict(run=run, dt=dt, frames=[frames[0], frames[-1]], window_s=[t0, t1], bound_deg=bound, creases={})
    for k, s in series.items():
        s = np.array(s)
        med = lasting(s)
        i, j = int(np.argmax(s)), int(np.argmax(med))
        out["creases"][k] = dict(max_abs_change_deg=float(s[i]), at_frame=frames[i],
                                 frames_beyond_bound=int((s > bound).sum()),
                                 lasting_deg=float(med[j]), lasting_frame=frames[j])
    if nearest:
        v = np.array(nearest)
        out["rest_pairs"] = dict(
            reach_m=reach, count=int(len(P0["v"]) + len(P0["ea"])), nearest_at_start_m=float(v[0]),
            first_closer_frame=next((frames[i] for i in range(1, len(v)) if v[i] < v[0] - 2e-6), None),
            all_beyond_frame=next((frames[i] for i in range(len(v)) if v[i] > 0.9 * reach), None))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's output directory (surface_<n>.bgeo, resolved_config.json)")
    ap.add_argument("--plane", default=os.path.join(cc.ASSET, "plane_a4.json"), help="the plane's record")
    ap.add_argument("--t0", type=float, default=0.7, help="the window's start, s (default 0.7: the thrust)")
    ap.add_argument("--t1", type=float, default=0.95, help="the window's end, s (default 0.95: t_r)")
    ap.add_argument("--bound", type=float, default=10.0, help="the bound counted against, deg (default 10)")
    ap.add_argument("--json", default=None, help="write the numbers to this JSON file")
    a = ap.parse_args(argv)
    out = analyse(a.run, a.plane, a.t0, a.t1, a.bound)
    print(f"{a.run}: frames {out['frames'][0]}-{out['frames'][1]} ({a.t0}-{a.t1} s, dt {out['dt']:g} s)")
    print(f"{'crease':18s} {'max':>7s} {'frame':>5s} {'frames>' + format(a.bound, 'g'):>10s} {'lasting (frame)':>18s}")
    for k, c in out["creases"].items():
        print(f"{k:18s} {c['max_abs_change_deg']:7.2f} {c['at_frame']:5d} {c['frames_beyond_bound']:10d} "
              f"{c['lasting_deg']:10.2f} ({c['lasting_frame']})")
    rp = out.get("rest_pairs")
    if rp:
        print(f"the {rp['count']} rest pairs within {rp['reach_m'] * 1e3:g} mm: nearest {rp['nearest_at_start_m'] * 1e3:.4f}"
              f" mm at the start, first closer at frame {rp['first_closer_frame']}, all beyond "
              f"{0.9 * rp['reach_m'] * 1e3:g} mm from frame {rp['all_beyond_frame']}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
