#!/usr/bin/env python
"""The deform maps of a run against what the solver did in it. Best on a run saved at every step.
  python tests/test_against_solver.py <run_dir> <tacmap.npz>

References computed here, none of them through the ray caster:
  gap     r + offset - distance(string axis, fingertip collider): what the string module's penalty acts on (exact
          point-to-triangle distances; at the nodes, where the solver evaluates it, and along the whole axis)
  kink    T |t_after - t_before|: the force a string under tension T needs to hold its bend at the finger"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, csv, os, sys
import numpy as np
from scipy.stats import spearmanr
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from String_World.sensors.tactile.backends.fem.hand import load_run
from String_World.sensors.tactile.tacmap import point_mesh_distance
from String_World.sensors.tactile.backends.fem.tactile_from_run import sense_step, string_chains, REACH

FAILED = []


def check(name, ok, detail=""):
    print("%s  %-60s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok: FAILED.append(name)


def references(run_dir, step, smeta, hand, tip, k, shift=0.0):
    """Node gap (m, per node in contact), deepest axis gap (m), kink force (N), the string's direction at the finger and the
    axis point nearest the collider (world)."""
    s = smeta["strings"][k]; off = smeta["contact"]["offset"]; r = s["radius"]
    nodes = np.load(os.path.join(run_dir, "strings_%d.npy" % step)).astype(np.float64)[s["first"]: s["first"] + s["n"]]
    v, f = tip.collider(hand.verts(step + shift))
    near = np.nonzero(np.linalg.norm(nodes - v.mean(0), axis=1) < REACH)[0]
    if len(near) == 0: return np.zeros(0), 0.0, 0.0, np.array([0, 0, 1.0]), v.mean(0)
    a = max(near[0] - 1, 0); b = min(near[-1] + 2, len(nodes)); seg = nodes[a:b]
    dn = point_mesh_distance(seg, v, f); gap_nodes = np.maximum(r + off - dn, 0)
    i = int(np.argmin(dn))
    lo = max(i - 2, 0); hi = min(i + 2, len(seg) - 1)
    fine = np.concatenate([seg[j] + np.linspace(0, 1, 31)[:, None] * (seg[j + 1] - seg[j]) for j in range(lo, hi)])
    df = point_mesh_distance(fine, v, f); gap_axis = max(r + off - df.min(), 0.0); deepest = fine[int(np.argmin(df))]
    gi = a + i; p = max(gi - 8, 0); q = min(gi + 8, len(nodes) - 1)
    t1 = nodes[gi] - nodes[p]; t2 = nodes[q] - nodes[gi]; t1 /= np.linalg.norm(t1); t2 /= np.linalg.norm(t2)
    return gap_nodes[gap_nodes > 0], gap_axis, s["tension"] * np.linalg.norm(t2 - t1), (nodes[q] - nodes[p]) / np.linalg.norm(nodes[q] - nodes[p]), deepest


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("run_dir"); ap.add_argument("tacmap")
    a = ap.parse_args()
    cfg, smeta, hands = load_run(a.run_dir); z = np.load(a.tacmap)
    tips = [(h, t) for h in hands for t in h.tips]; names = [t.name for _, t in tips]
    steps = z["steps"]; depth = z["depth_mm"] * 1e-3; area = z["area_px"]; string = z["string"]
    kc = float(z["stiffness_N_per_m"]); off = float(z["offset_m"]); save_every = int(steps[1] - steps[0])
    stats = np.array([int(float(x["strings_contact"])) for x in csv.DictReader(open(os.path.join(a.run_dir, "stats.csv")))])
    fr, sn = np.nonzero(depth > 0)
    print("%d frames (every %d solver steps), %d sensor-frames in contact, sensors: %s\n" % (len(steps), save_every, len(fr), ", ".join(sorted({names[j] for j in sn}))))

    # 1. the solver's own record: a deform map is non-zero only in steps where the string module reports a contact
    touched = np.array([stats[max(st - save_every, 0): st].any() if st > 0 else False for st in steps[fr]])
    check("non-zero maps only where the solver reports string contact", touched.all(), "%d of %d sensor-frames" % (touched.sum(), len(fr)))

    # 2. depth against the gap the penalty acts on, and force against the string's own bend
    rows = []
    for i, j in zip(fr, sn):
        h, t = tips[j]; k = int(string[i, j]); st = int(steps[i])
        gn, ga, kink, sdir, deepest = references(a.run_dir, st, smeta, h, t, k)
        Rm, tr = t.pose(h.verts(st)); r = smeta["strings"][k]["radius"]
        under = t.tree.query((deepest - tr) @ Rm)[0] - (r - ga)                # 0 if a pixel lies straight under the deepest point
        rows.append((depth[i, j], ga, gn.max() if len(gn) else 0.0, gn.sum(), kink, area[i, j], under))
    R = np.array(rows); d, ga, gmax, gsum, kink, ar, under = R.T
    full = ar >= 100                                             # the string lies well on the pad
    on = full & (under < 3e-5)                                   # and its deepest point is over a pixel, not past the map's edge
    err = d[on] - ga[on]
    check("peak depth equals the deepest axis gap", np.percentile(np.abs(err), 95) < 2e-5 and np.abs(err).max() < 5e-5,
          "over %d sensor-frames with the deepest point over a pixel: |difference| median %.1f um, 95%% under %.1f um, largest %.1f um (depths %.0f..%.0f um)"
          % (on.sum(), np.median(np.abs(err)) * 1e6, np.percentile(np.abs(err), 95) * 1e6, np.abs(err).max() * 1e6, d[on].min() * 1e6, d[on].max() * 1e6))
    offp = (ar > 0) & ~(under < 3e-5); eo = d[offp] - ga[offp]
    check("where the deepest point is past the map's edge the map reads less, never more", (d - ga).max() < 2e-5,
          "%d sensor-frames (the string leaving over the fingertip): map minus gap %.0f..%.0f um; largest excess anywhere %.1f um" % (offp.sum(), eo.min() * 1e6 if offp.any() else 0, eo.max() * 1e6 if offp.any() else 0, (d - ga).max() * 1e6))
    sag = ga[full] - gmax[full]
    check("the axis gap is the node gap plus the chord's sag over the pad", (sag > -1e-9).all() and sag.max() < 2.5e-4,
          "axis minus deepest node: median %.0f um, largest %.0f um (nodes are %.0f mm apart)" % (np.median(sag) * 1e6, sag.max() * 1e6, cfg["strings"]["node_spacing"] * 1e3))
    # Keep the aggregate tests above, but identify the contacts that need review.
    excess = d - ga
    span = ga - gmax
    for n in np.flatnonzero((excess >= 2e-5) | (full & ((span <= -1e-9) | (span >= 2.5e-4)))):
        i, j = fr[n], sn[n]
        note = smeta["strings"][int(string[i, j])]["name"]
        print(f"        step {steps[i]} {names[j]} {note}: map - axis {excess[n]*1e6:.1f} um, "
              f"axis - node {span[n]*1e6:.1f} um, area {int(ar[n])} px")
    load = full & (kink > 1.0)
    rho = spearmanr(d[load], kink[load])[0]; ratio = kc * gsum[load] / kink[load]
    check("depth rises with the force the string's bend needs", rho > 0.85, "Spearman %.3f over %d sensor-frames, forces %.1f..%.1f N" % (rho, load.sum(), kink[load].min(), kink[load].max()))
    check("penalty force k * gap equals that force", 0.85 < np.median(ratio) < 1.15, "k sum(node gaps) / (T |bend|): median %.2f, quartiles %.2f..%.2f (a moving string is not in static balance)" % (np.median(ratio), *np.percentile(ratio, [25, 75])))

    # 3. the stripe: along the string, as wide as the string at that depth
    ang = []; wid = []
    for i, j in zip(fr[full], sn[full]):
        h, t = tips[j]; k = int(string[i, j]); st = int(steps[i]); V = h.verts(st)
        nodes = np.load(os.path.join(a.run_dir, "strings_%d.npy" % st)).astype(np.float64)
        ch = string_chains(nodes, smeta, V[t.fit_idx].mean(0), REACH); ch = [c for c in ch if c[0] == k]
        dd, _ = t.depth(V, ch); Rm, tr = t.pose(V)
        pts = t.start[dd > 0]; c = pts - pts.mean(0); w, E = np.linalg.eigh(c.T @ c); axis = E[:, 2]
        sdir = references(a.run_dir, st, smeta, h, t, k)[3] @ Rm                # string direction in the fingertip's frame
        ang.append(np.degrees(np.arccos(min(abs(axis @ sdir), 1.0))))
        nrm = -t.dir[dd > 0].mean(0); across = np.cross(sdir, nrm); across /= np.linalg.norm(across)
        r = smeta["strings"][k]["radius"]; dl = dd.max()
        wid.append((np.ptp(pts @ across), 2 * np.sqrt(max(r * r - (r - dl) ** 2, 0)), r))
    ang = np.array(ang); wid = np.array(wid)
    check("the stripe runs along the string", np.median(ang) < 3 and np.percentile(ang, 95) < 10, "angle to the string: median %.1f deg, 95%% under %.1f deg" % (np.median(ang), np.percentile(ang, 95)))
    # Beyond a diameter the chord model is undefined. Retain these as upper
    # outliers in the original median and show their count without dividing by zero.
    valid = wid[:, 1] > 0
    if not valid.all():
        print(f"        {int((~valid).sum())} of {len(wid)} contact depths outside the chord model")
    rel = np.divide(wid[:, 0], wid[:, 1], out=np.full(len(wid), np.inf), where=valid)
    check("its width is the string's chord at that depth", 0.8 < np.median(rel) < 1.1, "width / 2 sqrt(r^2 - (r - depth)^2): median %.2f, 5%%..95%% %.2f..%.2f (the pad curves away under the string; pixels are 0.1 mm)" % (np.median(rel), *np.percentile(rel, [5, 95])))
    for r in np.unique(wid[:, 2]):
        m = wid[:, 2] == r; print("        string radius %.2f mm: median stripe width %.2f mm at median depth %.2f mm (%d sensor-frames)" % (r * 1e3, np.median(wid[m, 0]) * 1e3, np.median(d[full][m]) * 1e3, m.sum()))

    # 4. time alignment: the collider one solver step early or late makes the gap disagree with the string's force
    sub = np.nonzero(load)[0][:: max(len(np.nonzero(load)[0]) // 150, 1)]
    res = {}
    for shift in (-1, 0, 1):
        e = []
        for n in sub:
            i, j = fr[n], sn[n]; h, t = tips[j]
            gn = references(a.run_dir, int(steps[i]), smeta, h, t, int(string[i, j]), shift=shift)[0]
            e.append(kc * gn.sum() - kink[n])
        res[shift] = float(np.sqrt(np.mean(np.square(e))))
    check("collider at step N is where the solver had it for the saved state N", res[0] < res[-1] and res[0] < res[1],
          "rms of k * gap - string force: %.2f N; one step early %.2f N, one step late %.2f N" % (res[0], res[-1], res[1]))

    # 5. negative controls
    idle = [j for j in range(len(names)) if not (depth[:, j] > 0).any()]
    never = True
    for j in idle:
        h, t = tips[j]
        for st in steps[:: max(len(steps) // 60, 1)]:
            nodes = np.load(os.path.join(a.run_dir, "strings_%d.npy" % st)).astype(np.float64); V = h.verts(int(st))
            for k, nd, r in string_chains(nodes, smeta, V[t.fit_idx].mean(0), REACH):
                v, f = t.collider(V)
                if (r + off - point_mesh_distance(nd, v, f)).max() > 0: never = False
    check("sensors that read zero all run have no string within reach", never, ", ".join(names[j] for j in idle))
    moved = 0; n_moved = 0
    for i, j in list(zip(fr, sn))[:: max(len(fr) // 80, 1)]:
        h, t = tips[j]; st = int(steps[i]); V = h.verts(st); Rm, tr = t.pose(V)
        away = (-t.dir.mean(0)) @ Rm.T; away /= np.linalg.norm(away)              # out of the pad
        nodes = np.load(os.path.join(a.run_dir, "strings_%d.npy" % st)).astype(np.float64) + 0.003 * away
        dd, _ = t.depth(V, string_chains(nodes, smeta, V[t.fit_idx].mean(0), REACH)); n_moved += 1
        if dd is not None: moved += 1
    check("with the strings moved 3 mm off the pad the maps are zero", moved == 0, "%d of %d contact frames still read" % (moved, n_moved))
    print("\n%d failed" % len(FAILED)); sys.exit(1 if FAILED else 0)


if __name__ == "__main__":
    main()
