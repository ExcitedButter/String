"""Per-frame interpenetration audit of one run, as drawn by the task's renderer (and, with --fixed, as drawn by the fixed renderer:
fingertip bodies at their simulated pose, finger joints re-solved, see fixdraw_snap.TipFixer).

  python audit_run.py <task_adapter.py> <run> [--every 2] [--fixed] [--out json] [--t0 T --t1 T]

The adapter module defines load(run) -> A with: A.steps (saved steps of the video frames), A.dt, A.q(step) (bench joint_q drawn),
A.X(step) (simulated positions, m), A.objects(X) -> list of ra_core.Obj (cm) with .hand (collides with the hands in the simulation),
A.meta_file, A.x0, A.q0, A.table (list of (lo, hi) boxes, cm), A.with_table (bench draws its table), A.fc_names (or None).
"""
import argparse, importlib.util, json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ra_core as C

ap = argparse.ArgumentParser()
ap.add_argument("adapter"); ap.add_argument("run"); ap.add_argument("--every", type=int, default=2); ap.add_argument("--fixed", action="store_true")
ap.add_argument("--out", default=None); ap.add_argument("--t0", type=float, default=-1); ap.add_argument("--t1", type=float, default=1e9)
ap.add_argument("--no-handhand", action="store_true")
a = ap.parse_args()
spec = importlib.util.spec_from_file_location("adapter", a.adapter); ad = importlib.util.module_from_spec(spec); spec.loader.exec_module(ad)
A = ad.load(a.run)
rob = C.Robot(with_table=A.with_table)
fcl = C.FCLinks(A.meta_file, A.x0, rob, A.q0, getattr(A, "fc_names", None))
tipfix = None
if a.fixed:
    import fixdraw_snap
    tipfix = fixdraw_snap.TipFixer(rob.bench, A.meta_file, A.x0, A.q0, tint=None, ik=True)
fc_parts = {(L["side"], p) for L in fcl.links for p in L["parts"]}
tip_shape = lambda s: s["name"] in {p for (_, p) in fc_parts}
rec = C.Recorder(); lagrows = []
steps = [s for s in A.steps[::a.every] if a.t0 <= s * A.dt <= a.t1]
t_start = time.time()
for k, step in enumerate(steps):
    t = step * A.dt; X = A.X(step); q = A.q(step)
    bq = rob.fk(q)
    for L in fcl.links:
        lg, gap = fcl.lag(L, X, bq); lagrows.append((t, L["name"], lg * 10, gap * 10))
    if tipfix is not None:
        st = tipfix.apply(X); bq = rob.bench.state.body_q.numpy().astype(np.float64)
        for r in st: rec.add(t, "fixed_gap", r["link"], "IK finger", r["gap_after_mm"] / 10.0)
    objs = A.objects(X)
    fcs = [(L, C.Obj("fc_" + L["name"], fcl.sim(L, X), L["F"], True)) for L in fcl.links]
    W = {}
    for s in rob.shapes:
        Vw, R, tt = rob.world(s, bq); W[s["i"]] = Vw
    hidden = set() if a.fixed else set()
    for s in rob.shapes:
        Vw = W[s["i"]]
        cat = ("ik_tip" if tip_shape(s) else "ik_link") if not a.fixed else ("fix_tip" if tip_shape(s) else "fix_link")
        for o in objs:
            d, where, tag = C.link_obj_depth(rob, s, bq, o, Vw=Vw)
            coll = o.hand if isinstance(o.hand, bool) else (s["side"] in o.hand)
            rec.add(t, cat + ("" if coll else "_nocoll"), s["name"], o.name, d, where, tag)
        # IK links of the same hand vs the simulated tips (not for the tip's own parts)
        if not a.fixed:
            for L, fo in fcs:
                if s["side"] != L["side"] or s["name"] in L["parts"]: continue
                d, where, tag = C.link_obj_depth(rob, s, bq, fo, Vw=Vw)
                rec.add(t, "fc_vs_ownhand", L["name"], s["name"], d, where, tag)
        for lo, hi in A.table:
            d, where = C.box_depth(Vw, np.array(lo), np.array(hi)); rec.add(t, "robot_table", s["name"], "table", d, where)
    if not a.fixed:
        for L, fo in fcs:
            for o in objs:
                coll = o.hand if isinstance(o.hand, bool) else (L["side"] in o.hand)
                d, where, tag = C.obj_obj_depth(fo, o); rec.add(t, "fc_obj" + ("" if coll else "_nocoll"), fo.name, o.name, d, where, tag)
    for o in objs:
        for lo, hi in A.table:
            d, where = C.box_depth(o.S, np.array(lo), np.array(hi)); rec.add(t, "obj_table", o.name, "table", d, where)
    for extra in getattr(A, "obj_pairs", []):
        oa = next((o for o in objs if o.name == extra[0]), None); ob = next((o for o in objs if o.name == extra[1]), None)
        if oa is not None and ob is not None:
            d, where, tag = C.obj_obj_depth(oa, ob); rec.add(t, "obj_obj", oa.name, ob.name, d, where, tag)
    if not a.no_handhand:
        Ls = [s for s in rob.shapes if s["side"] == "left" and s["finger"] != "arm" or s["name"].startswith("left_link") and s["name"][-1] in "456" or "left_hand" in s["name"]]
        Rs = [s for s in rob.shapes if s["side"] == "right" and s["finger"] != "arm" or s["name"].startswith("right_link") and s["name"][-1] in "456" or "right_hand" in s["name"]]
        for sl in Ls:
            Vl = W[sl["i"]]; lol, hil = Vl.min(0), Vl.max(0)
            for sr in Rs:
                Vr = W[sr["i"]]
                if np.any(lol > Vr.max(0)) or np.any(hil < Vr.min(0)): continue
                o = C.Obj(sr["name"], Vr, sr["F"], True)
                d, where, tag = C.link_obj_depth(rob, sl, bq, o, Vw=Vl); rec.add(t, "hand_hand", sl["name"], sr["name"], d, where, tag)
    if k % 50 == 0: print("[audit] %s frame %d/%d t=%.2f  %.2f s/frame" % (a.run, k, len(steps), t, (time.time() - t_start) / (k + 1)), flush=True)
lag = np.array([(r[2], r[3]) for r in lagrows]) if lagrows else np.zeros((0, 2))
lagsum = {}
for (t, nm, lg, gp) in lagrows:
    o = lagsum.setdefault(nm, dict(max_lag_mm=0, t_lag=0, max_gap_mm=0, t_gap=0, gap_over1=0, gap_over2=0, n=0))
    o["n"] += 1; o["gap_over1"] += gp > 1; o["gap_over2"] += gp > 2
    if lg > o["max_lag_mm"]: o["max_lag_mm"], o["t_lag"] = round(lg, 2), round(t, 3)
    if gp > o["max_gap_mm"]: o["max_gap_mm"], o["t_gap"] = round(gp, 2), round(t, 3)
summ = rec.summary()
res = dict(run=a.run, fixed=a.fixed, frames=len(steps), every=a.every, lag=lagsum, pairs=summ)
out = a.out or "%s_%s.json" % (a.run, "fixed" if a.fixed else "orig")
json.dump(res, open(out, "w"), indent=1)
json.dump(dict(rows=rec.rows, lag=lagrows), open(out.replace(".json", "_rows.json"), "w"))
print("frames", len(steps))
for nm, o in lagsum.items(): print("  lag %-18s max %.2f mm @%.2fs  joint gap max %.2f mm @%.2fs  (>1mm %d, >2mm %d of %d frames)" % (nm, o["max_lag_mm"], o["t_lag"], o["max_gap_mm"], o["t_gap"], o["gap_over1"], o["gap_over2"], o["n"]))
for o in summ[:40]:
    w = o["worst"]; print("  %-16s %-26s %-22s worst %6.2f mm @%6.2fs %-11s frames>0.5mm %4d >1mm %4d >2mm %4d" % (o["cat"], o["a"], o["b"], w["mm"], w["t"], w["tag"], o["over05"], o["over1"], o["over2"]))
