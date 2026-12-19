"""Generic per-frame interpenetration checks between the DRAWN robot links and the scene (CPU).

check_frame(geom, BQ, thin=..., solids=..., boxes=..., table=True) -> dict of lists (depth mm, link, object, extra)
  thin:   {name: points (cm)} of thin/deformable objects (sheets, cloth, leaves): points inside a link's convex hull.
  solids: {name: (points cm, faces)} closed objects: link sample points inside the object (convex hull if convex=True, else
          trimesh winding test) -- and object points inside link hulls.
  boxes:  {name: (lo, hi)} axis-aligned fixed boxes (cm).
Link-link: sampled vertices of a finger link inside the hull of a link of ANOTHER finger / the other hand.
"""
import numpy as np
import pen

FINGERS = ("thumb", "index", "middle", "ring", "pinky")


def finger_of(name):
    for f in FINGERS:
        if "_" + f + "_" in name + "_": return name.split("_")[0] + "_" + f
    return name.split("_")[0] + "_palm"


def is_robot_hand_or_arm(name):
    return name.split("_")[0] in ("left", "right") and "base" not in name


TIP = ("_DP", "_elastomer", "_MP")


def check_frame(geom, BQ, thin=None, solids=None, boxes=None, table=True, link_link=True, min_mm=0.05, skip_links=(), hidden=(), env=None):
    """hidden: robot link names NOT drawn (the compliant parts in 'env' mode); env: {name: (V cm, F, finger key)} simulated
    envelope meshes drawn instead."""
    res = {"thin": [], "solid": [], "box": [], "table": [], "link": [], "env": []}
    skip = set(skip_links) | set(hidden)
    S = {k: v for k, v in pen.link_samples_world(geom, BQ).items() if k not in skip}
    drawn = [l for l in geom.links if l["name"] not in skip]
    names_drawn = [l["name"] for l in drawn]
    for nm, P in (thin or {}).items():
        for d, ln, i in pen.links_vs_points(geom, BQ, P, links=names_drawn):
            if d * 10 > min_mm: res["thin"].append((round(d * 10, 2), ln, nm, int(i)))
    for nm, spec in (solids or {}).items():
        P, F = np.asarray(spec[0], float), np.asarray(spec[1]); lo, hi = P.min(0), P.max(0)
        for d, ln, i in pen.links_vs_points(geom, BQ, P, links=names_drawn):
            if d * 10 > min_mm: res["solid"].append((round(d * 10, 2), ln, nm, "obj-pt in link"))
        tm = None
        for ln, W in S.items():
            sel = np.all((W > lo) & (W < hi), axis=1)
            if not sel.any(): continue
            if tm is None:
                import trimesh; tm = trimesh.Trimesh(P, F, process=False); fn = tm.face_normals
            dmax = pen.mesh_depth(tm, fn, W[sel]).max()
            if dmax * 10 > min_mm: res["solid"].append((round(float(dmax) * 10, 2), ln, nm, "link-pt in obj"))
    for nm, (lo, hi) in (boxes or {}).items():
        lo, hi = np.asarray(lo), np.asarray(hi)
        for ln, W in list(S.items()) + [("ENV " + k, v[0]) for k, v in (env or {}).items()]:
            ins = np.all((W > lo) & (W < hi), axis=1)
            if ins.any():
                dep = np.minimum(W[ins] - lo, hi - W[ins]).min(1).max()
                if dep * 10 > min_mm: res["box"].append((round(float(dep) * 10, 2), ln, nm, ""))
    if table:
        for ln, W in list(S.items()) + [("ENV " + k, v[0]) for k, v in (env or {}).items()]:
            if not ln.startswith("ENV") and not is_robot_hand_or_arm(ln): continue
            if W[:, 2].min() < -min_mm / 10: res["table"].append((round(float(-W[:, 2].min()) * 10, 2), ln, "table", ""))
    box_ = {k: (v.min(0), v.max(0)) for k, v in S.items()}
    if link_link:
        A_ = [l for l in drawn if is_robot_hand_or_arm(l["name"]) and l["name"].endswith(TIP)]
        B_ = [l for l in drawn if is_robot_hand_or_arm(l["name"])]
        for A in A_:
            WA = S[A["name"]]; la, ha = box_[A["name"]]; fa = finger_of(A["name"]); sa = A["name"].split("_")[0]
            for Bl in B_:
                fb = finger_of(Bl["name"]); sb = Bl["name"].split("_")[0]
                if Bl is A or fb == fa or (sb == sa and not any(f in Bl["name"] for f in FINGERS)): continue
                lb, hb = box_[Bl["name"]]
                if np.any(ha < lb) or np.any(hb < la): continue
                sel = np.all((WA >= lb) & (WA <= hb), axis=1)
                if not sel.any(): continue
                d = pen.link_depth(Bl, pen.to_body(BQ[Bl["body"]], WA[sel])).max()
                if d * 10 > max(min_mm, 0.1): res["link"].append((round(float(d) * 10, 2), A["name"], Bl["name"], ""))
    for k, (V, F, fk) in (env or {}).items():
        lo, hi = V.min(0), V.max(0); side = fk.split("_")[0]
        for Bl in B_ if link_link else []:
            fb = finger_of(Bl["name"])
            if fb == fk or (Bl["name"].split("_")[0] == side and not any(f in Bl["name"] for f in FINGERS)): continue
            lb, hb = box_[Bl["name"]]
            if np.any(hi < lb) or np.any(hb < lo): continue
            sel = np.all((V >= lb) & (V <= hb), axis=1)
            if not sel.any(): continue
            d = pen.link_depth(Bl, pen.to_body(BQ[Bl["body"]], V[sel])).max()
            if d * 10 > max(min_mm, 0.1): res["env"].append((round(float(d) * 10, 2), "ENV " + k, Bl["name"], ""))
            # and the drawn link inside the envelope
            WB = S[Bl["name"]]; selb = np.all((WB >= lo) & (WB <= hi), axis=1)
            if selb.any():
                import trimesh
                tmE = trimesh.Trimesh(V, F, process=False); dd = pen.mesh_depth(tmE, tmE.face_normals, WB[selb]).max()
                if dd * 10 > max(min_mm, 0.1): res["env"].append((round(float(dd) * 10, 2), Bl["name"], "ENV " + k, "link in env"))
        for k2, (V2, F2, fk2) in env.items():
            if k2 == k or fk2 == fk: continue
            l2, h2 = V2.min(0), V2.max(0)
            if np.any(hi < l2) or np.any(h2 < lo): continue
            sel = np.all((V >= l2) & (V <= h2), axis=1)
            if not sel.any(): continue
            import trimesh
            tm2 = trimesh.Trimesh(V2, F2, process=False); dd = pen.mesh_depth(tm2, tm2.face_normals, V[sel]).max()
            if dd * 10 > max(min_mm, 0.1): res["env"].append((round(float(dd) * 10, 2), "ENV " + k, "ENV " + k2, ""))
    return res


def worst(rows, key, top=10):
    L = [(e[0], e[1], e[2], r["t"]) for r in rows for e in r[key]]
    L.sort(key=lambda z: -z[0])
    out, seen = [], set()
    for z in L:                                                       # one entry per (link, object), the deepest
        if (z[1], z[2]) in seen: continue
        seen.add((z[1], z[2])); out.append(z)
        if len(out) >= top: break
    return out


def summary(rows, keys=("thin", "solid", "box", "table", "link", "env")):
    lines = []
    for k in keys:
        w = worst(rows, k)
        lines.append("== %s: %d frames with hits; worst (depth mm, link, object, t s):" % (k, sum(1 for r in rows if r[k])))
        lines += ["   %s" % (z,) for z in w]
    return "\n".join(lines)


def run(label, steps, load_X, q_of, meta_file, x0, scene, mode, out, every=1, t_of=None, skip_links=(), log_every=200, extra=None, obstacles=None):
    """Audit a run. load_X(step) -> X (m); q_of(step) -> bench joint_q of the frame drawn at that step; scene(X, step) ->
    dict(thin=..., solids=..., boxes=...) (cm).
    mode 'orig': as the existing videos draw it (every robot link at IK, incl. the IK copy of each force-controlled link, plus the
    simulated envelope); 'env': the fix (compliant parts hidden, simulated envelope drawn). Writes out.json / out.txt."""
    import json, compliant_hand
    from robot_scene import YamSharpaBench
    bench = YamSharpaBench(device="cpu", with_table=True); geom = pen.RobotGeom(bench)
    q0 = q_of(steps[0])
    C = pen.Compliant(meta_file, x0, geom, pen.fk(bench, q0)) if meta_file else None
    hidden = {p for L in C.links for p in L["parts"]} if (C is not None and mode in ("env", "flex")) else set()
    FIX = None
    if mode == "flex" and meta_file:
        import fixdraw
        FIX = fixdraw.TipFixer(bench, meta_file, x0, q0)
    rows = []
    for n_, st in enumerate(steps[::every]):
        X = load_X(st); BQ = pen.fk(bench, q_of(st)); gaps = None
        if FIX is not None:
            gaps = {g["link"]: g for g in FIX.apply(X, obstacles=(obstacles(X) if obstacles else None))}; BQ = bench.state.body_q.numpy().astype(np.float64)
        sc = scene(X, st)
        env = {}
        if C is not None:
            for L in C.links:
                fk = finger_of(L["parts"][0])
                env[L["name"]] = (X[L["s"]:L["s"] + L["n"]] * 100.0, L["F"], fk)
        r = check_frame(geom, BQ, thin=sc.get("thin"), solids=sc.get("solids"), boxes=sc.get("boxes"), skip_links=skip_links, hidden=hidden, env=env)
        r.update(t=(t_of(st) if t_of else st), step=int(st))
        r["fc"] = []
        if C is not None:
            for L in C.links:
                R, p, Xs, off = C.sim_pose(L, X, BQ)
                gap = float(np.linalg.norm(p - BQ[L["bodies"][0]][:3])) * 10
                if gaps is not None: gap = gaps[L["name"]]["gap_after_mm"] if gaps[L["name"]]["attach"] else 0.0
                r["fc"].append(dict(link=L["name"], off=round(float(off.max()) * 10, 2), gap=round(gap, 2)))
        if extra: r["extra"] = extra(X, st, BQ, geom)
        rows.append(r)
        if n_ % log_every == 0: print("[audit] %s %s step %d" % (label, mode, st), flush=True)
    json.dump(dict(run=label, mode=mode, rows=rows), open(out + ".json", "w"))
    txt = ["run %s mode %s frames %d (every %d)" % (label, mode, len(rows), every), summary(rows)]
    if C is not None:
        for L in C.links:
            o = np.array([(fc["off"], fc["gap"], r["t"]) for r in rows for fc in r["fc"] if fc["link"] == L["name"]])
            if not len(o): continue
            i = int(np.argmax(o[:, 0])); j = int(np.argmax(o[:, 1]))
            txt.append("== %s: IK copy vs simulated envelope offset max %.2f mm at t %.2f (median %.2f); envelope joint offset from the drawn parent max %.2f mm at t %.2f (frames > 1 mm: %d of %d)%s" % (
                L["name"], o[i, 0], o[i, 2], np.median(o[:, 0]), o[j, 1], o[j, 2], int((o[:, 1] > 1.0).sum()), len(o), " [after finger re-posing]" if FIX is not None else ""))
    open(out + ".txt", "w").write("\n".join(txt) + "\n"); print("\n".join(txt))
    return rows
