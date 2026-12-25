#!/usr/bin/env python
"""The creases of a run of the paper plane (S4 §4 item 2): every crease's dihedral angles recomputed from the run's
bgeo output against the rest shape, with the plane's deformation and its rest contact pairs over the first frames.

    uv run --project tool/plane python tool/plane/check_creases.py output/s4/plane_freefall [--first 5] [--json F]
    uv run --project tool/plane python tool/plane/check_creases.py output/s4/teaser_shell_only --json F

The plane is the run's first body, so its vertices are the bgeo's first n (checked: the bgeo's first triangles are
plane_a4.obj's, and frame 0 is the OBJ moved rigidly). The creases are plane_a4.json's folds: a crease's hinges are the
mesh's interior edges (panel_mesh.hinges, src/fem/bending.cu's) with both ends on the fold's crease vertices and their
two triangles in the fold's two panels; a hinge's angle is bending.cu's signed dihedral (panel_mesh.hinge_angles, 0
when flat; its sign follows the hinge's own orientation), so that the rest angles are the solver's. Reported per
crease: the record's fold angle and the OBJ's (their magnitudes agree to 1e-6 deg on the generator's mesh; on the
committed, relaxed mesh the crease's median hinge does and single hinges differ by up to the relaxation's recorded
change, 1.677 deg at most: plane_a4.json `relaxation.creases`), and the change of each hinge's
angle from its rest angle (wrapped into [-180, 180) deg): the largest |change| at the last frame, the mean change
there, and the largest |change| over all frames and over the first `--first` frames. The panels' own bending: the
largest |dihedral| of a panel's interior hinges. A local kink is measured per crease and frame as the largest
departure of one hinge's change from the crease's median change (the crease turning as a whole is not a kink).

The criteria (S4 §4 as amended 2026-10-06, ruling R15): a run with the hand (the throw) is split into the motion's
phases (hand_meta.json; S5 Task 3: the record named by the strip's key file, hand_meta_glide.json for plane_held_glide_kf.npy,
or `--meta`) and must keep every crease within PHASE_BOUNDS_DEG of its rest angle during the hold (5 deg)
and the thrust (10 deg), with no local kink beyond the same bound; the other phases are reported. A run without the
hand (the free fall) is reported without a crease verdict: a weightless body does not load its creases.

The first frames (a "pop" from the contact pairs the rest shape starts with): the deformation is the distance of
every vertex from the rest shape moved by the best rigid motion of the frame (Kabsch), reported as its largest value
and its largest rate between frames, over all vertices and over the vertices of the rest pairs: the non-incident
vertex-triangle and edge-edge pairs closer than the contact's reach xi + d_hat at rest (xi = twice the body's contact
thickness, the pair offset of src/contact/contact_system.cu; d_hat the scene's), whose distances are followed
frame by frame. Geometric penetration: the plane's triangles sharing no vertex whose edges pass through each other
(panel_mesh.self_intersections), at every frame.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import panel_mesh as pm  # noqa: E402
from bgeo import frames as run_frames, read_frame  # noqa: E402

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
PHASE_BOUNDS_DEG = {"hold": 5.0, "thrust": 10.0}      # ruling R15: every crease within this of its rest angle, no kink


def load_plane(path=os.path.join(ASSET, "plane_a4.json")):
    with open(path) as f:
        rec = json.load(f)
    V, F = [], []
    with open(os.path.join(os.path.dirname(os.path.abspath(path)), rec["obj"])) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64), rec


def triangle_panels(rec, n_tri):
    tp = np.full(n_tri, -1, np.int64)
    for k, p in enumerate(rec["panels"]):
        tp[p["first_triangle"]:p["first_triangle"] + p["n_triangles"]] = k
    return tp


def crease_hinges(F, rec):
    """{fold name: rows of panel_mesh.hinges(F) on that crease}, and the interior hinges per panel."""
    H = pm.hinges(F)
    names = [p["name"] for p in rec["panels"]]
    tp = triangle_panels(rec, len(F))
    tri_of = pm.directed_edge_triangles(F)
    # each hinge's two triangles: (a, b, c) and (d, c, b) in bending.cu's order; find them by their directed edges
    t1 = np.array([tri_of.get((b, c), tri_of.get((c, b))) for _, b, c, _ in H.tolist()])
    t2 = np.array([tri_of.get((c, b), tri_of.get((b, c))) for _, b, c, _ in H.tolist()])
    p1, p2 = tp[t1], tp[t2]
    out = {}
    for fo in rec["folds"]:
        vs = np.zeros(F.max() + 1, bool)
        vs[fo["vertices"]] = True
        a, b = names.index(fo["panels"][0]), names.index(fo["panels"][1])
        on = vs[H[:, 1]] & vs[H[:, 2]] & (((p1 == a) & (p2 == b)) | ((p1 == b) & (p2 == a)))
        if not on.any():
            raise ValueError(f"crease {fo['name']}: no hinge found")
        out[fo["name"]] = H[on]
    interior = {names[k]: H[(p1 == k) & (p2 == k)] for k in range(len(names))}
    return out, interior


def wrap_deg(a):
    """Angle differences into [-180, 180): a hinge near +-180 deg (a fold nearly flat) does not jump by 360."""
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def crease_change(ch):
    """A crease's hinge changes (deg) -> (the largest |change|, the local kink: the largest departure of one hinge's
    change from the crease's median change, which is 0 for a crease turning as a whole)."""
    ch = np.asarray(ch, float)
    return float(np.abs(ch).max()), float(np.abs(ch - np.median(ch)).max())


def throw_phases(meta_path=os.path.join(ASSET, "hand_meta.json")):
    """The motion's phases with a duration (hand_meta.json) and the time after the motion, with their bounds."""
    with open(meta_path) as f:
        meta = json.load(f)
    out = [(p["name"], float(p["t0"]), float(p["t1"]), PHASE_BOUNDS_DEG.get(p["name"])) for p in meta["phases"]
           if p["t1"] > p["t0"]]
    return out + [("after the motion", out[-1][2], np.inf, None)]


def rigid_fit(X0, X):
    """The rest points X0 moved by the rigid motion closest to X (Kabsch, least squares)."""
    c0, c = X0.mean(0), X.mean(0)
    U, _, Vt = np.linalg.svd((X0 - c0).T @ (X - c))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return (X0 - c0) @ R.T + c


def rest_pairs(X, F, reach):
    """The non-incident vertex-triangle and edge-edge pairs closer than `reach` (panel_mesh.near_pairs)."""
    (v, t, dvt), (ea, eb, dee) = pm.near_pairs(X, F, reach)
    return dict(v=v, t=t, ea=ea, eb=eb, d_vt=dvt, d_ee=dee)


def pair_distances(X, F, P):
    d_vt = pm.point_triangle_distance(X[P["v"]], X[F[P["t"], 0]], X[F[P["t"], 1]], X[F[P["t"], 2]])
    d_ee = pm.segment_segment_distance(X[P["ea"][:, 0]], X[P["ea"][:, 1]], X[P["eb"][:, 0]], X[P["eb"][:, 1]])
    return d_vt, d_ee


def rest_contact(V, F, xi):
    """The rest shape against the contact solver's pair offset xi (no run): the vertex-triangle and edge-edge pairs
    sharing no vertex that start inside xi, and among them the ones additive CCD cannot step from: for a pair already
    inside xi, src/ccd/accd.cuh measures the gap by the pair's smallest vertex-vertex distance instead, and reports a
    hit at toi = 0 when that is <= xi too (a step bound of 0: the solver's outer loop cannot move); with the vertex
    pairs closer than xi that cause them."""
    P = rest_pairs(V, F, max(xi, 1e-6))
    vv_pt = np.min(np.linalg.norm(V[F[P["t"]]] - V[P["v"]][:, None, :], axis=2), axis=1) if len(P["v"]) else np.zeros(0)
    vv_ee = np.min(np.stack([np.linalg.norm(V[P["ea"][:, i]] - V[P["eb"][:, j]], axis=1) for i in (0, 1) for j in (0, 1)]),
                   axis=0) if len(P["ea"]) else np.zeros(0)
    near_v = set()
    for a, b in ((P["v"][k], F[P["t"][k]]) for k in np.flatnonzero(vv_pt <= xi)):
        near_v.update(tuple(sorted((int(a), int(c)))) for c in b if np.linalg.norm(V[a] - V[c]) <= xi)
    for k in np.flatnonzero(vv_ee <= xi):
        near_v.update(tuple(sorted((int(a), int(b)))) for a in P["ea"][k] for b in P["eb"][k]
                      if np.linalg.norm(V[a] - V[b]) <= xi)
    return dict(xi_m=xi, vertex_triangle_inside=int(len(P["v"])), edge_edge_inside=int(len(P["ea"])),
                vertex_triangle_locked=int((vv_pt <= xi).sum()), edge_edge_locked=int((vv_ee <= xi).sum()),
                min_vertex_triangle_m=float(P["d_vt"].min()) if len(P["v"]) else None,
                min_edge_edge_m=float(P["d_ee"].min()) if len(P["ea"]) else None,
                close_vertex_pairs=[dict(vertices=list(p), distance_m=float(np.linalg.norm(V[p[0]] - V[p[1]])),
                                         at_m=V[p[0]].tolist()) for p in sorted(near_v)])


def meta_path_of_run(cfg):
    """The bake's record of a run's throw: hand_meta.json for plane_held_kf.npy, hand_meta_<x>.json for plane_held_<x>_kf.npy
    (beside the key file); hand_meta.json when the run has no held strip."""
    for b in cfg.get("bodies", []):
        for d in b.get("dirichlet", []):
            m = re.fullmatch(r"plane_held(?:_(.+))?_kf\.npy", os.path.basename(d["motion"]["file"]))
            if m and m.group(1):
                return os.path.join(os.path.dirname(os.path.abspath(d["motion"]["file"])), f"hand_meta_{m.group(1)}.json")
    return os.path.join(ASSET, "hand_meta.json")


def analyse(run_dir, plane_json=os.path.join(ASSET, "plane_a4.json"), first=5, xi=None, d_hat=None, log=print,
            phases="auto", meta_path=None):
    V, F, rec = load_plane(plane_json)
    n = len(V)
    cfg_path = os.path.join(run_dir, "resolved_config.json")
    with open(cfg_path) as f:
        cfg = json.load(f)
    dt = float(cfg["simulation"]["dt"]) * int(cfg["simulation"].get("save_every", 1))
    if xi is None:
        xi = 2.0 * float(cfg["bodies"][0]["thickness"])        # a plane-plane pair: two vertices' offsets
    if d_hat is None:
        d_hat = float(cfg["contact"]["d_hat"])
    fr = run_frames(run_dir)
    if not fr or fr[0] != 0:
        raise ValueError(f"{run_dir}: no surface_0.bgeo")
    P0, T0 = read_frame(run_dir, 0)
    if not np.array_equal(np.sort(T0[:len(F)], 1), np.sort(F, 1)):
        raise ValueError(f"{run_dir}: the bgeo's first triangles are not plane_a4.obj's (is the plane the first body?)")
    X0 = P0[:n]
    placed = rigid_fit(V, X0)
    if np.abs(placed - X0).max() > 1e-6:
        raise ValueError(f"{run_dir}: frame 0 is not plane_a4.obj moved rigidly ({np.abs(placed - X0).max():.2e} m)")
    creases, interior = crease_hinges(F, rec)
    rest = {k: np.degrees(pm.hinge_angles(V, H)) for k, H in creases.items()}
    rest_rec = {fo["name"]: fo for fo in rec["folds"]}
    pairs = rest_pairs(X0, F, xi + d_hat)
    pair_v = np.unique(np.r_[pairs["v"], F[pairs["t"]].ravel(), pairs["ea"].ravel(), pairs["eb"].ravel()])
    if phases == "auto":                          # the throw: a run with the hand collider
        phases = throw_phases(meta_path or meta_path_of_run(cfg)) if cfg.get("colliders") else None
    out = dict(run=run_dir, frames=fr[-1], dt=dt, xi_m=xi, d_hat_m=d_hat, creases={}, per_frame=[])
    worst_all = {k: (0.0, 0) for k in creases}
    worst_first = {k: 0.0 for k in creases}
    change = {k: np.zeros(len(fr)) for k in creases}       # per crease and frame: the largest |change| of a hinge
    kink = {k: np.zeros(len(fr)) for k in creases}         # ... and the largest departure from the crease's median
    prev_dev = np.zeros((n, 3))
    for i_f, f in enumerate(fr):
        X = read_frame(run_dir, f)[0][:n]
        row = dict(frame=f, t=f * dt)
        dmax = 0.0
        for k, H in creases.items():
            ch = wrap_deg(np.degrees(pm.hinge_angles(X, H)) - rest[k])
            m, kink[k][i_f] = crease_change(ch)
            change[k][i_f] = m
            dmax = max(dmax, m)
            if m > worst_all[k][0]:
                worst_all[k] = (m, f)
            if f <= first:
                worst_first[k] = max(worst_first[k], m)
            if f == fr[-1]:
                out["creases"][k] = dict(rest_deg_record=abs(float(rest_rec[k]["signed_angle_deg"])),
                                         rest_deg_mesh=float(np.median(np.abs(rest[k]))), hinges=int(len(H)),
                                         last_max_abs_change_deg=m, last_mean_change_deg=float(ch.mean()))
        dev = X - rigid_fit(X0, X)
        dn = np.linalg.norm(dev, axis=1)
        rate = np.linalg.norm(dev - prev_dev, axis=1) / dt if f > 0 else np.zeros(n)
        prev_dev = dev
        d_vt, d_ee = pair_distances(X, F, pairs)
        row.update(crease_max_abs_change_deg=dmax, deform_max_m=float(dn.max()),
                   deform_rate_max_m_s=float(rate.max()),
                   pair_vertices_deform_max_m=float(dn[pair_v].max()) if len(pair_v) else 0.0,
                   pair_vertices_rate_max_m_s=float(rate[pair_v].max()) if len(pair_v) else 0.0,
                   pairs_min_vt_m=float(d_vt.min()) if len(d_vt) else None,
                   pairs_min_ee_m=float(d_ee.min()) if len(d_ee) else None,
                   pairs_inside_xi=int((d_vt < xi).sum() + (d_ee < xi).sum()),
                   self_intersections=len(pm.self_intersections(X, F, np.arange(len(F)))),
                   com_m=X.mean(0).tolist())
        out["per_frame"].append(row)
    for k in creases:
        out["creases"][k].update(max_abs_change_deg=worst_all[k][0], at_frame=worst_all[k][1],
                                 first_frames_max_abs_change_deg=worst_first[k])
    last = out["per_frame"][-1]
    out["interior_max_abs_dihedral_deg_last"] = {
        k: float(np.abs(np.degrees(pm.hinge_angles(read_frame(run_dir, fr[-1])[0][:n], H))).max()) if len(H) else 0.0
        for k, H in interior.items()}
    out["rest_pairs"] = dict(reach_m=xi + d_hat, vertex_triangle=int(len(pairs["v"])), edge_edge=int(len(pairs["ea"])),
                             inside_xi_at_rest=int((pairs["d_vt"] < xi).sum() + (pairs["d_ee"] < xi).sum()),
                             vertices=int(len(pair_v)))
    t_fr = np.asarray(fr) * dt
    out["phases"] = {}
    for name, t0, t1, bound in (phases or []):
        sel = np.flatnonzero((t_fr >= t0 - 1e-9) & (t_fr <= t1 + 1e-9))
        if not len(sel):
            continue
        per = {k: dict(max_abs_change_deg=float(change[k][sel].max()),
                       at_frame=int(fr[sel[int(np.argmax(change[k][sel]))]]),
                       kink_deg=float(kink[k][sel].max()), kink_frame=int(fr[sel[int(np.argmax(kink[k][sel]))]]))
               for k in creases}
        wc = max(per, key=lambda k: per[k]["max_abs_change_deg"])
        wk = max(per, key=lambda k: per[k]["kink_deg"])
        ph = dict(t0=t0, t1=min(t1, float(t_fr[-1])), frames=[int(fr[sel[0]]), int(fr[sel[-1]])], bound_deg=bound,
                  worst_crease=wc, max_abs_change_deg=per[wc]["max_abs_change_deg"], at_frame=per[wc]["at_frame"],
                  worst_kink_crease=wk, kink_deg=per[wk]["kink_deg"], kink_frame=per[wk]["kink_frame"], creases=per)
        ph["passed"] = None if bound is None else bool(ph["max_abs_change_deg"] <= bound and ph["kink_deg"] <= bound)
        out["phases"][name] = ph
    verdicts = [ph["passed"] for ph in out["phases"].values() if ph["passed"] is not None]
    out["criterion"] = dict(phases_passed=(all(verdicts) if verdicts else None), bounds_deg=PHASE_BOUNDS_DEG,
                            self_intersections_max=max(r["self_intersections"] for r in out["per_frame"]))

    log(f"{run_dir}: {len(fr)} frames to t = {fr[-1] * dt:g} s; xi {xi * 1e3:g} mm, d_hat {d_hat * 1e3:g} mm")
    log(f"{'crease':18s} {'hinges':>6s} {'|rest| rec':>11s} {'|rest| mesh':>11s} {'last max|d|':>11s} {'last mean d':>11s} "
        f"{'max|d| (frame)':>15s} {'first ' + str(first):>8s}")
    for k, c in out["creases"].items():
        log(f"{k:18s} {c['hinges']:6d} {c['rest_deg_record']:11.4f} {c['rest_deg_mesh']:11.4f} "
            f"{c['last_max_abs_change_deg']:11.4f} {c['last_mean_change_deg']:11.4f} "
            f"{c['max_abs_change_deg']:9.4f} ({c['at_frame']:3d}) {c['first_frames_max_abs_change_deg']:8.4f}")
    log("panels' interior |dihedral| at the last frame (deg): " +
        ", ".join(f"{k} {v:.3f}" for k, v in out["interior_max_abs_dihedral_deg_last"].items()))
    rp = out["rest_pairs"]
    log(f"rest pairs within xi + d_hat = {rp['reach_m'] * 1e3:g} mm: {rp['vertex_triangle']} vertex-triangle, "
        f"{rp['edge_edge']} edge-edge ({rp['inside_xi_at_rest']} inside xi), on {rp['vertices']} vertices")
    log(f"{'frame':>5s} {'t (s)':>7s} {'crease max|d|':>13s} {'deform max':>11s} {'rate max':>9s} {'pairs: deform':>13s} "
        f"{'rate':>8s} {'min VT':>9s} {'min EE':>9s} {'in xi':>5s} {'x-ings':>6s}")
    for r in out["per_frame"]:
        if r["frame"] <= first or r["frame"] == fr[-1] or r["frame"] % 10 == 0:
            log(f"{r['frame']:5d} {r['t']:7.3f} {r['crease_max_abs_change_deg']:13.4f} {r['deform_max_m'] * 1e3:9.4f}mm "
                f"{r['deform_rate_max_m_s']:7.4f}/s {r['pair_vertices_deform_max_m'] * 1e3:11.4f}mm "
                f"{r['pair_vertices_rate_max_m_s']:6.4f}/s {r['pairs_min_vt_m'] * 1e3:7.4f}mm "
                f"{r['pairs_min_ee_m'] * 1e3:7.4f}mm {r['pairs_inside_xi']:5d} {r['self_intersections']:6d}")
    if out["phases"]:
        log(f"{'phase':18s} {'t (s)':>11s} {'bound':>6s} {'max |change| (crease, frame)':>38s} "
            f"{'kink (crease, frame)':>36s}  verdict")
        for name, ph in out["phases"].items():
            log(f"{name:18s} {ph['t0']:5.2f}-{ph['t1']:5.2f} {'-' if ph['bound_deg'] is None else ph['bound_deg']:>6} "
                f"{ph['max_abs_change_deg']:9.3f} ({ph['worst_crease']}, {ph['at_frame']}) "
                f"{ph['kink_deg']:9.3f} ({ph['worst_kink_crease']}, {ph['kink_frame']})  "
                f"{'reported' if ph['passed'] is None else 'PASS' if ph['passed'] else 'FAIL'}")
    cr = out["criterion"]
    log(f"creases: {'reported, no verdict (no hand: a weightless body does not load its creases)' if cr['phases_passed'] is None else 'PASS' if cr['phases_passed'] else 'FAIL'}"
        f"; self-intersections at any frame: {cr['self_intersections_max']}")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", nargs="?", help="the run's output directory (surface_<n>.bgeo, resolved_config.json)")
    ap.add_argument("--plane", default=os.path.join(ASSET, "plane_a4.json"), help="the plane's record")
    ap.add_argument("--first", type=int, default=5, help="the first frames reported one by one (default 5)")
    ap.add_argument("--meta", default=None, help="the bake's record of the run's throw, for its phases (default: by the strip's key "
                                                  "file's name: hand_meta.json, hand_meta_glide.json)")
    ap.add_argument("--json", default=None, help="write the numbers to this JSON file")
    ap.add_argument("--rest", action="store_true",
                    help="no run: the plane's rest pairs inside the pair offset xi and the ones CCD cannot step from")
    ap.add_argument("--xi", type=float, default=None,
                    help="the pair offset for --rest in m (default the scenes': twice the plane's per-surface "
                         "offset, gen_teaser_scene.plane_contact_offset, i.e. the paper's thickness)")
    a = ap.parse_args(argv)
    if a.rest:
        V, F, rec = load_plane(a.plane)
        if a.xi is not None:
            xi = a.xi
        else:
            import gen_teaser_scene as gts        # the scenes' per-surface offset (a lazy import: gtm and its numpy)
            xi = 2.0 * gts.plane_contact_offset(rec)
        r = rest_contact(V, F, xi)
        print(f"{a.plane}: layer_gap {rec['layer_gap_m'] * 1e3:g} mm; pair offset xi {xi * 1e3:g} mm: "
              f"{r['vertex_triangle_inside']} vertex-triangle and {r['edge_edge_inside']} edge-edge pairs inside xi at "
              f"rest (min {r['min_vertex_triangle_m'] * 1e3:.4f} and {r['min_edge_edge_m'] * 1e3:.4f} mm), of which "
              f"{r['vertex_triangle_locked']} and {r['edge_edge_locked']} locked at toi = 0 (a vertex pair <= xi)"
              if r["vertex_triangle_inside"] and r["edge_edge_inside"] else
              f"{a.plane}: pair offset xi {xi * 1e3:g} mm: {r}")
        for p in r["close_vertex_pairs"]:
            print(f"  vertices {p['vertices']}: {p['distance_m'] * 1e3:.4f} mm apart at "
                  f"{np.round(np.asarray(p['at_m']) * 1e3, 2).tolist()} mm")
        if a.json:
            with open(a.json, "w") as f:
                json.dump(r, f, indent=1)
        return 0 if r["vertex_triangle_locked"] + r["edge_edge_locked"] == 0 else 1
    if not a.run:
        ap.error("a run directory, or --rest")
    out = analyse(a.run, a.plane, a.first, meta_path=a.meta)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    cr = out["criterion"]
    return 0 if cr["phases_passed"] is not False and cr["self_intersections_max"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
