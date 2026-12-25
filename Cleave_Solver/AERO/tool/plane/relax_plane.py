#!/usr/bin/env python
"""The plane's rest shape, pre-relaxed by the contact solver (S4 sec. 1 as amended, Task 4 fix round 4).

From the repository root, after the generator (the committed plane):
  uv run --project tool/plane python tool/plane/gen_paper_plane.py --layer-gap 6 --k-bend-factor 10
  uv run --project tool/plane python tool/plane/relax_plane.py      # asset/aero/plane_a4.obj relaxed in place,
                                                                    # plane_a4.json gains its `relaxation` block

Why. The generator's folded shape starts with non-incident contact pairs inside the solver's contact offset (xi =
twice the per-vertex `thickness` the teaser's scenes write, 1e-4 m): 4 vertex-triangle and 14 edge-edge pairs at the
fold vertex V, where the flap's wing crease runs under the wing with a clearance going to 0 by construction. The
solver leaves a pair that starts inside the offset alone until a motion first closes it, then pushes it out to the
offset's target within a step: in the throw that pop closed the keel crease ahead of the held strip by 14 deg in one
frame, whatever the bending stiffness or the thrust's acceleration (doc/aero-s4-teaser.md sec. 2.2). Relaxed once,
the rest shape has no pair inside the offset.

How. A scene of the plane alone (gravity off, no hand, no strip, no floor; the teaser's contact section, d_hat 1e-4,
and the plane's contact thickness and material as gen_teaser_scene.py writes them) runs under cs_run for up to
--max-frames frames of the teaser's dt, 5 ms. The relaxed shape is the first frame by which, for SETTLE consecutive
frames, (a) no vertex moved faster than SPEED_TOL = 1e-4 m/s since the frame before and (b) no contact pair sits
inside the offset (check_creases.rest_contact: none inside xi). Its positions (the bgeo's, float32) become the rest
shape: the OBJ is rewritten with the same topology and vertex order.

The opening. The solver activates a pair only when its continuous collision detection reports a hit, which takes a
motion that closes the pair; a plane at rest, gravity off, is in equilibrium and never moves, so the pairs it starts
with inside the offset stay there (the committed plane: 200 frames, no active pair, the 18 pairs inside, its vertices
still to 3e-6 m/s, float32's noise). When the first run settles with pairs inside, they are opened to the offset's
target, xi + d_hat (the distance the solver drives an active pair to, `delta = d_hat + xi` in
src/contact/contact_system.cu), by position projection with equal masses (each pair's two sides move apart along its
closest-point direction, the vertex-triangle and edge-edge pairs' sides split by their barycentric weights), repeated
until none is inside xi; the opened mesh is then run again as its own rest shape and must settle by the same criteria
(the solver's check that it is at rest and clear). The relaxed shape is then the opened mesh itself, which the run's
settled frame equals to the bgeo's float32 storage: every vertex the opening did not move keeps the generator's
coordinates exactly.

Refused (exit 2, nothing written): no settled frame within --max-frames, an opening that does not clear the offset in
OPEN_SWEEPS sweeps, a held-strip vertex moved by more than STRIP_TOL = 1e-7 m (the bgeo's float32 storage; within it
the strip keeps the generator's coordinates exactly), a panel's interior hinge bent beyond MAX_PANEL_BEND_DEG = 2 deg,
a crease whose hinges end farther than MAX_CREASE_CHANGE_DEG = 2 deg from the generator's requested
fold angle, a record already relaxed (the generator's output is relaxed once), a failed run.

The record, plane_a4.json `relaxation` (the rest of the JSON stays the generator's: the requested folds, the report on
the generated mesh): the run (frames, the settled frame, its largest vertex speed), the scene's contact numbers, the
per-crease change of the hinge angles from the requested fold angles (largest and mean) and the panels' interior bend,
the largest vertex displacement and the held strip's, the rest pairs inside xi before and after, the rest-clearance
report (panel_mesh.rest_clearance) recomputed on the relaxed mesh, the relaxed bounding box and centre of mass, the
solver's own sweep (the frames it reported pairs inside the offset), and the SHA-256 of the generator's OBJ and of the
relaxed one (each as LF text): the generator's output is the relaxation's input, which a test regenerates and checks.

--dry-run runs and reports without writing. --work sets the run's directory (default output/relax_plane: the scene,
the input's copy, the run's frames and log; never committed).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_creases as cc  # noqa: E402
import gen_teaser_scene as gts  # noqa: E402
import panel_mesh as pm  # noqa: E402
from bgeo import frames as run_frames, read_frame  # noqa: E402

ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
PLANE = os.path.join(ROOT, "asset", "aero", "plane_a4.json")
CS_RUN = os.path.join(ROOT, "build", "win-release-double", "Release", "cs_run.exe")
WORK = os.path.join(ROOT, "output", "relax_plane")
DT = gts.DT                          # the teaser's simulation.dt
SPEED_TOL = 1e-4                     # m/s: no vertex faster than this between two frames
SETTLE = 5                           # consecutive frames that meet both criteria
MAX_FRAMES = 200                     # 1 s
MAX_CREASE_CHANGE_DEG = 2.0          # the hinges of a crease against the requested fold angle
MAX_PANEL_BEND_DEG = 2.0             # a panel's interior hinges (flat in the generator's mesh)
STRIP_TOL = 1e-7                     # m: the held strip does not move (the bgeo stores float32)
RELAXED_HEADER = "# relaxed by tool/plane/relax_plane.py"
OPEN_SWEEPS = 50                     # projection sweeps of the opening at most


class Refusal(Exception):
    pass


def read_obj_text(path):
    """(header comment lines, vertices [n, 3] float64, face lines) of an OBJ as the generator writes it."""
    head, V, faces = [], [], []
    with open(path, encoding="ascii") as f:
        for line in f.read().splitlines():
            if line.startswith("#"):
                head.append(line)
            elif line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                faces.append(line)
    return head, np.array(V), faces


def sha256_lf(path):
    """SHA-256 of a text file with its line ends as LF (a checkout with core.autocrlf writes CRLF)."""
    with open(path, "rb") as f:
        return hashlib.sha256(f.read().replace(b"\r\n", b"\n")).hexdigest()


def relax_scene(plane, obj_path, out_dir, frames):
    """The plane alone: gravity off, no hand, no strip, no floor; the teaser's contact and the plane's material and
    contact numbers as gen_teaser_scene.py writes them; in the plane's own frame."""
    con = plane["contact"]
    return {
        "_comment": "tool/plane/relax_plane.py: the paper plane alone, gravity off, relaxed by the contact solver "
                    "(Task 4 fix round 4); a work file, regenerated by every run",
        "simulation": {"dt": DT, "frames": int(frames), "gravity": [0.0, 0.0, 0.0], "output_dir": out_dir,
                       "save_bgeo": True, "save_every": 1},
        "contact": json.loads(json.dumps(gts.CONTACT)),
        "newton": json.loads(json.dumps(gts.NEWTON)),
        "linear_solver": dict(gts.LINEAR_SOLVER),
        "materials": {"paper": gts.paper_material(plane)},
        "bodies": [{"name": "plane", "type": "cloth", "file": obj_path, "material": "paper", "move_to_origin": False,
                    "rotation": [0.0, 0.0, 0.0], "translation": [0.0, 0.0, 0.0], "initial_velocity": [0.0, 0.0, 0.0],
                    "thickness": gts.plane_contact_offset(plane), "friction": float(con["friction"]),
                    "self_collision": bool(con["self_collision"])}],
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False, "debug_check_penetration": True},
    }


def settled_frame(speeds, inside, settle=SETTLE, speed_tol=SPEED_TOL):
    """The first frame f (index into the run's frames) by which `settle` consecutive frames f - settle + 1 .. f have
    speeds[k] < speed_tol and inside[k] == 0; speeds[0] (no frame before) never qualifies. None if no such frame.
    `inside` may be a callable k -> count, evaluated only where the speed qualifies."""
    run = 0
    for k in range(1, len(speeds)):
        ok = speeds[k] < speed_tol and (inside(k) if callable(inside) else inside[k]) == 0
        run = run + 1 if ok else 0
        if run >= settle:
            return k
    return None


def crease_changes(V0, V, F, rec):
    """Per fold: the hinges' |angle| against the requested fold angle (largest and mean change, deg), and the panels'
    largest interior |dihedral| (deg), on the mesh V; V0 the generated mesh, whose hinges carry the requested angles."""
    creases, interior = cc.crease_hinges(F, rec)
    out = {}
    for fo in rec["folds"]:
        H = creases[fo["name"]]
        want = abs(float(fo["signed_angle_deg"]))
        d = np.abs(np.degrees(pm.hinge_angles(V, H))) - want
        d0 = np.abs(np.degrees(pm.hinge_angles(V0, H))) - want
        i = int(np.argmax(np.abs(d)))
        out[fo["name"]] = dict(requested_deg=want, hinges=int(len(H)), max_abs_change_deg=float(np.abs(d).max()),
                               mean_change_deg=float(d.mean()), at_hinge_mid_m=(0.5 * (V[H[i, 1]] + V[H[i, 2]])).tolist(),
                               generated_max_abs_change_deg=float(np.abs(d0).max()))
    bend = {name: float(np.abs(np.degrees(pm.hinge_angles(V, H))).max()) for name, H in interior.items()}
    return out, bend


def closest_on_triangle(p, a, b, c):
    """Barycentric weights (wa, wb, wc) of the point of triangle abc closest to p (Ericson, Real-Time Collision
    Detection, 5.1.5)."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = ab @ ap, ac @ ap
    if d1 <= 0 and d2 <= 0:
        return 1.0, 0.0, 0.0
    bp = p - b
    d3, d4 = ab @ bp, ac @ bp
    if d3 >= 0 and d4 <= d3:
        return 0.0, 1.0, 0.0
    vc = d1 * d4 - d3 * d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        v = d1 / (d1 - d3)
        return 1.0 - v, v, 0.0
    cp = p - c
    d5, d6 = ab @ cp, ac @ cp
    if d6 >= 0 and d5 <= d6:
        return 0.0, 0.0, 1.0
    vb = d5 * d2 - d1 * d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        w = d2 / (d2 - d6)
        return 1.0 - w, 0.0, w
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return 0.0, 1.0 - w, w
    den = 1.0 / (va + vb + vc)
    v, w = vb * den, vc * den
    return 1.0 - v - w, v, w


def closest_on_segments(p1, q1, p2, q2):
    """Parameters (s, t) of the closest points p1 + s (q1 - p1) and p2 + t (q2 - p2) (Ericson 5.1.9)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    c, b = d1 @ r, d1 @ d2
    den = a * e - b * b
    s = float(np.clip((b * f - c * e) / den, 0.0, 1.0)) if den > 1e-30 else 0.0
    t = (b * s + f) / e
    if t < 0.0:
        t, s = 0.0, float(np.clip(-c / a, 0.0, 1.0))
    elif t > 1.0:
        t, s = 1.0, float(np.clip((b - c) / a, 0.0, 1.0))
    return s, t


def open_pairs(V, F, xi, target, sweeps=OPEN_SWEEPS):
    """The pairs inside xi pushed out to `target` by position projection with equal masses, sweep after sweep until
    none is inside xi. Returns (X, sweeps taken, pairs projected, the vertices moved)."""
    X = np.array(V, float)
    moved, projected = set(), 0
    for sweep in range(sweeps):
        (vv, tt, dvt), (ea, eb, dee) = pm.near_pairs(X, F, xi)
        if len(vv) == 0 and len(ea) == 0:
            return X, sweep, projected, sorted(moved)
        for v, t in zip(vv.tolist(), tt.tolist()):
            ids = F[t]
            w = np.array(closest_on_triangle(X[v], X[ids[0]], X[ids[1]], X[ids[2]]))
            q = w @ X[ids]
            d = float(np.linalg.norm(X[v] - q))
            if d >= target:
                continue
            n = (X[v] - q) / d
            lam = (target - d) / (1.0 + float(w @ w))
            X[v] += lam * n
            X[ids] -= lam * w[:, None] * n
            moved.update([v, *ids.tolist()])
            projected += 1
        for (a0, a1), (b0, b1) in zip(ea.tolist(), eb.tolist()):
            s_, t_ = closest_on_segments(X[a0], X[a1], X[b0], X[b1])
            p = X[a0] + s_ * (X[a1] - X[a0])
            q = X[b0] + t_ * (X[b1] - X[b0])
            d = float(np.linalg.norm(p - q))
            if d >= target:
                continue
            n = (p - q) / d
            ga, gb = np.array([1.0 - s_, s_]), np.array([1.0 - t_, t_])
            lam = (target - d) / float(ga @ ga + gb @ gb)
            X[[a0, a1]] += lam * ga[:, None] * n
            X[[b0, b1]] -= lam * gb[:, None] * n
            moved.update([a0, a1, b0, b1])
            projected += 1
    raise Refusal(f"the opening left pairs inside xi after {sweeps} sweeps")


def check_relaxed(V0, V, F, rec):
    """The relaxed shape V against the generator's V0: the creases within MAX_CREASE_CHANGE_DEG of their requested
    angles, the panels' interior hinges within MAX_PANEL_BEND_DEG, the held strip unmoved (STRIP_TOL). Returns (V with
    the strip at V0's coordinates exactly, creases, bends, the displacements); Refusal otherwise."""
    creases, bend = crease_changes(V0, V, F, rec)
    worst = max(creases.items(), key=lambda kv: kv[1]["max_abs_change_deg"])
    if worst[1]["max_abs_change_deg"] > MAX_CREASE_CHANGE_DEG:
        raise Refusal(f"crease {worst[0]}: a hinge {worst[1]['max_abs_change_deg']:.3f} deg from the requested "
                      f"{worst[1]['requested_deg']:.4f} deg (bound {MAX_CREASE_CHANGE_DEG:g} deg)")
    panel, b = max(bend.items(), key=lambda kv: kv[1])
    if b > MAX_PANEL_BEND_DEG:
        raise Refusal(f"panel {panel}: an interior hinge bent {b:.3f} deg (bound {MAX_PANEL_BEND_DEG:g} deg)")
    disp = np.linalg.norm(V - V0, axis=1)
    S = np.asarray(rec["held_strip"]["vertices"], np.int64)
    if disp[S].max() > STRIP_TOL:
        raise Refusal(f"the held strip moved: vertex {int(S[np.argmax(disp[S])])} by {disp[S].max():.3e} m "
                      f"(the keys are the generator's strip; bound {STRIP_TOL:g} m)")
    V = np.array(V, float)
    V[S] = V0[S]
    return V, creases, bend, disp


def sweep_frames(log_path):
    """{step: pairs} from the run's log lines 'frame N: K pairs violate the minimum separation' (or, from S7 Task 13 on,
    'frame N (step N): K pairs ...'; both forms are read)."""
    import re
    pat = re.compile(r"frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation")
    out = {}
    if os.path.isfile(log_path):
        with open(log_path, errors="replace") as f:
            for line in f:
                m = pat.search(line)
                if m:
                    out[int(m.group(1))] = int(m.group(2))
    return out


def run_relaxation(rec, V_in, head, faces, F, xi, cs_run, work, name, max_frames, log):
    """One cs_run of the plane alone, gravity off, on the mesh V_in (its own rest shape). Returns dict(P (frames),
    speeds, inside (callable), settled (frame index or None), log path, still_with_pairs (the frame by which the plane
    has been still for SETTLE frames with pairs inside xi, else None))."""
    run_dir = os.path.join(work, name)
    if os.path.isdir(run_dir):
        shutil.rmtree(run_dir)
    os.makedirs(work, exist_ok=True)
    inp = os.path.join(work, name + "_input.obj")
    with open(inp, "w", encoding="ascii", newline="\n") as fh:
        for line in head:
            fh.write(line + "\n")
        fh.writelines(f"v {p[0]:.17g} {p[1]:.17g} {p[2]:.17g}\n" for p in V_in)
        fh.writelines(line + "\n" for line in faces)
    scene_path = os.path.join(work, name + "_scene.json")
    with open(scene_path, "w", encoding="ascii", newline="\n") as f:
        f.write(gts.dumps(relax_scene(rec, os.path.abspath(inp), os.path.abspath(run_dir), max_frames)))
    log_path = os.path.join(work, name + ".log")
    t0 = time.time()
    log(f"relax: {cs_run} {scene_path} ({max_frames} frames at most, gravity off, xi {xi * 1e3:g} mm)")
    with open(log_path, "w") as lf:
        rc = subprocess.run([cs_run, scene_path], cwd=ROOT, stdout=lf, stderr=subprocess.STDOUT).returncode
    if rc != 0:
        raise Refusal(f"cs_run exited {rc} (log {log_path})")
    fr = run_frames(run_dir)
    if not fr or fr[0] != 0 or fr != list(range(len(fr))):
        raise Refusal(f"{run_dir}: the frames are not 0..n")
    P0, T0 = read_frame(run_dir, 0)
    if len(P0) != len(V_in) or not np.array_equal(np.sort(T0, 1), np.sort(F, 1)):
        raise Refusal(f"{run_dir}: frame 0 is not the plane's mesh")
    if np.abs(P0 - V_in).max() > 1e-7:
        raise Refusal(f"{run_dir}: frame 0 is {np.abs(P0 - V_in).max():.2e} m off the input (float32 storage: 1e-7)")
    P = [read_frame(run_dir, f)[0] for f in fr]
    speeds = np.array([np.inf] + [float(np.linalg.norm(P[k] - P[k - 1], axis=1).max() / DT) for k in range(1, len(P))])
    cache = {}

    def inside(k):
        if k not in cache:
            r = cc.rest_contact(P[k], F, xi)
            cache[k] = r["vertex_triangle_inside"] + r["edge_edge_inside"]
        return cache[k]

    k = settled_frame(speeds, inside)
    still = None if k is not None else settled_frame(speeds, lambda j: 0)
    log(f"relax: {name}: {len(P) - 1} frames in {time.time() - t0:.0f} s; "
        + (f"settled at frame {k}: largest vertex speed {speeds[k]:.2e} m/s, no pair inside xi for {SETTLE} frames"
           if k is not None else
           f"not settled: the last frame's largest vertex speed {speeds[-1]:.2e} m/s, {inside(len(P) - 1)} pairs "
           f"inside xi"))
    sw = sweep_frames(log_path)
    return dict(P=P, speeds=speeds, inside=inside, settled=k, still_with_pairs=still, log=log_path,
                sweep_steps=sorted(st for st, n in sw.items() if n > 0), frames=len(P) - 1)


def relax(plane_json=PLANE, cs_run=CS_RUN, work=WORK, max_frames=MAX_FRAMES, log=print, force=False):
    """Run the relaxation and measure it; returns dict(V_new, record, head, faces, obj_path). Raises Refusal."""
    with open(plane_json) as f:
        rec = json.load(f)
    if "relaxation" in rec and not force:
        raise Refusal(f"{plane_json} is already relaxed (its `relaxation` block): relax the generator's output, once")
    obj_path = os.path.join(os.path.dirname(os.path.abspath(plane_json)), rec["obj"])
    head, V0, faces = read_obj_text(obj_path)
    F = np.array([[int(x.split("/")[0]) - 1 for x in line.split()[1:4]] for line in faces], dtype=np.int64)
    xi = 2.0 * gts.plane_contact_offset(rec)
    target = xi + float(gts.CONTACT["d_hat"])
    first = run_relaxation(rec, V0, head, faces, F, xi, cs_run, work, "run", max_frames, log)
    opening = None
    if first["settled"] is not None:
        last, k = first, first["settled"]
    elif first["still_with_pairs"] is not None:
        j = first["still_with_pairs"]
        # the plane is still: frame j is the generator's mesh to the bgeo's float32 storage, so the opening starts
        # from the generator's exact coordinates
        X, sweeps, projected, moved = open_pairs(V0, F, xi, target)
        dmove = np.linalg.norm(X - V0, axis=1)
        log(f"relax: the plane is still with {first['inside'](j)} pairs inside xi at frame {j}: opened to "
            f"{target * 1e3:g} mm in {sweeps} sweeps ({projected} projections, {int((dmove > 0).sum())} vertices "
            f"moved, the largest move {dmove.max() * 1e3:.4f} mm)")
        opening = dict(target_m=target, from_frame=int(j), frame_off_generated_m=float(np.abs(first["P"][j] - V0).max()),
                       sweeps=int(sweeps), projections=int(projected),
                       vertices_moved=int((dmove > 0).sum()), vertices_in_projected_pairs=len(moved),
                       max_move_m=float(dmove.max()),
                       first_run=dict(frames=first["frames"], largest_vertex_speed_last_m_s=float(first["speeds"][-1]),
                                      pairs_inside_xi_last=int(first["inside"](len(first["P"]) - 1)),
                                      sweep_steps_reported=len(first["sweep_steps"]),
                                      active_pairs="none at any frame: a plane at rest never closes a pair, so the "
                                                   "solver's collision detection never reports one"))
        last = run_relaxation(rec, X, head, faces, F, xi, cs_run, work, "opened", max_frames, log)
        if last["settled"] is None:
            raise Refusal("the opened mesh does not settle as its own rest shape (log " + last["log"] + ")")
        k = last["settled"]
    else:
        raise Refusal(f"not settled within {max_frames} frames: the last frame's largest vertex speed "
                      f"{first['speeds'][-1]:.2e} m/s (raise --max-frames)")
    P, speeds = last["P"], last["speeds"]
    # the relaxed shape: the settled frame; after an opening, the opened mesh itself, which the run has just shown to
    # be at rest and clear (its settled frame is it to the bgeo's float32 storage), so that every vertex the opening
    # did not move keeps the generator's coordinates exactly
    V = P[k] if opening is None else X
    if opening is not None:
        opening["settled_frame_off_by_m"] = float(np.abs(P[k] - X).max())
    V, creases, bend, disp = check_relaxed(V0, V, F, rec)
    i = int(np.argmax(disp))
    S = np.asarray(rec["held_strip"]["vertices"], np.int64)
    before, after = cc.rest_contact(V0, F, xi), cc.rest_contact(V, F, xi)
    tri_panel = cc.triangle_panels(rec, len(F))
    names = [p["name"] for p in rec["panels"]]
    w = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
    reported = last["sweep_steps"]
    record = dict(
        tool="tool/plane/relax_plane.py",
        note="the committed plane_a4.obj is this relaxation of the generator's mesh (same topology and vertex order); "
             "the rest of this JSON is the generator's (the requested folds, the report on the generated mesh). "
             "Regenerate: gen_paper_plane.py --layer-gap 6 --k-bend-factor 10, then relax_plane.py",
        why="the generator's mesh starts with contact pairs inside the solver's offset at V, which the solver pushes "
            "out the first time a motion closes them: the pop bent the keel crease ahead of the strip 14 deg in the "
            "throw (Task 4 fix rounds 2-3); relaxed once, none is inside",
        scene=dict(gravity=[0.0, 0.0, 0.0], dt_s=DT, d_hat_m=float(gts.CONTACT["d_hat"]),
                   contact_thickness_m=gts.plane_contact_offset(rec), pair_offset_xi_m=xi,
                   k_bend=float(rec["material"]["k_bend"]), mu_mem=float(rec["material"]["mu_mem"]),
                   hand=None, strip=None, floor=None),
        criteria=dict(speed_below_m_s=SPEED_TOL, pairs_inside_xi=0, consecutive_frames=SETTLE,
                      crease_change_bound_deg=MAX_CREASE_CHANGE_DEG),
        method=("the contact solver's run settled with no pair inside xi" if opening is None else
                "the plane at rest left its pairs inside xi alone, so they were opened to the solver's target "
                "(opening) and the opened mesh settled as its own rest shape under the solver"),
        opening=opening,
        frames_run=int(len(P) - 1), settled_frame=int(k), settled_t_s=float(k * DT),
        final_max_vertex_speed_m_s=float(speeds[k]),
        creases=creases, panel_interior_max_abs_dihedral_deg=bend,
        max_vertex_displacement_m=float(disp[i]), max_displacement_vertex=i,
        max_displacement_at_m=V0[i].tolist(), strip_max_displacement_m=float(disp[S].max()),
        rest_pairs_inside_xi=dict(
            xi_m=xi,
            before={k2: before[k2] for k2 in ("vertex_triangle_inside", "edge_edge_inside", "vertex_triangle_locked",
                                              "edge_edge_locked", "min_vertex_triangle_m", "min_edge_edge_m")},
            after={k2: after[k2] for k2 in ("vertex_triangle_inside", "edge_edge_inside", "vertex_triangle_locked",
                                            "edge_edge_locked", "min_vertex_triangle_m", "min_edge_edge_m")}),
        rest_clearance_m=pm.rest_clearance(V, F, tri_panel, names),
        bbox_m=[V.min(0).tolist(), V.max(0).tolist()], area_m2=float(w.sum()),
        center_of_mass_m=((w[:, None] * V[F].mean(axis=1)).sum(0) / w.sum()).tolist(),
        solver_sweep=dict(steps_reported=len(reported), last_step_reported=reported[-1] if reported else None,
                          note="the solver's debug sweep ('pairs violate the minimum separation': vertex-triangle "
                               "pairs inside xi), per step of the settled run"),
        input_obj_sha256=sha256_lf(obj_path),
    )
    return dict(V=V, V0=V0, F=F, rec=rec, record=record, head=head, faces=faces, obj_path=obj_path)


def write(res, out_obj, out_json):
    """The relaxed OBJ (the input's header, its relaxation line replaced rather than stacked under --force, the
    vertices, the faces) and the record with its `relaxation` block: both written to temporaries beside them, then
    renamed, the JSON first, so that an interrupted write leaves either the old pair or a JSON whose output hash
    the OBJ does not match (test_relax_plane.py checks it), never an OBJ relaxed without its record."""
    V, faces = res["V"], res["faces"]
    head = [line for line in res["head"] if not line.startswith(RELAXED_HEADER)]
    rec = dict(res["rec"])
    tmp_obj, tmp_json = out_obj + ".tmp", out_json + ".tmp"
    with open(tmp_obj, "w", encoding="ascii", newline="\n") as fh:
        for line in head:
            fh.write(line + "\n")
        fh.write(RELAXED_HEADER + ": the contact solver's rest shape of the plane alone, gravity off "
                 "(plane_a4.json `relaxation`)\n")
        fh.writelines(f"v {p[0]:.17g} {p[1]:.17g} {p[2]:.17g}\n" for p in V)
        fh.writelines(line + "\n" for line in faces)
    rec["relaxation"] = dict(res["record"], output_obj_sha256=sha256_lf(tmp_obj))
    with open(tmp_json, "w", encoding="ascii", newline="\n") as fh:
        fh.write(json.dumps(rec, indent=1) + "\n")
    os.replace(tmp_json, out_json)
    os.replace(tmp_obj, out_obj)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plane", default=PLANE, help="the generator's record (its OBJ beside it); relaxed in place")
    ap.add_argument("--cs-run", default=CS_RUN, help="the contact solver's runner")
    ap.add_argument("--work", default=WORK, help="the run's directory (default output/relax_plane)")
    ap.add_argument("--max-frames", type=int, default=MAX_FRAMES, help="frames of 5 ms at most (default 200)")
    ap.add_argument("--dry-run", action="store_true", help="run and report; write nothing")
    ap.add_argument("--force", action="store_true", help="relax a record already relaxed (not the pipeline)")
    a = ap.parse_args(argv)
    try:
        res = relax(a.plane, a.cs_run, a.work, a.max_frames, force=a.force)
    except Refusal as e:
        print(f"REFUSED (nothing written): {e}", file=sys.stderr)
        return 2
    r = res["record"]
    worst = max(r["creases"].items(), key=lambda kv: kv[1]["max_abs_change_deg"])
    print(f"relaxed: settled at frame {r['settled_frame']} of {r['frames_run']}; largest vertex speed "
          f"{r['final_max_vertex_speed_m_s']:.2e} m/s; largest displacement {r['max_vertex_displacement_m'] * 1e3:.4f} mm "
          f"(vertex {r['max_displacement_vertex']}), the strip's {r['strip_max_displacement_m'] * 1e3:.5f} mm; "
          f"crease change at most {worst[1]['max_abs_change_deg']:.3f} deg ({worst[0]}); pairs inside xi "
          f"{r['rest_pairs_inside_xi']['before']['vertex_triangle_inside']} + "
          f"{r['rest_pairs_inside_xi']['before']['edge_edge_inside']} -> "
          f"{r['rest_pairs_inside_xi']['after']['vertex_triangle_inside']} + "
          f"{r['rest_pairs_inside_xi']['after']['edge_edge_inside']}")
    if a.dry_run:
        print("dry run: nothing written")
        return 0
    obj = res["obj_path"]
    write(res, obj, a.plane)
    print(f"wrote {obj} and {a.plane}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
