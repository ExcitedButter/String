#!/usr/bin/env python
"""The glide check of a launched plane's run (S5 Task 2; doc/aero-s5-glide-plan.md Ruling 3): the centre's path, its speed, the
pitch / roll / yaw history, the glide ratio over the flight, whether the pitch stays within +-30 deg of the release attitude, the
flight's duration and how it ended, and the verdict, PASS or FAIL, printed and as JSON.

    uv run --project tool/plane python tool/plane/check_glide.py output/s5/launch/E2 [--json F]

The run is aero_run's of a launch scene (gen_teaser_scene.py --launch: the plane alone, released with an initial velocity, no hand;
app/config/aero/launch_e1.json .. launch_e3.json): resolved_config.json, surface_<n>.bgeo at every frame (n = 0 the initial state,
frame n at t = n dt), run.txt and guard_stop.txt beside them when present. The plane is the bgeo's first vertices, in the OBJ's order.

A staged run (S5 Task 4: app/config/aero/teaser_glide.json, the plane held by the right hand until t_r, then free) is judged from the
release: `--from-release` (or `--from-t S`) starts the flight at the run's frame at t_r (the last frame the hand carries the plane),
so the release attitude is the pitch there, the ratio is measured from that centre, the windows and the trajectory are in flight
time (the run's clock is t + t_r; the report says so) and the release velocity is the centre's backward difference at that frame (the
staged body's `initial_velocity` is zero). Without it the flight starts at frame 0, as for a launch, and every number is what it was.

The path. The centre is the centre of mass of the sheet as the shell integrates it: the vertices' lumped masses, a third of each
triangle's sigma_s x factor x area (the body's mass_scale, the nose clip, included) on its three vertices, at every frame's
positions (float32); its velocity is the backward difference over dt, as in check_teaser. The attitude is the best rigid fit
(Kabsch) of the OBJ, whose frame has the nose along +x, the side along +y and up along +z, to the frame's vertices: the pitch is the
nose's elevation above the horizon (+ up), the yaw its heading from +x toward +y, the roll the bank (the side axis' elevation over
the up axis'), as check_teaser. The air's force on the plane is m (a - g) from the centre's path, a quadratic fit over each
WINDOW_S window (the air's alone while nothing touches the plane: before the landing); with the pitch's quadratic fit and the pitch
inertia about the centre of mass it gives the pitching moment and where the force normal to the nose axis would have to act to make it
(an estimate of the centre of pressure against the centre of mass: the drag's moment is in it).

The flight runs from the first frame until the first of: the landing (the plane's lowest vertex within xi + d_hat of the floor
plane, xi the body's contact offset), the plane leaving the air box (below), the last frame (not finite: the frame before it).

The air box. Its end along +x is read from the run's resolved config (box_x_limits: air.scene.box.domain_tiles[0] tiles of 1 m;
--box-x-end replaces it), and the report prints the limits it used. The air refuses a sheet whose band (band_cells cells of fine_level)
reaches an open side's layer (one coarse cell) -- "the sheet reaches an open side's layer", a fatal error of the run -- so a vertex
beyond x_end - layer - margin has left the box (3.9297 m in the teaser's 4 m box at L_b 5), and so has the centre beyond x_end - 0.1 m
(3.9 m); a run that the air ended with that refusal ended by the box. A run with no air section in its config and no --box-x-end has no
box rule. Only the +x end is checked: the launch scenes fly along +x.

The verdict. Ruling 3 of the plan asked, over the flight, a glide ratio (the horizontal distance of the centre from the first frame
over the height it lost) of at least RATIO_MIN (3) and the pitch within +-PITCH_BAND_DEG (30 deg) of the release attitude, the first
frame's, for at least HOLD_S (1 s). In the launch scenes' 4 m box the plane starts 1.04 m from its upstream end: a plane that picks up
speed leaves it after about 0.93 s (the air stops a sheet whose nose reaches x = 3.93 m, the centre then at about x = 3.8 m), so the
box can end a flight short of 1 s whatever the plane does. The controller therefore amended the criterion on 2026-10-08 (the 1 s was
written without the box in mind), and THE verdict is: the glide ratio is at least RATIO_MIN AND the pitch is within +-PITCH_BAND_DEG
of the release attitude at every frame of the whole flight the box allows, that flight lasting at least FLIGHT_MIN_S (0.9 s); PASS,
else FAIL. It is printed with the flight's duration and the reason it ended (the landing, the box's end, the last frame: a stop rule
or the run's end). The letter of Ruling 3 (the pitch within the band for at least HOLD_S from the release: the time to the first
frame outside it, or to the end of the flight) is kept as `verdict_letter`, labelled superseded. Exit status 0 PASS, 1 FAIL, 2 a
missing input.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from bgeo import frames as run_frames, read_frame  # noqa: E402

RATIO_MIN = 3.0            # Ruling 3: glide ratio (horizontal distance / height lost)
PITCH_BAND_DEG = 30.0      # Ruling 3: the pitch within this of the release attitude
HOLD_S = 1.0               # Ruling 3 by the letter (superseded): ... for at least this long
FLIGHT_MIN_S = 0.9         # the amended criterion (2026-10-08): the flight the box allows lasts at least this long
TILE_M = 1.0               # m: a level-0 tile of the air's box scene (src/air/README.md: domain_tiles [nx, ny, nz], the domain nx x ny x nz m)
CELL0_M = 0.125            # m: a cell at level 0 of the air's grid; a cell of level L is CELL0_M / 2^L (gen_teaser_scene.air_floor_z's too)
CENTRE_MARGIN_M = 0.1      # m: the plane's centre within this of the box's end has left it (the controller's rule: x_c > 3.9 m in the 4 m box)
DEFAULT_LAYER_M = 0.0625   # m: --box-x-end without an air section in the config: the teaser box's open layer (coarse_level 1) ...
DEFAULT_MARGIN_M = 0.0078125   # m: ... and the band's 2 cells of L_b 5
LAND_TOL = 1e-6            # m: a resting contact sits at xi + d_hat to round-off (check_throw.GAP_TOL)
WINDOW_S = 0.1             # s: the windows of the air's force
TRAJECTORY_S = 0.05        # s: the trajectory table's rows


class MissingInput(RuntimeError):
    pass


# ------------------------------------------------------------------------------------------------ geometry
def attitude(R):
    """(pitch, yaw, roll) in degrees of the rotation R applied to the plane's frame (nose +x, side +y, up +z)."""
    nose, side, up = R[:, 0], R[:, 1], R[:, 2]
    pitch = float(np.degrees(np.arcsin(np.clip(nose[2], -1.0, 1.0))))
    yaw = float(np.degrees(np.arctan2(nose[1], nose[0])))
    roll = float(np.degrees(np.arctan2(side[2], up[2])))
    return pitch, yaw, roll


def kabsch(X0, X):
    """The rotation R and the centres c0, c with R (X0 - c0) + c closest to X (least squares)."""
    c0, c = X0.mean(0), X.mean(0)
    U, _, Vt = np.linalg.svd((X0 - c0).T @ (X - c))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T, c0, c


def read_obj(path):
    """(V, F): the OBJ's vertices [n, 3] and 0-based triangles [k, 3]."""
    with open(path) as f:
        lines = f.read().splitlines()
    V = np.array([[float(x) for x in ln.split()[1:4]] for ln in lines if ln.startswith("v ")])
    F = np.array([[int(t.split("/")[0]) - 1 for t in ln.split()[1:4]] for ln in lines if ln.startswith("f ")])
    return V, F


def lumped_masses(V, F, sigma_tri):
    """Per vertex: a third of each incident triangle's sigma_s x factor x area (src/geometry/mesh.cpp shell_lumped_masses)."""
    P = V[F]
    area = 0.5 * np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1)
    m = np.zeros(len(V))
    for k in range(3):
        np.add.at(m, F[:, k], sigma_tri * area / 3.0)
    return m


# ------------------------------------------------------------------------------------------------ the air box
def box_x_limits(cfg=None, x_end=None):
    """The air box's end along +x and the plane's limits against it, as a dict, from the run's resolved config (air.scene:
    coarse_level, fine_level and box: domain_tiles, band_cells, boundary) or from `x_end` (m, the domain's end: --box-x-end,
    which keeps the config's layer and margin); None for a run with neither (no air section, no x_end): no box rule.
      x_end     the domain's end: domain_tiles[0] tiles of TILE_M;
      layer     the open +x side's layer, one coarse cell CELL0_M / 2^coarse_level (0 for a side that is not open);
      margin    band_cells cells of fine_level (CELL0_M / 2^fine_level each): the air refuses a sheet whose band reaches the
                layer ("the sheet reaches an open side's layer": E2 of S5 Task 2 at t = 0.939 s);
      vertex_x  x_end - layer - margin: a vertex beyond it has left the box (3.9297 m in the teaser's 4 m box at L_b 5);
      centre_x  x_end - CENTRE_MARGIN_M: the centre beyond it has (3.9 m in the 4 m box)."""
    layer, margin, source = DEFAULT_LAYER_M, DEFAULT_MARGIN_M, "defaults of the 4 m teaser box at L_b 5"
    air = (cfg or {}).get("air") or {}
    sc = air.get("scene") or {}
    box = sc.get("box") or {}
    if box.get("domain_tiles") and "coarse_level" in sc and "fine_level" in sc:
        is_open = box.get("boundary", {}).get("x+", "open") == "open"
        layer = CELL0_M / 2 ** int(sc["coarse_level"]) if is_open else 0.0
        margin = int(box.get("band_cells", 2)) * CELL0_M / 2 ** int(sc["fine_level"])
        source = (f"the run's resolved_config.json (domain_tiles {box['domain_tiles']}, coarse_level {sc['coarse_level']}, fine_level "
                  f"{sc['fine_level']}, band_cells {box.get('band_cells', 2)}, x+ {'open' if is_open else 'not open'})")
        if x_end is None:
            x_end = float(box["domain_tiles"][0]) * TILE_M
        else:
            source += f", its end replaced by --box-x-end {x_end:g}"
    elif x_end is None:
        return None
    else:
        source = f"--box-x-end {x_end:g} ({source})"
    x_end = float(x_end)
    return dict(x_end=x_end, layer=float(layer), margin=float(margin), vertex_x=x_end - layer - margin,
                centre_x=x_end - CENTRE_MARGIN_M, source=source)


def air_open_layer_time(log_text):
    """The time (s, a string) of the air's refusal of a sheet that reaches an open side's layer, from the run's console log
    ('fatal in frame N (coupled step M, t = T s): air: the wall build at step K (t = T s): the sheet reaches an open side's
    layer: ...'), None if the log has none."""
    m = re.search(r"t = ([0-9.]+) s\): air: the wall build.*the sheet reaches an open side's layer", log_text)
    return m.group(1) if m else None


# ------------------------------------------------------------------------------------------------ the flight and the verdict
def analyse_flight(t, com, pitch, floor_gap, d_hat, x_max=None, box_x=None, box_vertex_x=None, ratio_min=RATIO_MIN,
                   band_deg=PITCH_BAND_DEG, hold_s=HOLD_S, flight_min_s=FLIGHT_MIN_S, ended_at_box=False):
    """The flight and the verdict from the per-frame arrays: t [n] (s), com [n, 3] (m), pitch [n] (deg), floor_gap [n] (m: the
    lowest vertex less the floor and the plane's contact offset xi; in contact within d_hat), x_max [n] (the largest vertex x;
    optional). The flight is frame 0 to the first landing or box exit after it, else the last frame (the end is the box's when
    `ended_at_box`: the run stopped at the air's refusal of a sheet at the open layer). The box exit is the centre beyond `box_x`
    or a vertex beyond `box_vertex_x` (box_x_limits gives both from the run's config; None: no such limit). THE verdict (amended
    2026-10-08): the glide ratio >= ratio_min AND the pitch within band_deg of the first frame's at every frame of the flight AND
    the flight at least flight_min_s; `verdict_letter` is Ruling 3 as first written (the ratio and the pitch within the band for
    at least hold_s from the release), superseded."""
    t, com, pitch, floor_gap = (np.asarray(a, float) for a in (t, com, pitch, floor_gap))
    n = len(t)
    if n < 2:
        raise ValueError("a flight needs at least two frames")
    end, reason = n - 1, ("box" if ended_at_box else "last frame")
    for i in range(1, n):
        if floor_gap[i] <= d_hat + LAND_TOL:
            end, reason = i, "landing"
            break
        if (box_x is not None and com[i, 0] > box_x) or (box_vertex_x is not None and x_max is not None and x_max[i] > box_vertex_x):
            end, reason = i, "box"
            break
    d = com[end] - com[0]
    horizontal, lost = float(np.hypot(d[0], d[1])), float(com[0, 2] - com[end, 2])
    ratio = (math.inf if horizontal > 1e-9 else 0.0) if lost <= 1e-9 else horizontal / lost
    dev = np.abs(pitch[:end + 1] - pitch[0])
    outside = np.flatnonzero(dev > band_deg)
    j = int(outside[0]) if len(outside) else None
    hold = float(t[end] - t[0]) if j is None else float(t[j - 1] - t[0])      # to the last frame inside the band
    flight = float(t[end] - t[0])
    dt = float(np.median(np.diff(t)))
    ok_ratio, in_band, ok_flight = bool(ratio >= ratio_min), j is None, bool(flight >= flight_min_s - 1e-9)
    ok_hold = bool(hold >= hold_s - 1e-9)
    return dict(
        verdict="PASS" if ok_ratio and in_band and ok_flight else "FAIL", glide_ratio_ok=ok_ratio, pitch_in_band=in_band,
        flight_ok=ok_flight, flight_min_s=flight_min_s,
        verdict_letter="PASS" if ok_ratio and ok_hold else "FAIL", pitch_hold_ok=ok_hold,
        end_frame=int(end), end_t=float(t[end]), end_reason=reason, flight_s=flight,
        horizontal_m=horizontal, height_lost_m=lost, glide_ratio=None if math.isinf(ratio) else float(ratio),
        no_height_lost=bool(lost <= 1e-9), ratio_min=ratio_min,
        release_pitch_deg=float(pitch[0]), pitch_band_deg=band_deg, pitch_hold_s=hold, hold_min_s=hold_s,
        pitch_exit_t=None if j is None else float(t[j]), pitch_at_exit_deg=None if j is None else float(pitch[j]),
        pitch_dev_max_deg=float(dev.max()),
        pitch_in_band_s=float((dev <= band_deg).sum() * dt), pitch_min_deg=float(pitch[:end + 1].min()),
        pitch_max_deg=float(pitch[:end + 1].max()))


def air_force_windows(t, com, mass, g, t_end, window=WINDOW_S, pitch=None, yaw=None, inertia=None):
    """The air's force on the plane, m (a - g), from a quadratic fit of the centre's path over each window of the flight
    that fits in [0, t_end]: the force (N), its vertical part over the weight (what holds the plane up), and its part along
    the window's mean velocity (negative: drag). Windows with fewer than 5 frames are skipped. With the pitch and the yaw
    (deg per frame) and the plane's pitch inertia about its centre (kg m^2) each window also gets the pitch acceleration (a
    quadratic fit of the pitch), the nose-up moment the air puts on the plane, I alpha, the air's force along the normal of the
    plane's nose axis in the vertical plane of its heading, and the distance s (m, + ahead of the centre of mass along the nose)
    at which that normal force would have to act to make that moment: where the lift sits against the centre of mass (an
    estimate: the drag's moment is in it)."""
    t, com, g = np.asarray(t, float), np.asarray(com, float), np.asarray(g, float)
    rows, k = [], 0
    while (k + 1) * window <= t_end + 1e-9:
        t0, t1 = k * window, (k + 1) * window
        sel = (t >= t0 - 1e-9) & (t <= t1 + 1e-9)
        k += 1
        if sel.sum() < 5:
            continue
        tt = t[sel] - 0.5 * (t0 + t1)
        a = np.array([2.0 * np.polyfit(tt, com[sel, c], 2)[0] for c in range(3)])
        v = np.array([np.polyfit(tt, com[sel, c], 2)[1] for c in range(3)])
        F = mass * (a - g)
        row = dict(t0=t0, t1=t1, F_N=[float(x) for x in F], lift_over_weight=float(F[2] / (mass * abs(g[2]))),
                   F_along_v_N=float(F @ v / max(np.linalg.norm(v), 1e-12)), speed_m_s=float(np.linalg.norm(v)))
        if pitch is not None and yaw is not None and inertia is not None:
            th, ps = np.radians(np.mean(np.asarray(pitch, float)[sel])), np.radians(np.mean(np.asarray(yaw, float)[sel]))
            alpha = np.radians(2.0 * np.polyfit(tt, np.asarray(pitch, float)[sel], 2)[0])       # rad/s^2, nose up +
            n = np.array([-np.sin(th) * np.cos(ps), -np.sin(th) * np.sin(ps), np.cos(th)])
            Fn, M = float(F @ n), float(inertia * alpha)
            row.update(pitch_deg=float(np.degrees(th)), pitch_accel_rad_s2=float(alpha), moment_Nm=M, normal_force_N=Fn,
                       cp_ahead_of_com_m=float(M / Fn) if abs(Fn) > 1e-4 else None)
        rows.append(row)
    return rows


def local_flight_windows(t, com, pitch, t_end, window=WINDOW_S):
    """The flight per window of `window` s that fits in [0, t_end], the way the plane flies there and not the way it has averaged
    since the release: the local glide ratio (the centre's horizontal run over the height it lost in the window; None where it
    lost none), and at the window's end the speed, the path's angle below the horizon, and the angle of attack, the pitch less the
    path's elevation in the vertical plane (+ the nose above the path). The velocity there is a central difference of the frames
    around it (backward at the last frame of the flight)."""
    t, com, pitch = np.asarray(t, float), np.asarray(com, float), np.asarray(pitch, float)
    rows, k = [], 0
    while (k + 1) * window <= t_end + 1e-9:
        t0, t1 = k * window, (k + 1) * window
        k += 1
        i0, i1 = int(np.argmin(np.abs(t - t0))), int(np.argmin(np.abs(t - t1)))
        if i1 <= i0 or abs(t[i0] - t0) > 1e-6 or abs(t[i1] - t1) > 1e-6:
            continue
        ahead = i1 + 1 < len(t) and t[i1 + 1] <= t_end + 1e-9
        j0, j1 = (i1 - 1, i1 + 1) if ahead else (i1 - 1, i1)
        v = (com[j1] - com[j0]) / (t[j1] - t[j0])
        d = com[i1] - com[i0]
        horizontal, lost = float(np.hypot(d[0], d[1])), float(com[i0, 2] - com[i1, 2])
        gamma = math.degrees(math.atan2(v[2], math.hypot(v[0], v[1])))
        rows.append(dict(t0=float(t[i0]), t1=float(t[i1]), horizontal_m=horizontal, lost_m=lost,
                         local_ratio=None if lost <= 1e-9 else float(horizontal / lost), speed_m_s=float(np.linalg.norm(v)),
                         path_below_horizon_deg=float(-gamma), aoa_deg=float(pitch[i1] - gamma)))
    return rows


# ------------------------------------------------------------------------------------------------ a run
def load_run(run_dir):
    """The run's resolved config, the plane (body 0: its OBJ, resolved to an absolute path by the parser) and its lumped
    masses, with the body's mass_scale (the nose clip) in sigma_s x factor."""
    cfg_path = os.path.join(run_dir, "resolved_config.json")
    if not os.path.isfile(cfg_path):
        raise MissingInput(f"{run_dir}: no resolved_config.json (aero_run writes it)")
    with open(cfg_path) as f:
        cfg = json.load(f)
    body = cfg["bodies"][0]
    if not os.path.isfile(body["file"]):
        raise MissingInput(f"the plane's OBJ {body['file']} does not exist")
    V, F = read_obj(body["file"])
    mat = cfg["materials"][body["material"]]
    sigma = np.full(len(F), float(mat["density"]) * float(mat["thickness"]))
    for first, count, factor in body.get("mass_scale", []):
        sigma[first:first + count] = float(mat["density"]) * float(mat["thickness"]) * float(factor)
    return cfg, body, V, F, lumped_masses(V, F, sigma)


def track(run_dir, cfg, body, V, mv, log=print):
    """Per frame: the centre of mass, the attitude, the lowest vertex, the largest x and the deformation (the largest
    distance from the best rigid fit); a frame not finite, or unreadable (being written), ends it."""
    dt = float(cfg["simulation"]["dt"]) * int(cfg["simulation"].get("save_every", 1))
    n, m = len(V), mv / mv.sum()
    rows = []
    for f in run_frames(run_dir):
        try:
            P = read_frame(run_dir, f)[0]
        except Exception as e:  # noqa: BLE001  (a frame being written)
            log(f"frame {f}: unreadable ({e}); stopping there")
            break
        if not np.isfinite(P).all():
            log(f"frame {f}: positions not finite; stopping there")
            break
        X = P[:n]
        R, c0, c = kabsch(V, X)
        pitch, yaw, roll = attitude(R)
        rows.append(dict(frame=f, t=f * dt, com=m @ X, pitch=pitch, yaw=yaw, roll=roll, z_min=float(X[:, 2].min()),
                         x_max=float(X[:, 0].max()), deform_max=float(np.linalg.norm(X - ((V - c0) @ R.T + c), axis=1).max())))
    return dt, rows


def read_run_info(run_dir):
    info = {}
    p = os.path.join(run_dir, "run.txt")
    if os.path.isfile(p):
        with open(p, errors="replace") as f:
            for ln in f:
                if ":" in ln:
                    k, v = ln.split(":", 1)
                    info[k.strip()] = v.strip()
    p = os.path.join(run_dir, "guard_stop.txt")
    if os.path.isfile(p):
        with open(p, errors="replace") as f:
            info["guard_stop"] = f.readline().strip()
    p = os.path.join(run_dir, "aero_run.log")
    if os.path.isfile(p):                      # the air's refusal of a sheet at an open side's layer, in the log's last bytes
        with open(p, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - 20000))
            tail = f.read().decode(errors="replace")
        t_refused = air_open_layer_time(tail)
        if t_refused is not None:
            info["air_open_layer_t"] = t_refused
    return info


def release_time_of(cfg):
    """The release time (s) of the plane's held region in a resolved config -- a staged run's t_r --, or MissingInput for a body
    that is never held (a launch)."""
    held = [d for d in (cfg.get("bodies") or [{}])[0].get("dirichlet") or [] if d.get("release_time") is not None]
    if not held:
        raise MissingInput("the plane has no held region with a release_time in the run's config (a launch scene has none): "
                           "name the start with --from-t")
    return float(held[0]["release_time"])


def analyse(run_dir, log=print, box_x_end=None, ratio_min=RATIO_MIN, band_deg=PITCH_BAND_DEG, hold_s=HOLD_S,
            flight_min_s=FLIGHT_MIN_S, from_t=None):
    """The check of a run. The air box's limits come from the run's resolved config (box_x_limits), or from `box_x_end` (m, the
    domain's end along +x) when given; a run with neither has no box rule.
    `from_t` (s; S5 Task 4) starts the flight at the run's frame at that time -- a staged run's release, the frame at t_r, the last
    one the hand still carries the plane (release_time_of; `--from-release`) --: the frames before it are the hand's and not a flight.
    The times of the result are then FLIGHT times from that frame (the windows, the trajectory, the end), `t_from` is the run's clock
    at the start, the release attitude is the pitch at that frame, and the release velocity is the centre's backward difference
    there (the staged body's `initial_velocity` is zero; a launch's is its own). With None the flight starts at frame 0, as for
    a launch, and the result is what it always was."""
    cfg, body, V, F, mv = load_run(run_dir)
    dt, rows = track(run_dir, cfg, body, V, mv, log)
    if len(rows) < 2:
        raise MissingInput(f"{run_dir}: fewer than two readable frames")
    i0 = 0
    if from_t is not None:
        i0 = int(round(float(from_t) / dt))
        if abs(i0 * dt - float(from_t)) > 1e-6 * dt or not 0 <= i0 < len(rows) - 1:
            raise MissingInput(f"{run_dir}: --from-t {from_t:g} s is not a frame of the run (dt {dt:g} s, {len(rows)} frames read, "
                               f"the last at t = {rows[-1]['t']:g} s) or leaves fewer than two frames")
    t_run = np.array([r["t"] for r in rows])
    com_all = np.array([r["com"] for r in rows])
    v_all = np.vstack([np.full(3, np.nan), np.diff(com_all, axis=0) / dt])
    rows = rows[i0:]
    t = t_run[i0:] - t_run[i0]
    com = com_all[i0:]
    pitch = np.array([r["pitch"] for r in rows])
    planes = cfg.get("planes", [])
    floor_z = float(planes[0]["point"][2]) if planes else None
    xi, d_hat = float(body["thickness"]), float(cfg["contact"]["d_hat"])
    z_min = np.array([r["z_min"] for r in rows])
    gap = z_min - floor_z - xi if floor_z is not None else np.full(len(rows), np.inf)
    info = read_run_info(run_dir)
    box = box_x_limits(cfg, box_x_end)
    out = analyse_flight(t, com, pitch, gap, d_hat, np.array([r["x_max"] for r in rows]),
                         None if box is None else box["centre_x"], None if box is None else box["vertex_x"], ratio_min,
                         band_deg, hold_s, flight_min_s, ended_at_box="air_open_layer_t" in info)
    v = v_all[i0:]
    speed = np.linalg.norm(v, axis=1)
    mass = float(mv.sum())
    local = (mv[:, None] * V).sum(0) / mass
    inertia = float((mv * ((V[:, 0] - local[0]) ** 2 + (V[:, 2] - local[2]) ** 2)).sum())     # about the plane's side axis through the centre
    g = np.asarray(cfg["simulation"]["gravity"], float)
    end = out["end_frame"]
    planned = int(cfg["simulation"]["frames"])
    v_rel = [float(x) for x in (body["initial_velocity"] if i0 == 0 else v_all[i0])]       # a launch's own; a staged release's: the frames'
    out.update(
        run=run_dir.replace("\\", "/"), dt=dt, frames_read=len(rows), frames_planned=planned + 1 - i0, last_t=float(t[-1]),
        complete=bool(len(rows) == planned + 1 - i0 or out["end_reason"] != "last frame"), mass_kg=mass, floor_z=floor_z,
        xi=xi, d_hat=d_hat, mass_scale_ranges=len(body.get("mass_scale", [])), gravity=[float(x) for x in g],
        t_from=float(t_run[i0]), from_frame=int(i0), end_t_run=float(t_run[i0 + end]),
        release=dict(com=[float(x) for x in com[0]], pitch_deg=float(pitch[0]), yaw_deg=rows[0]["yaw"], roll_deg=rows[0]["roll"],
                     v=v_rel, speed=float(np.linalg.norm(v_rel))),
        end=dict(com=[float(x) for x in com[end]], pitch_deg=float(pitch[end]), roll_deg=rows[end]["roll"],
                 yaw_deg=rows[end]["yaw"], speed=float(speed[end]) if end else None),
        speed_max=float(np.nanmax(speed[:end + 1])), speed_mean=float(np.nanmean(speed[:end + 1])),
        roll_min_deg=float(min(r["roll"] for r in rows[:end + 1])), roll_max_deg=float(max(r["roll"] for r in rows[:end + 1])),
        deform_max_mm=1e3 * max(r["deform_max"] for r in rows[:end + 1]),
        trajectory=[dict(t=round(float(t[i]), 6), com=[round(float(x), 5) for x in r["com"]],
                         speed=None if not np.isfinite(speed[i]) else round(float(speed[i]), 4), pitch=round(r["pitch"], 2),
                         roll=round(r["roll"], 2), yaw=round(r["yaw"], 2), deform_mm=round(1e3 * r["deform_max"], 3),
                         floor_gap_mm=round(1e3 * float(gap[i]), 3) if np.isfinite(gap[i]) else None)
                    for i, r in enumerate(rows) if abs(t[i] / TRAJECTORY_S - round(t[i] / TRAJECTORY_S)) < 1e-6],
        inertia_kg_m2=inertia, com_from_nose_frac=float((V[:, 0].max() - local[0]) / (V[:, 0].max() - V[:, 0].min())),
        box=box, local_flight=local_flight_windows(t, com, pitch, out["end_t"]),
        air_force=air_force_windows(t, com, mass, g, out["end_t"], pitch=pitch, yaw=np.array([r["yaw"] for r in rows]),
                                    inertia=inertia),
        run_info=info, sheet_check_max_abs_m=sheet_crosscheck(run_dir, t_run[i0:], com))
    return out


def sheet_crosscheck(run_dir, t, com):
    """The largest distance (m) between this check's centre of mass at the frames (float32 positions, the lumped masses it
    rebuilt from the config) and the run's own sheet.csv centre (the shell's masses, double) interpolated to the frame times;
    None without a sheet.csv."""
    p = os.path.join(run_dir, "sheet.csv")
    if not os.path.isfile(p):
        return None
    with open(p, errors="replace") as f:
        lines = [ln for ln in f.read().splitlines() if ln and not ln.startswith("#")]
    names = lines[0].split(",")
    data = []
    for ln in lines[1:]:
        r = ln.split(",")
        if len(r) == len(names):
            try:
                data.append([float(x) for x in r])
            except ValueError:
                pass
    if len(data) < 2:
        return None
    A = np.array(data)
    c = {k: i for i, k in enumerate(names)}
    ok = (A[:, c["t"]] >= 0) & (A[:, c["finite"]] > 0)
    A = A[ok]
    ts = A[:, c["t"]]
    inside = (t >= ts.min()) & (t <= ts.max())
    if not inside.any():
        return None
    ref = np.column_stack([np.interp(t[inside], ts, A[:, c[k]]) for k in ("x_c", "y_c", "z_c")])
    return float(np.abs(ref - np.asarray(com)[inside]).max())


def report(res, log=print):
    """The check as text."""
    r, e = res["release"], res["end"]
    k, t0 = res.get("from_frame", 0), res.get("t_from", 0.0)     # a staged run: the header counts the run's frames and clock, the flight is the part from `from_frame`
    log(f"{res['run']}: {res['frames_read'] + k} of {res['frames_planned'] + k} frames to t = {res['last_t'] + t0:g} s "
        f"(dt {res['dt'] * 1e3:g} ms); the plane {res['mass_kg'] * 1e3:.3f} g"
        + (f" with the nose clip ({res['mass_scale_ranges']} ranges)" if res["mass_scale_ranges"] else "")
        + f"; floor z {res['floor_z']} m")
    if res.get("from_frame"):
        log(f"the flight starts at the run's frame {res['from_frame']} (t = {res['t_from']:.3f} s, the release: the frames before are the hand's); "
            f"the times below are flight times, the run's clock is t + {res['t_from']:.3f} s")
    info = res.get("run_info", {})
    if info.get("guard_stop") or info.get("exit"):
        log("run: " + "; ".join(f"{k} {v}" for k, v in info.items()
                                if k in ("start", "end", "exit", "wall_s", "guard_stop", "git", "air_open_layer_t")))
    bx = res.get("box")
    log("air box: " + ("no air section in the config and no --box-x-end: no box rule" if bx is None else
        f"x ends at {bx['x_end']:g} m; its open layer {bx['layer']:g} m and the band's margin {bx['margin']:.7g} m put a vertex's limit at "
        f"x = {bx['vertex_x']:.4f} m, the centre's at x = {bx['centre_x']:.3f} m ({bx['source']})"))
    log(f"release: centre ({r['com'][0]:.4f}, {r['com'][1]:.4f}, {r['com'][2]:.4f}) m, v = ({r['v'][0]:.4f}, {r['v'][1]:.4f}, "
        f"{r['v'][2]:.4f}) m/s ({r['speed']:.3f}), pitch {r['pitch_deg']:+.2f} deg, roll {r['roll_deg']:+.2f}, yaw {r['yaw_deg']:+.2f}")
    ran = f", the run's frame {res['from_frame'] + res['end_frame']} at t = {res['end_t_run']:.3f} s" if res.get("from_frame") else ""
    log(f"flight: {res['flight_s']:.3f} s, ended by {res['end_reason']} at frame {res['end_frame']} (t = {res['end_t']:.3f} s{ran}), "
        f"centre ({e['com'][0]:.4f}, {e['com'][1]:.4f}, {e['com'][2]:.4f}) m, pitch {e['pitch_deg']:+.1f}, roll {e['roll_deg']:+.1f}, "
        f"yaw {e['yaw_deg']:+.1f} deg; speed {res['speed_mean']:.3f} m/s on average, {res['speed_max']:.3f} at most"
        + ("" if res["complete"] else "  [INCOMPLETE: fewer frames than planned]"))
    gr = "no height lost" if res["glide_ratio"] is None else f"{res['glide_ratio']:.3f}"
    log(f"glide ratio: {res['horizontal_m']:.4f} m horizontal / {res['height_lost_m']:.4f} m lost = {gr} "
        f"(needs >= {res['ratio_min']:g}): {'PASS' if res['glide_ratio_ok'] else 'FAIL'}")
    ex = ("never outside the band" if res["pitch_exit_t"] is None else
          f"first outside it at t = {res['pitch_exit_t']:.3f} s (pitch {res['pitch_at_exit_deg']:+.1f} deg)")
    log(f"pitch: within +-{res['pitch_band_deg']:g} deg of the release attitude ({res['release_pitch_deg']:+.2f}) at every frame of "
        f"the flight: {'yes' if res['pitch_in_band'] else 'NO'} ({ex}; the largest deviation {res['pitch_dev_max_deg']:.1f} deg; over "
        f"the flight the pitch {res['pitch_min_deg']:+.1f} to {res['pitch_max_deg']:+.1f} deg, the roll {res['roll_min_deg']:+.1f} to "
        f"{res['roll_max_deg']:+.1f})")
    log(f"flight: {res['flight_s']:.3f} s (needs >= {res['flight_min_s']:g} s): {'PASS' if res['flight_ok'] else 'FAIL'}")
    if res.get("sheet_check_max_abs_m") is not None:
        log(f"the centre against the run's sheet.csv: {res['sheet_check_max_abs_m']:.2e} m at most")
    log("t (s)    centre (m)                       speed  pitch   roll    yaw  deform(mm) floor gap (mm)")
    for row in res["trajectory"]:
        if row["t"] <= res["end_t"] + 2 * TRAJECTORY_S:
            c = row["com"]
            log(f"{row['t']:6.3f}  ({c[0]:7.4f}, {c[1]:7.4f}, {c[2]:7.4f})  "
                f"{'   -  ' if row['speed'] is None else format(row['speed'], '6.3f')} {row['pitch']:6.1f} {row['roll']:6.1f} "
                f"{row['yaw']:6.1f}  {row['deform_mm']:8.3f}  {row['floor_gap_mm'] if row['floor_gap_mm'] is not None else '-'}")
    if res.get("local_flight"):
        log("the flight per 0.1 s window, as it flies there: t0-t1, local glide ratio (horizontal run / height lost in the window), "
            "speed, path below the horizon and angle of attack (the pitch less the path's elevation; + nose above the path) at the end")
        for w in res["local_flight"]:
            lr = "  none" if w["local_ratio"] is None else f"{w['local_ratio']:6.2f}"
            log(f"  {w['t0']:.1f}-{w['t1']:.1f}  {lr}  {w['speed_m_s']:6.3f}  {w['path_below_horizon_deg']:6.1f}  {w['aoa_deg']:6.1f}")
    if res["air_force"]:
        log(f"the air's force m (a - g) over 0.1 s windows of the flight (the plane's centre of mass {100 * res['com_from_nose_frac']:.2f} % of "
            f"its length from the nose, pitch inertia {1e6 * res['inertia_kg_m2']:.1f} mg m^2): t0-t1, Fx Fy Fz (mN), vertical over the "
            f"weight, along v (mN), pitch (deg), pitch acceleration (rad/s^2), nose-up moment (uN m), normal force (mN), where it would act "
            f"ahead of the centre of mass (mm)")
        for w in res["air_force"]:
            F = w["F_N"]
            tail = ""
            if "moment_Nm" in w:
                cp = "-" if w["cp_ahead_of_com_m"] is None else f"{1e3 * w['cp_ahead_of_com_m']:7.1f}"
                tail = (f"  {w['pitch_deg']:6.1f} {w['pitch_accel_rad_s2']:7.2f} {1e6 * w['moment_Nm']:8.1f} {1e3 * w['normal_force_N']:8.2f} {cp}")
            log(f"  {w['t0']:.1f}-{w['t1']:.1f}  {1e3 * F[0]:8.2f} {1e3 * F[1]:8.2f} {1e3 * F[2]:8.2f}  {w['lift_over_weight']:6.3f}  "
                f"{1e3 * w['F_along_v_N']:8.2f}" + tail)
    log(f"VERDICT {res['verdict']}: glide ratio {gr} (>= {res['ratio_min']:g}), pitch {'within' if res['pitch_in_band'] else 'NOT within'} "
        f"+-{res['pitch_band_deg']:g} deg of the release attitude over the whole flight, flight {res['flight_s']:.3f} s "
        f"(>= {res['flight_min_s']:g} s) ended by {res['end_reason']}")
    log(f"  by the letter of Ruling 3 (superseded: the pitch within the band for >= {res['hold_min_s']:g} s, held {res['pitch_hold_s']:.3f} s): "
        f"{res['verdict_letter']}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the launch run's directory (resolved_config.json and surface_<n>.bgeo)")
    ap.add_argument("--json", default=None, help="write the result here")
    ap.add_argument("--box-x-end", type=float, default=None,
                    help="the air box's end along +x, m (default: the run's resolved config: domain_tiles[0] tiles of %g m)" % TILE_M)
    ap.add_argument("--ratio", type=float, default=RATIO_MIN, help="the glide ratio needed (default %g)" % RATIO_MIN)
    ap.add_argument("--band", type=float, default=PITCH_BAND_DEG, help="the pitch band, deg (default %g)" % PITCH_BAND_DEG)
    ap.add_argument("--hold", type=float, default=HOLD_S,
                    help="Ruling 3's time to hold the pitch, s, for the superseded verdict_letter (default %g)" % HOLD_S)
    ap.add_argument("--flight-min", type=float, default=FLIGHT_MIN_S,
                    help="the flight the box allows lasts at least this long, s (default %g)" % FLIGHT_MIN_S)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--from-t", type=float, default=None, metavar="S",
                   help="S5 Task 4: the flight starts at the run's frame at this time, s -- a staged run's release (default: frame 0, a "
                        "launch's start); the times of the report are flight times from there")
    g.add_argument("--from-release", action="store_true",
                   help="S5 Task 4: --from-t the release_time of the plane's held region in the run's config (a staged run's t_r)")
    a = ap.parse_args(argv)
    try:
        from_t = a.from_t
        if a.from_release:
            cfg_path = os.path.join(a.run, "resolved_config.json")
            if not os.path.isfile(cfg_path):
                raise MissingInput(f"{a.run}: no resolved_config.json (aero_run writes it)")
            with open(cfg_path) as f:
                from_t = release_time_of(json.load(f))
        res = analyse(a.run, box_x_end=a.box_x_end, ratio_min=a.ratio, band_deg=a.band, hold_s=a.hold, flight_min_s=a.flight_min,
                      from_t=from_t)
    except MissingInput as e:
        print(f"check_glide: {e}", file=sys.stderr)
        return 2
    report(res)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
            f.write("\n")
    return 0 if res["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
