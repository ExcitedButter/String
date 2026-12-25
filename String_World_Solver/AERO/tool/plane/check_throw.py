#!/usr/bin/env python
"""The shell-only throw of the teaser (S4 §4 item 3) checked from its run: the strip on its keys until t_r, the
plane's velocity after the release, the hand against the plane, the landing.

    uv run --project tool/plane python tool/plane/check_throw.py output/s4/teaser_shell_only [--json F]

The run is cs_run's of app/config/aero/teaser_shell_only.json: surface_<n>.bgeo at every frame (n = 0 the initial
state, frame n at t = n dt), resolved_config.json, stats.csv and the log beside it (cs_run writes none itself: keep it with
`... 2>&1 | tee <run>.log`; the sweep's only record, so with the scene's sweep on and the log absent the check refuses,
exit 2, rather than report no violation). The plane is the first body (its
vertices are the bgeo's first n, every one of them free: the held strip is a held free region), the hand the collider
after it (the bgeo's next vertices and triangles); both checked against plane_a4.obj and hand_right.obj at frame 0.
S5 Task 1: the glide scene's static colliders follow the hand (the left hand, the dryer, the table's top: colliders with no
`motion`); their points and triangles are checked against their OBJ files at frame 0 and skipped by the hand's checks.
The plane's distance to them is measured like the hand's (reported as `static`: no crossing, gap >= 0), and the landing
may be on the floor or, where the scene has a collider named "table", on its top (`landing.table`).
S5 Task 3 (the glide throw, app/config/aero/teaser_glide_shell_only.json): the record of the run's throw is the one whose name the
strip's key file carries (plane_held_kf.npy: asset/aero/hand_meta.json; plane_held_glide_kf.npy: hand_meta_glide.json; `--meta`
names another), the phases and the target speed (the strip's release velocity in that record: 1.5 m/s for S4, 2.8 m/s for the
glide throw) follow it; the centre of mass is weighted by the body's mass_scale (the nose clip); beside the verdict on the run the
release is measured from the strip's keys as the scene plays them (`release.keys`: the centroid's velocity over the last key
interval before t_r, +-10 % of the target, and, when the record sets a limit, the thrust's peak acceleration from the keys' second
differences); and `table_flight` is the released plane's closest approach to the table's box (the exact distance of its vertices at
every frame from t_r until it has passed the table's far edge or touched down); it is a criterion where the throw's record asks for
one (hand_meta_glide.json: at least 5 cm, TABLE_FLIGHT_MIN) and reported where it does not (S4's 1.5 m/s throw comes down on the
table's far edge, which T1 recorded).
S8 Task 8e: the table is an oriented box built from the "table" collider's mesh (`TableBox`: the closed 8-vertex box; the top
face's corners give its in-plane axes and half-extents, z its underside and top; a mesh that is not such a box is refused), and
every use of the table goes through it: the flight's closest approach (the exact point-to-box distance of every vertex), the
"over the footprint" tests (`table_gap`, the landing verdict's table branch) and the end of the flight window: when the whole plane is
past the footprint's farthest point along +x, the flights' direction (`far_x`: an axis-aligned table's far edge x_max as before, a
turned one's farthest corner - a plane beyond it can no longer come over or beside the top; the window does not end where the plane
leaves the footprint, since a plane past a turned top's edge still nears its side: h093's closest approach 84 frames after it).
The rig's table of S8 Task 8d is turned 45 deg to the axes, and the axis-aligned bounding box the tool used before covered about
twice its top. For an axis-aligned table (every scene before it) the numbers are the old ones bit for bit.
The landing's verdict (floor, table, neither, table then floor) is the pure function `landing_verdict`.
S5 Task 4b (the glide2 throw, app/config/aero/teaser_glide2_shell_only.json: the release ALONG THE NOSE): the release's DIRECTION is
measured and, where the throw's record says the plane leaves along its nose (`glide.throw.end_elevation_deg`), judged: `release.keys`
gains the elevation of the keys' release velocity above the horizon and its angle to the plane's chord (the record's pitch at the
release), and `release.direction` is the same from the run: the centre of mass' velocity at the frame t_r (the backward difference
over the last step the hand carries the plane) against the plane's nose axis at that frame (the best rigid fit of the rest plane), both
within CHORD_TOL_DEG = 2 deg of the chord, and, in a run WITHOUT air, the velocity after the release less gravity's within
BALLISTIC_TOL = 0.01 m/s of the release velocity over the speed's window (no catch in the direction either: gravity alone lowers the
elevation by 2 deg in the window's first 10 ms, so the plain velocity cannot be compared with the chord after the release; a coupled
run's air force changes the velocity too, 0.4 m/s over the window in the glide2 round, so there it is reported and not judged).
S8 Task 7b (the staged crossing throws, app/config/aero/teaser_cross_<tag>.json, the records hand_meta_cross_<tag>.json): the plane's
body carries the rotation [0, 0, 20] (the throw's heading), so frame 0 is checked against the rest mesh placed by the body's rotation
and translation (`rest_placed`), and the keys' chord is the record's pitch turned by the record's heading (`glide.throw.heading_deg`,
`chord_of_pitch`); with no rotation and no heading (every throw before S8's) both are what they were, bit for bit.

- The strip until t_r: the held vertices' positions at every frame n with n dt <= t_r against the keys as the time
  path plays them (plane_held_kf.npy at the fractional key n dt / (dt substeps), linear between keys; at the frames
  with substeps 1 the key itself): the largest distance (criterion < 1e-6 m; the bgeo stores float32, whose rounding
  at 1 m is 6e-8 m).
- The release: the plane's centre of mass (the lumped masses of the rest mesh, a third of each triangle's area to
  each corner) and its velocity (x_n - x_(n-1)) / dt, backward Euler's, at every frame of [t_r + 0.01, t_r + 0.1] s
  (criterion, S4 §4 as amended 2026-10-06, ruling R15: the centre of mass keeps the thrust speed 1.5 m/s +- 10 % over
  the window, so that the opening hand does not catch the plane). The verdict is on the velocity's component along the
  thrust (+x): gravity adds g x 0.1 s = 0.98 m/s of vertical speed over the window, so the speed's magnitude of a clean
  ballistic release leaves the band by gravity alone (Task 4 fix round 2: 1.48 -> 1.69 m/s with no hand contact),
  while a catch shows along x. Both are reported, with the strip's own velocity at t_r + 0.01 s.
- The hand against the plane: at every frame the exact distance between the two meshes (bake_hand.Proximity: vertex
  to triangle both ways, edge to edge, an edge through a triangle as 0), less the pair's offset xi (the plane's
  contact thickness; the collider's is 0) = the gap the contact solver keeps >= 0; the minimum per phase of the
  motion (hand_meta.json's: reach, hold, thrust until t_r, follow-through, retract) and after it (the hand held
  still), and frame by frame after t_r until the hand is beyond the cutoff (ruling R15). The solver's
  own penetration sweep (logging.debug_check_penetration) is read from the log (the pairs reported to violate the
  minimum separation, per frame), the plane's own rest pairs inside its pair offset among them (check_creases.py).
- The plane's self-intersections (edges through triangles sharing no vertex) at every frame.
- The landing (criterion, S4 §4 item 3: the plane lands on the floor by 2 s): the first frame whose lowest plane
  vertex is within xi + d_hat of the floor plane, the lowest gap to the floor over the run (>= 0: never below the
  contact offset) and the gap at the last frame (in contact: within xi + d_hat); with the table (S5), a plane that ends
  on the table's top (its lowest vertex over the table's footprint within xi + d_hat of the top at the last frame, never
  below it) has landed too: `landing.landed_on` is "floor", "table" or null. Reported beside it, not part of the
  verdict: whether the plane is at rest, its centre of mass slower than REST_SPEED = 0.01 m/s at every frame of the
  last REST_WINDOW = 0.1 s (41 frames at 2.5 ms, 21 at 5 ms; Task 4 review: one slow last frame is not rest), with
  the centre of mass's speed range over that window and the largest vertex speed at the end.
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
from bake_hand import Proximity, box_distance, edges_of  # noqa: E402
import check_glide as cg  # noqa: E402  (the rigid fit and the attitude of the glide check)
from bgeo import frames as run_frames, read_frame  # noqa: E402
from check_creases import load_plane, triangle_panels  # noqa: E402
from gen_teaser_scene import euler_xyz_matrix  # noqa: E402  (a body's rotation key as src/geometry/mesh.cpp apply_placement reads it)

ASSET = os.path.normpath(os.path.join(HERE, "..", "..", "asset", "aero"))
STRIP_TOL = 1e-6           # m
SPEED, SPEED_TOL = 1.5, 0.10
WINDOW = (0.01, 0.10)      # s after t_r: the speed's window (ruling R15)
REST_SPEED = 0.01          # m/s: the centre of mass at rest ...
REST_WINDOW = 0.1          # s: ... at every frame of the run's last 0.1 s
GAP_TOL = 1e-6             # m: a resting contact sits at the AL target xi + d_hat to round-off (the gap less xi = d_hat)
CUTOFF = 0.02              # m: hand-plane distances exact below it
TABLE_FLIGHT_MIN = 0.05    # m: the released plane's closest approach to the table's box (S5 Task 3)
CHORD_TOL_DEG = 2.0        # deg: a release along the nose (S5 Task 4b): the velocity within this of the plane's chord
BALLISTIC_TOL = 0.01       # m/s: ... and, after the release, the velocity less gravity's within this of the release velocity


def phases(meta_path=os.path.join(ASSET, "hand_meta.json")):
    """The motion's phases with a duration (hand_meta.json), then the hand held still to the end of the run."""
    with open(meta_path) as f:
        meta = json.load(f)
    out = [(p["name"], float(p["t0"]), float(p["t1"])) for p in meta["phases"] if p["t1"] > p["t0"]]
    return out + [("held still", out[-1][2], np.inf)]


def meta_path_for(strip_keys, asset_dir=ASSET):
    """The bake's record for a run: hand_meta.json when the strip's key file is plane_held_kf.npy (S4), hand_meta_<x>.json for
    plane_held_<x>_kf.npy (S5's glide throw), beside the key file."""
    m = re.fullmatch(r"plane_held(?:_(.+))?_kf\.npy", os.path.basename(strip_keys))
    name = "hand_meta.json" if m is None or m.group(1) is None else f"hand_meta_{m.group(1)}.json"
    return os.path.join(os.path.dirname(os.path.abspath(strip_keys)) if m else asset_dir, name)


def read_obj(path):
    V, F = [], []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                F.append([int(x.split("/")[0]) - 1 for x in line.split()[1:4]])
    return np.array(V), np.array(F, dtype=np.int64)


def face_factors(body, n_faces):
    """The per-triangle mass factor of a body's mass_scale (the nose clip): [first, count, factor] ranges over the face order,
    1 elsewhere; None for a body without the key."""
    ranges = body.get("mass_scale")
    if not ranges:
        return None
    f = np.ones(n_faces)
    for first, count, factor in ranges:
        f[int(first):int(first) + int(count)] = float(factor)
    return f


def lumped_masses(V, F, factor=None):
    """A third of each triangle's area (times its mass factor, if given) on each corner."""
    m = np.zeros(len(V))
    w = pm.triangle_areas(V, F) / 3.0
    if factor is not None:
        w = w * np.asarray(factor, float)
    np.add.at(m, F.ravel(), np.repeat(w, 3))
    return m


def angle_deg(a, b):
    """The angle between two vectors, degrees (robust near 0 and 180)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b)), a @ b)))


def chord_of_pitch(pitch_deg, heading_deg=0.0):
    """The plane's nose axis (its chord) for a pure nose-up pitch of the pinch frame: (cos p, 0, sin p); with a heading (S8's
    crossing throws: the pinch frame turned by R_z(psi) about the vertical, gen_throw_motion.Throw.heading_deg) R_z(psi) of that.
    At heading 0 the chord is the plain one, bit for bit."""
    p = np.radians(float(pitch_deg))
    c = np.array([np.cos(p), 0.0, np.sin(p)])
    if not heading_deg:
        return c
    h = np.radians(float(heading_deg))
    return np.array([np.cos(h) * c[0], np.sin(h) * c[0], c[2]])


def rest_placed(V, body):
    """The rest mesh as the body's placement puts it at frame 0: its `rotation` (Euler XYZ in degrees about the fixed axes, R = Rz Ry
    Rx, as src/geometry/mesh.cpp apply_placement reads it; S8's crossing throws turn the plane [0, 0, 20]), then its `translation`.
    A body with no rotation is V + translation, bit for bit (every throw before S8's)."""
    rot = [float(x) for x in body.get("rotation", [0.0, 0.0, 0.0])]
    t = np.asarray(body.get("translation", [0.0, 0.0, 0.0]), float)
    if not any(rot):
        return V + t
    return V @ euler_xyz_matrix(rot).T + t


def ballistic_deviation(rows, t_r, g):
    """The largest departure, over `rows` (dicts with t and v_com, the centre of mass' backward-difference velocity at the frame t)
    from t_r on, of the velocity less gravity's, v - g (t - t_r), from the velocity at the row of t_r: 0 for a body that flies free
    from t_r (a backward difference over a step has its mid-time half a step before the frame's, the same offset in every row, so
    the difference of two rows is g times the frames' time difference). `rows` must hold the row of t_r."""
    g = np.asarray(g, float)
    r0 = next(r for r in rows if abs(r["t"] - t_r) < 1e-9)
    v0 = np.asarray(r0["v_com"], float)
    return max(float(np.linalg.norm(np.asarray(r["v_com"], float) - g * (r["t"] - t_r) - v0)) for r in rows if r["t"] >= t_r - 1e-9)


def direction_verdict(off_chord_deg, chord_limit_deg, ballistic_dev, ballistic_limit):
    """The release direction's verdict from the run: True where no limit is set (the throw does not leave along its nose), else the
    velocity at t_r within `chord_limit_deg` of the chord and, where `ballistic_limit` is set (a run without air), the velocity less
    gravity's within it of the release velocity over the window."""
    if chord_limit_deg is None:
        return True
    return bool(off_chord_deg <= chord_limit_deg and (ballistic_limit is None or ballistic_dev <= ballistic_limit))


def keys_throw(K, dt_kf, t_r, t_thrust):
    """The release as the scene plays the strip's keys (K [n_keys, n, 3], key k at k dt_kf, linear between): the centroid's
    velocity over the last key interval before t_r (that of the interval [t_r - dt_kf, t_r], t_r a key) and the thrust's peak
    acceleration, the second differences of the centroid at the keys from the thrust's start to t_r (the keys past t_r continue
    the release velocity). Returns dict(v [3], speed, elevation_deg (of v above the horizon), peak_acc, peak_acc_t)."""
    cen = np.asarray(K, float).mean(axis=1)
    k_r, k0 = int(round(t_r / dt_kf)), int(round(t_thrust / dt_kf))
    if abs(k_r * dt_kf - t_r) > 1e-9:
        raise ValueError(f"t_r {t_r} s is not a key of the strip (keys {dt_kf} s apart)")
    v = (cen[k_r] - cen[k_r - 1]) / dt_kf
    acc = (cen[k0 + 1:k_r + 2] - 2.0 * cen[k0:k_r + 1] + cen[k0 - 1:k_r]) / dt_kf ** 2
    a = np.linalg.norm(acc, axis=1)
    return dict(v=v.tolist(), speed=float(np.linalg.norm(v)), elevation_deg=float(np.degrees(np.arctan2(v[2], np.hypot(v[0], v[1])))),
                peak_acc=float(a.max()), peak_acc_t=float((k0 + int(np.argmax(a))) * dt_kf))


def landing_verdict(floor_gap, table_gap, d_hat, tol=GAP_TOL):
    """The landing from the plane's per-frame gaps: `floor_gap` [n]: its lowest vertex less the floor and the plane's contact
    offset xi; `table_gap` [n] of float or None: the lowest vertex over the table's footprint (not under its underside) less
    the top and xi, None at a frame with no vertex over it, or the whole argument None for a scene without a table. In contact
    is a gap within d_hat + tol of zero. The plane has landed on
      - the floor: it touched it, ends in contact with it, and was never below the offset (gap >= 0);
      - the table's top: it touched it, ends in contact with it, and was never below it - which stands in for the floor;
      - neither: otherwise.
    A plane that rested on the table's edge, slid off and came down on the floor has landed on the floor: it ends in contact
    with the floor and over no part of the table. Returns dict(landed_on "floor" | "table" | None, passed, floor=dict(first
    index of a frame in contact or None, min, last, on_floor), table=None or the same with on_table)."""
    lim = d_hat + tol
    fg = [float(g) for g in floor_gap]
    touch = [i for i, g in enumerate(fg) if g <= lim]
    floor = dict(first=touch[0] if touch else None, min=min(fg), last=fg[-1])
    floor["on_floor"] = bool(touch and floor["last"] <= lim and floor["min"] >= 0.0)
    out = dict(landed_on="floor" if floor["on_floor"] else None, passed=floor["on_floor"], floor=floor, table=None)
    if table_gap is not None:
        tg = [None if g is None else float(g) for g in table_gap]
        over = [g for g in tg if g is not None]
        t_touch = [i for i, g in enumerate(tg) if g is not None and g <= lim]
        last = tg[-1]
        tab = dict(first=t_touch[0] if t_touch else None, min=min(over) if over else None, last=last)
        tab["on_table"] = bool(t_touch and last is not None and last <= lim and min(over) >= 0.0)
        out["table"] = tab
        if tab["on_table"]:
            out["landed_on"], out["passed"] = "table", True
    return out


def keys_at(K, dt_kf, t):
    """The keys as the time path plays them (src/scene/scene.cpp, region_target_at): key t / dt_kf, linear."""
    u = t / dt_kf
    if u >= len(K) - 1:
        return K[-1]
    if not u > 0.0:
        return K[0]
    k = int(np.floor(u))
    w = u - k
    return K[k] if w == 0.0 else K[k] + (K[k + 1] - K[k]) * w


def release_window(rows, t_r, window=None):
    """The rows (frame, t, v_com) inside [t_r + window[0], t_r + window[1]], their centre-of-mass speeds and the
    velocities' components along the thrust (+x), on which the verdict is."""
    a, b = WINDOW if window is None else window
    win = [r for r in rows if t_r + a - 1e-9 <= r["t"] <= t_r + b + 1e-9]
    return (win, np.array([np.linalg.norm(r["v_com"]) for r in win]),
            np.array([float(r["v_com"][0]) for r in win]))


def rest_window(rows, window=REST_WINDOW, speed=REST_SPEED):
    """The rows (t, v_com) of the run's last `window` seconds, ends included, their centre-of-mass speeds, and whether
    every one of them is below `speed` (the plane at rest)."""
    t_end = rows[-1]["t"]
    win = [r for r in rows if r["t"] >= t_end - window - 1e-9 and r.get("v_com") is not None]
    sp = np.array([float(np.linalg.norm(r["v_com"])) for r in win])
    return win, sp, bool(len(sp) and sp.max() < speed)


class MissingInput(RuntimeError):
    """The run's console log is absent while the scene's penetration sweep is on: the sweep's only record. The check refuses
    (main: exit 2) rather than report 'no violation' on no evidence (the log's counterpart in check_teaser.py)."""


def require_log(cfg, log_path):
    """Refuse a run whose penetration sweep is on (logging.debug_check_penetration) and whose console log is absent: the
    sweep reports only in that log, so without it 'no frame reported' would be a pass on no evidence, and the JSON that
    check_teaser.py --baseline reads would carry it."""
    if cfg.get("logging", {}).get("debug_check_penetration") and not (log_path and os.path.isfile(log_path)):
        raise MissingInput(f"{log_path}: no such file. The scene's penetration sweep (logging.debug_check_penetration) "
                           "reports only in the run's console log, so there is no penetration evidence without it: keep "
                           "the log (cs_run <scene> 2>&1 | tee output/s4/<run>.log, beside the run's directory) or name it "
                           "with --log")


def log_violations(log_path):
    """{frame: pairs} from the run's log lines 'frame N: K pairs violate the minimum separation' (N the step index:
    frame N + 1 of the output), or from S7 Task 13 on 'frame N (step N): K pairs ...'; both forms are read."""
    out = {}
    if not os.path.isfile(log_path):
        return out
    pat = re.compile(r"frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation")
    with open(log_path, errors="replace") as f:
        for line in f:
            m = pat.search(line)
            if m:
                out[int(m.group(1)) + 1] = int(m.group(2))
    return out


def static_meshes(cfg):
    """The colliders after the hand (the scene's second and later), which must be static (no `motion`; the resolved config
    writes `"motion": null` for them): their meshes (OBJ, as the scene reads them) as (name, V, F), in the scene's order."""
    out = []
    for c in cfg["colliders"][1:]:
        if c.get("motion"):
            raise ValueError(f"collider {c['name']!r} after the hand has a motion: the throw's check takes static ones")
        V, F = read_obj(c["file"])
        out.append((c["name"], V, F))
    return out


BOX_TOL = 1e-6            # m: the table mesh's box tests (its two z levels, the top's corners a rectangle over the bottom's), the
                          # OBJ's float32 vertices (1.8e-7 m at the rig's turned top) as the frame-0 check's 1e-6


class TableBox:
    """The table's top as an oriented box (S8 Task 8e), from the collider's mesh: a closed box of 8 vertices and 12 triangles, 4 of
    them at its underside z and 4 at its top z with the same xy, the top's corners a rectangle. Its local frame: the in-plane axes
    u, v along the rectangle's edges about its centre c, z as is; lo / hi the box in that frame. An axis-aligned table (exactly two
    distinct x and two distinct y among the vertices) keeps the world frame itself (`aligned`: local = world, lo / hi the vertices'
    min / max), so that its numbers are the old bounding box's bit for bit. A mesh that is not such a box raises ValueError."""

    def __init__(self, V, F, name="table"):
        V, F = np.asarray(V, float), np.asarray(F)
        if V.shape != (8, 3) or F.shape != (12, 3) or set(np.unique(F).tolist()) != set(range(8)):
            raise ValueError(f"the {name!r} collider is not a closed 8-vertex box ({len(V)} vertices, {len(F)} triangles): the throw's "
                             "check takes the table's top as an oriented box")
        z0, z1 = float(V[:, 2].min()), float(V[:, 2].max())
        top, bot = np.abs(V[:, 2] - z1) <= BOX_TOL, np.abs(V[:, 2] - z0) <= BOX_TOL
        if z1 - z0 <= BOX_TOL or top.sum() != 4 or bot.sum() != 4:
            raise ValueError(f"the {name!r} collider's vertices are not 4 at its top and 4 at its underside")
        T, B = V[top][:, :2], V[bot][:, :2]
        if max(np.min(np.linalg.norm(B - t, axis=1)) for t in T) > BOX_TOL:
            raise ValueError(f"the {name!r} collider's top and underside corners do not stand over each other")
        c = T.mean(0)
        T = T[np.argsort(np.arctan2(T[:, 1] - c[1], T[:, 0] - c[0]))]          # the top's corners round its centre
        e1, e2 = T[1] - T[0], T[3] - T[0]
        l1, l2 = float(np.linalg.norm(e1)), float(np.linalg.norm(e2))
        if l1 <= BOX_TOL or l2 <= BOX_TOL or abs(e1 @ e2) > BOX_TOL * max(l1, l2) or np.linalg.norm(T[0] + e1 + e2 - T[2]) > BOX_TOL:
            raise ValueError(f"the {name!r} collider's top is not a rectangle")
        self.name, self.z_under, self.z_top = name, z0, z1
        self.corners_xy = T                                                    # the top's corners in the world, round its centre
        self.aligned = len(np.unique(V[:, 0])) == 2 and len(np.unique(V[:, 1])) == 2
        if self.aligned:
            self.c, self.u, self.v = np.zeros(2), np.array([1.0, 0.0]), np.array([0.0, 1.0])
            self.lo = (V[:, 0].min(), V[:, 1].min(), z0)
            self.hi = (V[:, 0].max(), V[:, 1].max(), z1)
        else:
            self.c, self.u, self.v = c, e1 / l1, e2 / l2
            self.lo = (-0.5 * l1, -0.5 * l2, z0)
            self.hi = (0.5 * l1, 0.5 * l2, z1)

    def local(self, X):
        """World points [n, 3] in the box's frame (an aligned box: the points themselves)."""
        X = np.asarray(X, float)
        if self.aligned:
            return X
        d = X[:, :2] - self.c
        return np.column_stack([d @ self.u, d @ self.v, X[:, 2]])

    def distance(self, X):
        """The exact distance of each world point to the box (0 inside)."""
        return box_distance(self.local(X), self.lo, self.hi)

    def over(self, X):
        """Whether each world point lies over the top's footprint (in xy, any height)."""
        L = self.local(X)
        return (L[:, 0] >= self.lo[0]) & (L[:, 0] <= self.hi[0]) & (L[:, 1] >= self.lo[1]) & (L[:, 1] <= self.hi[1])

    @property
    def far_x(self):
        """The footprint's farthest x (the flight window's end): an aligned table's far edge x_max, a turned one's farthest corner."""
        return self.hi[0] if self.aligned else float(self.corners_xy[:, 0].max())

    def record(self):
        return dict(aligned=bool(self.aligned), corners_m=[[float(a), float(b)] for a, b in self.corners_xy], z_underside_m=self.z_under,
                    z_top_m=self.z_top, **({} if self.aligned else dict(centre_m=[float(x) for x in self.c], u=[float(x) for x in self.u],
                                                                         v=[float(x) for x in self.v], half_extents_m=[float(self.hi[0]), float(self.hi[1])])))


def table_box(statics):
    """The table's top as a TableBox from the static collider named "table", or None (ValueError when that mesh is not a box)."""
    for name, V, F in statics:
        if name == "table":
            return TableBox(V, F, name)
    return None


def table_gap(X, box, xi):
    """The plane's gap to the table's top, less the plane's contact offset xi: the lowest of its vertices over the table's
    footprint and not under its underside (z - z_top - xi), or None when no vertex is over the footprint."""
    over = box.over(X) & (X[:, 2] >= box.z_under)
    return float(X[over, 2].min() - box.z_top - xi) if over.any() else None


def flight_window(rows, t_r, box, floor_z, xi_plane, d_hat):
    """The frames of the released plane's flight against the table: from t_r until the whole plane is past the footprint's
    farthest x (box.far_x: every vertex at x >= it) or the plane touches down (the floor or the table). Returns (the flight's rows,
    the row where the plane is past or None, and for a turned table the last row with a vertex over the footprint or None)."""
    flight, past, last_over = [], None, None
    for r in rows:
        if r["t"] < t_r - 1e-9:
            continue
        flight.append(r)
        if not box.aligned and r["over_footprint"]:
            last_over = r
        if r["x_min"] >= box.far_x:
            past = r
            break
        if r["z_min"] - floor_z <= xi_plane + d_hat + GAP_TOL or (r.get("table_gap") is not None and r["table_gap"] <= d_hat + GAP_TOL):
            break
    return flight, past, last_over


def analyse(run_dir, log_path=None, log=print, meta_path=None):
    with open(os.path.join(run_dir, "resolved_config.json")) as f:
        cfg = json.load(f)
    require_log(cfg, log_path)               # before any work: MissingInput
    dt = float(cfg["simulation"]["dt"])
    if int(cfg["simulation"].get("save_every", 1)) != 1:
        raise ValueError("the throw's check needs every frame (save_every 1)")
    body, hand_c = cfg["bodies"][0], cfg["colliders"][0]
    d_hat = float(cfg["contact"]["d_hat"])
    xi_plane = float(body["thickness"])
    xi_hand = xi_plane + float(hand_c["thickness"])           # a hand-plane pair's offset
    floor_z = float(cfg["planes"][0]["point"][2])
    dirich = body["dirichlet"][0]
    t_r = float(dirich["release_time"])
    S = np.asarray(dirich["select"])
    K = np.load(dirich["motion"]["file"])
    dt_kf = dt * int(dirich["motion"]["substeps"])
    meta_path = meta_path or meta_path_for(dirich["motion"]["file"])
    with open(meta_path) as fh:
        meta = json.load(fh)
    target = round(float(np.linalg.norm(meta["strip"]["release_v"])), 9)       # the throw's release speed (1.5 S4, 2.8 glide)
    V, F, rec = load_plane()
    n = len(V)
    HV, HF = read_obj(hand_c["file"])
    HE = edges_of(HF)
    statics = static_meshes(cfg)
    nh = len(HV)
    fr = run_frames(run_dir)
    P0, T0 = read_frame(run_dir, 0)
    n_static = sum(len(v) for _, v, _ in statics)
    if len(P0) != n + nh + n_static or not np.array_equal(np.sort(T0[:len(F)], 1), np.sort(F, 1)) or \
            not np.array_equal(np.sort(T0[len(F):len(F) + len(HF)] - n, 1), np.sort(HF, 1)):
        raise ValueError(f"{run_dir}: the bgeo is not the plane, then the hand, then the static colliders")
    if np.abs(P0[n:n + nh] - HV).max() > 1e-6 or np.abs(P0[:n] - rest_placed(V, body)).max() > 1e-6:
        raise ValueError(f"{run_dir}: frame 0 is not the scene's initial state")
    # the static colliders: one mesh (their OBJ files, which the bgeo repeats at every frame), checked at frame 0
    SV = np.vstack([v for _, v, _ in statics]) if statics else np.zeros((0, 3))
    off, SFs = 0, []
    for _, v, f in statics:
        SFs.append(f + off)
        off += len(v)
    SF = np.vstack(SFs) if SFs else np.zeros((0, 3), dtype=np.int64)
    if statics and (np.abs(P0[n + nh:] - SV).max() > 1e-6 or
                    not np.array_equal(np.sort(T0[len(F) + len(HF):] - (n + nh), 1), np.sort(SF, 1))):
        raise ValueError(f"{run_dir}: the static colliders in the bgeo are not their OBJ files")
    SE = edges_of(SF) if len(SF) else None
    box = table_box(statics)
    m = lumped_masses(V, F, face_factors(body, len(F)))              # the shell's masses: the nose clip included
    m /= m.sum()
    viol = log_violations(log_path) if log_path else {}
    links = meta["hand"]["links"]
    link_of = np.empty(len(HV), dtype=object)
    for name, rg in links.items():
        link_of[rg["vertices"][0]:rg["vertices"][1]] = name
    tp = triangle_panels(rec, len(F))
    panel_names = [p["name"] for p in rec["panels"]]
    PE = edges_of(F)

    def where(kind, i, j):
        """The hand's link and the plane's panel of a Proximity result (i the hand's primitive, j the plane's)."""
        if not kind:
            return None, None
        hv = {"vf": lambda: i, "fv": lambda: HF[i, 0], "ee": lambda: HE[i, 0], "ef": lambda: HE[i, 0],
              "fe": lambda: HF[i, 0]}[kind]()
        pf = {"vf": lambda: j, "fe": lambda: None, "ef": lambda: j}.get(kind, lambda: None)()
        pv = {"fv": lambda: j, "ee": lambda: PE[j, 0], "fe": lambda: PE[j, 0]}.get(kind, lambda: None)()
        if pf is None:
            pf = int(np.flatnonzero((F == pv).any(axis=1))[0])
        return str(link_of[int(hv)]), panel_names[int(tp[int(pf)])]

    rows, X_prev = [], None
    for f in fr:
        P = read_frame(run_dir, f)[0]
        X, Y = P[:n], P[n:n + nh]
        t = f * dt
        com = m @ X
        row = dict(frame=f, t=t, com=com.tolist(), z_min=float(X[:, 2].min()))
        if X_prev is not None:
            v = (X - X_prev) / dt
            row.update(v_com=(m @ v).tolist(), v_max=float(np.linalg.norm(v, axis=1).max()),
                       v_strip=v[S].mean(0).tolist())
        if t <= t_r * (1 + 1e-9):
            row["strip_err"] = float(np.linalg.norm(X[S] - keys_at(K, dt_kf, t), axis=1).max())
        prox = Proximity(X, F)
        d, kind, i, j = prox.distance(Y, HF, HE, cutoff=CUTOFF)
        link, panel = where(kind, i, j)
        row.update(hand_dist=float(d), hand_gap=float(d - xi_hand), hand_kind=kind, hand_link=link, plane_panel=panel,
                   self_x=len(pm.self_intersections(X, F, np.arange(len(F)))), debug_violations=viol.get(f))
        if statics:
            ds = prox.distance(SV, SF, SE, cutoff=CUTOFF)[0]            # the static colliders (the table's top too)
            row.update(static_dist=float(ds), static_gap=float(ds - xi_hand))
        if box is not None:
            row["table_gap"] = table_gap(X, box, xi_plane)
            row["table_dist"] = float(box.distance(X).min())
            row["x_min"] = float(X[:, 0].min())
            if not box.aligned:                                     # S8 Task 8e: the turned top's footprint
                ov = box.over(X)
                row["over_footprint"] = bool(ov.any())
                row["over_z_min"] = float(X[ov, 2].min()) if ov.any() else None
        rows.append(row)
        X_prev = X
    out = dict(run=run_dir, dt=dt, t_r=t_r, xi_hand_plane_m=xi_hand, xi_floor_m=xi_plane, d_hat_m=d_hat,
               floor_z_m=floor_z, frames=fr[-1], per_frame=rows, meta=os.path.basename(meta_path), target_speed_m_s=target)

    held = [r for r in rows if "strip_err" in r]
    out["strip"] = dict(frames=len(held), last_held_frame=held[-1]["frame"],
                        max_err_m=max(r["strip_err"] for r in held), limit_m=STRIP_TOL)
    out["strip"]["passed"] = out["strip"]["max_err_m"] < STRIP_TOL
    f_rel = int(round((t_r + 0.01) / dt))
    r = rows[f_rel]
    v = np.array(r["v_com"])
    out["release"] = dict(frame=f_rel, t=r["t"], v_com=v.tolist(), speed=float(np.linalg.norm(v)), v_along_x=v[0],
                          v_strip=r["v_strip"], limit=[target * (1 - SPEED_TOL), target * (1 + SPEED_TOL)],
                          v_com_at_release=rows[int(round(t_r / dt))]["v_com"])
    win, sp, vx = release_window(rows, t_r)
    lo, hi = out["release"]["limit"]
    out["release"].update(window_s=[t_r + WINDOW[0], t_r + WINDOW[1]], window_frames=[win[0]["frame"], win[-1]["frame"]],
                          basis="the centre of mass's velocity along the thrust (+x); the speed reported beside it",
                          window_v_x_min=float(vx.min()), window_v_x_max=float(vx.max()),
                          window_v_x=[float(x) for x in vx],
                          window_speed_min=float(sp.min()), window_speed_max=float(sp.max()),
                          window_speeds=[float(x) for x in sp])
    out["release"]["passed"] = bool(lo <= vx.min() and vx.max() <= hi)
    # S5 Task 3: the release as the scene plays the strip's keys (what the plane is given), and the thrust's peak acceleration
    t_thrust = [p for p in phases(meta_path) if p[0] == "thrust"][0][1]
    kt = keys_throw(K, dt_kf, t_r, t_thrust)
    acc_limit = meta.get("glide", {}).get("release", {}).get("peak_acceleration_limit_m_s2")
    kt.update(limit=[target * (1 - SPEED_TOL), target * (1 + SPEED_TOL)], peak_acc_limit=acc_limit,
              passed_speed=bool(abs(kt["speed"] - target) <= SPEED_TOL * target),
              passed_acc=bool(acc_limit is None or kt["peak_acc"] <= acc_limit))
    # S5 Task 4b: the release's direction against the plane's chord, from the keys and from the run; judged where the record says the
    # plane leaves along its nose (the glide2 throw), reported otherwise
    rec_glide = meta.get("glide", {})
    pitch_rec = rec_glide.get("release", {}).get("pitch_deg")
    limit_deg = CHORD_TOL_DEG if rec_glide.get("throw", {}).get("end_elevation_deg") else None
    heading = float(rec_glide.get("throw", {}).get("heading_deg", 0.0) or 0.0)      # S8's crossing throws: the chord turned with them
    kt.update(chord_deg=pitch_rec, chord_limit_deg=limit_deg, heading_deg=heading,
              off_chord_deg=None if pitch_rec is None else angle_deg(kt["v"], chord_of_pitch(pitch_rec, heading)))
    kt["passed_direction"] = bool(limit_deg is None or (kt["off_chord_deg"] is not None and kt["off_chord_deg"] <= limit_deg))
    kt["passed"] = kt["passed_speed"] and kt["passed_acc"] and kt["passed_direction"]
    out["release"]["keys"] = kt
    f_tr = int(round(t_r / dt))
    v_tr = np.array(rows[f_tr]["v_com"])
    R_tr = cg.kabsch(V, read_frame(run_dir, f_tr)[0][:n])[0]                  # the plane at t_r, rigidly fitted
    pitch_tr, yaw_tr, roll_tr = cg.attitude(R_tr)
    g_vec = np.asarray(cfg["simulation"]["gravity"], float)
    ballistic = ballistic_deviation([rows[f_tr]] + win, t_r, g_vec)
    ball_limit = BALLISTIC_TOL if (limit_deg is not None and "air" not in cfg) else None     # with air the air's force acts: reported only
    run_dir_rec = dict(
        frame=f_tr, t=rows[f_tr]["t"], v_com=v_tr.tolist(), speed=float(np.linalg.norm(v_tr)),
        elevation_deg=float(np.degrees(np.arctan2(v_tr[2], np.hypot(v_tr[0], v_tr[1])))), pitch_deg=pitch_tr, yaw_deg=yaw_tr,
        roll_deg=roll_tr, off_chord_deg=angle_deg(v_tr, R_tr[:, 0]), chord_limit_deg=limit_deg,
        ballistic_dev_max_m_s=ballistic, ballistic_limit_m_s=ball_limit, with_air="air" in cfg,
        note="the centre of mass' velocity at the frame t_r (the backward difference over the last step the hand carries the plane) "
             "against the plane's nose axis there (the best rigid fit of the rest plane); ballistic: the largest departure over the "
             "speed's window of the velocity less gravity's from the velocity at t_r, judged in a run without air only (the air's "
             "force changes the velocity of a coupled run: the vertical force of the first 0.1 s is 0.4 of the weight, 0.4 m/s "
             "over the window)")
    run_dir_rec["passed"] = direction_verdict(run_dir_rec["off_chord_deg"], limit_deg, ballistic, ball_limit)
    out["release"]["direction"] = run_dir_rec
    ph = {}
    for name, a, b in phases(meta_path):
        sel = [r for r in rows if a < r["t"] <= b + 1e-12 or (a == 0.0 and r["t"] == 0.0)]
        if not sel:
            continue
        k = int(np.argmin([r["hand_dist"] for r in sel]))
        ph[name] = dict(t0=a, t1=min(b, fr[-1] * dt), min_dist_m=sel[k]["hand_dist"], min_gap_m=sel[k]["hand_gap"],
                        at_frame=sel[k]["frame"], kind=sel[k]["hand_kind"], capped=sel[k]["hand_dist"] >= CUTOFF,
                        link=sel[k]["hand_link"], panel=sel[k]["plane_panel"],
                        frames_within_d_hat=sum(1 for r in sel if r["hand_gap"] < d_hat))
    after = []
    for r in rows:
        if r["t"] < t_r - 1e-9:
            continue
        after.append(dict(frame=r["frame"], t=r["t"], dist_m=r["hand_dist"], gap_m=r["hand_gap"], kind=r["hand_kind"],
                          link=r["hand_link"], panel=r["plane_panel"]))
        if r["hand_dist"] >= CUTOFF and r["t"] > t_r + WINDOW[1]:
            break
    out["hand"] = dict(phases=ph, crossings=sum(1 for r in rows if r["hand_dist"] == 0.0),
                       min_gap_m=min(r["hand_gap"] for r in rows), after_release=after)
    out["hand"]["passed"] = out["hand"]["crossings"] == 0 and out["hand"]["min_gap_m"] >= 0.0
    dv = [r["debug_violations"] for r in rows if r["debug_violations"] is not None]
    out["debug_sweep"] = dict(frames_reported=len(dv), min=min(dv) if dv else None, max=max(dv) if dv else None)
    out["self_intersections_max"] = max(r["self_x"] for r in rows)
    if statics:
        out["static"] = dict(colliders=[nm for nm, _, _ in statics], min_dist_m=min(r["static_dist"] for r in rows),
                             min_gap_m=min(r["static_gap"] for r in rows),
                             crossings=sum(1 for r in rows if r["static_dist"] == 0.0), cutoff_m=CUTOFF,
                             note="the plane against the static colliders after the hand (exact, a crossing is 0), at "
                                  "every frame; the gap is the distance less the pair's offset xi (the table's top "
                                  "included: a plane resting on it keeps d_hat)")
        out["static"]["passed"] = out["static"]["crossings"] == 0 and out["static"]["min_gap_m"] >= 0.0
    verdict = landing_verdict([r["z_min"] - floor_z - xi_plane for r in rows],
                              [r.get("table_gap") for r in rows] if box is not None else None, d_hat)
    touch = verdict["floor"]["first"]
    last = rows[-1]
    out["landing"] = dict(first_contact_frame=rows[touch]["frame"] if touch is not None else None,
                          first_contact_t=rows[touch]["t"] if touch is not None else None,
                          min_floor_gap_m=verdict["floor"]["min"],
                          last_floor_gap_m=verdict["floor"]["last"],
                          last_com_speed=float(np.linalg.norm(last["v_com"])), last_v_max=last["v_max"],
                          com_last=last["com"])
    tail = 0
    for r in reversed(rows[1:]):
        if np.linalg.norm(r["v_com"]) >= REST_SPEED:
            break
        tail += 1
    win, sp, at_rest = rest_window(rows[1:])
    L = out["landing"]
    L.update(slow_since_t=rows[-tail]["t"] if tail else None,
             rest_window_s=[win[0]["t"], win[-1]["t"]], rest_window_frames=len(win),
             rest_window_com_speed_m_s=[float(sp.min()), float(sp.max())],
             rest_window_frames_at_or_above=int((sp >= REST_SPEED).sum()), at_rest=at_rest)
    # the verdict is the landing (on the floor by the end, never below the offset; or on the table's top); the rest is reported
    L["passed"], L["landed_on"] = verdict["passed"], verdict["landed_on"]
    if box is not None:
        tab = verdict["table"]
        t_first = tab["first"]
        L["table"] = dict(top_z_m=box.z_top, first_contact_frame=rows[t_first]["frame"] if t_first is not None else None,
                          first_contact_t=rows[t_first]["t"] if t_first is not None else None,
                          min_gap_m=tab["min"], last_gap_m=tab["last"], on_table=tab["on_table"],
                          note="the plane's lowest vertex over the table's footprint, less xi, above its top")
    if box is not None and t_r < rows[-1]["t"]:
        # the released plane against the table's box: the closest approach of any vertex at the frames from t_r until the whole
        # plane is past the table (flight_window) or the plane has touched down (the floor or the table)
        flight, passed_edge, last_over = flight_window(rows, t_r, box, floor_z, xi_plane, d_hat)
        k = int(np.argmin([r["table_dist"] for r in flight]))
        required = meta.get("glide", {}).get("flight_over_table", {}).get("required_m")
        out["table_flight"] = dict(
            frames=[flight[0]["frame"], flight[-1]["frame"]], min_m=flight[k]["table_dist"], at_frame=flight[k]["frame"],
            at_t=flight[k]["t"], required_m=required, far_edge_x_m=box.far_x,
            whole_plane_past_edge_frame=None if passed_edge is None else passed_edge["frame"],
            lowest_vertex_above_top_when_past_m=None if passed_edge is None else passed_edge["z_min"] - box.z_top,
            passed=None if required is None else bool(flight[k]["table_dist"] >= required),
            note="the exact distance of the plane's vertices to the table's box at every frame from t_r until the whole plane is "
                 "past the far edge (or the plane touches down)")
        if not box.aligned:                                         # S8 Task 8e: the turned top
            out["table_flight"].update(
                table_box=box.record(),
                last_frame_over_footprint=None if last_over is None else last_over["frame"],
                lowest_vertex_over_footprint_above_top_when_last_m=None if last_over is None else last_over["over_z_min"] - box.z_top,
                note="the exact distance of the plane's vertices to the table's oriented box (S8 Task 8e: the turned top, not its "
                     "axis-aligned bounding box) at every frame from t_r until the whole plane is past the footprint's farthest x "
                     "(far_edge_x_m, its farthest corner) or the plane touches down")

    s, rl, h = out["strip"], out["release"], out["hand"]
    log(f"{run_dir}: {len(fr)} frames to t = {fr[-1] * dt:g} s; t_r = {t_r:g} s; xi hand-plane "
        f"{xi_hand * 1e3:g} mm, plane-floor {xi_plane * 1e3:g} mm; d_hat {d_hat * 1e3:g} mm; the throw of {os.path.basename(meta_path)},"
        f" target speed {target:g} m/s")
    log(f"strip on its keys, frames 0..{s['last_held_frame']}: max error {s['max_err_m']:.3e} m "
        f"({'PASS' if s['passed'] else 'FAIL'}: < {STRIP_TOL:g} m)")
    log(f"release: at t_r the centre of mass moves at {np.round(rl['v_com_at_release'], 4).tolist()} m/s; at "
        f"t = {rl['t']:.3f} s {np.round(rl['v_com'], 4).tolist()} m/s, speed {rl['speed']:.4f} m/s, along x "
        f"{rl['v_along_x']:.4f} m/s; the strip {np.round(rl['v_strip'], 4).tolist()} m/s; over "
        f"{rl['window_s'][0]:.3f}..{rl['window_s'][1]:.3f} s (frames {rl['window_frames'][0]}..{rl['window_frames'][1]}) "
        f"the velocity along x is {rl['window_v_x_min']:.4f}..{rl['window_v_x_max']:.4f} m/s "
        f"({'PASS' if rl['passed'] else 'FAIL'}: in [{rl['limit'][0]:.3f}, {rl['limit'][1]:.3f}] m/s; the speed "
        f"{rl['window_speed_min']:.4f}..{rl['window_speed_max']:.4f} m/s, gravity's included)")
    kt = rl["keys"]
    log(f"release from the strip's keys (what the scene gives the plane): velocity {np.round(kt['v'], 4).tolist()} m/s, speed "
        f"{kt['speed']:.4f} m/s ({'PASS' if kt['passed_speed'] else 'FAIL'}: in [{kt['limit'][0]:.3f}, {kt['limit'][1]:.3f}] m/s); the "
        f"thrust's peak acceleration {kt['peak_acc']:.2f} m/s^2 at t = {kt['peak_acc_t']:.3f} s"
        + ("" if kt["peak_acc_limit"] is None else f" ({'PASS' if kt['passed_acc'] else 'FAIL'}: <= {kt['peak_acc_limit']:g})"))
    dr = rl["direction"]
    cl = "" if kt["chord_limit_deg"] is None else f" ({'PASS' if kt['passed_direction'] else 'FAIL'}: <= {kt['chord_limit_deg']:g} deg)"
    log(f"release direction, from the keys: {kt['elevation_deg']:.3f} deg above the horizon, the record's chord at "
        f"{'-' if kt['chord_deg'] is None else format(kt['chord_deg'], '.3f')} deg"
        + (f" turned {kt['heading_deg']:g} deg about the vertical (the throw's heading)" if kt["heading_deg"] else "") + ": "
        f"{'-' if kt['off_chord_deg'] is None else format(kt['off_chord_deg'], '.3f')} deg off the chord{cl}")
    lim = "" if dr["chord_limit_deg"] is None else (
        f" ({'PASS' if dr['passed'] else 'FAIL'}: <= {dr['chord_limit_deg']:g} deg, and the velocity less gravity's within "
        f"{dr['ballistic_limit_m_s']:g} m/s)" if dr["ballistic_limit_m_s"] is not None else
        f" ({'PASS' if dr['passed'] else 'FAIL'}: <= {dr['chord_limit_deg']:g} deg; the air acts on the plane after the release: "
        f"the velocity less gravity's is reported, not judged)")
    log(f"release direction, from the run at frame {dr['frame']} (t = {dr['t']:.3f} s): the centre of mass' velocity "
        f"{np.round(dr['v_com'], 4).tolist()} m/s is {dr['elevation_deg']:.3f} deg above the horizon, the plane's nose "
        f"{dr['pitch_deg']:.3f} deg (yaw {dr['yaw_deg']:.2f}, roll {dr['roll_deg']:.2f}): {dr['off_chord_deg']:.3f} deg off the chord; "
        f"the velocity less gravity's departs from it by {dr['ballistic_dev_max_m_s']:.2e} m/s at most over the window{lim}")
    for name, p in h["phases"].items():
        log(f"hand-plane, {name:13s} ({p['t0']:.2f}..{p['t1']:.2f} s): min distance "
            f"{'>= ' if p['capped'] else ''}{p['min_dist_m'] * 1e3:.4f} mm, gap (less xi) {p['min_gap_m'] * 1e3:.4f} mm "
            f"at frame {p['at_frame']} ({p['kind'] or 'beyond the cutoff'}: {p['link']} - {p['panel']}); "
            f"{p['frames_within_d_hat']} frames within d_hat")
    log("hand-plane after t_r, per frame (distance, gap less xi): " + "; ".join(
        f"{a['frame']} {a['dist_m'] * 1e3:.3f}/{a['gap_m'] * 1e3:.3f} mm" + (f" {a['link']}" if a['kind'] else "")
        for a in h["after_release"]))
    log(f"hand-plane crossings: {h['crossings']} frames; min gap {h['min_gap_m'] * 1e3:.4f} mm "
        f"({'PASS' if h['passed'] else 'FAIL'}); the solver's sweep: {out['debug_sweep']}; plane self-intersections "
        f"at any frame: {out['self_intersections_max']}")
    if "static" in out:
        st = out["static"]
        log(f"static colliders ({', '.join(st['colliders'])}): min distance {st['min_dist_m'] * 1e3:.3f} mm"
            f"{' (capped)' if st['min_dist_m'] >= CUTOFF else ''}, gap {st['min_gap_m'] * 1e3:.4f} mm, crossings "
            f"{st['crossings']} ({'PASS' if st['passed'] else 'FAIL'})")
    if "table_flight" in out:
        tf = out["table_flight"]
        log(f"table, the released plane's flight (frames {tf['frames'][0]}..{tf['frames'][1]}): closest to the table's box "
            f"{tf['min_m']:.3f} m at frame {tf['at_frame']} (t = {tf['at_t']:.3f} s) "
            + ("(reported, no criterion for this throw)" if tf["passed"] is None else
               f"({'PASS' if tf['passed'] else 'FAIL'}: >= {tf['required_m']:g} m)")
            + ("" if "table_box" not in tf else
               ("; the table is turned (an oriented box, its top's corners "
                + ", ".join("(%.3f, %.3f)" % tuple(c) for c in tf["table_box"]["corners_m"]) + ")"
                + ("" if tf["last_frame_over_footprint"] is None else
                   f": the last frame with a vertex over its footprint {tf['last_frame_over_footprint']}, that vertex "
                   f"{tf['lowest_vertex_over_footprint_above_top_when_last_m']:.3f} m above the top")))
            + ("" if tf["whole_plane_past_edge_frame"] is None else
                                          f"; the whole plane is past x = {tf['far_edge_x_m']:g} m at frame "
                                          f"{tf['whole_plane_past_edge_frame']}, its lowest vertex "
                                          f"{tf['lowest_vertex_above_top_when_past_m']:.3f} m above the top"))
    if "table" in L:
        tb = L["table"]
        log(f"table: the plane's lowest vertex over its top: first within xi + d_hat at frame {tb['first_contact_frame']}, "
            f"min gap {'-' if tb['min_gap_m'] is None else format(tb['min_gap_m'] * 1e3, '.4f') + ' mm'}, last "
            f"{'-' if tb['last_gap_m'] is None else format(tb['last_gap_m'] * 1e3, '.4f') + ' mm'}; landed on "
            f"{L['landed_on']}")
    log(f"landing: first within xi + d_hat of the floor at frame {L['first_contact_frame']} (t = {L['first_contact_t']}"
        f" s); floor gap min {L['min_floor_gap_m'] * 1e3:.4f} mm, last {L['last_floor_gap_m'] * 1e3:.4f} mm "
        f"({'PASS' if L['passed'] else 'FAIL'}: on the floor" + (" or the table" if "table" in L else "") +
        f", never below the offset); at rest over the last "
        f"{REST_WINDOW:g} s ({L['rest_window_frames']} frames): {'yes' if L['at_rest'] else 'no'} (the centre of mass "
        f"{L['rest_window_com_speed_m_s'][0]:.4f}..{L['rest_window_com_speed_m_s'][1]:.4f} m/s, "
        f"{L['rest_window_frames_at_or_above']} frames at {REST_SPEED} m/s or more; the fastest vertex at the end "
        f"{L['last_v_max']:.4f} m/s)")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's output directory")
    ap.add_argument("--log", default=None,
                    help="the run's console log (default <run>.log beside the directory; required when the scene's "
                         "penetration sweep is on: the check refuses, exit 2, without it)")
    ap.add_argument("--json", default=None, help="write the numbers to this JSON file")
    ap.add_argument("--meta", default=None, help="the bake's record of the run's throw (default: by the strip's key file's name, "
                                                  "hand_meta.json for plane_held_kf.npy, hand_meta_glide.json for "
                                                  "plane_held_glide_kf.npy)")
    a = ap.parse_args(argv)
    log_path = a.log or os.path.normpath(a.run) + ".log"
    try:
        out = analyse(a.run, log_path, meta_path=a.meta)
    except MissingInput as e:
        print(f"check_throw.py: FAIL: {e}", file=sys.stderr)
        return 2
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    ok = out["strip"]["passed"] and out["release"]["passed"] and out["hand"]["passed"] and out["landing"]["passed"]
    ok = ok and out.get("static", {"passed": True})["passed"]
    ok = ok and out["release"]["keys"]["passed"] and out.get("table_flight", {"passed": None})["passed"] is not False
    ok = ok and out["release"]["direction"]["passed"]
    return 0 if ok and out["self_intersections_max"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
