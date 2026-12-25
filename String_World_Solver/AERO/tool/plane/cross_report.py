#!/usr/bin/env python
"""The report of S8 phase 1's crossing runs (doc/aero-s8-jet-cross.md sec. 1, "What is read" and ruling R12): for each tag of the plan's
five scenes (h100, h103, h106, h109, h100_u6), what the dryer's jet did to the plane thrown across it.

    uv run --project tool/plane python tool/plane/cross_report.py <runs-root> --tags h100,h103,h106,h109,h100_u6
        --reference handoff/s8/glide3_s7_1_check_glide.json --heading 20 [--release TAG=T ...] [--out report.md] [--json report.json]

It reads, per tag, <runs-root>/<tag>/sheet.csv (the coupled run's own: step, t, h, x_c, y_c, z_c, vx_c, vy_c, vz_c, speed_max, finite; the
centre of mass and its velocity after every coupled step) and <runs-root>/<tag>/check_glide.json (check_glide.py <run> --from-t T --json
...: trajectory[] every 0.05 s of flight time with com, speed, pitch, roll, yaw; release.pitch_deg; end_t, end_reason, verdict,
glide_ratio). The release time t_r is 1.05 s unless --release names another for a tag (h100_u6: --release h100_u6=1.65). A missing run is a
row saying so, not an error. Times: t is the run's clock, tau = t - t_r the flight time (check_glide's t).

Per tag:
  the crossing  t_x: the first sheet row at or after the release with y_c >= 1.0 m (the jet's axis plane); tau_x = t_x - t_r. "No crossing"
                when there is none before the landing (check_glide's end_t, when the flight ended by a landing or at the box).
  samples       at tau_x + 0, 0.1, 0.2, 0.3, 0.5 s: the nearest sheet row (within 10 ms, else n/a) gives the centre (x, y, z), the speed,
                the heading atan2(v_y, v_x) and its change from the release heading (the heading at the sheet row nearest t_r); the nearest
                0.05 s sample of check_glide's trajectory gives pitch, roll, yaw (n/a past the end of a flight ended by a landing or the box:
                a plane lying or flopping on the floor has no flight attitude).
  the reference the reference JSON's trajectory (com every 0.05 s from its release, release.com, release.v) rotated about the vertical
                through its release point by (heading - its own release heading) and moved so that its release point is this run's
                (the sheet row nearest t_r); dz = this run's z less the reference's at the same flight time (the reference interpolated
                linearly); the reference's heading change at the same flight times: the heading of its path (the chord of each 0.05 s
                interval, at the interval's midpoint, interpolated linearly in time, clamped at the ends) less the heading of release.v.
  the window    [tau_x, min(tau_x + 0.5, end_t)]: the largest |roll|, and the pitch departure (pitch - release pitch, release.pitch_deg) at
                its most negative and most positive, over the trajectory samples whose time is within half a step (0.025 s) of the window.
  the landing   end_t, end_reason, the centre at the end (the sheet at t_r + end_t); S5's verdict and glide ratio from the release (information).
  the word      R12, the first that fits:
                  tumbles  |roll| >= 60 deg or |pitch departure| >= 60 deg at a sample of the window
                  dives    the pitch departure <= -30 deg at a sample of the window, or the flight ended by a landing at end_t <= tau_x + 0.6
                  dips     dz at tau_x + 0.3 <= -0.08 m
                  passes   none of these, and end_t > tau_x + 0.5
                  undetermined   otherwise (the reason says why: no check_glide.json, the run ending inside the window without a landing, a
                                 sample missing)
                  no crossing    there is no crossing
No GPU; stdlib only.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import jet_launch_report as jr  # noqa: E402  (read_sheet, interp, jsonable, fmt: the phase 0 report's)

RELEASE_S = 1.05            # s: t_r of the plan's throw (h100_u6: 1.65)
AXIS_Y = 1.0                # m: the jet's axis plane (the dryer's axis is y = z = 1 m)
OFFSETS = (0.0, 0.1, 0.2, 0.3, 0.5)     # s after the crossing: where the state is read
SHEET_TOL_S = 0.01          # a sheet row farther than this from the time asked for is no sample
STEP_S = 0.05               # check_glide's trajectory spacing
WINDOW_S = 0.5              # s after the crossing
TUMBLE_ROLL_DEG = 60.0
TUMBLE_PITCH_DEG = 60.0
DIVE_PITCH_DEG = -30.0
DIVE_LANDING_S = 0.6        # a landing within this of the crossing is a dive
DIP_AT_S = 0.3              # s after the crossing: where the height is compared with the reference's
DIP_M = -0.08
EPS = 1e-9
ENDED = ("landing", "box")  # check_glide's end_reason values that end the flight (the attitude is not the flight's afterwards)


def wrap_deg(a):
    """a (deg) wrapped to (-180, 180]."""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def heading_deg(vx, vy):
    return math.degrees(math.atan2(vy, vx))


def nearest(ts, t, tol):
    """The index of the sample of ts (ascending) nearest to t, or None when it is farther than tol."""
    best = min(range(len(ts)), key=lambda i: abs(ts[i] - t))
    return best if abs(ts[best] - t) <= tol + EPS else None


def rotate_about_vertical(p, centre, angle_rad):
    """p turned by angle_rad about the vertical line through centre (x, y, z lists)."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    dx, dy = p[0] - centre[0], p[1] - centre[1]
    return [centre[0] + c * dx - s * dy, centre[1] + s * dx + c * dy, p[2]]


def load_reference(path):
    """The reference glide's check_glide.json as a dict(t, com, release_com, release_heading_deg, seg_t, seg_heading): the path every
    0.05 s, its release point, the heading of release.v and the heading of each interval's chord (at the interval's midpoint)."""
    with open(path) as f:
        d = json.load(f)
    traj = d["trajectory"]
    t = [float(e["t"]) for e in traj]
    com = [[float(x) for x in e["com"]] for e in traj]
    if len(t) < 2:
        raise ValueError("the reference trajectory has fewer than two samples")
    rel = d["release"]
    v = [float(x) for x in rel["v"]]
    seg_t = [0.5 * (t[i] + t[i + 1]) for i in range(len(t) - 1)]
    seg_h = []
    for i in range(len(t) - 1):
        h = heading_deg(com[i + 1][0] - com[i][0], com[i + 1][1] - com[i][1])
        if seg_h:                                   # unwrapped, so the interpolation never crosses the +-180 cut
            h = seg_h[-1] + wrap_deg(h - seg_h[-1])
        seg_h.append(h)
    return dict(t=t, com=com, release_com=[float(x) for x in rel["com"]], release_heading_deg=heading_deg(v[0], v[1]),
                seg_t=seg_t, seg_heading=seg_h)


def reference_path(ref, heading, release_point):
    """The reference's path rotated about the vertical through its release point by (heading - its release heading), moved so that its
    release point is `release_point`: a list of [x, y, z] at ref['t']."""
    ang = math.radians(heading - ref["release_heading_deg"])
    R0 = ref["release_com"]
    out = []
    for p in ref["com"]:
        q = rotate_about_vertical(p, R0, ang)
        out.append([q[i] - R0[i] + release_point[i] for i in range(3)])
    return out


def reference_heading_change(ref, tau):
    """The reference's heading change at flight time tau: the interpolated chord heading less the heading of release.v (deg); None
    outside the reference's trajectory."""
    if tau < ref["t"][0] - EPS or tau > ref["t"][-1] + EPS:
        return None
    h = jr.interp(ref["seg_t"], ref["seg_heading"], min(max(tau, ref["seg_t"][0]), ref["seg_t"][-1]))
    return wrap_deg(h - ref["release_heading_deg"])


def analyse_tag(root, tag, ref, heading, t_r=RELEASE_S):
    """One tag's row as a dict: `state` 'ok', 'missing' or 'unreadable'; for 'ok' the crossing, the samples, the window, the landing and
    the word with its reason."""
    d = os.path.join(root, tag)
    sheet = os.path.join(d, "sheet.csv")
    row = dict(tag=tag, t_r=t_r)
    if not os.path.isfile(sheet):
        return dict(row, state="missing", word="missing", reason=f"no {sheet}")
    try:
        S = jr.read_sheet(sheet)
    except (ValueError, OSError) as e:
        return dict(row, state="unreadable", word="unreadable", reason=f"{sheet}: {e}")
    t = S["t"]
    row.update(state="ok", t_end=t[-1])
    spd = [math.sqrt(a * a + b * b + c * c) for a, b, c in zip(S["vx_c"], S["vy_c"], S["vz_c"])]
    i_r = nearest(t, t_r, SHEET_TOL_S)        # the review's minor: a row within 10 ms, not up to 1 s away
    if t[-1] < t_r - EPS or i_r is None:
        return dict(row, word="undetermined", samples=[],
                    reason=f"the run ends at t = {t[-1]:.3f} s before the release at {t_r:g} s, or the sheet has no row within {SHEET_TOL_S:g} s of it")
    release_point = [S["x_c"][i_r], S["y_c"][i_r], S["z_c"][i_r]]
    release_heading = heading_deg(S["vx_c"][i_r], S["vy_c"][i_r])
    row.update(release_point=release_point, release_heading=release_heading, release_row_t=t[i_r])

    # check_glide.json
    cg, note = None, None
    p = os.path.join(d, "check_glide.json")
    if os.path.isfile(p):
        try:
            with open(p) as f:
                cg = json.load(f)
            traj = [dict(t=float(e["t"]), pitch=float(e["pitch"]), roll=float(e["roll"]), yaw=float(e["yaw"])) for e in cg["trajectory"]]
            t_from = float(cg.get("t_from", t_r))
            if abs(t_from - t_r) > 1e-6 or not traj:
                raise ValueError(f"t_from {t_from:g} s is not the release {t_r:g} s (run check_glide.py with --from-t {t_r:g})")
            pitch0 = float(cg["release"]["pitch_deg"]) if cg.get("release", {}).get("pitch_deg") is not None else traj[0]["pitch"]
        except (OSError, ValueError, KeyError, TypeError) as e:
            cg, traj, note = None, [], f"check_glide.json unusable: {e}"
    else:
        traj, note = [], "no check_glide.json"
    end_t = end_reason = None
    if cg is not None:
        end_reason = cg.get("end_reason")
        end_t = float(cg["end_t"]) if isinstance(cg.get("end_t"), (int, float)) else None
    ended = end_reason in ENDED and end_t is not None            # the flight ended by a landing or at the box
    if ended:                                                    # check_glide's trajectory runs on to the run's last frame, past a landing
        traj = [e for e in traj if e["t"] <= end_t + EPS]
    row.update(glide_note=note, end_t=end_t, end_reason=end_reason, pitch0=(pitch0 if cg is not None else None),
               glide=None if cg is None else dict(verdict=cg.get("verdict"), ratio=cg.get("glide_ratio"), flight_s=cg.get("flight_s")))
    if ended:
        i_e = nearest(t, t_r + end_t, SHEET_TOL_S)
        row["end_centre"] = None if i_e is None else [S["x_c"][i_e], S["y_c"][i_e], S["z_c"][i_e]]

    # the crossing
    i_x = next((i for i in range(len(t)) if t[i] >= t_r - EPS and S["y_c"][i] >= AXIS_Y), None)
    if i_x is not None and ended and t[i_x] - t_r > end_t + EPS:
        i_x = None                                               # the plane crossed only after it had landed
    if i_x is None:
        ymax = max(S["y_c"][i] for i in range(len(t)) if t[i] >= t_r - EPS)
        if ended or (cg is not None and cg.get("complete", True)):
            return dict(row, word="no crossing", crossing=None, samples=[],
                        reason=f"the centre never reached y = {AXIS_Y:g} m before the end ({'the landing at tau = %.3f s' % end_t if ended else 'the end of the run'}); y_c peaked at {ymax:.3f} m")
        return dict(row, word="undetermined", crossing=None, samples=[],
                    reason=(note + "; " if note else "") + f"the run ends at t = {t[-1]:.3f} s without a landing and before y = {AXIS_Y:g} m (y_c peaked at "
                    f"{ymax:.3f} m): the crossing is not decided")
    t_x = t[i_x]
    tau_x = t_x - t_r
    row["crossing"] = dict(t_x=t_x, tau_x=tau_x, centre=[S["x_c"][i_x], S["y_c"][i_x], S["z_c"][i_x]])

    # the reference path at this run's release
    ref_path = reference_path(ref, heading, release_point)

    def ref_z(tau):
        return jr.interp(ref["t"], [q[2] for q in ref_path], tau)

    samples = []
    for off in OFFSETS:
        tau = tau_x + off
        s = dict(offset=off, tau=tau, t=t_r + tau)
        i = nearest(t, t_r + tau, SHEET_TOL_S)
        if i is not None:
            vx, vy = S["vx_c"][i], S["vy_c"][i]
            h = heading_deg(vx, vy)
            s.update(centre=[S["x_c"][i], S["y_c"][i], S["z_c"][i]], speed=spd[i], heading=h, heading_change=wrap_deg(h - release_heading))
            rz = ref_z(tau)
            s.update(ref_z=rz, dz=None if rz is None else S["z_c"][i] - rz, ref_heading_change=reference_heading_change(ref, tau))
        j = nearest([e["t"] for e in traj], tau, STEP_S / 2) if traj else None
        if j is not None:
            s.update(pitch=traj[j]["pitch"], roll=traj[j]["roll"], yaw=traj[j]["yaw"])
        samples.append(s)
    row["samples"] = samples

    # the window and the word
    hi = tau_x + WINDOW_S if end_t is None else min(tau_x + WINDOW_S, end_t)
    win = [e for e in traj if tau_x - STEP_S / 2 + EPS < e["t"] <= hi + STEP_S / 2 + EPS]
    if win:
        dev = [e["pitch"] - pitch0 for e in win]
        row.update(roll_abs_max=max(abs(e["roll"]) for e in win), pitch_dev_min=min(dev), pitch_dev_max=max(dev),
                   window=[tau_x, hi], window_samples=len(win))
    else:
        row.update(roll_abs_max=None, pitch_dev_min=None, pitch_dev_max=None, window=[tau_x, hi], window_samples=0)
    dz_at = next((s["dz"] for s in samples if abs(s["offset"] - DIP_AT_S) < EPS), None)
    row["dz_at_0.3"] = dz_at
    if cg is None:
        return dict(row, word="undetermined", reason=f"{note}: the attitude and the landing are not known")
    if not win:
        return dict(row, word="undetermined", reason=f"no trajectory sample in the window [{tau_x:.3f}, {hi:.3f}] s")
    pmin, pmax, roll = row["pitch_dev_min"], row["pitch_dev_max"], row["roll_abs_max"]
    pext = pmin if abs(pmin) >= abs(pmax) else pmax
    row["pitch_dev_extreme"] = pext
    if roll >= TUMBLE_ROLL_DEG - EPS or abs(pext) >= TUMBLE_PITCH_DEG - EPS:
        word, why = "tumbles", (f"in the window [{tau_x:.3f}, {hi:.3f}] s the largest |roll| is {roll:.1f} deg (tumble at {TUMBLE_ROLL_DEG:g}) "
                                f"and the pitch departure reaches {pext:+.1f} deg (tumble at +-{TUMBLE_PITCH_DEG:g})")
    elif pmin <= DIVE_PITCH_DEG + EPS:
        word, why = "dives", (f"the pitch departure reaches {pmin:+.1f} deg (dive at {DIVE_PITCH_DEG:g}) in the window "
                              f"[{tau_x:.3f}, {hi:.3f}] s; |roll| at most {roll:.1f} deg")
    elif end_reason == "landing" and end_t is not None and end_t <= tau_x + DIVE_LANDING_S + EPS:
        word, why = "dives", (f"the flight ended by a landing at tau = {end_t:.3f} s, {end_t - tau_x:.3f} s after the crossing "
                              f"(dive at {DIVE_LANDING_S:g} s or less); the pitch departure reaches {pmin:+.1f} deg")
    elif dz_at is not None and dz_at <= DIP_M + EPS:
        word, why = "dips", (f"the height {DIP_AT_S:g} s after the crossing is {dz_at:+.3f} m against the reference path (dip at {DIP_M:g}); "
                             f"the pitch departure {pmin:+.1f} .. {pmax:+.1f} deg, |roll| at most {roll:.1f} deg")
    elif end_t is not None and end_t > tau_x + WINDOW_S + EPS and dz_at is not None:
        word, why = "passes", (f"the flight goes on to tau = {end_t:.3f} s, past {tau_x + WINDOW_S:.3f} s; dz at {DIP_AT_S:g} s {dz_at:+.3f} m "
                               f"(> {DIP_M:g}), pitch departure {pmin:+.1f} .. {pmax:+.1f} deg, |roll| at most {roll:.1f} deg")
    else:
        parts = []
        if end_t is None:
            parts.append("check_glide.json has no end_t")
        elif not end_t > tau_x + WINDOW_S + EPS:
            parts.append(f"the run ends at tau = {end_t:.3f} s ({end_reason}), inside the window ending {tau_x + WINDOW_S:.3f} s, without a landing "
                         "that would make it a dive")
        if dz_at is None:
            parts.append(f"no sheet row or reference sample {DIP_AT_S:g} s after the crossing (the dip is not decided)")
        word, why = "undetermined", "none of the words fits: " + "; ".join(parts)
    return dict(row, word=word, reason=why)


def fmt(x, spec=".2f"):
    return "n/a" if x is None else format(x, spec)


def markdown(rows, heading, ref_path):
    out = ["# S8 phase 1: the crossing runs", "",
           f"The plane thrown at heading {heading:g} deg across the dryer's jet (centre of mass from sheet.csv; attitude from check_glide.py's "
           f"rigid fit). tau is the flight time since the release; t_x the first sheet row with y_c >= {AXIS_Y:g} m. The reference path is "
           f"{ref_path} rotated about the vertical through its release point and moved to each run's release point. Heights and distances in "
           "m, speeds in m/s, angles in deg.", ""]
    out += ["## The word", "", "| tag | word | reason |", "| --- | --- | --- |"]
    for r in rows:
        out.append(f"| {r['tag']} | {r['word']} | {str(r['reason']).replace('|', '&#124;')} |")   # a pipe in the reason ("|roll|") would split the cell
    out += ["", "## The crossing, the window, the landing", "",
            "| tag | t_r | t_x | tau_x | centre at t_x | largest abs roll | pitch departure min / max | dz @0.3 | end_t | end | centre at the end | S5 (info) |",
            "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        if r["state"] != "ok":
            out.append(f"| {r['tag']} | " + " | ".join(["run missing" if r["state"] == "missing" else "unreadable"] * 11) + " |")
            continue
        c = r.get("crossing")
        g = r.get("glide")
        gtext = r.get("glide_note") or "n/a" if g is None else f"{g['verdict']} (ratio {fmt(g['ratio'], '.2f')}, flight {fmt(g['flight_s'], '.3f')} s)"
        ec = r.get("end_centre")
        out.append(f"| {r['tag']} | {r['t_r']:g} | {fmt(c and c['t_x'], '.3f')} | {fmt(c and c['tau_x'], '.3f')} | "
                   f"{'n/a' if not c else '(%.3f, %.3f, %.3f)' % tuple(c['centre'])} | {fmt(r.get('roll_abs_max'), '.1f')} | "
                   f"{fmt(r.get('pitch_dev_min'), '+.1f')} / {fmt(r.get('pitch_dev_max'), '+.1f')} | {fmt(r.get('dz_at_0.3'), '+.3f')} | "
                   f"{fmt(r.get('end_t'), '.3f')} | {r.get('end_reason') or 'n/a'} | "
                   f"{'n/a' if not ec else '(%.3f, %.3f, %.3f)' % tuple(ec)} | {gtext} |")
    for r in rows:
        if r["state"] != "ok" or not r.get("samples"):
            continue
        out += ["", f"## {r['tag']}: from the crossing (tau_x = {r['crossing']['tau_x']:.3f} s)", "",
                "| after t_x | tau | x | y | z | speed | heading | heading change | ref heading change | dz vs ref | pitch | roll | yaw |",
                "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
        for s in r["samples"]:
            c = s.get("centre") or [None] * 3
            out.append(f"| +{s['offset']:g} | {s['tau']:.3f} | {fmt(c[0], '.3f')} | {fmt(c[1], '.3f')} | {fmt(c[2], '.3f')} | "
                       f"{fmt(s.get('speed'), '.3f')} | {fmt(s.get('heading'), '.1f')} | {fmt(s.get('heading_change'), '+.1f')} | "
                       f"{fmt(s.get('ref_heading_change'), '+.1f')} | {fmt(s.get('dz'), '+.3f')} | {fmt(s.get('pitch'), '+.1f')} | "
                       f"{fmt(s.get('roll'), '+.1f')} | {fmt(s.get('yaw'), '+.1f')} |")
    out += ["", "The air's velocity at the plane is read from the air dumps (air_relwind.py) by the controller after the runs.", ""]
    return "\n".join(out)


def parse_release(items, tags):
    rel = {}
    for it in items or []:
        if "=" not in it:
            raise ValueError(f"--release {it!r}: TAG=T")
        k, v = it.split("=", 1)
        if k not in tags:
            raise ValueError(f"--release {it!r}: {k!r} is not one of --tags")
        rel[k] = float(v)
        if not math.isfinite(rel[k]) or rel[k] < 0:
            raise ValueError(f"--release {it!r}: a time >= 0")
    return rel


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs_root", help="the directory holding one directory per tag (sheet.csv, check_glide.json)")
    ap.add_argument("--tags", default="h100,h103,h106,h109,h100_u6", help="comma-separated tags")
    ap.add_argument("--reference", required=True, help="the reference glide's check_glide.json (handoff/s8/glide3_s7_1_check_glide.json)")
    ap.add_argument("--heading", type=float, required=True, help="the throw's heading, deg from +x toward +y (20)")
    ap.add_argument("--release", action="append", metavar="TAG=T", help="a tag's release time, s (default %g; h100_u6 is 1.65)" % RELEASE_S)
    ap.add_argument("--out", default=None, help="write the Markdown report here")
    ap.add_argument("--json", default=None, help="write the numbers here")
    a = ap.parse_args(argv)
    tags = [s.strip() for s in a.tags.split(",") if s.strip()]
    if not tags or not math.isfinite(a.heading):
        ap.error("--tags needs at least one tag and --heading a finite angle")
    try:
        rel = parse_release(a.release, tags)
        ref = load_reference(a.reference)
    except (ValueError, OSError, KeyError, TypeError) as e:
        ap.error(str(e))
    rows = [analyse_tag(a.runs_root, tag, ref, a.heading, rel.get(tag, RELEASE_S)) for tag in tags]
    text = markdown(rows, a.heading, a.reference)
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8", newline="\n") as f:
            f.write(text + "\n")
    if a.json:
        with open(a.json, "w", encoding="utf-8", newline="\n") as f:
            json.dump(jr.jsonable(rows), f, indent=1)
            f.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
