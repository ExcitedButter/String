#!/usr/bin/env python
"""The report of S8 phase 0's jet-launch runs (doc/aero-s8-jet-launch.md sec. 1): for each tag of the plan's four scenes (p0, p10, p20,
p10z), what the dryer's jet did to the plane held at rest by its keel strip and released with no velocity at t_r = 0.5 s.

    uv run --project tool/plane python tool/plane/jet_launch_report.py <runs-root> --tags p0,p10,p20,p10z [--release 0.5]
                                                                       [--out report.md] [--json report.json]

It reads, per tag, <runs-root>/<tag>/sheet.csv (the coupled run's own: step, t, h, x_c, y_c, z_c, vx_c, vy_c, vz_c, speed_max, finite;
the centre of mass and its velocity after every coupled step), and when present <runs-root>/<tag>/check_glide.json (check_glide.py <run>
--from-t 0.5 --json ...: the trajectory every 0.05 s from the release with the pitch of the rigid fit, the landing, S5's verdict). The
air's ledger (ledger.csv, src/couple/ledger.h) has no column for the air's velocity at the plane (its columns are the coupling's
residuals, impulses, timings and policy), so the air's velocity at the plane is not reported. A run that is missing is a row saying so.

The word, by the plan's section 1 (tau = t - t_r; the window 0 <= tau <= 0.5 s unless the sentence says otherwise):
  launched   the centre's v_x reaches 2 m/s in the window AND the pitch stays within +-30 deg of its value at the release for the whole
             0.5 s (the trajectory of check_glide.json reaches tau = 0.5 s without the flight ending before)
  blown      the centre's speed reaches 1 m/s in the window BUT the pitch leaves the +-30 deg band in it (a tumble)
  fell       the first floor contact is within 0.6 s of the release AND the centre's v_x stayed under 1 m/s from the release to it
  undetermined   none of the three fits (or the pitch, which launched and blown need, is not there: no check_glide.json)
They are tried in this order (a plane that is blown and then lands is blown). The glide verdict of S5 is printed for information.
The floor contact is check_glide's landing when its json has one, else the first time z_c <= the floor (0.0625 m) + 0.02 m.
The pitch samples end where the flight ended (check_glide's end_t when it ended by a landing or at the box): check_glide.json's
trajectory itself runs to the run's last frame, and a plane lying or flopping on the floor is neither launched nor blown.
No GPU; stdlib only.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

FLOOR_Z = 0.0625            # m: the air's floor and the shell's plane (gen_teaser_scene.FLOOR_Z)
FLOOR_MARGIN_M = 0.02       # m: the centre of mass within this of the floor counts as the floor contact (when no landing is known)
RELEASE_S = 0.5             # s: t_r
CHECK_TIMES = (0.1, 0.25, 0.5, 1.0)     # s after the release: where v_x, v_z, the speed, the height are read
X_TIMES = (0.5, 1.0)                    # s after the release: where the x travelled is read
PITCH_STEP_S = 0.1          # s: the pitch table's spacing
LAUNCHED_VX = 2.0           # m/s along +x within the window
BLOWN_SPEED = 1.0           # m/s
FELL_VX = 1.0               # m/s along +x
PITCH_BAND_DEG = 30.0
WINDOW_S = 0.5              # s after the release: launched's and blown's window and the time the pitch must hold
FELL_S = 0.6                # s after the release: the floor contact must come within it
EPS = 1e-9
COLUMNS = ("t", "x_c", "y_c", "z_c", "vx_c", "vy_c", "vz_c")


def read_sheet(path):
    """sheet.csv as a dict of lists (the columns of COLUMNS, the rows with t >= 0 and finite == 1, in time order); a ValueError for a
    file without the columns or without a usable row."""
    with open(path, errors="replace") as f:
        lines = [ln.strip() for ln in f.read().splitlines() if ln.strip() and not ln.startswith("#")]
    if not lines:
        raise ValueError("empty")
    names = [n.strip() for n in lines[0].split(",")]
    missing = [c for c in COLUMNS + ("finite",) if c not in names]
    if missing:
        raise ValueError("no column " + ", ".join(missing))
    idx = {n: i for i, n in enumerate(names)}
    cols = {c: [] for c in COLUMNS}
    for ln in lines[1:]:
        r = ln.split(",")
        if len(r) != len(names):
            continue
        try:
            row = {n: float(r[i]) for n, i in idx.items() if n in COLUMNS or n == "finite"}
        except ValueError:
            continue
        if row["t"] < 0 or row["finite"] <= 0:
            continue
        for c in COLUMNS:
            cols[c].append(row[c])
    if len(cols["t"]) < 2:
        raise ValueError("fewer than two usable rows")
    return cols


def interp(ts, ys, t):
    """ys at t by linear interpolation of the samples (ts ascending); None outside [ts[0], ts[-1]] (1e-9 s of slack)."""
    if t < ts[0] - EPS or t > ts[-1] + EPS:
        return None
    lo, hi = 0, len(ts) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if ts[mid] <= t:
            lo = mid
        else:
            hi = mid
    if ts[hi] == ts[lo]:
        return ys[hi]
    w = min(max((t - ts[lo]) / (ts[hi] - ts[lo]), 0.0), 1.0)
    return ys[lo] + (ys[hi] - ys[lo]) * w


def analyse_tag(root, tag, t_r=RELEASE_S, floor_margin=FLOOR_MARGIN_M):
    """One tag's row as a dict: `state` 'ok', 'missing' (no run directory or sheet.csv) or 'unreadable', and for 'ok' the numbers and the
    word. `at` maps tau (CHECK_TIMES) to dict(vx, vz, speed, z) or None where the run does not reach it."""
    d = os.path.join(root, tag)
    sheet = os.path.join(d, "sheet.csv")
    row = dict(tag=tag)
    if not os.path.isfile(sheet):
        return dict(row, state="missing", reason=f"no {sheet}")
    try:
        S = read_sheet(sheet)
    except (ValueError, OSError) as e:
        return dict(row, state="unreadable", reason=f"{sheet}: {e}")
    t = S["t"]
    speed = [math.sqrt(a * a + b * b + c * c) for a, b, c in zip(S["vx_c"], S["vy_c"], S["vz_c"])]
    row.update(state="ok", t_end=t[-1], t_r=t_r)
    if t[-1] < t_r:
        return dict(row, at={}, word="undetermined", reason=f"the run ends at t = {t[-1]:.3f} s, before the release at {t_r:g} s",
                    peak_speed=None, peak_t=None, x_travelled={}, pitch={}, pitch_dev_max=None, floor_tau=None,
                    floor_src=None, floor_t=None, glide=None)

    def state_at(tau):
        tt = t_r + tau
        if interp(t, t, tt) is None:
            return None
        return dict(vx=interp(t, S["vx_c"], tt), vz=interp(t, S["vz_c"], tt), speed=interp(t, speed, tt), z=interp(t, S["z_c"], tt),
                    x=interp(t, S["x_c"], tt))

    row["at"] = {tau: state_at(tau) for tau in CHECK_TIMES}
    x0 = state_at(0.0)["x"]
    row["x_travelled"] = {tau: (None if state_at(tau) is None else state_at(tau)["x"] - x0) for tau in X_TIMES}
    after = [i for i in range(len(t)) if t[i] >= t_r - EPS]
    ip = max(after, key=lambda i: speed[i])
    row.update(peak_speed=speed[ip], peak_t=t[ip])
    # the glide check's json, when it is there
    cg = None
    p = os.path.join(d, "check_glide.json")
    if os.path.isfile(p):
        try:
            with open(p) as f:
                cg = json.load(f)
            traj = [(float(e["t"]), float(e["pitch"])) for e in cg["trajectory"]]
            cg_t_from = float(cg.get("t_from", t_r))
            if abs(cg_t_from - t_r) > 1e-6 or not traj:
                raise ValueError(f"t_from {cg_t_from:g} s is not the release {t_r:g} s (run check_glide.py with --from-t {t_r:g})")
        except (OSError, ValueError, KeyError, TypeError) as e:
            row["glide_note"] = f"check_glide.json unusable: {e}"
            cg, traj = None, []
    else:
        traj = []
        row["glide_note"] = "no check_glide.json"
    # check_glide.json's trajectory runs to the end of the run, past a landing (check_glide.py writes a row every 0.05 s from t_from to
    # the last frame; only its printed table stops at end_t + 0.1 s): the pitch of a plane lying or flopping on the floor is not the
    # flight's, so the samples end at end_t when the flight ended by a landing or at the box (the review of Task 1, Important 1)
    row["pitch_samples_to"] = None
    if cg is not None and cg.get("end_reason") in ("landing", "box") and isinstance(cg.get("end_t"), (int, float)):
        end_t = float(cg["end_t"])
        traj = [(tt, pt) for (tt, pt) in traj if tt <= end_t + EPS]
        row["pitch_samples_to"] = end_t
    pitch0 = traj[0][1] if traj else None
    row["pitch0"] = pitch0
    row["pitch"] = {}
    if traj:
        k = 0
        while True:
            tau = round(k * PITCH_STEP_S, 6)
            v = [pt for (tt, pt) in traj if abs(tt - tau) < 1e-6]
            if not v:
                break
            row["pitch"][tau] = v[0]
            k += 1
        row["pitch_dev_max"] = max(abs(pt - pitch0) for _, pt in traj)
        row["pitch_dev_window"] = max(abs(pt - pitch0) for tt, pt in traj if tt <= WINDOW_S + EPS)
        row["pitch_reaches_window"] = bool(traj[-1][0] >= WINDOW_S - 1e-6)
    else:
        row["pitch_dev_max"] = row["pitch_dev_window"] = None
        row["pitch_reaches_window"] = False
    row["glide"] = None if cg is None else dict(verdict=cg.get("verdict"), ratio=cg.get("glide_ratio"), flight_s=cg.get("flight_s"),
                                                end_reason=cg.get("end_reason"))
    # the first floor contact (tau, s after the release)
    floor_tau, floor_src = None, None
    if cg is not None and cg.get("end_reason") == "landing":
        floor_tau, floor_src = float(cg["end_t"]), "check_glide's landing"
    else:
        for i in after:
            if S["z_c"][i] <= FLOOR_Z + floor_margin:
                floor_tau, floor_src = t[i] - t_r, f"z_c <= {FLOOR_Z + floor_margin:.4f} m"
                break
    row.update(floor_tau=floor_tau, floor_src=floor_src, floor_t=None if floor_tau is None else t_r + floor_tau)
    # the word
    win = [i for i in after if t[i] - t_r <= WINDOW_S + EPS]
    vx_win = max((S["vx_c"][i] for i in win), default=-math.inf)
    sp_win = max((speed[i] for i in win), default=-math.inf)
    reached = t[-1] - t_r >= WINDOW_S - 1e-6
    row.update(vx_window_max=vx_win, speed_window_max=sp_win)
    have_pitch = row["pitch_dev_window"] is not None
    out_band = have_pitch and row["pitch_dev_window"] > PITCH_BAND_DEG
    if vx_win >= LAUNCHED_VX and have_pitch and not out_band and row["pitch_reaches_window"] and reached:
        word, why = "launched", (f"v_x reached {vx_win:.2f} m/s (>= {LAUNCHED_VX:g}) within {WINDOW_S:g} s of the release and the pitch "
                                 f"stayed within {row['pitch_dev_window']:.1f} deg (<= {PITCH_BAND_DEG:g}) of {pitch0:+.1f} deg over {WINDOW_S:g} s")
    elif sp_win >= BLOWN_SPEED and out_band:
        word, why = "blown", (f"the speed reached {sp_win:.2f} m/s (>= {BLOWN_SPEED:g}) but the pitch left the +-{PITCH_BAND_DEG:g} deg band "
                              f"({row['pitch_dev_window']:.1f} deg from {pitch0:+.1f}) within {WINDOW_S:g} s: a tumble")
    elif floor_tau is not None and floor_tau <= FELL_S + EPS:
        vx_to_floor = max((S["vx_c"][i] for i in after if t[i] - t_r <= floor_tau + EPS), default=-math.inf)
        if vx_to_floor < FELL_VX:
            word, why = "fell", (f"floor contact {floor_tau:.3f} s after the release ({floor_src}), v_x under {FELL_VX:g} m/s throughout "
                                 f"(at most {vx_to_floor:.2f} m/s)")
        else:
            word, why = "undetermined", (f"floor contact {floor_tau:.3f} s after the release but v_x reached {vx_to_floor:.2f} m/s "
                                         f"(>= {FELL_VX:g}), and no rule above fits")
    else:
        parts = [f"v_x peak {vx_win:.2f} m/s and speed peak {sp_win:.2f} m/s in {WINDOW_S:g} s"]
        if not have_pitch:
            parts.append("no pitch (" + row.get("glide_note", "no check_glide.json") + "), so launched and blown cannot be judged")
        elif not out_band:
            parts.append(f"pitch within {row['pitch_dev_window']:.1f} deg")
        if not reached:
            parts.append(f"the run ends {t[-1] - t_r:.3f} s after the release, short of {WINDOW_S:g} s")
        parts.append("no floor contact within %g s" % FELL_S if floor_tau is None or floor_tau > FELL_S else "")
        word, why = "undetermined", "none of the three rules fits: " + "; ".join(p for p in parts if p)
    row.update(word=word, reason=why)
    return row


def fmt(x, spec=".2f"):
    return "n/a" if x is None else format(x, spec)


def markdown(rows, t_r):
    out = ["# S8 phase 0: the jet-launch runs", "",
           f"The plane held at rest by its keel strip until t_r = {t_r:g} s, then released with no velocity (centre of mass from sheet.csv; "
           "pitch from check_glide.py's rigid fit). Velocities in m/s, heights and distances in m, times in s after the release unless "
           "marked t.", ""]
    ok = [r for r in rows if r["state"] == "ok"]
    out += ["## The word", "", "| tag | word | reason |", "| --- | --- | --- |"]
    for r in rows:
        out.append(f"| {r['tag']} | {r.get('word', r['state'])} | {r['reason']} |" if "reason" in r else f"| {r['tag']} | - | - |")
    out += ["", "## The centre of mass after the release", "",
            "| tag | " + " | ".join(f"v_x @{tau:g} | v_z @{tau:g} | speed @{tau:g} | z_c @{tau:g}" for tau in CHECK_TIMES) + " |",
            "| --- |" + " --- |" * (4 * len(CHECK_TIMES))]
    for r in rows:
        if r["state"] != "ok":
            out.append(f"| {r['tag']} | " + " | ".join(["run missing" if r["state"] == "missing" else "unreadable"] * (4 * len(CHECK_TIMES))) + " |")
            continue
        cells = []
        for tau in CHECK_TIMES:
            a = r["at"].get(tau)
            cells += ["n/a"] * 4 if a is None else [fmt(a["vx"], ".3f"), fmt(a["vz"], ".3f"), fmt(a["speed"], ".3f"), fmt(a["z"], ".4f")]
        out.append(f"| {r['tag']} | " + " | ".join(cells) + " |")
    out += ["", "## Peak, distance, floor, glide", "",
            "| tag | peak speed | at t | x travelled @0.5 | x travelled @1.0 | first floor contact | S5 glide (information) |",
            "| --- | --- | --- | --- | --- | --- | --- |"]
    for r in rows:
        if r["state"] != "ok":
            out.append(f"| {r['tag']} | " + " | ".join(["run missing" if r["state"] == "missing" else "unreadable"] * 6) + " |")
            continue
        g = r.get("glide")
        gtext = r.get("glide_note", "n/a") if g is None else (
            f"{g['verdict']} (ratio {fmt(g['ratio'], '.2f')}, flight {fmt(g['flight_s'], '.3f')} s, ended by {g['end_reason']})")
        floor = "none" if r["floor_tau"] is None else f"{r['floor_tau']:.3f} after the release (t = {r['floor_t']:.3f}; {r['floor_src']})"
        out.append(f"| {r['tag']} | {fmt(r['peak_speed'], '.3f')} | {fmt(r['peak_t'], '.3f')} | {fmt(r['x_travelled'].get(0.5), '.3f')} | "
                   f"{fmt(r['x_travelled'].get(1.0), '.3f')} | {floor} | {gtext} |")
    ptaus = sorted({tau for r in ok for tau in r["pitch"]})
    out += ["", "## Pitch (deg, nose up) every 0.1 s from the release", ""]
    if ptaus:
        out += ["| tag | " + " | ".join(f"{tau:g}" for tau in ptaus) + " | largest departure |",
                "| --- |" + " --- |" * (len(ptaus) + 1)]
        for r in rows:
            if r["state"] != "ok":
                out.append(f"| {r['tag']} | " + " | ".join(["-"] * (len(ptaus) + 1)) + " |")
            elif not r["pitch"]:
                out.append(f"| {r['tag']} | " + " | ".join([r.get("glide_note", "n/a")] + ["-"] * len(ptaus)) + " |")
            else:
                out.append(f"| {r['tag']} | " + " | ".join(fmt(r["pitch"].get(tau), "+.1f") for tau in ptaus)
                           + f" | {fmt(r['pitch_dev_max'], '.1f')} |")
    else:
        out.append("No check_glide.json was read: no pitch.")
    out += ["", "The air's velocity at the plane is not reported: ledger.csv (src/couple/ledger.h) has no such column.", ""]
    return "\n".join(out)


def jsonable(o):
    if isinstance(o, dict):
        return {str(k): jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [jsonable(v) for v in o]
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs_root", help="the directory holding one directory per tag (sheet.csv, check_glide.json)")
    ap.add_argument("--tags", default="p0,p10,p20,p10z", help="comma-separated tags (default p0,p10,p20,p10z)")
    ap.add_argument("--release", type=float, default=RELEASE_S, help="the release time t_r, s (default %g)" % RELEASE_S)
    ap.add_argument("--out", default=None, help="write the Markdown report here")
    ap.add_argument("--json", default=None, help="write the numbers here")
    a = ap.parse_args(argv)
    tags = [s.strip() for s in a.tags.split(",") if s.strip()]
    if not tags or not math.isfinite(a.release) or a.release < 0:
        ap.error("--tags needs at least one tag and --release a time >= 0")
    rows = [analyse_tag(a.runs_root, tag, a.release) for tag in tags]
    text = markdown(rows, a.release)
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8", newline="\n") as f:
            f.write(text + "\n")
    if a.json:
        with open(a.json, "w", encoding="utf-8", newline="\n") as f:
            json.dump(jsonable(rows), f, indent=1)
            f.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
