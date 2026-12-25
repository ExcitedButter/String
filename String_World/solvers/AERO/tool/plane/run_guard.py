#!/usr/bin/env python
"""The stop rules of a running aero_run (S5 Task 2's guard, cleaned for reuse by the staged glide round): polled every --poll s on the
run's directory and enforced -- the run's process is stopped, with the reason in <run>/guard_stop.txt -- when

  - n_pockets > 5 on 100 consecutive coupled steps (ledger.csv);
  - a value is not finite (or not a number: MSVC prints NaN as -nan(ind)) in ledger.csv, sheet.csv, stats.csv or a frame;
  - the console log (<run>/aero_run.log) has a penetration report ('pairs violate the minimum separation');
  - the plane's centre-of-mass speed exceeds 8 m/s (sheet.csv, per coupled step);
  - the plane leaves the air box, which is read from the run's resolved_config.json (check_glide.box_x_limits: the domain is
    domain_tiles tiles of 1 m): its centre is beyond the end along +x less 0.1 m, or within 0.1 m of a y side or of the top (the floor is no stop), or a vertex of the
    plane (the first vertices of a frame, the OBJ's count) is beyond the vertex limit (the end less the open layer less the band's
    margin: 3.9297 m in the teaser's 4 m box at L_b 5), or its nose -- the frame 0's nose offset from the centre added to the centre,
    which sheet.csv gives every step, finer than the frames -- is beyond that limit. The air refuses a sheet whose band reaches an open
    side's layer (a fatal error, exit 1: E2 of S5 Task 2 at t = 0.939 s, the last frame at 0.935 s); the nose rule is the same condition
    per step, so it ends the run with its reason on file when it is quick enough and costs the flight nothing. --box-x-end replaces the
    config's end.

    uv run --project tool/plane python tool/plane/run_guard.py output/s5/launch/E1 [--poll 30] [--pattern TEXT] [--box-x-end X]

Exit 0 when run.txt says the run has ended, 3 after stopping the run for a rule. tool/plane/run_guarded.sh starts a run with it.
S4's controller polled these rules by hand (output/s4/teaser_r3_monitor.py); the wrapper runs them for the whole run.
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import check_glide as cg  # noqa: E402
from bgeo import frames as run_frames, read_frame  # noqa: E402

POCKETS, RUN_STEPS, V_STOP = 5, 100, 8.0       # S4's rules: more than 5 pockets on 100 consecutive steps; |v_com| above 8 m/s
EDGE_M = 0.1                                   # the centre within this of a y side, or above the top less this, has left the box (x: check_glide.CENTRE_MARGIN_M; the floor is no stop)
PEN = "pairs violate the minimum separation"


class Tail:
    """A growing CSV's new complete lines (the header once; '#' lines skipped); a row that does not parse is None."""

    def __init__(self, path):
        self.path, self.off, self.names, self.buf = path, 0, None, b""

    def rows(self):
        if not os.path.isfile(self.path):
            return []
        with open(self.path, "rb") as f:
            f.seek(self.off)
            data = f.read()
        self.off += len(data)
        lines = (self.buf + data).split(b"\n")
        self.buf = lines[-1]
        out = []
        for ln in lines[:-1]:
            s = ln.decode(errors="replace").strip()
            if not s or s.startswith("#"):
                continue
            if self.names is None:
                self.names = s.split(",")
                continue
            parts = s.split(",")
            try:
                out.append([float(x) for x in parts] if len(parts) == len(self.names) else None)
            except ValueError:
                out.append(None)
        return out


def stop_process(pattern):
    """Stop the aero_run whose command line contains `pattern` (only ours: another stream may have its own); the pids stopped."""
    ps = ("Get-CimInstance Win32_Process -Filter \"Name='aero_run.exe'\" | Where-Object { $_.CommandLine -like '*"
          + pattern + "*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force; $_.ProcessId }")
    r = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True)
    return r.stdout.strip().split()


class Guard:
    """The rules' state for one run directory: poll() reads what the run has written since the last poll and returns the reasons to
    stop it (an empty list: carry on). The box comes from the run's resolved_config.json when it appears (box_x_end replaces its end)."""

    def __init__(self, run, box_x_end=None):
        self.run, self.box_x_end = run, box_x_end
        self.L, self.S, self.T = (Tail(os.path.join(run, n)) for n in ("ledger.csv", "sheet.csv", "stats.csv"))
        self.cols_l = self.cols_s = None
        self.log_path, self.log_off, self.log_buf = os.path.join(run, "aero_run.log"), 0, b""
        self.cfg = self.limits = self.domain = self.n_plane = None
        self.st = dict(steps=0, t=0.0, run_p=0, best_p=0, pockets_max=0, pockets_last=0, pen=[], nonfinite=[], speed=0.0,
                       speed_max=0.0, centre=None, centre0=None, nose0=None, nose_x=None, frame=-1, errors=0)

    def _config(self):
        p = os.path.join(self.run, "resolved_config.json")
        if self.cfg is not None or not os.path.isfile(p):
            return
        try:
            with open(p) as f:
                cfg = json.load(f)
        except ValueError:                      # being written
            return
        self.cfg = cfg
        self.limits = cg.box_x_limits(cfg, self.box_x_end)
        tiles = ((((cfg.get("air") or {}).get("scene") or {}).get("box") or {}).get("domain_tiles"))
        self.domain = [float(n) * cg.TILE_M for n in tiles] if tiles else None
        if self.domain and self.box_x_end is not None:
            self.domain[0] = float(self.box_x_end)
        obj = cfg["bodies"][0]["file"]
        self.n_plane = len(cg.read_obj(obj)[0]) if os.path.isfile(obj) else None

    def poll(self):
        st = self.st
        self._config()
        for r in self.L.rows():
            if self.cols_l is None and self.L.names:
                self.cols_l = {k: i for i, k in enumerate(self.L.names)}
            st["steps"] += 1
            if r is None or not np.isfinite(r).all():
                st["nonfinite"].append(f"ledger row {st['steps']}")
                continue
            p = r[self.cols_l["n_pockets"]]
            st["t"] = r[self.cols_l["t"]] + r[self.cols_l["h"]]
            st["pockets_last"], st["pockets_max"] = int(p), max(st["pockets_max"], int(p))
            st["run_p"] = st["run_p"] + 1 if p > POCKETS else 0
            st["best_p"] = max(st["best_p"], st["run_p"])
        for r in self.S.rows():
            if self.cols_s is None and self.S.names:
                self.cols_s = {k: i for i, k in enumerate(self.S.names)}
            if r is None or not np.isfinite(r).all():
                st["nonfinite"].append("sheet row")
                continue
            v = np.array([r[self.cols_s["vx_c"]], r[self.cols_s["vy_c"]], r[self.cols_s["vz_c"]]])
            st["speed"] = float(np.linalg.norm(v))
            st["speed_max"] = max(st["speed_max"], st["speed"])
            st["centre"] = [r[self.cols_s["x_c"]], r[self.cols_s["y_c"]], r[self.cols_s["z_c"]]]
            if st["centre0"] is None:
                st["centre0"] = list(st["centre"])      # the first row is the initial state (step -1)
        for r in self.T.rows():
            if r is None or not np.isfinite(r).all():
                st["nonfinite"].append("stats row")
        self._scan_log()
        self._frames()
        return self.rules()

    def _scan_log(self):
        if not os.path.isfile(self.log_path):
            return
        with open(self.log_path, "rb") as f:
            f.seek(self.log_off)
            data = f.read()
        self.log_off += len(data)
        lines = (self.log_buf + data).split(b"\n")
        self.log_buf = lines[-1]
        for ln in lines[:-1]:
            s = ln.decode(errors="replace")
            if PEN in s:
                self.st["pen"].append(s.strip()[:200])
            if "[error]" in s or "[critical]" in s or "fatal" in s:
                self.st["errors"] += 1

    def _frames(self):
        st = self.st
        for f_ in [f for f in run_frames(self.run) if f > st["frame"]]:
            try:
                P = read_frame(self.run, f_)[0]
            except Exception:  # noqa: BLE001  (being written)
                break
            st["frame"] = f_
            if not np.isfinite(P).all():
                st["nonfinite"].append(f"frame {f_}")
                continue
            st["nose_x"] = float(P[:self.n_plane, 0].max())         # the plane's vertices are the first ones
            if st["nose0"] is None:
                st["nose0"] = st["nose_x"]

    def rules(self):
        """The reasons to stop the run, from the state so far (empty: none)."""
        st, lim, fired = self.st, self.limits, []
        if st["best_p"] >= RUN_STEPS:
            fired.append(f"n_pockets > {POCKETS} on {RUN_STEPS} consecutive steps (longest run {st['best_p']})")
        if st["nonfinite"]:
            fired.append(f"not finite: {st['nonfinite'][:5]}")
        if st["pen"]:
            fired.append(f"penetration report(s): {len(st['pen'])} ({st['pen'][:2]})")
        if st["speed"] > V_STOP:
            fired.append(f"|v_com| {st['speed']:.3f} m/s > {V_STOP}")
        c = st["centre"]
        if c is not None and lim is not None:
            dom = self.domain or [lim["x_end"], 2.0, 2.0]
            if c[0] > lim["centre_x"] or c[0] < cg.CENTRE_MARGIN_M or not (EDGE_M < c[1] < dom[1] - EDGE_M) or c[2] > dom[2] - EDGE_M:
                fired.append(f"the centre {np.round(c, 4).tolist()} left the air box (x from {cg.CENTRE_MARGIN_M:g} to {lim['centre_x']:.4g} m, "
                             f"y within {EDGE_M} m of a side, z above {dom[2] - EDGE_M:.4g} m)")
            if st["nose_x"] is not None and st["nose_x"] > lim["vertex_x"]:
                fired.append(f"a vertex at x = {st['nose_x']:.4f} m > {lim['vertex_x']:.4f} (the box ends at {lim['x_end']:g} m, its open "
                             f"layer {lim['layer']:g} m inside and the band's margin {lim['margin']:.4g} m more)")
            if st["centre0"] is not None and st["nose0"] is not None:
                nose_est = c[0] + (st["nose0"] - st["centre0"][0])
                if nose_est > lim["vertex_x"]:
                    fired.append(f"the nose, estimated at x = {nose_est:.4f} m (centre {c[0]:.4f} + frame 0's offset "
                                 f"{st['nose0'] - st['centre0'][0]:.4f}), is beyond the vertex limit {lim['vertex_x']:.4f} m: "
                                 f"the air refuses a sheet there")
        return fired

    def status(self):
        st = self.st
        return dict(steps=st["steps"], t=round(st["t"], 6), frame=st["frame"], pockets_last=st["pockets_last"],
                    pockets_max=st["pockets_max"], best_p=st["best_p"],
                    centre=None if st["centre"] is None else np.round(st["centre"], 4).tolist(), speed=round(st["speed"], 4),
                    speed_max=round(st["speed_max"], 4), nose_x=st["nose_x"], pen=len(st["pen"]), errors=st["errors"],
                    nonfinite=len(st["nonfinite"]))


def run_ended(run):
    p = os.path.join(run, "run.txt")
    return os.path.isfile(p) and any(ln.startswith("exit:") for ln in open(p, errors="replace"))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's directory (output/<subdir> of aero_run --output <subdir>)")
    ap.add_argument("--poll", type=float, default=30.0, help="seconds between polls (default 30)")
    ap.add_argument("--pattern", default=None,
                    help="a piece of the aero_run command line that is this run's (default: the run's directory below output/)")
    ap.add_argument("--box-x-end", type=float, default=None,
                    help="the air box's end along +x, m (default: the run's resolved config, domain_tiles[0] tiles of 1 m)")
    a = ap.parse_args(argv)
    run = a.run
    pattern = a.pattern or run.replace("\\", "/").rstrip("/").split("output/")[-1]
    os.makedirs(run, exist_ok=True)
    glog = os.path.join(run, "guard.log")

    def say(msg):
        line = f"{time.strftime('%Y-%m-%d %H:%M:%S')} {msg}"
        print(line, flush=True)
        with open(glog, "a") as f:
            f.write(line + "\n")

    guard = Guard(run, a.box_x_end)
    say(f"guard on {run} (stop pattern '{pattern}')")
    while True:
        fired = guard.poll()
        say("status " + json.dumps(guard.status()))
        if fired:
            pids = stop_process(pattern)
            reason = " | ".join(fired)
            say(f"STOP: {reason}; stopped aero_run pid(s) {pids}")
            with open(os.path.join(run, "guard_stop.txt"), "w") as f:
                f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} stopped by the guard: {reason}\nsteps {guard.st['steps']} "
                        f"t {guard.st['t']:.6f} frame {guard.st['frame']}\npids {pids}\n")
            return 3
        if run_ended(run):
            say("the run has ended")
            return 0
        time.sleep(a.poll)


if __name__ == "__main__":
    sys.exit(main())
