#!/usr/bin/env python
"""Binaural sound of the drop_* runs at the robot's head, and the labels.

  drop_sound.py [NAME ...]        (default: every configs/drop_*_s*.json)

1. impacts    from the saved positions: the impulse on the ball in a solver step, J = m (dv - g dt) with v the velocity of its
              mass-weighted centre; a step is an impact when |J - running median| > m * --v-thresh; neighbouring steps are merged.
              The surface is the floor (lowest vertex at z = 0) or the ramp (a vertex on the ramp's plane).
2. source     each impact is a half-sine force pulse (--tau) of that impulse driving a modal bank of the surface it lands on
              (floor: heavier, lower; ramp: a lighter board, higher) plus the rubber ball's own short thud. Mode frequencies,
              dampings and mix are assumed values, not measurements.
3. binaural   rigid spherical head at the robot's head (basketball/dribble_sound.py: Woodworth delay + Brown & Duda head shadow,
              1 / r, r / c), source at each impact point. No pinna, no room, no shadowing by the table.
Written: out/NAME.wav (stereo, channel 0 = left ear) and out/labels.json: where the ball went (azimuth clockwise from straight
ahead, distance from the robot's base), every impact's position and arrival-time difference, and whether the ball is ever inside
the head camera's picture after it has dropped behind the table."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, glob, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = (_sw.FEM)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "basketball"))
from String_World_Solver.Audio.binaural import ear_filter, resonator
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "physaudio"))
_PH = {}


def phys_setup(d, fs):
    """--phys: the ball's FEM modes, the floor and ramp as plates, the room (physaudio.py)."""
    if not _PH:
        from String_World_Solver.Audio import physaudio as pa
        p, t = pa.sphere_mesh(d["radius"])
        _PH.update(pa=pa, ball=pa.Modal(pa.fem_modes(p, t, "rubber", tag="rubber_ball")), floor=pa.Plate("hardwood_floor"), ramp=pa.Plate("board"),
                   room=pa.Room(fs, head_z=d["head"][2]))
    return _PH

BANKS = {"floor": dict(f=[110, 175, 260, 390, 540, 760, 1050, 1500], zeta=0.06), "ramp": dict(f=[210, 330, 470, 650, 900, 1250, 1750, 2400], zeta=0.035),
         "ball": dict(f=[700, 1100, 1700], zeta=0.08)}
ANSWER = {"left": "it bounced away to the robot's left, on its side of the table", "right": "it bounced away to the robot's right, on its side of the table",
          "under": "it bounced forward, under the table"}


def template(kind, tau, fs, n):
    npulse = max(2, int(round(tau * fs))); x = np.zeros(n); x[:npulse] = np.sin(np.pi * (np.arange(npulse) + 0.5) / npulse); x[:npulse] /= x[:npulse].sum() / fs
    b = BANKS[kind]; return sum(resonator(x, f, b["zeta"], fs) * (2 * np.pi * f) / (1 + i * 0.35) for i, f in enumerate(b["f"]))


def one(name, a):
    c = _sw.load_json(f"{HERE}/configs/{name}.json"); d = c["_drop"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]; fs = a.fs
    m = np.load(d["ball_mass_file"]); nb = len(m); M = m.sum(); T = d["table"]
    X = np.array([np.load(f"{_sw.FEM_OUTPUT}/{name}/x_{k}.npy")[:nb] for k in range(n + 1)]).astype(np.float64)
    com = (X * m[None, :, None]).sum(1) / M; zmin = X[:, :, 2].min(1)
    pl = d["ramp_plane"]; dramp = ((X - np.array(pl["point"])) @ np.array(pl["normal"])).min(1)
    v = np.diff(com, axis=0) / dt; J = M * (np.diff(v, axis=0) - np.array([0, 0, -9.81]) * dt)                         # J[k]: step k+2
    w = 15; pad = np.pad(J, ((w, w), (0, 0)), mode="edge"); base = np.median(np.stack([pad[i: i + len(J)] for i in range(2 * w + 1)]), axis=0)
    mag = np.linalg.norm(J - base, axis=1); rel = int(d["release_s"] / dt) + 8; ev = []
    for k in np.nonzero(mag > M * a.v_thresh)[0]:
        s = k + 2
        if s < rel: continue
        kind = "ramp" if dramp[s] < 0.004 and dramp[s] <= zmin[s] else ("floor" if zmin[s] < 0.004 else None)
        if kind is None: continue
        p = [float(com[s, 0]), float(com[s, 1]), float(com[s, 2] - d["radius"])]
        if ev and ev[-1]["kind"] == kind and (s - ev[-1]["s_last"]) * dt <= a.merge:
            e = ev[-1]; e["J"] += float(mag[k]); e["s_last"] = s
            if mag[k] > e["Jpk"]: e["Jpk"] = float(mag[k]); e["t"] = (s - 0.5) * dt; e["p"] = p
        else: ev.append(dict(t=(s - 0.5) * dt, kind=kind, J=float(mag[k]), Jpk=float(mag[k]), s_last=s, p=p))
    ev = [e for e in ev if e["J"] > M * a.v_min]                                                                       # drop the rolling chatter
    ns = int(round(n * dt * fs)); y = np.zeros((2, ns)); head = np.array(d["head"]); nt = int(0.6 * fs)
    tpl = {k: template(k, a.tau, fs, nt) for k in BANKS}; ref = np.abs(tpl["floor"]).max()
    for k in tpl: tpl[k] *= ref / np.abs(tpl[k]).max()
    for e in ev:
        if a.phys:
            ph = phys_setup(d, fs); pa = ph["pa"]; plate = ph[e["kind"]]; R = d["radius"]
            tau = pa.hertz_tau(M, R, "rubber", "wood", e["J"] / (M * (1 + pa.MATERIALS["rubber"]["e"])))
            if e["kind"] == "floor": uv = ((e["p"][0] % plate.a) / plate.a, (e["p"][1] % plate.b) / plate.b)
            else:
                q = np.array(e["p"]) - np.array(d["ramp_centre"]); rd = np.array(d["ramp_dir"]); uv = (0.5 + q @ rd / plate.a, 0.5 + (q[0] * rd[1] - q[1] * rd[0]) / plate.b)
            lead = 0.002; src = pa.impact(e["J"], tau, lead, fs, int(1.2 * fs), [lambda w: plate.H(w, uv), lambda w: ph["ball"].H(w, [0, 0, -R], [0, 0, -1.0]), lambda w: pa.rigid_click(w, R, M)])
            e["contact_ms"] = round(tau * 1000, 3); i0 = max(0, int(round((e["t"] - lead) * fs)))
            rv = ph["room"].reverb(src, e["p"], len(src) + int(0.5 * fs), on_floor=True); k1 = min(ns, i0 + rv.shape[1]); y[:, i0:k1] += rv[:, : k1 - i0]
        else: src = e["J"] * (tpl[e["kind"]] + a.w_ball * tpl["ball"])
        vv = np.array(e["p"]) - head; r = float(np.linalg.norm(vv)); u = vv / r; dl = {}
        if not a.phys: i0 = int(round(e["t"] * fs))
        for ci, (en, ear) in enumerate((("L", np.array([-1.0, 0, 0])), ("R", np.array([1.0, 0, 0])))):
            seg, dl[en] = ear_filter(np.concatenate([src, np.zeros(fs // 20)]), u, r, ear, fs); k1 = min(ns, i0 + len(seg)); y[ci, i0:k1] += seg[: k1 - i0]
        e["azimuth_deg"] = round(float(np.rad2deg(np.arctan2(vv[0], vv[1])) % 360), 1); e["distance_m"] = round(float(np.hypot(e["p"][0], e["p"][1])), 3)
        e["itd_ms_right_ear_leads"] = round(float((dl["L"] - dl["R"]) * 1000), 3); e["t"] = round(e["t"], 4); e["impulse_mNs"] = round(e.pop("J") * 1000, 2)
        e["p"] = [round(q, 3) for q in e["p"]]; del e["s_last"], e["Jpk"]
    # is the ball inside the head camera's picture (in the view cone and not behind the table top)?
    cam = d["camera"]; cp = np.array(cam["pos"]); fwd = np.array(cam["target"]) - cp; fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, fwd); th = np.tan(np.deg2rad(cam["fov_deg"]) / 2)
    def seen(P):
        q = P - cp; z = q @ fwd; inside = (z > 0.05) & (np.abs(q @ up) < z * th * 1.03) & (np.abs(q @ right) < z * th * cam["aspect"] * 1.03)
        kk = (cp[2] - T["top"]) / np.maximum(cp[2] - P[:, 2], 1e-9); hit = cp[None, :2] + (P[:, :2] - cp[None, :2]) * kk[:, None]
        behind = (P[:, 2] < T["top"] - 0.02) & (hit[:, 0] > T["x"][0]) & (hit[:, 0] < T["x"][1]) & (hit[:, 1] > T["y"][0]) & (hit[:, 1] < T["y"][1])
        sy = T["y"][0] / np.maximum(P[:, 1], 1e-9); za = cp[2] + (P[:, 2] - cp[2]) * sy; xa = P[:, 0] * sy          # where the sight line crosses the table's front panel
        behind |= (P[:, 1] > T["y"][0]) & (za > T.get("apron_bottom", T["top"])) & (za < T["top"]) & (xa > T["x"][0]) & (xa < T["x"][1])
        return bool((inside & ~behind).any())
    vis = np.array([seen(X[k]) for k in range(0, n + 1, 8)]); tv = np.arange(0, n + 1, 8) * dt
    first_hit = ev[0]["t"] if ev else None; last_seen = float(tv[vis].max()) if vis.any() else None
    end = com[-1]
    lab = dict(file=f"{name}.wav", front_video=f"{name}_front.mp4", verify_video=f"{name}_verify.mp4", condition=d["dir"], answer=ANSWER[d["dir"]],
               release_s=round(d["release_s"], 3), ball_last_in_camera_view_s=last_seen, first_impact_s=first_hit,
               hidden_from_first_impact_on=bool(first_hit is not None and (last_seen is None or last_seen < first_hit)),
               n_impacts=len(ev), end_xy=[round(float(end[0]), 2), round(float(end[1]), 2)], end_azimuth_deg=round(float(np.rad2deg(np.arctan2(end[0], end[1])) % 360), 1),
               end_distance_m=round(float(np.hypot(end[0], end[1])), 2), still_moving_at_end=bool(np.linalg.norm(com[-1] - com[-41]) / (40 * dt) > 0.05), impacts=ev)
    return y, lab


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("names", nargs="*"); ap.add_argument("--fs", type=int, default=48000)
    ap.add_argument("--tau", type=float, default=1.5e-3, help="contact time of the rubber ball (s)"); ap.add_argument("--v-thresh", type=float, default=0.02)
    ap.add_argument("--v-min", type=float, default=0.15, help="impacts with a smaller velocity jump are not sounded (m/s)"); ap.add_argument("--merge", type=float, default=0.006)
    ap.add_argument("--w-ball", type=float, default=0.8); ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0)
    ap.add_argument("--phys", action="store_true", help="physically based source and room (physaudio.py); writes to out_phys/")
    a = ap.parse_args(); OUT = f"{_sw.task_output(HERE, 'out_phys')}" if a.phys else f"{_sw.task_output(HERE, 'out')}"; os.makedirs(OUT, exist_ok=True)
    names = a.names or sorted(os.path.basename(f)[:-5] for f in glob.glob(f"{HERE}/configs/drop_*_s*.json"))
    res = {nm: one(nm, a) for nm in names}; gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y, _ in res.values())   # one gain for the set
    for nm, (y, lab) in res.items():
        nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal(y.shape), axis=1); x = y * gain + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{OUT}/{nm}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
        print(nm, "| last seen %.2f s, first impact %.2f s, hidden after: %s" % (lab["ball_last_in_camera_view_s"] or -1, lab["first_impact_s"] or -1, lab["hidden_from_first_impact_on"]),
              "| impacts:", " ".join("%s@%.2fs(az%.0f,%.2fm,ITD%+.2f)" % (e["kind"][0], e["t"], e["azimuth_deg"], e["distance_m"], e["itd_ms_right_ear_leads"]) for e in lab["impacts"]),
              "| end az %.0f, %.2f m" % (lab["end_azimuth_deg"], lab["end_distance_m"]))
    json.dump(dict(synthesis="physaudio: FEM modes, Rayleigh damping, Hertz contact, plate floors, shoebox room" if a.phys else "assumed modal banks, free field", convention="robot at the origin facing +y; azimuth clockwise from straight ahead seen from above (90 = right, 270 = left); wav channel 0 = left ear",
                   gain=float(gain), clips=[lab for _, lab in res.values()]), open(f"{OUT}/labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
