#!/usr/bin/env python
"""Binaural sound of the drop_* runs at the robot's head, and the labels.

  drop_sound.py [NAME ...]        (default: every configs/drop_*_s*.json)        needs stance.json (render_scene.py --stance-only)

1. impacts    from the saved positions: the impulse on the die in a solver step, J = m (dv - g dt) with v the velocity of its
              mass-weighted centre; a step is an impact when |J - running median| > m * --v-thresh; neighbouring steps are merged.
              The contact point is the die's lowest vertex; the surface is the floor (z = 0) or the board (its plane).
2. source     physaudio.py: each impact is a Hertz half-sine force pulse of that impulse (contact time from the die's mass, the radius
              of its rounded edge, plastic on wood and the impact speed) driving the surface as a thin plate (hardwood floor; the
              board), the die's own finite-element modes (6 cm of solid plastic, real stiffness) at the contact point, and the die's
              rigid-body click.
3. binaural   rigid spherical head at the robot's ears (basketball/dribble_sound.py: Woodworth delay + Brown & Duda head shadow,
              1 / r, r / c), source at each impact point, plus the room's reflections (shoebox, image sources and rays). No pinna,
              no shadowing by the table or by the robot's own body.
Written: out/NAME.wav (stereo, channel 0 = left ear) and out/labels.json: where the die went (azimuth clockwise from straight
ahead as heard from the head, distance from the head on the floor plan), every impact's position and arrival-time difference, the
number the die shows at the end, and whether the die is ever inside the head camera's picture after it has dropped."""
import argparse, glob, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter
HERE = os.path.dirname(os.path.abspath(__file__)); AUDIO = os.path.dirname(HERE); sys.path[:0] = [f"{AUDIO}/basketball", f"{AUDIO}/physaudio", f"{AUDIO}/dice"]
from dribble_sound import ear_filter
from dice import RUNS, pose, top_face
import physaudio as pa
_PH = {}
ANSWER = {"left": "it tumbled away to the robot's left, on its side of the table", "right": "it tumbled away to the robot's right, on its side of the table",
          "under": "it tumbled forward, under the table"}


def phys(d, fs, head):
    if not _PH:
        R = np.load(d["die_rest_file"]); _PH.update(die=pa.Modal(pa.fem_modes(R["V"], R["T"], "plastic", tag="plastic_die6")), floor=pa.Plate("hardwood_floor"), ramp=pa.Plate("board"),
                                                   room=pa.Room(fs, origin=(2.6 - head[0], 3.4 - head[1], 0.0), head_z=head[2]), V0=R["V"])
    return _PH


def one(name, a, st):
    c = json.load(open(f"{HERE}/configs/{name}.json")); d = c["_drop"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]; fs = a.fs
    m = np.load(d["die_mass_file"]); nb = len(m); M = m.sum(); T = d["table"]; head = np.array(st["ears"]); ph = phys(d, fs, head)
    X = np.array([np.load(f"{RUNS}/{name}/x_{k}.npy")[:nb] for k in range(n + 1)]).astype(np.float64)
    com = (X * m[None, :, None]).sum(1) / M; zmin = X[:, :, 2].min(1); low = X[np.arange(n + 1), X[:, :, 2].argmin(1)]
    pl = d["ramp_plane"]; pr = ((X - np.array(pl["point"])) @ np.array(pl["normal"])); dramp = pr.min(1); lowr = X[np.arange(n + 1), pr.argmin(1)]
    v = np.diff(com, axis=0) / dt; J = M * (np.diff(v, axis=0) - np.array([0, 0, -9.81]) * dt)                         # J[k]: step k+2
    w = 15; pad = np.pad(J, ((w, w), (0, 0)), mode="edge"); base = np.median(np.stack([pad[i: i + len(J)] for i in range(2 * w + 1)]), axis=0)
    mag = np.linalg.norm(J - base, axis=1); rel = int(d["release_s"] / dt) + 8; ev = []
    for k in np.nonzero(mag > M * a.v_thresh)[0]:
        s = k + 2
        if s < rel: continue
        kind = "ramp" if dramp[s] < 0.004 and dramp[s] <= zmin[s] else ("floor" if zmin[s] < 0.004 else None)
        if kind is None: continue
        p = (lowr[s] if kind == "ramp" else low[s]).tolist()
        if ev and ev[-1]["kind"] == kind and (s - ev[-1]["s_last"]) * dt <= a.merge:
            e = ev[-1]; e["J"] += float(mag[k]); e["s_last"] = s
            if mag[k] > e["Jpk"]: e["Jpk"] = float(mag[k]); e["t"] = (s - 0.5) * dt; e["p"] = p; e["s"] = s
        else: ev.append(dict(t=(s - 0.5) * dt, kind=kind, J=float(mag[k]), Jpk=float(mag[k]), s_last=s, s=s, p=p))
    ev = [e for e in ev if e["J"] > M * a.v_min]                                                                       # drop the rolling chatter
    ns = int(round(n * dt * fs)); y = np.zeros((2, ns))
    for e in ev:
        plate = ph[e["kind"]]; q, Rr = pa.to_rest_frame(ph["V0"], X[e["s"]], e["p"]); q = q - ph["V0"].mean(0)                     # the contact point on the die, in its rest frame
        nrm = Rr.T @ (np.array(pl["normal"]) if e["kind"] == "ramp" else np.array([0, 0, 1.0]))
        tau = pa.hertz_tau(M, a.edge_radius, "plastic", "wood", e["J"] / (M * (1 + pa.MATERIALS["plastic"]["e"])))
        if e["kind"] == "floor": uv = ((e["p"][0] % plate.a) / plate.a, (e["p"][1] % plate.b) / plate.b)
        else:
            g = np.array(e["p"]) - np.array(d["ramp_centre"]); rd = np.array(d["ramp_dir"]); uv = (0.5 + g @ rd / plate.a, 0.5 + (g[0] * rd[1] - g[1] * rd[0]) / plate.b)
        lead = 0.002; src = pa.impact(e["J"], tau, lead, fs, int(1.2 * fs), [lambda w_: plate.H(w_, uv), lambda w_: ph["die"].H(w_, q, -nrm), lambda w_: pa.rigid_click(w_, 0.62 * d["side"], M)])
        e["contact_ms"] = round(tau * 1000, 3); i0 = max(0, int(round((e["t"] - lead) * fs)))
        rv = ph["room"].reverb(src, np.array(e["p"]) - [head[0], head[1], 0], len(src) + int(0.5 * fs), on_floor=True); k1 = min(ns, i0 + rv.shape[1]); y[:, i0:k1] += rv[:, : k1 - i0]
        vv = np.array(e["p"]) - head; r = float(np.linalg.norm(vv)); u = vv / r; dl = {}
        for ci, (en, ear) in enumerate((("L", np.array([-1.0, 0, 0])), ("R", np.array([1.0, 0, 0])))):
            seg, dl[en] = ear_filter(np.concatenate([src, np.zeros(fs // 20)]), u, r, ear, fs); k1 = min(ns, i0 + len(seg)); y[ci, i0:k1] += seg[: k1 - i0]
        e["azimuth_deg"] = round(float(np.rad2deg(np.arctan2(vv[0], vv[1])) % 360), 1); e["distance_m"] = round(float(np.hypot(vv[0], vv[1])), 3)
        e["itd_ms_right_ear_leads"] = round(float((dl["L"] - dl["R"]) * 1000), 3); e["t"] = round(e["t"], 4); e["impulse_mNs"] = round(e.pop("J") * 1000, 2)
        e["p"] = [round(q_, 3) for q_ in e["p"]]; del e["s_last"], e["Jpk"], e["s"]
    # is the die inside the head camera's picture (in the view cone and not behind the table top or its front panel)?
    cam = d["camera"]; cp = np.array(st["camera"]); fwd = np.array(cam["target"]) - cp; fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, fwd); th = np.tan(np.deg2rad(cam["fov_deg"]) / 2)
    def seen(P):
        q = P - cp; z = q @ fwd; inside = (z > 0.05) & (np.abs(q @ up) < z * th * 1.03) & (np.abs(q @ right) < z * th * cam["aspect"] * 1.03)
        kk = (cp[2] - T["top"]) / np.maximum(cp[2] - P[:, 2], 1e-9); hit = cp[None, :2] + (P[:, :2] - cp[None, :2]) * kk[:, None]
        behind = (P[:, 2] < T["top"] - 0.02) & (hit[:, 0] > T["x"][0]) & (hit[:, 0] < T["x"][1]) & (hit[:, 1] > T["y"][0]) & (hit[:, 1] < T["y"][1])
        sy = (T["y"][0] - cp[1]) / np.maximum(P[:, 1] - cp[1], 1e-9); za = cp[2] + (P[:, 2] - cp[2]) * sy; xa = cp[0] + (P[:, 0] - cp[0]) * sy     # where the sight line crosses the table's front panel
        behind |= (P[:, 1] > T["y"][0]) & (za > T.get("apron_bottom", T["top"])) & (za < T["top"]) & (xa > T["x"][0]) & (xa < T["x"][1])
        return bool((inside & ~behind).any())
    vis = np.array([seen(X[k]) for k in range(0, n + 1, 8)]); tv = np.arange(0, n + 1, 8) * dt
    first_hit = ev[0]["t"] if ev else None; last_seen = float(tv[vis].max()) if vis.any() else None
    end = com[-1]; ve = end - head; _, Rend = pose(X[-1], ph["V0"]); feet = np.array(d["robot"])
    lab = dict(file=f"{name}.wav", front_video=f"{name}_front.mp4", verify_video=f"{name}_verify.mp4", condition=d["dir"], answer=ANSWER[d["dir"]],
               release_s=round(d["release_s"], 3), die_last_in_camera_view_s=last_seen, first_impact_s=first_hit,
               hidden_from_first_impact_on=bool(first_hit is not None and (last_seen is None or last_seen < first_hit)),
               n_impacts=len(ev), end_xy=[round(float(end[0]), 2), round(float(end[1]), 2)], end_azimuth_deg=round(float(np.rad2deg(np.arctan2(ve[0], ve[1])) % 360), 1),
               end_distance_m=round(float(np.hypot(ve[0], ve[1])), 2), die_shows=int(top_face(Rend)), still_moving_at_end=bool(np.linalg.norm(com[-1] - com[-41]) / (40 * dt) > 0.05),
               closest_to_robot_feet_m=round(float(np.linalg.norm((com[rel:, :2] - feet[None, :2]) * [1, 1], axis=1).min()), 3), impacts=ev)
    return y, lab


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("names", nargs="*"); ap.add_argument("--fs", type=int, default=48000)
    ap.add_argument("--v-thresh", type=float, default=0.02); ap.add_argument("--v-min", type=float, default=0.15, help="impacts with a smaller velocity jump are not sounded (m/s)")
    ap.add_argument("--merge", type=float, default=0.006); ap.add_argument("--edge-radius", type=float, default=0.006, help="radius of the die's rounded edge, for the Hertz contact time (m)")
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0)
    a = ap.parse_args(); OUT = f"{HERE}/out"; os.makedirs(OUT, exist_ok=True); st = json.load(open(f"{HERE}/stance.json"))
    names = a.names or sorted(os.path.basename(f)[:-5] for f in glob.glob(f"{HERE}/configs/drop_*_s*.json"))
    res = {nm: one(nm, a, st) for nm in names}; gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y, _ in res.values())   # one gain for the set
    for nm, (y, lab) in res.items():
        nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal(y.shape), axis=1); x = y * gain + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{OUT}/{nm}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
        print(nm, "| last seen %.2f s, first impact %.2f s, hidden after: %s" % (lab["die_last_in_camera_view_s"] or -1, lab["first_impact_s"] or -1, lab["hidden_from_first_impact_on"]),
              "| impacts:", " ".join("%s@%.2fs(az%.0f,%.2fm,ITD%+.2f)" % (e["kind"][0], e["t"], e["azimuth_deg"], e["distance_m"], e["itd_ms_right_ear_leads"]) for e in lab["impacts"]),
              "| end az %.0f, %.2f m, shows %d, feet %.2f m" % (lab["end_azimuth_deg"], lab["end_distance_m"], lab["die_shows"], lab["closest_to_robot_feet_m"]))
    json.dump(dict(synthesis="physaudio: FEM modes of the die, Rayleigh damping, Hertz contact, plate floor and board, shoebox room",
                   convention="azimuth clockwise from straight ahead (+y) seen from above, measured at the robot's head (90 = right, 270 = left); wav channel 0 = left ear",
                   head=st["ears"], head_camera=st["camera"], gain=float(gain), clips=[lab for _, lab in res.values()]), open(f"{OUT}/labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
