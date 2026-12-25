#!/usr/bin/env python
"""Binaural sound of the acc_* runs at the robot's head, and the labels.   accident_sound.py [NAME ...]     needs stance.json (render_clutter.py --stance-only)

Per die: impacts from the saved positions (impulse J = m (dv - g dt) of its centre of mass, above a running median, merged over
neighbouring steps, only after its release), each a Hertz half-sine force pulse (plastic corner on wood) driving the table top as a
thin plate, the die's own finite-element modes at the contact point and its rigid-body click (physaudio.py), rendered at the impact
point for a rigid spherical head at the robot's ears (Woodworth delay + Brown & Duda head shadow, 1 / r, r / c) plus the room's
reflections; no pinna, no shadowing by the clutter.
The three dice are identical and fall the same height: only where (and when) the sound comes from tells them apart.
Written: out/NAME.wav (stereo, channel 0 = left ear), out/labels.json (order, each accident's time, place, azimuth clockwise
from straight ahead as heard from the head, arrival-time difference, the number the die shows at rest; the answer = the place of the latest one; whether any accident was inside the
narrow camera view)."""
import argparse, glob, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter
HERE = os.path.dirname(os.path.abspath(__file__)); AUDIO = os.path.dirname(HERE); sys.path[:0] = [f"{AUDIO}/basketball", f"{AUDIO}/physaudio", f"{AUDIO}/dice"]
from dribble_sound import ear_filter
from dice import RUNS, pose, top_face
_PH = {}


def phys_setup(S, M, fs, head):
    """The die's FEM modes, the table top as a plate, the room around the robot's head."""
    if not _PH:
        import physaudio as pa
        R = np.load(S["die_rest_file"]); T = S["table"]
        _PH.update(pa=pa, die=pa.Modal(pa.fem_modes(R["V"], R["T"], "plastic", tag="plastic_die4")), table=pa.Plate("wood_table", size=(T["x"][1] - T["x"][0], T["y"][1] - T["y"][0])),
                   room=pa.Room(fs, origin=(2.6 - head[0], 3.4 - head[1], 0.0), head_z=head[2]), R=0.62 * S["die_side"], V0=R["V"])
    return _PH


def one(name, a, st):
    c = json.load(open(f"{HERE}/configs/{name}.json")); S = c["_scene"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]; fs = a.fs
    m = np.load(S["die_mass_file"]); nb = len(m); M = m.sum(); head = np.array(st["ears"]); T = S["table"]
    Xall = np.array([np.load(f"{RUNS}/{name}/x_{k}.npy")[: 3 * nb] for k in range(n + 1)]).astype(np.float64)
    ns = int(round(n * dt * fs)); y = np.zeros((2, ns)); ph = phys_setup(S, M, fs, head); pa = ph["pa"]
    cam = S["cameras"]["narrow"]; cp = np.array(st["camera"]); fwd = np.array(cam["target"]) - cp; fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, fwd); th = np.tan(np.deg2rad(cam["fov_deg"]) / 2)
    def in_narrow(P):
        q = P - cp; z = q @ fwd; return bool(((z > 0.05) & (np.abs(q @ up) < z * th * 1.03) & (np.abs(q @ right) < z * th * cam["aspect"] * 1.03)).any())
    acc = []
    for bi, body in enumerate(S["bodies"]):
        key = body[4:]; E = S["events"][key]; X = Xall[:, bi * nb:(bi + 1) * nb]; com = (X * m[None, :, None]).sum(1) / M; low = X[np.arange(n + 1), X[:, :, 2].argmin(1)]
        v = np.diff(com, axis=0) / dt; J = M * (np.diff(v, axis=0) - np.array([0, 0, -9.81]) * dt)
        w = 7; pad = np.pad(J, ((w, w), (0, 0)), mode="edge"); base = np.median(np.stack([pad[i: i + len(J)] for i in range(2 * w + 1)]), axis=0)
        mag = np.linalg.norm(J - base, axis=1); rel = int(E["release_s"] / dt) + 4; ev = []
        for k in np.nonzero(mag > M * a.v_thresh)[0]:
            s = k + 2
            if s < rel: continue
            if ev and (s - ev[-1]["s_last"]) * dt <= a.merge:
                e = ev[-1]; e["J"] += float(mag[k]); e["s_last"] = s
                if mag[k] > e["Jpk"]: e["Jpk"] = float(mag[k]); e["t"] = (s - 0.5) * dt; e["p"] = low[s].tolist(); e["s"] = s
            else: ev.append(dict(t=(s - 0.5) * dt, J=float(mag[k]), Jpk=float(mag[k]), s_last=s, s=s, p=low[s].tolist()))
        itd = []
        for e in ev:
            vv = np.array(e["p"]) - head; r = float(np.linalg.norm(vv)); u = vv / r; dl = {}; i0 = int(round(e["t"] * fs))
            uv = ((e["p"][0] - T["x"][0]) / ph["table"].a, (e["p"][1] - T["y"][0]) / ph["table"].b)
            tau = pa.hertz_tau(M, a.corner_radius, "plastic", "wood", e["J"] / (M * (1 + pa.MATERIALS["plastic"]["e"]))); lead = 0.002; i0 = max(0, int(round((e["t"] - lead) * fs)))
            q, Rr = pa.to_rest_frame(ph["V0"], X[e["s"]], e["p"]); q = q - ph["V0"].mean(0)                    # the contact point on the die, in its rest frame
            src = pa.impact(e["J"], tau, lead, fs, int(1.2 * fs), [lambda w: ph["table"].H(w, uv), lambda w: ph["die"].H(w, q, Rr.T @ [0, 0, -1.0]), lambda w: pa.rigid_click(w, ph["R"], M)])
            e["contact_ms"] = round(tau * 1000, 3); rv = ph["room"].reverb(src, np.array(e["p"]) - [head[0], head[1], 0], len(src) + int(0.5 * fs)); k1 = min(ns, i0 + rv.shape[1]); y[:, i0:k1] += rv[:, : k1 - i0]
            for ci, (en, ear) in enumerate((("L", np.array([-1.0, 0, 0])), ("R", np.array([1.0, 0, 0])))):
                seg, dl[en] = ear_filter(np.concatenate([src, np.zeros(fs // 20)]), u, r, ear, fs); k1 = min(ns, i0 + len(seg)); y[ci, i0:k1] += seg[: k1 - i0]
            itd.append((dl["L"] - dl["R"]) * 1000)
        rest = com[-1]; vr = rest - head; _, Rend = pose(X[-1], ph["V0"]); i0, i1 = int(E["slide_start_s"] / dt), min(n, int((ev[-1]["t"] if ev else E["release_s"]) / dt) + 400)
        acc.append(dict(place=key, release_s=round(E["release_s"], 3), first_impact_s=round(ev[0]["t"], 3) if ev else None, n_impacts=len(ev),
                        impulse_mNs=round(sum(e["J"] for e in ev) * 1000, 1), rest_xy=[round(float(rest[0]), 3), round(float(rest[1]), 3)],
                        azimuth_deg=round(float(np.rad2deg(np.arctan2(vr[0], vr[1])) % 360), 1), distance_m=round(float(np.hypot(vr[0], vr[1])), 2), die_shows=int(top_face(Rend)),
                        itd_ms_right_ear_leads=round(float(np.mean(itd)), 3) if itd else None, contact_ms=[e.get("contact_ms") for e in ev],
                        seen_in_narrow_view=any(in_narrow(X[k]) for k in range(max(i0, int(S["t_before"] / dt)), min(n, int(S["t_after"] / dt)), 20)), on_table_at_end=bool(rest[2] > T["top"])))
    acc.sort(key=lambda q: q["release_s"])
    return y, dict(file=f"{name}.wav", video=f"{name}_front.mp4", verify_video=f"{name}_verify.mp4", order=[q["place"] for q in acc], answer_latest=acc[-1]["place"],
                   narrow_view_s=[S["t_before"], S["t_after"]], any_accident_seen_in_narrow_view=any(q["seen_in_narrow_view"] for q in acc), accidents=acc)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("names", nargs="*"); ap.add_argument("--fs", type=int, default=48000)
    ap.add_argument("--v-thresh", type=float, default=0.03); ap.add_argument("--merge", type=float, default=0.003)
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0)
    ap.add_argument("--corner-radius", type=float, default=0.004, help="radius of the die's rounded edge or corner, for the Hertz contact time (m)")
    a = ap.parse_args(); OUT = f"{HERE}/out"; os.makedirs(OUT, exist_ok=True); st = json.load(open(f"{HERE}/stance.json")); names = a.names or sorted(os.path.basename(f)[:-5] for f in glob.glob(f"{HERE}/configs/acc_*.json"))
    res = {nm: one(nm, a, st) for nm in names}; gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y, _ in res.values())
    for nm, (y, lab) in res.items():
        nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal(y.shape), axis=1); x = y * gain + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{OUT}/{nm}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
        print(nm, "| latest:", lab["answer_latest"], "|", " -> ".join("%s@%.2fs(az%.0f, ITD%+.2f ms, %d impacts, %.0f mNs)" % (q["place"], q["first_impact_s"], q["azimuth_deg"], q["itd_ms_right_ear_leads"], q["n_impacts"], q["impulse_mNs"]) for q in lab["accidents"]),
              "| seen in narrow view:", lab["any_accident_seen_in_narrow_view"])
    json.dump(dict(convention="azimuth clockwise from straight ahead (+y) seen from above, measured at the robot's head (90 = right, 270 = left); wav channel 0 = left ear", head=st["ears"], head_camera=st["camera"],
                   gain=float(gain), clips=[lab for _, lab in res.values()]), open(f"{OUT}/labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
