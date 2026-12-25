#!/usr/bin/env python
"""Binaural sound of the gunfight clips (scene.py: CLIPS) at the robot's head, and the labels.   shot_sound.py [CLIP ...]

Every shot is two sources:
  muzzle blast   a point source at the muzzle with a Friedlander pressure pulse, p(t) = (1 - t/T) exp(-t/T) (T = --blast-ms), the
                 same in every direction (a real muzzle blast is louder in front of the gun). Its level is the reference: 1 at 1 m.
  spent case     one of the simulated cases (gen_casings.py + cs_run), thrown from the gun's ejection port at the time of the shot.
                 Every landing on the floor (a jump of the case's velocity, read from the saved positions) rings the case: damped
                 sinusoids at CASE_MODES (assumed for a 9 mm brass case), scaled by the impulse. A case is some 100 dB quieter than the
                 blast; here it is raised to --case-db below it for a 5 mN s landing, as a recording with a limiter would do.
Both go to the two ears directly (spherical head: delay, shadow, 1/r) and through the room (shoebox of scene.py, --rt60).
Written: out/CLIP.wav (stereo, channel 0 = left ear) and out/labels.json: every shot's shooter, time, bearing (clockwise from
straight ahead of the robot, at its head), distance and arrival-time difference, and the answer."""
import argparse, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter
HERE = os.path.dirname(os.path.abspath(__file__)); AUDIO = os.path.dirname(HERE); sys.path[:0] = [f"{AUDIO}/basketball", f"{AUDIO}/physaudio", f"{AUDIO}/dice", HERE]
from dribble_sound import ear_filter
from dice import RUNS
import physaudio as pa
import scene as sc
CASE_MODES = [(4100.0, 28.0, 1.0), (6900.0, 45.0, 0.7), (9800.0, 70.0, 0.5), (13200.0, 110.0, 0.3)]      # Hz, decay 1/s, weight: assumed


def case_events(v_thresh=0.15):
    """Per simulated case: its floor landings (time after the shot, impulse N s, place in the shooter's frame) and its path."""
    c = json.load(open(f"{HERE}/configs/casings.json")); C = c["_casings"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]; m = np.load(C["case_mass_file"]); nv = len(m); M = m.sum()
    X = np.array([np.load(f"{RUNS}/casings/x_{k}.npy") for k in range(n + 1)]).astype(np.float64); out = []
    for i in range(C["n"]):
        com = (X[:, i * nv:(i + 1) * nv] * m[None, :, None]).sum(1) / M; com[:, 0] -= C["thrown"][i]["lane_x"]; v = np.diff(com, axis=0) / dt
        J = M * (np.diff(v, axis=0) - np.array([0, 0, -9.81]) * dt); mag = np.linalg.norm(J, axis=1); ev = []
        for k in np.nonzero((mag > M * v_thresh) & (com[2:, 2] < 0.03))[0]:
            if ev and (k + 2) * dt - ev[-1]["t"] < 0.004: ev[-1]["J"] += float(mag[k]); continue
            ev.append(dict(t=float((k + 1.5) * dt), J=float(mag[k]), p=com[k + 2].tolist()))
        out.append(dict(events=ev, com=com))
    return out, dt, C


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("clips", nargs="*"); ap.add_argument("--fs", type=int, default=48000); ap.add_argument("--rt60", type=float, default=0.8)
    ap.add_argument("--blast-ms", type=float, default=0.45); ap.add_argument("--case-db", type=float, default=-30.0); ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0)
    a = ap.parse_args(); fs = a.fs; OUT = f"{HERE}/out"; os.makedirs(OUT, exist_ok=True); st = json.load(open(f"{HERE}/stance.json")); head = np.array(st["ears"])
    room = pa.Room(fs, dims=sc.ROOM, origin=(sc.LISTENER[0] - head[0], sc.LISTENER[1] - head[1], 0.0), rt60=a.rt60, head_z=head[2]); cases, dt, C = case_events()
    tb = np.arange(int(0.012 * fs)) / fs; T = a.blast_ms / 1000; blast = (1 - tb / T) * np.exp(-tb / T)
    tc = np.arange(int(0.25 * fs)) / fs; ring = sum(w * np.exp(-d * tc) * np.sin(2 * np.pi * f * tc) for f, d, w in CASE_MODES); ring *= 10 ** (a.case_db / 20) / np.abs(ring).max() / 0.005
    ns = int(sc.DURATION * fs); res = {}

    def put(y, src, p, t0):
        vv = p - head; r = float(np.linalg.norm(vv)); u = vv / r; dl = {}; i0 = int(round(t0 * fs))
        for ci, (en, ear) in enumerate((("L", np.array([-1.0, 0, 0])), ("R", np.array([1.0, 0, 0])))):
            sg, dl[en] = ear_filter(np.concatenate([src, np.zeros(fs // 10)]), u, r, ear, fs); k1 = min(ns, i0 + len(sg))
            if k1 > i0: y[ci, i0:k1] += sg[: k1 - i0]
        rv = room.reverb(src, p - [head[0], head[1], 0], len(src) + int(1.0 * fs)); k1 = min(ns, i0 + rv.shape[1])
        if k1 > i0: y[:, i0:k1] += rv[:, : k1 - i0]
        return r, (dl["L"] - dl["R"]) * 1000

    for clip in (a.clips or list(sc.CLIPS)):
        y = np.zeros((2, ns)); shots = []
        for k, (who, t) in enumerate(sc.CLIPS[clip]):
            aim = sc.aim_of(clip, who); left = np.array([-aim[1], aim[0]]); o = np.array(sc.POS[who]); pm = np.array([*(o + aim * 0.45), sc.MUZZLE_Z]); r, itd = put(y, blast, pm, t)
            cs = cases[k % len(cases)]; lands = []
            for e in cs["events"]:
                pw = np.array([*(o + aim * e["p"][0] + left * e["p"][1]), 0.01]); put(y, ring * e["J"], pw, t + e["t"]); lands.append(dict(t=round(t + e["t"], 3), J_mNs=round(e["J"] * 1000, 2), p=[round(float(q), 2) for q in pw[:2]]))
            shots.append(dict(k=k, shooter=who, t=round(t, 3), muzzle=[round(float(q), 2) for q in pm], bearing_deg=round(sc.bearing(pm, head), 1), distance_m=round(r, 2), itd_ms_right_ear_leads=round(float(itd), 3),
                              case=k % len(cases), case_landings=lands))
        places = list(dict.fromkeys(w for w, _ in sc.CLIPS[clip])); last = sc.CLIPS[clip][-1][0]
        ans = ("the shots came from " + sc.SAY[places[0]]) if len(places) == 1 else ("two shooters: one " + sc.SAY[places[0]] + ", one " + sc.SAY[places[1]] + "; the last shot came from " + sc.SAY[last])
        res[clip] = (y, dict(file=f"{clip}.wav", front_video=f"{clip}_front.mp4", verify_video=f"{clip}_verify.mp4", shooters=places, last_shot_from=last, answer=ans, n_shots=len(shots), shots=shots))
    gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y, _ in res.values())
    for nm, (y, lab) in res.items():
        nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal(y.shape), axis=1); x = y * gain + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{OUT}/{nm}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
        print(nm, "|", lab["answer"], "|", " ".join("%s@%.2fs(az%.0f,%.1fm,ITD%+.2f)" % (s["shooter"], s["t"], s["bearing_deg"], s["distance_m"], s["itd_ms_right_ear_leads"]) for s in lab["shots"]),
              "| case landings per shot", [len(s["case_landings"]) for s in lab["shots"]])
    json.dump(dict(synthesis="Friedlander muzzle blast (%.2f ms) and simulated spent cases (assumed case modes, raised to %.0f dB below the blast), shoebox room %s m, RT60 %.1f s" % (a.blast_ms, a.case_db, list(sc.ROOM), a.rt60),
                   convention="bearing clockwise from straight ahead (+y) seen from above, measured at the robot's head (90 = right, 180 = behind, 270 = left); wav channel 0 = left ear",
                   head=st["ears"], gain=float(gain), clips=[lab for _, lab in res.values()]), open(f"{OUT}/labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
