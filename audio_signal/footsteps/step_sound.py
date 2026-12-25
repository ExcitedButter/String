#!/usr/bin/env python
"""Binaural sound of footsteps on the floor above, at the robot's head on the ground floor, and the labels.

  step_sound.py [--dirs left right ahead] [--seeds 0 1 2]        needs stance.json (render_walk.py --stance-only)

1. forces     from the saved positions of each boot (gen_walk.py + cs_run): the floor's force on it, F(t) = m (a_com + g) from its
              release on (the solver's step is 1 ms): the heel strike, the forefoot slapping down, then the boot's own weight.
2. the floor  the upper floor is a thin timber plate (scene.FLOOR, physaudio.Plate: analytic bending modes, the wood's Rayleigh
              damping plus a support damping). The simulated force drives it at the footfall's place; its underside, the ceiling
              of the robot's room, radiates like a baffled plate: p = rho / (2 pi r) * volume acceleration. Nothing else gets
              through: the boot's own sound stays upstairs. So what arrives is the low thud of the floor, from above.
3. binaural   rigid spherical head at the robot's ears (basketball/dribble_sound.py), source at the point of the ceiling under the
              footfall, plus the room's reflections (shoebox of scene.ROOM, image sources and rays). No pinna: with this head the
              height of a source changes the arrival-time difference (a source overhead has none) but not the spectrum.
The walk of one seed is laid along each path of scene.PATHS (to the robot's left / right / straight ahead).
Written: out/steps_DIR_sSEED.wav (stereo, channel 0 = left ear) and out/labels.json: every footfall's time, place, azimuth
(clockwise from straight ahead, seen from above), elevation, distance and arrival-time difference, and the answer."""
import argparse, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter
from scipy.interpolate import CubicSpline
HERE = os.path.dirname(os.path.abspath(__file__)); AUDIO = os.path.dirname(HERE); sys.path[:0] = [f"{AUDIO}/basketball", f"{AUDIO}/physaudio", f"{AUDIO}/dice", HERE]
from dribble_sound import ear_filter
from dice import RUNS
import physaudio as pa
import scene as sc


def forces(name):
    """Per footfall: release step and the floor's vertical force on the boot at every solver step from the release on (N)."""
    c = json.load(open(f"{HERE}/configs/{name}.json")); W = c["_walk"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]; m = np.load(W["boot_mass_file"]); nb = len(m); M = m.sum()
    X = np.array([np.load(f"{RUNS}/{name}/x_{k}.npy") for k in range(n + 1)]).astype(np.float64); out = []
    for k, st in enumerate(W["steps"]):
        com = (X[:, k * nb:(k + 1) * nb] * m[None, :, None]).sum(1) / M; acc = np.zeros(n + 1); acc[1:-1] = (com[2:, 2] - 2 * com[1:-1, 2] + com[:-2, 2]) / dt ** 2
        f0 = int(round(st["release_s"] / dt)); F = M * (acc + 9.81); F[: f0 + 1] = 0.0; F[-1] = F[-2]
        dv = np.diff(com[:, 2]) / dt; out.append(dict(f0=f0, F=F, impulse=float(np.clip(F[f0: f0 + 60] - M * 9.81, 0, None).sum() * dt), peak=float(F.max()), rest=com[-1].tolist(), land_speed=float(-dv[f0 - 2])))
    return W, dt, n, out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--dirs", nargs="+", default=["left", "right", "ahead"]); ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--fs", type=int, default=48000); ap.add_argument("--rt60", type=float, default=0.7); ap.add_argument("--fmax", type=float, default=4000.0)
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0)
    a = ap.parse_args(); fs = a.fs; OUT = f"{HERE}/out"; os.makedirs(OUT, exist_ok=True); st = json.load(open(f"{HERE}/stance.json")); head = np.array(st["ears"])
    pa.SURFACES["timber_floor"] = sc.FLOOR; plate = pa.Plate("timber_floor", fmax=a.fmax)
    room = pa.Room(fs, dims=sc.ROOM, origin=(sc.LISTENER[0] - head[0], sc.LISTENER[1] - head[1], 0.0), rt60=a.rt60, head_z=head[2]); res = {}
    for seed in a.seeds:
        W, dt, n, FF = forces(f"walk_s{seed}"); T = n * dt; ns = int(round(T * fs)); ts = np.arange(ns) / fs; t_sim = np.arange(n + 1) * dt
        for d in a.dirs:
            start, hdg = sc.path(d, seed); y = np.zeros((2, ns)); steps = []
            for k, (stp, f) in enumerate(zip(W["steps"], FF)):
                i0 = max(0, int((stp["release_s"] - 0.01) * fs)); i1 = min(ns, i0 + int(1.2 * fs)); seg = np.maximum(CubicSpline(t_sim, f["F"])(ts[i0:i1]), 0.0)
                fade = int(0.3 * fs); seg[-fade:] *= 0.5 + 0.5 * np.cos(np.pi * np.arange(fade) / fade)                    # the boot's standing weight is let go slowly at the end of the window
                p = sc.to_world(np.array([f["rest"][0], f["rest"][1], 0.0]), start, hdg, z=sc.CEIL)                      # the point of the ceiling under the footfall
                src = pa.drive(seg, fs, [lambda w: plate.H(w, ((p[0] % plate.a) / plate.a, (p[1] % plate.b) / plate.b))])
                vv = p - head; r = float(np.linalg.norm(vv)); u = vv / r; dl = {}
                for ci, (en, ear) in enumerate((("L", np.array([-1.0, 0, 0])), ("R", np.array([1.0, 0, 0])))):
                    sg, dl[en] = ear_filter(np.concatenate([src, np.zeros(fs // 20)]), u, r, ear, fs); k1 = min(ns, i0 + len(sg)); y[ci, i0:k1] += sg[: k1 - i0]
                rv = room.reverb(src, p - [head[0], head[1], 0], len(src) + int(0.6 * fs), on_floor=True); k1 = min(ns, i0 + rv.shape[1]); y[:, i0:k1] += rv[:, : k1 - i0]
                steps.append(dict(k=k, foot=stp["foot"], t=round(stp["release_s"], 3), p=[round(float(q), 2) for q in p], azimuth_deg=round(float(np.rad2deg(np.arctan2(vv[0], vv[1])) % 360), 1),
                                  elevation_deg=round(float(np.rad2deg(np.arcsin(vv[2] / r))), 1), distance_m=round(r, 2), itd_ms_right_ear_leads=round(float((dl["L"] - dl["R"]) * 1000), 3),
                                  impulse_Ns=round(f["impulse"], 3), peak_force_N=round(f["peak"], 1), landing_speed_mps=round(f["land_speed"], 2)))
            name = f"steps_{d}_s{seed}"; itd = [s_["itd_ms_right_ear_leads"] for s_ in steps]
            res[name] = (y, dict(file=f"{name}.wav", front_video=f"{name}_front.mp4", verify_video=f"{name}_verify.mp4", condition=d, seed=seed, walk=f"walk_s{seed}", answer=sc.PATHS[d]["answer"],
                                 floor="upstairs", path_start_xy=[round(float(q), 2) for q in start], heading_deg=round(float(np.rad2deg(hdg)) % 360, 1), cadence_hz=W["cadence_hz"], step_m=W["step_m"],
                                 itd_ms_first_last=[itd[0], itd[-1]], n_footfalls=len(steps), footfalls=steps))
    gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y, _ in res.values())
    for nm, (y, lab) in res.items():
        nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal(y.shape), axis=1); x = y * gain + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{OUT}/{nm}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
        print(nm, "|", lab["answer"], "| ITD first %+.2f last %+.2f ms | az" % tuple(lab["itd_ms_first_last"]), " ".join("%.0f" % s_["azimuth_deg"] for s_ in lab["footfalls"]),
              "| el", " ".join("%.0f" % s_["elevation_deg"] for s_ in lab["footfalls"]), "| J", " ".join("%.1f" % s_["impulse_Ns"] for s_ in lab["footfalls"]))
    json.dump(dict(synthesis="simulated footfall forces on a timber plate floor radiating from the ceiling (physaudio.Plate), shoebox room %s m, RT60 %.1f s" % (list(sc.ROOM), a.rt60),
                   convention="azimuth clockwise from straight ahead (+y) seen from above, measured at the robot's head (90 = right, 270 = left); elevation above the ears' plane; wav channel 0 = left ear",
                   head=st["ears"], ceiling_z=sc.CEIL, floor_plate=sc.FLOOR, gain=float(gain), clips=[lab for _, lab in res.values()]), open(f"{OUT}/labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
