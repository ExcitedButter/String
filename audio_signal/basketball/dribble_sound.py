#!/usr/bin/env python
"""Binaural sound of a simulated dribble (shoot.py run) for a listener with the ball behind them.

  dribble_sound.py NAME --azimuths 90 120 150 180 210 240 270 [--distance 3] --out-prefix out/bb

1. forces       from the saved positions: F(t) = m (a_com - g), the ball's mass-weighted centre of mass differentiated twice
                (solver step 0.5 ms, so the 15 ms floor contact is resolved). A step with the ball's lowest vertex on the floor
                is a floor force, otherwise a hand force. Resampled to 48 kHz.
2. source       a point source at the contact (pressure at 1 m, arbitrary units; the set is normalised with one common gain):
                  floor   the floor's damped low modes (--floor-modes Hz) driven by the floor force: the thump
                  ball    the air cavity's modes (rigid sphere of the ball's radius: k a = 2.082, 3.342, 4.493, 5.940 -> 947,
                          1520, 2044, 2702 Hz for a = 0.12 m) driven by dF/dt of both forces: the ring
                  slap    a short noise burst at each contact onset, scaled by the force's peak rate: skin on floor / on palm
                The mode frequencies of the cavity follow from the radius; the floor modes, dampings and the three mix weights
                are assumptions (no measured ball or floor behind them).
3. binaural     rigid spherical head (radius 8.75 cm, ears at +-90 deg): Woodworth arrival-time difference and Brown & Duda's
                (1998) one-pole/one-zero head-shadow filter per ear, 1 / r spreading, travel time r / c. The source position is
                the simulated ball's (rotated about the listener to each requested azimuth: a dribble on the spot is the same
                physics at any bearing). No pinna, no room: front and back mirror images sound identical, by construction.
Azimuth: degrees clockwise from straight ahead seen from above (90 right, 180 behind, 270 left).
Written per azimuth: PREFIX_azNNN.wav (stereo L/R, 48 kHz); PREFIX_labels.json with the truth and the measured cues."""
import argparse, json, os, wave
import numpy as np
from scipy.signal import lfilter, butter
from scipy.interpolate import CubicSpline

HERE = os.path.dirname(os.path.abspath(__file__)); FEM = "/home/ubuntu/String_World/String_World_Solver/FEM"
C_AIR, HEAD_A = 343.0, 0.0875
PH = {}


def resonator(x, f, zeta, fs):
    w0 = 2 * np.pi * f; wd = w0 * np.sqrt(1 - zeta ** 2); T = 1 / fs; ex = np.exp(-zeta * w0 * T)
    return lfilter([0, T * ex * np.sin(wd * T) / wd], [1, -2 * ex * np.cos(wd * T), ex * ex], x)


def load(name):
    c = json.load(open(f"{HERE}/configs/{name}.json")); d = c["_dribble"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]
    m = np.load(d["ball_mass_file"]); nb = len(m)
    X = np.array([np.load(f"{FEM}/output/output/{name}/x_{k}.npy")[:nb] for k in range(n + 1)]).astype(np.float64)
    com = (X * m[None, :, None]).sum(1) / m.sum(); zmin = X[:, :, 2].min(1)
    acc = np.zeros_like(com); acc[1:-1] = (com[2:] - 2 * com[1:-1] + com[:-2]) / dt ** 2
    F = d["mass"] * (acc[:, 2] + 9.81); F[:2] = 0; F[-2:] = 0                 # vertical contact force on the ball (+ up = floor, - down = hand)
    on_floor = zmin < 0.004
    Ff = np.where(on_floor, np.maximum(F, 0), 0.0); Fh = np.where(~on_floor, np.maximum(-F, 0), 0.0)
    return d, dt, com, Ff, Fh


def source(d, dt, Ff, Fh, a, fs):
    n = len(Ff); t = np.arange(n) * dt; ns = int(round(t[-1] * fs)); ts = np.arange(ns) / fs
    ff = np.maximum(CubicSpline(t, Ff)(ts), 0); fh = np.maximum(CubicSpline(t, Fh)(ts), 0)
    rng = np.random.default_rng(a.seed)
    fc = np.array([2.0816, 3.3421, 4.4934, 5.9404]) * C_AIR / (2 * np.pi * d["radius"])       # cavity modes
    def part(f, floor):
        df = np.gradient(f, 1 / fs)
        if floor and a.phys: thump = PH["pa"].drive(f, fs, [lambda w: PH["floor"].H(w, (0.37, 0.41))])       # hardwood plate driven by the simulated force
        else: thump = sum(resonator(f, fm, a.floor_zeta, fs) * (2 * np.pi * fm) ** 2 for fm in a.floor_modes) / len(a.floor_modes) if floor else 0 * f
        ring = sum(resonator(df, fq, a.cavity_zeta, fs) * (2 * np.pi * fq) / (i + 1) for i, fq in enumerate(fc))
        onset = np.maximum(df, 0)                                              # the loading edge of each contact
        bb, ab = butter(2, [800 / (fs / 2), (6000 if floor else 2500) / (fs / 2)], btype="band")
        slap = lfilter(bb, ab, rng.standard_normal(ns) * onset)
        return thump, ring, slap
    tf, rf, sf = part(ff, True); th, rh, sh = part(fh, False)
    ref = np.abs(tf).max()                                                     # everything relative to the floor thump
    norm = lambda x: x / max(np.abs(x).max(), 1e-12) * ref
    scale_h = fh.max() / max(ff.max(), 1e-9)                                    # the hand's force is a fraction of the floor's
    s_floor = tf + a.w_ring * norm(rf) + a.w_slap * norm(sf)
    s_hand = scale_h * (a.w_ring * norm(rh) + a.w_slap * norm(sh)) if fh.max() > 0 else 0 * ff
    return ts, s_floor, s_hand, dict(peak_floor_force_N=float(ff.max()), peak_hand_force_N=float(fh.max()), cavity_modes_hz=[float(x) for x in fc])


def ear_filter(x, direction, r, ear, fs):
    """x at 1 m -> the ear's signal: spherical-head delay and shadow (Brown & Duda), 1/r, r/c."""
    th = np.arccos(np.clip(np.dot(direction, ear), -1, 1))
    delay = r / C_AIR + (-HEAD_A / C_AIR * np.cos(th) if th < np.pi / 2 else HEAD_A / C_AIR * (th - np.pi / 2))
    amin, thmin = 0.1, np.deg2rad(150.0); alpha = (1 + amin / 2) + (1 - amin / 2) * np.cos(th / thmin * np.pi)
    n = len(x); nfft = 1 << int(np.ceil(np.log2(n + fs // 4))); w = 2 * np.pi * np.fft.rfftfreq(nfft, 1 / fs); w0 = C_AIR / HEAD_A
    H = (1 + 1j * alpha * w / (2 * w0)) / (1 + 1j * w / (2 * w0)) * np.exp(-1j * w * delay) / r
    return np.fft.irfft(np.fft.rfft(x, nfft) * H, nfft)[:n], delay


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name"); ap.add_argument("--azimuths", type=float, nargs="+", default=[90, 120, 150, 180, 210, 240, 270])
    ap.add_argument("--distance", type=float, default=None, help="default: the simulated one"); ap.add_argument("--out-prefix", default=None)
    ap.add_argument("--fs", type=int, default=48000)
    ap.add_argument("--floor-modes", type=float, nargs="+", default=[95.0, 160.0, 240.0]); ap.add_argument("--floor-zeta", type=float, default=0.15)
    ap.add_argument("--cavity-zeta", type=float, default=0.012)
    ap.add_argument("--w-ring", type=float, default=1.0); ap.add_argument("--w-slap", type=float, default=1.0)
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--phys", action="store_true", help="floor = hardwood plate (physaudio.py) and a room; the ball's ring and slap stay as before. Default prefix out_phys/")
    ap.add_argument("--room", type=float, nargs=3, default=[9.0, 7.0, 3.5]); ap.add_argument("--rt60", type=float, default=0.6)
    a = ap.parse_args()
    d, dt, com, Ff, Fh = load(a.name); fs = a.fs
    if a.phys:
        import sys; sys.path.insert(0, os.path.join(os.path.dirname(HERE), "physaudio")); import physaudio as pa
        PH.update(pa=pa, floor=pa.Plate("hardwood_floor"), room=pa.Room(fs, dims=tuple(a.room), origin=(a.room[0] / 2 - 0.3, a.room[1] - 2.7, 0.0), rt60=a.rt60, head_z=d["ear_height"]))
        os.makedirs(f"{HERE}/out_phys", exist_ok=True)
    ts, s_floor, s_hand, info = source(d, dt, Ff, Fh, a, fs); ns = len(ts)
    spot0 = np.array(d["spot"]); az0 = d["azimuth_deg"]; dist = a.distance or d["distance_m"]
    off = com - spot0; off[:, 2] = com[:, 2]                                   # ball relative to its nominal spot; z absolute
    # one segment per contact: split at the midpoints between contact groups
    def groups(f):
        idx = np.nonzero(f > 0.02 * max(f.max(), 1e-9))[0]
        if not len(idx): return []
        cut = np.nonzero(np.diff(idx) > 20)[0]; return [(g[0], g[-1]) for g in np.split(idx, cut + 1)]
    ev = [("floor", g) for g in groups(Ff)] + [("hand", g) for g in groups(Fh)]
    prefix = a.out_prefix or (f"{HERE}/out_phys/{a.name}" if a.phys else f"{HERE}/out/{a.name}"); ears = {"L": np.array([-1.0, 0, 0]), "R": np.array([1.0, 0, 0])}; head = np.array([0, 0, d["ear_height"]])
    out = {}; labels = []
    for az in a.azimuths:
        phi = np.deg2rad(az - az0); c, s = np.cos(phi), np.sin(phi)            # rotate the dribble clockwise about the listener
        spot = dist * np.array([np.sin(np.deg2rad(az)), np.cos(np.deg2rad(az)), 0.0])
        y = np.zeros((2, ns)); cues = []
        for kind, (i0, i1) in ev:
            sig = s_floor if kind == "floor" else s_hand
            same = [g for k, g in ev if k == kind]; j = same.index((i0, i1))
            lo = 0 if j == 0 else int((same[j - 1][1] + i0) / 2 * dt * fs); hi = ns if j == len(same) - 1 else int((i1 + same[j + 1][0]) / 2 * dt * fs)
            seg = np.zeros(ns); seg[lo:hi] = sig[lo:hi]
            ic = (i0 + i1) // 2; o = off[ic]; p = spot + np.array([o[0] * c + o[1] * s, -o[0] * s + o[1] * c, 0.0])
            p[2] = 0.0 if kind == "floor" else o[2] + d["radius"]              # floor contact, or the top of the ball under the palm
            v = p - head; r = float(np.linalg.norm(v)); u = v / r; dl = {}
            for ci, e in enumerate("LR"):
                yy, dl[e] = ear_filter(seg, u, r, ears[e], fs); y[ci] += yy
            if kind == "floor":
                cues.append(dict(t=float(ic * dt), azimuth=float(np.rad2deg(np.arctan2(v[0], v[1])) % 360), range_m=r, itd_ms=float((dl["L"] - dl["R"]) * 1000)))
        if a.phys:                                                              # the room's answer, from the floor contact and from the hand's height
            y += PH["room"].reverb(s_floor, spot, ns, on_floor=True) + PH["room"].reverb(s_hand, spot + [0, 0, 1.0], ns)
        out[az] = y
        rms = np.sqrt((y ** 2).mean(1)); ild = float(20 * np.log10(rms[1] / rms[0]))
        side = "directly behind" if abs(az - 180) < 1e-6 else ("behind, to the right" if az < 180 else "behind, to the left")
        if az in (90, 270): side = "to the right" if az == 90 else "to the left"
        labels.append(dict(file=os.path.basename(f"{prefix}_az{int(round(az)):03d}.wav"), azimuth_deg=az, distance_m=dist, answer=side,
                           ball_azimuth_per_bounce=[round(q["azimuth"], 1) for q in cues], itd_ms_right_ear_leads=round(float(np.mean([q["itd_ms"] for q in cues])), 3),
                           ild_db_right_minus_left=round(ild, 2), n_floor_bounces=len(cues), bounce_times_s=[round(q["t"], 3) for q in cues]))
    gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y in out.values())
    for az, y in out.items():
        x = y * gain
        if a.noise_db > -200:
            nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal((2, ns)), axis=1); x = x + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{prefix}_az{int(round(az)):03d}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
    json.dump(dict(run=a.name, synthesis="hardwood plate floor + shoebox room %s m, RT60 %.1f s" % (a.room, a.rt60) if a.phys else "assumed floor modes, free field", convention="azimuth clockwise from straight ahead, seen from above; channel 0 = left ear", head_radius_m=HEAD_A,
                   source=info, gain=float(gain), clips=labels), open(f"{prefix}_labels.json", "w"), indent=1)
    print(info)
    for l in labels: print(l["file"], l["answer"], "ITD %.3f ms" % l["itd_ms_right_ear_leads"], "ILD %.2f dB" % l["ild_db_right_minus_left"], "bounces", l["n_floor_bounces"])


if __name__ == "__main__":
    main()
