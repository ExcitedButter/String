#!/usr/bin/env python
"""Sound of a dice-box run (gen_shake.py + cs_run), from the simulated motion of the dice. shakebox/impact_sound.py with plastic dice in
place of the steel balls (the Hertz contact uses the dice's corner radius and plastic on plastic); --phys is the intended mode.

  impact_sound.py RUN_DIR --config configs/NAME.json --out out/NAME.wav [--gain-from out/OTHER_sound.json]

1. contact impulses   every solver step, from the saved positions: the impulse the box gave part i in step k is
                      J = m (v_k - v_{k-1}) - m g dt  (v = finite difference of the centre of mass; the solver is implicit Euler).
                      The slowly varying part (support, sliding) is separated from impacts with a running median.
2. the box            six thin plates (--wall-E, --wall-rho, --wall-h, loss factor --eta; default 2 mm ABS), each with the
                      modes of a simply supported rectangular plate up to --fmax. An impact drives the modes of the wall it
                      lands on at the contact point with a Hertz-like half-sine force pulse (--tau) of the simulated impulse.
3. radiation          every wall is a small baffled radiator: the pressure at a microphone is rho/(2 pi r) times the
                      wall's volume acceleration (integral of the modal acceleration over the wall), delayed by r / c.
                      Two microphones (--mic-l, --mic-r, world coordinates) give a stereo file.
4. part-on-part hits  a short click (the acceleration pulse of the two parts), no wall mode.
Written: 16-bit stereo WAV at 48 kHz and NAME_sound.json (events, levels, the gain used). With --gain-from the gain of
another run is used, so a silent box stays silent next to its noisy twin; --noise-db adds the same room-noise floor to both."""
import argparse, json, os, wave
import numpy as np
from scipy.signal import lfilter

RHO_AIR, C_AIR, G = 1.204, 343.0, np.array([0, 0, -9.81])


def load_run(run, sh):
    P = np.load(sh["pose"]); n = len(P["t"]) - 1; nv = sh["n_part_vertices"]; N = sh["parts"]
    com = np.zeros((n + 1, N, 3))
    for k in range(n + 1):
        X = np.load(os.path.join(run, "x_%d.npy" % k))
        com[k] = X[: N * nv].reshape(N, nv, 3).mean(1)
    return P, com


def find_events(P, com, sh, dt, v_thresh, merge_s=0.0025, settle=0.2):
    """Impacts: (time, part, wall or -1 for part-on-part, impulse N s, point on the wall in [0,1]^2)."""
    m = sh["part_mass_kg"]; r = sh["radius"]; half = P["half"]; N = com.shape[1]
    v = np.diff(com, axis=0) / dt                                   # v[k] = velocity of step k+1
    J = m * (np.diff(v, axis=0) - G * dt)                           # J[k] = contact impulse in step k+2
    Jn = np.linalg.norm(J, axis=2)
    w = 7; pad = np.pad(J, ((w, w), (0, 0), (0, 0)), mode="edge")
    base = np.median(np.stack([pad[i: i + len(J)] for i in range(2 * w + 1)]), axis=0)   # support and sliding
    Ji = J - base; mag = np.linalg.norm(Ji, axis=2)
    ev = []; smooth = base
    for i in range(N):
        for k in np.nonzero(mag[:, i] > m * v_thresh)[0]:
            step = k + 2; Jb = P["R"][step].T @ (-Ji[k, i])          # impulse on the box, box frame
            loc = P["R"][step].T @ (com[step, i] - P["p"][step])
            # another part close by and pushed the opposite way: part-on-part
            other = -1
            for j in range(N):
                if j != i and np.linalg.norm(com[step, i] - com[step, j]) < 2 * r + 0.002 and mag[k, j] > 0.3 * mag[k, i] \
                        and np.dot(Ji[k, i], Ji[k, j]) < -0.5 * mag[k, i] * mag[k, j]: other = j
            if other >= 0:
                if i < other: ev.append(dict(t=(step - 0.5) * dt, part=i, wall=-1, J=float(mag[k, i]), uv=[0.5, 0.5]))
                continue
            gapw = np.concatenate([half + loc, half - loc]) - r      # distance of the part's surface to walls -x -y -z +x +y +z
            push = np.concatenate([-Jb, Jb])                         # impulse on the box along each wall's outward normal
            score = np.where(gapw < 0.003, push, -np.inf)
            wall = int(np.argmax(score)) if np.isfinite(score).any() else int(np.argmax(push))
            ax = wall % 3; u, wv = (ax + 1) % 3, (ax + 2) % 3
            uv = [float(np.clip((loc[u] + half[u]) / (2 * half[u]), 0.02, 0.98)), float(np.clip((loc[wv] + half[wv]) / (2 * half[wv]), 0.02, 0.98))]
            ev.append(dict(t=(step - 0.5) * dt, part=i, wall=wall, J=float(max(push[wall], 0.0)), Jtot=float(mag[k, i]), uv=uv))
    ev.sort(key=lambda e: e["t"])
    # one physical impact can spread over neighbouring solver steps: merge a part's events on the same wall within merge_s
    merged = []; last = {}
    for e in ev:
        if e["t"] < settle: continue                                 # the parts settling from their initial 0.6 mm gap
        key = (e["part"], e["wall"]); m0 = last.get(key)
        if m0 is not None and e["t"] - m0["t_last"] <= merge_s:
            if e["J"] > m0["J_peak"]: m0["J_peak"] = e["J"]; m0["t"] = e["t"]; m0["uv"] = e["uv"]
            m0["J"] += e["J"]; m0["t_last"] = e["t"]
        else:
            m0 = dict(e, J_peak=e["J"], t_last=e["t"]); merged.append(m0); last[key] = m0
    return merged, Jn, smooth


def synth(ev, P, sh, a, n_samp, fs):
    half = P["half"]; rng = np.random.default_rng(a.seed)
    D = a.wall_E * a.wall_h ** 3 / (12 * (1 - 0.35 ** 2)); ms = a.wall_rho * a.wall_h
    mics = [np.array(a.mic_l), np.array(a.mic_r)]; out = np.zeros((2, n_samp))
    npulse = max(2, int(round(a.tau * fs))); pulse = np.sin(np.pi * (np.arange(npulse) + 0.5) / npulse); pulse /= pulse.sum()
    n_modes = 0; src1m = np.zeros(n_samp)
    if a.phys:
        import sys; sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "physaudio")); import physaudio as pa
        for e in ev:                                                           # Hertz contact time of each impact: a plastic die's rounded corner (sh["contact_radius"]) on the plastic wall, or on another die
            e["tau"] = float(pa.hertz_tau(sh["part_mass_kg"] / (2 if e["wall"] == -1 else 1), sh["contact_radius"] / (2 if e["wall"] == -1 else 1), "plastic", "plastic",
                                          e["J"] / (sh["part_mass_kg"] * (1 + pa.MATERIALS["plastic"]["e"]))))
    for wall in range(6):
        E = [e for e in ev if e["wall"] == wall and e["J"] > 0]
        ax = wall % 3; u, wv = (ax + 1) % 3, (ax + 2) % 3; la, lb = 2 * half[u], 2 * half[wv]
        mm, nn = np.meshgrid(np.arange(1, 60), np.arange(1, 60), indexing="ij"); mm = mm.ravel(); nn = nn.ravel()
        f = np.pi / 2 * np.sqrt(D / ms) * ((mm / la) ** 2 + (nn / lb) ** 2); keep = f < a.fmax; mm, nn, f = mm[keep], nn[keep], f[keep]
        n_modes += len(f)
        if not E: continue
        # wall centre over time -> distance to each mic (mean over the clip is enough for a 3 cm shake at 0.5 m; the delay follows the motion)
        nrm = np.zeros(3); nrm[ax] = (1 if wall >= 3 else -1) * half[ax]
        modal_mass = ms * la * lb / 4
        vol = (la * lb) * (1 - (-1.0) ** mm) * (1 - (-1.0) ** nn) / (mm * nn * np.pi ** 2)      # integral of the mode shape
        Fm = np.zeros((len(f), n_samp))
        for e in E:
            phi = np.sin(mm * np.pi * e["uv"][0]) * np.sin(nn * np.pi * e["uv"][1])
            s0 = int(round((e["t"] + rng.uniform(-0.5, 0.5) * a.dt_jitter) * fs))
            if a.phys: npulse = max(2, int(round(e["tau"] * fs))); pulse = np.sin(np.pi * (np.arange(npulse) + 0.5) / npulse); pulse /= pulse.sum()
            if s0 < 0 or s0 + npulse >= n_samp: continue
            Fm[:, s0: s0 + npulse] += (phi * e["J"])[:, None] * pulse[None] * fs                   # force (N) per sample
        w0 = 2 * np.pi * f; zeta = a.eta / 2 * np.ones(len(f)); T = 1 / fs
        if a.phys: zeta = np.minimum(pa.decay("plastic", w0) / w0, 0.9)                           # Rayleigh damping of the wall material
        wd = w0 * np.sqrt(1 - zeta ** 2)
        vacc = np.zeros(n_samp)                                                                  # the wall's volume acceleration (m3/s2)
        for i in np.nonzero(np.abs(vol) > 1e-12)[0]:
            ex = np.exp(-zeta[i] * w0[i] * T)
            q = lfilter([0, T * ex * np.sin(wd[i] * T) / (modal_mass * wd[i])], [1, -2 * ex * np.cos(wd[i] * T), ex * ex], Fm[i])
            vacc += vol[i] * np.gradient(np.gradient(q, T), T)
        src1m += RHO_AIR / (2 * np.pi) * vacc
        step = np.minimum((np.arange(n_samp) / fs / (P["t"][1] - P["t"][0])).astype(int), len(P["p"]) - 1)
        centre = P["p"][step] + np.einsum("fij,j->fi", P["R"][step], nrm)
        for c, mic in enumerate(mics):
            rr = np.linalg.norm(centre - mic[None], axis=1)
            src = np.arange(n_samp) - rr / C_AIR * fs                                             # retarded sample
            out[c] += RHO_AIR / (2 * np.pi * rr) * np.interp(src, np.arange(n_samp), vacc, left=0, right=0)
    # part-on-part clicks: a dipole-like acceleration pulse, far weaker than the walls
    for e in [e for e in ev if e["wall"] == -1]:
        s0 = int(round(e["t"] * fs)); k = np.arange(npulse * 2)
        click = np.sin(2 * np.pi * (k + 0.5) / (2 * npulse)) * np.hanning(2 * npulse)
        if s0 + len(k) < n_samp:
            for c in range(2): out[c, s0: s0 + len(k)] += a.click_gain * e["J"] / sh["part_mass_kg"] * click
    if a.phys:                                                                 # the room: the two microphones stand where a listener's ears would be
        mid = (mics[0] + mics[1]) / 2; room = pa.Room(fs, origin=(2.6, 3.4 + mid[1], 0.0), ear=float(mics[1][0] - mics[0][0]) / 2, head_z=float(mid[2]))
        out += room.reverb(src1m, np.array(sh["centre"]) - [mid[0], mid[1], 0], n_samp)
    return out, n_modes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--config", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--fs", type=int, default=48000); ap.add_argument("--fmax", type=float, default=16000.0)
    ap.add_argument("--wall-E", type=float, default=2.3e9); ap.add_argument("--wall-rho", type=float, default=1050.0)
    ap.add_argument("--wall-h", type=float, default=0.002); ap.add_argument("--eta", type=float, default=0.03)
    ap.add_argument("--tau", type=float, default=2.5e-4, help="contact time of a part on a wall (s)")
    ap.add_argument("--v-thresh", type=float, default=0.02, help="an impact is a velocity jump above this (m/s)")
    ap.add_argument("--merge", type=float, default=0.0025, help="events of one part on one wall closer than this are one impact (s)")
    ap.add_argument("--settle", type=float, default=0.2, help="ignore events before this time: the parts settle from their initial gap (s)")
    ap.add_argument("--dt-jitter", type=float, default=0.001, help="the impact's time inside its solver step is unknown: uniform over this (s)")
    ap.add_argument("--mic-l", type=float, nargs=3, default=None, help="default: the robot's left ear (stance.json)"); ap.add_argument("--mic-r", type=float, nargs=3, default=None)
    ap.add_argument("--click-gain", type=float, default=2e-5)
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--gain-from", default=None)
    ap.add_argument("--noise-db", type=float, default=-60.0, help="room-noise floor (dBFS RMS), same seed in every clip; <= -200 for none")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--phys", action="store_true", help="Hertz contact time per impact, Rayleigh damping of the walls, and a room (physaudio.py)")
    a = ap.parse_args()
    cfg = json.load(open(a.config)); sh = cfg["_shake"]; dt = cfg["simulation"]["dt"]
    if a.mic_l is None:                                                        # the two microphones are the robot's ears
        ears = np.array(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "stance.json")))["ears"]); a.mic_l = (ears - [0.0875, 0, 0]).tolist(); a.mic_r = (ears + [0.0875, 0, 0]).tolist()
    P, com = load_run(a.run, sh)
    ev, Jn, _ = find_events(P, com, sh, dt, a.v_thresh, a.merge, a.settle)
    n_samp = int(round(P["t"][-1] * a.fs))
    p, n_modes = synth(ev, P, sh, a, n_samp, a.fs)
    peak = float(np.abs(p).max())
    if a.gain_from: gain = json.load(open(a.gain_from))["gain"]
    else: gain = 10 ** (a.peak_db / 20) / max(peak, 1e-12)
    x = p * gain
    if a.noise_db > -200:
        nz = np.random.default_rng(1234).standard_normal((2, n_samp)); nz = lfilter([0.05], [1, -0.95], nz, axis=1)   # low-passed noise
        x += nz / nz.std() * 10 ** (a.noise_db / 20)
    x = np.clip(x, -1, 1)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((x.T * 32767).astype("<i2").tobytes())
    walls = ["-x", "-y", "-z(floor)", "+x", "+y", "+z(lid)", "die-die"]
    rep = {"run": a.run, "mode": sh["mode"], "n_events": len(ev), "events_per_wall": {walls[w]: sum(1 for e in ev if e["wall"] == w) for w in list(range(6)) + [-1]},
           "impulse_sum_Ns": float(sum(e["J"] for e in ev)), "impulse_max_Ns": float(max([e["J"] for e in ev], default=0.0)),
           "peak_pressure_Pa": peak, "peak_SPL_dB": float(20 * np.log10(max(peak, 1e-12) / 2e-5)), "gain": gain,
           "signal_rms_dbfs": float(20 * np.log10(max(np.sqrt(np.mean((p * gain) ** 2)), 1e-12))), "noise_db": a.noise_db,
           "n_wall_modes": n_modes, "events": ev}
    json.dump(rep, open(a.out.replace(".wav", "_sound.json"), "w"), indent=1)
    print({k: v for k, v in rep.items() if k != "events"})


if __name__ == "__main__":
    main()
