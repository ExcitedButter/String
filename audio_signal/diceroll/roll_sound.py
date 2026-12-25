#!/usr/bin/env python
"""Sound of a listen-to-the-die run (gen_roll.py + cs_run), from the simulated motion of the die. diceshake/impact_sound.py with a tin
for the box and a die whose six faces carry caps of six materials (the config's "caps": number -> material).

  roll_sound.py RUN_DIR --config configs/NAME.json --out out/NAME.wav [--gain-from out/OTHER_sound.json]
  roll_sound.py --refs --config configs/NAME.json --out out/ref.wav --gain-from out/OTHER_sound.json
        reference taps: out/ref_face<N>.wav for N = 1..6, three flat landings of that face on the tin's floor at 0.3 m/s

Per impact, from the saved positions: the impulse (as in impact_sound.py), the wall it lands on, and which part of the die touches.
The die lands FLAT on a face when that face's normal is within --flat-deg of the wall's normal; then the contact is that face's cap
(slightly domed, radius --cap-radius) on the steel wall. Otherwise it is an edge or corner of the die's plastic body (radius
"contact_radius"). The contact time is Hertz's for the two materials, so a hard cap gives a short, bright pulse and a soft cap a
long, dull one; the pulse drives the modes of the wall it lands on (simply supported steel plates, --wall-h thick, with the
material's damping plus --hold-damp for the hand that holds the tin). Radiation, room and ears as in impact_sound.py.
Written: the WAV and NAME_sound.json with the events (each with its face and cap), the face that is down and the number shown at
the end, and the flat landings after the shake (the ones that carry the answer)."""
import argparse, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter

RHO_AIR, C_AIR, G = 1.204, 343.0, np.array([0, 0, -9.81])
HERE = os.path.dirname(os.path.abspath(__file__)); AUDIO = os.path.dirname(HERE); sys.path[:0] = [f"{AUDIO}/physaudio", f"{AUDIO}/dice"]
import physaudio as pa                                                          # noqa: E402
from dice import FACES, pose, top_face                                          # noqa: E402
# cap materials that physaudio does not list (assumed): a soft plastic (LDPE) and a closed-cell foam
pa.MATERIALS["soft_plastic"] = dict(rho=920, E=0.25e9, nu=0.40, alpha=120, beta=5e-6, e=0.50)
pa.MATERIALS["foam"] = dict(rho=150, E=0.003e9, nu=0.30, alpha=600, beta=5e-5, e=0.40)
WALL = "steel"


def load_run(run, sh):
    P = np.load(sh["pose"]); n = len(P["t"]) - 1; nv = sh["n_part_vertices"]; N = sh["parts"]
    com = np.zeros((n + 1, N, 3)); Rd = np.zeros((n + 1, 3, 3)); V0 = np.load(sh["die_rest_file"])["V"]
    for k in range(n + 1):
        X = np.load(os.path.join(run, "x_%d.npy" % k)).astype(np.float64)
        com[k] = X[: N * nv].reshape(N, nv, 3).mean(1); Rd[k] = pose(X[:nv], V0)[1]
    return P, com, Rd


def contact_face(P, Rd, step, wall):
    """Which face of the die looks at the wall, and the angle (deg) between that face's normal and the wall's."""
    nw = np.zeros(3); nw[wall % 3] = 1.0 if wall >= 3 else -1.0; d = Rd[step].T @ (P["R"][step] @ nw); ax = int(np.argmax(np.abs(d))); sg = 1 if d[ax] > 0 else -1
    return next(k for k, v in FACES.items() if v == (ax, sg)), float(np.rad2deg(np.arccos(min(1.0, abs(d[ax])))))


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
            ev.append(dict(t=(step - 0.5) * dt, step=int(step), part=i, wall=wall, J=float(max(push[wall], 0.0)), Jtot=float(mag[k, i]), uv=uv))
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
    for e in ev:                                                               # Hertz contact time: the cap of the face that lands flat, or the plastic body's edge, on the steel wall
        mat, rad = (e["cap"], a.cap_radius) if e.get("flat") else ("plastic", sh["contact_radius"])
        e["tau"] = float(pa.hertz_tau(sh["part_mass_kg"], rad, mat, WALL, e["J"] / (sh["part_mass_kg"] * (1 + pa.MATERIALS[mat]["e"]))))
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
        zeta = np.minimum((pa.decay(WALL, w0) + a.hold_damp) / w0, 0.9)                           # Rayleigh damping of the steel, plus the hand on the tin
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
    if True:                                                                   # the room: the two microphones stand where a listener's ears would be
        mid = (mics[0] + mics[1]) / 2; room = pa.Room(fs, origin=(2.6, 3.4 + mid[1], 0.0), ear=float(mics[1][0] - mics[0][0]) / 2, head_z=float(mid[2]))
        out += room.reverb(src1m, np.array(sh["centre"]) - [mid[0], mid[1], 0], n_samp)
    return out, n_modes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?"); ap.add_argument("--refs", action="store_true"); ap.add_argument("--flat-deg", type=float, default=12.0)
    ap.add_argument("--cap-radius", type=float, default=0.05, help="radius of a cap's dome (m)"); ap.add_argument("--hold-damp", type=float, default=25.0, help="extra decay rate of the tin's walls from the hand (1/s)")
    ap.add_argument("--config", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--fs", type=int, default=48000); ap.add_argument("--fmax", type=float, default=16000.0)
    ap.add_argument("--wall-E", type=float, default=200e9); ap.add_argument("--wall-rho", type=float, default=7850.0)
    ap.add_argument("--wall-h", type=float, default=0.0005); ap.add_argument("--eta", type=float, default=0.03)
    ap.add_argument("--tau", type=float, default=2.5e-4, help="contact time of a part on a wall (s)")
    ap.add_argument("--v-thresh", type=float, default=0.02, help="an impact is a velocity jump above this (m/s)")
    ap.add_argument("--merge", type=float, default=0.0025, help="events of one part on one wall closer than this are one impact (s)")
    ap.add_argument("--settle", type=float, default=0.2, help="ignore events before this time: the parts settle from their initial gap (s)")
    ap.add_argument("--dt-jitter", type=float, default=0.001, help="the impact's time inside its solver step is unknown: uniform over this (s)")
    ap.add_argument("--mic-l", type=float, nargs=3, default=None, help="default: the robot's left ear (stance.json)"); ap.add_argument("--mic-r", type=float, nargs=3, default=None)
    ap.add_argument("--click-gain", type=float, default=2e-5)
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--gain-from", default=None)
    ap.add_argument("--gain", type=float, default=0.022, help="pressure (Pa) to full scale, the same for every clip and the reference taps; <= 0: from --gain-from or --peak-db. Louder peaks go through a soft limiter (tanh)")
    ap.add_argument("--noise-db", type=float, default=-70.0, help="room-noise floor (dBFS RMS), same seed in every clip; <= -200 for none")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(); a.phys = True
    cfg = json.load(open(a.config)); sh = cfg["_shake"]; dt = cfg["simulation"]["dt"]
    if a.mic_l is None:                                                        # the two microphones are the robot's ears
        ears = np.array(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "stance.json")))["ears"]); a.mic_l = (ears - [0.0875, 0, 0]).tolist(); a.mic_r = (ears + [0.0875, 0, 0]).tolist()
    caps = {int(k): v for k, v in sh["caps"].items()}; m = sh["part_mass_kg"]
    if a.refs:                                                                 # three flat landings of each face on the floor of the tin held still
        P0 = np.load(sh["pose"]); nt = int(1.2 / dt); P = dict(R=np.repeat(np.eye(3)[None], nt + 1, 0), p=np.repeat(P0["p"][:1], nt + 1, 0), t=np.arange(nt + 1) * dt, half=P0["half"])
        gain = a.gain if a.gain > 0 else json.load(open(a.gain_from))["gain"]; n_samp = int(round(1.2 * a.fs))
        for face, cap in caps.items():
            ev = [dict(t=0.15 + 0.3 * i, part=0, wall=2, J=m * 0.3 * (1 + pa.MATERIALS[cap]["e"]), uv=[0.5, 0.5], flat=True, cap=cap, face=face) for i in range(3)]
            p, _ = synth(ev, P, sh, a, n_samp, a.fs); nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal((2, n_samp)), axis=1)
            x = np.clip(np.tanh(p * gain) + nz / nz.std() * 10 ** (a.noise_db / 20), -1, 1); out = a.out.replace(".wav", "_face%d.wav" % face)
            with wave.open(out, "wb") as w: w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((x.T * 32767).astype("<i2").tobytes())
            print("face", face, cap, "contact %.3f ms" % (ev[0]["tau"] * 1000), "peak %.3f" % np.abs(p * gain).max(), out)
        return
    P, com, Rd = load_run(a.run, sh)
    ev, Jn, _ = find_events(P, com, sh, dt, a.v_thresh, a.merge, a.settle)
    for e in ev:
        if e["wall"] >= 0: e["face"], e["tilt_deg"] = contact_face(P, Rd, e["step"], e["wall"]); e["flat"] = e["tilt_deg"] < a.flat_deg; e["cap"] = caps[e["face"]]
    n_samp = int(round(P["t"][-1] * a.fs))
    p, n_modes = synth(ev, P, sh, a, n_samp, a.fs)
    peak = float(np.abs(p).max())
    if a.gain > 0: gain = a.gain
    elif a.gain_from: gain = json.load(open(a.gain_from))["gain"]
    else: gain = 10 ** (a.peak_db / 20) / max(peak, 1e-12)
    x = np.tanh(p * gain)                                                       # soft limiter: the hardest hits of the shake are far louder than the landings that carry the answer
    if a.noise_db > -200:
        nz = np.random.default_rng(1234).standard_normal((2, n_samp)); nz = lfilter([0.05], [1, -0.95], nz, axis=1)   # low-passed noise
        x += nz / nz.std() * 10 ** (a.noise_db / 20)
    x = np.clip(x, -1, 1)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((x.T * 32767).astype("<i2").tobytes())
    walls = ["-x", "-y", "-z(floor)", "+x", "+y", "+z(lid)", "die-die"]
    for e in ev: e.pop("step", None)
    shown = int(top_face(Rd[-1])); t_end = sh["rest_s"] + sh["shake_s"]; late = [e for e in ev if e["t"] > t_end and e.get("flat") and e["wall"] == 2]
    rep = {"run": a.run, "mode": sh["mode"], "number_shown": shown, "face_down": 7 - shown, "cap_down": caps[7 - shown], "shake_ends_s": t_end, "jolts_s": sh["jolts_s"],
           "flat_landings_after_shake": [dict(t=round(e["t"], 3), face=e["face"], cap=e["cap"], J_mNs=round(e["J"] * 1000, 2), contact_ms=round(e["tau"] * 1000, 3)) for e in late],
           "flat_landings_during_shake": {str(f): sum(1 for e in ev if e["t"] <= t_end and e.get("flat") and e["face"] == f) for f in caps},
           "number_shown_over_time": [[round(k * dt, 2), int(top_face(Rd[k]))] for k in range(0, len(Rd), 100)], "n_events": len(ev), "events_per_wall": {walls[w]: sum(1 for e in ev if e["wall"] == w) for w in list(range(6)) + [-1]},
           "impulse_sum_Ns": float(sum(e["J"] for e in ev)), "impulse_max_Ns": float(max([e["J"] for e in ev], default=0.0)),
           "peak_pressure_Pa": peak, "peak_SPL_dB": float(20 * np.log10(max(peak, 1e-12) / 2e-5)), "gain": gain,
           "signal_rms_dbfs": float(20 * np.log10(max(np.sqrt(np.mean((p * gain) ** 2)), 1e-12))), "noise_db": a.noise_db,
           "n_wall_modes": n_modes, "events": ev}
    json.dump(rep, open(a.out.replace(".wav", "_sound.json"), "w"), indent=1)
    print({k: v for k, v in rep.items() if k not in ("events", "number_shown_over_time")})


if __name__ == "__main__":
    main()
