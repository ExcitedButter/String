#!/usr/bin/env python
"""Measure a harp run: which strings were plucked, their frequency against the design pitch, their decay, and the largest
string displacement, from the solver's bridge-force recording (audio.f32, strings_meta.json) and the node positions
(strings_<step>.npy).

  uv run python tool/analyze_harp.py output/output/harp_pluck [--plot DIR] [--strings A4,C4] [--window 0.5]

For every string with signal: the peak of the spectrum of the bridge force after the last contact (Hz, and in cents from
the design f0), the first partials found, the 60 dB decay time of the fundamental (from the envelope of the band-passed
signal, fitted over its first 20 dB of decay), and the largest transverse displacement over the run. With --plot: the
waveform, spectrum and envelope per plucked string, and the harp's string positions at the frame of largest displacement."""
import argparse, json, os, re
import numpy as np


def load_audio(run):
    """[sample, string, channel]: channel 0 along the soundboard normal, 1 out of the string plane."""
    meta = json.load(open(os.path.join(run, "strings_meta.json")))
    ns = meta["n_strings"]; rate = meta["audio"]["rate"]; ch = meta["audio"].get("channels", 1)
    a = np.fromfile(os.path.join(run, meta["audio"]["file"]), dtype=np.float32)
    a = a[: (len(a) // (ns * ch)) * ns * ch].reshape(-1, ns, ch)
    return meta, rate, a


def envelope_t60(x, rate, f0, bw=0.35):
    """Decay time of the fundamental: band-pass around f0 (FFT mask), Hilbert envelope (via the analytic signal), a straight
    line fitted to the envelope in dB between its peak and 20 dB below it; T60 = 60 / slope."""
    n = len(x); X = np.fft.rfft(x); f = np.fft.rfftfreq(n, 1.0 / rate)   # no window: it would shape the envelope
    mask = (f > f0 * (1 - bw)) & (f < f0 * (1 + bw))
    Xb = np.where(mask, X, 0)
    # analytic signal of the band-passed real signal: double the positive frequencies
    full = np.zeros(n, dtype=complex); full[: len(Xb)] = Xb * 2; full[0] /= 2
    env = np.abs(np.fft.ifft(full))
    env_db = 20 * np.log10(np.maximum(env, 1e-12))
    i0 = int(np.argmax(env_db)); peak = env_db[i0]
    below = np.where(env_db[i0:] < peak - 20)[0]
    i1 = i0 + (int(below[0]) if len(below) else len(env_db) - i0 - 1)
    if i1 - i0 < 10: return float("nan"), env, (i0, i1)
    t = np.arange(i0, i1) / rate
    slope = np.polyfit(t, env_db[i0:i1], 1)[0]
    return (-60.0 / slope if slope < 0 else float("inf")), env, (i0, i1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run"); ap.add_argument("--plot", default=None); ap.add_argument("--strings", default=None)
    ap.add_argument("--min-force", type=float, default=1e-3, help="N of bridge-force deviation that counts as plucked")
    ap.add_argument("--settle", type=float, default=0.05, help="s after the plectrum/hand leaves the string before the spectrum starts")
    ap.add_argument("--channel", type=int, default=1, help="0: bridge force along the soundboard normal (what the soundboard hears), 1: out of the string plane (the pluck's own polarisation)")
    ap.add_argument("--notes", default=None, help="notes.json of the recording: per-note pluck size and selectivity")
    ap.add_argument("--start-frame", type=int, default=0, help="recording frame at simulation step 0")
    a = ap.parse_args()
    meta, rate, A = load_audio(a.run)
    S = meta["strings"]; dt = meta["dt_solver"]; sps = meta["audio"]["samples_per_step"]
    names = [s["name"] for s in S]
    sel = names if a.strings is None else a.strings.split(",")
    # the contact history from stats.csv (strings_contact per step) tells when the last contact ended
    contact = None
    csv = os.path.join(a.run, "stats.csv")
    if os.path.exists(csv):
        import csv as csvmod
        rows = list(csvmod.reader(open(csv))); hdr = rows[0]
        if "strings_contact" in hdr:
            ci = hdr.index("strings_contact"); contact = np.array([float(r[ci]) for r in rows[1:]])
    t = np.arange(A.shape[0]) / rate
    print("run %s: %d strings, %.2f s of audio at %d Hz, solver dt %.4f s" % (a.run, len(S), t[-1] if len(t) else 0, rate, dt))
    if contact is not None and contact.any():
        last = int(np.where(contact > 0)[0][-1]) + 1
        t_free = last * dt + a.settle
        print("last string contact at step %d (t = %.3f s); spectra from t = %.3f s" % (last, last * dt, t_free))
    else:
        t_free = a.settle
    # largest displacement per string from the saved frames
    steps = sorted(int(m.group(1)) for m in (re.match(r"strings_(\d+)\.npy$", f) for f in os.listdir(a.run)) if m)
    amp = np.zeros(len(S)); amp_step = np.zeros(len(S), int)
    if steps:
        x0 = np.load(os.path.join(a.run, "strings_%d.npy" % steps[0])).astype(np.float64)
        for st in steps[1:]:
            x = np.load(os.path.join(a.run, "strings_%d.npy" % st)).astype(np.float64)
            for i, s in enumerate(S):
                seg = slice(s["first"], s["first"] + s["n"])
                p0 = np.asarray(s["p0"]); u = np.asarray(s["p1"]) - p0; u /= np.linalg.norm(u)
                r = x[seg] - p0; perp = r - np.outer(r @ u, u); d = np.linalg.norm(perp, axis=1).max()
                if d > amp[i]: amp[i], amp_step[i] = d, st
    print("channel %d (%s)" % (a.channel, "soundboard normal" if a.channel == 0 else "out of the string plane"))
    print("%-4s %8s %9s %7s %8s %8s %8s  %s" % ("", "f0 Hz", "peak Hz", "cents", "T60 s", "Fmax N", "amp mm", "partials found (Hz)"))
    results = {}
    # with a recording's notes, every played string's spectrum starts after ITS last pluck (the strings' channels are
    # independent, so another string's later plucks do not matter); a string plucked early in a long run has decayed below the
    # float32 resolution of its static tension by the end of the run
    t_last = {}
    if a.notes:
        nj = json.load(open(a.notes)); fps_rec = float(nj.get("fps", 50.0))
        for side in ("left", "right"):
            for n in nj["notes"][side]:
                t_end = (n["t_end"] * fps_rec - a.start_frame) / fps_rec + a.settle
                t_last[int(n["string"])] = max(t_last.get(int(n["string"]), 0.0), t_end)
    i_free = int(t_free * rate)
    for i, s in enumerate(S):
        if s["name"] not in sel: continue
        x = A[:, i, a.channel] - np.median(A[: max(1, min(len(A), int(0.05 * rate))), i, a.channel])   # remove the static tension component
        fmax = float(np.abs(x).max())
        if fmax < a.min_force:
            if a.strings is not None: print("%-4s %8.1f   (no signal: max %.2e N)" % (s["name"], s["f0"], fmax))
            continue
        i_free_s = int(t_last[i] * rate) if i in t_last else i_free
        xf = x[i_free_s:] if i_free_s < len(x) - rate // 10 else x
        n = len(xf); w = np.hanning(n); X = np.abs(np.fft.rfft(xf * w)); f = np.fft.rfftfreq(n, 1.0 / rate)
        band = (f > 0.5 * s["f0"]) & (f < 1.6 * s["f0"]); k = np.argmax(np.where(band, X, 0))
        # parabolic interpolation of the peak
        if 0 < k < len(X) - 1:
            y0, y1, y2 = np.log(X[k - 1] + 1e-30), np.log(X[k] + 1e-30), np.log(X[k + 1] + 1e-30)
            delta = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) if (y0 - 2 * y1 + y2) != 0 else 0.0
        else: delta = 0.0
        fpk = (k + delta) * rate / n
        cents = 1200 * np.log2(fpk / s["f0"])
        partials = []
        for m in range(2, 9):
            b = (f > (m - 0.4) * s["f0"]) & (f < (m + 0.4) * s["f0"])
            if b.any():
                kk = np.argmax(np.where(b, X, 0))
                if X[kk] > 0.02 * X[k]: partials.append(round(float(f[kk]), 1))
        T60, env, (i0, i1) = envelope_t60(xf, rate, fpk)
        results[s["name"]] = dict(f0=s["f0"], peak=fpk, cents=cents, T60=T60, fmax=fmax, amp_mm=amp[i] * 1e3, partials=partials)
        print("%-4s %8.1f %9.2f %+7.1f %8.2f %8.3f %8.2f  %s" % (s["name"], s["f0"], fpk, cents, T60, fmax, amp[i] * 1e3, partials))
        if a.plot:
            import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
            os.makedirs(a.plot, exist_ok=True)
            fig, ax = plt.subplots(3, 1, figsize=(10, 9))
            ax[0].plot(t, x, lw=0.4); ax[0].set_title("%s: bridge force (N), channel %d" % (s["name"], a.channel)); ax[0].set_xlabel("s")
            ax[1].semilogy(f, X / X.max(), lw=0.6); ax[1].set_xlim(0, min(12 * s["f0"], rate / 2)); ax[1].set_ylim(1e-5, 2)
            for m in range(1, 13): ax[1].axvline(m * s["f0"], color="k", alpha=0.15)
            ax[1].set_title("spectrum after release: peak %.2f Hz (%+.1f cents from %.1f)" % (fpk, cents, s["f0"])); ax[1].set_xlabel("Hz")
            tt = np.arange(len(env)) / rate + t_free
            ax[2].plot(tt, 20 * np.log10(np.maximum(env, 1e-12)), lw=0.6); ax[2].axvspan(tt[i0], tt[min(i1, len(tt) - 1)], color="C1", alpha=0.2)
            ax[2].set_title("envelope of the fundamental (dB): T60 = %.2f s" % T60); ax[2].set_xlabel("s")
            fig.tight_layout(); fig.savefig(os.path.join(a.plot, "string_%s.png" % s["name"]), dpi=110); plt.close(fig)
    if a.plot and steps:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        i_big = int(np.argmax(amp)); st = amp_step[i_big] if amp.max() > 0 else steps[-1]
        x = np.load(os.path.join(a.run, "strings_%d.npy" % st))
        fig, ax = plt.subplots(1, 2, figsize=(14, 7))
        for s in S:
            seg = slice(s["first"], s["first"] + s["n"]); p = x[seg]
            ax[0].plot(p[:, 1] * 100, p[:, 2] * 100, lw=0.8); ax[1].plot(p[:, 0] * 1000, p[:, 2] * 100, lw=0.8)
        ax[0].set_aspect("equal"); ax[0].set_xlabel("y cm"); ax[0].set_ylabel("z cm"); ax[0].set_title("side view, step %d" % st)
        ax[1].set_xlabel("x mm (out of the string plane)"); ax[1].set_ylabel("z cm"); ax[1].set_title("displacement out of the plane")
        fig.tight_layout(); fig.savefig(os.path.join(a.plot, "strings_step_%d.png" % st), dpi=110); plt.close(fig)
    json.dump(results, open(os.path.join(a.run, "analysis.json"), "w"), indent=1)
    if a.notes: per_note(a, meta, rate, A, S, steps, names)


def per_note(a, meta, rate, A, S, steps, names):
    """--notes: for every note of the recording (notes.json of tool/ik/gen_harp_motion.py), the largest displacement of the
    target string and of every other string within [t_pluck - 0.15, t_pluck + 0.35] s, from the saved frames, and the target's
    peak bridge force in that window: the pluck's size and its selectivity (a neighbour the fingertip brushed sounds too)."""
    nj = json.load(open(a.notes)); dt = meta["dt_solver"]; sps = meta["audio"]["samples_per_step"]
    start = a.start_frame; fps = nj["fps"]
    frames = {st: None for st in steps}
    def disp(st):
        if frames[st] is None:
            x = np.load(os.path.join(a.run, "strings_%d.npy" % st)).astype(np.float64); d = np.zeros(len(S))
            for i, s in enumerate(S):
                seg = x[s["first"]: s["first"] + s["n"]]; p0 = np.asarray(s["p0"]); u = np.asarray(s["p1"]) - p0; u /= np.linalg.norm(u)
                r = seg - p0; perp = r - np.outer(r @ u, u); d[i] = np.linalg.norm(perp, axis=1).max()
            frames[st] = d
        return frames[st]
    print("per note (displacements mm over [-0.15, +0.35] s around the strum): target, then the loudest other string")
    print("%-5s %-4s %7s %8s %8s   %s" % ("hand", "note", "t s", "target", "force N", "others above 1 mm"))
    out = []
    for hand in ("left", "right"):
        for n in nj["notes"][hand]:
            t = n["t_pluck"]; st0 = int(((t * fps) - start) * dt / dt * (0.02 / dt))   # recording frame -> step
            st0 = int(round((t * fps - start) * (0.02 / dt)))
            w0, w1 = st0 - int(0.15 / dt), st0 + int(0.35 / dt)
            sel = [st for st in steps if w0 <= st <= w1]
            if not sel: continue
            D = np.max(np.stack([disp(st) for st in sel]), axis=0)
            i = n["string"]; others = [(names[j], D[j] * 1e3) for j in range(len(S)) if j != i and D[j] > 1e-3]
            others.sort(key=lambda q: -q[1])
            s0, s1 = max(0, w0 * sps), min(len(A), w1 * sps)
            f = float(np.abs(A[s0:s1, i, 1] - np.median(A[:sps * 10, i, 1])).max()) if s1 > s0 else float("nan")
            out.append(dict(hand=hand, note=n["note"], t=t, target_mm=D[i] * 1e3, force_N=f, others=others))
            print("%-5s %-4s %7.2f %8.2f %8.3f   %s" % (hand, n["note"], t, D[i] * 1e3, f, ", ".join("%s %.1f" % o for o in others[:4]) or "-"))
    json.dump(out, open(os.path.join(a.run, "notes_analysis.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
