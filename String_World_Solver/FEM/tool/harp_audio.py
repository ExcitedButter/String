#!/usr/bin/env python
"""The sound of a harp run, from the solver's bridge-force recording (audio.f32: every string's force on its soundboard
anchor at 48 kHz, two polarisations), as a WAV, and muxed into a clip:

  uv run python tool/harp_audio.py output/output/harp_play --out output/demo/harp_play.wav [--radiate 0.5] [--board-weight 1] [--no-body] [--limit 0.3]
  uv run python tool/harp_audio.py output/output/harp_play --wav harp_play.wav --mux clip.mp4 --out clip_with_sound.mp4

The soundboard is driven by the force along its normal (channel 0) and, through its in-plane stiffness, weakly by the
force out of the string plane (channel 1, --gain-x); the sum over the strings is the board's excitation, each string weighted by the
board's width at its anchor (--board-weight: the board's mobility falls toward its stiff, narrow treble end, as Le Carrou
measured). What is heard is the board's radiation: for a compact radiator the sound pressure follows the board's
acceleration, i.e. the force's time derivative (+6 dB per octave); --radiate blends that with the force itself (0.5, equal
power, is the most even balance measured over a run: the raw force sum buries the treble strings' 2-3 N under the bass
strings' 5 N, the full derivative the bass under the treble), and the board answers through its own resonances (--body,
six resonances standing for the soundbox; the solver's strings are the physics, the body is this one-line model). A soft
limiter (--limit, a tanh knee at that fraction of the peak) keeps one hard transient from setting the level of the whole
track (a D5 plucked near its end pulled 15 N for a millisecond against 2-6 N for every other note); the result is
normalised to --peak dBFS. Time 0 of the WAV is step 0 of the run, so it aligns with a clip rendered from the run's saved
frames; the mux replaces the clip's audio stream, if it has one."""
import argparse, json, os, subprocess, wave
import numpy as np


def load(run):
    meta = json.load(open(os.path.join(run, "strings_meta.json")))
    ns = meta["n_strings"]; ch = meta["audio"].get("channels", 1); rate = meta["audio"]["rate"]
    a = np.fromfile(os.path.join(run, meta["audio"]["file"]), dtype=np.float32)
    a = a[: (len(a) // (ns * ch)) * ns * ch].reshape(-1, ns, ch).astype(np.float64)
    return meta, rate, a


def biquad_bandpass(x, rate, f0, Q):
    """Second-order resonator (constant-peak band-pass), direct form."""
    w0 = 2 * np.pi * f0 / rate; alpha = np.sin(w0) / (2 * Q)
    b = np.array([alpha, 0.0, -alpha]); a = np.array([1 + alpha, -2 * np.cos(w0), 1 - alpha])
    b, a = b / a[0], a / a[0]
    from scipy.signal import lfilter
    return lfilter(b, a, x)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run"); ap.add_argument("--out", required=True); ap.add_argument("--wav", default=None, help="an existing WAV to mux")
    ap.add_argument("--mux", default=None, help="a silent clip to mux the WAV into (--out is then the clip)")
    ap.add_argument("--gain-x", type=float, default=0.35, help="weight of the out-of-plane polarisation")
    ap.add_argument("--radiate", type=float, default=0.5, help="radiation mix 0..1: the board's acceleration (the force's time derivative, +6 dB per octave) blended with the force itself at equal power; 0.5 is the most even balance measured over the arpeggio run's notes")
    ap.add_argument("--board-weight", type=float, default=1.0, help="exponent of each string's weight (board width at its anchor / the widest), for the soundboard's falling mobility toward its stiff, narrow treble end; 0 disables")
    ap.add_argument("--layout", default="asset/harp/harp_layout.json", help="the harp layout (for --board-weight), relative to the repository root"); ap.add_argument("--no-body", action="store_true", help="skip the soundbox resonances")
    ap.add_argument("--limit", type=float, default=0.3, help="soft limiter: tanh knee at this fraction of the track's peak (0: none)"); ap.add_argument("--peak", type=float, default=-1.0, help="dBFS")
    a = ap.parse_args()
    if a.mux:
        import imageio_ffmpeg
        ff = imageio_ffmpeg.get_ffmpeg_exe()
        subprocess.check_call([ff, "-y", "-loglevel", "error", "-i", a.mux, "-i", a.wav, "-map", "0:v:0", "-map", "1:a:0", "-c:v", "copy", "-c:a", "aac", "-b:a", "192k", "-shortest", a.out])
        print("muxed", a.out); return
    meta, rate, A = load(a.run)
    A = A - np.median(A[: max(1, int(0.05 * rate))], axis=0)          # the static tension of every string
    per = A[:, :, 0] + (a.gain_x * A[:, :, 1] if A.shape[2] > 1 else 0.0)
    if a.board_weight > 0:
        import os
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        lay = json.load(open(a.layout if os.path.isabs(a.layout) else os.path.join(root, a.layout))); opt = lay["options"]; fr = lay["frame"]
        z0, z1 = fr["foot"][2], fr["top"][2]
        width = np.array([opt["box_width_bottom"] + (opt["box_width_top"] - opt["box_width_bottom"]) * (s["anchor_cm"][2] - z0) / (z1 - z0) for s in lay["strings"]])
        per = per * ((width / width.max()) ** a.board_weight)[None, :]
    x = per.sum(1)
    peak = float(np.abs(x).max())                                       # the force sum's peak (N), reported
    if a.radiate > 0:                                                   # the board's acceleration, up to a constant: the force's derivative
        dx = np.diff(x, prepend=x[:1]) * rate / 1000.0
        x = (1.0 - a.radiate) * x / np.sqrt(np.mean(x ** 2)) + a.radiate * dx / np.sqrt(np.mean(dx ** 2))
    if not a.no_body:
        y = np.zeros_like(x)
        for f0, q, g in ((165.0, 6.0, 1.0), (240.0, 7.0, 0.8), (330.0, 8.0, 0.6), (470.0, 8.0, 0.5), (640.0, 9.0, 0.35), (900.0, 10.0, 0.25)):
            y += g * biquad_bandpass(x, rate, f0, q)
        x = 0.6 * x + y
    if a.limit > 0:
        m = np.abs(x).max()
        if m > 0: x = np.tanh(x / (a.limit * m)) * (a.limit * m)
    m = np.abs(x).max()
    if m > 0: x = x / m * 10 ** (a.peak / 20)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate)
        w.writeframes((np.clip(x, -1, 1) * 32767).astype("<i2").tobytes())
    print("wrote %s: %.2f s, %d strings, peak force %.3f N" % (a.out, len(x) / rate, A.shape[1], peak))


if __name__ == "__main__":
    main()
