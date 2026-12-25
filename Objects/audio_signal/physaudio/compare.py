"""Old (out/) against physically based (out_phys/) audio: spectrum, interaural cue at each impact, direct-to-reverberant level."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, wave, sys, numpy as np
R = (_sw.AUDIO)
def rd(p):
    w = wave.open(p); x = np.frombuffer(w.readframes(w.getnframes()), "<i2").reshape(-1, 2).T / 32768; return x, w.getframerate()
def centroid(x, fs):
    X = np.abs(np.fft.rfft(x.sum(0))) ** 2; f = np.fft.rfftfreq(x.shape[1], 1 / fs); return (X * f).sum() / X.sum()
def itd(x, fs, t0, win=0.006):                                         # lag of the cross-correlation peak in a window at the first arrival; + = right ear leads
    i = int(t0 * fs); a, b = x[0, i:i + int(win * fs)], x[1, i:i + int(win * fs)]; up = 8; n = len(a) * up
    A = np.fft.irfft(np.fft.rfft(a), n) if 0 else np.interp(np.arange(n) / up, np.arange(len(a)), a); B = np.interp(np.arange(n) / up, np.arange(len(b)), b)
    lags = np.arange(-int(0.0009 * fs * up), int(0.0009 * fs * up) + 1); c = [np.dot(A[max(0, -l): n - max(0, l)], B[max(0, l): n - max(0, -l)]) for l in lags]
    return -lags[int(np.argmax(c))] / (fs * up) * 1000
def drr(x, fs, t0):
    i = int(t0 * fs); e = (x[:, i:i + int(0.012 * fs)] ** 2).sum(); l = (x[:, i + int(0.03 * fs): i + int(0.33 * fs)] ** 2).sum(); return 10 * np.log10(e / max(l, 1e-12))
for scene, lab, key in (("tabledrop", "labels.json", "impacts"), ("clutter", "labels.json", "accidents")):
    for ver in ("out", "out_phys"):
        L = _sw.load_json(f"{R}/{scene}/{ver}/{lab}")["clips"]; cen = []; err = []; d = []; sign = 0; tot = 0
        for c in L:
            x, fs = rd(f"{R}/{scene}/{ver}/{c['file']}"); cen.append(centroid(x, fs))
            for e in c[key]:
                t = e.get("t", e.get("first_impact_s")); az = np.deg2rad(e["azimuth_deg"]); dist = e["distance_m"]; r = np.hypot(dist, 1.4 - (0.75 if scene == "clutter" else 0.0))
                m = itd(x, fs, t + r / 343 - 0.0015); lab_itd = e["itd_ms_right_ear_leads"]; err.append(m - lab_itd); d.append(drr(x, fs, t + r / 343 - 0.001))
                if abs(lab_itd) > 0.05: tot += 1; sign += np.sign(m) == np.sign(lab_itd)
        print(f"{scene:10s} {ver:8s} centroid {np.mean(cen):6.0f} Hz | measured-vs-label ITD: median abs error {np.median(np.abs(err)):.3f} ms, sign right {sign}/{tot} | early-to-late level {np.mean(d):+.1f} dB")
for ver in ("out", "out_phys"):
    L = _sw.load_json(f"{R}/basketball/{ver}/bb_labels.json")["clips"]; row = []
    for c in L:
        x, fs = rd(f"{R}/basketball/{ver}/{c['file']}"); ms = [itd(x, fs, t + 3.4 / 343 - 0.002, 0.02) for t in c["bounce_times_s"]]; row.append("%d:%+.2f(%+.2f)" % (c["azimuth_deg"], np.median(ms), c["itd_ms_right_ear_leads"]))
    print(f"basketball {ver:8s} centroid {centroid(x, fs):5.0f} Hz | measured ITD per bearing (label): " + " ".join(row))
for ver in ("out", "out_phys"):
    x, fs = rd(f"{R}/shakebox/{ver}/shake_loose.wav"); y, _ = rd(f"{R}/shakebox/{ver}/shake_fixed.wav")
    print(f"shakebox   {ver:8s} centroid {centroid(x, fs):5.0f} Hz | loose rms {20 * np.log10(x.std()):.1f} dBFS, fixed rms {20 * np.log10(y.std()):.1f} dBFS")
# front / back: the same impact at 60 deg (front right) and 120 deg (back right), free field vs room
sys.path.insert(0, R + "/physaudio"); sys.path.insert(0, R + "/basketball"); from String_World_Solver.Audio import physaudio as pa; from String_World_Solver.Audio.binaural import ear_filter
fs = 48000; pl = pa.Plate("hardwood_floor"); src = pa.impact(0.2, 1.5e-3, 0.002, fs, fs, [lambda w: pl.H(w, (0.4, 0.4))]); room = pa.Room(fs); out = {}
for az in (60, 120):
    p = 1.5 * np.array([np.sin(np.deg2rad(az)), np.cos(np.deg2rad(az)), 0]); v = p - [0, 0, 1.4]; r = np.linalg.norm(v)
    dry = np.stack([ear_filter(np.concatenate([src, np.zeros(fs // 2)]), v / r, r, e, fs)[0] for e in (np.array([-1.0, 0, 0]), np.array([1.0, 0, 0]))]); out[az] = (dry, dry + room.reverb(src, p, dry.shape[1]))
for i, nm in enumerate(("free field", "with room")):
    a, b = out[60][i].ravel(), out[120][i].ravel(); print(f"front 60 vs back 120, {nm}: waveform correlation {np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b):.4f}, difference {20 * np.log10(np.linalg.norm(a - b) / np.linalg.norm(a) + 1e-12):.1f} dB re signal")
