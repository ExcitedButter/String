#!/usr/bin/env python
"""Timbre comparison of single plucks: harmonic spectrum of the first second after the pluck, one panel per string."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, wave, glob, os, sys
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib import font_manager
for f in glob.glob(os.path.expanduser("~/.fonts/*.ttf")): font_manager.fontManager.addfont(f)
plt.rcParams.update({"font.family": "Liberation Sans", "font.size": 10})
HERE = os.path.dirname(os.path.abspath(__file__))
notes = sys.argv[1:] or ["G1", "D2", "E3", "A4", "C5", "A6", "E7"]
COL = {"steel-core wound (copper)": "#2a78d6", "natural gut": "#eb6834", "nylon monofilament": "#1baf7a"}
LAB = {"steel-core wound (copper)": "Steel-Wound", "natural gut": "Gut", "nylon monofilament": "Nylon"}
fig, axes = plt.subplots(1, len(notes), figsize=(2.1 * len(notes), 3.3), sharey=True, facecolor="#fcfcfb")
rows = []
for ax, n in zip(axes, notes):
    p = _sw.load_json(f"{HERE}/configs/av_pluck_{n}.json")["_pluck"]
    w = wave.open(f"{_sw.task_output(HERE, 'out')}/av_pluck_{n}.wav"); sr = w.getframerate()
    x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(float) / 32768
    t0 = int((p["end_frame"] * 0.002 + 0.02) * sr); seg = x[t0:t0 + int(1.5 * sr)]
    X = np.abs(np.fft.rfft(seg * np.hanning(len(seg)))); f = np.fft.rfftfreq(len(seg), 1 / sr)
    f0 = p["f0"]; H = []
    for k in range(1, 13):
        if k * f0 > 0.45 * sr: break
        m = (f > k * f0 * 0.97) & (f < k * f0 * 1.03); H.append(X[m].max())
    H = np.array(H); dB = 20 * np.log10(H / H.max() + 1e-9)
    cen = (f * X).sum() / X.sum()
    c = COL[p["material"]]
    ax.vlines(np.arange(1, len(H) + 1), -62, np.maximum(dB, -62), color=c, lw=3, capstyle="round")
    ax.set_title(f"{n}  ·  {f0:.0f} Hz\n{LAB[p['material']]}", fontsize=10, color="#0b0b0b")
    ax.set_xlim(0.3, 12.7); ax.set_ylim(-62, 3); ax.set_xticks([1, 4, 8, 12]); ax.set_facecolor("#fcfcfb")
    ax.grid(axis="y", color="#e4e3df", lw=0.6); ax.set_axisbelow(True)
    for s in ["top", "right", "left"]: ax.spines[s].set_visible(False)
    ax.tick_params(length=0, colors="#52514e")
    rows.append((n, p["material"], f0, cen, len(H), dB))
axes[0].set_ylabel("Level Relative To Strongest Harmonic (dB)", color="#52514e")
fig.supxlabel("Harmonic Number", fontsize=10, color="#52514e", y=0.03)
fig.suptitle("Harmonic Spectrum Of A Single Simulated Pluck, By String", fontsize=12, x=0.01, ha="left", color="#0b0b0b")
fig.tight_layout(rect=(0, 0.03, 1, 0.97)); fig.savefig(f"{_sw.task_output(HERE, 'out')}/timbre_spectra.png", dpi=160)
for n, m, f0, cen, nh, dB in rows:
    print(f"{n:3s} {m:26s} f0 {f0:7.1f}  centroid {cen:7.0f} Hz  centroid/f0 {cen/f0:5.1f}  H2 {dB[1] if nh>1 else float('nan'):6.1f} dB  H3 {dB[2] if nh>2 else float('nan'):6.1f} dB")
