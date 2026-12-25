#!/usr/bin/env python
"""Stage the 47 single-pluck simulations for the playable-harp page: trimmed WAVs + manifest (physical peak levels kept)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, wave, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = sys.argv[1]
os.makedirs(f"{OUT}/snd", exist_ok=True)
L = _sw.load_json(_sw.FEM + '/asset/harp/harp_layout.json')
man = []
for s in L["strings"]:
    n = s["name"]; w = wave.open(f"{_sw.task_output(HERE, 'out')}/av_pluck_{n}.wav"); sr = w.getframerate()
    x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)
    rep = _sw.load_json(f"{_sw.task_output(HERE, 'out')}/av_pluck_{n}_sound.json")
    on = int(np.argmax(np.abs(x) > 0.02 * np.abs(x).max())); a = max(0, on - int(0.004 * sr)); y = x[a:].copy()
    k = int(0.004 * sr); y[:k] = (y[:k] * np.linspace(0, 1, k)).astype(np.int16)          # no click at the trim
    o = wave.open(f"{OUT}/snd/{n}.wav", "wb"); o.setnchannels(1); o.setsampwidth(2); o.setframerate(sr); o.writeframes(y.tobytes()); o.close()
    man.append({"n": n, "f0": round(s["f0"], 2), "len": round(s["length_cm"], 1), "mat": s["material"].split()[0], "pa": round(rep["peak_pa"], 4), "dur": round(len(y) / sr, 2)})
json.dump(man, open(f"{OUT}/strings.json", "w"))
print(len(man), "strings; peak Pa range", min(m["pa"] for m in man), max(m["pa"] for m in man), "; onset trims ok")
