"""Time series of the tactile signals of a buckle episode, as the policy computes them, for every saved step."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os
import numpy as np
FING = ("thumb", "index", "middle"); SGN = dict(thumb=-1.0, index=1.0, middle=1.0)


def series(RUN):
    ep = _sw.load_json(os.path.join(RUN, "episode.json")); sg = np.load(os.path.join(RUN, "signals.npz")); t = sg["left_thumb_tip__t"]; out = dict(t=t); S = {}
    for s in ("left", "right"):
        S[s] = np.zeros((len(t), 3))
        for f in FING:
            L = "%s_%s_tip" % (s, f); F = sg[L + "__force"] - sg["free_" + L]; out["N_%s_%s" % (s, f)] = SGN[f] * F[:, 2]; S[s] += F; out["err_%s_%s" % (s, f)] = sg[L + "__error_mm"]
    ev = ep["events"]; h1 = [e for e in ev if e["kind"] == "hold_tare"]; h2 = [e for e in ev if e["kind"] == "touch"]
    t1 = h1[0]["t"] if h1 else 0.0; t2 = h2[0]["t"] if h2 else 1e9
    HL = np.where((t < t2)[:, None], np.array(h1[0]["SL"]) if h1 else 0.0, np.array(h2[0]["SL"]) if h2 else 0.0); HR = np.where((t < t2)[:, None], np.array(h1[0]["SR"]) if h1 else 0.0, np.array(h2[0]["SR"]) if h2 else 0.0)
    fL = -(S["left"] - HL); fR = S["right"] - HR; f = np.where((t < t2)[:, None], 0.5 * (fL + fR), fL); f[t < t1] = 0.0
    out.update(fx=f[:, 0], fy=f[:, 1], fz=f[:, 2], fLx=fL[:, 0], fRx=fR[:, 0], R=-f[:, 0], P=f[:, 0], t_hold=t1, t_touch=t2)
    return out, ep
