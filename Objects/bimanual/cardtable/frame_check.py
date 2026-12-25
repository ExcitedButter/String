"""A-frame check at given steps (default: release, end of park, last): leans, feet, tops, A0-B0 min distance, zmin. usage: frame_check.py <run> [steps]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, sys, os, glob, re, numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import cpt_paths as CPT   # runs root
R_ = os.path.join(CPT.ROOT, 'runs')
run = sys.argv[1]; sim = '%s/%s/sim' % (R_, run)
ep = _sw.load_json('%s/%s/episode.json' % (R_, run)) if os.path.exists('%s/%s/episode.json' % (R_, run)) else None
avail = sorted(int(re.findall(r'(\d+)', os.path.basename(f))[0]) for f in glob.glob(sim + '/x_*.npy'))
if len(sys.argv) > 2: steps = [int(s) for s in sys.argv[2].split(',')]
else:
    ph = {p[0].split(':')[-1]: p for p in ep['phases']} if ep else {}
    steps = [ph['open'][1] * 10 if 'open' in ph else avail[-1], ph['park'][2] * 10 if 'park' in ph else avail[-1], avail[-1]]
for s in steps:
    s = min(avail, key=lambda q: abs(q - s)); X = np.load('%s/x_%d.npy' % (sim, s)).astype(float); out = []
    cards = {'A0': X[:165], 'B0': X[165:330]}
    for nm, V in cards.items():
        G = V.reshape(15, 11, 3); u = G[-1].mean(0) - G[0].mean(0); u /= np.linalg.norm(u)
        out.append('%s lean %5.1f foot x %6.1f top x %5.1f z %5.1f zmin %.2f' % (nm, np.degrees(np.arccos(u[2])), G[0].mean(0)[0] * 1e3, G[-1].mean(0)[0] * 1e3, G[-1].mean(0)[2] * 1e3, V[:, 2].min() * 1e3))
    d = cKDTree(cards['A0']).query(cards['B0'])[0].min() * 1e3
    print('step %5d | %s | A0-B0 min vertex dist %.2f mm' % (s, ' | '.join(out), d))
