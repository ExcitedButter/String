"""summary of a dry run: hand vs table / hand vs hand / held cards per phase, joint speeds per phase. usage: dryrep.py <run>"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, sys, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import cpt_paths as CPT   # runs root
R_ = os.path.join(CPT.ROOT, "runs")
run = sys.argv[1]; r = _sw.load_json('%s/%s/clearance.json' % (R_, run)); seen = set()
for x in r:
    ph = x['phase'].split(':')[-1]
    key = (x['part'] if x['part'] in ('left_hand',) or x['part'].startswith('held') else 'hand', x['obj'], ph)
    if key in seen: continue
    seen.add(key)
    if (x['obj'] in ('table', 'right_hand', 'partner') or x['part'].startswith('held')) and x['mm'] < 6: print('  %7.2f %-16s %-10s %-14s f%d' % (x['mm'], x['part'], x['obj'], x['phase'], x['frame']))
bad = [x for x in r if x['mm'] < 0.3 and not (x['part'].endswith('_tip') and x['obj'] in ('A0', 'B0') and x['phase'].split(':')[-1] in ('close', 'squeeze', 'settle', 'raise', 'lift', 'carry', 'down', 'steady', 'lower', 'dwell', 'lean', 'dwell2', 'open'))]
print('UNEXPECTED < 0.3 mm:'); [print('  %7.2f %s %s %s f%d' % (x['mm'], x['part'], x['obj'], x['phase'], x['frame'])) for x in bad[:25]]
z = np.load('%s/%s/motion.npz' % (R_, run), allow_pickle=True); Q = z['joint_q']; ph = json.loads(str(z['scene']))['phases']; v = np.abs(np.diff(Q, axis=0)) * 50
mx = {}
for nm, f0, f1 in ph:
    if f1 > f0: m = v[f0:f1].max(0); mx[nm] = max(mx.get(nm, 0), float(max(m[:6].max(), m[28:34].max())))
print('max arm joint speed per phase (rad/s):', {k: round(w, 1) for k, w in mx.items()})
