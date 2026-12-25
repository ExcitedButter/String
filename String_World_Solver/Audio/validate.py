"""Checks of physaudio against closed-form results.   python validate.py"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import time, numpy as np
from String_World_Solver.Audio import physaudio as pa
# 1. free elastic sphere: lowest torsional mode w R / c_s = 2.501 (Lamb 1882), independent of Poisson's ratio
for mat, R in (("steel", 0.02), ("rubber", 0.025)):
    p, t = pa.sphere_mesh(R); t0 = time.time(); m = pa.fem_modes(p, t, mat, fmax=1e9 if mat == "steel" else 20000.0, tag="val_sphere_" + mat); M = pa.MATERIALS[mat]
    cs = np.sqrt(M["E"] / (2 * (1 + M["nu"])) / M["rho"]); f_exact = 2.501 * cs / (2 * np.pi * R)
    print(f"{mat} sphere R={R}: FEM first modes {np.round(m['f'][:6])} Hz, exact torsional {f_exact:.0f} Hz, error {100 * (m['f'][0] / f_exact - 1):+.1f}%  ({len(m['f'])} modes < 20 kHz, {time.time() - t0:.1f} s)")
    print("   decay rates 1/s:", np.round(m["d"][:3]), " radiation factors:", np.round(m["rad"][:8] / max(m["rad"].max(), 1e-30), 3))
# 2. plate fundamental
P = pa.Plate("hardwood_floor"); M = pa.MATERIALS["wood"]; D = M["E"] * 0.02 ** 3 / (12 * (1 - M["nu"] ** 2))
print("hardwood floor: f11 = %.1f Hz (formula %.1f), %d radiating modes < 16 kHz" % (P.w[0] / 2 / np.pi, np.pi / 2 * np.sqrt(D / (750 * 0.02)) * (1 / 1.2 ** 2 + 1 / 0.9 ** 2), len(P.w)))
# 3. Hertz: steel ball 1 cm radius on steel at 1 m/s -> about 0.1 ms scale; and the impact buffer carries the impulse
m = 7850 * 4 / 3 * np.pi * 0.01 ** 3; print("Hertz steel-steel, R 1 cm, 1 m/s: tau = %.1f us; rubber ball R 2.5 cm on wood at 3 m/s: %.2f ms" % (1e6 * pa.hertz_tau(m, 0.01, "steel", "steel", 1.0), 1e3 * pa.hertz_tau(0.07, 0.025, "rubber", "wood", 3.0)))
fs = 48000; x = pa.impact(0.2, 1.5e-3, 0.01, fs, fs, [lambda w: np.ones(len(w))]); print("impulse carried by the pulse: %.4f N s (0.2 asked), peak at %.2f ms" % (x.sum() / fs, 1e3 * np.argmax(x) / fs))
# 4. room: measured decay time of the reverberant impulse response
t0 = time.time(); room = pa.Room(fs); h = room.rir([0.5, 2.0, 0.5]); e = np.cumsum(h[0][::-1] ** 2)[::-1]; e = 10 * np.log10(e / e.max() + 1e-12)
i5, i25 = np.argmax(e < -5), np.argmax(e < -25); print("room 6x5x3, asked RT60 %.2f s: measured T20-based RT60 %.2f s; first reflection at %.1f ms; absorption %.2f; %.1f s per source" % (room.rt60, 3 * (i25 - i5) / fs, 1e3 * np.argmax(np.abs(h[0]) > 0) / fs, room.e_abs, time.time() - t0))
# 5. scaling of the room model: direct path of a source in mid-air must be 1 / r
import pyroomacoustics as pra
rm = pra.ShoeBox((6.0, 5.0, 3.0), fs=fs, materials=pra.Material(0.3), max_order=0); rm.add_source([4.0, 2.0, 1.5]); rm.add_microphone([2.0, 3.0, 1.2]); rm.compute_rir()
r = np.linalg.norm(np.array([4.0, 2.0, 1.5]) - [2.0, 3.0, 1.2]); print("room model direct path: peak %.4f, 1/r = %.4f" % (np.abs(rm.rir[0][0]).max(), 1 / r))
# 6. direct-to-reverberant level of a floor impact in the default room
from String_World_Solver.Audio.binaural import ear_filter
pl = pa.Plate("hardwood_floor"); src = pa.impact(0.2, 1.5e-3, 0.002, fs, fs, [lambda w: pl.H(w, (0.4, 0.4))])
for dist in (1.0, 2.0):
    p = dist * np.array([np.sin(1.0), np.cos(1.0), 0]); v = p - [0, 0, 1.4]; rr = np.linalg.norm(v)
    dry = np.stack([ear_filter(np.concatenate([src, np.zeros(fs // 2)]), v / rr, rr, e, fs)[0] for e in (np.array([-1.0, 0, 0]), np.array([1.0, 0, 0]))]); rv = room.reverb(src, p, dry.shape[1], on_floor=True)
    print("floor impact %.0f m away: direct-to-reverberant %.1f dB" % (dist, 10 * np.log10((dry ** 2).sum() / (rv ** 2).sum())))
