#!/usr/bin/env python
"""Probe tasks on strings: one Sharpa fingertip (the right index of the harp bake, cut out as its own rigid collider) is moved
along a scripted path against a few strings, in scenes built so that the camera cannot tell the cases apart and the pad can.

  python gen_string_task.py <task>      writes assets/<task>/ (probe.obj, probe_kf.npy, hand_meta.json, motion.npz, strings.json),
                                        configs/<task>.json and assets/<task>/task.json (segments and captions for the clip)
Tasks: tension, thickness, count, vibration, loudness, two_strings, slip_off

Scene frame: strings run along z in the plane x = 0; the finger comes from +x with its pad facing -x and its tip pointing +y."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from String_World_Solver.Tactile.fem.hand import quat_R, read_obj
from String_World_Solver.Tactile.fem.tacmap import load_sensor_map
FEM = os.environ.get("STRING_WORLD_FEM", (_sw.FEM))
DT = 0.002
HARP = {s["name"]: s for s in _sw.load_json(f"{FEM}/asset/harp/harp_strings.json")["strings"]}


def R_to_quat(R):
    w = np.sqrt(max(1 + R[0, 0] + R[1, 1] + R[2, 2], 1e-12)) / 2
    return np.array([(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w])


def fingertip():
    """Right index fingertip of the harp bake in its elastomer frame (m): vertices (elastomer first), faces, vertex counts,
    the pad's centre on the collider and the world rotation that turns pad normal to -x, tip to +y."""
    meta = _sw.load_json(f"{FEM}/asset/harp/hand_meta.json"); L = meta["links"]["right"]
    V, F = read_obj(f"{FEM}/asset/harp/hand_right.obj"); kf = np.load(f"{FEM}/asset/harp/harp_play_hand_right_kf.npy", mmap_mode="r")
    z = np.load(f"{FEM}/asset/harp/motion.npz", allow_pickle=True); names = [str(n).split("/")[-1] for n in z["body_names"]]
    el = L["right_index_elastomer"]; dp = L["right_index_DP"]; idx = np.r_[np.arange(*el), np.arange(*dp)]
    q = z["body_q"][int(meta["first"]), names.index("right_index_elastomer")].astype(float)
    loc = (np.asarray(kf[0][idx], float) - q[:3] * 0.01) @ quat_R(q[3:7])
    remap = -np.ones(len(V), int); remap[idx] = np.arange(len(idx)); faces = remap[F[np.all(remap[F] >= 0, axis=1)]]
    P, N, valid = load_sensor_map("4F"); n = N[110:131, 110:131].reshape(-1, 3).mean(0); n /= np.linalg.norm(n)   # the pad is level where it touches
    a = np.array([0.0, -1.0, 0.0]); a -= (a @ n) * n; a /= np.linalg.norm(a); w = np.cross(a, n)      # tip direction, pad normal, width
    Rw = np.stack([[0, 1.0, 0], [-1.0, 0, 0], [0, 0, 1.0]], 1) @ np.stack([a, n, w], 1).T               # world <- elastomer
    assert abs(np.linalg.det(Rw) - 1) < 1e-9
    c = P[120, 120]; proj = (loc - c) - np.outer((loc - c) @ n, n)                                  # collider point over the pad's middle
    near = np.argsort(np.linalg.norm(proj, axis=1))[:6]; centre = c + n * np.max((loc[near] - c) @ n)
    return loc, faces, el[1] - el[0], dp[1] - dp[0], centre, Rw


def minjerk(a):
    a = np.clip(a, 0, 1); return a ** 3 * (10 - 15 * a + 6 * a * a)


def path(way):
    """Waypoints (t, x, y, z) of the pad's centre -> position per solver step, min-jerk between them ('lin' as 5th item: linear)."""
    T = way[-1][0]; n = int(round(T / DT)) + 1; t = np.arange(n) * DT; out = np.zeros((n, 3))
    for (t0, *p0), (t1, *p1) in zip(way[:-1], way[1:]):
        lin = len(p1) > 3 and p1[3] == "lin"; p0 = np.array(p0[:3], float); p1 = np.array(p1[:3], float)
        m = (t >= t0 - 1e-9) & (t <= t1 + 1e-9); s = (t[m] - t0) / max(t1 - t0, 1e-9)
        out[m] = p0 + (s if lin else minjerk(s))[:, None] * (p1 - p0)
    return out


def string(base, name, y, L, **over):
    s = dict(HARP[base]); s.update(name=name, p0=[0.0, y, 0.0], p1=[0.0, y, L], pickup=[1.0, 0.0, 0.0], n=min(int(round(L / 0.003)) + 1, 256))   # the string module's limit per string
    s.update(over); s["f0"] = float(np.sqrt(s["tension"] / s["mu"]) / (2 * L)); return s


def press(t, y, z, depth, t_in=0.25, hold=0.3, t_out=0.3, clear=0.006):
    return [(t, clear, y, z), (t + t_in, -depth, y, z), (t + t_in + hold, -depth, y, z), (t + t_in + hold + t_out, clear, y, z)], t + t_in + hold + t_out


def pluck(t, y, z, depth, t_in=0.25, hold=0.1, clear=0.03):
    """Press, then pull away within one solver step, faster than the string can follow (a string let go from 8 mm reaches
    12 m/s; a slower finger stays in its way and damps it), so the string is released cleanly and rings."""
    return [(t, 0.012, y, z), (t + t_in, -depth, y, z), (t + t_in + hold, -depth, y, z), (t + t_in + hold + DT, clear, y, z, "lin"), (t + t_in + hold + 0.2, 0.012, y, z)], t + t_in + hold + DT


def build(task):
    L = 0.6; zc = 0.3; way = []; seg = []; strings = []; note = ""; extra = {}
    if task == "tension":
        note = "Three strings that look the same, at 100, 200 and 400 N of tension, each pressed 4 mm."
        t = 0.1
        for k, T in enumerate((100.0, 200.0, 400.0)):
            y = (k - 1) * 0.03; strings.append(string("B3", "T%d" % T, y, L, tension=T))
            w, t1 = press(t, y, zc, 0.004); way += w; seg.append((t, t1, "Tension %d N" % T)); t = t1 + 0.2
    elif task == "thickness":
        note = "Three strings at the same tension (80 N), 0.5, 1.5 and 3.0 mm thick, each pressed 10 mm."
        t = 0.1
        for k, base in enumerate(("G7", "B3", "C1")):
            y = (k - 1) * 0.03; strings.append(string(base, "D%.1f" % (HARP[base]["radius"] * 2e3), y, L, tension=80.0))
            w, t1 = press(t, y, zc, 0.010); way += w; seg.append((t, t1, "Diameter %.1f mm" % (HARP[base]["radius"] * 2e3))); t = t1 + 0.2
    elif task == "count":
        note = "The fingertip sweeps across five strings 12 mm apart; each one crosses the pad in turn."
        ys = [(k - 2) * 0.012 for k in range(5)]; strings = [string("B3", "S%d" % (k + 1), y, L) for k, y in enumerate(ys)]
        way = [(0.1, 0.006, -0.055, zc), (0.3, -0.002, -0.055, zc), (1.5, -0.002, 0.045, zc, "lin"), (1.7, 0.006, 0.045, zc)]; seg = [(0.3, 1.5, "Sweep Across Five Strings")]
    elif task == "vibration":
        note = "Two identical bass strings. One is plucked and left ringing, then both are touched lightly, then the ringing one is damped."
        Lb = 1.0; zc = 0.5; strings = [string("C2", "Ringing", -0.03, Lb, tension=120.0), string("C2", "Silent", 0.03, Lb, tension=120.0)]
        r = strings[0]["radius"]; touch = r + 0.0005 - 0.0004                                        # pad surface 0.4 mm inside the contact shell of a string at rest
        w, t1 = pluck(0.1, -0.03, zc, 0.006); way += w; seg.append((0.1, t1, "Pluck The Left String"))
        way += [(t1 + 0.25, 0.012, 0.03, zc), (t1 + 0.45, touch, 0.03, zc), (t1 + 0.85, touch, 0.03, zc), (t1 + 1.0, 0.012, 0.03, zc)]; seg.append((t1 + 0.45, t1 + 0.85, "Touch The Silent String"))
        way += [(t1 + 1.2, 0.012, -0.03, zc), (t1 + 1.4, touch, -0.03, zc), (t1 + 1.8, touch, -0.03, zc)]; seg.append((t1 + 1.4, t1 + 1.8, "Touch The Ringing String"))
        way += [(t1 + 1.9, -0.002, -0.03, zc), (t1 + 2.4, -0.002, -0.03, zc), (t1 + 2.7, 0.012, -0.03, zc)]; seg.append((t1 + 1.8, t1 + 2.4, "Press To Damp It"))
        L = Lb
    elif task == "loudness":
        note = "The same string plucked three times, from 2, 4 and 8 mm of deflection."
        strings = [string("B3", "B3", 0.0, L)]; t = 0.1
        for d in (0.002, 0.004, 0.008):
            w, t1 = pluck(t, 0.0, zc, d); way += w; seg.append((t, t1, "Pluck From %d mm" % round(d * 1e3))); way.append((t1 + 0.7, 0.012, 0.0, zc)); t = t1 + 0.7
    elif task == "two_strings":
        note = "One press on two strings 7 mm apart, then the same press on a single string."
        strings = [string("B3", "PairA", -0.0035, L), string("B3", "PairB", 0.0035, L), string("B3", "Single", 0.05, L)]
        w, t1 = press(0.1, 0.0, zc, 0.004, hold=0.5); way += w; seg.append((0.1, t1, "Two Strings Under The Pad"))
        w2, t2 = press(t1 + 0.3, 0.05, zc, 0.004, hold=0.5); way += w2; seg.append((t1 + 0.3, t2, "One String Under The Pad"))
    elif task == "slip_off":
        note = "The pad presses a string and slides along it until the string runs off the fingertip."
        strings = [string("B3", "B3", 0.0, L)]
        way = [(0.1, 0.006, 0.004, zc), (0.35, -0.003, 0.004, zc), (0.5, -0.003, 0.004, zc), (1.3, -0.003, -0.020, zc, "lin"), (1.5, 0.006, -0.020, zc)]
        seg = [(0.1, 0.5, "Press"), (0.5, 1.3, "Slide: The String Moves Toward The Fingertip")]
    else:
        raise SystemExit("unknown task " + task)
    way = sorted(way, key=lambda w: w[0]); way.insert(0, (0.0,) + tuple(way[0][1:4])); way.append((way[-1][0] + 0.3,) + tuple(way[-1][1:4]))
    return dict(strings=strings, way=way, seg=seg, note=note, L=L, zc=zc)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("task"); a = ap.parse_args()
    b = build(a.task); A = f"{HERE}/assets/{a.task}"; os.makedirs(A, exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True)
    loc, faces, n_el, n_dp, centre, Rw = fingertip(); pos = path(b["way"]); frames = len(pos) - 1
    world0 = (loc - centre) @ Rw.T                                         # fingertip with the pad's centre at the origin
    kf = (world0[None] + pos[:, None, :]).astype(np.float32); np.save(f"{A}/probe_kf.npy", kf)
    with open(f"{A}/probe.obj", "w") as f:
        for p in kf[0]: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in faces: f.write("f %d %d %d\n" % tuple(t + 1))
    origin = (-centre) @ Rw.T                                               # where the elastomer frame's origin is
    bq = np.zeros((len(pos), 1, 7), np.float32); bq[:, 0, :3] = (origin + pos) * 100.0; bq[:, 0, 3:] = R_to_quat(Rw)
    np.savez(f"{A}/motion.npz", body_q=bq, body_names=np.array(["probe/right_index_elastomer"]), fps=1.0 / DT)
    json.dump({"first": 0, "last": frames, "fps": 1.0 / DT, "motion": "motion.npz",
               "links": {"right": {"right_index_elastomer": [0, int(n_el)], "right_index_DP": [int(n_el), int(n_el + n_dp)]}}}, open(f"{A}/hand_meta.json", "w"))
    json.dump({"_comment": "probe task %s" % a.task, "strings": b["strings"]}, open(f"{A}/strings.json", "w"), indent=1)
    base = _sw.load_json(f"{FEM}/app/config/harp_play.json")
    base["simulation"].update(frames=frames, save_every=1, checkpoint_every=0, output_dir=f"{_sw.FEM_OUTPUT}/tactile_task_{a.task}")
    base["colliders"] = [{"name": "probe_right", "type": "tri", "file": f"{A}/probe.obj", "thickness": 0.0, "friction": 0.3,
                          "motion": {"type": "keyframes", "file": f"{A}/probe_kf.npy", "substeps": 1}}]
    base["strings"].update(file=f"{A}/strings.json", colliders=["probe_right"])
    json.dump(base, open(f"{HERE}/configs/{a.task}.json", "w"), indent=1)
    json.dump({"task": a.task, "note": b["note"], "segments": b["seg"], "contact_z": b["zc"], "frames": frames, "dt": DT,
               "strings": [{"name": s["name"], "y": s["p0"][1], "radius": s["radius"], "tension": s["tension"], "f0": s["f0"]} for s in b["strings"]]}, open(f"{A}/task.json", "w"), indent=1)
    print("%s: %d steps (%.2f s), %d strings: %s" % (a.task, frames, frames * DT, len(b["strings"]), ", ".join("%s f0 %.0f Hz" % (s["name"], s["f0"]) for s in b["strings"])))


if __name__ == "__main__":
    main()
