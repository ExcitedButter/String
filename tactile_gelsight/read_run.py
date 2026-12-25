#!/usr/bin/env python
"""Read a finished scene run: per saved frame and per pad, the indentation map of the gel face, the GelSight picture and the
force on the sensor window. Everything comes from the solver's saved positions and the run's own resolved_config.json.
    read_run.py pusht  ->  out/pusht/tactile.npz (t, height_<side> [frames, nx+1, ny+1] m, force_<side> [frames, 3] N pad frame, body states)"""
import json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import gel
from scenes import rotz
FEM = f"{HERE}/../String_World_Solver/FEM"


def main(name):
    run = f"{FEM}/output/output/gs_{name}"; rc = json.load(open(f"{run}/resolved_config.json")); sc = json.load(open(f"{HERE}/configs/gs_{name}.json"))["_scene"]; S = np.load(sc["scene_file"]); pad = gel.Pad(**sc["pad"])
    every = rc["simulation"]["save_every"]; n = rc["simulation"]["frames"] // every
    while not os.path.exists(f"{run}/x_{n * every}.npy"): n -= 1                # a run still going: what is saved so far
    x0 = np.load(f"{run}/x_0.npy"); mat = rc["materials"]["gel"]; out = dict(t=S["t"][:n + 1]); order = {}
    for s in sc["sides"]: order[s] = gel.run_order(x0, pad.V @ rotz(S[f"yaw{s}"][0]).T + S[f"p{s}"][0])
    for b in sc["bodies"]: order[b["name"]] = gel.run_order(x0, S[f"rest_{b['name']}"]); out[f"x_{b['name']}"] = np.zeros((n + 1, len(order[b["name"]]), 3), np.float32)
    for s in sc["sides"]: out[f"height_{s}"] = np.zeros((n + 1,) + pad.face.shape, np.float32); out[f"force_{s}"] = np.zeros((n + 1, 3)); out[f"shear_{s}"] = np.zeros((n + 1,) + pad.face.shape + (2,), np.float32)
    for k in range(n + 1):
        X = np.load(f"{run}/x_{k * every}.npy")
        for s in sc["sides"]:
            R = rotz(S[f"yaw{s}"][k]); p = S[f"p{s}"][k]; x = X[order[s]].astype(float); out[f"height_{s}"][k] = pad.height(x, R, p); out[f"force_{s}"][k] = pad.force(x, R, p, mat)
            out[f"shear_{s}"][k] = (pad.local(x[pad.face.ravel()], R, p)[:, :2] - pad.V[pad.face.ravel(), :2]).reshape(pad.face.shape + (2,))
        for b in sc["bodies"]: out[f"x_{b['name']}"][k] = X[order[b["name"]]]
    os.makedirs(f"{HERE}/out/{name}", exist_ok=True); np.savez_compressed(f"{HERE}/out/{name}/tactile.npz", **out); return out, sc, pad


if __name__ == "__main__":
    for nm in sys.argv[1:]:
        o, sc, pad = main(nm)
        for s in sc["sides"]:
            f = o[f"force_{s}"]; h = o[f"height_{s}"]; print(nm, s, "peak normal force %.2f N, peak shear force %.2f N, peak indentation %.3f mm, frames in contact %d / %d" % (f[:, 2].max(), np.linalg.norm(f[:, :2], axis=1).max(), h.max() * 1e3, (h.max((1, 2)) > 2e-5).sum(), len(h)))
