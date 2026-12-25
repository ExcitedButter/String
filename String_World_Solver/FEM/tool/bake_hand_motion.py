#!/usr/bin/env python
"""Bake a recorded hand motion (tool/ik/gen_*_motion.py -> <recording>.npz) into moving triangle colliders, one
vertex position per frame, for any task (the card shuffle's bake, tool/bake_hand_shuffle.py, assumes its phase names
and adds card-specific extras; this one does not):

  uv run python tool/bake_hand_motion.py --motion output/ik/<name>/motion.npz --out asset/<asset> [--first-phase P --last-phase Q]

Every hand link that carries a mesh (palm, thumb, four fingers; not the arm) is decimated by vertex clustering,
merged into one mesh per hand and transformed per frame by the recorded world link transform. Units go from the
rig's centimetres to metres; the rig frame is kept (z up, table z = 0). Output in asset/<asset>/:
  hand_left.obj / hand_right.obj        the mesh at the first baked frame
  hand_left_kf.npy / hand_right_kf.npy  float32 [frames, n, 3]
  hand_meta.json                        first / last frame, fps, phases, per-link vertex ranges, the recording's name
                                        (relative to the directory), its scene record (scene_cm) and the bake options
  motion.npz                            a copy of the recording (and cams.json next to it, when present)
"""
import argparse, json, os, shutil, sys
import numpy as np


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cluster(V, F, cell):
    key = np.floor(V / cell).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    W = np.zeros((len(cnt), 3)); np.add.at(W, inv, V); W /= cnt[:, None]
    G = inv[F]
    ok = (G[:, 0] != G[:, 1]) & (G[:, 1] != G[:, 2]) & (G[:, 0] != G[:, 2])
    G = G[ok]
    _, first = np.unique(np.sort(G, axis=1), axis=0, return_index=True)
    G = G[np.sort(first)]
    used = np.unique(G); remap = -np.ones(len(W), np.int64); remap[used] = np.arange(len(used))
    return W[used], remap[G]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--motion", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--first", type=int, default=-1, help="first baked frame (default: the start of --first-phase, else 0)")
    ap.add_argument("--last", type=int, default=-1, help="last baked frame (default: the end of --last-phase, else the recording's last)")
    ap.add_argument("--first-phase", default=None); ap.add_argument("--last-phase", default=None)
    ap.add_argument("--cell-tip", type=float, default=0.22, help="clustering cell (cm) of the distal links and the elastomer pads")
    ap.add_argument("--cell-palm", type=float, default=0.55, help="clustering cell (cm) of the palm")
    ap.add_argument("--cell", type=float, default=0.36, help="clustering cell (cm) of the other links")
    a = ap.parse_args()
    sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), d) for d in ("render", "robot")]
    import warp as wp
    wp.config.quiet = True
    from robot_scene import YamSharpaBench
    z = np.load(a.motion, allow_pickle=True)
    body_q = z["body_q"].astype(np.float64); names = [str(n) for n in z["body_names"]]
    ph = {str(n): (int(s0), int(s1)) for n, s0, s1 in zip(z["phase_names"], z["phase_start"], z["phase_end"])}
    if a.first < 0: a.first = ph[a.first_phase][0] if a.first_phase else 0
    if a.last < 0: a.last = ph[a.last_phase][1] if a.last_phase else len(body_q) - 1
    bench = YamSharpaBench(device="cpu", with_table=False)
    m = bench.model
    assert [str(n) for n in bench.body_labels] == names, "body order differs from the recording"
    sb = m.shape_body.numpy(); ss = m.shape_scale.numpy(); sx = m.shape_transform.numpy()
    frames = np.arange(a.first, a.last + 1)
    os.makedirs(a.out, exist_ok=True)
    snap = os.path.join(os.path.abspath(a.out), "motion.npz")
    if os.path.abspath(a.motion) != snap: shutil.copyfile(a.motion, snap)
    cams = os.path.join(os.path.dirname(os.path.abspath(a.motion)), "cams.json")
    if os.path.exists(cams): shutil.copyfile(cams, os.path.join(os.path.abspath(a.out), "cams.json"))
    meta = dict(first=int(a.first), last=int(a.last), fps=float(z["fps"]),
                phases=[dict(name=str(n), start=int(s), end=int(e)) for n, s, e in zip(z["phase_names"], z["phase_start"], z["phase_end"])],
                links={}, motion=os.path.basename(snap), scene_cm=json.loads(str(z["scene"])) if "scene" in z.files else {},
                bake=dict(cell_tip=a.cell_tip, cell_palm=a.cell_palm, cell=a.cell))

    def cell_for(link):
        if "elastomer" in link or link.endswith("_DP"): return a.cell_tip
        if "C_MC" in link: return a.cell_palm
        return a.cell
    for side in ("left", "right"):
        Vs, Fs, owner = [], [], []
        off = 0; ranges = {}
        for i in range(m.shape_count):
            link = names[sb[i]].split("/")[-1]
            if not link.startswith(side + "_"): continue
            if not any(t in link for t in ("hand_C_MC", "thumb_", "index_", "middle_", "ring_", "pinky_")): continue
            src = m.shape_source[i]
            V = np.asarray(src.vertices, dtype=np.float64) * ss[i]
            F = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3)
            V = V @ quat_R(sx[i][3:7]).T + sx[i][:3]
            Vd, Fd = cluster(V, F, cell_for(link))
            ranges[link] = [off, off + len(Vd)]
            Vs.append(Vd); Fs.append(Fd + off); owner += [int(sb[i])] * len(Vd); off += len(Vd)
        V = np.vstack(Vs); F = np.vstack(Fs); owner = np.array(owner)
        kf = np.empty((len(frames), len(V), 3), np.float32)
        for j, f in enumerate(frames):
            X = np.empty_like(V)
            for b in np.unique(owner):
                msk = owner == b
                X[msk] = V[msk] @ quat_R(body_q[f, b, 3:7]).T + body_q[f, b, :3]
            kf[j] = (X * 0.01).astype(np.float32)
        np.save(os.path.join(a.out, "hand_%s_kf.npy" % side), kf)
        with open(os.path.join(a.out, "hand_%s.obj" % side), "w") as o:
            for v in kf[0]: o.write("v %.7f %.7f %.7f\n" % tuple(v))
            for t in F: o.write("f %d %d %d\n" % tuple(t + 1))
        meta["links"][side] = ranges
        print("%s hand: %d links, %d vertices, %d triangles, keyframes %s (%.0f MB)" % (side, len(ranges), len(V), len(F), kf.shape, kf.nbytes / 1e6))
    json.dump(meta, open(os.path.join(a.out, "hand_meta.json"), "w"), indent=1)
    print("baked frames %d..%d of %s into %s" % (a.first, a.last, a.motion, a.out))


if __name__ == "__main__":
    main()
