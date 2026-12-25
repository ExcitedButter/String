"""Replay of a real React pushT window in the String_World FEM solver, with the T driven along its tracked pose.
    replay.py SEG T0 T1 [--name NAME]     (after track_t.py, track_dense.py SEG T0 T1, edge_row.py SEG T0 T1 and export_real.py for SEG; times in s of the segment)

The T follows its pose tracked at 30 Hz from the three scene cameras (track_dense.py): every vertex is prescribed. (A free T,
replay_dynamic_T.py, drifted ~10 mm from the tracked one in 0.7 s and was then pinched between the two prescribed pads until the
solver stalled.) Each gel pad's bonded back follows the recorded orientation of its sensor and, across the gel face, the recorded
gel-centre position (OptiTrack pose, gel centre from T_gel_to_rigid, normal = sensor -y). Along the normal the recorded position is
off by several mm (calibration and tracking), more than the 3 mm gel, so it is not replayed: at each keyframe the pad is moved along
the normal until its undeformed face is DEPTH past the (prescribed) T (the gap measured on a 7 x 5 grid of the face), and DEPTH is
corrected by a force loop outside the solver: the run is cut into chunks of CH keyframes, each a restart from the last checkpoint,
and after each chunk DEPTH += (recorded force - solved force) / KC, at most DW per chunk, kept in [-1, 2] mm; where the recorded
force is below 0.2 N the pad is lifted off (DEPTH -> -1 mm). A chunk that fails or runs past TIMEOUT is retried with both pads
0.5 mm further out. The gel height is calibrated from the real tactile images (edge_row.py): each pad is moved along its image
y by one constant so that, over the window, the plane of the T's top face crosses the pad where the T's top edge shows in the real
frames (of the two image orientations, the one needing the smaller move). Each sensor's pose relative to the T is smoothed (sigma 0.1 s) before use, and the gap (sigma 0.06 s): the
relative pose carries the noise of both trackers, several mm, which made the gap and the force jump.
Writes out/<seg>/<name>/: sim.npz (t, R_<s>, g_<s>, n_<s>, w_<s>, depth_<s>, height_<s>, force_<s>, x_tee, ...)."""
import sys, os, json, subprocess, argparse, numpy as np
from scipy.spatial.transform import Rotation, Slerp
from scipy.ndimage import gaussian_filter1d
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{H}/.."); import gel   # noqa: E402
FEM = os.path.realpath(f"{H}/../../String_World_Solver/FEM"); DT, SUB, CH = 0.002, 10, 3; KC, DW = 4.0e4, 1.5e-4       # N/m; m per chunk
TIMEOUT, LIFT, DMAX = 600, -1.0e-3, 2.0e-3                                     # s per chunk; m
GEL = {"model": "SNH", "E": 1.5e5, "nu": 0.45, "density": 1050, "snh_lambda_reparam": True}; MU_GEL, MU_TABLE = 1.0, 0.25
PADS = dict(size=(0.0186, 0.0143), thick=0.003, cell=0.0005, sag=0.0003)         # a GelSight Mini's sensing area; x = the image's long axis
SMOOTH, SMOOTH_GAP = 5.0, 3.0                                                     # keyframes (20 ms): Gaussian sigma of the sensor pose relative to the T, and of the gap
IMG_X = {"L": np.array([0.85, 0.0, -0.53]), "R": np.array([0.92, 0.0, -0.39])}   # the image's long axis in the sensor body frame: the direction of the T's top edge where it shows level in the image (measured, 18 to 22 s of 2026-09-11/episode_002_seg01)


def tee_mesh(sz, cell=0.01):
    a, b, c, d, th = sz[:5]; seg = lambda lo, hi: np.linspace(lo, hi, max(1, int(round((hi - lo) / cell))) + 1)
    gx = np.unique(np.concatenate([seg(-a / 2, -d / 2), seg(-d / 2, d / 2), seg(d / 2, a / 2)])); gy = np.unique(np.concatenate([seg(-c, 0), seg(0, b)])); gz = seg(0, th)
    ids = -np.ones((len(gx), len(gy), len(gz)), int); V = []; T = []
    inside = lambda x, y: (y >= 0) or (abs(x) <= d / 2)
    def vid(i, j, k):
        if ids[i, j, k] < 0: ids[i, j, k] = len(V); V.append([gx[i], gy[j], gz[k]])
        return ids[i, j, k]
    for i in range(len(gx) - 1):
        for j in range(len(gy) - 1):
            if not inside((gx[i] + gx[i + 1]) / 2, (gy[j] + gy[j + 1]) / 2): continue
            for k in range(len(gz) - 1):
                cc = [vid(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
                for p in ((1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)): T.append([cc[0], cc[p[0]], cc[p[0] + p[1]], cc[7]])
    V = np.array(V); T = np.array(T); vol = np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]])); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]; return V, T


def rotz(a): c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def first_hit(o, n, sz, pose):
    """Distance along n from o to the T prism (its own frame via pose), marching; inf if none within 60 mm."""
    a, b, c, d, th = sz[:5]; R = rotz(pose[2]); s = np.arange(0, 0.06, 5e-5); P = ((o + s[:, None] * n) - [pose[0], pose[1], 0]) @ R
    ins = (P[:, 2] >= 0) & (P[:, 2] <= th) & (((np.abs(P[:, 0]) <= a / 2) & (P[:, 1] >= 0) & (P[:, 1] <= b)) | ((np.abs(P[:, 0]) <= d / 2) & (P[:, 1] >= -c) & (P[:, 1] <= 0)))
    return s[np.argmax(ins)] if ins.any() else np.inf


def face_gap(R, p, n, sz, pose, pad):
    """Smallest distance along n from the pad's undeformed face (a 7 x 5 grid) to the T; inf if the face is not over the T."""
    (x0, y0), (x1, y1) = pad.V[:, :2].min(0), pad.V[:, :2].max(0)
    G = np.array([[x, y, 0.0] for x in np.linspace(x0, x1, 7) for y in np.linspace(y0, y1, 5)]) @ R.T + p
    return min(first_hit(q - 0.03 * n, n, sz, pose) - 0.03 for q in G)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("seg"); ap.add_argument("t0", type=float); ap.add_argument("t1", type=float); ap.add_argument("--name", default="replay"); ap.add_argument("--gpu", default="0"); a = ap.parse_args()
    D = f"{H}/out/{a.seg.replace('/', '_')}"; O = f"{D}/{a.name}"; os.makedirs(O, exist_ok=True); real = np.load(f"{D}/real.npz"); trk = np.load(f"{D}/t_track.npz"); den = np.load(f"{D}/t_dense.npz"); sz = trk["sizes"].copy(); z0 = sz[5]
    cal = {S: json.load(open(f"{H}/data/pushT/calibration/epoch_2026-09-09/T_gel_to_rigid_{s}.json")) for s, S in (("left", "L"), ("right", "R"))}
    nk = int(round((a.t1 - a.t0) / (DT * SUB))) // CH * CH; tk = a.t0 + np.arange(nk + 1) * DT * SUB; tr = np.arange(len(real["force_L"])) / 30.0; pad = gel.Pad(**PADS)
    assert den["t"][0] <= a.t0 + 1e-6 and den["t"][-1] >= a.t1 - 1e-6, "track_dense.py must cover the window"
    tpose = np.stack([np.interp(tk, den["t"], den["pose_s"][:, i]) for i in range(3)], 1); Vt, Tt = tee_mesh(sz)
    tee_at = lambda k: Vt @ rotz(tpose[k, 2]).T + [tpose[k, 0], tpose[k, 1], 5e-5]; Xt = tee_at(0)
    Rk, gk, nrm, Fr, gap, w, dep, shift, flip_y = {}, {}, {}, {}, {}, {}, {}, {}, {}; edge = json.load(open(f"{D}/edge_rows.json"))
    for S in "LR":
        P = real[f"pose_{S}"]; rs = Slerp(tr, Rotation.from_quat(P[:, 3:]))(tk).as_matrix(); pos = np.stack([np.interp(tk, tr, P[:, i]) for i in range(3)], 1) - [0, 0, z0]
        g = pos + rs @ (np.array(cal[S]["gel_center_in_rigid_mm"]) / 1000); n = rs @ np.array([0, -1.0, 0]); u = rs @ (IMG_X[S] / np.linalg.norm(IMG_X[S])); u -= n * np.einsum("ki,ki->k", u, n)[:, None]; u /= np.linalg.norm(u, axis=1)[:, None]
        Z = np.stack([rotz(-tpose[k, 2]) for k in range(nk + 1)]); org = np.c_[tpose[:, :2], np.zeros(nk + 1)]      # to the T's frame, smooth there, and back:
        gT, nT, uT = (gaussian_filter1d(np.einsum("kij,kj->ki", Z, v), SMOOTH, axis=0, mode="nearest") for v in (g - org, n, u))   # the sensor's pose relative to the T is
        nT /= np.linalg.norm(nT, axis=1)[:, None]; uT -= nT * np.einsum("ki,ki->k", uT, nT)[:, None]; uT /= np.linalg.norm(uT, axis=1)[:, None]   # noisy in both trackers
        Zi = np.transpose(Z, (0, 2, 1)); g = np.einsum("kij,kj->ki", Zi, gT) + org; n = np.einsum("kij,kj->ki", Zi, nT); u = np.einsum("kij,kj->ki", Zi, uT)
        Rk[S] = np.stack([u, np.cross(-n, u), -n], 2); gk[S] = g; nrm[S] = n; Fr[S] = np.interp(tk, tr, real[f"force_{S}"])
        g0 = np.array([face_gap(Rk[S][k], g[k], n[k], sz, tpose[k], pad) for k in range(nk + 1)]); ey = Rk[S][:, :, 1]      # gel height from the real tactile images:
        pz = g[:, 2] + np.where(np.isfinite(g0), g0, 0) * n[:, 2]; m = (Fr[S] > 2.0) & (np.abs(ey[:, 2]) > 0.3)           # where the plane of the T's top face
        yg = np.median((sz[4] + 5e-5 - pz[m]) / ey[m, 2]); yr = (edge[S]["row"] - 0.5) * pad.size[1]                         # crosses the face (pad y), against
        shift[S], flip_y[S] = min(((yg - yr, 0), (yg + yr, 1)), key=lambda c: abs(c[0]))                                      # where the edge shows in the real image
        g = g + shift[S] * ey; gk[S] = g; print(S, "gel height from the real tactile images: edge at %.2f of the image height; pad moved %.1f mm along its y (image %s)" % (edge[S]["row"], shift[S] * 1000, "flipped" if flip_y[S] else "as is"), flush=True)
        gap[S] = np.array([face_gap(Rk[S][k], g[k], n[k], sz, tpose[k], pad) for k in range(nk + 1)])
        fin = np.isfinite(gap[S]); gap[S] = np.where(fin, gap[S], np.interp(np.arange(nk + 1), np.flatnonzero(fin), gap[S][fin]) - 0.005) if fin.any() else np.full(nk + 1, -0.005)
        gap[S] = gaussian_filter1d(gap[S], SMOOTH_GAP, mode="nearest")
        dep[S] = np.full(nk + 1, -3e-4)                                         # start just clear of the T; the loop presses in
        print(S, "face-to-T gap along the normal: median %.1f mm, p10 %.1f, p90 %.1f; face over the T at %d of %d keyframes; start depth %.2f mm" % (np.median(gap[S]) * 1000, np.percentile(gap[S], 10) * 1000, np.percentile(gap[S], 90) * 1000, fin.sum(), nk + 1, dep[S][0] * 1000), flush=True)
    name = f"gs_replay_{a.name}"; run = f"{FEM}/output/output/{name}"; subprocess.run(["rm", "-rf", run]); A = f"{O}/assets"; os.makedirs(A, exist_ok=True)
    pose = lambda S, k: (Rk[S][k], gk[S][k] + (gap[S][k] + dep[S][k]) * nrm[S][k])
    def keyframes(upto):
        for S in "LR":
            kf = np.stack([pad.V[pad.back] @ pose(S, min(k, upto))[0].T + pose(S, min(k, upto))[1] for k in range(nk + 1)]); np.save(f"{A}/pad{S}_kf.npy", kf)
        np.save(f"{A}/tee_kf.npy", np.stack([tee_at(min(k, upto)) for k in range(nk + 1)]))
    cfg = gel.solver_blocks(DT, 0, name, save_every=SUB); cfg["linear_solver"].update(rigid_coarse=False, rel_tol=1e-4); cfg["simulation"]["checkpoint_every"] = SUB * CH
    gel.write_mesh(f"{A}/tee.mesh", Xt, Tt); bodies = []
    for S in "LR":
        R0, p0 = pose(S, 0); gel.write_mesh(f"{A}/pad{S}.mesh", pad.V @ R0.T + p0, pad.T)
        bodies.append({"name": f"pad{S}", "type": "tet", "file": f"{A}/pad{S}.mesh", "material": "gel", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0],
                       "thickness": 0.0, "friction": MU_GEL, "self_collision": False, "dirichlet": [{"select": pad.back.tolist(), "motion": {"type": "keyframes", "file": f"{A}/pad{S}_kf.npy", "substeps": SUB}}]})
    bodies.append({"name": "tee", "type": "tet", "file": f"{A}/tee.mesh", "material": "tee", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": MU_TABLE, "self_collision": False,
                   "dirichlet": [{"select": list(range(len(Xt))), "motion": {"type": "keyframes", "file": f"{A}/tee_kf.npy", "substeps": SUB}}]})
    cfg.update({"materials": {"gel": GEL, "tee": {"model": "SNH", "E": 5e7, "nu": 0.35, "density": 1200}}, "bodies": bodies, "colliders": [], "planes": [],
                "contact_table": {"exclude": [["padL", "padR"]], "friction": [["padL", "tee", MU_GEL], ["padR", "tee", MU_GEL]]}})
    order = None; Fs = {S: np.zeros((nk + 1, 3)) for S in "LR"}; Hh = {S: np.zeros((nk + 1,) + pad.face.shape, np.float32) for S in "LR"}; xt = np.zeros((nk + 1, len(Xt), 3), np.float32); env = dict(os.environ, CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu)
    done = 0; nretry = 0
    for c in range(nk // CH):
        k0, k1 = c * CH, (c + 1) * CH; cfg["simulation"]["frames"] = k1 * SUB
        if c: cfg["simulation"]["restart"] = {"step": k0 * SUB, "positions": f"{run}/ckpt_x_{k0 * SUB}.npy", "velocities": f"{run}/ckpt_v_{k0 * SUB}.npy"}
        ok = False
        for attempt in range(3):
            keyframes(k1); json.dump(cfg, open(f"{O}/config.json", "w"))
            try:
                r = subprocess.run([f"{FEM}/build/release/cs_run", f"{O}/config.json"], cwd=FEM, env=env, stdout=open(f"{O}/solver.log", "a"), stderr=subprocess.STDOUT, timeout=TIMEOUT); ok = r.returncode == 0
            except subprocess.TimeoutExpired:
                ok = False
            if ok: break
            nretry += 1; print("chunk %d attempt %d failed; pads 0.5 mm further out" % (c, attempt), flush=True)
            for S in "LR": dep[S][k0 + 1:] -= 5e-4
        if not ok: print("giving up at chunk", c, "see", f"{O}/solver.log"); break
        if order is None:
            x0 = np.load(f"{run}/x_0.npy"); order = {S: gel.run_order(x0, pad.V @ pose(S, 0)[0].T + pose(S, 0)[1]) for S in "LR"}; order["tee"] = gel.run_order(x0, Xt)
        for k in range(k0 if c == 0 else k0 + 1, k1 + 1):
            X = np.load(f"{run}/x_{k * SUB}.npy"); xt[k] = X[order["tee"]]
            for S in "LR": R, p = pose(S, k); x = X[order[S]].astype(float); Fs[S][k] = pad.force(x, R, p, GEL); Hh[S][k] = pad.height(x, R, p)
        if k1 < nk:
            k2 = min(k1 + CH, nk)
            for S in "LR":
                if Fr[S][k2] < 0.2: d2 = max(LIFT, dep[S][k1] - 5e-4)
                else: d2 = np.clip(max(dep[S][k1], 0.0) + np.clip((Fr[S][k2] - Fs[S][k1, 2]) / KC, -DW, DW), LIFT, DMAX)
                dep[S][k1:k2 + 1] = dep[S][k1] + (d2 - dep[S][k1]) * np.arange(k2 - k1 + 1) / (k2 - k1); dep[S][k2:] = d2
        if c % 10 == 0: print("t %.2f s  " % (tk[k1] - a.t0) + "  ".join("%s recorded %.1f solved %.1f N depth %.2f mm" % (S, Fr[S][k1], Fs[S][k1, 2], dep[S][k1] * 1000) for S in "LR"), flush=True)
        done = k1
    w = {S: gap[S] + dep[S] for S in "LR"}
    np.savez_compressed(f"{O}/sim.npz", t=tk[:done + 1], t0=a.t0, sizes=sz, tee0=tpose[0], tee_pose=tpose[:done + 1], tee_rest=Vt, tee_tets=Tt, x_tee=xt[:done + 1], pad=json.dumps(PADS), **{f"shift_{S}": shift[S] for S in "LR"}, **{f"flip_y_{S}": flip_y[S] for S in "LR"},
                        **{f"{q}_{S}": v[S][:done + 1] for S in "LR" for q, v in (("R", Rk), ("g", gk), ("n", nrm), ("w", w), ("depth", dep), ("force_real", Fr), ("force", Fs), ("height", Hh))})
    print("wrote", f"{O}/sim.npz", "keyframes", done, "retries", nretry)


if __name__ == "__main__": main()
