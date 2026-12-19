"""Numbers from a letter-into-envelope run (x_<step>.npy): python analyze_envelope.py <name> [--every 25]
Per sampled frame: mouth gape (front lip to back lip, max over the mouth and at the letter's two ends), the letter's depth below the
lip line (mm), the fraction of its area inside the pocket (between the two sheets and below the lip), its top edge relative to the lip,
its largest fold angle and edge strain, the envelope's displacement. Then a summary at the key times of the meta file."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
from scipy.spatial import cKDTree
import env_common as C
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--every", type=int, default=25); a = ap.parse_args()
HERE = SP.out("envelope"); run = os.path.join(HERE, a.name); meta = _sw.load_json(os.path.join(HERE, a.name + "_meta.json"))
g = np.load(os.path.join(meta["scene_dir"], "grids.npz"), allow_pickle=True); ne, nl = meta["n_env"], meta["n_letter"]
back, front, flap, LG, Fe, Fl, Ve0, Vl0, anchor = (g[k] for k in ("back", "front", "flap", "letter", "Fe", "Fl", "Ve", "Vl", "anchor"))
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m); dt = meta["dt"]
# letter: lumped areas, interior hinges, edges
e1, e2 = Vl0[Fl[:, 1]] - Vl0[Fl[:, 0]], Vl0[Fl[:, 2]] - Vl0[Fl[:, 0]]; ar = 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1); area = np.zeros(nl); np.add.at(area, Fl.ravel(), np.repeat(ar / 3, 3))
em = {}
for fi, t in enumerate(Fl):
    for i in range(3): em.setdefault(tuple(sorted((int(t[i]), int(t[(i + 1) % 3])))), []).append(fi)
hinges = np.array([v for v in em.values() if len(v) == 2]); edges = np.array(list(em.keys())); L0 = np.linalg.norm(Vl0[edges[:, 0]] - Vl0[edges[:, 1]], axis=1)
inner = np.ones(len(back), bool); inner[[0, -1]] = False      # mouth columns away from the seams
free_env = np.ones(ne, bool); free_env[anchor] = False
sheet_ids = np.unique(np.r_[back.ravel(), front.ravel()]); is_front = np.zeros(ne, bool); is_front[np.setdiff1d(front.ravel(), back.ravel())] = True


def normals(V, F):
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


def measure(step):
    X = np.load(os.path.join(run, "x_%d.npy" % step)).astype(np.float64); E_, L = X[:ne], X[ne:ne + nl]
    lipF, lipB = E_[front[:, -1]], E_[back[:, -1]]; gape = np.linalg.norm(lipF - lipB, axis=1)
    xl = lipB[:, 0]; o = np.argsort(xl); lipz = np.interp(L[:, 0], xl[o], np.minimum(lipF[:, 2], lipB[:, 2])[o])
    # between the sheets: on the pocket side of the nearest back-sheet vertex and of the nearest front-sheet vertex (y ordering in the local frame of the sheets)
    Bp, Fp = E_[back[1:-1, 1:].ravel()], E_[front[1:-1, 1:].ravel()]
    db, ib = cKDTree(Bp).query(L); df, jf = cKDTree(Fp).query(L)
    # sheet normals from the grids (back -> front direction)
    def grid_normal(G):
        P = E_[G]; tx = np.gradient(P, axis=0); tz = np.gradient(P, axis=1); n = np.cross(tz, tx); return (n / np.maximum(np.linalg.norm(n, axis=2, keepdims=True), 1e-12))[1:-1, 1:].reshape(-1, 3)
    nb, nf = grid_normal(back), grid_normal(front)          # both point toward -y at rest (x cross z = -y ... sign fixed below)
    sgn = np.sign((nb * np.array([0, -1.0, 0])).sum(1).mean()); nb *= sgn; nf *= sgn
    sb = ((L - Bp[ib]) * nb[ib]).sum(1); sf = ((L - Fp[jf]) * nf[jf]).sum(1)       # > 0: in front of that sheet (toward the robot)
    within_x = (L[:, 0] > xl.min()) & (L[:, 0] < xl.max())
    inside = (sb > 0) & (sf < 0) & (L[:, 2] < lipz) & within_x
    through = ((sb < -2e-4) | (sf > 2e-4)) & (L[:, 2] < lipz - 0.004) & within_x & (np.minimum(db, df) < 0.006)   # below the lip but outside the pocket's walls
    n = normals(L, Fl); cosang = np.clip((n[hinges[:, 0]] * n[hinges[:, 1]]).sum(1), -1, 1); fold = np.degrees(np.arccos(cosang)).max()
    strain = np.abs(np.linalg.norm(L[edges[:, 0]] - L[edges[:, 1]], axis=1) / L0 - 1).max()
    top = L[LG[:, -1]]; bot = L[LG[:, 0]]
    disp = np.linalg.norm(E_ - Ve0, axis=1)
    return dict(t=step * dt, gape_max=gape[inner].max() * 1e3, gape_x=xl[np.argmax(np.where(inner, gape, 0))] * 1e2, gape_l=np.interp(-C.LW / 2, xl[o], gape[o]) * 1e3, gape_r=np.interp(C.LW / 2, xl[o], gape[o]) * 1e3,
                gape_mid=np.interp(0.0, xl[o], gape[o]) * 1e3, depth=(C.ZL - bot[:, 2].min()) * 1e3, depth_mean=(C.ZL - bot[:, 2].mean()) * 1e3, top_above=(top[:, 2].max() - C.ZL) * 1e3,
                top_above_lip=(top[:, 2] - np.interp(top[:, 0], xl[o], np.minimum(lipF[:, 2], lipB[:, 2])[o])).max() * 1e3,
                inside=100 * area[inside].sum() / area.sum(), through=int(through.sum()), fold=fold, strain=100 * strain, env_max=disp[free_env].max() * 1e3,
                env_sheet=disp[sheet_ids][free_env[sheet_ids]].mean() * 1e3, lip_dy=(lipF[:, 1] - Ve0[front[:, -1], 1]).min() * 1e3, letter_y=(L[:, 1].mean() - C.YC) * 1e3, letter_x=L[:, 0].mean() * 1e3,
                letter_tilt=np.degrees(np.arctan2(bot[-1, 2] - bot[0, 2], bot[-1, 0] - bot[0, 0])))


rows = [measure(s) for s in steps[::a.every]]
if steps[-1] not in steps[::a.every]: rows.append(measure(steps[-1]))
print("%s: %d saved frames, last step %d (%.2f s of %.2f s)" % (a.name, len(steps), steps[-1], steps[-1] * dt, meta["total_time"]))
print("   t  | gape mm: max (at x cm)  mid  at letter ends L/R | letter: depth mm (mean)  top above lip mm  inside %  thru  fold deg  strain %  y mm  tilt deg | envelope: lip dy mm  sheets mean mm  max mm")
for r in rows:
    print("%5.2f | %5.1f (%+5.1f) %5.1f  %4.1f/%4.1f | %6.1f (%6.1f) %7.1f %6.1f %4d %6.1f %6.2f %6.1f %5.1f | %6.1f %6.2f %6.1f" % (
        r["t"], r["gape_max"], r["gape_x"], r["gape_mid"], r["gape_l"], r["gape_r"], r["depth"], r["depth_mean"], r["top_above_lip"], r["inside"], r["through"], r["fold"], r["strain"], r["letter_y"], r["letter_tilt"],
        r["lip_dy"], r["env_sheet"], r["env_max"]))
allr = [measure(s) for s in steps[::5]]
T = np.array([r["t"] for r in allr]); pick = lambda k: np.array([r[k] for r in allr])
summ = dict(name=a.name, last_t=float(T[-1]), final_inside_pct=rows[-1]["inside"], final_depth_mm=rows[-1]["depth"], final_top_above_lip_mm=rows[-1]["top_above_lip"], max_fold_deg=float(pick("fold").max()),
            max_strain_pct=float(pick("strain").max()), max_through=int(pick("through").max()), final_env_sheet_mean_mm=rows[-1]["env_sheet"], final_env_max_mm=rows[-1]["env_max"], gape_rest_mm=allr[0]["gape_max"])
if "t_low0" in meta:
    m = (T >= meta["t_low0"]) & (T <= meta["t_release"])
    if m.any(): summ.update(gape_max_during_insertion_mm=[float(pick("gape_max")[m].min()), float(pick("gape_max")[m].max())], gape_mid_during_insertion_mm=[float(pick("gape_mid")[m].min()), float(pick("gape_mid")[m].max())],
                            gape_at_letter_ends_min_mm=float(min(pick("gape_l")[m].min(), pick("gape_r")[m].min())), depth_at_release_mm=float(pick("depth")[m][-1]), inside_at_release_pct=float(pick("inside")[m][-1]))
st = os.path.join(run, "stats.csv")
if os.path.exists(st):
    S = np.genfromtxt(st, delimiter=",", names=True)
    if S.size > 1: summ.update(steps=int(S.size), wall_s=float(S["time_ms"].sum() / 1e3), ms_per_step=float(S["time_ms"].mean()), outer_max=int(S["outer_iters"].max()), solver_max_penetration_m=float(S["max_penetration"].max()), pairs_max=int((S["pairs_pt"] + S["pairs_ee"]).max()))
print(json.dumps(summ, indent=1)); json.dump(summ, open(os.path.join(HERE, a.name + "_summary.json"), "w"), indent=1)
