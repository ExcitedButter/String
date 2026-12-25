"""Figure and table for String World vs MuJoCo on the three press tests (after the calib / probe_ball / probe_edge runs, read_run.py
on them, and mujoco_compare.py). Writes out/mujoco/compare.png and out/mujoco/summary.json."""
import os, sys, json, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{HERE}/.."); import gel   # noqa: E402
O = f"{HERE}/../out/mujoco"; TESTS = [("plate", "calib", "flat plate"), ("ball", "probe_ball", "4 mm radius ball"), ("edge", "probe_edge", "edge of a block (covers half)")]
SIZE = (0.018, 0.018); SHOW = 4                                                 # depth index shown as pictures: 0.5 mm


def sw(name):
    d = np.load(f"{HERE}/../out/{name}/tactile.npz"); t = d["t"]; idx = [int(np.argmin(np.abs(t - (0.3 + 0.5 * k - 0.02)))) for k in range(1, 9)]
    return d["force_L"][idx, 2], d["height_L"][idx]


fig = plt.figure(figsize=(15, 12.5)); summ = {}
cols = ["String World FEM gel", "MuJoCo A: rigid pad,\nrigid-penetration depth", "MuJoCo A: touch_grid\n(contact forces on taxels)", "MuJoCo B: flex gel\n(MuJoCo elasticity)"]
for r, (k, swn, label) in enumerate(TESTS):
    M = np.load(f"{O}/{k}.npz"); fS, hS = sw(swn); dep = M["depth"]
    ax = fig.add_subplot(len(TESTS), 5, 5 * r + 1)
    ax.plot(dep, fS, "o-", c="#2a6fdb", label="String World"); ax.plot(dep, M["force_A"], "s--", c="#d9822b", label="MuJoCo A"); ax.plot(dep, M["force_B"], "^-", c="#2e9e5b", label="MuJoCo B")
    ax.set_yscale("log"); ax.set_xlabel("pad pressed in (mm)"); ax.set_ylabel("normal force (N)"); ax.set_title(label, fontsize=10); ax.grid(alpha=0.3)
    if r == 0: ax.legend(fontsize=8)
    pics = [gel.gelsight_image(hS[SHOW], SIZE, px=240), gel.gelsight_image(M["height_A"][SHOW], SIZE, px=240), None, gel.gelsight_image(M["height_B"][SHOW], SIZE, px=240)]
    for c in range(4):
        a = fig.add_subplot(len(TESTS), 5, 5 * r + 2 + c)
        if c == 2: P = M["pressure_A"][SHOW]; a.imshow(P.T[::-1], cmap="magma", vmin=0, vmax=max(P.max(), 1e-9)); a.text(2, 37, "%d of 1600 taxels > 0" % (P > 0).sum(), color="w", fontsize=8)
        else: a.imshow(pics[c])
        a.set_xticks([]); a.set_yticks([])
        if r == 0: a.set_title(cols[c], fontsize=9)
    summ[k] = dict(depth_mm=dep.tolist(), force_string_world=np.round(fS, 3).tolist(), force_mujoco_A=np.round(M["force_A"], 3).tolist(), force_mujoco_B=np.round(M["force_B"], 3).tolist(),
                   max_indent_mm_at_0p5=dict(string_world=float(hS[SHOW].max() * 1e3), mujoco_A=float(M["height_A"][SHOW].max() * 1e3), mujoco_B=float(M["height_B"][SHOW].max() * 1e3)),
                   contact_area_mm2_at_0p5=dict(string_world=float((hS[SHOW] > 1e-5).mean() * 324), mujoco_A=float((M["height_A"][SHOW] > 1e-5).mean() * 324), mujoco_B=float((M["height_B"][SHOW] > 1e-5).mean() * 324)),
                   taxels_touch_grid=int((M["pressure_A"][SHOW] > 0).sum()), time_s=dict(mujoco_A=float(M["time_A"]), mujoco_B=float(M["time_B"])), mujoco_B_mesh=dict(vertices=int(M["nvert_B"]), tets=int(M["ntet_B"])), K_A=float(M["K_A"]))
fig.suptitle("Pressing the pad 0.1 to 0.8 mm onto three shapes; pictures at 0.5 mm, all drawn with the same image model", fontsize=12); fig.tight_layout(rect=(0, 0, 1, 0.97))
fig.savefig(f"{O}/compare.png", dpi=80); json.dump(summ, open(f"{O}/summary.json", "w"), indent=1); print(json.dumps(summ, indent=1))
