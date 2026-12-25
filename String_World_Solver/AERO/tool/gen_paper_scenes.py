#!/usr/bin/env python3
"""Generate the configs of the [Z25] experiments that the authors' assets support
(doc/paper-scenes-reproduction.md §1): rings (Fig. 3), ramen (Fig. 5), rods (Fig. 6),
momentum (Fig. 8), pig_fall (Fig. 13), roller (Fig. 14), funnel (Fig. 16).

  python3 tool/gen_paper_scenes.py [scene ...]      (default: all)

Writes app/config/paper_<scene>.json and, where a boundary is keyframed, the keyframe arrays
and generated meshes into asset/paper_assets/gen/."""
import json, os, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASSET = os.path.join(ROOT, "asset", "paper_assets")
GEN = os.path.join(ASSET, "gen")
os.makedirs(GEN, exist_ok=True)

def load_obj(p):
    V = []
    for l in open(p):
        if l.startswith("v "): V.append([float(t) for t in l.split()[1:4]])
    return np.array(V)

def base_config(name, frames, h, gravity, materials, bodies, colliders, planes, d_hat, kmin, mu_eps_v, save_every=1, stall_adaptations=0):
    return {
        "simulation": {"dt": h, "frames": frames, "gravity": gravity, "output_dir": "output/%s" % name,
                       "save_bgeo": True, "save_every": save_every},
        "materials": materials, "bodies": bodies, "colliders": colliders, "planes": planes,
        "contact": {"enable": True, "d_hat": d_hat, "epsilon": 1e-3, "K_min": kmin, "max_outer_iters": 500,
                    "decay_factor": 0.9, "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1,
                    "alpha_lower_bound": 1e-6,
                    "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": stall_adaptations},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                    "inversion_free": "auto", "self_collision_default": False,
                    "friction": {"enable": mu_eps_v is not None, "eps_v": (mu_eps_v if mu_eps_v else 1e-3), "normal_force": "paper"},
                    "drop_parallel_edge_pairs": False},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12, "batched": True},
                   "early_accept_velocity_tol": 0.0, "increment_velocity_tol": 0.0},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 2000,
                          "check_interval": 8, "graph": True, "fused": True, "fused_max_rows": 65536},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False},
    }

def body(name, file, material, scale, translation, friction, rotation=(0, 0, 0), velocity=(0, 0, 0), self_collision=False, dirichlet=None, move_to_origin=True):
    b = {"name": name, "type": "tet", "file": file, "material": material, "move_to_origin": move_to_origin,
         "scale": [scale] * 3, "rotation": list(rotation), "translation": list(translation),
         "initial_velocity": list(velocity), "thickness": 0.0, "friction": friction, "self_collision": self_collision}
    if dirichlet: b["dirichlet"] = dirichlet
    return b

def collider(name, file, scale, translation, friction, rotation=(0, 0, 0), motion=None):
    return {"name": name, "type": "tri", "file": file, "thickness": 0.0, "friction": friction,
            "scale": [scale] * 3 if np.isscalar(scale) else list(scale), "rotation": list(rotation),
            "translation": list(translation), "motion": motion}

def write(name, cfg):
    p = os.path.join(ROOT, "app", "config", "paper_%s.json" % name)
    json.dump(cfg, open(p, "w"), indent=1)
    print("wrote", os.path.relpath(p, ROOT))

# ---- Fig. 3: compressing chain rings ------------------------------------------------------
def rings():
    # rings_fine.mesh: 39.9 unit^3 -> the paper's 0.04 m^3 at scale 0.1 exactly; centre at the
    # origin after move_to_origin, extent 1.12 x 1.74 x 0.83 m. A cube boundary (12 triangles)
    # keyframed about the centre: side 1.9 m -> 0.06 m (215.9 cm^3) over 200 frames, held 20,
    # reopened to 1.9 m in 10 frames, then still until frame 400.
    F, h = 400, 0.02
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
    tris = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
    with open(os.path.join(GEN, "box.obj"), "w") as o:
        for s in signs: o.write("v %g %g %g\n" % tuple(0.5 * s))
        for t in tris: o.write("f %d %d %d\n" % tuple(i + 1 for i in t))
    side = np.empty(F + 1)
    for k in range(F + 1):
        if k <= 200: side[k] = 1.9 + (0.06 - 1.9) * k / 200.0
        elif k <= 220: side[k] = 0.06
        elif k <= 230: side[k] = 0.06 + (1.9 - 0.06) * (k - 220) / 10.0
        else: side[k] = 1.9
    kf = np.array([0.5 * s * signs for s in side])           # (F+1, 8, 3) about the origin
    np.save(os.path.join(GEN, "rings_box.npy"), kf)
    cfg = base_config("paper_rings", F, h, [0, -9.81, 0],
        {"rubber": {"model": "COR", "E": 1e5, "nu": 0.3, "density": 1000.0}},
        [body("rings", "paper_assets/rings_fine.mesh", "rubber", 0.1, [0, 0, 0], 0.0, self_collision=True)],
        [collider("box", "paper_assets/gen/box.obj", 1.9, [0, 0, 0], 0.0,
                  motion={"type": "keyframes", "file": "paper_assets/gen/rings_box.npy", "substeps": 1})],
        [], d_hat=2e-4, kmin=2, mu_eps_v=None)
    write("rings", cfg)

# ---- Fig. 5: ramen ----------------------------------------------------------------------
def ramen():
    # 25 noodles of noodle.mesh (6.06 units long) at scale 2 = 12 m, E 32 kPa, rho 100, in a
    # 5 x 5 grid 0.25 m apart above the bowl (bowl.obj at scale 2: rim radius 2 m, 1.6 m tall),
    # falling for 200 frames; two parallel chopsticks (chopstick2.obj, scale 2) descend into
    # the pile with their tips 0.8 m apart, close to 0.1 m (a bundle of the 0.085 m noodles
    # squeezed hard and held by friction), lift 4.5 m and open again. The first run closed to
    # 0.12 m and lifted nothing; the second closed to 0.04 m, which the stack of noodles
    # between the sticks cannot fit, and stalled at alpha = 0 at frame 301; the third closed to
    # 0.2 m, gripped (4.4 k pairs) but the bundle slid off the tilted sticks during the lift.
    F, h, s = 500, 0.02, 2.0
    bodies = []
    for i in range(5):
        for j in range(5):
            bodies.append(body("noodle_%02d" % (5 * i + j), "paper_assets/noodle.mesh", "noodle", s,
                               [0.25 * (i - 2), 8.0, 0.25 * (j - 2)], 0.1, self_collision=True))
    V = load_obj(os.path.join(ASSET, "chopstick2.obj")) * s      # tip at x = -0.51, y = 0.52
    tip = V[np.argmin(V[:, 0])]
    def stick_pos(k, zsign):
        # tip y: 6.0 -> 0.4 (frames 200-260), hold, 0.4 -> 5.0 (300-400); z half-gap: 0.4 -> 0.02 (260-300), 0.02 -> 0.4 (400-440)
        if k <= 200: y = 6.0
        elif k <= 260: y = 6.0 + (0.4 - 6.0) * (k - 200) / 60.0
        elif k <= 300: y = 0.4
        elif k <= 400: y = 0.4 + (5.0 - 0.4) * (k - 300) / 100.0
        else: y = 5.0
        if k <= 260: z = 0.4
        elif k <= 300: z = 0.4 + (0.05 - 0.4) * (k - 260) / 40.0
        elif k <= 400: z = 0.05
        elif k <= 440: z = 0.05 + (0.4 - 0.05) * (k - 400) / 40.0
        else: z = 0.4
        return np.array([0.3 - tip[0], y - tip[1], zsign * z])
    colliders = [collider("bowl", "paper_assets/bowl.obj", s, [0, 0, 0], 0.1)]
    for zsign, nm in ((1.0, "chopstick_a"), (-1.0, "chopstick_b")):
        kf = np.array([V + stick_pos(k, zsign) for k in range(F + 1)])
        np.save(os.path.join(GEN, "ramen_%s.npy" % nm), kf)
        colliders.append(collider(nm, "paper_assets/chopstick2.obj", s, list(stick_pos(0, zsign)), 0.1,
                                  motion={"type": "keyframes", "file": "paper_assets/gen/ramen_%s.npy" % nm, "substeps": 1}))
    cfg = base_config("paper_ramen", F, h, [0, -9.81, 0],
        {"noodle": {"model": "SNH", "E": 3.2e4, "nu": 0.3, "density": 100.0, "snh_lambda_reparam": True}},
        bodies, colliders, [{"point": [0, 0, 0], "normal": [0, 1, 0], "friction": 0.1}],
        d_hat=1e-3, kmin=6, mu_eps_v=1e-3, stall_adaptations=8)
    write("ramen", cfg)

# ---- Fig. 6: twisting rods ----------------------------------------------------------------
def rods():
    # four rod.mesh (2 m x 0.06 m) in a 2 x 2 bundle 3.2 cm off the x axis; the end slices
    # (1 % of the length) rotate about the bundle axis at +180 deg/s (x = -1) and -180 deg/s
    # (x = +1) for 30 s = 1500 frames; NH, E 1 MPa.
    F, h = 1500, 0.02
    bodies = []
    for i, (y, z) in enumerate([(0.032, 0.032), (0.032, -0.032), (-0.032, 0.032), (-0.032, -0.032)]):
        dir_ = [{"select": {"bbox_min": [0.0, 0.0, 0.0], "bbox_max": [0.01, 1.0, 1.0]},
                 "motion": {"type": "rotation", "axis": [1, 0, 0], "center": [-1.0, 0.0, 0.0], "deg_per_second": 180.0, "start_frame": 0, "end_frame": F}},
                {"select": {"bbox_min": [0.99, 0.0, 0.0], "bbox_max": [1.0, 1.0, 1.0]},
                 "motion": {"type": "rotation", "axis": [1, 0, 0], "center": [1.0, 0.0, 0.0], "deg_per_second": -180.0, "start_frame": 0, "end_frame": F}}]
        bodies.append(body("rod_%d" % i, "paper_assets/rod.mesh", "rod", 1.0, [0, y, z], 0.0, dirichlet=dir_))
    cfg = base_config("paper_rods", F, h, [0, -9.81, 0],
        {"rod": {"model": "NH", "E": 1e6, "nu": 0.3, "density": 1000.0}},
        bodies, [], [], d_hat=2e-4, kmin=2, mu_eps_v=None, save_every=5)
    write("rods", cfg)

# ---- Fig. 8: momentum conservation ----------------------------------------------------------
def momentum():
    # two pig.mesh (0.089 m tall, 0.167 m long, 0.32 kg), no gravity; pig A moves at 2.5 m/s
    # along its length (+z) into pig B 0.3 m away; mu 0.1.
    F, h = 60, 0.02
    bodies = [body("pig_a", "paper_assets/pig.mesh", "pig", 1.0, [0, 0, -0.15], 0.1, velocity=[0, 0, 2.5]),
              body("pig_b", "paper_assets/pig.mesh", "pig", 1.0, [0, 0, 0.15], 0.1)]
    cfg = base_config("paper_momentum", F, h, [0, 0, 0],
        {"pig": {"model": "SNH", "E": 1e6, "nu": 0.3, "density": 1000.0, "snh_lambda_reparam": True}},
        bodies, [], [], d_hat=1e-3, kmin=6, mu_eps_v=1e-3)
    write("momentum", cfg)

# ---- Fig. 13: pig falling -----------------------------------------------------------------
def pig_fall():
    # pig.mesh at 100 m/s onto a fixed plate (a frictional plane, mu 0.5), COR nu 0.49, E 100 kPa.
    F, h = 150, 0.02
    bodies = [body("pig", "paper_assets/pig.mesh", "pig", 1.0, [0, 1.0, 0], 0.5, velocity=[0, -100.0, 0], self_collision=True)]
    cfg = base_config("paper_pig_fall", F, h, [0, -9.81, 0],
        {"pig": {"model": "COR", "E": 1e5, "nu": 0.49, "density": 1000.0}},
        bodies, [], [{"point": [0, 0, 0], "normal": [0, 1, 0], "friction": 0.5}], d_hat=1e-3, kmin=6, mu_eps_v=1e-3)
    write("pig_fall", cfg)

# ---- Fig. 14: friction roller --------------------------------------------------------------
def roller():
    # Arm13K.mesh (151 units tall) at scale 0.011 = 1.66 m (1.40 m wide, inside the rollers'
    # 1.5 m length), E 10 MPa, dropped onto two roller.obj (1.5 m long along x, radius 0.25)
    # centred at z = +-0.30 (gap 0.1 m), rotating about x at 60 deg/s so that their tops move
    # into the gap (omega x r: the +z roller needs a negative rate about +x; the first run had
    # the signs reversed and the rollers threw the Armadillo off sideways); mu 0.1 everywhere.
    F, h = 300, 0.02
    # Upside down with its head already 0.1 m into a 0.3 m gap (rollers at z = +-0.40), legs
    # up as in the paper's middle panel, mu 0.5 (the table's value): the rollers then draw the
    # shoulders and torso through. Dropped standing (twice) or lying across a 0.1 m gap it was
    # thrown over one roller instead, since the body cannot enter a gap narrower than itself
    # and any asymmetry of contact drags it sideways.
    bodies = [body("armadillo", "paper_assets/Arm13K.mesh", "stiff", 0.011, [0, 0.98, 0], 0.5, rotation=(0, 0, 180), self_collision=True)]
    colliders = [collider("roller_a", "paper_assets/gen/roller_capped.obj", 1.0, [0, 0, 0.40], 0.5,
                          motion={"type": "rotation", "axis": [1, 0, 0], "center": [0, 0, 0.40], "deg_per_second": -60.0, "start_frame": 0, "end_frame": F}),
                 collider("roller_b", "paper_assets/gen/roller_capped.obj", 1.0, [0, 0, -0.40], 0.5,
                          motion={"type": "rotation", "axis": [1, 0, 0], "center": [0, 0, -0.40], "deg_per_second": 60.0, "start_frame": 0, "end_frame": F})]
    cfg = base_config("paper_roller", F, h, [0, -9.81, 0],
        {"stiff": {"model": "SNH", "E": 1e7, "nu": 0.3, "density": 1000.0, "snh_lambda_reparam": True}},
        bodies, colliders, [{"point": [0, -1.5, 0], "normal": [0, 1, 0], "friction": 0.5}], d_hat=1e-3, kmin=6, mu_eps_v=1e-3)
    write("roller", cfg)

# ---- Fig. 16: dolphin and funnel ------------------------------------------------------------
def funnel(substeps=1, speed=0.5, self_collision=True, name="funnel"):
    # funnel.obj (mouth radius 0.6 at x = -1.54 narrowing to a 0.05 tube by x = -0.7, tube to
    # x = 1.8), dolphin.mesh (2.4 m long, nose at +x, 1 m wide) placed with its nose 0.1 m into
    # the mouth; the tip is dragged along +x at 0.5 m/s for 12 s. Ten substeps per frame
    # (h = 2 ms): at h = 20 ms the drag moves the head 10 mm per step along the converging
    # wall, ten times the 1 mm contact target, and the anchor-linearized constraints then
    # admit only vanishing CCD steps (the outer loop hit its cap at alpha = 0 with or without
    # the stall rule); at 2 ms the per-step slide is of the order of the target and the loop
    # advances (the same lever as for the card shuffle, doc/card-shuffle-reproduction.md).
    n = substeps
    F, h = int(round(300 / speed)) * n, 0.02 / n      # 6 m of travel whatever the speed
    # The dolphin curves: move_to_origin centres its bounding box, and the 2 cm tip then sits
    # 0.200 m above and 0.038 m beside the axis, so the body is shifted by that to put the
    # dragged tip on the funnel axis. Six earlier set-ups used the offset from the vertex
    # centroid instead (0.142 / 0.053), left the tip 6 cm off the axis, and every one of them
    # stalled where the wall radius falls to 6 cm: the prescribed tip was driven through the
    # wall (a prescribed vertex against a collider has no free degree of freedom to resolve),
    # measured afterwards as 8 tip vertices 25 mm outside the wall.
    # The dragged slice must fit the 10 cm tube: the 2 cm tip (15 vertices, 4.7 cm across) does,
    # the 3.6 cm slice of the second run (5.7 cm across) stalled at the tube entrance.
    dir_ = [{"select": {"bbox_min": [0.9916, 0.0, 0.0], "bbox_max": [1.0, 1.0, 1.0]},
             "motion": {"type": "translation", "velocity": [speed, 0, 0], "start_frame": 0, "end_frame": F}}]
    bodies = [body("dolphin", "paper_assets/dolphin.mesh", "dolphin", 1.0, [-2.64, -0.200, -0.038], 0.0, dirichlet=dir_, self_collision=self_collision)]
    colliders = [collider("funnel", "paper_assets/funnel.obj", 1.0, [0, 0, 0], 0.0)]
    cfg = base_config("paper_" + name, F, h, [0, 0, 0],
        {"dolphin": {"model": "SNH", "E": 1e5, "nu": 0.3, "density": 1000.0, "snh_lambda_reparam": True}},
        bodies, colliders, [], d_hat=1e-3, kmin=2, mu_eps_v=None, stall_adaptations=8, save_every=n)
    write(name, cfg)

SCENES = {"rings": rings, "ramen": ramen, "rods": rods, "momentum": momentum, "pig_fall": pig_fall, "roller": roller, "funnel": funnel,
          "funnel_noself": lambda: funnel(substeps=10, self_collision=False, name="funnel_noself"),
          "funnel_slow": lambda: funnel(substeps=1, speed=0.1, name="funnel_slow")}
if __name__ == "__main__":
    names = sys.argv[1:] or list(SCENES)
    for n in names: SCENES[n]()
