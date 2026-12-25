#!/usr/bin/env python
"""V3 — tear_the_bread (Method C of docs/bread_tear/DESIGN.md).

The dual YAM+Sharpa bench pinch-grasps a capsule loaf at both ends, lifts it
off the table, and pulls until the scored middle fractures. Prints the S1-S4
verdict table from the design doc; exit code 0 only on full pass.

    uv run python run_tear.py
    uv run python viz_coupling.py outputs/tear
    EGL_DEVICE=0 uv run python render_mesh.py outputs/tear \
        --cam-pos -20 115 40 --cam-target 0 30 8
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np
import warp as wp

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from coupling import HandColliderBC, RigToMPM, install_domain_guard
from engine_utils import save_data_at_frame
from mpm_solver_warp import MPM_Simulator_WARP
from robot_scene import (EETracker, KeyframeTrajectory, TopGraspTearTrajectory,
                         YamSharpaBench, build_second_hand, set_hand_groups,
                         sphere_state_for, track_with_table_clearance)
from check_ik_clearance import (ARCH, LOAF_C, LOAF_HL, LOAF_R, LOAF_SQ,
                                MARGIN, PIANO_SEED, X_END, Y_GRASP, Y_STAG,
                                Z_LOW, arm_tip)


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--n-grid", type=int, default=128)
    ap.add_argument("--dt", type=float, default=None,
                    help="substep (default: auto from CFL 0.3 at the sound "
                         "speed of the resolved material, like the paper's "
                         "bread; 1e-4 for non-cdmpm materials)")
    # loaf material. Default "cdmpm": CD-MPM style phase-field fracture with
    # tensile/compressive stress split -- broken material keeps compressive
    # integrity, so crumbs hold their shape. "bread": simpler strain-driven
    # damage that degrades the full stress. "plasticine" is the old recipe:
    # elastic body + pre-scored weak band.
    ap.add_argument("--material", choices=["cdmpm", "bread", "plasticine"],
                    default="cdmpm")
    ap.add_argument("--E", type=float, default=None,
                    help="Young's modulus (default: 160000 cdmpm -- the "
                         "CD-MPM paper's bread stiffness ratio E/(rho g L) "
                         "~ 180 mapped to our loaf; 4000 others)")
    ap.add_argument("--nu", type=float, default=None,
                    help="Poisson ratio (default: 0.4 cdmpm, matching the "
                         "CD-MPM paper's bread; 0.3 others)")
    ap.add_argument("--density", type=float, default=None,
                    help="kg/m^3 (default: 250 cdmpm -- real crumb is light, "
                         "and self-weight bending scales with it; 450 others)")
    ap.add_argument("--body-yield", type=float, default=None,
                    help="von Mises yield of the loaf body (default: 40000 "
                         "cdmpm; 1500 bread, 5000 plasticine). The paper's "
                         "bread is purely elastic, but its tongs pinch "
                         "gently -- our fingers sweep 4 cm deep, and a "
                         "purely elastic stiff loaf skids away across the "
                         "table instead of being gripped. 40 kPa is far "
                         "above the tear-band tension (no taffy; the crack "
                         "still opens via volumetric tension) yet the "
                         "kinematically driven fingers crush through it "
                         "and dig in, like crust cracking under a grip.")
    ap.add_argument("--score-yield", type=float, default=25.0)
    ap.add_argument("--score-layers", type=float, default=0.3)
    ap.add_argument("--softening", type=float, default=10000.0)
    # bread-material knobs
    ap.add_argument("--fracture-strain", type=float, default=0.18,
                    help="max principal log strain a particle survives")
    ap.add_argument("--strain-jitter", type=float, default=0.4,
                    help="relative +- spread of fracture strain (crumb "
                         "heterogeneity; seeds cracks physically)")
    ap.add_argument("--damage-rate", type=float, default=30.0,
                    help="1/s: how fast an over-stretched particle fails")
    # cdmpm knobs
    ap.add_argument("--psi-cr", type=float, default=300.0,
                    help="tensile energy threshold (J/m^3) before damage "
                         "starts. The reference has no threshold (damage "
                         "scales smoothly by alpha); ours stays small vs "
                         "alpha and mainly carries the tapered grip "
                         "protection")
    ap.add_argument("--fiber-jitter", type=float, default=0.5,
                    help="relative +- spread of 3D correlated strength noise "
                         "(~1.2 cm blobs, the gluten network): strong fibers "
                         "survive as strands across the tear while the weak "
                         "matrix fails")
    ap.add_argument("--damage-alpha", type=float, default=None,
                    help="softening energy scale: d_eq = H/(H+alpha) "
                         "(default: auto, sigma_c/(4 l0 (1-k)) with sigma_c "
                         "from a 1%% isotropic stretch and l0 = 1.4 cells -- "
                         "ZIRAN's bread pfPercent recipe, grid-dependent)")
    ap.add_argument("--damage-eta", type=float, default=0.005,
                    help="damage relaxation time (s); smaller = more brittle "
                         "(strands snap after a short draw), larger = ductile "
                         "gooey stringing")
    ap.add_argument("--rpic-damping", type=float, default=None,
                    help="0 = APIC (lively), 1 = RPIC (damped rotation-only "
                         "affine transfer), -1 = PIC (maximal damping; "
                         "default for cdmpm, matching the paper's bread "
                         "flip_pic_ratio = 0; 1.0 for others)")
    ap.add_argument("--grid-damping", type=float, default=0.9999,
                    help="per-substep grid velocity scale (<1 damps ringing)")
    ap.add_argument("--hand-friction", type=float, default=1.2)
    ap.add_argument("--table-z", type=float, default=0.10)
    ap.add_argument("--out", default="outputs/tear")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-every", type=int, default=1)
    ap.add_argument("--traj-file", default=None,
                    help="keyframe trajectory recorded with pose_studio.py; "
                         "replayed joint-space, grip flags drive the glue")
    # loaf placement/size overrides (rig meters); defaults = scripted scene
    ap.add_argument("--loaf-y", type=float, default=None)
    ap.add_argument("--loaf-r", type=float, default=None)
    ap.add_argument("--loaf-hl", type=float, default=None)
    ap.add_argument("--grip-margin", type=float, default=0.03,
                    help="unbreakable end zone starts at hl - this")
    ap.add_argument("--grip-yield", type=float, default=1e9,
                    help="von Mises yield inside the gripped end zones. "
                         "Keep rigid-plastic-free (1e9): letting the held "
                         "zone flow plastically lets the loaf squeeze out "
                         "of the glued grip (tested: it slips)")
    ap.add_argument("--settle-s", type=float, default=0.5,
                    help="gravity settling time before the trajectory starts "
                         "(raise for tall/soft loaves)")
    return ap.parse_args()


def fragment_stats(x, bond_r, min_frac=0.05, intact=None):
    """Connected components on the particle proximity graph.

    Returns (n_major, labels_of_major, all_labels): fragments holding at
    least `min_frac` of the particles count as major; the rest are crumbs.

    `intact` (bool mask): particles to include in the graph. Fully damaged
    particles are loose crumbs -- they lie where they fell, often in an
    unbroken trail between the torn halves, and must not count as a
    structural bond. Excluded particles get label -1.
    """
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    from scipy.spatial import cKDTree

    n_all = len(x)
    idx = np.flatnonzero(intact) if intact is not None else np.arange(n_all)
    xs = x[idx]
    tree = cKDTree(xs)
    pairs = tree.query_pairs(bond_r, output_type="ndarray")
    n = len(xs)
    if len(pairs):
        adj = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                         shape=(n, n))
        _, sub = connected_components(adj, directed=False)
    else:
        sub = np.arange(n)
    labels = np.full(n_all, -1)
    labels[idx] = sub
    ids, counts = np.unique(sub, return_counts=True)
    major = ids[counts >= min_frac * n_all]  # major = >=5% of the whole loaf
    return len(major), major, labels


def main():
    args = parse_args()
    wp.init()
    device = args.device
    frame_dt = 1.0 / 30.0
    # material defaults (cdmpm follows the CD-MPM paper's bread, see
    # docs/bread_tear/CDMPM_VERIFICATION.md for the parameter mapping)
    E = args.E if args.E is not None else \
        (160000.0 if args.material == "cdmpm" else 4000.0)
    nu = args.nu if args.nu is not None else \
        (0.4 if args.material == "cdmpm" else 0.3)
    density = args.density if args.density is not None else \
        (250.0 if args.material == "cdmpm" else 450.0)
    if args.rpic_damping is None:
        args.rpic_damping = -1.0 if args.material == "cdmpm" else 1.0
    if args.dt is None:
        if args.material == "cdmpm":
            # CFL 0.3 at the P-wave speed, as in the reference bread scene
            c_p = math.sqrt(E * (1.0 - nu)
                            / ((1.0 + nu) * (1.0 - 2.0 * nu)) / density)
            args.dt = 0.3 / args.n_grid / c_p
        else:
            args.dt = 1e-4
    substeps = max(1, round(frame_dt / args.dt))
    dx = 1.0 / args.n_grid
    spacing = dx / 2.0  # per_cell = 2

    # ------------------------------------------------------------- robot side
    bench = YamSharpaBench(device=device, hand_side="left")
    specs_l = bench.sphere_specs
    specs_r = build_second_hand(bench, bench.right)
    dp_l = np.array([s.label.endswith("_dp") for s in specs_l])
    dp_r = np.array([s.label.endswith("_dp") for s in specs_r])
    thumb_l = np.array([s.label.endswith("_dp") and "thumb" in s.label
                        for s in specs_l])
    thumb_r = np.array([s.label.endswith("_dp") and "thumb" in s.label
                        for s in specs_r])
    ik_l = EETracker(bench, iters=10, arm=bench.left)
    ik_r = EETracker(bench, iters=10, arm=bench.right)

    repo = os.path.dirname(os.path.abspath(__file__))
    qcal = np.load(os.path.join(repo, "calib", "home_joint_q.npz"))
    bench.joint_q[bench.left.dof_start:bench.left.dof_start + 6] = qcal["left_q"]
    bench.joint_q[bench.right.dof_start:bench.right.dof_start + 6] = qcal["right_q"]
    set_hand_groups(bench, bench.left, 0.0, 0.0)
    set_hand_groups(bench, bench.right, 0.0, 0.0)
    body_q = bench._fk()

    kf = (KeyframeTrajectory(args.traj_file, settle_s=args.settle_s)
          if args.traj_file else None)
    if kf is not None:
        traj = kf  # user-authored keyframes (pose_studio.py)
    else:
        # scripted piano grasp: palms cover the loaf ends, fingers arched,
        # descend, curl, thumbs clamp, lift, pull
        traj = TopGraspTearTrajectory(
            X_END, Y_GRASP, Z_LOW, y_stagger=Y_STAG, arch=ARCH,
            start_l=arm_tip(bench, bench.left, body_q),
            start_r=arm_tip(bench, bench.right, body_q),
        )

    # --------------------------------------------------------------- MPM side
    from run_mpm import lattice_capsule
    import torch

    loaf_y = args.loaf_y if args.loaf_y is not None else LOAF_C[1]
    loaf_r = args.loaf_r if args.loaf_r is not None else LOAF_R
    loaf_hl = args.loaf_hl if args.loaf_hl is not None else LOAF_HL
    rig_map = RigToMPM(workspace_center_xy=(LOAF_C[0], loaf_y),
                       table_z_mpm=args.table_z)
    center_dom = rig_map.points(np.array([LOAF_C[0], loaf_y,
                                          loaf_r * LOAF_SQ]))
    position, volume = lattice_capsule(
        tuple(center_dom), loaf_hl, loaf_r, args.n_grid, 1.0, device,
        axis=0, z_squash=LOAF_SQ, per_cell=2, jitter=0.5, seed=args.seed)
    n_particles = position.shape[0]
    solver = MPM_Simulator_WARP(n_particles=1, n_grid=args.n_grid,
                                grid_lim=1.0, device=device)
    solver.load_initial_data_from_torch(position, volume, n_grid=args.n_grid,
                                        grid_lim=1.0, device=device)
    body_yield = args.body_yield if args.body_yield is not None else \
        {"cdmpm": 40000.0, "bread": 1500.0, "plasticine": 5000.0}[args.material]
    if args.damage_alpha is not None:
        alpha = args.damage_alpha
    else:
        # ZIRAN's bread recipe: sigma_c = psi at a 1% isotropic stretch
        # (pfPercent = 0.01 -- the deviatoric part vanishes for isotropic
        # F, leaving psi_vol), softened over l0 ~ 1.4 grid cells:
        # alpha = sigma_c / (4 l0 (1-k)). Grid-dependent, like their l0.
        mu_ = E / (2.0 * (1.0 + nu))
        lam_ = E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu))
        kappa_ = 0.666666 * mu_ + lam_
        J_ = 1.01 ** 3
        sigma_c = kappa_ / 2.0 * ((J_ * J_ - 1.0) / 2.0 - math.log(J_))
        alpha = sigma_c / (4.0 * (1.4 / args.n_grid) * 0.998)
    # "broken" for the fragment gates: cdmpm damage is asymptotic and
    # g(0.75) ~ 5% residual stiffness is already loose crumb (with the
    # paper's soft alpha, stretched web material rides d = 0.75..0.9 and
    # must not count as a structural bond)
    dmg_thr = 0.75 if args.material == "cdmpm" else 0.99
    solver.set_parameters_dict(
        {"material": args.material, "E": E, "nu": nu,
         "density": density, "yield_stress": body_yield,
         "softening": args.softening, "damage_rate": args.damage_rate,
         "damage_alpha": alpha, "damage_eta": args.damage_eta,
         "rpic_damping": args.rpic_damping,
         "grid_v_damping_scale": args.grid_damping,
         "g": [0.0, 0.0, -9.8]},
        device=device,
    )
    solver.finalize_mu_lam_bulk(device=device)

    xs = solver.export_particle_x_to_torch()[:, 0].cpu().numpy()
    offset = np.abs(xs - center_dom[0])
    held = offset > max(loaf_hl - args.grip_margin, 0.02)  # gripped end zones
    if args.material in ("bread", "cdmpm"):
        # unbreakable, un-damageable gripped ends. Fracture comes from the
        # damage law with per-particle strength heterogeneity -- no scored
        # band across the middle.
        yield_stress = np.where(held, args.grip_yield, body_yield)
        rng = np.random.default_rng(args.seed + 1)
        # Crumb strength varies smoothly ALONG the loaf (~2 cm correlation,
        # the scale of real pore structure), plus fine iid grain. Correlated
        # variation gives one weakest cross-section: under the symmetric
        # two-handed pull, the first crack there sheds the load and wins --
        # iid noise alone averages out over a cross-section and the loaf
        # breaks at both grip edges at once, dropping the middle.
        half_span = loaf_hl + loaf_r
        n_knots = max(int(2.0 * half_span / 0.02), 4)
        knots_x = np.linspace(center_dom[0] - half_span,
                              center_dom[0] + half_span, n_knots)
        noise = np.interp(xs, knots_x, rng.uniform(-1.0, 1.0, n_knots))
        hetero = (1.0 + args.strain_jitter * noise) * \
                 (1.0 + 0.1 * rng.uniform(-1.0, 1.0, len(xs)))
        if args.fiber_jitter > 0:
            # 3D correlated strength blobs (~1.2 cm): the gluten network.
            # Strong blobs survive as fibrous strands bridging the tear
            # while the weak matrix around them fails.
            p3 = solver.export_particle_x_to_torch().cpu().numpy()
            cell = 0.012 * rig_map.scale  # 1.2 cm in domain units
            lo3 = p3.min(axis=0) - cell
            ijk = (p3 - lo3) / cell
            dims3 = np.ceil(ijk.max(axis=0)).astype(int) + 2
            field = rng.uniform(-1.0, 1.0, tuple(dims3))
            i0 = np.floor(ijk).astype(int)
            fr3 = ijk - i0
            fiber = np.zeros(len(p3))
            for dx3 in (0, 1):
                for dy3 in (0, 1):
                    for dz3 in (0, 1):
                        w3 = (np.abs(1 - dx3 - fr3[:, 0])
                              * np.abs(1 - dy3 - fr3[:, 1])
                              * np.abs(1 - dz3 - fr3[:, 2]))
                        fiber += w3 * field[i0[:, 0] + dx3, i0[:, 1] + dy3,
                                            i0[:, 2] + dz3]
            hetero *= 1.0 + args.fiber_jitter * fiber
        # Grip protection is TAPERED, not a hard mask: a sharp threshold
        # jump at the held-zone edge acts as a clamped-edge stress
        # concentrator -- the loaf then cracks just inboard of BOTH grips
        # (symmetric trajectory) and drops the middle. A ~3 cm smoothstep
        # ramp removes the singular edge so the weakest cross-section from
        # the heterogeneity field decides where the single crack goes.
        o0 = max(loaf_hl - args.grip_margin, 0.02)
        s = np.clip((offset - o0) / 0.03, 0.0, 1.0)
        s = s * s * (3.0 - 2.0 * s)
        # Protect what the hands actually TOUCH at the grasp keyframe, not
        # just the x-axis end zones: fingers indenting a stiff loaf 4 cm
        # put the surface ring around each fingertip in hoop tension
        # (dilating, so the crack-closure gate admits it), and with the
        # paper's soft alpha the whole gripped surface shreds and the
        # hands slide off. The un-touched material -- between the thumbs
        # and between thumb and finger arcs -- stays breakable, so the
        # tear still runs there.
        touch = np.zeros(len(xs), dtype=bool)
        if args.traj_file:
            kd = np.load(args.traj_file)
            gi = int(np.argmax(kd["grip"].any(axis=1)))
            q_save = bench.joint_q.copy()
            l_sl = slice(bench.left.dof_start, bench.left.dof_start + 6)
            r_sl = slice(bench.right.dof_start, bench.right.dof_start + 6)
            bench.joint_q[l_sl] = kd["left_q"][gi]
            bench.joint_q[r_sl] = kd["right_q"][gi]
            set_hand_groups(bench, bench.left,
                            kd["fingers"][gi][0], kd["thumb"][gi][0])
            set_hand_groups(bench, bench.right,
                            kd["fingers"][gi][1], kd["thumb"][gi][1])
            cT, rT = sphere_state_for(specs_l + specs_r, bench._fk())
            cT = rig_map.points(cT)
            rT = rig_map.lengths(rT)
            p3a = solver.export_particle_x_to_torch().cpu().numpy()
            for c_, r_ in zip(cT, rT):
                touch |= np.linalg.norm(p3a - c_, axis=1) < r_ + 0.012
            bench.joint_q[:] = q_save
            set_hand_groups(bench, bench.left, 0.0, 0.0)
            set_hand_groups(bench, bench.right, 0.0, 0.0)
            print(f"[tear] grasp-contact protection: {touch.sum()} particles")
        # The taper must reach ABSOLUTE protection (x1e6 at full depth,
        # exponential so there is still no hard edge), not a fixed multiple
        # of psi_cr: with the paper's small psi_cr and soft alpha, a x31
        # taper leaves the "protected" ends barely stronger than the
        # tearing energy, and the glued plug tears out of the loaf.
        if args.material == "bread":
            frac = args.fracture_strain * hetero * np.power(10.0, 4.0 * s)
            frac = np.where(touch, 1e6, frac)
            solver.mpm_model.fracture_strain = wp.from_numpy(
                frac.astype(np.float32), dtype=float, device=device)
        else:  # cdmpm: heterogeneity on the tensile energy threshold
            psi = args.psi_cr * hetero * np.power(10.0, 6.0 * s)
            psi = np.where(touch, 1e12, psi)
            solver.mpm_model.psi_cr = wp.from_numpy(
                psi.astype(np.float32), dtype=float, device=device)
    else:
        # per-particle yield: scored band across the middle, unbreakable grips
        score_hw = args.score_layers * spacing
        ramp = np.clip((offset - score_hw) / (2.0 * score_hw), 0.0, 1.0)
        yield_stress = args.score_yield + (body_yield - args.score_yield) * ramp
        yield_stress = np.where(held, 1e9, yield_stress)
    solver.mpm_model.yield_stress = wp.from_numpy(
        yield_stress.astype(np.float32), dtype=float, device=device)

    install_domain_guard(solver)
    n_spheres = len(specs_l) + len(specs_r)
    bc = HandColliderBC(solver, max_spheres=n_spheres + 8,
                        friction=args.hand_friction, sticky=False,
                        device=device)
    solver.add_surface_collider((0.5, 0.5, args.table_z), (0.0, 0.0, 1.0),
                                "friction", 0.6)
    print(f"[tear] {n_particles} particles, grid {args.n_grid}^3, "
          f"{substeps} substeps, {traj.n_frames} frames")

    # ------------------------------------------------------------------- loop
    os.makedirs(args.out, exist_ok=True)
    prev_centers = None
    contact_frame = None
    engaged = {"l": False, "r": False}
    # contact-aware closing on BOTH channels: the curling fingers freeze
    # when their tips reach the table or the bread; the thumb freezes when
    # its pad presses the loaf (= engagement). Nothing closes through
    # material.
    fingers_h = {"l": 0.0, "r": 0.0}
    fingers_stop = {"l": False, "r": False}
    thumb_h = {"l": 0.0, "r": 0.0}
    close_rate = frame_dt / 0.6
    z_off = {"l": 0.0, "r": 0.0}
    # press-down: while clamping without contact, keep lowering the hand
    # (the clearance projection still guards the table) until the thumb
    # presses the bread — robust to target mis-tuning and finger-floor
    # interactions that would otherwise hold the thumb too high
    z_press = {"l": 0.0, "r": 0.0}

    def traj_targets(key):
        return traj.targets_l if key == "l" else traj.targets_r
    log = {"centroid": [], "clear": [], "sep": [], "tcp_l": [], "tcp_r": [],
           "engaged": [], "n_major": []}
    cen0 = None
    t0 = time.time()
    # lead-in: joint-lerp from home into the piano basin (palms nearly
    # horizontal over the loaf); position-only IK then stays in the basin
    seed = np.load(PIANO_SEED)
    lead_n = int(2.0 * traj.fps)
    sl_l = slice(bench.left.dof_start, bench.left.dof_start + 6)
    sl_r = slice(bench.right.dof_start, bench.right.dof_start + 6)
    q_home = {"l": bench.joint_q[sl_l].copy(), "r": bench.joint_q[sl_r].copy()}
    ik_l.iters = ik_r.iters = 120
    for f in range(traj.n_frames):
        if kf is not None:
            # user-authored keyframe replay: joints and hand channels come
            # straight from the recording; grip flags drive engagement
            bench.joint_q[sl_l] = kf.left_q[f]
            bench.joint_q[sl_r] = kf.right_q[f]
            set_hand_groups(bench, bench.left, kf.fingers[f, 0], kf.thumb[f, 0])
            set_hand_groups(bench, bench.right, kf.fingers[f, 1], kf.thumb[f, 1])
            body_q = bench._fk()
            cS, rS = sphere_state_for(specs_l + specs_r, body_q)
            cl_l = cl_r = float((cS[:, 2] - rS).min())
            for key, idx in (("l", 0), ("r", 1)):
                if bool(kf.grip[f, idx]) != engaged[key]:
                    engaged[key] = bool(kf.grip[f, idx])
                    print(f"[tear] hand {key} grip "
                          f"{'ON' if engaged[key] else 'OFF'} at frame {f}")
        else:
            thumb_cmd = float(traj.thumb[f])
            fingers_cmd = float(traj.fingers[f])
            for key, arm in (("l", bench.left), ("r", bench.right)):
                if not fingers_stop[key]:
                    fingers_h[key] = min(fingers_h[key] + close_rate, fingers_cmd)
                if not engaged[key]:
                    thumb_h[key] = min(thumb_h[key] + close_rate, thumb_cmd)
                set_hand_groups(bench, arm, fingers_h[key], thumb_h[key])
        if kf is not None:
            pass
        elif f < lead_n:
            a = (f + 1) / lead_n
            a = a * a * (3.0 - 2.0 * a)
            bench.joint_q[sl_l] = q_home["l"] + a * (seed["left_q"] - q_home["l"])
            bench.joint_q[sl_r] = q_home["r"] + a * (seed["right_q"] - q_home["r"])
            body_q = bench._fk()
            cl_l = cl_r = 1.0  # hands high during the lerp
        else:
            for key in ("l", "r"):
                if not engaged[key] and traj.phase[f] in ("clamp", "settle"):
                    z_press[key] = max(z_press[key] - 0.0015, -0.06)
            tgt_l = traj.targets_l[f] + np.array([0.0, 0.0, z_off["l"] + z_press["l"]])
            tgt_r = traj.targets_r[f] + np.array([0.0, 0.0, z_off["r"] + z_press["r"]])
            body_q, _, cl_l = track_with_table_clearance(
                ik_l, bench, specs_l, tgt_l, margin=MARGIN)
            body_q, _, cl_r = track_with_table_clearance(
                ik_r, bench, specs_r, tgt_r, margin=MARGIN)
            ik_l.iters = ik_r.iters = 10

        cL, rL = sphere_state_for(specs_l, body_q)
        cR, rR = sphere_state_for(specs_r, body_q)
        centers = np.vstack([cL, cR])
        radii = np.concatenate([rL, rR])
        d = np.linalg.norm(cL[:, None, :] - cR[None, :, :], axis=2)
        sep = float((d - rL[:, None] - rR[None, :]).min())

        # particle positions (rig meters) for contact & engagement tests
        x_dom = solver.export_particle_x_to_torch().cpu().numpy()
        x_rig = (x_dom - rig_map.offset) / rig_map.scale
        from scipy.spatial import cKDTree
        tree = cKDTree(x_rig)
        gap = tree.query(centers)[0] - radii  # sphere-surface -> material
        if contact_frame is None and gap.min() < 0.5 * dx:
            contact_frame = f
            cen0 = x_dom.mean(axis=0)
            print(f"[tear] first contact at frame {f}")

        # finger freeze: curling fingers stop at the table floor or on the
        # bread ("bend the fingers until touch the table")
        for key, dp, cH, rH, th in (("l", dp_l, cL, rL, thumb_l),
                                    ("r", dp_r, cR, rR, thumb_r)):
            if kf is None and not fingers_stop[key] and traj.phase[f] in \
                    ("curl", "clamp", "settle", "lift", "pull", "hold"):
                fdp = dp & ~th
                gap = tree.query(cH[fdp])[0] - rH[fdp]
                # "curl until the fingers touch the table" is enforced by
                # the clearance projection: the tips ride the 5 mm floor
                # while the wrist descends through the curl. Freeze only
                # when pressed into the bread — brushing its face must not
                # stop the curl (the tips slide along it).
                if gap.min() < -0.004:
                    fingers_stop[key] = True
                    print(f"[tear] hand {key} fingers stopped at frame {f} "
                          f"(curl {fingers_h[key]:.2f}, pressed on bread)")

        # engagement: the clamp is commanded + this hand's THUMB pad pressed
        # onto the loaf top (which also freezes that thumb — a held clamp)
        for key, dp, cH, rH, th in (("l", dp_l, cL, rL, thumb_l),
                                    ("r", dp_r, cR, rR, thumb_r)):
            if kf is None and not engaged[key] and traj.phase[f] in \
                    ("clamp", "settle", "lift", "pull", "hold") \
                    and thumb_h[key] > 0.35:
                pad_gap = tree.query(cH[th])[0] - rH[th]
                if pad_gap.min() < 0.001:  # thumb pressed to the surface
                    engaged[key] = True
                    arm = bench.left if key == "l" else bench.right
                    # the clearance projection may have held the hand higher
                    # than commanded; rebase this hand's remaining z-targets
                    # on the ACHIEVED clamp height so lift/pull are real
                    z_off[key] = (arm_tip(bench, arm, body_q)[2]
                                  - traj_targets(key)[f][2])
                    z_press[key] = 0.0  # folded into z_off
                    print(f"[tear] hand {key} engaged at frame {f} "
                          f"(thumb frozen at {thumb_h[key]:.2f}, "
                          f"z rebased +{z_off[key]:.3f})")

        # sticky mask + grip bridges for engaged hands
        mask = np.concatenate([dp_l & engaged["l"], dp_r & engaged["r"]])
        Ca, Ra, Ma = [centers], [radii], [mask]
        for key, dp, cH, rH, th in (("l", dp_l, cL, rL, thumb_l),
                                    ("r", dp_r, cR, rR, thumb_r)):
            if engaged[key]:
                # bridge between the clamp's two sides: thumb pad on top of
                # the loaf, finger pads beneath the end — glue the clamped
                # cross-section (pad-sized bridges slip: soft material
                # simply pulls free around them)
                c = 0.5 * (cH[th].mean(axis=0) + cH[dp & ~th].mean(axis=0))
                r_v = min(max(np.linalg.norm(cH[dp] - c, axis=1).max()
                              + rH[dp].mean() + 0.5 * dx,
                              loaf_r + 1.5 * dx), 0.055)
                Ca.append(c[None]); Ra.append(np.array([r_v]))
                Ma.append(np.array([True]))
        Ca = np.vstack(Ca); Ra = np.concatenate(Ra); Ma = np.concatenate(Ma)

        vel = (np.zeros_like(Ca) if prev_centers is None
               or len(prev_centers) != len(Ca)
               else (Ca - prev_centers) / frame_dt)
        vel = np.clip(vel, -2.0, 2.0)
        prev_centers = Ca.copy()
        bc.update(rig_map.points(Ca), rig_map.vectors(vel),
                  rig_map.lengths(Ra), sticky_mask=Ma)

        for _ in range(substeps):
            solver.p2g2p(f, args.dt, device=device)

        if f % args.save_every == 0:
            save_data_at_frame(solver, args.out, f, save_to_ply=True)
            np.savez(os.path.join(args.out, f"hand_{f:06d}.npz"),
                     centers=rig_map.points(Ca), radii=rig_map.lengths(Ra),
                     sticky=Ma, joint_q=bench.joint_q.copy(),
                     map_offset=rig_map.offset, map_scale=rig_map.scale)
        n_major = -1
        if f % 15 == 0 or f == traj.n_frames - 1:
            intact = solver.mpm_model.particle_damage.numpy() < dmg_thr
            n_major, _, _ = fragment_stats(x_dom, bond_r=2.2 * spacing,
                                           intact=intact)
            print(f"[dmg] frame {f}: broken={100.0 * (~intact).mean():.1f}%")
        log["centroid"].append(x_dom.mean(axis=0))
        log["clear"].append(min(cl_l, cl_r))
        log["sep"].append(sep)
        log["tcp_l"].append(arm_tip(bench, bench.left, body_q))
        log["tcp_r"].append(arm_tip(bench, bench.right, body_q))
        log["engaged"].append((engaged["l"], engaged["r"]))
        log["n_major"].append(n_major)
        if f % 15 == 0:
            th_l = kf.thumb[f, 0] if kf is not None else thumb_h["l"]
            th_r = kf.thumb[f, 1] if kf is not None else thumb_h["r"]
            print(f"frame {f}/{traj.n_frames} thumb=({th_l:.2f},{th_r:.2f}) "
                  f"cz={x_dom[:, 2].mean():.4f} major={n_major} "
                  f"clear={min(cl_l, cl_r):+.4f} "
                  f"{(time.time() - t0) / max(f, 1):.2f}s/f")

    # --------------------------------------------------------------- verdicts
    x_dom = solver.export_particle_x_to_torch().cpu().numpy()
    dmg = solver.mpm_model.particle_damage.numpy()
    n_broken = int((dmg >= dmg_thr).sum())
    print(f"[tear] {n_broken} particles fully damaged "
          f"({100.0 * n_broken / len(dmg):.1f}% crumbs)")
    n_major, major, labels = fragment_stats(x_dom, bond_r=2.2 * spacing,
                                            intact=dmg < dmg_thr)
    np.savez(os.path.join(args.out, "damage.npz"), damage=dmg, x=x_dom,
             labels=labels)
    for m in major:
        fx = x_dom[labels == m, 0]
        print(f"[tear]   major frag: {100.0 * (labels == m).mean():.1f}% "
              f"x=[{fx.min():.3f},{fx.max():.3f}] mean={fx.mean():.3f}")
    cen = np.array(log["centroid"])
    clear = np.array(log["clear"]); sep = np.array(log["sep"])
    tcp_l = np.array(log["tcp_l"]); tcp_r = np.array(log["tcp_r"])

    # S2: each fragment is still attached at its hand's pads AND the halves
    # were carried apart. (A torn half dangles from its gripped end, so its
    # centroid legitimately swings ~5 cm inboard of rigid tracking — a
    # centroid-displacement gate mis-reads that physical pendulum as slip.)
    s2_ok, s2_val = n_major == 2, float("nan")
    if n_major == 2:
        frags = sorted((x_dom[labels == m] for m in major),
                       key=lambda a: a[:, 0].mean())
        attach = []
        for frag, cH, rH, dp in ((frags[0], cL, rL, dp_l),
                                 (frags[1], cR, rR, dp_r)):
            pads_dom = rig_map.points(cH[dp])
            d = np.linalg.norm(frag[:, None, :] - pads_dom[None, :, :], axis=2)
            attach.append(float((d - rH[dp][None, :]).min()))
        gap_x = frags[1][:, 0].mean() - frags[0][:, 0].mean()
        s2_val = max(attach)  # worst pad-to-fragment surface distance
        s2_ok = s2_val < 0.025 and gap_x > 0.15
        print(f"[tear] fragment attachment: L={attach[0]:.4f} R={attach[1]:.4f} m, "
              f"centroid gap {gap_x:.3f} m")

    pre = cen[:contact_frame] if contact_frame else cen
    sf = int(args.settle_s * 30)  # S3 baseline: after gravity settling
    s3_val = float(np.linalg.norm(pre[sf:] - pre[sf], axis=1).max()) \
        if contact_frame and contact_frame > sf + 1 else 0.0

    checks = [
        ("S1 exactly 2 major fragments", float(n_major), "== 2", n_major == 2),
        ("S2 fragments attached & carried apart", s2_val, "< 0.025 m & gap > 0.15 m",
         bool(s2_ok)),
        ("S3 pre-contact centroid motion", s3_val, "< 0.001 m", s3_val < 1e-3),
        ("S4a min table clearance", float(clear.min()), ">= 0 m",
         clear.min() >= 0.0),
        ("S4b min inter-hand separation", float(sep.min()), "> 0 m",
         sep.min() > 0.0),
    ]
    print("\n=== V3 tear_the_bread verdict " + "=" * 30)
    ok = True
    for name, val, gate, passed in checks:
        ok &= bool(passed)
        print(f"  {'PASS' if passed else 'FAIL'}  {name:40s} {val:+.4f}  ({gate})")
    print("=" * 60)
    print("V3:", "PASS" if ok else "FAIL")
    np.savez(os.path.join(args.out, "log.npz"), centroid=cen, clear=clear,
             sep=sep, n_major=np.array(log["n_major"]),
             contact_frame=contact_frame if contact_frame is not None else -1,
             labels=labels)
    print(f"[done] {traj.n_frames} frames in {time.time() - t0:.1f}s -> {args.out}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
