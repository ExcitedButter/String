#!/usr/bin/env python
r"""make_a_snowball: the dual YAM + Sharpa bench forms a snowball from powder.

A heap of loose powder snow (Stomakhin elastoplastic snow, loose
parameters) lies on the table. The two hands gather it between their
palms, pack it -- compaction drops the plastic volume ratio Jp and the
material hardens by exp(xi (1 - Jp)) -- lift it, and bend their four
fingers around it to form the ball. The hands are mesh-fitted sphere
boundaries (hand_boundary.py) moved by a trajectory the yam_kin IK
planned (snow_plan.py); the coupling is the bread demo's one-sided
contact + Coulomb friction, no glue: the ball is held by the squeeze and
lifted by friction, as a real one is.

Prints the verdict table (S1-S6, H1-H3) and exits 0 only on a full pass:

    S1  compaction   median Jp of the handful <= 0.90 and >= 30 % of it
                     hardened >= 4.5x (Jp < 0.85)
    S2  drift stays  <= 3 % of the snow other than the handful is lifted
    S3  ball placed  one piece (>= 80 %), set on the bare table, carried
                     where the hands went, aspect <= 2.0
    S4  hands clean  < 1 % of the snow above the peak + 3 cm after withdrawal
    S5  no penetration: hand meshes above the table, hands never touch
    S6  inert before contact: drift centroid still (< 1 mm) until first touch
    H1  snow in hand >= 150 cm3 of loose snow held when the pick ends (a held
                     piece touches a hand and does not reach the table)
    H2  kept         >= 85 % of it still held when the cup is formed
    H2b on the palm  >= 10 cm2 of snow on the left palm after its fold (cup
                     gesture), or on each palm in the cup without a fold
    H3  kept         >= 80 % of it held at every phase end until the lowering

    uv run python run_snowball.py --gesture hold --n-grid 192 --per-cell 3 \
        --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 \
        --place-dx 0 --place-dy -0.10 --out outputs/snowball_192        # the reference run, ~2 h on an RTX 3090 Ti
    uv run python viz_coupling.py outputs/snowball_192
    EGL_DEVICE=0 uv run python render_triview.py outputs/snowball_192 --snow --snow-look \
        --voxel 0.15 --sigma 1.0 --iso-frac 0.5 --cams assets/snowball/cams_hold_close.json

Without flags the script runs the earlier interlock/roll design (--gesture
roll, dome drift, box preset) at 128^3.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np
import warp as wp

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from coupling import (GroupedColliderBC, RigToMPM, install_domain_guard,  # noqa: E402
                      install_friction_plane)
from engine_utils import save_data_at_frame  # noqa: E402
from mpm_solver_warp import MPM_Simulator_WARP  # noqa: E402
from run_mpm import lattice_drift_parts  # noqa: E402
from run_tear import fragment_stats  # noqa: E402
from snow_plan import (DRIFT_NOISE, DRIFT_TOP, DRIFTS, N_ARM, PLUNGE, hand_q,  # noqa: E402
                       PILE_C, PLACE_DX, PLACE_DY, SnowPlanner,
                       clasp_plan, cup_plan, default_plan, hold_plan, rollclasp_plan, shovel_plan,
                       transfer_plan)

PICK_PHASES = {"settle", "via", "stage", "plunge", "close", "clasp", "lift", "tip",
               "approach", "descend", "slide", "grasp", "hold", "flip", "relax", "over", "cup",
               "raise", "lip", "scoop"}   # the one-hand picks; scoop: the hold pick's turn

# the hold gates: snow held by the hands is judged on the snow's pieces --
# a piece (particles bonded within 2.2 lattice spacings) is in the hands
# when it touches a hand and nowhere reaches down to the table, so snow
# that fell onto the drift, or still hangs from the hands into it, is not
# held.

# Loose-snow presets (SNOW_MODELS). box: the tuned powder of the interlock
# demos. granular (robot-free; check_snow.py and a one-off check that is not
# in the repo): an 8 x 8 x 10 cm column released on the table slumps into a
# heap like sand (to 4.6 cm, runout 7.9 cm; pure sand 3.9 / 9.4; the box
# model stands at 9.7) while the 11 cm pick mound keeps its shape, and the
# press still packs to Jp 0.65. E must be ~1.4e5 (Stomakhin's) so a 10 cm
# pile does not pack under its own weight and sinter (at 3e4 the column
# compacted 9 % and stood); hardening is capped at 10 to keep the substep;
# rpic 1 froze the collapse (7.3 cm). Sintering starts only past 8 %
# compaction (sinter_j0): the cup's squeezes and the presses pack 30-40 %,
# while the loose snow nudged a few percent under the lifted cup otherwise
# held together as a hanging strand.
# stomakhin: the 2013 stretch box itself, loose. Its yield is a strain, not
# a friction angle, so at E 1.4e5 a 10 cm column is an elastic block (self-
# weight strain 0.2 % < theta_c) and stands whatever the loose cohesion; it
# only flows by the paper's loosening (stretch past theta_s raises Jp and
# softens), which needs E ~3e4: the column then slumps to 5.6 cm, runout
# 9 cm, 36 deg flanks (measured offline, one-off check not in the repo),
# the pick mound keeps its shape (11.3 -> 11.1 cm, nothing hardened), and
# sinter_j0 keeps the base of a pile from sintering (the old box preset:
# rpic 1 + sintering from 0 %).
# Sintering from 20 % here: the hold's scoop pinches the handful to a
# median Jp ~0.5 whatever the material (kinematic), and the later onset
# halves the snow hanging under the cupped hands (91 -> 35 cm3). Raising
# theta_c instead (the paper's 2.5e-2) turns the loose snow into a fluid:
# with the tiny loose cohesion the stretch yield and its loosening run
# away before compression reaches theta_c (column 19 deg flanks, the
# mound slumps and doubles in width).
SNOW_MODELS = {
    "box": dict(E=3.0e4, theta_s_loose=1.0e-3, hardening_max=30.0, rpic_damping=1.0, sinter_j0=0.0),
    "granular": dict(E=1.4e5, theta_s_loose=1.0e-4, hardening_max=10.0, rpic_damping=0.0, sinter_j0=0.08),
    "stomakhin": dict(E=3.0e4, theta_s_loose=3.0e-4, hardening_max=10.0, rpic_damping=0.0, sinter_j0=0.2),
}
HOLD_MIN_CM3 = 150.0     # H1: loose snow in the hands after the pick (a ~6.6 cm loose ball)
HOLD_KEEP_CUP = 0.85     # H2: share of it still held when the cup is formed
HOLD_KEEP = 0.80         # H3: share still held at every phase end until the lowering
HOLD_PALM_CM2 = 10.0     # H2b: snow touching the palm (a ~3.5 cm patch)


def hand_part(label):
    """palm / fingers / thumb / wrist for a hand body label."""
    s = label.split("/")[-1]
    if "thumb" in s:
        return "thumb"
    if s.endswith("C_MC") or s.endswith("pinky_MC"):
        return "palm"
    if any(f in s for f in ("index", "middle", "ring", "pinky")):
        return "fingers"
    return "wrist"


def analysis_subsample(n_particles, per_cell, seed):
    """Indices of the particles the fragment analysis runs on, or None for
    all of them. The bond radius of the proximity graph (2.2 x dx/2) is a
    length the gates were tuned on at 27 particles per cell; at 216 per
    cell (--per-cell 6) every particle has ~1200 neighbours within it and
    the pair list of the 4.6M particles runs to ~2.7 billion entries (the
    kernel killed such a run at 54 GB). So the analysis uses a random
    1-in-(per_cell^3 / 27) subsample, which keeps the graph at the
    reference density; at --per-cell 3 and below nothing changes."""
    stride = max(1, per_cell ** 3 // 27)
    if stride == 1:
        return None
    rng = np.random.default_rng(seed)
    return np.sort(rng.permutation(n_particles)[:n_particles // stride])


def fragment_stats_sub(x, bond_r, min_frac=0.05, intact=None, sub=None):
    """fragment_stats on the analysis subsample `sub` (see analysis_subsample)
    when given, every other particle taking the label of its nearest sampled
    one within `bond_r` (a fresh label beyond that: an isolated crumb)."""
    if sub is None:
        return fragment_stats(x, bond_r, min_frac=min_frac, intact=intact)
    from scipy.spatial import cKDTree
    xs = x[sub]
    n_major, major, lab_s = fragment_stats(xs, bond_r, min_frac=min_frac,
                                           intact=None if intact is None else intact[sub])
    labels = np.full(len(x), -1)
    ok_s = lab_s >= 0
    src = np.arange(len(x)) if intact is None else np.flatnonzero(intact)
    if ok_s.any() and len(src):
        d, j = cKDTree(xs[ok_s]).query(x[src], k=1)
        lab = lab_s[ok_s][j]
        far = d > bond_r
        lab[far] = lab_s.max() + 1 + np.arange(int(far.sum()))
        labels[src] = lab
    elif len(src):
        labels[src] = np.arange(len(src))   # no sampled particle qualifies: each its own crumb
    return n_major, major, labels


def snow_on_hands(x, centers, radii, sphere_part, table_z, bond_r, touch_r, palms=None, sub=None):
    """Which particles the hands hold, and which touch which hand part.

    `centers`/`radii`: all boundary spheres (domain units), `sphere_part`
    their 'l palm', 'r fingers', ... labels. `palms` (optional): per hand
    key the palm point, unit palm normal and a tolerance (domain units);
    snow touching a palm link behind that plane is on the back of the hand
    (the palm links carry the back too) and counts as 'k back'. Returns
    (held mask, touching mask, per-label touching counts)."""
    from scipy.spatial import cKDTree
    d, i = cKDTree(centers).query(x, k=6)
    gap = d - radii[i]
    j = np.argmin(gap, axis=1)
    d_hand = gap[np.arange(len(x)), j]
    nearest = i[np.arange(len(x)), j]
    touch = d_hand < touch_r
    _, _, labels = fragment_stats_sub(x, bond_r, min_frac=1.0, sub=sub)
    grounded = np.unique(labels[x[:, 2] < table_z + touch_r])
    touching = np.unique(labels[touch])
    keep = np.setdiff1d(touching, grounded)
    held = np.isin(labels, keep)
    part = sphere_part[nearest].astype(object)
    for k, (p, n, tol) in (palms or {}).items():
        back = (part == f"{k} palm") & ((x - p) @ n < -tol)
        part[back] = f"{k} back"
    counts = {}
    for lab in np.unique(np.concatenate([np.unique(sphere_part), [f"{k} back" for k in (palms or {})]])):
        counts[lab] = int((touch & (part == lab)).sum())
    return held, touch, counts


def pad_back_friction(planner, bench, k, mu_pad, mu_back):
    """Per-sphere friction of one hand: the rubber pads (palm, finger pads,
    their sides and the whole thumb) `mu_pad`, the smooth plastic back
    `mu_back`. A sphere is on the back when its outward surface normal faces
    away from the palm (normal . palm normal < -0.2) with the fingers
    straight. With one high coefficient everywhere the backs of the two
    cupped hands gripped the snow wedged between them under the cup and
    lifted it as a strand down to the drift (measured)."""
    kin, hb, hf = planner.kin[k], planner.hb[k], planner.frame[k]
    q = kin.home()
    q[N_ARM:] = hand_q(kin, 0.0, 0.0)
    fk = kin.fk(q)
    n_w = np.einsum("nij,nj->ni", fk.R[hb.body], hb.normal)
    palm_n = fk.R[kin.b("hand_wrist")] @ hf.normal
    thumb = np.array(["thumb" in bench.body_labels[b] for b in hb.body])
    back = (n_w @ palm_n < -0.2) & ~thumb
    return np.where(back, mu_back, mu_pad), back


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--n-grid", type=int, default=128)
    ap.add_argument("--dt", type=float, default=None,
                    help="substep (default: CFL 0.3 at the P-wave speed of the "
                         "fully hardened snow, i.e. sqrt(hardening_max) x the "
                         "loose speed)")
    # snow (Stomakhin et al. 2013), loose-powder settings; the defaults marked
    # 'model' come from SNOW_MODELS[--snow-model]
    ap.add_argument("--snow-model", choices=sorted(SNOW_MODELS), default=None,
                    help="box: Stomakhin's stretch box (each principal stretch clamped; loose "
                         "powder pulled apart draws out into strands); granular: loose snow "
                         "yields as a cohesive sand (Drucker-Prager cone, cohesion = the "
                         "sintered critical stretch, compaction cap; mpm_utils."
                         "snow_granular_return_mapping); stomakhin: the 2013 box with APIC "
                         "and a soft, loosening powder (see SNOW_MODELS). Default: stomakhin "
                         "for the hold gesture, box otherwise")
    ap.add_argument("--friction-angle", type=float, default=40.0,
                    help="granular snow: internal friction angle (deg)")
    ap.add_argument("--E", type=float, default=None, help="Young's modulus (Pa; model)")
    ap.add_argument("--nu", type=float, default=0.1,
                    help="Poisson ratio. Loose powder must compact before it "
                         "extrudes: the sides stretch at nu/(1-nu) of the "
                         "compression, so with theta_s_loose 3e-3 the powder "
                         "extrudes at 1.2%% compression for nu 0.2 (nothing "
                         "packs, measured) and at 2.7%% for nu 0.1")
    ap.add_argument("--density", type=float, default=300.0)
    ap.add_argument("--theta-c", type=float, default=6.0e-3,
                    help="critical compression (smaller = more powdery; must "
                         "stay below the extrusion strain theta_s_loose "
                         "(1-nu)/nu (0.9%% for the box preset's 1e-3; see --nu))")
    ap.add_argument("--theta-s", type=float, default=7.5e-3,
                    help="critical stretch (the paper's 7.5e-3). It decides "
                         "whether a squeeze compacts or extrudes: at 2.5e-3 "
                         "the powder flows out sideways and nothing hardens, "
                         "at 7.5e-3 a palm squeeze packs it to Jp ~0.7 "
                         "(measured, check_snow.py)")
    ap.add_argument("--theta-s-loose", type=float, default=None,
                    help="critical stretch of uncompacted powder: its tensile "
                         "strength is ~E theta_s_loose (30 Pa: it can hang "
                         "1 cm). At 3e-3 a 10 cm skirt of loose drift hung "
                         "from the lifted handful and tore only slowly "
                         "(measured). Granular: the loose cohesion (model)")
    ap.add_argument("--sinter-dj", type=float, default=0.15,
                    help="compaction (1 - Jp) over which the critical stretch "
                         "ramps from loose to theta_s (sintering)")
    ap.add_argument("--sinter-j0", type=float, default=None,
                    help="compaction below which the powder does not sinter (model)")
    ap.add_argument("--xi", type=float, default=10.0, help="hardening exponent")
    ap.add_argument("--hardening-max", type=float, default=None, help="model")
    ap.add_argument("--rpic-damping", type=float, default=None,
                    help="1 keeps only the rotational part of the affine velocity (damps every "
                         "shear flow: loose snow moves like paste); 0 is APIC (model)")
    ap.add_argument("--grid-damping", type=float, default=0.9999)
    ap.add_argument("--hand-friction", type=float, default=None,
                    help="Coulomb friction on the hands (loose snow should slide "
                         "off their backs; the ball is held by the cage). Default 0.6, "
                         "1.2 for the hold gesture (the snow rides on the palms)")
    ap.add_argument("--back-friction", type=float, default=None,
                    help="Coulomb friction on the backs of the hands (smooth plastic; see "
                         "pad_back_friction). Default 0.3 for the hold gesture, the hand "
                         "friction otherwise")
    ap.add_argument("--per-cell", type=int, default=2,
                    help="particles per grid cell along each axis (2: 8 per cell; 3: 27, "
                         "3.4x the particles)")
    ap.add_argument("--table-friction", type=float, default=0.6)
    ap.add_argument("--table-z", type=float, default=0.10)
    # scene
    ap.add_argument("--drift-noise", type=float, default=DRIFT_NOISE)
    ap.add_argument("--mound-scale", type=float, default=1.0,
                    help="mound drift: scale the palmful's footprint and height (1.0: 9 x 16 x 11 cm, "
                         "~830 cm3; 0.8: ~420 cm3)")
    ap.add_argument("--gap", type=float, default=0.09,
                    help="palm-plane gap when the fingers have closed (m)")
    ap.add_argument("--clasp-gap", type=float, default=0.08,
                    help="palm-plane gap of the clasp and the first press (m)")
    ap.add_argument("--curl", type=float, default=0.45,
                    help="curl of the interlocking fingers")
    ap.add_argument("--cradle-tilt", type=float, default=30.0,
                    help="palm tilt of the clasp, deg (palms facing up-inward)")
    ap.add_argument("--roll-tilt", type=float, default=10.0,
                    help="wrist roll at each press: one palm flatter, the other steeper (deg)")
    ap.add_argument("--squeeze", type=float, default=0.002,
                    help="each press closes the palms this much (m)")
    ap.add_argument("--n-press", type=int, default=4)
    ap.add_argument("--plunge", type=float, default=PLUNGE,
                    help="how deep the palms' lower edges go into the dome's cap (m)")
    ap.add_argument("--stage-gap", type=float, default=0.15,
                    help="palm-plane gap of the open hands as they plunge (m)")
    ap.add_argument("--place-dx", type=float, default=PLACE_DX,
                    help="the ball is released this far sideways (+x) from the pick (m)")
    ap.add_argument("--place-dy", type=float, default=PLACE_DY,
                    help="... and this far forward (+y; negative: toward the robots) (m)")
    ap.add_argument("--release-z", type=float, default=0.10,
                    help="cup-point height when the hands let go over the table (m)")
    ap.add_argument("--thumb-over", type=float, default=1.0,
                    help="curl of the thumb folded over the ball's top")
    ap.add_argument("--form-pitch", type=float, default=30.0,
                    help="finger-direction target above level while forming (deg)")
    ap.add_argument("--closed", action="store_true",
                    help="roll gesture: close the four non-gripping fingers too (see snow_plan.CLOSED_STRAIGHT)")
    ap.add_argument("--closed-curl", type=float, nargs="+", default=[0.35],
                    help="--closed: curl of the non-gripping fingers (one value, or four: left middle, "
                         "left pinky, right index, right ring)")
    ap.add_argument("--closed-spread", type=float, nargs=4, default=(0.0, 0.35, -0.175, 0.0),
                    help="--closed: their MCP spreads (rad): left middle, left pinky, right index, right ring")
    ap.add_argument("--no-fold", action="store_true",
                    help="cup gesture: the first, approved cup plan (lift 13 cm, no left-hand fold; the lump drops at the clasp at 96^3)")
    ap.add_argument("--gesture", choices=("interlock", "clasp", "transfer", "scoop", "roll", "cup", "hold"),
                    default="roll",
                    help="interlock: both hands plunge and interlock; clasp: the left hand scoops "
                         "palm down, flips palm up, the right hand presses from above; transfer: "
                         "the interlock pick and presses, then handed to the clasp; scoop: the left "
                         "hand shovels palm up, the right presses down, the pair turns and parts; "
                         "roll: the interlock pick rolled into the clasp; cup: the interlock pick "
                         "reshaped into two cupped hands, closed fingers squeezing the snow onto "
                         "the palms, then the clasp (snow_plan.cup_plan); hold: the palms go into "
                         "the drift facing, turn up into a cup under the snow and lift it on the "
                         "palms, then the cup sequence (snow_plan.hold_plan)")
    ap.add_argument("--drift", choices=sorted(DRIFTS), default=None,
                    help="snow drift shape (snow_plan.DRIFTS): dome, one noisy dome; wind, the "
                         "same pick cap with a ridge, a hummock and a back mound; mound, a palmful "
                         "mound between the palms on a thin apron, the other heaps off the hands' "
                         "path. Default: wind for cup, mound for hold, dome otherwise")
    ap.add_argument("--stop-after", default=None, metavar="PHASE",
                    help="stop after the last frame of this phase and judge only the hold gates "
                         "(H1-H3) reached so far, e.g. 'cupped' to check the pick and the cup")
    ap.add_argument("--spacing", type=float, default=1.6,
                    help="hand boundary sphere spacing (cm)")
    ap.add_argument("--motion", default=None,
                    help="motion.npz from snow_plan.py (default: plan inline)")
    ap.add_argument("--checkpoint-after", nargs="+", default=[], metavar="PHASE",
                    help="after the last frame of each of these phases, write checkpoint_PHASE.npz "
                         "(the whole particle state and the run's bookkeeping) so a motion that "
                         "shares the frames up to there can be resumed with --resume")
    ap.add_argument("--resume", default=None, metavar="CKPT",
                    help="resume from a checkpoint_*.npz: the same drift and material, a motion "
                         "whose frames up to the checkpoint frame equal the checkpointed run's; "
                         "the sim_/hand_ files of the earlier frames stay in that run's folder")
    ap.add_argument("--settle-s", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-every", type=int, default=1)
    ap.add_argument("--out", default="outputs/snowball")
    return ap.parse_args()


def main():
    args = parse_args()
    model = args.snow_model or ("stomakhin" if args.gesture == "hold" else "box")
    for key, val in SNOW_MODELS[model].items():
        if getattr(args, key) is None:
            setattr(args, key, val)
    if args.hand_friction is None:
        args.hand_friction = 1.2 if args.gesture == "hold" else 0.6
    if args.back_friction is None:
        args.back_friction = 0.3 if args.gesture == "hold" else args.hand_friction
    print(f"[snow] model {model}: E {args.E:.3g}, loose cohesion {args.theta_s_loose:.2g}, hardening max "
          f"{args.hardening_max:g}, rpic {args.rpic_damping:g}"
          + (f", friction angle {args.friction_angle:g}" if model == "granular" else "")
          + f"; hand friction {args.hand_friction:g} (backs {args.back_friction:g})")
    wp.init()
    device = args.device
    frame_dt = 1.0 / 30.0
    E, nu, rho = args.E, args.nu, args.density
    if args.dt is None:
        c_p = math.sqrt(E * (1.0 - nu) / ((1.0 + nu) * (1.0 - 2.0 * nu)) / rho)
        c_p *= math.sqrt(args.hardening_max)
        args.dt = 0.3 / args.n_grid / c_p
    substeps = max(1, round(frame_dt / args.dt))
    dx = 1.0 / args.n_grid
    spacing = dx / 2.0

    # ------------------------------------------------------------- robot side
    from robot_scene import YamSharpaBench
    bench = YamSharpaBench(device="cpu", with_table=False)
    planner = SnowPlanner(bench, spacing_cm=args.spacing, verbose=True)
    repo = os.path.dirname(os.path.abspath(__file__))
    qcal = np.load(os.path.join(repo, "calib", "home_joint_q.npz"))
    rows = None
    if args.motion:
        mz = np.load(args.motion, allow_pickle=True)
        joint_q, phase = mz["joint_q"], mz["phase"]
        rows = mz["rows"] if "rows" in mz.files else None
    else:
        plan = cup_plan(place_dx=args.place_dx, place_dy=args.place_dy, fold=not args.no_fold) if args.gesture == "cup" else \
            hold_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "hold" else \
            clasp_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "clasp" else \
            transfer_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "transfer" else \
            shovel_plan(place_dx=args.place_dx, place_dy=args.place_dy) if args.gesture == "scoop" else \
            rollclasp_plan(place_dx=args.place_dx, place_dy=args.place_dy, closed=args.closed,
                           closed_curl=args.closed_curl[0] if len(args.closed_curl) == 1 else tuple(args.closed_curl),
                           closed_spread=args.closed_spread) if args.gesture == "roll" else \
            default_plan(gap=args.gap, clasp_gap=args.clasp_gap, curl=args.curl,
                            cradle_tilt=args.cradle_tilt, roll_tilt=args.roll_tilt,
                            squeeze=args.squeeze, n_press=args.n_press, plunge=args.plunge,
                            stage_gap=args.stage_gap, place_dx=args.place_dx,
                            place_dy=args.place_dy, release_z=args.release_z,
                            thumb_over=args.thumb_over, form_pitch=args.form_pitch)
        plan[0].dur = args.settle_s
        res = planner.plan(plan, q_home={"l": qcal["left_q"], "r": qcal["right_q"]})
        joint_q, phase, rows = res["joint_q"], res["phase"], res["rows"]
        for k in ("l", "r"):
            d = res["diag"][k]
            print(f"[snow] plan {k}: pos err max {np.max(d['pos']):.2f} cm, "
                  f"palm axis max {np.max(d['axis']):.1f} deg, lowest vertex "
                  f"{np.min(d['low']):.2f} cm")
    n_frames = len(joint_q)

    # --------------------------------------------------------------- MPM side
    rig_map = RigToMPM(workspace_center_xy=(PILE_C[0], PILE_C[1]),
                       table_z_mpm=args.table_z)
    c_dom = rig_map.points(np.array([PILE_C[0], PILE_C[1], 0.0]))
    # the drift: a natural heap of several parts standing on the table
    # plane (its bottom lattice layer half a particle spacing above it)
    drift = args.drift or {"cup": "wind", "hold": "mound"}.get(args.gesture, "dome")
    parts = [dict(prt, center=tuple(rig_map.points(np.array([*prt["center"], 0.0]))[:2]))
             for prt in DRIFTS[drift]]
    if drift == "mound" and args.mound_scale != 1.0:
        # a smaller palmful (the first part): the full one gave a 900 cm3 handful that hardened
        # into a 10 cm wedge standing beside the left plate rather than on it (v13)
        s = args.mound_scale
        parts[0] = dict(parts[0], axes=(parts[0]["axes"][0] * s, parts[0]["axes"][1] * s),
                        peak=parts[0]["peak"] * s)
    position, volume = lattice_drift_parts(
        parts, c_dom[2], args.n_grid, 1.0, device, noise=args.drift_noise,
        noise_cell=0.06, per_cell=args.per_cell, jitter=0.5, seed=args.seed)
    vol_cm3 = volume.cpu().numpy().astype(np.float64) * 1e6 / rig_map.scale ** 3
    print(f"[snow] drift '{drift}': {position.shape[0]} particles, {vol_cm3.sum() / 1e3:.2f} L")
    n_drift = position.shape[0]
    n_particles = position.shape[0]
    analysis_sub = analysis_subsample(n_particles, args.per_cell, args.seed)
    if analysis_sub is not None:
        print(f"[snow] fragment analysis on a random 1-in-{n_particles // len(analysis_sub)} subsample "
              f"({len(analysis_sub)} particles): the reference density of the bond radius")
    drift_top = args.table_z + DRIFT_TOP   # the dome's peak
    solver = MPM_Simulator_WARP(n_particles=1, n_grid=args.n_grid,
                                grid_lim=1.0, device=device)
    solver.load_initial_data_from_torch(position, volume, n_grid=args.n_grid,
                                        grid_lim=1.0, device=device)
    solver.set_parameters_dict(
        {"material": "snow", "E": E, "nu": nu, "density": rho,
         "theta_c": args.theta_c, "theta_s": args.theta_s, "xi": args.xi,
         "theta_s_loose": args.theta_s_loose, "sinter_dj": args.sinter_dj, "sinter_j0": args.sinter_j0,
         "hardening_max": args.hardening_max,
         "rpic_damping": args.rpic_damping,
         "snow_granular": int(model == "granular"), "friction_angle": args.friction_angle,
         "grid_v_damping_scale": args.grid_damping,
         "g": [0.0, 0.0, -9.8]},
        device=device,
    )
    solver.finalize_mu_lam_bulk(device=device)
    install_domain_guard(solver)
    n_sph = planner.hb["l"].n + planner.hb["r"].n
    bc = GroupedColliderBC(solver, max_spheres=n_sph,
                           max_groups=planner.hb["l"].n_groups + planner.hb["r"].n_groups,
                           max_hands=2, friction=args.hand_friction, sticky=False,
                           device=device)
    mu = {}
    for k in ("l", "r"):
        mu[k], back = pad_back_friction(planner, bench, k, args.hand_friction, args.back_friction)
        print(f"[snow] {k} hand: {back.sum()} of {len(back)} boundary spheres on the back (friction "
              f"{args.back_friction:g}), the rest {args.hand_friction:g}")
    # a one-sided friction table: the solver's own surface collider is
    # sticky, and a handful packed against a sticky table cannot be lifted
    install_friction_plane(solver, (0.5, 0.5, args.table_z), (0.0, 0.0, 1.0),
                           args.table_friction)
    print(f"[snow] {n_particles} particles, grid {args.n_grid}^3, dt {args.dt:.2e}, "
          f"{substeps} substeps, {n_frames} frames, {n_sph} boundary spheres")

    # ------------------------------------------------------------------- loop
    os.makedirs(args.out, exist_ok=True)
    from scipy.spatial import cKDTree
    prev = {"l": None, "r": None}
    contact_frame = None
    ball = None          # the handful: main lifted fragment after the lift
    peak_lifted = None
    ball_xy_peak = None  # its centroid then: the carry is judged as a displacement
    log = dict(centroid=[], low=[], gap=[], jp=[], phase=[], lifted=[])
    # snow on the hands: judged at every phase end (and every 15 frames for
    # the progress line); `grab0` is what the hands hold when the pick ends
    sphere_part = np.concatenate([
        np.array([f"{k} {hand_part(bench.body_labels[b])}" for b in planner.hb[k].body])
        for k in ("l", "r")])
    grab0, v_grab0, v_held, v_pick = None, 0.0, 0.0, None
    hold_log = []
    stopped = None
    f_start = 0
    run_settings = dict(model=model, E=E, nu=nu, density=rho, theta_c=args.theta_c, theta_s=args.theta_s,
                        theta_s_loose=args.theta_s_loose, xi=args.xi, sinter_dj=args.sinter_dj, sinter_j0=args.sinter_j0,
                        hardening_max=args.hardening_max, rpic_damping=args.rpic_damping, friction_angle=args.friction_angle,
                        grid_damping=args.grid_damping, hand_friction=args.hand_friction, back_friction=args.back_friction,
                        table_friction=args.table_friction, table_z=args.table_z, drift=drift, drift_noise=args.drift_noise,
                        mound_scale=args.mound_scale, n_grid=args.n_grid, per_cell=args.per_cell, seed=args.seed, dt=args.dt,
                        spacing=args.spacing)
    if args.resume:
        import torch
        ck = np.load(args.resume, allow_pickle=True)
        f0 = int(ck["frame"])
        if int(ck["n_particles"]) != n_particles:
            sys.exit(f"[resume] {args.resume} has {int(ck['n_particles'])} particles, this drift {n_particles}: "
                     "same --n-grid / --per-cell / --seed / --mound-scale needed")
        if f0 + 1 > n_frames or not np.allclose(joint_q[:f0 + 1], ck["joint_q_prefix"], atol=1e-9):
            sys.exit(f"[resume] the motion differs from the checkpointed run's before frame {f0}: "
                     "the resumed motion must share every frame up to the checkpoint")
        # the bookkeeping saved at f0 (handful, pick volume, phase-end log) was decided by that
        # motion's phase names through the frame AFTER the checkpoint, so those must match too
        if "phase_prefix" in ck.files:
            pp = ck["phase_prefix"].astype(str)
            if not np.array_equal(np.asarray(phase[:len(pp)]).astype(str), pp):
                sys.exit(f"[resume] the motion's phase names differ from the checkpointed run's through frame {len(pp) - 1}: "
                         "the checkpoint frame must still end its phase and the phase after it must be the same")
        else:
            print("[resume] (an older checkpoint: phase names not verified)")
        if "settings" in ck.files:
            saved = json.loads(str(ck["settings"]))
            if saved != run_settings:
                diff = {k: (saved.get(k), run_settings.get(k)) for k in sorted(set(saved) | set(run_settings)) if saved.get(k) != run_settings.get(k)}
                sys.exit(f"[resume] the material / scene settings differ from the checkpointed run's: {diff}")
        else:
            print("[resume] (an older checkpoint: settings not verified)")
        solver.import_particle_x_from_torch(torch.tensor(ck["x"], device=device), device=device)
        solver.import_particle_v_from_torch(torch.tensor(ck["v"], device=device), device=device)
        solver.import_particle_F_from_torch(torch.tensor(ck["F"], device=device), device=device)
        solver.import_particle_C_from_torch(torch.tensor(ck["C"], device=device), device=device)
        # the step opens with the return mapping of F_trial (written by the previous G2P), so the
        # trial gradient is state too: without it the first resumed step saw an identity trial,
        # zero stress, and the drift sagged 0.2 mm and yielded (64^3 check, 2026-10-29)
        solver.mpm_state.particle_F_trial = wp.array(ck["F_trial"].reshape(-1, 3, 3), dtype=wp.mat33, device=device)
        solver.mpm_state.particle_Jp = wp.array(ck["jp"].astype(np.float32), dtype=float, device=device)
        solver.time = float(ck["time"])
        prev = {"l": ck["prev_l"], "r": ck["prev_r"]}
        contact_frame = int(ck["contact_frame"]) if int(ck["contact_frame"]) >= 0 else None
        ball = ck["ball"] if ck["ball"].size else None
        peak_lifted = ck["peak_lifted"] if ck["peak_lifted"].size else None
        ball_xy_peak = ck["ball_xy_peak"] if np.isfinite(ck["ball_xy_peak"]).all() else None
        grab0 = ck["grab0"] if ck["grab0"].size else None
        v_grab0, v_held = float(ck["v_grab0"]), float(ck["v_held"])
        v_pick = float(ck["v_pick"]) if np.isfinite(ck["v_pick"]) else None
        hold_log = list(ck["hold_log"])
        log = {k: list(ck["log_" + k]) for k in log}
        f_start = f0 + 1
        print(f"[resume] {args.resume}: frame {f0} ('{phase[f0]}', t = {solver.time:.3f} s), "
              f"{len(hold_log)} phase ends logged; continuing at frame {f_start}")
    t0 = time.time()
    for f in range(f_start, n_frames):
        hands, hand_npz_c, hand_npz_r = [], [], []
        palms = {}
        low = np.inf
        for k in ("l", "r"):
            kin, hb = planner.kin[k], planner.hb[k]
            fk = kin.fk(joint_q[f, kin.q0:kin.q0 + kin.n_q])
            grps, c_m = hb.groups(fk, prev[k], frame_dt, scale=0.01, friction=mu[k])  # rig metres
            prev[k] = c_m
            hands.append([(rig_map.points(c), rig_map.vectors(np.clip(v, -2.0, 2.0)),
                           rig_map.lengths(r), None, fr) for c, v, r, _, fr in grps])
            hand_npz_c.append(rig_map.points(c_m))
            hand_npz_r.append(rig_map.lengths(hb.radius_cm * 0.01))
            low = min(low, hb.lowest_point(fk))
            w, hf = kin.b("hand_wrist"), planner.frame[k]
            palms[k] = (rig_map.points(0.01 * (fk.R[w] @ hf.palm_point + fk.p[w])),
                        fk.R[w] @ hf.normal, float(rig_map.lengths(0.015)))
        bc.update(hands, frame_dt)
        gap = planner.hand_gap(joint_q[f]) if f % 3 == 0 else log["gap"][-1]

        x_dom = solver.export_particle_x_to_torch().cpu().numpy()
        if contact_frame is None:
            tree = cKDTree(x_dom)
            cs = np.vstack(hand_npz_c); rs = np.concatenate(hand_npz_r)
            if (tree.query(cs)[0] - rs).min() < 0.5 * dx:
                contact_frame = f
                print(f"[snow] first contact at frame {f} ({phase[f]})")

        for _ in range(substeps):
            solver.p2g2p(f, args.dt, device=device)

        jp = solver.mpm_state.particle_Jp.numpy()
        lifted_now = x_dom[:, 2] > drift_top + 0.03
        log["centroid"].append(x_dom.mean(axis=0))
        log["low"].append(low); log["gap"].append(gap)
        log["jp"].append(float(jp.mean())); log["phase"].append(str(phase[f]))
        log["lifted"].append(float(lifted_now.mean()))
        if ball is None and str(phase[f]) not in PICK_PHASES:
            # the handful is what hangs in the air after the lift
            x_now = solver.export_particle_x_to_torch().cpu().numpy()
            lifted_now = x_now[:, 2] > drift_top + 0.03
            n_major, major, labels = fragment_stats_sub(x_now, 2.2 * spacing, intact=lifted_now,
                                                        sub=analysis_sub)
            if lifted_now.any() and len(major):
                counts = {m: int((labels == m).sum()) for m in major}
                ball = labels == max(counts, key=counts.get)
            else:
                ball = lifted_now.copy()
            peak_lifted = lifted_now.copy()
            ball_xy_peak = x_now[ball, :2].mean(axis=0) if ball.any() else np.full(2, np.nan)
            print(f"[snow] handful at frame {f}: {ball.sum()} particles "
                  f"({100 * ball.mean():.1f}% of the snow); other snow lifted with it "
                  f"{100 * (lifted_now & ~ball).mean():.1f}%")
        last_of_phase = f == n_frames - 1 or str(phase[f + 1]) != str(phase[f])
        if last_of_phase or f % 15 == 0:
            x_now = solver.export_particle_x_to_torch().cpu().numpy()
            held, _, cnt = snow_on_hands(x_now, np.vstack(hand_npz_c), np.concatenate(hand_npz_r),
                                         sphere_part, args.table_z, 2.2 * spacing, dx, palms,
                                         sub=analysis_sub)
            v_held = float(vol_cm3[held].sum())
            if (v_pick is None and last_of_phase and str(phase[f]) in PICK_PHASES
                    and f + 1 < n_frames and str(phase[f + 1]) not in PICK_PHASES):
                v_pick = v_held   # H1: what the hands hold, free of the drift, when the pick ends
            if v_pick is not None and grab0 is None and last_of_phase and v_held >= 0.5 * HOLD_MIN_CM3:
                # the reference for H2/H3: the pick's handful, or -- if it still hung
                # from the drift when the pick ended -- the first free handful after it
                grab0, v_grab0 = held.copy(), v_held
                print(f"[hold] handful reference at frame {f} ({phase[f]}): {v_held:.1f} cm3"
                      + ("" if v_pick >= 0.5 * HOLD_MIN_CM3 else
                         " -- the pick's handful still hung from the drift when the pick ended"))
            if last_of_phase:
                keep = float(vol_cm3[held & grab0].sum() / v_grab0) \
                    if grab0 is not None and v_grab0 > 0 else float("nan")
                hold_log.append(dict(phase=str(phase[f]), frame=f, v_held=v_held, keep=keep, **cnt))
                tc = " | ".join(f"{s.upper()} palm {cnt.get(s + ' palm', 0):4d} fingers "
                                f"{cnt.get(s + ' fingers', 0):4d} thumb {cnt.get(s + ' thumb', 0):3d} "
                                f"back {cnt.get(s + ' back', 0):4d}"
                                for s in ("l", "r"))
                print(f"[hold] {str(phase[f]):9s} f{f:4d}: {v_held:6.1f} cm3 of snow in the hands "
                      f"({100 * keep:5.1f}% of the pick's); particles touching {tc}")
        if f % args.save_every == 0:
            save_data_at_frame(solver, args.out, f, save_to_ply=True)
            np.savez(os.path.join(args.out, f"hand_{f:06d}.npz"),
                     centers=np.vstack(hand_npz_c), radii=np.concatenate(hand_npz_r),
                     sticky=np.zeros(n_sph, dtype=bool), joint_q=joint_q[f],
                     map_offset=rig_map.offset, map_scale=rig_map.scale,
                     jp=jp.astype(np.float32))
        if f % 15 == 0:
            bz = x_dom[ball, 2].mean() if ball is not None and ball.any() else float("nan")
            print(f"frame {f}/{n_frames} {phase[f]:8s} lifted={lifted_now.mean() * 100:4.1f}% "
                  f"ball z={bz:.3f} held={v_held:.0f}cm3 Jp min={jp.min():.3f} "
                  f"hard={(jp < 0.85).mean() * 100:.0f}% "
                  f"low={low:+.2f}cm gap={gap:.1f}cm {(time.time() - t0) / max(f, 1):.2f}s/f")
        if last_of_phase and str(phase[f]) in args.checkpoint_after:
            # everything the loop and the verdicts carry forward: the particle state (x, v, F, C,
            # Jp -- R, cov and the stress are recomputed each step), the solver clock, the hands'
            # previous sphere centres (their velocities), the handful masks and the logs
            path = os.path.join(args.out, f"checkpoint_{phase[f]}.npz")
            np.savez(path, frame=f, time=solver.time, n_particles=n_particles,
                     x=solver.export_particle_x_to_torch().cpu().numpy(),
                     v=solver.export_particle_v_to_torch().cpu().numpy(),
                     F=solver.export_particle_F_to_torch().cpu().numpy(),
                     C=wp.to_torch(solver.mpm_state.particle_C).reshape(-1, 9).cpu().numpy(),
                     F_trial=wp.to_torch(solver.mpm_state.particle_F_trial).reshape(-1, 9).cpu().numpy(),
                     jp=solver.mpm_state.particle_Jp.numpy(),
                     joint_q_prefix=joint_q[:f + 1], phase_prefix=np.asarray(phase[:f + 2]).astype(str),
                     settings=json.dumps(run_settings), prev_l=prev["l"], prev_r=prev["r"],
                     contact_frame=contact_frame if contact_frame is not None else -1,
                     ball=ball if ball is not None else np.zeros(0, bool),
                     peak_lifted=peak_lifted if peak_lifted is not None else np.zeros(0, bool),
                     ball_xy_peak=ball_xy_peak if ball_xy_peak is not None else np.full(2, np.nan),
                     grab0=grab0 if grab0 is not None else np.zeros(0, bool), v_grab0=v_grab0,
                     v_held=v_held, v_pick=v_pick if v_pick is not None else np.nan,
                     hold_log=np.array(hold_log, dtype=object),
                     **{"log_" + k: np.array(v) for k, v in log.items()})
            print(f"[snow] checkpoint after '{phase[f]}' (frame {f}) -> {path}")
        if args.stop_after and last_of_phase and str(phase[f]) == args.stop_after:
            stopped = f
            break

    # ------------------------------------------------------------ hold gates
    # H1 the pick put snow in the hands; H2 the hands kept it while they
    # reshaped around it (the cup, or the first phase after the pick); H3 they
    # kept it at every phase end until the ball is lowered to the table
    ends = {h["phase"]: h for h in hold_log}
    names = [h["phase"] for h in hold_log]
    post = [n for n in names if n not in PICK_PHASES]
    h2_phase = "cupped" if "cupped" in ends else (post[0] if post else None)
    stop_at = names.index("lower") if "lower" in names else len(names)
    h3 = [hold_log[i]["keep"] for i in range(len(names))
          if h2_phase is not None and names.index(h2_phase) < i < stop_at]
    hold_checks = []
    if v_pick is not None:
        hold_checks.append(("H1 snow in the hands after the pick (cm3)", v_pick,
                            f">= {HOLD_MIN_CM3:.0f}", v_pick >= HOLD_MIN_CM3))
    if h2_phase in ends:
        k2 = ends[h2_phase]["keep"]
        hold_checks.append((f"H2 kept through '{h2_phase}' (share)", k2,
                            f">= {HOLD_KEEP_CUP:.2f}", k2 >= HOLD_KEEP_CUP))
    # the snow pressed on the palm (the touching band is ~2 lattice layers
    # deep): the left palm once its fingers folded the lump over it, or --
    # without a fold -- the smaller of the two palms in the cup. The count of
    # touching particles grows with the particle density, so the area per
    # particle is calibrated at 27 per cell and scaled by the density ratio
    # (x1 at --per-cell 3; without it --per-cell 6 reported 8x the area)
    band = (100.0 * spacing) ** 2 / 2.0 * (27.0 / args.per_cell ** 3)
    if "foldL" in ends:
        a_cm2 = ends["foldL"].get("l palm", 0) * band
        hold_checks.append(("H2b snow on the left palm after the fold (cm2)", a_cm2,
                            f">= {HOLD_PALM_CM2:.0f}", a_cm2 >= HOLD_PALM_CM2))
    elif "cupped" in ends:
        a_cm2 = min(ends["cupped"].get(f"{s} palm", 0) for s in ("l", "r")) * band
        hold_checks.append(("H2b snow on both palms in the cup (cm2)", a_cm2,
                            f">= {HOLD_PALM_CM2:.0f}", a_cm2 >= HOLD_PALM_CM2))
    if h3:
        hold_checks.append(("H3 kept until the lowering (min share)", min(h3),
                            f">= {HOLD_KEEP:.2f}", min(h3) >= HOLD_KEEP))
    if stopped is not None:
        print(f"\n[snow] stopped after '{args.stop_after}' (frame {stopped}); the S gates need the "
              f"whole motion and are not judged")
        print("=== make_a_snowball hold gates " + "=" * 31)
        ok = bool(hold_checks)
        for name, val, gate, passed in hold_checks:
            ok &= bool(passed)
            print(f"  {'PASS' if passed else 'FAIL'}  {name:40s} {val:+.4f}  ({gate})")
        print("=" * 62)
        print("hold:", "PASS" if ok else "FAIL")
        np.savez(os.path.join(args.out, "hold.npz"), hold=np.array(hold_log, dtype=object),
                 grab0=grab0 if grab0 is not None else np.zeros(0, bool), stopped=stopped)
        sys.exit(0 if ok else 1)

    # --------------------------------------------------------------- verdicts
    x_dom = solver.export_particle_x_to_torch().cpu().numpy()
    jp = solver.mpm_state.particle_Jp.numpy()
    z_table = args.table_z
    if ball is None:
        ball = np.zeros(n_particles, dtype=bool)
        peak_lifted = ball
    n_ball = int(ball.sum())
    # S1 the handful is compacted and hardened
    ball_jp = float(np.median(jp[ball])) if n_ball else float("nan")
    ball_hard = float((jp[ball] < 0.85).mean()) if n_ball else float("nan")
    # S2 the drift stayed behind when the handful was lifted
    drift_lifted = float((peak_lifted & ~ball).mean())
    # S3 the ball is set on the bare table, intact, where it was carried to:
    # the carry is judged as the ball's displacement since the lift (the
    # ball sits ~2 cm ahead of the cup point in the cage)
    carry = rig_map.vectors(np.array([args.place_dx, args.place_dy, 0.0]))[:2]
    if n_ball:
        n_major, major, labels = fragment_stats_sub(x_dom, 2.2 * spacing, intact=ball, sub=analysis_sub)
        counts = {m: int((labels == m).sum()) for m in major} if len(major) else {}
        intact = max(counts.values()) / n_ball if counts else 0.0
        # the ball is the handful's main fragment: crumbs that shed off it
        # during the presses lie back at the pick spot and are counted by
        # `intact`, not by where and how round the ball is
        main = (labels == max(counts, key=counts.get)) if counts else ball
        bc = x_dom[main].mean(axis=0)
        ball_bottom = float(np.percentile(x_dom[main, 2], 2))
        ext3 = np.percentile(x_dom[main], 98, axis=0) - np.percentile(x_dom[main], 2, axis=0)
        aspect = float(ext3.max() / max(ext3.min(), 1e-6))
    else:
        intact, bc, ball_bottom, ext3, aspect = 0.0, np.full(3, np.nan), np.nan, np.full(3, np.nan), np.nan
    # the ball is set down: resting on the table's snow -- the pick spot keeps its 1.2 cm apron
    # and the snow shed during the squeezes (a 3-4 cm bed the lump nestles into), so the bottom
    # may sit up to ~4 cm above the table and still be resting on snow
    z_floor = z_table
    on_table = -0.005 < (ball_bottom - z_floor) < 0.045
    moved = (bc[:2] - ball_xy_peak) if ball_xy_peak is not None else np.full(2, np.nan)
    carry_err = float(np.linalg.norm(moved - carry))
    # a ball dropped from an opening cradle rolls a few cm; the hold's release (the lower hand tips
    # and slides out from under the lump's edge) nudges it ~7 cm (v22, 128^3)
    at_place = carry_err < 0.10
    # S4 nothing carried away by the withdrawing hands: at the end the ball
    # is on the table, so any snow above the drift's peak is in the hands
    carried = float((x_dom[:, 2] > drift_top + 0.03).mean())
    cen = np.array(log["centroid"])
    sf = int(args.settle_s * 30)
    pre = cen[sf:contact_frame] if contact_frame and contact_frame > sf + 1 else cen[sf:sf + 1]
    s5 = float(np.linalg.norm(pre - pre[0], axis=1).max()) if len(pre) else 0.0
    low = np.array(log["low"]); gaps = np.array(log["gap"])
    ph = np.array(log["phase"])
    print(f"[snow] handful: {n_ball} particles, median Jp {ball_jp:.3f}, hardened "
          f"{100 * ball_hard:.0f}%; other snow lifted with it {100 * drift_lifted:.1f}%; "
          f"final ball centroid {np.round(bc, 3)}, bottom {ball_bottom:.3f} (table "
          f"{z_table:.3f}), extent {np.round(ext3, 3)}, intact {100 * intact:.0f}%")
    checks = [
        ("S1a handful compacted (median Jp)", ball_jp, "<= 0.90", ball_jp <= 0.90),
        ("S1b handful hardened >= 4.5x (share)", ball_hard, ">= 0.30", ball_hard >= 0.30),
        ("S2 drift stays (other snow lifted, share)", drift_lifted, "<= 0.03", drift_lifted <= 0.03),
        ("S3a ball intact at the end (main fragment)", intact, ">= 0.80", intact >= 0.80),
        ("S3b ball set down on the snow (bottom - table)", ball_bottom - z_floor, "in [-0.005, 0.045] m", on_table),
        ("S3c ball carried with the hands (|d - carry|)", carry_err, "< 0.10 m", at_place),
        ("S3d ball roundness (aspect)", aspect, "<= 2.0", aspect <= 2.0),
        ("S4 nothing carried away (share above the peak)", carried, "< 0.01", carried < 0.01),
        ("S5a hand meshes above table", float(low.min()), ">= 0 cm", low.min() >= 0.0),
        ("S5b hands never touch", float(gaps.min()), "> 0 cm", gaps.min() > 0.0),
        ("S6 inert before contact", s5, "< 0.001 m", s5 < 1e-3),
    ] + hold_checks
    print("\n=== make_a_snowball verdict " + "=" * 34)
    ok = True
    for name, val, gate, passed in checks:
        ok &= bool(passed)
        print(f"  {'PASS' if passed else 'FAIL'}  {name:40s} {val:+.4f}  ({gate})")
    print("=" * 62)
    print("snowball:", "PASS" if ok else "FAIL")
    np.savez(os.path.join(args.out, "log.npz"), centroid=cen, low=low, gap=gaps,
             jp=np.array(log["jp"]), phase=ph, ball=ball, n_drift=n_drift,
             lifted=np.array(log["lifted"]), hold=np.array(hold_log, dtype=object),
             contact_frame=contact_frame if contact_frame is not None else -1)
    np.savez(os.path.join(args.out, "motion.npz"), joint_q=joint_q, fps=30.0,
             phase=phase, **({"rows": rows} if rows is not None else {}))
    print(f"[done] {n_frames} frames in {time.time() - t0:.1f}s -> {args.out}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
