#!/usr/bin/env python
"""V2 trajectory/IK check (Method B of docs/bread_tear/DESIGN.md).

Replays the dual-arm ScriptedTearTrajectory kinematically (no MPM) and
verifies, per frame, that the pose the IK layer emits is feasible:

    K1  min collider-sphere clearance above the table >= 0  (never penetrates)
    K2  min inter-hand sphere surface distance > 0          (hands never collide)
    K3  IK tracking error < 2 cm after the lead-in          (targets reachable)

Outputs: outputs/check_ik/check_ik.mp4 (top + side views with all collider
spheres and the loaf outline) + clearance/separation/error plot + verdict.

    uv run python check_ik_clearance.py
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np
import warp as wp

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from robot_scene import (CM_TO_M, EETracker, TopGraspTearTrajectory,
                         YamSharpaBench, build_second_hand, set_hand_groups,
                         sphere_state_for, track_with_table_clearance)

LOAF_C = np.array([0.0, 0.30])   # rig x, y of loaf center
LOAF_HL = 0.108                  # capsule half length (cylindrical part)
LOAF_R = 0.032
LOAF_SQ = 0.85                   # z squash
MARGIN = 0.005
ROT_W = 0.0  # orientation comes from the piano BASIN (seed), not an objective
# piano-grasp targets (TCP, rig meters): palms nearly horizontal covering
# the loaf ends, fingers arched (calib/piano_seed.npz holds the basin —
# found by random-restart IK; palm 15-20 deg from horizontal, the mount's
# physical limit). Lead-in joint-lerps into the seed, then position-only
# IK stays in the basin.
X_END = 0.08    # TCP |x|: puts each PALM over its loaf end (palm ~= TCP-12cm)
Y_GRASP = 0.33  # palm over the loaf; the closed thumb lands at ~this y, so
                # it must stay within reach of the far face (loaf y <= 0.332)
Y_STAG = 0.0    # tip collision is avoided by ARCH=0.45, not staggering:
                # staggered y moves a thumb off the bread (measured)
ARCH = 0.45     # piano finger arch; also shortens tip reach so the two
                # hands' interleaving fingers keep positive separation
Z_LOW = 0.05
PIANO_SEED = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "calib", "piano_seed.npz")


def arm_tip(bench, arm, body_q):
    X = wp.transform(*body_q[arm.ee_body])
    p = wp.transform_point(X, wp.transform_get_translation(arm.ee_offset))
    return np.array([p[0], p[1], p[2]]) * CM_TO_M


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--out", default="outputs/check_ik")
    ap.add_argument("--no-video", action="store_true")
    args = ap.parse_args()
    wp.init()

    bench = YamSharpaBench(device=args.device, hand_side="left")
    specs_l = bench.sphere_specs
    specs_r = build_second_hand(bench, bench.right)
    ik_l = EETracker(bench, iters=10, arm=bench.left)
    ik_r = EETracker(bench, iters=10, arm=bench.right)

    repo = os.path.dirname(os.path.abspath(__file__))
    qcal = np.load(os.path.join(repo, "calib", "home_joint_q.npz"))
    bench.joint_q[bench.left.dof_start:bench.left.dof_start + 6] = qcal["left_q"]
    bench.joint_q[bench.right.dof_start:bench.right.dof_start + 6] = qcal["right_q"]
    set_hand_groups(bench, bench.left, 0.0, 0.0)
    set_hand_groups(bench, bench.right, 0.0, 0.0)
    body_q = bench._fk()

    traj = TopGraspTearTrajectory(
        X_END, Y_GRASP, Z_LOW, y_stagger=Y_STAG, arch=ARCH,
        start_l=arm_tip(bench, bench.left, body_q),
        start_r=arm_tip(bench, bench.right, body_q),
    )
    lead_end = int(3.0 * traj.fps)  # start + via + hover reached

    # lead-in (start + via): joint-lerp from home into the piano basin —
    # position-only IK then stays in it (the basin IS the orientation)
    seed = np.load(PIANO_SEED)
    lead_n = int(2.0 * traj.fps)
    sl_l = slice(bench.left.dof_start, bench.left.dof_start + 6)
    sl_r = slice(bench.right.dof_start, bench.right.dof_start + 6)
    q_home = {"l": bench.joint_q[sl_l].copy(), "r": bench.joint_q[sl_r].copy()}
    ik_l.iters = ik_r.iters = 120
    log = {"clear": [], "sep": [], "err_l": [], "err_r": []}
    snap = []
    for f in range(traj.n_frames):
        frac = float(traj.thumb[f])
        set_hand_groups(bench, bench.left, float(traj.fingers[f]), frac)
        set_hand_groups(bench, bench.right, float(traj.fingers[f]), frac)
        if f < lead_n:
            a = (f + 1) / lead_n
            a = a * a * (3.0 - 2.0 * a)
            bench.joint_q[sl_l] = q_home["l"] + a * (seed["left_q"] - q_home["l"])
            bench.joint_q[sl_r] = q_home["r"] + a * (seed["right_q"] - q_home["r"])
            body_q = bench._fk()
            err_l = err_r = 0.0
            cl, rl = sphere_state_for(specs_l, body_q)
            cr, rr = sphere_state_for(specs_r, body_q)
            cl_l = float((cl[:, 2] - rl).min())
            cl_r = float((cr[:, 2] - rr).min())
        else:
            body_q, err_l, cl_l = track_with_table_clearance(
                ik_l, bench, specs_l, traj.targets_l[f], margin=MARGIN)
            body_q, err_r, cl_r = track_with_table_clearance(
                ik_r, bench, specs_r, traj.targets_r[f], margin=MARGIN)
            ik_l.iters = ik_r.iters = 10
        cL, rL = sphere_state_for(specs_l, body_q)
        cR, rR = sphere_state_for(specs_r, body_q)
        d = np.linalg.norm(cL[:, None, :] - cR[None, :, :], axis=2)
        sep = float((d - rL[:, None] - rR[None, :]).min())
        clear = float(min((cL[:, 2] - rL).min(), (cR[:, 2] - rR).min()))
        log["clear"].append(clear)
        log["sep"].append(sep)
        log["err_l"].append(err_l)
        log["err_r"].append(err_r)
        if not args.no_video and f % 3 == 0:
            snap.append((f, cL.copy(), rL.copy(), cR.copy(), rR.copy()))
        if f % 30 == 0:
            print(f"frame {f}/{traj.n_frames} clear={clear:+.4f} sep={sep:+.4f} "
                  f"err=({err_l:.2f},{err_r:.2f})cm frac={frac:.2f}")

    clear = np.array(log["clear"])
    sep = np.array(log["sep"])
    err = np.maximum(np.array(log["err_l"]), np.array(log["err_r"]))
    checks = [
        ("K1 table clearance >= 0 every frame",
         float(clear.min()), ">= 0 m", clear.min() >= 0.0),
        ("K2 inter-hand separation > 0 every frame",
         float(sep.min()), "> 0 m", sep.min() > 0.0),
        ("K3 IK error < 2 cm after lead-in",
         float(err[lead_end:].max()), "< 2 cm", err[lead_end:].max() < 2.0),
    ]
    print("\n=== V2 IK/clearance verdict " + "=" * 32)
    ok = True
    for name, val, gate, passed in checks:
        ok &= bool(passed)
        print(f"  {'PASS' if passed else 'FAIL'}  {name:44s} {val:+.4f}  ({gate})")
    print("=" * 60)
    print("V2:", "PASS" if ok else "FAIL")

    os.makedirs(args.out, exist_ok=True)
    np.savez(os.path.join(args.out, "log.npz"), clear=clear, sep=sep,
             err_l=np.array(log["err_l"]), err_r=np.array(log["err_r"]))

    if not args.no_video:
        import matplotlib
        matplotlib.use("Agg")
        import imageio.v2 as iio
        import matplotlib.pyplot as plt

        out_mp4 = os.path.join(args.out, "check_ik.mp4")
        w = iio.get_writer(out_mp4, fps=10, codec="libx264", quality=8,
                           macro_block_size=1)
        for f, cL, rL, cR, rR in snap:
            fig, axes = plt.subplots(1, 2, figsize=(11, 5), dpi=100)
            for ax, (i, j), ylab in ((axes[0], (0, 1), "y"), (axes[1], (0, 2), "z")):
                for C, R_, col in ((cL, rL, "#3E5C76"), (cR, rR, "#A85B22")):
                    for c, r in zip(C, R_):
                        ax.add_patch(plt.Circle((c[i], c[j]), r, fill=False,
                                                lw=0.8, color=col))
                # loaf outline
                if j == 1:
                    ax.add_patch(plt.Rectangle(
                        (LOAF_C[0] - LOAF_HL - LOAF_R, LOAF_C[1] - LOAF_R),
                        2 * (LOAF_HL + LOAF_R), 2 * LOAF_R,
                        fill=False, color="#888", ls="--"))
                else:
                    ax.add_patch(plt.Rectangle(
                        (LOAF_C[0] - LOAF_HL - LOAF_R, 0.0),
                        2 * (LOAF_HL + LOAF_R), 2 * LOAF_R * LOAF_SQ,
                        fill=False, color="#888", ls="--"))
                    ax.axhline(0.0, color="#555", lw=1)
                ax.set_xlim(-0.45, 0.45)
                ax.set_ylim((-0.1, 0.55) if j == 1 else (-0.05, 0.45))
                ax.set_aspect("equal")
                ax.set_xlabel("x [m]"); ax.set_ylabel(f"{ylab} [m]")
            fig.suptitle(f"frame {f}  clearance={log['clear'][f]:+.3f} m  "
                         f"separation={log['sep'][f]:+.3f} m")
            fig.tight_layout()
            fig.canvas.draw()
            img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
            w.append_data(img)
            plt.close(fig)
        w.close()
        print("wrote", out_mp4)

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
