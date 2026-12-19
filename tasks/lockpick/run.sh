#!/bin/bash
# Lock picking, closed loop, and its open-loop control: exact commands of the runs on the page.
#   f5  = closed loop (strict force-only policy), hidden lock seed 5
#   r15 = k1's recorded commands replayed on seed 5 (k1 = closed loop on seed 1, recorded by run_lock_v1.py)
# Usage: run.sh <step>, steps below in order.
# GPU steps use the spring solver ($SW_CS_RUN_SPRING, built from solver_patches/springs.diff).
# Run outputs: $SW_OUT/sweep/lockpick/runs/<name>/; logs: $SW_OUT/sweep/lockpick/logs/.
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T=$SW_BT/lockpick; P="$SW_PY -B"; O=$SW_OUT/sweep/lockpick; L=$O/logs; mkdir -p $L
LR=${LR:-$SW_OUT/lab_render}          # Lab-render work dir (captures, PNGs, videos)
LAB=${LAB:-$SW_RENDERING}         # Lab pipeline code (capture.py, lab_render.py); not part of this folder
# Policy / hand / solver arguments exactly as submitted (all equal to the defaults; written out)
POL="--tau0 15.0 --tau-max 30.0 --tau-min 4.0 --up 1.4 --down 0.65 --h-probe 1.0 --dh 0.8 --h-max 5.0 --f-lim 0.7 --ratio 1.3 --dbind 0.05
 --set-frac 0.1 --set-abs 1.0 --max-rounds 12 --max-fail 2 --v-up 6.0 --turn-deg 92.0 --Kw 60.0 --Fw 1.0 --Ks 6000.0 --Fs 5.0 --Kt 2000.0
 --Ft 3.5 --mu-f 0.8 --E-pick 1000000000.0 --E-link 5000000.0 --incr 0.005 --inner 20 --eps-v 0.0003 --rho-pick 700.0 --pcg-tol 0.001"
case "$1" in
  keys)     # CPU, ~30 s: hand key poses -> keys.npz next to keys.py (committed; regenerated bit-identical)
    CUDA_VISIBLE_DEVICES= $P $T/keys.py ;;
  dry)      # CPU, ~25 s each: IK, scene and command generation without the solver (r15 needs runs/k1)
    CUDA_VISIBLE_DEVICES= $P $T/run_lock_force.py dry_f5 --seed 5 --mode closed $POL --dry > $L/dry_f5.log 2>&1
    CUDA_VISIBLE_DEVICES= $P $T/run_lock.py dry_r15 --seed 5 --mode replay --ref k1 $POL --dry > $L/dry_r15.log 2>&1 ;;
  source)   # GPU, ~1 h: k1, the closed-loop run on seed 1 whose commands the control replays (the runner version of that date)
    $P $T/run_lock_v1.py k1 --seed 1 --mode closed $POL > $L/k1.log 2>&1
    $P $T/analyze_lock.py k1 > $L/k1.ana.log 2>&1 ;;
  closed)   # GPU, ~65 min on one H200: the page's closed-loop run
    $P $T/run_lock_force.py f5 --seed 5 --mode closed $POL > $L/f5.log 2>&1
    $P $T/analyze_lock.py f5 > $L/f5.ana.log 2>&1 ;;
  open)     # GPU, ~52 min: k1's commands replayed frame by frame on seed 5, same solver segments, no feedback
    $P $T/run_lock.py r15 --seed 5 --mode replay --ref k1 $POL > $L/r15.log 2>&1
    $P $T/analyze_lock.py r15 > $L/r15.ana.log 2>&1 ;;
  truth)    # CPU: ground truth from the simulated pins / plug (truth.npz, result.json), decisions vs truth, table
    $P $T/analyze_lock.py f5 > $L/f5.ana.log 2>&1; $P $T/analyze_lock.py r15 > $L/r15.ana.log 2>&1
    $P $T/eval_events.py f5; $P $T/replay_truth.py r15; $P $T/summary.py f5 r15 ;;
  video)    # GL tri-view check video -> $SW_OUT/render_audit/lockpick/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && $P $T/render_lock_fix.py --name f5 --every 4 --ss 1 --flex && $P $T/render_lock_fix.py --name r15 --every 4 --ss 1 --flex --t1 22.7 ;;
  capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures lockpick_f5 / lockpick_r15)
    cd $SW_FEM && for n in f5 r15; do c=lockpick_$n; rm -rf $LR/cap/$c; X=""; [ $n = r15 ] && X="--t1 22.7"   # r15 cut at 22.7 s (see README)
      CUDA_VISIBLE_DEVICES= $P $LAB/capture.py --cpu --fps 25 --out $LR/cap/$c -- $T/render_lock_fix.py --name $n --every 4 --ss 1 --flex $X --out $LR/cap/$c/_null.mp4; done ;;
  audit)    # CPU: per-frame interpenetration check of the geometry as the fixed renderer draws it; writes <out>.json / <out>.txt
    d=$SW_OUT/render_audit/lockpick; mkdir -p $d
    for n in f5 r15; do $P $T/audit_lock.py $n $d/${n}_flex --every 4 --mode flex > $d/${n}_flex.log 2>&1; done ;;
  *) echo "usage: run.sh keys|dry|source|closed|open|truth|video|capture|audit"; exit 1 ;;
esac
