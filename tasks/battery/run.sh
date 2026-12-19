#!/bin/bash
# Battery into a hand-held box, closed loop, and its open-loop control: exact commands of the runs on the page and of the runs they
# continue from (the page's runs are branches: they copy the source run's states up to the start of its "push" phase).
#   v14s4 = closed loop, policy v14, on start s4 (box offset -2/+1 mm, yaw 1 deg, spring x1.2, battery 4 mm off along its axis in the hand)
#   o14s4 = v14n's commands (v14 on the nominal start) replayed on s4
# Usage: run.sh <step>, steps below in order.
# GPU steps use the PATCHED solver cs_run_patched: solver_patches/springs.diff + solver_patches/buckle_patched.diff,
# binary at $SW_CS_RUN_PATCHED (default $SW_OUT/battery/cs_run_patched), run in $SW_SPRING_SRC.
# Run outputs: $SW_OUT/battery/runs/<name>/; logs: $SW_OUT/battery/logs/.
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T=$SW_BT/battery; P="$SW_PY -B"; O=$SW_OUT/battery; L=$O/logs; mkdir -p $L
LR=${LR:-$SW_OUT/lab_render}          # Lab-render work dir (captures, PNGs, videos)
LAB=${LAB:-$SW_RENDERING}         # Lab pipeline code (capture.py, lab_render.py); not part of this folder
S4="--off -2 1 --yaw 1 --k-scale 1.2 --bat-dx 4"   # hidden start s4 (scene only; never read by the policy)
R() { n=$1; shift; $P $T/run_bat.py $n --solver cs_run_patched "$@" > $L/$n.log 2>&1; $P $T/analyze_bat2.py $n > $L/$n.ana.log 2>&1; }
case "$1" in
  keys)     # CPU, ~25 s: bat_robot.Robot() rebuilds robot/*.npz if missing (committed; keys/tables regenerated equal to <= 3e-7).
            # Reads ../childcap/keys.npz.
    cd $T && CUDA_VISIBLE_DEVICES= $P -c "import bat_robot; bat_robot.Robot()" ;;
  dry)      # CPU, ~20 s: the open-loop control's command generation without the solver (needs runs/v10n)
    CUDA_VISIBLE_DEVICES= $P $T/run_bat.py dry_o10s4 --replay v10n --solver cs_run_patched $S4 --f-block 9 --dry > $L/dry_o10s4.log 2>&1 ;;
  source)   # GPU, in this order. Recorded by earlier revisions of run_bat.py (v7 / v10 policy); the page's runs use only their part
            # before "push" (v10 = v7 up to the press; v14 changed only push and later). --f-block 9 = the v7/v10 blocked threshold.
    R v7n --f-block 9                                          # closed loop, nominal start, from t = 0
    R v10n --branch v7n --branch-phase press --f-lat-settle 0.3 --f-block 9
    R v14n --branch v7n --branch-phase push                    # policy v14 on the nominal start: the commands the control replays
    R v10s4 $S4 --f-block 9                                    # closed loop on s4 from t = 0 (v10 policy)
    R o10s4 --replay v10n $S4 --f-block 9 ;;                   # open-loop replay of v10n on s4 from t = 0
  closed)   # GPU, ~14 min solver time on one H200: the page's closed-loop run, v10s4's states up to "push", then policy v14
    R v14s4 --branch v10s4 --branch-phase push $S4 ;;
  open)     # GPU, ~12 min solver time: o10s4's states up to "push", then v14n's commands frame by frame, same segments, no feedback
    R o14s4 --replay v14n --branch o10s4 --branch-phase push $S4 ;;
  truth)    # CPU: ground truth from the simulated battery / box / plate (truth.npz; FINAL line = seated flag, + end gap, tilt) + table
    for n in v14s4 o14s4; do $P $T/analyze_bat2.py $n > $L/$n.ana.log 2>&1; tail -1 $L/$n.ana.log; done; $P $T/summarize.py v14s4 o14s4 ;;
  video)    # GL tri-view check video -> $SW_OUT/render_audit/battery/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && for n in v14s4 o14s4; do $P $T/render_bat_fix.py --name $n --every 2 --ss 1; done ;;
  capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures battery_v14s4f / battery_o14s4f)
    cd $SW_FEM && for n in v14s4 o14s4; do c=battery_${n}f; rm -rf $LR/cap/$c
      CUDA_VISIBLE_DEVICES= $P $LAB/capture.py --cpu --fps 25 --out $LR/cap/$c -- $T/render_bat_fix.py --name $n --every 2 --ss 1 --out $LR/cap/$c/_null.mp4; done ;;
  audit)    # CPU: per-frame interpenetration audit of the drawn robot vs box / battery / table (driver in ../buckle/tools)
    d=$SW_OUT/render_audit/battery/audit; mkdir -p $d
    for n in v14s4 o14s4; do $P $SW_BT/buckle/tools/audit_run.py $T/adapter_bat.py $n --every 2 --out $d/${n}_orig.json > $d/${n}_orig.log 2>&1; done ;;
  *) echo "usage: run.sh keys|dry|source|closed|open|truth|video|capture|audit"; exit 1 ;;
esac
