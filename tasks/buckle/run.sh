#!/bin/bash
# Side-release buckle release, closed loop, and its fixed-command control: exact commands of the runs on the page.
#   r7_L135      = closed loop (force-only release policy), buckle latched at the start, prongs x1.35 stiffer (hidden)
#   r7_open_L135 = r6_L13g's recorded commands replayed on the x1.35 start (r6_L13g = the same policy on a x1.3 start)
# Usage: run.sh <step>, steps below in order.
# GPU steps use the PATCHED solver cs_run_patched: solver_patches/springs.diff + solver_patches/buckle_patched.diff,
# binary at $SW_CS_RUN_PATCHED (default $SW_OUT/buckle/cs_run_patched), run in $SW_SPRING_SRC.
# Run outputs: $SW_OUT/buckle/runs/<name>/; logs: $SW_OUT/buckle/logs/.
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T=$SW_BT/buckle; P="$SW_PY -B"; O=$SW_OUT/buckle; L=$O/logs; mkdir -p $L
LR=${LR:-$SW_OUT/lab_render}          # Lab-render work dir (captures, PNGs, videos)
LAB=${LAB:-$SW_RENDERING}         # Lab pipeline code (capture.py, lab_render.py); not part of this folder
# release policy arguments exactly as submitted (r6_L13g with run_bk7.py; r7_L135 adds --p-end-clear 0.9 in run_bk8.py).
# --regrip-left appears twice in the submitted commands; the last value (12) is the one used.
REL="--sq-mode force --ipress 0 --sq-max-mm 10 --recentre -0.7 0.7 -1.4 1.4 -2.1 2.1 -2.8 2.8 --regrip-left 7 --shift-y 1.5 --follow-y 0.03
 --follow-src tm --sq-travel 3 4.5 --travel-step 0.75 --dsq 0.05 --f-cap 5.5 6 --lag-axis x --lag-hold 1.2 --rib-check 0.2 --force-only"
case "$1" in
  keys)     # CPU, ~15 s: bk_robot.Robot() rebuilds keys.npz / tables.npz next to bk_robot.py if they are missing (committed;
            # regenerated bit-identical). Reads ../childcap/keys.npz and cap_mesh.py.
    cd $T && CUDA_VISIBLE_DEVICES= $P -c "import bk_robot; bk_robot.Robot()" ;;
  dry)      # CPU, ~15 s: the control's command generation without the solver (needs runs/r6_L13g)
    CUDA_VISIBLE_DEVICES= $P $T/run_bk8.py dry_r7_open_L135 --start latched --k-scale 1.35 --replay r6_L13g --dry > $L/dry_r7_open_L135.log 2>&1 ;;
  source)   # GPU, ~35 min on one H200: r6_L13g, the closed-loop release on the x1.3 start whose commands the control replays
    $P $T/run_bk7.py r6_L13g --start latched --fasten none --k-scale 1.3 $REL --regrip-left 12 --fmax 10 > $L/r6_L13g.log 2>&1
    $P $T/analyze_bk3.py r6_L13g > $L/r6_L13g.ana.log 2>&1 ;;
  closed)   # GPU, ~37 min: the page's closed-loop run
    $P $T/run_bk8.py r7_L135 --start latched --fasten none --k-scale 1.35 $REL --p-end-clear 0.9 --fmax 10 --regrip-left 12 > $L/r7_L135.log 2>&1
    $P $T/analyze_bk3.py r7_L135 > $L/r7_L135.ana.log 2>&1 ;;
  open)     # GPU, ~34 min: r6_L13g's commands (incl. its per-segment force caps) replayed frame by frame, same segments, no feedback
    $P $T/run_bk8.py r7_open_L135 --start latched --k-scale 1.35 --replay r6_L13g > $L/r7_open_L135.log 2>&1
    $P $T/analyze_bk3.py r7_open_L135 > $L/r7_open_L135.ana.log 2>&1 ;;
  truth)    # CPU: ground truth from the simulated parts (insertion, prong deflection, ear engagement; analysis.json, truth.npz)
    for n in r7_L135 r7_open_L135; do $P $T/analyze_bk3.py $n > $L/$n.ana.log 2>&1; done ;;
  video)    # GL tri-view check video, hands only -> $SW_OUT/render_audit/buckle/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && for n in r7_L135 r7_open_L135; do $P $T/render_bk_fix.py --name $n --hide-arms --every 2 --ss 1; done ;;
  capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures buckle_r7L135 / buckle_r7oL135)
    cd $SW_FEM && for p in "r7_L135 buckle_r7L135" "r7_open_L135 buckle_r7oL135"; do set -- $p; rm -rf $LR/cap/$2
      CUDA_VISIBLE_DEVICES= $P $LAB/capture.py --cpu --fps 25 --out $LR/cap/$2 -- $T/render_bk_fix.py --name $1 --hide-arms --every 2 --ss 1 --out $LR/cap/$2/_null.mp4; done ;;
  audit)    # CPU, ~12 min per run: per-frame interpenetration audit of the IK-drawn robot (orig) and of the fixed drawing (tipfix)
    d=$SW_OUT/render_audit/buckle/audit; mkdir -p $d
    for n in r7_L135 r7_open_L135; do $P $T/tools/audit_run.py $T/adapter_bk.py $n --every 2 --out $d/${n}_orig.json > $d/${n}_orig.log 2>&1; done
    $P $T/tools/audit_run.py $T/adapter_bk.py r7_L135 --fixed --every 4 --out $d/r7_L135_tipfix.json > $d/r7_L135_tipfix.log 2>&1
    $P $T/tools/summ_audit.py $d/r7_L135_tipfix_rows.json ;;
  *) echo "usage: run.sh keys|dry|source|closed|open|truth|video|capture|audit"; exit 1 ;;
esac
