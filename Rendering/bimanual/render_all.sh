#!/bin/bash
# render_all.sh <capture name> <task> [view ...] : render one capture in the Lab look and encode it, without a queue.
# Replaces the cluster-queue scripts of the original (submit_all.sh / submit_batch*.sh -> render_job2.sh -> render_worker*.sh):
# same 130-frame chunks starting at frame 1, same render_job.sh per chunk, same encode_from1.sh.
#   view close -> tasks/<task>.json, wide -> tasks/<task>_wide.json, cut -> tasks/<task>_cut.json (lockpick, childcap, buckle, battery)
#   PNGs in $LR/png/<capture>_<view>/, video $LR/videos/<capture>_<view>.mp4. Default views: close wide.
# Chunks run one after another here; set LAUNCH to a one-GPU job launcher (e.g. LAUNCH="srun --gres=gpu:1 -c 8") to place them.
source "$(dirname "${BASH_SOURCE[0]}")/../../Objects/bimanual/common/env.sh"
H=$SW_RENDERING; L=${LR:-$SW_OUT/lab_render}; CH=130; cap=$1; t=$2; shift 2; views=${*:-close wide}
n=$(ls $L/cap/$cap/frames | grep -c json)
for view in $views; do
  case $view in close) tj=$t.json;; wide) tj=${t}_wide.json;; cut) tj=${t}_cut.json;; *) echo "unknown view $view"; exit 1;; esac
  for ((a=1; a<n; a+=CH)); do b=$((a+CH)); $LAUNCH bash $H/render_job.sh $cap $tj $a:$b:1 --out $L/png/${cap}_$view; done
  bash $H/encode_from1.sh png/${cap}_$view ${cap}_$view
done
