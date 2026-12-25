#!/bin/bash
# capture.sh <capture name> <renderer.py> [renderer args...] : run a task's GL renderer under capture.py on the CPU at 25 fps
# (the cap() helper of the original capture scripts). Writes $LR/cap/<name> and $LR/logs/cap_<name>.log (LR default $SW_OUT/lab_render).
# Most renderers also need --out $LR/cap/<name>/_null.mp4 among their args (their own video writer is swallowed anyway).
source "$(dirname "${BASH_SOURCE[0]}")/../../Objects/bimanual/common/env.sh"
L=${LR:-$SW_OUT/lab_render}; n=$1; shift; rm -rf $L/cap/$n; mkdir -p $L/logs
cd $SW_FEM && CUDA_VISIBLE_DEVICES= nice $SW_PY -B $SW_RENDERING/capture.py --cpu --fps 25 --out $L/cap/$n -- "$@" > $L/logs/cap_$n.log 2>&1
echo "$n exit $? $(date +%H:%M:%S)"
