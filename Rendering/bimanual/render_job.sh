#!/bin/bash
# render_job.sh <capture name> <task json> <frames spec a:b:s|all|list> [extra lab_render args]  -- one chunk on one GPU
# Work dir $LR (default $SW_OUT/lab_render): cap/<name> in, png/<name> out (override with --out), logs/. Task json: a file
# name in this folder's tasks/ or a path. Blender python: $SW_BLENDER_PY (default $SW_OUT/venv-blender/bin/python).
source "$(dirname "${BASH_SOURCE[0]}")/../../Objects/bimanual/common/env.sh"
H=$SW_RENDERING; L=${LR:-$SW_OUT/lab_render}; BPY=${SW_BLENDER_PY:-$SW_OUT/venv-blender/bin/python}; n=$1; t=$2; f=$3; shift 3
tj=$t; [ -f "$tj" ] || tj=$SW_BT/render_presets/$t
mkdir -p $L/logs $L/png/$n
T0=$(date +%s)
$BPY $H/lab_render.py --cap $L/cap/$n --out $L/png/$n --task $tj --frames "$f" --device GPU --skip-existing "$@" 2>&1 | grep -E "\[lab\]|Error|Traceback|error|CUDA|line [0-9]" > $L/logs/render_${n}_${f//[:,]/_}.log
echo "render $n $f exit ${PIPESTATUS[0]} $(( $(date +%s)-T0 ))s on $(hostname) gpu $CUDA_VISIBLE_DEVICES" >> $L/logs/results.txt
