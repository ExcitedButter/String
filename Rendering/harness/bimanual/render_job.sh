#!/bin/bash
# render_job.sh <capture name> <task json> <frames spec a:b:s|all|list> [extra lab_render args]  -- one chunk on one GPU
# Work dir $LR (default $SW_OUT/lab_render): cap/<name> in, png/<name> out (override with --out), logs/. Task json: a file
# name under tasks/daily_life/<id>/render_presets/ or a path. Blender python: $SW_BLENDER_PY (default $SW_OUT/venv-blender/bin/python).
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
H=$SW_RENDERING; L=${LR:-$SW_OUT/lab_render}; BPY=${SW_BLENDER_PY:-$SW_OUT/venv-blender/bin/python}; n=$1; t=$2; f=$3; shift 3
tj=$t
if [[ ! -f "$tj" ]]; then
  task=${t%%_*}
  task=${task%.json}
  [[ "$task" != cradle ]] || task=cats_cradle
  tj="$SW_BT/$task/render_presets/$t"
fi
[[ -f "$tj" ]] || { echo "Missing camera preset $tj" >&2; exit 2; }
mkdir -p "$L/logs" "$L/png/$n"
T0=$(date +%s)
"$BPY" "$H/lab_render.py" --cap "$L/cap/$n" --out "$L/png/$n" --task "$tj" --frames "$f" --skip-existing "$@" 2>&1 | grep -E "\[lab\]|Studio|Error|Traceback|error|CUDA|line [0-9]" > "$L/logs/render_${n}_${f//[:,]/_}.log"
status=${PIPESTATUS[0]}
echo "render $n $f exit $status $(( $(date +%s)-T0 ))s on $(hostname) gpu $CUDA_VISIBLE_DEVICES" >> "$L/logs/results.txt"
exit "$status"
