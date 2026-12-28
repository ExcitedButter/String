#!/bin/bash
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
SW_OUT="$(cd -P "$HERE/../real_robot/runs/.." && pwd)"
export H4D_PYTHON="$HERE/../environment/python-env/bin/python"
cd "$ROOT"
DIR="$SW_OUT/calibration/w2-$(date +%Y%m%d-%H%M%S)-$$"
bash String_Agent/harness.sh sim2real-calibrate "$HERE/inputs" "$DIR" --vision-python "$H4D_PYTHON"
printf '离线结果目录 %s\n' "$DIR"
