#!/bin/bash
set -eu
umask 077
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
LOGS="$(cd -P "$HERE/real_robot/runs" && pwd)"
export H4D_PYTHON="$HERE/environment/python-env/bin/python"
export PYTHONNOUSERSITE=1
unset PYTHONPATH
cd "$ROOT"
NAME="arm-review-$(date +%Y%m%d-%H%M%S)-$$"
DEVICES="$HERE/environment/robot-station.json"
echo "开始双臂只读检查。先收集 20 秒高速反馈，再接收每臂 100 帧详细反馈。不会复位、使能或驱动手臂。"
/bin/bash String_Agent/harness.sh sim2real-read "$DEVICES" "$LOGS/$NAME-fast" --monitor-seconds 20
/bin/bash String_Agent/harness.sh sim2real-read "$DEVICES" "$LOGS/$NAME-rich" --samples 100
"$H4D_PYTHON" -I -B "$HERE/real_robot/review_arms.py" "$LOGS/$NAME-fast" "$LOGS/$NAME-rich" "$LOGS/$NAME"
