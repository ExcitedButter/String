#!/bin/bash
# Pick up exactly one sheet: the exact commands of the runs on the page (no queue wrappers; run the simulation steps on a GPU worker).
#   bash run.sh closed     closed loop f1 (strict force-only rule; the run on the page), then its ground truth
#   bash run.sh open       open-loop control o1 on the same start, then its ground truth
#   bash run.sh retest     the rest of the 6-start re-test: closed f2..f6 and open o2..o6
#   bash run.sh dev5       the 5 development episodes behind "5 of 5" (+ open-loop o2), in $SW_OUT/onesheet
#   bash run.sh capture    Lab capture of f1 and o1 (CPU, ../lab_render/capture.sh)
#   bash run.sh render     Blender Lab render + encode of both captures, close and wide (GPU, ../lab_render/render_all.sh)
#   bash run.sh audit      CPU interpenetration audit of f1 (as rendered)
# Outputs: $SW_OUT/sweep/onesheet/runs/<name> (override the sub-directory with SW_ONESHEET_DIR).
set -eu
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
H="$SW_BT/onesheet"; export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
COMMON="--n-sheets 6 --mu-plate 0.5 --K 500.0 --fmax 1.0 --n-star 0.5 --n-hold 0.25 --r-one 0.45 --rub-speed 0.3 --rub-max 0.2 --char-max 0.45 --slip-frac 0.9 --drag-speed 1.0 --drag 1.0 --retreat 1.4 --lift 5.0 --lift-back 2.0 --lift-x -2.0 --ol-gap -0.09 --ol-hold -0.09 --max-iter 3 --lat0 0.2 --pieces 0 --check-pen --kb 0.0037"
# the six hidden starts of the re-test: name s2(cm) mu_pp mu_fp depth_err(cm)
STARTS="1:0.9:0.24:0.74:0.05 2:0.6:0.26:0.88:-0.05 3:1.4:0.23:0.87:0.05 4:0.3:0.21:0.89:-0.1 5:0.3:0.29:0.80:0.2 6:0.9:0.21:0.76:0.0"
start(){ for s in $STARTS; do [ "${s%%:*}" = "$1" ] && { IFS=: read -r _ S2 MPP MFP DE <<< "$s"; echo "--s2 $S2 --mu-pp $MPP --mu-fp $MFP --depth-err $DE"; }; done; }
closed(){ k=$1; "$SW_PY" -B "$H/run_episode_force.py" f$k --mode closed $(start $k) $COMMON; "$SW_PY" -B "$H/analyze_one.py" f$k; }
open_(){ k=$1; "$SW_PY" -B "$H/run_episode.py" o$k --mode open $(start $k) --check-pen; "$SW_PY" -B "$H/analyze_one.py" o$k; }
case "${1:-}" in
  closed) closed 1 ;;
  open)   open_ 1 ;;
  retest) for k in 2 3 4 5 6; do closed $k; open_ $k; done ;;
  dev5)   export SW_ONESHEET_DIR=onesheet
          for spec in "f1b --s2 1.8" "f2 --s2 0.4" "r1 --s2 1.0 --mu-pp 0.3 --mu-fp 0.7 --depth-err 0.2" "r2 --s2 0.2 --mu-pp 0.2 --mu-fp 0.9 --depth-err -0.1" \
                      "r3 --s2 0.7 --mu-pp 0.2 --mu-fp 0.7 --depth-err 0.3" "o2 --mode open --s2 0.4"; do
            set -- $spec; "$SW_PY" -B "$H/run_episode.py" "$@" --check-pen; "$SW_PY" -B "$H/analyze_one.py" "$1"; done ;;
  capture) LR=${LR:-$SW_OUT/lab_render}      # shared Lab-render tools: ../lab_render (README there)
          for n in f1 o1; do bash "$SW_RENDERING/capture.sh" onesheet_$n "$H/render_one_fix.py" --name $n --every 4 --ss 1 --out "$LR/cap/onesheet_$n/_null.mp4"; done ;;
  render) for n in f1 o1; do bash "$SW_RENDERING/render_all.sh" onesheet_$n onesheet close wide; done ;;
  audit)  CUDA_VISIBLE_DEVICES= "$SW_PY" -B "$H/audit_one.py" "$SW_OUT/${SW_ONESHEET_DIR:-sweep/onesheet}/runs/f1" "$SW_OUT/render_audit/onesheet/f1_env" --every 4 --mode env ;;
  *) sed -n 2,10p "$0"; exit 2 ;;
esac
