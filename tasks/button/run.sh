#!/bin/bash
# Button through a buttonhole: the exact commands of the runs on the page (no queue wrappers; run the solver steps on a GPU worker).
#   bash run.sh hand       thumb-push hand motion ik_tp2 (from the committed base hand/ik_p7) and its baked colliders asset_tp2 (CPU)
#   bash run.sh closed     closed loop v51p3 (buttonhole cloth shifted +3 mm), then its measurements
#   bash run.sh open       open-loop control ol_shift2 on the same shift, then its measurements
#   bash run.sh summary    one line per run (FASTENED or not)
#   bash run.sh retest     the 5-start re-test (closed c3..c7 / open o3..o7)
#   bash run.sh capture    Lab capture of v51p3 and ol_shift2 (CPU, ../lab_render/capture.sh)
#   bash run.sh render     Blender Lab render + encode of both captures, close and wide (GPU, ../lab_render/render_all.sh)
#   bash run.sh audit      CPU interpenetration audit of v51p3 (as rendered)
# Outputs: $SW_OUT/button (override the sub-directory with SW_BUTTON_DIR).
set -eu
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
H="$SW_BT/button"; B="$SW_OUT/${SW_BUTTON_DIR:-button}"; mkdir -p "$B/hand"; export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
# options of the open-loop control (= tp4 = ol_shift2 except the start); the scene generator is gen_button3.py
ol_opts(){ echo "--poses $B/hand/ik_tp2/poses.npz --asset $B/hand/asset_tp2 --slit 5.5 --phi 55.0 --speed 2.0 --m0 0.4 --m1 1.6 --frac 0.85 --push 0.5 --pull 0.4 --entry-x 1.0 --slack 1.2
 --pull-y 1.5 --pull-z 5.0 --pinch --no-patch --mu-mem 1500.0 --k-bend 3e-05 --t-cloth 0.0005 --rho-cloth 400.0 --E-stud 1e8 --rho-stud 600.0 --a-back 0.0 --thread-k 30000.0
 --thread-len 0.06 --mu-cloth-stud 0.25 --mu-cloth 0.3 --mu-hand-cloth 0.8 --mu-hand-stud 0.8 --kmin 3 --inner 10 --dt 0.002 --compliant left_thumb,right_thumb --hands left,right
 --fc-E 5e6 --no-rigid-coarse --edge-freeze 175,231 --eps-v 0.001 --fc-K 5000.0 --fc-Fmax 20.0 --fc-mu 0.8"; }
hand_(){ (cd "$B" && "$SW_PY" -B "$H/hand/gen_thumbpush.py" --out "$B/hand/ik_tp2" --meas "$H/hand/meas_pg1_2000.npz" --push 3.2)
         (cd "$SW_FEM" && "$SW_PY" -B tool/bake_hand_motion.py --motion "$B/hand/ik_tp2/motion.npz" --out "$B/hand/asset_tp2"); }
closed(){ n=$1; shift; "$SW_PY" -B "$H/tactile_button51.py" $n "$@"
          "$SW_PY" -B "$H/fix_gidx.py" $n; "$SW_PY" -B "$H/analyze_button3.py" $n; "$SW_PY" -B "$H/pinch_metrics.py" $n; }
open_(){ n=$1; shift; (cd "$B" && "$SW_PY" -B "$H/gen_button3.py" $n $(ol_opts) "$@")
          (cd "$SW_SPRING_SRC" && "$SW_CS_RUN_SPRING" "$B/$n.json")
          "$SW_PY" -B "$H/analyze_button3.py" $n; "$SW_PY" -B "$H/pinch_metrics.py" $n; }
case "${1:-}" in
  hand)    hand_ ;;
  closed)  closed v51p3 --b-shift 0.3 ;;
  open)    open_ ol_shift2 --b-shift 0.3 ;;
  summary) "$SW_PY" -B "$H/summary5.py" v51p3 ol_shift2 ;;
  retest)  # starts 3..7: b_shift (cm) b_yaw (deg); originally run in $SW_OUT/sweep/button
           export SW_BUTTON_DIR=sweep/button; B="$SW_OUT/sweep/button"; mkdir -p "$B/hand"
           [ -d "$B/hand/asset_tp2" ] || hand_      # the same hand motion (the original sweep copy is identical)
           for s in "3 -0.19 0.0" "4 -0.16 3.9" "5 -0.26 2.9" "6 0.16 3.0" "7 0.16 1.5"; do set -- $s
             closed c$1 --b-shift $2 --b-yaw $3; open_ o$1 --b-shift $2 --b-yaw $3; done
           "$SW_PY" -B "$H/summary5.py" c3 c4 c5 c6 c7 o3 o4 o5 o6 o7 ;;
  capture) LR=${LR:-$SW_OUT/lab_render}      # shared Lab-render tools: ../lab_render (README there)
           bash "$SW_RENDERING/capture.sh" button_v51p3x "$H/render_button5_fix.py" --name v51p3 --out "$LR/cap/button_v51p3x/_null.mp4" --every 2 --ss 1 --flex
           bash "$SW_RENDERING/capture.sh" button_ol_shift2 "$H/render_button5_fix.py" --name ol_shift2 --out "$LR/cap/button_ol_shift2/_null.mp4" --every 2 --ss 1 --flex ;;
  render)  for c in button_v51p3x button_ol_shift2; do bash "$SW_RENDERING/render_all.sh" $c button close wide; done ;;
  audit)   CUDA_VISIBLE_DEVICES= "$SW_PY" -B "$H/audit_button.py" v51p3 "$SW_OUT/render_audit/button/v51p3_flexclear" --every 2 --mode flex --clear ;;
  *) sed -n 2,11p "$0"; exit 2 ;;
esac
