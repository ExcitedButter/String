#!/bin/bash
# Turn exactly one page by feel: the exact commands of the runs on the page (no queue wrappers; run the episodes on a GPU worker).
#   bash run.sh closed     closed loop pt-fD (hidden start D), then its ground truth
#   bash run.sh open       open-loop control pt-oD (replay of pt-m1's commands on start D), then its ground truth
#   bash run.sh starts     the other unseen starts A, B, C: closed pt-eA/pt-yA, pt-eB/pt-yB, pt-eC; open pt-oA, pt-oB, pt-oC
#   bash run.sh retest     the 5-start re-test (closed c1 c2 c3 c4 c6 / open o1 o2 o3 o4 o6), in $SW_OUT/sweep/pageturn
#   bash run.sh capture    Lab capture of pt-fD and pt-oD (CPU, ../lab_render/capture.sh)
#   bash run.sh render     Blender Lab render + encode of both captures, close and wide (GPU, ../lab_render/render_all.sh)
#   bash run.sh audit      CPU interpenetration audit of pt-fD and pt-oD (as rendered)
# Outputs: $SW_OUT/pageturn/runs/<name> (override the sub-directory with SW_PAGETURN_DIR).
set -eu
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
H="$SW_BT/pageturn"; export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
REF="$H/data/pt-m1"           # commands.json of the reference episode pt-m1, replayed by every open-loop control
ep(){ n=$1; shift; "$SW_PY" -B "$H/run_pt.py" $n "$@"; "$SW_PY" -B "$H/analyze_pt.py" $n; }
case "${1:-}" in
  closed)  ep pt-fD --mode closed --dz -1.0 --mu-pair 0.5 --max-tries 4 ;;
  open)    ep pt-oD --mode open --replay "$REF" --dz -1.0 --mu-pair 0.5 ;;
  starts)  # A: book +1.5 mm; B: book -1.5 mm, paper-paper 0.35; C: book +1.0 mm, stuck top pair 0.8.
           # pt-eA/eB/eC ran round 2 (run_pt_v2.py = run_pt.py --release v2); pt-yA/yB continue eA/eB from their last drag with the final policy
           ep pt-eA --mode closed --dz 1.5 --max-tries 4 --release v2;              ep pt-yA --mode closed --dz 1.5 --max-tries 4 --branch runs/pt-eA
           ep pt-eB --mode closed --dz -1.5 --mu-pp 0.35 --max-tries 4 --release v2; ep pt-yB --mode closed --dz -1.5 --mu-pp 0.35 --max-tries 4 --branch runs/pt-eB
           ep pt-eC --mode closed --dz 1.0 --mu-pair 0.8 --max-tries 4 --release v2
           ep pt-oA --mode open --replay "$REF" --dz 1.5
           ep pt-oB --mode open --replay "$REF" --dz -1.5 --mu-pp 0.35
           ep pt-oC --mode open --replay "$REF" --dz 1.0 --mu-pair 0.8 ;;
  retest)  export SW_PAGETURN_DIR=sweep/pageturn
           for s in "1 --dz -0.1 --mu-pp 0.34 --mu-pair 0.73" "2 --dz -0.9 --mu-pp 0.24" "3 --dz 0.9 --mu-pp 0.27 --mu-pair 0.63" \
                    "4 --dz -0.6 --mu-pp 0.32 --mu-pair 0.64" "6 --dz 1.2 --mu-pp 0.25"; do set -- $s; k=$1; shift
             ep c$k --mode closed "$@"; ep o$k --mode open --replay "$REF" "$@"; done ;;
  capture) LR=${LR:-$SW_OUT/lab_render}      # shared Lab-render tools: ../lab_render (README there)
           bash "$SW_RENDERING/capture.sh" pageturn_fDx "$H/render_pt_fix.py" --name pt-fD --every 4 --ss 1 --flex --out "$LR/cap/pageturn_fDx/_null.mp4"
           bash "$SW_RENDERING/capture.sh" pageturn_oDx "$H/render_pt_fix.py" --name pt-oD --every 4 --ss 1 --flex --out "$LR/cap/pageturn_oDx/_null.mp4" ;;
  render)  for c in pageturn_fDx pageturn_oDx; do bash "$SW_RENDERING/render_all.sh" $c pageturn close wide; done ;;
  audit)   for n in pt-fD pt-oD; do CUDA_VISIBLE_DEVICES= "$SW_PY" -B "$H/audit_pt.py" $n "$SW_OUT/render_audit/pageturn/${n}_flex" --every 4 --mode flex; done ;;
  *) sed -n 2,10p "$0"; exit 2 ;;
esac
