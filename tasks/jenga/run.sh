#!/bin/bash
# Jenga by feel: the exact commands of the runs on the page (no queue wrappers; run the episodes on a GPU worker).
#   bash run.sh lib        the open-loop IK plan library lib/L<layer> (CPU), hand lifted 6 cm before each park move
#   bash run.sh closed     closed loop c9r (seed 9), then its ground truth
#   bash run.sh open       open-loop control o9r (same seed, same candidate order, no probing), then its ground truth
#   bash run.sh capture    Lab capture of c9r and o9r (CPU, ../lab_render/capture.sh)
#   bash run.sh render     Blender Lab render + encode of both captures, close and wide (GPU, ../lab_render/render_all.sh)
#   bash run.sh audit      CPU interpenetration audit of c9r and o9r (as rendered)
# Outputs: $SW_OUT/render_audit/jenga/resim (lib/, runs/<name>); override the sub-directory with SW_JENGA_DIR.
set -eu
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
H="$SW_BT/jenga"; export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
J="$SW_OUT/${SW_JENGA_DIR:-render_audit/jenga/resim}"; mkdir -p "$J"
case "${1:-}" in
  lib)     cd "$SW_FEM"
           for c in 8:L 6:R 10:L 4:R 12:L; do l=${c%%:*}       # candidate layer : poking hand
             "$SW_PY" -B "$H/gen_jenga_motion3_lift.py" --out "$J/lib/L$l" --pokes $c --squeeze 0.2 --under -0.05 --carry-y -18 --drop-z 3.6 --tip-deg -65 \
                 --settled "$H/data/settled_loose10.json" --park-lift 6; done
           CUDA_VISIBLE_DEVICES= "$SW_PY" -B "$H/check_lib_table.py" "$J/lib" 8 6 10 4 12 ;;
  closed)  "$SW_PY" -B "$H/run_jenga_loop.py" c9r --seed 9 --mode closed; "$SW_PY" -B "$H/eval_loop.py" c9r ;;
  open)    "$SW_PY" -B "$H/run_jenga_loop.py" o9r --seed 9 --mode open --n-extract 2 --max-cands 2; "$SW_PY" -B "$H/eval_loop.py" o9r ;;
  capture) LR=${LR:-$SW_OUT/lab_render}      # shared Lab-render tools: ../lab_render (README there)
           bash "$SW_RENDERING/capture.sh" jenga_c9r "$H/render_loop_fix.py" --runs "$J" --name c9r --every 4 --ss 1 --flex --out "$LR/cap/jenga_c9r/_null.mp4"
           bash "$SW_RENDERING/capture.sh" jenga_o9r "$H/render_loop_fix.py" --runs "$J" --name o9r --skip 26.4:28.2 --every 4 --ss 1 --flex --out "$LR/cap/jenga_o9r/_null.mp4" ;;
  render)  for c in jenga_c9r jenga_o9r; do bash "$SW_RENDERING/render_all.sh" $c jenga close wide; done ;;
  audit)   for n in c9r o9r; do CUDA_VISIBLE_DEVICES= "$SW_PY" -B "$H/audit_jenga.py" $n "$SW_OUT/render_audit/jenga/${n}_flex" --every 4 --mode flex --root "$J"; done ;;
  *) sed -n 2,9p "$0"; exit 2 ;;
esac
