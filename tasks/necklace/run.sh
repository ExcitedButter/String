#!/bin/bash
# Necklace onto a neck, run f8 (the run on the page): exact commands, in order.
# f8 is the last link of a restart chain (each restart re-plans only the motion after the restart step):
#   f5  hand motion ik_f3, steps 0..10200                       (only steps 0..6000 are used)
#   f7  hand motion ik_f7, restarts from f5's checkpoint 6000    (only steps 6000..7000 are used)
#   f8  hand motion ik_f8, restarts from f7's checkpoint 7000 -> 10800 (21.6 s; the video stops at 18.6 s)
#   bash run.sh                 all stages
#   bash run.sh motion bake     only these stages
# Stages: motion bake (CPU)  scene_f5 sim_f5 scene_f7 sim_f7 scene_f8 sim_f8 (scene: CPU, sim: GPU, spring build)
#         analyze check (CPU)  render (GPU/EGL).
# Outputs go to $SW_OUT/necklace (and $SW_OUT/render_audit/necklace), outside the repository.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T="$SW_BT/necklace"; NK="$SW_OUT/necklace"; mkdir -p "$NK/logs"
export PYTHONDONTWRITEBYTECODE=1
SCA="--fc --inner 20 --fmax 12 --K 8000 --mu-fc 1.0 --mu-hand 1.0"      # force-controlled thumbs (no pads), same for f5, f7, f8
sim() { (cd "$SW_SPRING_SRC" && "$SW_CS_RUN_SPRING" "$NK/$1.json" > "$NK/logs/$1.log" 2>&1); }   # spring build (solver_patches/springs.diff)
for s in ${*:-motion bake scene_f5 sim_f5 scene_f7 sim_f7 scene_f8 sim_f8 analyze check render}; do
  echo "== necklace f8: $s"
  case $s in
    motion)  # IK of both arms (thumb-index pinch of the two tabs); --set overrides the layout of nk_scene.P (cm)
             "$SW_PY" -B "$T/gen_nk_motion.py" --out ik_f3 --set gap=0.64 xw=10 zcar=27.5 rail=0.1 --thumb-gap 0.28
             "$SW_PY" -B "$T/gen_nk_motion.py" --out ik_f7 --set gap=0.64 xw=10 zcar=27.5 rail=0.1 zin_extra=0.45 --thumb-gap 0.28
             "$SW_PY" -B "$T/gen_nk_motion.py" --out ik_f8 --set gap=0.64 xw=10 zcar=27.5 rail=0.1 zin_extra=0.45 ease=1.2 --thumb-gap 0.28 ;;
    bake)    for ik in ik_f3 ik_f7 ik_f8; do
               (cd "$SW_FEM" && "$SW_PY" -B tool/bake_hand_motion.py --motion "$NK/$ik/motion.npz" --out "$NK/asset_$ik"); done ;;
    scene_f5) "$SW_PY" -B "$T/gen_nk_scene.py" f5 --asset asset_ik_f3 $SCA ;;
    sim_f5)   sim f5 ;;
    scene_f7) "$SW_PY" -B "$T/gen_nk_scene.py" f7 --asset asset_ik_f7 $SCA --restart f5:6000 ;;   # links f5's frames < 6000 into f7/
    sim_f7)   sim f7 ;;
    scene_f8) "$SW_PY" -B "$T/gen_nk_scene.py" f8 --asset asset_ik_f8 $SCA --restart f7:7000 ;;   # links f7's frames < 7000 into f8/
    sim_f8)   sim f8 ;;
    analyze) "$SW_PY" -B "$T/analyze_nk.py" f8 > "$NK/logs/f8_analysis.txt" 2>&1      # clasp topology, captive length, hold after release
             "$SW_PY" -B "$T/analyze_fc.py" f8 > "$NK/logs/f8_fc.txt" 2>&1             # thumb force; tab slip and rotation in the pinch
             grep -A4 "after the release" "$NK/logs/f8_analysis.txt"; grep "tab [LR] vs" "$NK/logs/f8_fc.txt" ;;
    check)   "$SW_PY" -B "$T/check_nk.py" f8 4 fixed ;;                    # drawn robot vs objects -> render_audit/necklace/pen_f8_fixed.json
    render)  mkdir -p "$SW_OUT/render_audit/necklace"
             (cd "$SW_FEM" && "$SW_PY" -B "$T/render_nk_fix.py" --name f8 --every 2 --tmax 18.6 --out "$SW_OUT/render_audit/necklace/f8_fix.mp4") ;;
    *) echo "unknown stage $s"; exit 2 ;;
  esac
done
