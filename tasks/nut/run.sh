#!/bin/bash
# Nut down a bolt, run screw8_i3 (the run on the page; Lab capture nut_s8i3): exact commands, in order.
#   bash run.sh                 all stages
#   bash run.sh motion bake     only these stages
# Stages: motion bake scene (CPU)  sim (GPU, stock solver)  analyze check (CPU)  render (GPU/EGL).
# Outputs go to $SW_OUT/nut (and $SW_OUT/render_audit/nut), outside the repository.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T="$SW_BT/nut"; N="$SW_OUT/nut"; mkdir -p "$N/hand" "$N/logs"
CS_RUN="${SW_CS_RUN:-$SW_FEM/build/release/cs_run}"          # stock solver build (no patch)
export PYTHONDONTWRITEBYTECODE=1
for s in ${*:-motion bake scene sim analyze check render}; do
  echo "== nut screw8_i3: $s"
  case $s in
    motion)  # IK of both arms: index fingers take turns pushing the nut's arms (8 strokes) -> hand/v3/motion.npz
             # calib_cache.json: finger-to-arm contact offsets measured by an earlier run of this script (run v2s; skips the slow calibration)
             cp "$T/hand/calib_cache.json" "$N/hand/"
             (cd "$N/hand" && "$SW_PY" -B "$T/hand/gen_nut_motion.py" --out v3 --calib-cache calib_cache.json) ;;
    bake)    (cd "$SW_FEM" && "$SW_PY" -B tool/bake_hand_motion.py --motion "$N/hand/v3/motion.npz" --out "$N/hand/asset_v3") ;;
    scene)   # nut + bolt meshes into hand/asset_v3, solver config -> screw8_i3.json, screw8_i3_meta.json
             "$SW_PY" -B "$T/gen_nut_hand.py" screw8_i3 --asset hand/asset_v3 --incr 1e-3 --no-coarse --eps-v 1e-4 ;;
    sim)     (cd "$SW_FEM" && "$CS_RUN" "$N/screw8_i3.json" > "$N/logs/screw8_i3.log" 2>&1) ;;
    analyze) (cd "$N" && "$SW_PY" -B "$T/analyze_nut.py" screw8_i3 25 > "$N/logs/screw8_i3_analysis.txt" 2>&1); grep "TOTAL\|HANDS" "$N/logs/screw8_i3_analysis.txt" ;;
    check)   "$SW_PY" -B "$T/check_nut.py" screw8_i3 2 ;;                    # drawn robot vs objects -> render_audit/nut/pen_screw8_i3.json
    render)  (cd "$SW_FEM" && "$SW_PY" -B "$T/render_nut.py" --run "$N/screw8_i3" --config "$N/screw8_i3.json" --out "$N/screw8_i3_robot_final.mp4") ;;
    *) echo "unknown stage $s"; exit 2 ;;
  esac
done
