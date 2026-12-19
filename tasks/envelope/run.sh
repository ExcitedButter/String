#!/bin/bash
# Letter into an envelope, run f2 (the run on the page): exact commands, in order.
#   bash run.sh                 all stages
#   bash run.sh motion bake     only these stages
# Stages: motion bake scene (CPU)  sim (GPU, spring build)  analyze check (CPU)  render (GPU/EGL).
# Outputs go to $SW_OUT/envelope (and $SW_OUT/render_audit/envelope), outside the repository.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T="$SW_BT/envelope"; E="$SW_OUT/envelope"; mkdir -p "$E/logs"
export PYTHONDONTWRITEBYTECODE=1
for s in ${*:-motion bake scene sim analyze check render}; do
  echo "== envelope f2: $s"
  case $s in
    motion)  # IK of both arms: left index opens the mouth, right hand lowers the letter (no pads, force-controlled thumb) -> ik_fc1/motion.npz
             (cd "$E" && "$SW_PY" -B "$T/gen_env_motion.py" --out ik_fc1 --dip 2.2 --pull 1.8 --fc) ;;
    bake)    (cd "$SW_FEM" && "$SW_PY" -B tool/bake_hand_motion.py --motion "$E/ik_fc1/motion.npz" --out "$E/asset_fc1") ;;
    scene)   # envelope + letter cloth, the right thumb tip as a force-controlled body (common/compliant_hand.py) -> f2.json, f2_meta.json, scene_f2/
             "$SW_PY" -B "$T/gen_envelope.py" f2 --asset asset_fc1 --fc --fmax 2.0 --K 1333 --eps-v 2e-4 --check-pen ;;
    sim)     # spring build (solver_patches/springs.diff); the original job ran a byte-identical copy of it (envelope/bin/cs_run_spring)
             (cd "$SW_SPRING_SRC" && "$SW_CS_RUN_SPRING" "$E/f2.json" > "$E/logs/f2.log" 2>&1) ;;
    analyze) "$SW_PY" -B "$T/analyze_envelope.py" f2 > "$E/logs/f2_analysis.txt" 2>&1      # -> f2_summary.json (final_inside_pct)
             "$SW_PY" -B "$T/analyze_fc.py" f2 > "$E/logs/f2_fc.txt" 2>&1                  # -> f2_fc_summary.json (thumb force, letter creep)
             grep "final_inside_pct\|final_depth_mm" "$E/f2_summary.json" ;;
    check)   "$SW_PY" -B "$T/check_envelope.py" f2 5 fixed ;;               # drawn robot vs objects -> render_audit/envelope/pen_f2_fixed.json
    render)  (cd "$SW_FEM" && "$SW_PY" -B "$T/render_envelope_fix.py" --name f2 --every 2) ;;   # -> render_audit/envelope/f2_fix.mp4
    *) echo "unknown stage $s"; exit 2 ;;
  esac
done
