#!/bin/bash
# Running stitch, run c4 (the run on the page): exact commands, in order.
#   bash run.sh                 all stages
#   bash run.sh motion bake     only these stages
# Stages: motion bake scene (CPU)  sim (GPU, spring build, ~3.7 h on one H200)  analyze check (CPU)  render (GPU/EGL).
# Outputs go to $SW_OUT/sewing (and $SW_OUT/render_audit/sewing), outside the repository.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T="$SW_BT/sewing"; B="$SW_OUT/sewing"; mkdir -p "$B/logs"
export PYTHONDONTWRITEBYTECODE=1
for s in ${*:-motion bake scene sim analyze check render}; do
  echo "== sewing c4: $s"
  case $s in
    motion)  # the stitch plan (sew_common.make_plan with plan_c4.json) and the IK of both arms -> ik_c4/motion.npz
             "$SW_PY" -B "$T/gen_sew_motion.py" --out ik_c4 --plan "$(cat "$T/plan_c4.json")" ;;
    bake)    (cd "$SW_FEM" && "$SW_PY" -B tool/bake_hand_motion.py --motion "$B/ik_c4/motion.npz" --out "$B/asset_c4") ;;
    scene)   # two cloth panels with punched eyelets, needle (free body, held by contact), thread with crossbar stopper,
             # both thumb tips force-controlled (common/compliant_hand.py) -> c4.json, c4_meta.json, scene_c4/
             # --solver is only recorded in c4_meta.json (bin/cs_run_spring2 was a byte-identical copy of the spring build)
             "$SW_PY" -B "$T/gen_sew_scene.py" c4 --asset asset_c4 --hold contact --E-thread 1e6 --rho-thread 1500 --E-needle 1e9 \
                --kmin 3 --inner 10 --F-max 4 --K-tie 2700 --vtol 1e-3 --solver bin/cs_run_spring2 --eye-cap 3 --core-EA 60 ;;
    sim)     (cd "$SW_SPRING_SRC" && "$SW_CS_RUN_SPRING" "$B/c4.json" > "$B/logs/c4.log" 2>&1) ;;   # spring build (solver_patches/springs.diff)
    analyze) "$SW_PY" -B "$T/analyze_sew.py" c4 > "$B/logs/c4_analysis.txt" 2>&1        # stitches, handovers, penetration test, pull test
             grep "stitch [0-9] (eyelet\|PENETRATION" "$B/logs/c4_analysis.txt" ;;
    check)   "$SW_PY" -B "$T/check_sew.py" c4 5 fixed ;;                   # drawn robot vs objects -> render_audit/sewing/pen_c4_fixed.json
    render)  mkdir -p "$SW_OUT/render_audit/sewing"
             (cd "$SW_FEM" && "$SW_PY" -B "$T/render_sew_fix.py" --name c4 --every 2 --out "$SW_OUT/render_audit/sewing/c4_fix.mp4") ;;
    *) echo "unknown stage $s"; exit 2 ;;
  esac
done
