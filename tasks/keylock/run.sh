#!/bin/bash
# Key and lock, run f000 (the run on the page): exact commands, in order.
#   bash run.sh                 all stages
#   bash run.sh motion bake     only these stages
# Stages: motion bake scene (CPU)  sim (GPU, stock solver)  analyze check (CPU)  render (GPU/EGL).
# Outputs go to $SW_OUT/keylock (and $SW_OUT/render_audit/keylock), outside the repository.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../Rendering/bimanual/common/env.sh"
T="$SW_BT/keylock"; K="$SW_OUT/keylock"; mkdir -p "$K/hand" "$K/logs"
CS_RUN="${SW_CS_RUN:-$SW_FEM/build/release/cs_run}"          # stock solver build (no patch)
export PYTHONDONTWRITEBYTECODE=1
for s in ${*:-motion bake scene sim analyze check render}; do
  echo "== keylock f000: $s"
  case $s in
    motion)  # IK of the left arm carrying the key (right arm parked) -> hand/ik_f000/{motion.npz,key_poses.npy}
             (cd "$K/hand" && "$SW_PY" -B "$T/hand/gen_key_motion.py" --out ik_f000 --start 5.0 --gap 0.0) ;;
    bake)    # hand meshes as moving colliders -> hand/asset_f000
             (cd "$SW_FEM" && "$SW_PY" -B tool/bake_hand_motion.py --motion "$K/hand/ik_f000/motion.npz" --out "$K/hand/asset_f000") ;;
    scene)   # lock, key, solver config -> f000.json, f000_meta.json, asset_f000/  (relative paths as in the original run)
             (cd "$K" && "$SW_PY" -B "$T/gen_keylock.py" f000 --pos -0.09 0.403 0.26 --yaw -60 --psi0 0 \
                --poses hand/ik_f000/key_poses.npy --asset hand/asset_f000 --hands left --release-step 100) ;;
    sim)     (cd "$SW_FEM" && "$CS_RUN" "$K/f000.json" > "$K/logs/f000.log" 2>&1) ;;
    analyze) "$SW_PY" -B "$T/analyze_keylock.py" f000 > "$K/logs/f000_analysis.txt" 2>&1; grep -A8 SUMMARY "$K/logs/f000_analysis.txt" ;;
    check)   "$SW_PY" -B "$T/check_keylock.py" f000 4 "$K/hand/asset_f000" ;;      # drawn robot vs objects -> render_audit/keylock/pen_f000.json
    render)  mkdir -p "$SW_OUT/render_audit/keylock"; "$SW_PY" -B "$T/render_keylock_fix.py" --name f000 --asset "$K/hand/asset_f000" --every 2 \
                --out "$SW_OUT/render_audit/keylock/f000.mp4" ;;
    *) echo "unknown stage $s"; exit 2 ;;
  esac
done
