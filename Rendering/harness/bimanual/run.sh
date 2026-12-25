#!/usr/bin/env bash
# Optional display stages for completed numerical runs. Select an explicit task and stage.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
export PYTHONDONTWRITEBYTECODE=1
P=("$SW_PY" -B)
LR=${LR:-$SW_OUT/lab_render}
LAB=$SW_RENDERING
K="$SW_OUT/keylock"
N="$SW_OUT/nut"
J="$SW_OUT/${SW_JENGA_DIR:-render_audit/jenga/resim}"
S1="$SW_OUT/render_audit/cats_cradle/sim"
O="$SW_OUT/cradle_open"
export CPT_ROOT=${CPT_ROOT:-$SW_OUT/render_audit/cardpyr_table/sim}
QFIX="left_ring_MCP_AA+0.2,left_pinky_MCP_AA+0.2"
fresh_capture() {
    if [[ -e "$1" || -L "$1" ]]; then
        echo "Existing capture at $1. Select a fresh LR directory." >&2
        exit 1
    fi
}
case "${1:-}:${2:-}" in
  battery:video)    # GL tri-view check video -> $SW_OUT/render_audit/battery/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && for n in v14s4 o14s4; do "${P[@]}" $SW_RENDERING/scenes/battery.py --name $n --every 2 --ss 1; done ;;
  battery:capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures battery_v14s4f / battery_o14s4f)
    cd $SW_FEM && for n in v14s4 o14s4; do c=battery_${n}f; fresh_capture "$LR/cap/$c"
      CUDA_VISIBLE_DEVICES= "${P[@]}" $LAB/capture.py --cpu --fps 25 --out $LR/cap/$c -- $SW_RENDERING/scenes/battery.py --name $n --every 2 --ss 1 --out $LR/cap/$c/_null.mp4; done ;;
  buckle:video)    # GL tri-view check video, hands only -> $SW_OUT/render_audit/buckle/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && for n in r7_L135 r7_open_L135; do "${P[@]}" $SW_RENDERING/scenes/buckle.py --name $n --hide-arms --every 2 --ss 1; done ;;
  buckle:capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures buckle_r7L135 / buckle_r7oL135)
    cd $SW_FEM && for p in "r7_L135 buckle_r7L135" "r7_open_L135 buckle_r7oL135"; do set -- $p; fresh_capture "$LR/cap/$2"
      CUDA_VISIBLE_DEVICES= "${P[@]}" $LAB/capture.py --cpu --fps 25 --out $LR/cap/$2 -- $SW_RENDERING/scenes/buckle.py --name $1 --hide-arms --every 2 --ss 1 --out $LR/cap/$2/_null.mp4; done ;;
  button:capture)
           bash "$SW_RENDERING/capture.sh" button_v51p3x "$SW_RENDERING/scenes/button.py" --name v51p3 --out "$LR/cap/button_v51p3x/_null.mp4" --every 2 --ss 1 --flex
           bash "$SW_RENDERING/capture.sh" button_ol_shift2 "$SW_RENDERING/scenes/button.py" --name ol_shift2 --out "$LR/cap/button_ol_shift2/_null.mp4" --every 2 --ss 1 --flex ;;
  button:render)  for c in button_v51p3x button_ol_shift2; do bash "$SW_RENDERING/render_all.sh" $c button close wide; done ;;
  cardtable:video)    # GL tri-view check videos -> $SW_OUT/render_audit/cardpyr_table/<name>_fix.mp4
    cd $SW_FEM && for n in f0_c7u_hg45 f0_o5u_hg45; do "${P[@]}" $SW_RENDERING/scenes/cardtable.py --name $n --runs-root $CPT_ROOT --every 3; done ;;
  cardtable:capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (lab_render/README.md renders and encodes it)
    cd $SW_FEM && for n in f0_c7u_hg45 f0_o5u_hg45; do c=cardtable_$n; fresh_capture "$LR/cap/$c"
      CUDA_VISIBLE_DEVICES= "${P[@]}" $SW_RENDERING/capture.py --cpu --fps 25 --out $LR/cap/$c -- $SW_RENDERING/scenes/cardtable.py --name $n --runs-root $CPT_ROOT --every 4 --ss 1 --out $LR/cap/$c/_null.mp4; done ;;
  cats_cradle:video)    # GL tri-view check video of fd1r -> s2c (GL/EGL-capable GPU node) -> $O/renders/
    NOTE="string: simulated FEM ribbon (drawn as 1.2 mm tube) | orange: force-controlled finger links | grey: rigid hand colliders"
    cd $SW_FEM && "${P[@]}" -B $SW_RENDERING/scenes/cats_cradle.py openA_fd1r_s2c_full $S1:fd1r $O:s2c --stride 1 "--note=$NOTE" ;;
  cats_cradle:capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (lab_render/README.md renders and encodes it)
    n=cradle_s2c; fresh_capture "$LR/cap/$n"
    cd $SW_FEM && CUDA_VISIBLE_DEVICES= "${P[@]}" -B $SW_RENDERING/capture.py --cpu --fps 25 --out $LR/cap/$n -- $SW_RENDERING/scenes/cats_cradle.py openA_cap $S1:fd1r $O:s2c --stride 2 --out-dir $LR/cap/$n/_out ;;
  childcap:video)    # GL tri-view check video -> $SW_OUT/render_audit/childcap/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && for n in f5 rr5; do "${P[@]}" $SW_RENDERING/scenes/childcap.py --name $n --every 4 --ss 1 --flex --qfix "$QFIX"; done ;;
  childcap:capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures childcap_f5 / childcap_rr5)
    cd $SW_FEM && for n in f5 rr5; do c=childcap_$n; fresh_capture "$LR/cap/$c"
      CUDA_VISIBLE_DEVICES= "${P[@]}" $LAB/capture.py --cpu --fps 25 --out $LR/cap/$c -- $SW_RENDERING/scenes/childcap.py --name $n --every 4 --ss 1 --flex --qfix "$QFIX" --out $LR/cap/$c/_null.mp4; done ;;
  envelope:render)  (cd "$SW_FEM" && "$SW_PY" -B "$SW_RENDERING/scenes/envelope.py" --name f2 --every 2) ;;
  jenga:capture)
           bash "$SW_RENDERING/capture.sh" jenga_c9r "$SW_RENDERING/scenes/jenga.py" --runs "$J" --name c9r --every 4 --ss 1 --flex --out "$LR/cap/jenga_c9r/_null.mp4"
           bash "$SW_RENDERING/capture.sh" jenga_o9r "$SW_RENDERING/scenes/jenga.py" --runs "$J" --name o9r --skip 26.4:28.2 --every 4 --ss 1 --flex --out "$LR/cap/jenga_o9r/_null.mp4" ;;
  jenga:render)  for c in jenga_c9r jenga_o9r; do bash "$SW_RENDERING/render_all.sh" $c jenga close wide; done ;;
  keylock:render)  mkdir -p "$SW_OUT/render_audit/keylock"; "$SW_PY" -B "$SW_RENDERING/scenes/keylock.py" --name f000 --asset "$K/hand/asset_f000" --every 2 \
                --out "$SW_OUT/render_audit/keylock/f000.mp4" ;;
  lockpick:video)    # GL tri-view check video -> $SW_OUT/render_audit/lockpick/<name>_fix.mp4 (needs EGL; EGL_DEVICE selects the GPU)
    cd $SW_FEM && "${P[@]}" $SW_RENDERING/scenes/lockpick.py --name f5 --every 4 --ss 1 --flex && "${P[@]}" $SW_RENDERING/scenes/lockpick.py --name r15 --every 4 --ss 1 --flex --t1 22.7 ;;
  lockpick:capture)  # CPU: record the renderer's geometry at 25 fps for the Lab render (captures lockpick_f5 / lockpick_r15)
    cd $SW_FEM && for n in f5 r15; do c=lockpick_$n; fresh_capture "$LR/cap/$c"; X=""; [ $n = r15 ] && X="--t1 22.7"   # r15 cut at 22.7 s (see README)
      CUDA_VISIBLE_DEVICES= "${P[@]}" $LAB/capture.py --cpu --fps 25 --out $LR/cap/$c -- $SW_RENDERING/scenes/lockpick.py --name $n --every 4 --ss 1 --flex $X --out $LR/cap/$c/_null.mp4; done ;;
  necklace:render)  mkdir -p "$SW_OUT/render_audit/necklace"
             (cd "$SW_FEM" && "$SW_PY" -B "$SW_RENDERING/scenes/necklace.py" --name f8 --every 2 --tmax 18.6 --out "$SW_OUT/render_audit/necklace/f8_fix.mp4") ;;
  nut:render)  (cd "$SW_FEM" && "$SW_PY" -B "$SW_RENDERING/scenes/nut.py" --run "$N/screw8_i3" --config "$N/screw8_i3.json" --out "$N/screw8_i3_robot_final.mp4") ;;
  onesheet:capture)
          for n in f1 o1; do bash "$SW_RENDERING/capture.sh" onesheet_$n "$SW_RENDERING/scenes/onesheet.py" --name $n --every 4 --ss 1 --out "$LR/cap/onesheet_$n/_null.mp4"; done ;;
  onesheet:render) for n in f1 o1; do bash "$SW_RENDERING/render_all.sh" onesheet_$n onesheet close wide; done ;;
  pageturn:capture)
           bash "$SW_RENDERING/capture.sh" pageturn_fDx "$SW_RENDERING/scenes/pageturn.py" --name pt-fD --every 4 --ss 1 --flex --out "$LR/cap/pageturn_fDx/_null.mp4"
           bash "$SW_RENDERING/capture.sh" pageturn_oDx "$SW_RENDERING/scenes/pageturn.py" --name pt-oD --every 4 --ss 1 --flex --out "$LR/cap/pageturn_oDx/_null.mp4" ;;
  pageturn:render)  for c in pageturn_fDx pageturn_oDx; do bash "$SW_RENDERING/render_all.sh" $c pageturn close wide; done ;;
  sewing:render)  mkdir -p "$SW_OUT/render_audit/sewing"
             (cd "$SW_FEM" && "$SW_PY" -B "$SW_RENDERING/scenes/sewing.py" --name c4 --every 2 --out "$SW_OUT/render_audit/sewing/c4_fix.mp4") ;;
  *) echo "Usage: bash Rendering/harness/bimanual/run.sh TASK STAGE" >&2; exit 2 ;;
esac
