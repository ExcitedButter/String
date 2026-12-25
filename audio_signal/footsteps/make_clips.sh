#!/bin/bash
# make_clips.sh : the clips of the footsteps scene, from the finished walk_s* runs (run_set.sh): 3 paths x 3 seeds.
#   out/steps_DIR_sSEED_front.mp4  head camera on the ground floor (the same still room in every clip) + binaural sound
#   out/steps_DIR_sSEED_verify.mp4 the building cut open + the same sound ; out/steps_*.wav ; out/labels.json
#   out_ablation/steps_*_front_{mute,mono,swap}.mp4
set -e; H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/../g1_common.sh; mkdir -p $H/out/log $H/out_ablation; O=$H/out
$PY $H/render_walk.py left 0 --stance-only --gpu $GPU --out x > $O/log/stance.log 2>&1
$PY $H/step_sound.py > $O/log/sound.log
for S in ${SEEDS:-0 1 2}; do
  $PY $H/render_walk.py left $S --view front --gpu $GPU --out $O/_front.mp4 > $O/log/s${S}_front.render.log 2>&1
  for D in left right ahead; do n=steps_${D}_s$S
    $PY $H/render_walk.py $D $S --view verify --gpu $GPU --out $O/_verify.mp4 > $O/log/${n}_verify.render.log 2>&1
    mux $O/_front.mp4 $O/$n.wav $O/${n}_front.mp4; mux_pad $O/_verify.mp4 $O/$n.wav $O/${n}_verify.mp4; abl $O/${n}_front.mp4 $H/out_ablation/${n}_front.mp4; echo "clips $n"
  done
done; rm -f $O/_front.mp4 $O/_verify.mp4
