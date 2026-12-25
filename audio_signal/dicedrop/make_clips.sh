#!/bin/bash
# make_clips.sh [NAME ...] : the clips of the finished drop_* runs (run_set.sh). Default: every config.
#   out/NAME_front.mp4 head camera (the same frames in every clip) + binaural sound ; out/NAME_verify.mp4 outside view + the same sound ; out/NAME.wav ; out/labels.json
#   out_ablation/NAME_front_{mute,mono,swap}.mp4
set -e; H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/../g1_common.sh; mkdir -p $H/out/log $H/out_ablation; O=$H/out
N=("$@"); [ ${#N[@]} = 0 ] && N=($(ls $H/configs | sed 's/\.json$//'))
$PY $H/render_scene.py ${N[0]} --stance-only --gpu $GPU --out x > $O/log/stance.log 2>&1
$PY $H/drop_sound.py > $O/log/sound.log
# the head-camera video is rendered once and shared: the die is out of the picture before the runs start to differ (labels.json)
$PY $H/render_scene.py ${N[0]} --view front --gpu $GPU --out $O/_front.mp4 > $O/log/front.render.log 2>&1
for n in "${N[@]}"; do
  $PY $H/render_scene.py $n --view verify --gpu $GPU --out $O/_verify.mp4 --label $n > $O/log/${n}_verify.render.log 2>&1
  mux $O/_front.mp4 $O/$n.wav $O/${n}_front.mp4; mux $O/_verify.mp4 $O/$n.wav $O/${n}_verify.mp4
  abl $O/${n}_front.mp4 $H/out_ablation/${n}_front.mp4; echo "clips $n"
done; rm -f $O/_front.mp4 $O/_verify.mp4
