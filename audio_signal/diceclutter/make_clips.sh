#!/bin/bash
# make_clips.sh [NAME ...] : the clips of the finished acc_* runs (run_set.sh). Default: every config.
#   out/NAME_front.mp4 head camera until 3.3 s (the same frames in every clip) + binaural sound ; out/NAME_verify.mp4 the whole table from above + the same sound
#   out/NAME.wav ; out/labels.json ; out_ablation/NAME_front_{mute,mono,swap}.mp4
set -e; H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/../g1_common.sh; mkdir -p $H/out/log $H/out_ablation; O=$H/out
N=("$@"); [ ${#N[@]} = 0 ] && N=($(ls $H/configs | sed 's/\.json$//'))
$PY $H/render_clutter.py ${N[0]} --stance-only --gpu $GPU --out x > $O/log/stance.log 2>&1
$PY $H/accident_sound.py > $O/log/sound.log
# The head-camera video is rendered once, cut at the end of the narrow view (3.3 s) and shared: until then the six runs look alike, and
# after it the wide picture would show dice that may still be moving. The sound is cut at the same time (mux: -shortest).
$PY $H/render_clutter.py ${N[0]} --view front --gpu $GPU --out $O/_full.mp4 > $O/log/front.render.log 2>&1
ffmpeg -y -loglevel error -i $O/_full.mp4 -t ${T_AFTER:-3.3} -an -c:v libx264 -crf 17 -pix_fmt yuv420p $O/_front.mp4; rm $O/_full.mp4
for n in "${N[@]}"; do
  $PY $H/render_clutter.py $n --view verify --gpu $GPU --out $O/_verify.mp4 > $O/log/${n}_verify.render.log 2>&1
  mux $O/_front.mp4 $O/$n.wav $O/${n}_front.mp4; mux $O/_verify.mp4 $O/$n.wav $O/${n}_verify.mp4
  abl $O/${n}_front.mp4 $H/out_ablation/${n}_front.mp4; echo "clips $n"
done; rm -f $O/_front.mp4 $O/_verify.mp4
