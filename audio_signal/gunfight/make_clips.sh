#!/bin/bash
# make_clips.sh : the clips of the gunfight scene (scene.py: CLIPS), from the finished run of the spent cases (gen_casings.py, ../sim.sh).
#   out/CLIP_front.mp4  head camera (the same still room in every clip) + binaural sound
#   out/CLIP_verify.mp4 the room from above with the shooters, and the robot turning to the last shot + the same sound
#   out/CLIP.wav ; out/labels.json ; out_ablation/CLIP_front_{mute,mono,swap}.mp4
set -e; H=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source $H/../g1_common.sh; mkdir -p $H/out/log $H/out_ablation; O=$H/out
$PY $H/render_fight.py x --stance-only --gpu $GPU --out x > $O/log/stance.log 2>&1
$PY $H/shot_sound.py > $O/log/sound.log
CL=($($PY -c "import sys; sys.path.insert(0, '$H'); import scene; print(' '.join(scene.CLIPS))"))
$PY $H/render_fight.py ${CL[0]} --view front --gpu $GPU --out $O/_front.mp4 > $O/log/front.render.log 2>&1
for n in "${CL[@]}"; do
  $PY $H/render_fight.py $n --view verify --gpu $GPU --out $O/_verify.mp4 > $O/log/${n}_verify.render.log 2>&1
  mux $O/_front.mp4 $O/$n.wav $O/${n}_front.mp4; mux $O/_verify.mp4 $O/$n.wav $O/${n}_verify.mp4; abl $O/${n}_front.mp4 $H/out_ablation/${n}_front.mp4; echo "clips $n"
done; rm -f $O/_front.mp4 $O/_verify.mp4
