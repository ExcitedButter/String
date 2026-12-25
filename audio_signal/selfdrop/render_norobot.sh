#!/bin/bash
# render_norobot.sh : the self-side drop without the robot (the hand is the blue marker block), for comparison:
#   out_phys/  with the physically based audio,  out/  with the first version's audio (assumed modes, no room).
H=/home/ubuntu/av_eval/string_world_audio/selfdrop; source /home/ubuntu/String_World/String_World_Solver/env_local.sh
GPUS=(${GPUS:-1 2}); JOBS=${JOBS:-4}; k=0; O=$H/out_norobot_tmp; mkdir -p $O
mux() { d=$(ffprobe -loglevel error -select_streams v -show_entries stream=duration -of csv=p=0 "$1"); ffmpeg -y -loglevel error -i "$1" -i "$2" -map 0:v -map 1:a -c:v copy -af "apad=whole_dur=$d" -c:a aac -b:a 192k "$3"; }
run() { local log=$1; shift; while [ $(jobs -rp | wc -l) -ge $JOBS ]; do sleep 2; done; local g=${GPUS[$((k % ${#GPUS[@]}))]}; k=$((k + 1)); ( "$@" --gpu $g > $log 2>&1 && echo "ok $(basename $log .log)" || echo "FAILED $(basename $log .log)" ) & }
run $O/front.log python $H/render_scene.py drop_left_s0 --view front --out $O/front.mp4
for f in $H/out_phys/drop_*.wav; do n=$(basename $f .wav); run $O/$n.log python $H/render_scene.py $n --view top --label "$n" --out $O/${n}_verify.mp4; done
wait
for f in $H/out_phys/drop_*.wav; do n=$(basename $f .wav)
  mux $O/front.mp4 $f $H/out_phys/${n}_front.mp4; mux $O/${n}_verify.mp4 $f $H/out_phys/${n}_verify.mp4
  mux $O/front.mp4 $H/out/$n.wav $H/out/${n}_front.mp4; mux $O/${n}_verify.mp4 $H/out/$n.wav $H/out/${n}_verify.mp4; done
echo "done: $(ls $H/out_phys/*.mp4 | wc -l) + $(ls $H/out/*.mp4 | wc -l) videos"
