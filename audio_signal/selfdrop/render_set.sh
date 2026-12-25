#!/bin/bash
# render_set.sh : the self-side drop with the robot drawn in and the out_phys/ audio -> out_robot/.
# The head camera's clip is rendered ONCE (from drop_left_s0: until the ball is below the picture every run is the same) and shared;
# the raised check view is rendered per run.     GPUS="1 2" JOBS=4 bash render_set.sh
H=/home/ubuntu/av_eval/string_world_audio/selfdrop; source /home/ubuntu/String_World/String_World_Solver/env_local.sh
GPUS=(${GPUS:-1 2}); JOBS=${JOBS:-4}; k=0; O=$H/out_robot; mkdir -p $O/tmp
mux() { d=$(ffprobe -loglevel error -select_streams v -show_entries stream=duration -of csv=p=0 "$1"); ffmpeg -y -loglevel error -i "$1" -i "$2" -map 0:v -map 1:a -c:v copy -af "apad=whole_dur=$d" -c:a aac -b:a 192k "$3"; }
run() { local log=$1; shift; while [ $(jobs -rp | wc -l) -ge $JOBS ]; do sleep 2; done; local g=${GPUS[$((k % ${#GPUS[@]}))]}; k=$((k + 1)); ( "$@" --gpu $g > $log 2>&1 && echo "ok $(basename $log .log)" || echo "FAILED $(basename $log .log)" ) & }
run $O/tmp/front.log python $H/render_scene.py drop_left_s0 --view front --robot --out $O/tmp/front.mp4
for f in $H/out_phys/drop_*.wav; do n=$(basename $f .wav); run $O/tmp/$n.log python $H/render_scene.py $n --view top --robot --label "$n" --out $O/tmp/${n}_verify.mp4; done
wait
for f in $H/out_phys/drop_*.wav; do n=$(basename $f .wav); mux $O/tmp/front.mp4 $f $O/${n}_front.mp4; mux $O/tmp/${n}_verify.mp4 $f $O/${n}_verify.mp4; done
cp $H/out_phys/labels.json $O/; grep -h "^wrote" $O/tmp/*.log | sed 's|.*/out_robot/tmp/||' | sort | uniq -c -f1; echo "done: $(ls $O/*.mp4 | wc -l) videos"
