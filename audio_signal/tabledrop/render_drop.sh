#!/bin/bash
# render_drop.sh : front view rendered ONCE (from drop_left_s0; until it drops behind the table the ball moves the same in every
# run, and afterwards it is hidden) and muxed with each run's binaural track -> out/NAME_front.mp4 (identical video streams);
# side view of every run with the same track -> out/NAME_verify.mp4, to verify where the ball went.
HERE=/home/ubuntu/av_eval/string_world_audio/tabledrop
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
python $HERE/render_scene.py drop_left_s0 --view front --out $HERE/out/front_silent.mp4 --gpu 1 > $HERE/out/render_front.log 2>&1 || echo "FRONT RENDER FAILED"
i=0
for CFG in $HERE/configs/drop_*_s*.json; do
  N=$(basename $CFG .json); i=$((i % 7 + 1))
  ( python $HERE/render_scene.py $N --view top --out $HERE/out/${N}_side_silent.mp4 --gpu $i --label "$N" > $HERE/out/${N}_render.log 2>&1 \
    && ffmpeg -y -loglevel error -i $HERE/out/${N}_side_silent.mp4 -i $HERE/out/$N.wav -c:v copy -c:a aac -b:a 192k $HERE/out/${N}_verify.mp4 \
    && ffmpeg -y -loglevel error -i $HERE/out/front_silent.mp4 -i $HERE/out/$N.wav -c:v copy -c:a aac -b:a 192k $HERE/out/${N}_front.mp4 \
    && rm $HERE/out/${N}_side_silent.mp4 $HERE/out/${N}_render.log && echo rendered $N || echo "RENDER FAILED $N" ) &
done; wait
rm -f $HERE/out/front_silent.mp4 $HERE/out/render_front.log
