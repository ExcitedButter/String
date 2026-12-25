#!/bin/bash
# render_set.sh : the head camera's clip rendered ONCE (from acc_LFR: nothing that differs between orders is ever in its picture, and
# the end state is the same) and muxed with each run's binaural track -> out/NAME_front.mp4 (identical video streams);
# out/NAME_verify.mp4: the whole table all the time, to see which block fell when.
HERE=/home/ubuntu/av_eval/string_world_audio/clutter
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
python $HERE/render_clutter.py acc_LFR --view front --out $HERE/out/front_silent.mp4 --gpu 7 > $HERE/out/render_front.log 2>&1 || echo "FRONT RENDER FAILED"
i=0
for CFG in $HERE/configs/acc_*.json; do
  N=$(basename $CFG .json); i=$((i % 6 + 1))
  ( python $HERE/render_clutter.py $N --view verify --out $HERE/out/${N}_verify_silent.mp4 --gpu $i > $HERE/out/${N}_render.log 2>&1 \
    && ffmpeg -y -loglevel error -i $HERE/out/${N}_verify_silent.mp4 -i $HERE/out/$N.wav -c:v copy -c:a aac -b:a 192k $HERE/out/${N}_verify.mp4 \
    && ffmpeg -y -loglevel error -i $HERE/out/front_silent.mp4 -i $HERE/out/$N.wav -c:v copy -c:a aac -b:a 192k $HERE/out/${N}_front.mp4 \
    && rm $HERE/out/${N}_verify_silent.mp4 $HERE/out/${N}_render.log && echo rendered $N || echo "RENDER FAILED $N" ) &
done; wait
rm -f $HERE/out/front_silent.mp4 $HERE/out/render_front.log
