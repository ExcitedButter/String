#!/bin/bash
# make_set.sh [NAME] [GPU] : simulate one dribble (shoot.py, ~5 min), then binaural clips for 7 azimuths and three check videos.
set -e
NAME=${1:-bb}; GPU=${2:-1}; HERE=/home/ubuntu/av_eval/string_world_audio/basketball
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
python $HERE/shoot.py $NAME --strokes 9 --gpu $GPU
python $HERE/check_dribble.py $NAME
python $HERE/dribble_sound.py $NAME --azimuths 90 120 150 180 210 240 270
for AZ in 120 180 240; do python $HERE/render_view.py $NAME $AZ $GPU; done
