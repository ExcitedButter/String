#!/bin/bash
# render_pluck.sh NAME GPU : tri-view + per-view clips with the simulated sound track
NAME=$1; GPU=${2:-0}; HERE=/home/ubuntu/av_eval/string_world_audio
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
export CUDA_VISIBLE_DEVICES=$GPU EGL_DEVICE=$GPU
cd /home/ubuntu/String_World/String_World_Solver/FEM
NOTE=$(python -c "import json;d=json.load(open('$HERE/configs/$NAME.json'))['_pluck'];print(d['string']+' ('+d['material']+')')")
python tool/render_harp.py --run output/output/$NAME --config $HERE/configs/$NAME.json --out $HERE/out/$NAME.mp4 --isolated --audio \
  --title "Plectrum plucks $NOTE, simulated string" > $HERE/out/$NAME.render.log 2>&1 && echo "rendered $NAME" || echo "RENDER FAILED $NAME"
