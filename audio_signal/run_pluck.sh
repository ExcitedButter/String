#!/bin/bash
# run_pluck.sh NOTE [GPU] [make_pluck args...] : simulate one pluck, synthesize the WAV, analyze
set -e
NOTE=$1; GPU=${2:-0}; shift; shift || true
HERE=/home/ubuntu/av_eval/string_world_audio
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
export CUDA_VISIBLE_DEVICES=$GPU EGL_DEVICE=0
CFG=$(python $HERE/make_pluck.py $NOTE "$@"); NAME=$(basename $CFG .json)
cd /home/ubuntu/String_World/String_World_Solver/FEM
build/release/cs_run $CFG > $HERE/out/$NAME.sim.log 2>&1
python tool/harp_sound.py output/output/$NAME --out $HERE/out/$NAME.wav --report $HERE/out/${NAME}_sound.json > $HERE/out/$NAME.sound.log 2>&1
python tool/analyze_harp.py output/output/$NAME 2>&1 | tail -1
