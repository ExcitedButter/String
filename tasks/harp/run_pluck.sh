#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/harp/out" "$SW_AUDIO_OUT/harp/out_phys" "$SW_FEM_OUTPUT"
# run_pluck.sh NOTE [GPU] [make_pluck args...] : simulate one pluck, synthesize the WAV, analyze
set -e
NOTE=$1; GPU=${2:-0}; shift; shift || true
HERE=$SW_AUDIO/harp
source "$SW_SOLVER/extensions_env.sh"
export CUDA_VISIBLE_DEVICES=$GPU EGL_DEVICE=0
CFG=$(python $HERE/make_pluck.py $NOTE "$@"); NAME=$(basename $CFG .json)
cd $SW_FEM
build/release/cs_run $CFG > $SW_AUDIO_OUT/harp/out/$NAME.sim.log 2>&1
python tool/harp_sound.py $SW_FEM_OUTPUT/$NAME --out $SW_AUDIO_OUT/harp/out/$NAME.wav --report $SW_AUDIO_OUT/harp/out/${NAME}_sound.json > $SW_AUDIO_OUT/harp/out/$NAME.sound.log 2>&1
python tool/analyze_harp.py $SW_FEM_OUTPUT/$NAME 2>&1 | tail -1
