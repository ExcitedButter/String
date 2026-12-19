#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/harp/out" "$SW_AUDIO_OUT/harp/out_phys" "$SW_FEM_OUTPUT"
# render_pluck.sh NAME GPU : tri-view + per-view clips with the simulated sound track
NAME=$1; GPU=${2:-0}; HERE=$SW_AUDIO/harp
source "$SW_SOLVER/extensions_env.sh"
export CUDA_VISIBLE_DEVICES=$GPU EGL_DEVICE=$GPU
cd $SW_FEM
NOTE=$(python -c "import json;d=json.load(open('$HERE/configs/$NAME.json'))['_pluck'];print(d['string']+' ('+d['material']+')')")
python tool/render_harp.py --run $SW_FEM_OUTPUT/$NAME --config $HERE/configs/$NAME.json --out $SW_AUDIO_OUT/harp/out/$NAME.mp4 --isolated --audio \
  --title "Plectrum plucks $NOTE, simulated string" > $SW_AUDIO_OUT/harp/out/$NAME.render.log 2>&1 && echo "rendered $NAME" || echo "RENDER FAILED $NAME"
