#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/basketball/audio/out" "$SW_AUDIO_OUT/basketball/audio/out_phys" "$SW_FEM_OUTPUT"
# make_set.sh [NAME] [GPU] : simulate one dribble (shoot.py, ~5 min), then binaural clips for 7 azimuths and three check videos.
set -e
NAME=${1:-bb}; GPU=${2:-1}; HERE=$SW_AUDIO/basketball/audio
source "$SW_SOLVER/extensions_env.sh"
python $HERE/shoot.py $NAME --strokes 9 --gpu $GPU
python $HERE/check_dribble.py $NAME
python $HERE/dribble_sound.py $NAME --azimuths 90 120 150 180 210 240 270
for AZ in 120 180 240; do python $HERE/render_view.py $NAME $AZ $GPU; done
