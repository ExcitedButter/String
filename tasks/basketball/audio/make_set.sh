#!/bin/bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../../../String_World/extensions_env.sh"

# Generate one dribble, seven binaural views and three check clips.
mkdir -p "$SW_AUDIO_OUT/basketball/audio/out" "$SW_AUDIO_OUT/basketball/audio/out_phys" "$SW_FEM_OUTPUT"
name=${1:-bb}
gpu=${2:-1}
"$SW_PY" "$here/shoot.py" "$name" --strokes 9 --gpu "$gpu"
"$SW_PY" "$here/check_dribble.py" "$name"
"$SW_PY" "$here/dribble_sound.py" "$name" --azimuths 90 120 150 180 210 240 270
for az in 120 180 240; do
    "$SW_PY" "$here/render_view.py" "$name" "$az" "$gpu"
done
