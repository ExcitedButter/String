#!/usr/bin/env bash
# Compose the optional diagnostic views of an existing harp simulation.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
name=${1:?Specify a run such as av_pluck_A4}
gpu=${2:-${CUDA_VISIBLE_DEVICES:-0}}
out="$SW_AUDIO_OUT/harp/out"
cfg="$SW_OUT/harp/inputs/$name.json"
if [[ ! -f "$cfg" ]]; then cfg="$SW_AUDIO/harp/configs/$name.json"; fi
note="$("$SW_PY" -B -c 'import json,sys; p=json.load(open(sys.argv[1]))["_pluck"]; print(p["string"]+" ("+p["material"]+")")' "$cfg")"
mkdir -p "$out"
cd "$SW_FEM"
CUDA_VISIBLE_DEVICES="$gpu" EGL_DEVICE="$gpu" "$SW_PY" -B tool/render_harp.py \
    --run "$SW_FEM_OUTPUT/$name" --config "$cfg" --out "$out/$name.mp4" --isolated --audio \
    --title "Plectrum plucks $note, simulated string" > "$out/$name.render.log" 2>&1
