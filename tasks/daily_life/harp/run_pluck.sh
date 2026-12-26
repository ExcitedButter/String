#!/usr/bin/env bash
# One generated configuration, solver run, sound and pitch analysis.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
note=${1:?Specify a note, for example A4}
device=${2:-${CUDA_VISIBLE_DEVICES:-0}}
shift
if (( $# )); then shift; fi
cfg="$("$SW_PY" -B "$SW_AUDIO/harp/make_pluck.py" "$note" "$@")"
name="$(basename "$cfg" .json)"
out="$SW_AUDIO_OUT/harp/out"
mkdir -p "$out" "$SW_FEM_OUTPUT"
cd "$SW_FEM"
CUDA_VISIBLE_DEVICES="$device" "$SW_CS_RUN" "$cfg" > "$out/$name.sim.log" 2>&1
"$SW_PY" -B tool/harp_sound.py "$SW_FEM_OUTPUT/$name" --out "$out/$name.wav" \
    --report "$out/${name}_sound.json" > "$out/$name.sound.log" 2>&1
"$SW_PY" -B tool/analyze_harp.py "$SW_FEM_OUTPUT/$name" 2>&1 | tee "$out/$name.analysis.log" | tail -1
