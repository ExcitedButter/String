#!/usr/bin/env bash
# Compose optional views of a previously simulated pair.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
tag=${1:-shake}
out="$SW_OUT/shakebox/out"
declare -A configs
for mode in loose fixed; do
    id="${tag}_$mode"
    configs[$id]="$SW_OUT/shakebox/inputs/$id.json"
    [[ -s "${configs[$id]}" && -s "$out/$id.wav" ]] || { echo "Run the shakebox pair first" >&2; exit 1; }
done

render_shake_view() {
    local id="$1" movie="$2"
    shift 2
    (cd "$SW_FEM" && "$SW_PY" tool/render_run_npy.py --run "$SW_FEM_OUTPUT/$id" \
        --config "${configs[$id]}" --out "$movie" --up z --cam-pos 0.0 -0.12 0.42 \
        --cam-target 0 0.3 0.3 --fov 35 --size 960 540 --every 20 --fps 50 "$@" > "$out/$id.render.log" 2>&1)
}

opaque="$out/${tag}_opaque_silent.mp4"
render_shake_view "${tag}_fixed" "$opaque"
for mode in loose fixed; do
    id="${tag}_$mode"
    cut="$out/${id}_cut_silent.mp4"
    render_shake_view "$id" "$cut" --cut "y<0.27"
    ffmpeg -y -loglevel error -i "$opaque" -i "$out/$id.wav" -c:v copy -c:a aac -b:a 192k "$out/${id}_opaque.mp4"
    ffmpeg -y -loglevel error -i "$cut" -i "$out/$id.wav" -c:v copy -c:a aac -b:a 192k "$out/${id}_cut.mp4"
    rm -- "$cut"
done
rm -- "$opaque"
