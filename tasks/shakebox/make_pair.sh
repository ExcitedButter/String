#!/bin/bash
# Generate one matched pair. The opaque movies use the same fixed-run frames.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../../String_World/extensions_env.sh"
tag=${1:-shake}
gpu=${2:-1}
shift || true
shift || true
export CUDA_DEVICE_ORDER=PCI_BUS_ID CUDA_VISIBLE_DEVICES="$gpu" EGL_DEVICE="$gpu"
out="$SW_AUDIO_OUT/shakebox/out"
mkdir -p "$out" "$SW_FEM_OUTPUT"
declare -A configs
for mode in loose fixed; do
    id="${tag}_$mode"
    configs[$id]="$("$SW_PY" "$here/gen_shake.py" "$mode" --name "$id" "$@")"
    (cd "$SW_FEM" && "$SW_CS_RUN" "${configs[$id]}" > "$out/$id.sim.log" 2>&1)
    gain=()
    if [[ $mode == fixed ]]; then
        gain=(--gain-from "$out/${tag}_loose_sound.json")
    fi
    "$SW_PY" "$here/impact_sound.py" "$SW_FEM_OUTPUT/$id" --config "${configs[$id]}" \
        --out "$out/$id.wav" "${gain[@]}" > "$out/$id.sound.log"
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
"$SW_PY" - "$out" "$tag" <<'PY'
import json
from pathlib import Path
import sys
for mode in ("loose", "fixed"):
    data = json.loads((Path(sys.argv[1]) / f"{sys.argv[2]}_{mode}_sound.json").read_text())
    print(mode, data["n_events"], "impacts,", "signal %.1f dBFS RMS" % data["signal_rms_dbfs"], data["events_per_wall"])
PY
