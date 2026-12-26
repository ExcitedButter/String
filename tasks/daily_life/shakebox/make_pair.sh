#!/bin/bash
# Generate the two simulations and calibrated sound for one matched pair.
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../../../String_World/env.sh"
tag=${1:-shake}
gpu=${2:-${CUDA_VISIBLE_DEVICES:-0}}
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

"$SW_PY" - "$out" "$tag" <<'PY'
import json
from pathlib import Path
import sys
for mode in ("loose", "fixed"):
    data = json.loads((Path(sys.argv[1]) / f"{sys.argv[2]}_{mode}_sound.json").read_text())
    print(mode, data["n_events"], "impacts,", "signal %.1f dBFS RMS" % data["signal_rms_dbfs"], data["events_per_wall"])
PY
