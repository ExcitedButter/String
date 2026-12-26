#!/usr/bin/env bash
# Pluck every note, reusing the per-device queue for independent runs.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/env.sh"
out="$SW_AUDIO_OUT/harp/out"
mkdir -p "$out"
notes="$("$SW_PY" -B -c 'import json,sys; print(" ".join(s["name"] for s in json.load(open(sys.argv[1]))["strings"]))' \
    "$SW_FEM/asset/harp/harp_layout.json")"
IFS=, read -ra devices <<< "${CUDA_VISIBLE_DEVICES:-0}"
declare -a jobs=()
i=0
for note in $notes; do
    slot=$((i % ${#devices[@]}))
    if [[ -n "${jobs[$slot]:-}" ]]; then wait "${jobs[$slot]}"; fi
    bash "$SW_AUDIO/harp/run_pluck.sh" "$note" "${devices[$slot]}" > "$out/run_$note.status" 2>&1 &
    jobs[$slot]=$!
    i=$((i+1))
done
status=0
for pid in "${jobs[@]}"; do wait "$pid" || status=1; done
exit "$status"
