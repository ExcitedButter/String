#!/usr/bin/env bash
# The task supplies a case name, a generator and its arguments. Schedule at
# most one solver process per selected GPU. --prepare needs no GPU or binary.
set -eo pipefail
audio_task_dir="$(cd "$(dirname "${BASH_SOURCE[1]}")" && pwd)"
source "$audio_task_dir/../../String_World/env.sh"
audio_log_dir="$SW_AUDIO_OUT/${audio_task_dir##*/}/out"
audio_prepare=0
if [[ ${1:-} == --prepare ]]; then audio_prepare=1; shift; fi
if (( ! audio_prepare )); then
    [[ -x "$SW_CS_RUN" ]] || { echo "Build the stock cs_run or set SW_CS_RUN" >&2; exit 2; }
    mkdir -p "$audio_log_dir" "$SW_FEM_OUTPUT"
fi
IFS=, read -ra audio_devices <<< "${CUDA_VISIBLE_DEVICES:-0}"
audio_jobs=()
audio_next=0

run_audio_case() {
    local id="$1" generator="$2" cfg gpu slot
    shift 2
    cfg="$("$SW_PY" -B "$audio_task_dir/$generator" --name "$id" "$@")"
    if (( audio_prepare )); then
        printf '%s\n' "$cfg"
        return
    fi
    slot=$((audio_next % ${#audio_devices[@]}))
    gpu="${audio_devices[$slot]}"
    if [[ -n "${audio_jobs[$slot]:-}" ]]; then wait "${audio_jobs[$slot]}"; fi
    (
        cd "$SW_FEM"
        CUDA_VISIBLE_DEVICES="$gpu" "$SW_CS_RUN" "$cfg" > "$audio_log_dir/$id.sim.log" 2>&1
        echo "Simulated $id"
    ) &
    audio_jobs[$slot]=$!
    audio_next=$((audio_next + 1))
}

wait_for_audio_cases() {
    local pid status=0
    for pid in "${audio_jobs[@]}"; do wait "$pid" || status=1; done
    audio_jobs=()
    return "$status"
}

run_drop_cases() {
    local third="$1" direction seed
    shift
    if (( $# == 0 )); then set -- 0 1 2; fi
    for direction in left right "$third"; do
        for seed in "$@"; do
            run_audio_case "drop_${direction}_s$seed" gen_drop.py --dir "$direction" --seed "$seed"
        done
    done
    wait_for_audio_cases
}
