# Shared FEM job handling for the task-local drop and clutter launchers.
# The caller selects the task, case parameters and default device assignments.
set -eo pipefail
audio_task_dir="$(cd "$(dirname "${BASH_SOURCE[1]}")" && pwd)"
source "$audio_task_dir/../../String_World/extensions_env.sh"
audio_log_dir="$SW_AUDIO_OUT/${audio_task_dir##*/}/out"
audio_jobs=()
audio_prepare=0
if [[ ${1:-} == --prepare ]]; then audio_prepare=1; shift; fi
if (( ! audio_prepare )); then mkdir -p "$audio_log_dir" "$SW_FEM_OUTPUT"; fi
IFS=, read -ra audio_devices <<< "${CUDA_VISIBLE_DEVICES:-}"

run_audio_case() {
    local id="$1" gpu="$2" generator="$3" cfg
    shift 3
    cfg="$("$SW_PY" "$audio_task_dir/$generator" --name "$id" "$@")"
    if (( audio_prepare )); then
        printf '%s\n' "$cfg"
        return
    fi
    if (( ${#audio_devices[@]} )); then
        gpu="${audio_devices[$(((gpu - 1) % ${#audio_devices[@]}))]}"
    fi
    cd "$SW_FEM"
    CUDA_DEVICE_ORDER=PCI_BUS_ID CUDA_VISIBLE_DEVICES="$gpu" "$SW_CS_RUN" "$cfg" > "$audio_log_dir/$id.sim.log" 2>&1
    echo "simulated $id"
}

wait_for_audio_cases() {
    local pid status=0
    for pid in "${audio_jobs[@]}"; do wait "$pid" || status=1; done
    return "$status"
}

run_drop_cases() {
    local third="$1" devices="$2" gpu=0 direction seed
    shift 2
    if (( $# == 0 )); then set -- 0 1 2; fi
    for direction in left right "$third"; do
        for seed in "$@"; do
            gpu=$((gpu % devices + 1))
            run_audio_case "drop_${direction}_s$seed" "$gpu" gen_drop.py --dir "$direction" --seed "$seed" &
            audio_jobs+=("$!")
        done
    done
    wait_for_audio_cases
}
