#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../../String_World/env.sh"
if (( $# < 1 || $# > 2 )) || [[ ! $1 =~ ^[[:alnum:]_][[:alnum:]_.-]*$ ]]; then
    echo "Usage: run_sim.sh NAME [ROOT]" >&2
    exit 2
fi
name=$1
root=$(cd -- "${2:-$SW_OUT/cradle_open}" && pwd)
config=$root/configs/$name.json
run=$root/runs/$name
log=$root/logs/$name.log
if [[ ! -f "$config" ]]; then
    echo "Missing spring configuration $config" >&2
    exit 2
fi
if [[ -e "$run" || -L "$run" || -e "$log" || -L "$log" ]]; then
    echo "Preserving existing $name output. Use a fresh run directory." >&2
    exit 2
fi
mkdir -p "$root/logs"
cd -- "$SW_SPRING_SRC"
set -C
echo "host $(hostname) gpu ${CUDA_VISIBLE_DEVICES:-} start $(date -u)" > "$log"
rc=0
timeout "${SW_CRADLE_TIMEOUT:-7200}" "$SW_CS_RUN_SPRING" "$config" >> "$log" 2>&1 || rc=$?
echo "$name exit=$rc $(date -u)" >> "$log"
exit "$rc"
