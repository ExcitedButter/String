#!/bin/bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../audio.sh"
orders=(LRF LFR RLF RFL FLR FRL)
cases=(left,right,far left,far,right right,left,far right,far,left far,left,right far,right,left)
for k in "${!orders[@]}"; do
    run_audio_case "acc_${orders[k]}" "$((k+1))" gen_clutter.py --order "${cases[k]}" &
    audio_jobs+=("$!")
done
wait_for_audio_cases
