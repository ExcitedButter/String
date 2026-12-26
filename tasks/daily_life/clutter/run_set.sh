#!/bin/bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../../../String_World/harness/fem/audio.sh"
orders=(LRF LFR RLF RFL FLR FRL)
cases=(left,right,far left,far,right right,left,far right,far,left far,left,right far,right,left)
for k in "${!orders[@]}"; do
    run_audio_case "acc_${orders[k]}" gen_clutter.py --order "${cases[k]}"
done
wait_for_audio_cases
