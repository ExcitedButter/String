#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/harp/out" "$SW_AUDIO_OUT/harp/out_phys" "$SW_FEM_OUTPUT"
# all 47 strings, 8 GPUs in parallel (only while the RL run is paused)
cd "$SW_AUDIO/harp"
NOTES=$(python3 -c "
import json
L=json.load(open('$SW_FEM/asset/harp/harp_layout.json'))
print(' '.join(s['name'] for s in L['strings']))")
i=0
for n in $NOTES; do
  ( [ -s "$SW_AUDIO_OUT/harp/out/av_pluck_$n.wav" ] || ./run_pluck.sh $n $((i % 8)) > "$SW_AUDIO_OUT/harp/out/run_$n.status" 2>&1 ) &
  i=$((i+1)); [ $((i % 8)) -eq 0 ] && wait
done; wait; ls "$SW_AUDIO_OUT/harp/out"/av_pluck_*.wav | wc -l
