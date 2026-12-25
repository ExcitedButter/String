#!/bin/bash
# all 47 strings, 8 GPUs in parallel (only while the RL run is paused)
cd /home/ubuntu/av_eval/string_world_audio
NOTES=$(python3 -c "
import json
L=json.load(open('/home/ubuntu/String_World/String_World_Solver/FEM/asset/harp/harp_layout.json'))
print(' '.join(s['name'] for s in L['strings']))")
i=0
for n in $NOTES; do
  ( [ -s out/av_pluck_$n.wav ] || ./run_pluck.sh $n $((i % 8)) > out/run_$n.status 2>&1 ) &
  i=$((i+1)); [ $((i % 8)) -eq 0 ] && wait
done; wait; ls out/av_pluck_*.wav | wc -l
