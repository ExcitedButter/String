#!/bin/bash
# Find the repository without a machine-specific checkout path.
_sw_checkout="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$_sw_checkout/String_World_Solver/extensions_env.sh" && "$_sw_checkout" != / ]]; do _sw_checkout="$(dirname "$_sw_checkout")"; done
source "$_sw_checkout/String_World_Solver/extensions_env.sh"
unset _sw_checkout
mkdir -p "$SW_AUDIO_OUT/clutter/out" "$SW_AUDIO_OUT/clutter/out_phys" "$SW_FEM_OUTPUT"
# run_set.sh : the six orders of the three accidents (L = left, R = right, F = far; acc_LFR = left first, right last), one GPU each
HERE=$SW_AUDIO/clutter; FEM=$SW_FEM
source "$SW_SOLVER/extensions_env.sh"; export CUDA_DEVICE_ORDER=PCI_BUS_ID
run(){ N=acc_$1; CFG=$(python $HERE/gen_clutter.py --name $N --order $2) && (cd $FEM && rm -rf $SW_FEM_OUTPUT/$N && CUDA_VISIBLE_DEVICES=$3 build/release/cs_run $CFG > $SW_AUDIO_OUT/clutter/out/$N.sim.log 2>&1) && echo simulated $N; }
run LRF left,right,far 1 & run LFR left,far,right 2 & run RLF right,left,far 3 & run RFL right,far,left 4 & run FLR far,left,right 5 & run FRL far,right,left 6 & wait
